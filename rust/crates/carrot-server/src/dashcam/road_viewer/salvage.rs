use super::{
    client::{Fault, Result, LOCAL_FILE},
    source::Fingerprint,
};
use openpilot_cereal::log_capnp::event;
use std::{
    cell::Cell,
    fs::{self, File},
    io::{self, BufReader, Read, Write},
    path::PathBuf,
    sync::Arc,
};
use tempfile::NamedTempFile;
use tokio::sync::{OwnedSemaphorePermit, Semaphore};

const BUFFER: usize = 64 * 1024;
const MAX_MESSAGE: usize = 8 * 1024 * 1024;
const MAX_COMPRESSED: u64 = 128 * 1024 * 1024;
const MAX_DECODED: u64 = 256 * 1024 * 1024;
const UNREADABLE: Fault = Fault("unreadable_log");

pub(super) struct Staging {
    path: PathBuf,
    slot: Arc<Semaphore>,
    ready: bool,
}

impl Staging {
    pub fn new(path: PathBuf) -> Self {
        // The service owns this directory and stores only disposable staging files here.
        let ready = match fs::remove_dir_all(&path) {
            Ok(()) => true,
            Err(error) => error.kind() == io::ErrorKind::NotFound,
        };
        if !ready {
            eprintln!("Road Viewer staging cleanup failed");
        }
        Self {
            path,
            slot: Arc::new(Semaphore::new(1)),
            ready,
        }
    }

    pub async fn reserve(&self) -> Result<OwnedSemaphorePermit> {
        if !self.ready {
            return Err(LOCAL_FILE);
        }
        Arc::clone(&self.slot)
            .acquire_owned()
            .await
            .map_err(|_| LOCAL_FILE)
    }

    pub fn recover(
        &self,
        source: File,
        original: Fingerprint,
        permit: OwnedSemaphorePermit,
        check: impl Fn() -> Result<()>,
    ) -> Result<Staged> {
        check()?;
        if source.metadata().map_err(|_| LOCAL_FILE)?.len() > MAX_COMPRESSED {
            return Err(UNREADABLE);
        }
        fs::create_dir_all(&self.path).map_err(|_| LOCAL_FILE)?;
        let mut staged = NamedTempFile::new_in(&self.path).map_err(|_| LOCAL_FILE)?;
        let fault = Cell::new(None);
        let source = GuardedInput {
            input: source.take(MAX_COMPRESSED),
            check: &check,
            fault: &fault,
        };
        let mut decoder =
            zstd::stream::read::Decoder::with_buffer(BufReader::with_capacity(BUFFER, source))
                .map_err(|_| UNREADABLE)?;
        decoder.window_log_max(23).map_err(|_| UNREADABLE)?;
        let mut input = BufReader::with_capacity(
            BUFFER,
            GuardedInput {
                input: DecoderInput {
                    decoder,
                    fault: &fault,
                    remaining: MAX_DECODED,
                },
                check: &check,
                fault: &fault,
            },
        );
        let mut encoder = zstd::stream::write::Encoder::new(
            LimitedOutput {
                file: staged.as_file_mut(),
                remaining: MAX_COMPRESSED,
            },
            3,
        )
        .map_err(|_| LOCAL_FILE)?;
        let mut buffer = capnp::Word::allocate_zeroed_vec(MAX_MESSAGE / 8);
        let buffer = capnp::Word::words_to_bytes_mut(&mut buffer);
        let mut model = false;
        let mut options = capnp::message::ReaderOptions::new();
        options.traversal_limit_in_words(Some(MAX_MESSAGE / 8));

        loop {
            let mut message_bytes = CountingReader {
                input: &mut input,
                size: 0,
            };
            let reader = match capnp::serialize::try_read_message_no_alloc(
                &mut message_bytes,
                buffer,
                options,
            ) {
                Ok(Some(reader)) => reader,
                // A short or invalid final message leaves the complete prefix intact.
                Ok(None) | Err(_) => break,
            };
            let Ok(event) = reader.get_root::<event::Reader>() else {
                break;
            };
            if !model {
                model = matches!(event.which(), Ok(event::Which::ModelV2(Ok(_))));
            }
            encoder
                .write_all(&buffer[..message_bytes.size])
                .map_err(|_| LOCAL_FILE)?;
        }
        if let Some(error) = fault.get() {
            return Err(error);
        }
        if !model {
            return Err(UNREADABLE);
        }
        check()?;
        encoder.finish().map_err(|_| LOCAL_FILE)?;
        check()?;
        let size = staged.as_file().metadata().map_err(|_| LOCAL_FILE)?.len();
        Ok(Staged {
            file: staged,
            size,
            original,
            _permit: permit,
        })
    }
}

pub(super) struct Staged {
    // Drop the file before releasing the only staging slot.
    file: NamedTempFile,
    pub size: u64,
    pub original: Fingerprint,
    _permit: OwnedSemaphorePermit,
}

impl Staged {
    pub fn reopen(&self) -> Result<File> {
        self.file.reopen().map_err(|_| LOCAL_FILE)
    }
}

struct GuardedInput<'a, R, F> {
    input: R,
    check: &'a F,
    fault: &'a Cell<Option<Fault>>,
}

impl<R: Read, F: Fn() -> Result<()>> Read for GuardedInput<'_, R, F> {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        if let Err(error) = (self.check)() {
            self.fault.set(Some(error));
            return Err(io::Error::other(error.0));
        }
        self.input.read(bytes)
    }
}

struct DecoderInput<'a, R> {
    decoder: R,
    fault: &'a Cell<Option<Fault>>,
    remaining: u64,
}

impl<R: Read> Read for DecoderInput<'_, R> {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        let length = bytes.len().min(BUFFER);
        let count = match self.decoder.read(&mut bytes[..length]) {
            Ok(count) => count,
            // zstd 0.13 reports codec errors as Other without an OS errno.
            Err(error)
                if error.raw_os_error().is_none()
                    && matches!(
                        error.kind(),
                        io::ErrorKind::UnexpectedEof
                            | io::ErrorKind::InvalidData
                            | io::ErrorKind::Other,
                    ) =>
            {
                return Ok(0)
            }
            Err(error) => {
                self.fault.set(Some(LOCAL_FILE));
                return Err(error);
            }
        };
        if count as u64 > self.remaining {
            self.fault.set(Some(UNREADABLE));
            return Err(io::Error::other("decoded log exceeds staging limit"));
        }
        self.remaining -= count as u64;
        Ok(count)
    }
}

struct CountingReader<R> {
    input: R,
    size: usize,
}

impl<R: Read> Read for CountingReader<R> {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        let count = self.input.read(bytes)?;
        self.size += count;
        Ok(count)
    }
}

struct LimitedOutput<'a> {
    file: &'a mut File,
    remaining: u64,
}

impl Write for LimitedOutput<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if bytes.len() as u64 > self.remaining {
            return Err(io::Error::other("compressed log exceeds staging limit"));
        }
        let count = self.file.write(bytes)?;
        self.remaining -= count as u64;
        Ok(count)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }
}
