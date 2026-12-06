use crate::diagnostics;
use crate::Error;
use openpilot_cereal::log_capnp::{event, sentinel::SentinelType};
use openpilot_logging::{log_site, record::Level};
use openpilot_params::Params;
use std::{
    fs::{self, File},
    io::Write,
    os::unix::fs::DirBuilderExt,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

/// zstd level 3: on a real 54 MB/min rlog it compresses 6.8x faster than the
/// original level 10 for a 7% larger file; compression was most of loggerd's CPU.
const LEVEL: i32 = 3;

const RLOG_FRAME_BYTES: usize = 2 * 1024 * 1024;
const QLOG_FRAME_BYTES: usize = 128 * 1024;
const FRAME_INTERVAL: Duration = Duration::from_secs(3);

type Encoder = zstd::stream::write::Encoder<'static, File>;

struct FramedLog {
    encoder: Option<Encoder>,
    bytes: usize,
    limit: usize,
    last_finish: Instant,
}

impl FramedLog {
    fn new(file: File, limit: usize) -> std::io::Result<Self> {
        Ok(Self {
            encoder: Some(Encoder::new(file, LEVEL)?),
            bytes: 0,
            limit,
            last_finish: Instant::now(),
        })
    }

    // Each write contains a complete serialized Cap'n Proto message.
    fn write(&mut self, message: &[u8]) -> std::io::Result<()> {
        let encoder = self
            .encoder
            .as_mut()
            .ok_or_else(|| std::io::Error::other("zstd frame writer failed"))?;
        encoder.write_all(message)?;
        self.bytes += message.len();
        if self.bytes >= self.limit || self.last_finish.elapsed() >= FRAME_INTERVAL {
            let mut file = self.encoder.take().expect("frame was open").finish()?;
            file.flush()?;
            self.encoder = Some(Encoder::new(file, LEVEL)?);
            self.bytes = 0;
            self.last_finish = Instant::now();
        }
        Ok(())
    }

    fn finish(self) -> std::io::Result<()> {
        let Some(encoder) = self.encoder else {
            return Ok(());
        };
        crate::files::close(encoder.finish()?)
    }
}

struct Segment {
    path: PathBuf,
    rlog: FramedLog,
    qlog: FramedLog,
}

impl Segment {
    fn open(path: PathBuf) -> Result<Self, Error> {
        let mut directories = fs::DirBuilder::new();
        directories.mode(0o775).recursive(true).create(
            path.parent()
                .ok_or(Error::Invalid("segment has no parent"))?,
        )?;
        // A retry or second logger must never reopen an existing segment.
        directories.recursive(false).create(&path)?;
        File::create_new(path.join("rlog.lock"))?;
        Ok(Self {
            rlog: FramedLog::new(File::create_new(path.join("rlog.zst"))?, RLOG_FRAME_BYTES)?,
            qlog: FramedLog::new(File::create_new(path.join("qlog.zst"))?, QLOG_FRAME_BYTES)?,
            path,
        })
    }

    fn write(&mut self, bytes: &[u8], qlog: bool) -> Result<(), Error> {
        self.rlog
            .write(bytes)
            .map_err(|e| Error::from(e).at(&self.path.join("rlog.zst")))?;
        if qlog {
            self.qlog
                .write(bytes)
                .map_err(|e| Error::from(e).at(&self.path.join("qlog.zst")))?;
        }
        Ok(())
    }

    fn finish(self, publish: bool) -> Result<(), Error> {
        let rlog = self
            .rlog
            .finish()
            .map_err(|e| Error::from(e).at(&self.path.join("rlog.zst")));
        let qlog = self
            .qlog
            .finish()
            .map_err(|e| Error::from(e).at(&self.path.join("qlog.zst")));
        rlog.and(qlog)?;
        if publish {
            let lock = self.path.join("rlog.lock");
            fs::remove_file(&lock).map_err(|e| Error::from(e).at(&lock))?;
        }
        Ok(())
    }
}

pub struct Logger {
    root: PathBuf,
    pub route: String,
    pub part: i32,
    init: Vec<u8>,
    segment: Option<Segment>,
    preserved: Option<i32>,
}

impl Logger {
    pub fn new(root: &Path, route: String, init: Vec<u8>) -> Self {
        Self {
            root: root.to_owned(),
            route,
            init,
            part: -1,
            segment: None,
            preserved: None,
        }
    }

    pub fn path(&self) -> Result<&Path, Error> {
        self.segment
            .as_ref()
            .map(|segment| segment.path.as_path())
            .ok_or(Error::Invalid("segment is closed"))
    }

    pub fn next(&mut self, now: u64) -> Result<(), Error> {
        if self.segment.is_some() {
            self.sentinel(SentinelType::EndOfSegment, 0, now)?;
            if let Some(segment) = self.segment.take() {
                segment.finish(true)?;
            }
        }
        let part = self
            .part
            .checked_add(1)
            .ok_or(Error::Invalid("segment overflow"))?;
        let mut segment = Segment::open(self.root.join(format!("{}--{part}", self.route)))?;
        if let Err(error) = segment.write(&self.init, true) {
            let _ = segment.finish(false);
            return Err(error);
        }
        self.part = part;
        self.segment = Some(segment);
        self.sentinel(
            if self.part == 0 {
                SentinelType::StartOfRoute
            } else {
                SentinelType::StartOfSegment
            },
            0,
            now,
        )
    }

    pub fn write(&mut self, bytes: &[u8], qlog: bool) -> Result<(), Error> {
        let result = self
            .segment
            .as_mut()
            .ok_or(Error::Invalid("segment is closed"))?
            .write(bytes, qlog);
        if result.is_err() {
            // Keep the lock and partial files. A later close cannot publish this segment.
            if let Some(segment) = self.segment.take() {
                let _ = segment.finish(false);
            }
        }
        result
    }

    fn sentinel(&mut self, kind: SentinelType, signal: i32, now: u64) -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(now);
        let mut sentinel = event.init_sentinel();
        sentinel.set_type(kind);
        sentinel.set_signal(signal);
        self.write(&capnp::serialize::write_message_to_words(&message), true)
    }

    pub fn close(&mut self, signal: i32, now: u64) -> Result<(), Error> {
        if self.segment.is_some() {
            self.sentinel(SentinelType::EndOfRoute, signal, now)?;
            if let Some(segment) = self.segment.take() {
                segment.finish(true)?;
            }
        }
        Ok(())
    }

    pub fn preserve(&mut self, params: &Params) -> Result<(), Error> {
        if self.preserved == Some(self.part) {
            return Ok(());
        }
        diagnostics::emit(
            log_site!(),
            Level::Warning,
            format!("preserving {}", self.path()?.display()),
        );
        if let Err(error) = rustix::fs::setxattr(
            self.path()?,
            "user.preserve",
            b"1",
            rustix::fs::XattrFlags::empty(),
        ) {
            diagnostics::emit(
                log_site!(),
                Level::Error,
                format!(
                    "setxattr user.preserve failed for {}: {}",
                    self.path()?.display(),
                    crate::diagnostics::errno_text(error.raw_os_error())
                ),
            );
        }
        let mut routes = params
            .get("AthenadRecentlyViewedRoutes")?
            .unwrap_or_default();
        routes.push(b',');
        routes.extend_from_slice(self.route.as_bytes());
        params.put("AthenadRecentlyViewedRoutes", &routes)?;
        self.preserved = Some(self.part);
        Ok(())
    }
}

pub fn route_name(params: &Params) -> Result<String, Error> {
    identifier(params, "RouteCount")
}

pub fn identifier(params: &Params, key: &str) -> Result<String, Error> {
    let count = match params.get(key) {
        Ok(value) => value.unwrap_or_default(),
        Err(openpilot_params::Error::Io(_)) => Vec::new(),
        Err(error) => return Err(error.into()),
    };
    let value = String::from_utf8_lossy(&count);
    let value = value.trim_start_matches(|character: char| character.is_ascii_whitespace());
    let negative = value.starts_with('-');
    let digits = value.strip_prefix(['+', '-']).unwrap_or(value);
    let digits: String = digits.chars().take_while(char::is_ascii_digit).collect();
    let magnitude = digits.parse::<u64>().unwrap_or(0);
    let counter = if negative {
        magnitude.wrapping_neg()
    } else {
        magnitude
    }
    .to_le_bytes();
    let counter = u32::from_le_bytes([counter[0], counter[1], counter[2], counter[3]]);
    // logger_get_identifier ignores Params::put's I/O return code.
    let _ = params.put(key, counter.wrapping_add(1).to_string().as_bytes());
    let mut random = [0_u8; 5];
    getrandom::fill(&mut random)?;
    let suffix: String = random.iter().map(|byte| format!("{byte:02x}")).collect();
    Ok(format!("{counter:08x}--{suffix}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    fn encoded_message(index: u64, payload_size: usize) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut evt = message.init_root::<event::Builder>();
        evt.set_log_mono_time(index);
        let payload: String = (0..payload_size)
            .map(|i| char::from(b'a' + ((i as u64 * 17 + index) % 26) as u8))
            .collect();
        evt.set_log_message(payload.as_str());
        capnp::serialize::write_message_to_words(&message)
    }

    fn frames(mut compressed: &[u8]) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        while !compressed.is_empty() {
            let size = zstd::zstd_safe::find_frame_compressed_size(compressed).unwrap();
            let raw = zstd::stream::decode_all(&compressed[..size]).unwrap();
            let mut data = raw.as_slice();
            while capnp::serialize::try_read_message(&mut data, Default::default())
                .unwrap()
                .is_some()
            {}
            frames.push(raw);
            compressed = &compressed[size..];
        }
        frames
    }

    #[test]
    fn logger_writes_complete_frames_at_message_boundaries() {
        let dir = tempfile::tempdir().unwrap();
        let init = encoded_message(0, 10);
        let mut logger = Logger::new(dir.path(), "test-route".into(), init.clone());
        logger.next(1).unwrap();
        let messages: Vec<_> = (2..9)
            .map(|index| encoded_message(index, 400_000))
            .collect();
        for (index, message) in messages.iter().enumerate() {
            logger.write(message, index % 2 == 0).unwrap();
        }
        let path = logger.path().unwrap().to_owned();
        logger.close(15, 9).unwrap();
        assert!(!path.join("rlog.lock").exists());
        for (name, limit, every) in [
            ("rlog.zst", RLOG_FRAME_BYTES, 1),
            ("qlog.zst", QLOG_FRAME_BYTES, 2),
        ] {
            let compressed = fs::read(path.join(name)).unwrap();
            let frames = frames(&compressed);
            assert!(frames.len() >= 2);
            assert!(frames[0].len() >= limit);
            let all = zstd::stream::decode_all(compressed.as_slice()).unwrap();
            assert_eq!(all, frames.concat());
            let mut cursor = all.as_slice();
            for index in [0, 1].into_iter().chain((2..9).step_by(every)).chain([9]) {
                let evt = capnp::serialize::try_read_message(&mut cursor, Default::default())
                    .unwrap()
                    .unwrap();
                let evt = evt.get_root::<event::Reader>().unwrap();
                assert_eq!(evt.get_log_mono_time(), index);
                if index == 1 || index == 9 {
                    let event::Which::Sentinel(Ok(sentinel)) = evt.which().unwrap() else {
                        panic!("missing sentinel");
                    };
                    let expected = if index == 1 {
                        SentinelType::StartOfRoute
                    } else {
                        SentinelType::EndOfRoute
                    };
                    assert_eq!(sentinel.get_type().unwrap(), expected);
                }
            }
            assert!(cursor.is_empty());

            let first_end = zstd::zstd_safe::find_frame_compressed_size(&compressed).unwrap();
            let cut = &compressed[..first_end + 5];
            assert!(zstd::stream::decode_all(cut).is_err());
            let mut prefix = Vec::new();
            zstd::stream::read::Decoder::new(cut)
                .unwrap()
                .single_frame()
                .read_to_end(&mut prefix)
                .unwrap();
            assert_eq!(prefix, frames[0]);

            if let Some(out) = std::env::var_os("LOGGERD_TEST_FRAME_EXPORT") {
                let out = PathBuf::from(out);
                fs::write(out.join(name), compressed).unwrap();
                fs::write(out.join(format!("{name}.raw")), all).unwrap();
                println!("{name}: {} complete frames", frames.len());
            }
        }
    }

    #[test]
    fn time_threshold_finishes_below_size_limit() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rlog.zst");
        let mut log = FramedLog::new(File::create(&path).unwrap(), RLOG_FRAME_BYTES).unwrap();
        let first = encoded_message(1, 32);
        let second = encoded_message(2, 32);
        log.write(&first).unwrap();
        log.last_finish -= FRAME_INTERVAL;
        log.write(&second).unwrap();
        assert_eq!(
            frames(&fs::read(&path).unwrap()),
            vec![[first, second].concat()]
        );
        log.finish().unwrap();
    }
}
