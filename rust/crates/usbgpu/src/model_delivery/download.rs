use super::Error;
use ring::digest::{self, Context, SHA256};
use std::{
    fmt::Write as _,
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    path::{Path, PathBuf},
};

#[derive(Clone, Copy)]
pub enum DownloadKind {
    Model,
    Precompiled,
}

#[derive(Clone, Copy)]
pub enum Event {
    Progress { downloaded: u64, total: u64 },
    Verifying,
}

fn hex_digest(value: digest::Digest) -> String {
    let mut out = String::with_capacity(value.as_ref().len() * 2);
    for byte in value.as_ref() {
        let _ = write!(&mut out, "{byte:02x}");
    }
    out
}

pub struct Sha256Hasher(Context);

impl Sha256Hasher {
    #[must_use]
    pub fn new() -> Self {
        Self(Context::new(&SHA256))
    }

    pub fn update(&mut self, data: &[u8]) {
        self.0.update(data);
    }

    #[must_use]
    pub fn finish_hex(self) -> String {
        hex_digest(self.0.finish())
    }
}

impl Default for Sha256Hasher {
    fn default() -> Self {
        Self::new()
    }
}

#[must_use]
pub fn sha256_bytes(bytes: &[u8]) -> String {
    hex_digest(digest::digest(&SHA256, bytes))
}

pub fn sha256_reader(reader: &mut impl Read) -> Result<String, std::io::Error> {
    let mut hash = Sha256Hasher::new();
    let mut buffer = vec![0; 1024 * 1024];
    loop {
        let count = reader.read(&mut buffer)?;
        if count == 0 {
            break;
        }
        hash.update(&buffer[..count]);
    }
    Ok(hash.finish_hex())
}

pub fn sha256(path: &Path) -> Result<String, Error> {
    let mut file = File::open(path)?;
    Ok(sha256_reader(&mut file)?)
}

fn size(path: &Path) -> Result<u64, Error> {
    match path.metadata() {
        Ok(value) if value.is_file() => Ok(value.len()),
        Ok(_) => Ok(0),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(0),
        Err(error) => Err(error.into()),
    }
}

/// Preserve the two source download policies, including partial files on failure.
///
/// # Errors
/// Returns verification, storage, HTTP or filesystem failures without activation.
pub fn download(
    agent: &ureq::Agent,
    url: &str,
    target: &Path,
    expected_size: u64,
    expected_sha: &str,
    kind: DownloadKind,
    progress: &mut impl FnMut(u64, u64),
) -> Result<PathBuf, Error> {
    download_observed(
        agent,
        url,
        target,
        expected_size,
        expected_sha,
        kind,
        &mut |event| match event {
            Event::Progress { downloaded, total } => progress(downloaded, total),
            Event::Verifying => {}
        },
    )
}

pub fn download_observed(
    agent: &ureq::Agent,
    url: &str,
    target: &Path,
    expected_size: u64,
    expected_sha: &str,
    kind: DownloadKind,
    observe: &mut impl FnMut(Event),
) -> Result<PathBuf, Error> {
    download_fallible(
        agent,
        url,
        target,
        expected_size,
        expected_sha,
        kind,
        &mut |event| {
            observe(event);
            Ok(())
        },
    )
}

pub fn download_fallible(
    agent: &ureq::Agent,
    url: &str,
    target: &Path,
    expected_size: u64,
    expected_sha: &str,
    kind: DownloadKind,
    observe: &mut impl FnMut(Event) -> Result<(), Error>,
) -> Result<PathBuf, Error> {
    let parent = target
        .parent()
        .ok_or_else(|| Error::Invalid("artifact has no parent".into()))?;
    fs::create_dir_all(parent)?;
    if size(target)? == expected_size && target.is_file() {
        if matches!(kind, DownloadKind::Model) {
            observe(Event::Verifying)?;
        }
        if sha256(target)? == expected_sha {
            return Ok(target.to_path_buf());
        }
        if matches!(kind, DownloadKind::Model) {
            fs::remove_file(target)?;
        }
    }
    let mut partial = target.as_os_str().to_os_string();
    partial.push(".part");
    let partial = PathBuf::from(partial);
    let mut offset = size(&partial)?;
    if offset >= expected_size && partial.is_file() {
        if offset == expected_size && matches!(kind, DownloadKind::Model) {
            observe(Event::Verifying)?;
        }
        if offset == expected_size && sha256(&partial)? == expected_sha {
            fs::rename(&partial, target)?;
            return Ok(target.to_path_buf());
        }
        fs::remove_file(&partial)?;
        offset = 0;
    }
    let capacity = rustix::fs::statvfs(parent).map_err(std::io::Error::from)?;
    let available = capacity.f_bavail.saturating_mul(capacity.f_frsize);
    let required = expected_size
        .saturating_sub(offset)
        .saturating_add(256 << 20);
    if available < required {
        return Err(std::io::Error::new(
            std::io::ErrorKind::StorageFull,
            format!("insufficient storage (need {required} bytes)"),
        )
        .into());
    }
    let user_agent = match kind {
        DownloadKind::Model => "carrot-modeld/1",
        DownloadKind::Precompiled => "carrot-precompiled/1",
    };
    let mut request = agent
        .get(url)
        .header("Accept-Encoding", "identity")
        .header("User-Agent", user_agent);
    if offset != 0 {
        request = request.header("Range", format!("bytes={offset}-"));
    }
    if matches!(kind, DownloadKind::Model) {
        observe(Event::Progress {
            downloaded: offset,
            total: expected_size,
        })?;
    }
    let response = request.call()?;
    let append = offset != 0 && response.status().as_u16() == 206;
    if append {
        let range = response
            .headers()
            .get("Content-Range")
            .and_then(|value| value.to_str().ok())
            .unwrap_or("");
        if !range.starts_with(&format!("bytes {offset}-")) {
            return Err(Error::Invalid("incorrect artifact resume response".into()));
        }
    } else {
        if response.status().as_u16() != 200 {
            let status = response.status().as_u16();
            let message = format!("unexpected download status {status}");
            return Err(if status >= 400 {
                Error::HttpStatus {
                    code: status,
                    message,
                }
            } else {
                Error::Invalid(message)
            });
        }
        if matches!(kind, DownloadKind::Precompiled) {
            offset = 0;
        }
    }
    let chunk = match kind {
        DownloadKind::Model => 4 << 20,
        DownloadKind::Precompiled => 1 << 20,
    };
    let fixed_length = response.headers().contains_key("Content-Length")
        && !response.headers().contains_key("Transfer-Encoding");
    let mut buffer = vec![0; chunk];
    let mut reader = response.into_body().into_reader();
    let mut file = OpenOptions::new()
        .write(true)
        .create(true)
        .append(append)
        .truncate(!append)
        .open(&partial)?;
    loop {
        let mut filled = 0;
        while filled < buffer.len() {
            let count = match reader.read(&mut buffer[filled..]) {
                Ok(count) => count,
                // HTTPResponse.read(amt) preserves a short fixed-length prefix; final size/hash verification still rejects it.
                Err(error) if fixed_length && error.kind() == std::io::ErrorKind::UnexpectedEof => {
                    0
                }
                Err(error) => return Err(error.into()),
            };
            if count == 0 {
                break;
            }
            filled += count;
        }
        if filled == 0 {
            break;
        }
        offset = offset
            .checked_add(
                u64::try_from(filled)
                    .map_err(|_| Error::Invalid("artifact length overflow".into()))?,
            )
            .ok_or_else(|| Error::Invalid("artifact length overflow".into()))?;
        if matches!(kind, DownloadKind::Precompiled) && offset > expected_size {
            return Err(Error::Invalid("artifact exceeds declared size".into()));
        }
        file.write_all(&buffer[..filled])?;
        observe(Event::Progress {
            downloaded: offset,
            total: expected_size,
        })?;
    }
    file.flush()?;
    file.sync_all()?;
    let actual = size(&partial)?;
    if actual < expected_size {
        return Err(std::io::Error::new(
            std::io::ErrorKind::UnexpectedEof,
            format!("incomplete model download: expected {expected_size}, got {actual}"),
        )
        .into());
    }
    if actual != expected_size {
        return Err(Error::Invalid(format!(
            "model size mismatch: expected {expected_size}, got {actual}"
        )));
    }
    if matches!(kind, DownloadKind::Model) {
        observe(Event::Verifying)?;
    }
    if sha256(&partial)? != expected_sha {
        fs::remove_file(&partial)?;
        return Err(Error::Invalid("artifact sha256 mismatch".into()));
    }
    fs::rename(partial, target)?;
    Ok(target.to_path_buf())
}
