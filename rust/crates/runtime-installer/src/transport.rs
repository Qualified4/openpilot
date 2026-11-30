use crate::{invalid, Result};
use std::{
    fs::File,
    io::Read,
    path::Path,
    process::{Command, ExitStatus, Stdio},
    sync::atomic::{AtomicU64, Ordering},
    thread,
    time::{Duration, Instant},
};

pub(crate) const RELEASE_ROOT: &str = "https://github.com/Qualified4/openpilot/releases/download";

/// Time one installer process may spend on failed attempts and retry pauses
/// without receiving any bytes before it reports the network as unavailable.
/// Boot then reaches the recovery screen instead of waiting behind the logo
/// indefinitely; a slow but moving download is never cut off.
pub(crate) struct NetworkBudget {
    waited_ms: AtomicU64,
    limit: Duration,
}
impl NetworkBudget {
    pub(crate) const fn new(limit: Duration) -> Self {
        Self {
            waited_ms: AtomicU64::new(0),
            limit,
        }
    }
    /// An attempt that received bytes was progress, not waiting.
    fn progressed(&self) {
        self.waited_ms.store(0, Ordering::Relaxed);
    }
    fn spend(&self, elapsed: Duration) -> Duration {
        let added = u64::try_from(elapsed.as_millis()).unwrap_or(u64::MAX);
        Duration::from_millis(
            self.waited_ms
                .fetch_add(added, Ordering::Relaxed)
                .saturating_add(added),
        )
    }
}
static PROCESS_BUDGET: NetworkBudget = NetworkBudget::new(Duration::from_secs(180));
const RETRY_PAUSE: Duration = Duration::from_secs(5);

pub trait Download {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()>;
}

#[derive(Debug)]
pub struct CurlDownload;
impl Download for CurlDownload {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
        if !url
            .strip_prefix(RELEASE_ROOT)
            .is_some_and(|path| path.starts_with("/runtime-"))
        {
            return Err(invalid(
                "download origin is outside runtime release repository",
            ));
        }
        curl_download(url, destination, max_bytes, true, &PROCESS_BUDGET)
    }
}
pub(crate) fn curl_download(
    url: &str,
    destination: &Path,
    max_bytes: u64,
    https_only: bool,
    budget: &NetworkBudget,
) -> Result<()> {
    // An interrupted transfer keeps its bytes and the next attempt asks for the
    // rest (HTTP Range). Callers verify size and SHA-256 of the whole file.
    let mut offset = 0_u64;
    loop {
        let started = Instant::now();
        let (status, http_status) = curl_attempt(url, destination, max_bytes, https_only, offset)?;
        if status.success() {
            return Ok(());
        }
        let received = std::fs::metadata(destination).map_or(0, |m| m.len());
        match (status.code(), http_status) {
            (Some(code @ (5 | 6 | 7 | 18 | 28 | 35 | 52 | 55 | 56 | 60)), _)
            | (Some(code @ 22), Some(408 | 429 | 500 | 502 | 503 | 504)) => {
                // Only time without new bytes counts against the network budget.
                let progressed = received > offset;
                if progressed {
                    budget.progressed();
                }
                let waited = budget.spend(if progressed {
                    RETRY_PAUSE
                } else {
                    started.elapsed() + RETRY_PAUSE
                });
                offset = if received < max_bytes { received } else { 0 };
                if offset == 0 {
                    std::fs::remove_file(destination)?;
                }
                if waited > budget.limit {
                    return Err(invalid(format!(
                        "network unavailable: runtime download retries exhausted after {}s (curl_exit={code} http_status={http_status:?})",
                        waited.as_secs()
                    )));
                }
                println!(
                    "Runtime download waiting for network/time; curl_exit={code} http_status={http_status:?} resume_bytes={offset} retry_seconds=5"
                );
                thread::sleep(RETRY_PAUSE);
            }
            // The server ignored or refused the range (whole file again is
            // larger than the rest, 63): start the file again.
            (Some(33 | 63), _) | (Some(22), Some(416)) if offset > 0 => {
                offset = 0;
                std::fs::remove_file(destination)?;
            }
            _ => return Err(invalid(format!("runtime download failed: {status}"))),
        }
    }
}
fn curl_attempt(
    url: &str,
    destination: &Path,
    max_bytes: u64,
    https_only: bool,
    offset: u64,
) -> Result<(ExitStatus, Option<u16>)> {
    let protocol = if https_only { "=https" } else { "=http,https" };
    let remaining = max_bytes
        .checked_sub(offset)
        .ok_or_else(|| invalid("resume offset beyond byte bound"))?;
    let bound = remaining
        .checked_add(1)
        .ok_or_else(|| invalid("download size overflow"))?;
    let mut file = if offset == 0 {
        File::create(destination)?
    } else {
        let file = std::fs::OpenOptions::new().append(true).open(destination)?;
        if file.metadata()?.len() != offset {
            return Err(invalid("partial download changed before resume"));
        }
        file
    };
    let headers = tempfile::NamedTempFile::new()?;
    let mut command = Command::new("curl");
    if offset > 0 {
        command.arg("--continue-at").arg(offset.to_string());
    }
    let mut child = command
        .args([
            "--fail",
            "--silent",
            "--show-error",
            "--location",
            "--proto",
            protocol,
            "--proto-redir",
            protocol,
            "--connect-timeout",
            "20",
            "--max-time",
            "1800",
            // A connection that delivers nothing for a minute is dropped and
            // resumed instead of waiting for --max-time.
            "--speed-limit",
            "1",
            "--speed-time",
            "60",
            "--max-filesize",
            &remaining.to_string(),
            url,
        ])
        .arg("--dump-header")
        .arg(headers.path())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()?;
    let output = child
        .stdout
        .take()
        .ok_or_else(|| invalid("curl stdout unavailable"))?;
    let mut output = output.take(bound);
    let copied = std::io::copy(&mut output, &mut file);
    drop(output);
    match copied {
        Ok(n) if n <= remaining => {
            let status = child.wait()?;
            if status.success() {
                file.sync_all()?;
            }
            let mut header_bytes = Vec::new();
            let bytes = File::open(headers.path())?
                .take(65_537)
                .read_to_end(&mut header_bytes)?;
            if bytes > 65_536 {
                return Err(invalid("download headers exceed byte bound"));
            }
            let http_status = header_bytes
                .split(|byte| *byte == b'\n')
                .filter_map(|line| std::str::from_utf8(line).ok())
                .filter(|line| line.starts_with("HTTP/"))
                .filter_map(|line| line.split_ascii_whitespace().nth(1)?.parse::<u16>().ok())
                .next_back();
            Ok((status, http_status))
        }
        result => {
            if let Err(e) = child.kill() {
                eprintln!("installer download cancellation: {e}");
            }
            if let Err(e) = child.wait() {
                eprintln!("installer download reap: {e}");
            }
            match result {
                Ok(_) => Err(invalid("download exceeds declared byte bound")),
                Err(e) => Err(e.into()),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{Read, Write},
        net::{TcpListener, TcpStream},
        sync::{
            atomic::{AtomicUsize, Ordering},
            Arc,
        },
        thread,
    };

    struct Server {
        address: String,
        worker: Option<thread::JoinHandle<()>>,
        requests: Arc<AtomicUsize>,
    }
    impl Server {
        fn new(responses: Vec<Vec<u8>>) -> Self {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let address = listener.local_addr().unwrap().to_string();
            let requests = Arc::new(AtomicUsize::new(0));
            let worker_requests = Arc::clone(&requests);
            let worker = thread::spawn(move || {
                for (index, connection) in listener.incoming().enumerate() {
                    let mut stream = connection.unwrap();
                    stream
                        .set_read_timeout(Some(std::time::Duration::from_secs(5)))
                        .unwrap();
                    let mut bytes = [0; 4096];
                    let n = stream.read(&mut bytes).unwrap();
                    if n == 0 {
                        break;
                    }
                    worker_requests.fetch_add(1, Ordering::SeqCst);
                    let response = &responses[index.min(responses.len() - 1)];
                    stream.write_all(response).unwrap();
                }
            });
            Self {
                address,
                worker: Some(worker),
                requests,
            }
        }
        fn url(&self) -> String {
            format!("http://{}/runtime.tar.gz", self.address)
        }
    }
    impl Drop for Server {
        fn drop(&mut self) {
            drop(TcpStream::connect(&self.address).unwrap());
            self.worker.take().unwrap().join().unwrap();
        }
    }
    #[test]
    fn interrupted_response_retries_from_zero() {
        // Given an owned HTTP server truncating the first response then serving the complete asset.
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\npar".to_vec(),
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        // When the real curl transport handles the download.
        let result = curl_download(
            &server.url(),
            &path,
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(180)),
        );
        // Then only complete second-attempt bytes remain.
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn delayed_network_recovery_resumes_partial_bytes() {
        // Given a transfer cut after three bytes, an outage longer than the old
        // curl retries, then a server that honours the range request.
        let unavailable =
            b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".to_vec();
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncom".to_vec(),
            unavailable.clone(),
            unavailable.clone(),
            unavailable,
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 3-7/8\r\nContent-Length: 5\r\nConnection: close\r\n\r\nplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        let started = std::time::Instant::now();
        // When the real curl transport handles the download.
        let result = curl_download(
            &server.url(),
            &path,
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(180)),
        );
        // Then it waited through the outage and kept the first three bytes.
        assert!(result.is_ok(), "{result:?}");
        assert!(started.elapsed() >= std::time::Duration::from_secs(20));
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
        assert_eq!(server.requests.load(Ordering::SeqCst), 5);
    }
    #[test]
    fn progress_resets_the_network_budget() {
        // Given a link that drops after every two bytes, longer in total than
        // the budget allows for waiting without progress.
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\nco".to_vec(),
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 2-7/8\r\nContent-Length: 6\r\nConnection: close\r\n\r\nmp".to_vec(),
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 4-7/8\r\nContent-Length: 4\r\nConnection: close\r\n\r\nle".to_vec(),
            b"HTTP/1.1 206 Partial Content\r\nContent-Range: bytes 6-7/8\r\nContent-Length: 2\r\nConnection: close\r\n\r\nte".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        // When each retry pause alone (5 s) exceeds a 6 s budget twice over.
        let result = curl_download(
            &server.url(),
            &path,
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(6)),
        );
        // Then the moving download is never cut off.
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn temporary_http_failure_recovers_after_old_retry_budget() {
        let unavailable =
            b"HTTP/1.1 503 Service Unavailable\r\nX-Header: \xff\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                .to_vec();
        let server = Server::new(vec![
            unavailable.clone(),
            unavailable.clone(),
            unavailable.clone(),
            unavailable,
            b"HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: close\r\n\r\ncomplete".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        let result = curl_download(
            &server.url(),
            &path,
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(180)),
        );
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(std::fs::read(path).unwrap(), b"complete");
    }
    #[test]
    fn missing_release_is_a_download_failure() {
        // Given a missing release returned by the owned HTTP server.
        let server = Server::new(vec![
            b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        // When the transport tries to download it.
        let result = curl_download(
            &server.url(),
            &dir.path().join("asset"),
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(180)),
        );
        // Then installation receives a failure.
        assert!(result.is_err());
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }
    #[test]
    fn oversized_unadvertised_response_is_bounded() {
        // Given a server omitting content length and returning too much data.
        let server = Server::new(vec![
            b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n0123456789012345".to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("asset");
        // When downloading under an eight-byte descriptor bound.
        let result = curl_download(
            &server.url(),
            &path,
            8,
            false,
            &NetworkBudget::new(Duration::from_secs(180)),
        );
        // Then the overrun is rejected without storing the full body.
        assert!(result.is_err());
        assert!(std::fs::metadata(path).unwrap().len() <= 9);
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }
    #[test]
    fn network_wait_is_bounded_for_recovery() {
        // Given a server that stays unavailable.
        let server = Server::new(vec![
            b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                .to_vec(),
        ]);
        let dir = tempfile::tempdir().unwrap();
        let budget = NetworkBudget::new(Duration::from_secs(1));
        // When the wait budget is smaller than one retry pause.
        let result = curl_download(&server.url(), &dir.path().join("asset"), 8, false, &budget);
        // Then the download reports the network instead of retrying forever.
        let error = result.unwrap_err().to_string();
        assert!(error.starts_with("network unavailable"), "{error}");
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }
}
