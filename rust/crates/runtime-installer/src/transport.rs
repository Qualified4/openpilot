use crate::{invalid, Error, Result};
use std::{
    fs::File,
    io::{self, Read},
    path::Path,
    process::{ChildStdout, Command, ExitStatus, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Mutex,
    },
    thread,
    time::{Duration, Instant},
};

pub(crate) const RELEASE_ROOT: &str = "https://github.com/Qualified4/openpilot/releases/download";

/// Time one installer process may spend on failed attempts and retry pauses
/// without receiving any bytes before it reports the network as unavailable.
/// Boot then reaches the recovery screen instead of waiting behind the logo
/// indefinitely; a slow but moving download is never cut off.
pub(crate) struct NetworkBudget {
    state: Mutex<NetworkWait>,
    limit: Duration,
}

struct NetworkWait {
    waited: Duration,
    charged_through: Option<Instant>,
}

impl NetworkBudget {
    pub(crate) const fn new(limit: Duration) -> Self {
        Self {
            state: Mutex::new(NetworkWait {
                waited: Duration::ZERO,
                charged_through: None,
            }),
            limit,
        }
    }
    fn waited(&self, started: Instant, progressed: bool) -> Duration {
        let mut state = self.state.lock().unwrap();
        let now = Instant::now();
        let end = now + RETRY_PAUSE;
        if progressed {
            state.waited = Duration::ZERO;
        }
        // Time spent on overlapping retries counts once for the process.
        let start = if progressed {
            now
        } else {
            started.max(state.charged_through.unwrap_or(started))
        };
        state.waited = state
            .waited
            .saturating_add(end.saturating_duration_since(start));
        state.charged_through = Some(end);
        state.waited
    }
}
static PROCESS_BUDGET: NetworkBudget = NetworkBudget::new(Duration::from_secs(180));
const RETRY_PAUSE: Duration = Duration::from_secs(5);
const CANCEL_POLL: Duration = Duration::from_millis(100);

/// Concurrent calls use distinct destination paths.
pub trait Download: Sync {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()>;

    /// Transports with interruptible I/O can stop an active transfer.
    fn download_cancellable(
        &self,
        url: &str,
        destination: &Path,
        max_bytes: u64,
        cancelled: &AtomicBool,
    ) -> Result<()> {
        check_cancelled(Some(cancelled))?;
        self.download(url, destination, max_bytes)
    }
}

#[derive(Debug)]
pub struct CurlDownload;
impl Download for CurlDownload {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
        check_origin(url)?;
        curl_download(url, destination, max_bytes, true, &PROCESS_BUDGET, None)
    }

    fn download_cancellable(
        &self,
        url: &str,
        destination: &Path,
        max_bytes: u64,
        cancelled: &AtomicBool,
    ) -> Result<()> {
        check_origin(url)?;
        curl_download(
            url,
            destination,
            max_bytes,
            true,
            &PROCESS_BUDGET,
            Some(cancelled),
        )
    }
}

fn check_origin(url: &str) -> Result<()> {
    if !url
        .strip_prefix(RELEASE_ROOT)
        .is_some_and(|path| path.starts_with("/runtime-"))
    {
        return Err(invalid(
            "download origin is outside runtime release repository",
        ));
    }
    Ok(())
}

fn check_cancelled(cancelled: Option<&AtomicBool>) -> io::Result<()> {
    if cancelled.is_some_and(|flag| flag.load(Ordering::SeqCst)) {
        return Err(io::Error::other("delta download cancelled"));
    }
    Ok(())
}

pub(crate) fn curl_download(
    url: &str,
    destination: &Path,
    max_bytes: u64,
    https_only: bool,
    budget: &NetworkBudget,
    cancelled: Option<&AtomicBool>,
) -> Result<()> {
    // An interrupted transfer keeps its bytes and the next attempt asks for the
    // rest (HTTP Range). Callers verify size and SHA-256 of the whole file.
    let mut offset = 0_u64;
    loop {
        check_cancelled(cancelled)?;
        let started = Instant::now();
        let (status, http_status) =
            curl_attempt(url, destination, max_bytes, https_only, offset, cancelled)?;
        if status.success() {
            return Ok(());
        }
        let received = std::fs::metadata(destination).map_or(0, |m| m.len());
        match (status.code(), http_status) {
            (Some(code @ (5 | 6 | 7 | 18 | 28 | 35 | 52 | 55 | 56 | 60)), _)
            | (Some(code @ 22), Some(408 | 429 | 500 | 502 | 503 | 504)) => {
                // Only time without new bytes counts against the network budget.
                let waited = budget.waited(started, received > offset);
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
                if cancelled.is_some() {
                    let until = Instant::now() + RETRY_PAUSE;
                    while let Some(remaining) = until.checked_duration_since(Instant::now()) {
                        check_cancelled(cancelled)?;
                        thread::sleep(remaining.min(CANCEL_POLL));
                    }
                } else {
                    thread::sleep(RETRY_PAUSE);
                }
            }
            // The server ignored or refused the range (whole file again is
            // larger than the rest, 63): start the file again.
            (Some(33 | 63), _) | (Some(22), Some(416)) if offset > 0 => {
                offset = 0;
                std::fs::remove_file(destination)?;
            }
            (Some(22), Some(404)) => return Err(Error::NotFound(url.into())),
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
    cancelled: Option<&AtomicBool>,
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
    let copied = if let Some(cancelled) = cancelled {
        io::copy(&mut CurlOutput { output, cancelled }.take(bound), &mut file)
    } else {
        io::copy(&mut output.take(bound), &mut file)
    };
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

struct CurlOutput<'a> {
    output: ChildStdout,
    cancelled: &'a AtomicBool,
}

impl Read for CurlOutput<'_> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        use rustix::event::{poll, PollFd, PollFlags, Timespec};
        let mut fds = [PollFd::new(&self.output, PollFlags::IN)];
        let timeout = Timespec {
            tv_sec: 0,
            tv_nsec: CANCEL_POLL.subsec_nanos().into(),
        };
        loop {
            check_cancelled(Some(self.cancelled))?;
            if poll(&mut fds, Some(&timeout))? > 0 {
                return self.output.read(buf);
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
    fn only_http_404_reports_a_missing_asset() {
        for (status, missing) in [("404 Not Found", true), ("403 Forbidden", false)] {
            let server = Server::new(vec![format!(
                "HTTP/1.1 {status}\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
            )
            .into_bytes()]);
            let dir = tempfile::tempdir().unwrap();
            let error = curl_download(
                &server.url(),
                &dir.path().join("asset"),
                8,
                false,
                &NetworkBudget::new(Duration::from_secs(180)),
                None,
            )
            .unwrap_err();
            assert_eq!(matches!(error, Error::NotFound(_)), missing, "{error}");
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
            None,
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
            b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                .to_vec();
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
            None,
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
            None,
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
            None,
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
            None,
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
            None,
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
        let result = curl_download(
            &server.url(),
            &dir.path().join("asset"),
            8,
            false,
            &budget,
            None,
        );
        // Then the download reports the network instead of retrying forever.
        let error = result.unwrap_err().to_string();
        assert!(error.starts_with("network unavailable"), "{error}");
        assert_eq!(server.requests.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn parallel_network_wait_is_charged_once() {
        let budget = NetworkBudget::new(Duration::from_secs(7));
        let started = Instant::now() - Duration::from_secs(1);
        for _ in 0..4 {
            let waited = budget.waited(started, false);
            assert!(waited >= Duration::from_secs(6) && waited < budget.limit);
        }
    }

    #[test]
    fn cancellation_stops_a_stalled_curl_transfer() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/blob.gz", listener.local_addr().unwrap());
        let server = thread::spawn(move || {
            let (mut socket, _) = listener.accept().unwrap();
            socket
                .set_read_timeout(Some(Duration::from_secs(5)))
                .unwrap();
            let mut request = [0; 4096];
            assert!(socket.read(&mut request).unwrap() > 0);
            socket
                .write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 65536\r\n\r\n")
                .unwrap();
            socket.write_all(&[0; 16384]).unwrap();
            // Keep the response open until cancellation closes the curl connection.
            assert_eq!(socket.read(&mut request).unwrap(), 0);
        });
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("part");
        let cancelled = AtomicBool::new(false);
        thread::scope(|scope| {
            let worker = scope.spawn(|| {
                curl_download(
                    &url,
                    &path,
                    65536,
                    false,
                    &NetworkBudget::new(Duration::from_secs(180)),
                    Some(&cancelled),
                )
            });
            let started = Instant::now();
            while std::fs::metadata(&path).map_or(0, |m| m.len()) == 0
                && started.elapsed() < Duration::from_secs(2)
            {
                thread::sleep(Duration::from_millis(10));
            }
            let had_bytes = std::fs::metadata(&path).unwrap().len() > 0;
            cancelled.store(true, Ordering::SeqCst);
            let cancelled_at = Instant::now();
            assert!(worker
                .join()
                .unwrap()
                .unwrap_err()
                .to_string()
                .contains("cancelled"));
            assert!(had_bytes, "curl never received the partial response");
            assert!(cancelled_at.elapsed() < Duration::from_secs(2));
        });
        server.join().unwrap();
    }
}
