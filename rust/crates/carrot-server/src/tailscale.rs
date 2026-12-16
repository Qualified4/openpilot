//! One owner for the device daemon. Never expose CLI output (including AuthURL).
use crate::{
    http::{read_json, Application, Body, RequestBody},
    http_response::{response, text},
    Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use openpilot_params::Params;
use serde_json::{json, Value as Json};
use std::{
    collections::HashMap,
    fs, io,
    os::unix::fs::{DirBuilderExt, FileTypeExt, PermissionsExt},
    path::PathBuf,
    process::Stdio,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};
use tokio::{
    net::UnixStream,
    process::{Child, Command},
    sync::{Mutex, Notify},
    time::{sleep, timeout},
};

const KEY: &str = "TailscaleEnabled";
const UP: &[&str] = &[
    "up",
    "--reset",
    "--advertise-exit-node=false",
    "--advertise-routes=",
    "--exit-node=",
    "--accept-dns=false",
    "--accept-routes=false",
    "--ssh=false",
];

/// A first `up` registers with the control server; offline or slow links need time.
const UP_TIMEOUT: Duration = Duration::from_secs(10);
const CLI_TIMEOUT: Duration = Duration::from_secs(2);

/// Retry promptly while LTE comes up, then ease off during long outages.
fn retry_delay(failures: usize) -> Duration {
    Duration::from_secs(match failures {
        1 => 2,
        2 => 3,
        3..=6 => 5,
        7..=30 => 10,
        _ => 30,
    })
}

/// How often a healthy daemon is checked for exit.
const POLL: Duration = Duration::from_secs(10);
/// The same failure is logged at most this often.
const LOG_EVERY: Duration = Duration::from_secs(60);

/// The owned daemon. `up` is true once `tailscale up` succeeded for this
/// process; a live daemon whose `up` failed is kept and only `up` is retried.
#[derive(Default)]
struct Daemon {
    child: Option<Child>,
    up: bool,
}

impl Daemon {
    /// Forget an exited child and report its status.
    fn reap(&mut self) -> Result<Option<std::process::ExitStatus>, String> {
        let Some(proc) = self.child.as_mut() else {
            return Ok(None);
        };
        let code = proc
            .try_wait()
            .map_err(|e| format!("check tailscaled: {e}"))?;
        if code.is_some() {
            self.child = None;
            self.up = false;
        }
        Ok(code)
    }
}

/// Lock discipline: `daemon` is held only for short steps (reap, reclaim,
/// spawn, stop, status). Socket and `up` waits run unlocked and are abandoned
/// as soon as `generation` moves, which every user change does before it
/// takes the lock, so an OFF is recorded and seen at once.
pub(crate) struct Supervisor {
    root: PathBuf,
    params: Option<Params>,
    daemon: Mutex<Daemon>,
    generation: AtomicU64,
    up_timeout: Duration,
    backoff: fn(usize) -> Duration,
    poll: Duration,
    /// Wakes the watcher's sleep and in-flight waits when the setting changes.
    wake: Notify,
    watching: AtomicBool,
}

impl Default for Supervisor {
    fn default() -> Self {
        Self {
            root: "/data/tailscale".into(),
            daemon: Mutex::default(),
            generation: AtomicU64::new(0),
            params: None,
            up_timeout: UP_TIMEOUT,
            backoff: retry_delay,
            poll: POLL,
            wake: Notify::new(),
            watching: AtomicBool::new(false),
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
enum Heal {
    /// The owned daemon is alive and up; network state is left to tailscaled.
    Healthy,
    Restored,
    Disabled,
    /// A user change arrived mid-attempt; start over without backoff.
    Superseded,
}

/// Each distinct message is printed at most once per `LOG_EVERY`.
#[derive(Default)]
struct LogGate {
    seen: HashMap<String, Instant>,
}

impl LogGate {
    fn allow(&mut self, key: &str, now: Instant) -> bool {
        self.seen
            .retain(|_, at| now.duration_since(*at) < LOG_EVERY);
        if self.seen.contains_key(key) {
            return false;
        }
        self.seen.insert(key.to_owned(), now);
        true
    }
}

fn status(installed: bool, enabled: bool, running: bool, raw: &Json) -> Json {
    let state = raw["BackendState"]
        .as_str()
        .unwrap_or(if running { "Unknown" } else { "Stopped" });
    let ips = raw["TailscaleIPs"]
        .as_array()
        .or_else(|| raw["Self"]["TailscaleIPs"].as_array());
    let ip = ips
        .into_iter()
        .flatten()
        .filter_map(Json::as_str)
        .filter_map(|s| s.parse::<std::net::IpAddr>().ok())
        .min_by_key(|ip| ip.is_ipv6());
    json!({
        "installed": installed,
        "enabled": enabled,
        "running": running,
        "backend_state": state,
        "ip": ip.map(|ip| ip.to_string()).unwrap_or_default(),
        "hostname": raw["Self"]["HostName"].as_str().unwrap_or_default(),
        "needs_login": state == "NeedsLogin",
    })
}

#[cfg(target_os = "linux")]
fn bind_lifetime(command: &mut Command) {
    use rustix::process::{getpid, getppid, set_parent_process_death_signal, Signal};
    let parent = getpid();
    #[expect(
        unsafe_code,
        reason = "pre_exec runs only scalar Linux syscalls between fork and exec"
    )]
    // SAFETY: no allocation, locks or logging in the child. Check for parent death
    // between fork and PR_SET_PDEATHSIG, when the kernel cannot deliver SIGTERM.
    unsafe {
        command.pre_exec(move || {
            set_parent_process_death_signal(Some(Signal::TERM))?;
            if getppid() != Some(parent) {
                return Err(io::Error::from_raw_os_error(libc::ESRCH));
            }
            Ok(())
        });
    }
}

impl Supervisor {
    pub(crate) fn new(params: Option<Params>) -> Self {
        Self {
            params,
            ..Default::default()
        }
    }

    fn installed(&self) -> bool {
        ["tailscale", "tailscaled"].iter().all(|name| {
            self.root
                .join(name)
                .metadata()
                .is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
        })
    }

    fn socket(&self) -> String {
        format!("--socket={}", self.root.join("tailscaled.sock").display())
    }

    fn enabled(&self) -> Result<bool, String> {
        self.params
            .as_ref()
            .map(|p| p.get_bool(KEY))
            .transpose()
            .map(|v| v.unwrap_or(false))
            .map_err(|e| format!("read {KEY}: {e}"))
    }

    async fn cli(&self, args: &[&str]) -> io::Result<std::process::Output> {
        self.cli_for(CLI_TIMEOUT, args).await
    }

    async fn cli_for(&self, limit: Duration, args: &[&str]) -> io::Result<std::process::Output> {
        timeout(
            limit,
            Command::new(self.root.join("tailscale"))
                .arg(self.socket())
                .args(args)
                .kill_on_drop(true)
                .output(),
        )
        .await?
    }

    async fn listener(&self) -> io::Result<Option<UnixStream>> {
        let path = self.root.join("tailscaled.sock");
        match timeout(Duration::from_millis(250), UnixStream::connect(path)).await? {
            Ok(stream) => Ok(Some(stream)),
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::NotFound | io::ErrorKind::ConnectionRefused
                ) =>
            {
                Ok(None)
            }
            Err(e) => Err(e),
        }
    }

    // Called under the supervisor lock only when we have no owned child.
    async fn reclaim(&self) -> io::Result<()> {
        if let Some(stream) = self.listener().await? {
            let _ = self.cli(&["down"]).await;
            #[cfg(target_os = "linux")]
            {
                use rustix::process::{
                    kill_process, pidfd_open, pidfd_send_signal, Pid, PidfdFlags, Signal,
                };
                let peer = stream.peer_cred()?;
                let pid = peer
                    .pid()
                    .and_then(Pid::from_raw)
                    .ok_or(io::ErrorKind::InvalidData)?;
                // Pin the peer before checking its identity. Older device kernels
                // lack pidfds, so recheck the live socket before signaling there.
                let fd = match pidfd_open(pid, PidfdFlags::empty()) {
                    Ok(fd) => Some(fd),
                    Err(rustix::io::Errno::NOSYS) => None,
                    Err(e) => return Err(e.into()),
                };
                let proc = PathBuf::from(format!("/proc/{}", pid.as_raw_pid()));
                let socket = self.socket();
                if fs::read_link(proc.join("exe"))?
                    != self.root.join("tailscaled").canonicalize()?
                    || !fs::read(proc.join("cmdline"))?
                        .split(|b| *b == 0)
                        .any(|arg| arg == socket.as_bytes())
                {
                    return Err(io::ErrorKind::PermissionDenied.into());
                }
                if let Some(fd) = fd {
                    pidfd_send_signal(fd, Signal::TERM)?;
                } else if let Some(current) = self.listener().await? {
                    if current.peer_cred()?.pid() != peer.pid() {
                        return Err(io::ErrorKind::PermissionDenied.into());
                    }
                    kill_process(pid, Signal::TERM)?;
                }
            }
            drop(stream);
            for _ in 0..40 {
                if self.listener().await?.is_none() {
                    break;
                }
                sleep(Duration::from_millis(50)).await;
            }
            if self.listener().await?.is_some() {
                return Err(io::ErrorKind::TimedOut.into());
            }
        }
        let path = self.root.join("tailscaled.sock");
        match fs::symlink_metadata(&path) {
            Ok(meta) if meta.file_type().is_socket() => fs::remove_file(path),
            Ok(_) => Err(io::ErrorKind::AlreadyExists.into()),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e),
        }
    }

    fn spawn(&self) -> Result<Child, String> {
        let state = self.root.join("state");
        fs::DirBuilder::new()
            .mode(0o700)
            .recursive(true)
            .create(&state)
            .and_then(|()| fs::set_permissions(&state, fs::Permissions::from_mode(0o700)))
            .map_err(|e| format!("prepare state dir: {e}"))?;
        let mut command = Command::new(self.root.join("tailscaled"));
        command
            .arg("--tun=userspace-networking")
            .arg(format!("--statedir={}", state.display()))
            .arg(self.socket())
            .arg("--no-logs-no-support")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .kill_on_drop(true);
        #[cfg(target_os = "linux")]
        bind_lifetime(&mut command);
        command
            .spawn()
            .map_err(|e| format!("spawn tailscaled: {e}"))
    }

    /// Unlocked: wait for the owned daemon's socket. Errors keep their step.
    async fn ready(&self) -> Result<(), String> {
        timeout(Duration::from_secs(8), async {
            loop {
                if self.daemon.lock().await.reap()?.is_some() {
                    return Err("tailscaled exited before its socket was ready".to_owned());
                }
                if self
                    .listener()
                    .await
                    .map_err(|e| format!("tailscaled socket: {e}"))?
                    .is_some()
                {
                    return Ok(());
                }
                sleep(Duration::from_millis(50)).await;
            }
        })
        .await
        .map_err(|_| "tailscaled socket not ready within 8s".to_owned())?
    }

    /// Unlocked. Never returns CLI output (it may carry an AuthURL).
    async fn up(&self) -> Result<(), String> {
        match self.cli_for(self.up_timeout, UP).await {
            Ok(out) if out.status.success() => Ok(()),
            Ok(out) => Err(format!("tailscale up {}", out.status)),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Err(format!(
                "tailscale up timed out after {}s",
                self.up_timeout.as_secs_f32()
            )),
            Err(e) => Err(format!("tailscale up: {e}")),
        }
    }

    /// Resolves once a user change has moved the generation past `seen`.
    async fn superseded(&self, seen: u64) {
        loop {
            let changed = self.wake.notified();
            if self.generation.load(Ordering::SeqCst) != seen {
                return;
            }
            // The short timeout covers a wakeup consumed by another waiter.
            let _ = timeout(Duration::from_millis(50), changed).await;
        }
    }

    async fn stop(&self, mut child: Child) {
        if matches!(child.try_wait(), Ok(Some(_))) {
            return;
        }
        let _ = self.cli(&["down"]).await;
        if let Some(pid) = child
            .id()
            .and_then(|id| rustix::process::Pid::from_raw(id as i32))
        {
            let _ = rustix::process::kill_process(pid, rustix::process::Signal::TERM);
        }
        if !matches!(
            timeout(Duration::from_secs(2), child.wait()).await,
            Ok(Ok(_))
        ) {
            let _ = child.kill().await;
        }
    }

    /// Records a change, then reports. Bringing the daemon up is the watcher's
    /// job: an ON never blocks on `up` and is never reverted by its failure.
    async fn update(&self, change: Option<bool>, boot: bool) -> Result<Json, StatusCode> {
        let installed = self.installed();
        if let Some(enabled) = change {
            if enabled && !installed {
                return Err(StatusCode::CONFLICT);
            }
            self.params
                .as_ref()
                .ok_or(StatusCode::SERVICE_UNAVAILABLE)?
                .put_bool(KEY, enabled)
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
            // Before the lock: abandons any in-flight socket or `up` wait.
            self.generation.fetch_add(1, Ordering::SeqCst);
            self.wake.notify_waiters();
            self.wake.notify_one();
        }
        let mut daemon = self.daemon.lock().await;
        // A newer ON may have been recorded while this OFF waited for the lock.
        let enabled = self
            .enabled()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        daemon
            .reap()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        if (change.is_some() || boot) && !(enabled && installed) {
            if self.root.is_dir() {
                fs::set_permissions(&self.root, fs::Permissions::from_mode(0o700))
                    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
            }
            daemon.up = false;
            if let Some(proc) = daemon.child.take() {
                self.stop(proc).await;
            } else {
                self.reclaim()
                    .await
                    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
            }
        }
        let running = daemon.child.is_some();
        let raw = if running && installed {
            self.cli(&["status", "--json", "--peers=false"])
                .await
                .ok()
                .and_then(|out| serde_json::from_slice(&out.stdout).ok())
                .unwrap_or(Json::Null)
        } else {
            Json::Null
        };
        Ok(status(installed, enabled, running, &raw))
    }

    /// One watcher pass. Errors name the failed step; a live daemon survives
    /// a failed `up` and only `up` is retried.
    async fn heal(&self) -> Result<Heal, String> {
        let seen = self.generation.load(Ordering::SeqCst);
        {
            let mut daemon = self.daemon.lock().await;
            if let Some(code) = daemon.reap()? {
                return Err(format!("tailscaled exited ({code})"));
            }
            if daemon.child.is_some() && daemon.up {
                return Ok(Heal::Healthy);
            }
            if self.generation.load(Ordering::SeqCst) != seen {
                return Ok(Heal::Superseded);
            }
            if !self.enabled()? {
                return Ok(Heal::Disabled);
            }
            if !self.installed() {
                return Err("tailscale binaries missing".into());
            }
            if daemon.child.is_none() {
                if self.root.is_dir() {
                    fs::set_permissions(&self.root, fs::Permissions::from_mode(0o700))
                        .map_err(|e| format!("secure {}: {e}", self.root.display()))?;
                }
                self.reclaim()
                    .await
                    .map_err(|e| format!("reclaim stale daemon: {e}"))?;
                daemon.child = Some(self.spawn()?);
            }
        }
        let attempt = async {
            if let Err(cause) = self.ready().await {
                // A daemon without a socket is useless; start it over.
                let mut daemon = self.daemon.lock().await;
                if self.generation.load(Ordering::SeqCst) == seen {
                    if let Some(proc) = daemon.child.take() {
                        self.stop(proc).await;
                    }
                }
                return Err(cause);
            }
            self.up().await
        };
        let result = tokio::select! {
            result = attempt => result,
            () = self.superseded(seen) => return Ok(Heal::Superseded),
        };
        let mut daemon = self.daemon.lock().await;
        if self.generation.load(Ordering::SeqCst) != seen {
            return Ok(Heal::Superseded);
        }
        result?;
        if daemon.reap()?.is_some() || daemon.child.is_none() {
            return Err("tailscaled exited during tailscale up".into());
        }
        daemon.up = true;
        Ok(Heal::Restored)
    }

    /// Keeps the daemon up while `TailscaleEnabled` stays on. One watcher at a time.
    async fn watch(&self) {
        if self.watching.swap(true, Ordering::SeqCst) {
            return;
        }
        loop {
            self.watch_while_enabled().await;
            self.watching.store(false, Ordering::SeqCst);
            // An ON that saw the old watcher still running relies on us to continue.
            if !matches!(self.enabled(), Ok(true)) || self.watching.swap(true, Ordering::SeqCst) {
                return;
            }
        }
    }

    async fn watch_while_enabled(&self) {
        let mut failures = 0usize;
        let mut log = LogGate::default();
        while !matches!(self.enabled(), Ok(false)) {
            let pause = match self.heal().await {
                Ok(Heal::Disabled) => return,
                Ok(Heal::Superseded) => Duration::ZERO,
                Ok(Heal::Healthy) => self.poll,
                Ok(Heal::Restored) => {
                    if log.allow("up", Instant::now()) {
                        eprintln!("Tailscale up after {failures} failed attempts");
                    }
                    failures = 0;
                    self.poll
                }
                Err(cause) => {
                    failures = failures.saturating_add(1);
                    let delay = (self.backoff)(failures);
                    if log.allow(&cause, Instant::now()) {
                        eprintln!(
                            "Tailscale recovery attempt {failures} failed: {cause}; retrying in {}s",
                            delay.as_secs_f32()
                        );
                    }
                    delay
                }
            };
            if !pause.is_zero() {
                let _ = timeout(pause, self.wake.notified()).await;
            }
        }
    }

    async fn boot(&self) {
        if !matches!(self.enabled(), Ok(true)) {
            // Still reclaim a daemon a previous server left behind.
            if let Err(code) = self.update(None, true).await {
                eprintln!("Tailscale boot cleanup failed ({code})");
            }
        }
        self.watch().await;
    }
}

pub(crate) fn boot(app: Arc<Application>) {
    tokio::spawn(async move { app.tailscale.boot().await });
}

fn valid_post<B>(request: &Request<B>) -> bool {
    let h = request.headers();
    let json = h
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .and_then(|s| s.split(';').next())
        .is_some_and(|s| s.trim().eq_ignore_ascii_case("application/json"));
    json && h.get("sec-fetch-site").is_none_or(|v| v == "same-origin")
        && h.get(header::ORIGIN).is_some_and(|origin| {
            origin
                .to_str()
                .ok()
                .and_then(|s| s.parse::<hyper::Uri>().ok())
                .is_some_and(|uri| {
                    matches!(uri.scheme_str(), Some("http" | "https"))
                        && uri.authority().is_some_and(|a| {
                            h.get(header::HOST).is_some_and(|host| host == a.as_str())
                        })
                })
        })
}

fn parse_change(body: &Value) -> Option<bool> {
    match (body, body.get("enabled")) {
        (Value::Object(fields), Value::Bool(v)) if fields.len() == 1 => Some(*v),
        _ => None,
    }
}

pub(crate) async fn handle(request: Request<RequestBody>, app: Arc<Application>) -> Response<Body> {
    let change = match *request.method() {
        Method::GET => None,
        Method::POST if valid_post(&request) => {
            let Some(enabled) = read_json(request)
                .await
                .ok()
                .as_ref()
                .and_then(parse_change)
            else {
                return text(StatusCode::BAD_REQUEST, "Expected enabled boolean", false);
            };
            Some(enabled)
        }
        Method::POST => return text(StatusCode::FORBIDDEN, "Same-origin JSON required", false),
        _ => {
            return text(
                StatusCode::METHOD_NOT_ALLOWED,
                "GET or POST required",
                false,
            )
        }
    };
    // Finish an OFF even if the connection carrying this request disappears.
    let result = tokio::spawn(async move {
        let result = app.tailscale.update(change, false).await;
        // Even if the first status read failed, an ON is kept and watched.
        if change == Some(true) && matches!(app.tailscale.enabled(), Ok(true)) {
            tokio::spawn(async move { app.tailscale.watch().await });
        }
        result
    })
    .await
    .unwrap_or(Err(StatusCode::INTERNAL_SERVER_ERROR));
    let (code, payload) = match result {
        Ok(status) => (StatusCode::OK, status),
        Err(code) => (code, json!({"error":"Tailscale operation failed"})),
    };
    let mut reply = response(
        code,
        payload.to_string().into_bytes(),
        "application/json",
        false,
    );
    reply.headers_mut().insert(
        header::CACHE_CONTROL,
        header::HeaderValue::from_static("no-store"),
    );
    reply
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn api_contract() {
        let request = |origin: &str, kind: &str| {
            Request::post("/api/tailscale")
                .header("host", "device:7000")
                .header("origin", origin)
                .header("content-type", kind)
                .body(())
                .unwrap()
        };
        assert!(valid_post(&request(
            "http://device:7000",
            "application/json; charset=utf-8"
        )));
        assert!(!valid_post(&request(
            "http://elsewhere",
            "application/json"
        )));
        assert!(!valid_post(&request("http://device:7000", "text/plain")));
        assert_eq!(
            parse_change(&Value::parse(r#"{"enabled":false}"#).unwrap()),
            Some(false)
        );
        assert_eq!(
            parse_change(&Value::parse(r#"{"enabled":1}"#).unwrap()),
            None
        );
        assert_eq!(
            UP,
            [
                "up",
                "--reset",
                "--advertise-exit-node=false",
                "--advertise-routes=",
                "--exit-node=",
                "--accept-dns=false",
                "--accept-routes=false",
                "--ssh=false"
            ]
        );
    }

    #[tokio::test]
    async fn http_route_reads_and_validates_requests() {
        use crate::{
            config::Config, params::Backend, web_sound::Shutdown, web_sound_http::Sessions,
        };
        use hyper_util::rt::TokioIo;
        let tmp = tempfile::tempdir().unwrap();
        let config = Config::at(tmp.path(), tmp.path(), tmp.path());
        let params = Params::open(tmp.path(), "d").unwrap();
        let mut app = Application::new(
            config.clone(),
            Backend::native(params.clone(), config.state),
        );
        Arc::get_mut(&mut app).unwrap().tailscale.root = tmp.path().join("missing");
        let (_, rx) = tokio::sync::watch::channel(Shutdown::Running);
        let (sessions, _launches) = Sessions::channel(rx);
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let origin = format!("http://{}", listener.local_addr().unwrap());
        let url = format!("{origin}/api/tailscale");
        let server = tokio::spawn(async move {
            let (socket, _) = listener.accept().await.unwrap();
            let handler = hyper::service::service_fn(move |request| {
                crate::http_route::route(request, app.clone(), sessions.clone())
            });
            hyper::server::conn::http1::Builder::new()
                .serve_connection(TokioIo::new(socket), handler)
                .await
                .unwrap();
        });
        let client = reqwest::Client::builder()
            .no_proxy()
            .timeout(Duration::from_secs(3))
            .build()
            .unwrap();
        let body = client.get(&url).send().await.unwrap().text().await.unwrap();
        assert_eq!(
            serde_json::from_str::<Json>(&body).unwrap()["installed"],
            false
        );
        for (source, body, code) in [
            ("http://other", r#"{"enabled":true}"#, 403),
            (origin.as_str(), r#"{"enabled":1}"#, 400),
            (origin.as_str(), r#"{"enabled":true}"#, 409),
            (origin.as_str(), r#"{"enabled":false}"#, 200),
        ] {
            let reply = client
                .post(&url)
                .header("origin", source)
                .header("content-type", "application/json")
                .body(body)
                .send()
                .await
                .unwrap();
            assert_eq!(reply.status().as_u16(), code);
            let _ = reply.bytes().await.unwrap();
        }
        assert_eq!(params.get(KEY).unwrap().as_deref(), Some(&b"0"[..]));
        drop(client);
        server.await.unwrap();
    }

    #[test]
    fn status_filters_private_data() {
        let raw = json!({"BackendState":"Running","TailscaleIPs":["fd00::1","100.64.0.1"],"Self":{"HostName":"car"},"AuthURL":"private"});
        let view = status(true, true, true, &raw);
        assert_eq!(view["ip"], "100.64.0.1");
        assert_eq!(view["hostname"], "car");
        assert!(!view.to_string().contains("private"));
        assert_eq!(
            status(true, true, true, &json!({"BackendState":"NeedsLogin"}))["needs_login"],
            true
        );
    }

    fn fixture() -> (tempfile::TempDir, Supervisor) {
        let tmp = tempfile::tempdir().unwrap();
        let service = Supervisor {
            params: Some(Params::open(tmp.path(), "d").unwrap()),
            root: tmp.path().into(),
            backoff: |n| Duration::from_millis(if n == 1 { 30 } else { 60 }),
            poll: Duration::from_millis(20),
            up_timeout: Duration::from_millis(300),
            ..Default::default()
        };
        let cli = tmp.path().join("tailscale");
        // `up-fail-once` makes one `up` exit 1; `up-hang` makes every `up` block.
        fs::write(
            &cli,
            r#"#!/bin/sh
cd "$(dirname "$0")"
echo "$2" >> calls
if [ "$2" = up ] && [ -e up-hang ]; then exec sleep 30; fi
if [ "$2" = up ] && [ -e up-fail-once ]; then rm up-fail-once; exit 1; fi
echo '{"BackendState":"NeedsLogin"}'
"#,
        )
        .unwrap();
        fs::set_permissions(cli, fs::Permissions::from_mode(0o755)).unwrap();
        (tmp, service)
    }

    // Bind before listen to reproduce the window where a socket exists but
    // the daemon is not yet ready. A stale inode causes bind to fail.
    const DAEMON: &str = r#"#!/usr/bin/python3
import ctypes, os, signal, socket, sys, time
path = next(a.split('=',1)[1] for a in sys.argv if a.startswith('--socket='))
os.chdir(os.path.dirname(path))
def log(event):
    with open('calls','a') as f:
        print(event,file=f)
def stop(*args):
    log('exit')
    sys.exit(0)
signal.signal(signal.SIGTERM,stop)
if sys.platform == 'linux' and '--tun=userspace-networking' in sys.argv:
    sig = ctypes.c_int()
    assert ctypes.CDLL(None).prctl(2,ctypes.byref(sig),0,0,0) == 0
    assert sig.value == signal.SIGTERM
sock = socket.socket(socket.AF_UNIX)
sock.bind(path)
if os.path.exists('delay-listen'):
    log('bound')
    time.sleep(30)
if os.path.exists('fail-once'):
    os.unlink('fail-once')
    log('failed')
    sys.exit(1)
time.sleep(0.12)
log('start')
sock.listen()
while True:
    conn,_ = sock.accept()
    conn.close()
"#;

    #[tokio::test]
    async fn stale_socket_boot_waits_for_listen_and_down_precedes_exit() {
        let (tmp, service) = fixture();
        install_daemon(&tmp, &service);
        drop(std::os::unix::net::UnixListener::bind(tmp.path().join("tailscaled.sock")).unwrap());
        fs::set_permissions(tmp.path(), fs::Permissions::from_mode(0o755)).unwrap();
        fs::write(tmp.path().join("fail-once"), "").unwrap();
        let service = Arc::new(service);
        let watcher = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.watch().await }
        });
        wait_for_calls(&tmp, "failed\nstart\nup\n").await;
        let view = service.update(None, false).await.unwrap();
        assert_eq!(
            tmp.path().metadata().unwrap().permissions().mode() & 0o777,
            0o700
        );
        assert_eq!(view["needs_login"], true);
        assert_eq!(view["running"], true);
        assert_eq!(
            tmp.path()
                .join("state")
                .metadata()
                .unwrap()
                .permissions()
                .mode()
                & 0o777,
            0o700
        );
        let view = service.update(Some(false), false).await.unwrap();
        assert_eq!(view["running"], false);
        timeout(Duration::from_secs(2), watcher)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(
            fs::read_to_string(tmp.path().join("calls")).unwrap(),
            "failed\nstart\nup\nstatus\ndown\nexit\n"
        );
    }

    async fn wait_for_calls(tmp: &tempfile::TempDir, expected: &str) {
        let path = tmp.path().join("calls");
        timeout(Duration::from_secs(10), async {
            while fs::read_to_string(&path).unwrap_or_default() != expected {
                sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("calls {:?}", fs::read_to_string(&path)));
    }

    fn install_daemon(tmp: &tempfile::TempDir, service: &Supervisor) {
        let daemon = tmp.path().join("tailscaled");
        fs::write(&daemon, DAEMON).unwrap();
        fs::set_permissions(daemon, fs::Permissions::from_mode(0o755)).unwrap();
        service
            .params
            .as_ref()
            .unwrap()
            .put_bool(KEY, true)
            .unwrap();
    }

    #[tokio::test]
    async fn watcher_backs_off_until_recovered_then_leaves_a_healthy_daemon_alone() {
        let (tmp, service) = fixture();
        install_daemon(&tmp, &service);
        fs::write(tmp.path().join("fail-once"), "").unwrap();
        fs::write(tmp.path().join("up-fail-once"), "").unwrap();
        let service = Arc::new(service);
        let watcher = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.watch().await }
        });
        // Daemon exit, then a failed `up`: the live daemon is kept and only
        // `up` is retried (no `down`/`exit`, no second `start`).
        let recovered = "failed\nstart\nup\nup\n";
        wait_for_calls(&tmp, recovered).await;
        // Many healthy polls later: no restart and no further `up`.
        sleep(Duration::from_millis(300)).await;
        assert_eq!(
            fs::read_to_string(tmp.path().join("calls")).unwrap(),
            recovered
        );
        // A daemon that dies is restarted by the watcher.
        let pid = service
            .daemon
            .lock()
            .await
            .child
            .as_ref()
            .unwrap()
            .id()
            .unwrap();
        rustix::process::kill_process(
            rustix::process::Pid::from_raw(pid as i32).unwrap(),
            rustix::process::Signal::TERM,
        )
        .unwrap();
        wait_for_calls(&tmp, &format!("{recovered}exit\nstart\nup\n")).await;
        service.update(Some(false), false).await.unwrap();
        timeout(Duration::from_secs(2), watcher)
            .await
            .unwrap()
            .unwrap();
        assert!(!service.watching.load(Ordering::SeqCst));
    }

    #[tokio::test]
    async fn up_timeout_keeps_on_and_the_daemon_and_retries_only_up() {
        let (tmp, service) = fixture();
        install_daemon(&tmp, &service);
        service.put_off();
        fs::write(tmp.path().join("up-hang"), "").unwrap();
        let service = Arc::new(service);
        let started = Instant::now();
        // A manual ON is recorded and answered without waiting for `up`.
        let view = service.update(Some(true), false).await.unwrap();
        assert!(started.elapsed() < Duration::from_secs(2));
        assert_eq!(view["enabled"], true);
        let watcher = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.watch().await }
        });
        wait_for_calls(&tmp, "start\nup\nup\n").await;
        // Each `up` timeout was a failure: ON stays, one daemon stays alive.
        assert!(service.enabled().unwrap());
        assert!(service.daemon.lock().await.child.is_some());
        assert!(!service.daemon.lock().await.up);
        let cause = service.up().await.unwrap_err();
        assert!(cause.contains("timed out"), "{cause}");
        fs::remove_file(tmp.path().join("up-hang")).unwrap();
        timeout(Duration::from_secs(5), async {
            while !service.daemon.lock().await.up {
                sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .unwrap();
        let calls = fs::read_to_string(tmp.path().join("calls")).unwrap();
        assert_eq!(calls.matches("start").count(), 1, "{calls}");
        assert!(!calls.contains("down"), "{calls}");
        service.update(Some(false), false).await.unwrap();
        timeout(Duration::from_secs(2), watcher)
            .await
            .unwrap()
            .unwrap();
    }

    #[tokio::test]
    async fn queued_off_preserves_daemon_after_newer_on() {
        let (tmp, service) = fixture();
        install_daemon(&tmp, &service);
        assert!(matches!(service.heal().await, Ok(Heal::Restored)));
        let guard = service.daemon.lock().await;
        let pid = guard.child.as_ref().unwrap().id().unwrap();
        // Poll both writes in order while neither can acquire the lock.
        let (off, on, ()) = tokio::join!(
            biased;
            service.update(Some(false), false),
            service.update(Some(true), false),
            async { drop(guard) },
        );
        assert_eq!(off.unwrap()["enabled"], true);
        assert_eq!(on.unwrap()["running"], true);
        {
            let daemon = service.daemon.lock().await;
            assert!(daemon.up);
            assert_eq!(daemon.child.as_ref().unwrap().id(), Some(pid));
        }
        service.update(Some(false), false).await.unwrap();
    }

    #[test]
    fn recovery_schedule_covers_boot_and_long_outages() {
        let service = Supervisor::default();
        assert_eq!(service.up_timeout, Duration::from_secs(10));
        let mut expected = [10; 35];
        expected[..6].copy_from_slice(&[2, 3, 5, 5, 5, 5]);
        expected[30..].fill(30);
        for (index, seconds) in expected.into_iter().enumerate() {
            assert_eq!((service.backoff)(index + 1), Duration::from_secs(seconds));
        }
    }

    #[tokio::test]
    async fn off_cancels_pending_socket_wait() {
        let (tmp, service) = fixture();
        install_daemon(&tmp, &service);
        fs::write(tmp.path().join("delay-listen"), "").unwrap();
        let (attempt, ()) = tokio::join!(
            async {
                timeout(Duration::from_secs(3), service.heal())
                    .await
                    .unwrap()
            },
            async {
                wait_for_calls(&tmp, "bound\n").await;
                service.update(Some(false), false).await.unwrap();
            },
        );
        assert!(matches!(attempt, Ok(Heal::Superseded)));
        assert!(service.daemon.lock().await.child.is_none());
    }

    #[tokio::test]
    async fn off_is_not_blocked_by_a_pending_up() {
        let (tmp, mut service) = fixture();
        service.up_timeout = Duration::from_secs(30);
        install_daemon(&tmp, &service);
        fs::write(tmp.path().join("up-hang"), "").unwrap();
        let service = Arc::new(service);
        let watcher = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.watch().await }
        });
        wait_for_calls(&tmp, "start\nup\n").await;
        // The watcher is inside a 30s `up`; OFF must not wait for it.
        let started = Instant::now();
        let view = service.update(Some(false), false).await.unwrap();
        assert!(
            started.elapsed() < Duration::from_secs(3),
            "{:?}",
            started.elapsed()
        );
        assert_eq!(view["running"], false);
        assert!(!service.enabled().unwrap());
        timeout(Duration::from_secs(1), watcher)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(
            fs::read_to_string(tmp.path().join("calls")).unwrap(),
            "start\nup\ndown\nexit\n"
        );
        assert!(service.daemon.lock().await.child.is_none());
    }

    #[tokio::test]
    async fn off_stops_a_backed_off_watcher_at_once() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "d").unwrap();
        let service = Arc::new(Supervisor {
            params: Some(params.clone()),
            root: tmp.path().join("missing"),
            backoff: |_| Duration::from_secs(600),
            ..Default::default()
        });
        params.put_bool(KEY, true).unwrap();
        let watcher = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.watch().await }
        });
        // Binaries missing: the watcher fails and sleeps on its 600s backoff.
        sleep(Duration::from_millis(100)).await;
        assert!(!watcher.is_finished());
        service.update(Some(false), false).await.unwrap();
        timeout(Duration::from_secs(1), watcher)
            .await
            .expect("OFF must end the watcher without waiting out the backoff")
            .unwrap();
        // A second watcher is refused while one runs, and allowed after.
        assert!(!service.watching.load(Ordering::SeqCst));
    }

    #[test]
    fn repeated_failures_are_rate_limited_in_the_log() {
        let mut gate = LogGate::default();
        let now = Instant::now();
        assert!(gate.allow("exited", now));
        assert!(!gate.allow("exited", now + Duration::from_secs(5)));
        // An exit/recovery flap is limited per message, not only on repeats.
        assert!(gate.allow("up", now + Duration::from_secs(6)));
        assert!(!gate.allow("exited", now + Duration::from_secs(7)));
        assert!(!gate.allow("up", now + Duration::from_secs(8)));
        assert!(gate.allow("exited", now + LOG_EVERY));
        assert!(gate.allow("up", now + Duration::from_secs(6) + LOG_EVERY));
    }

    impl Supervisor {
        fn put_off(&self) {
            self.params.as_ref().unwrap().put_bool(KEY, false).unwrap();
        }
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn off_reclaims_unowned_socket_daemon() {
        let (tmp, service) = fixture();
        let daemon = tmp.path().join("tailscaled");
        std::os::unix::fs::symlink("/usr/bin/python3", &daemon).unwrap();
        let mut orphan = Command::new(daemon)
            .arg("-c")
            .arg(DAEMON)
            .arg(service.socket())
            .kill_on_drop(true)
            .spawn()
            .unwrap();
        timeout(Duration::from_secs(3), async {
            while service.listener().await.unwrap().is_none() {
                sleep(Duration::from_millis(20)).await;
            }
        })
        .await
        .unwrap();
        assert!(service.daemon.lock().await.child.is_none());
        let view = service.update(Some(false), false).await.unwrap();
        assert_eq!(view["running"], false);
        assert!(timeout(Duration::from_secs(2), orphan.wait())
            .await
            .unwrap()
            .unwrap()
            .success());
        assert_eq!(
            fs::read_to_string(tmp.path().join("calls")).unwrap(),
            "start\ndown\nexit\n"
        );
        assert!(!tmp.path().join("tailscaled.sock").exists());
    }

    #[tokio::test]
    async fn unrelated_socket_path_is_not_unlinked() {
        let (tmp, service) = fixture();
        let path = tmp.path().join("tailscaled.sock");
        fs::write(&path, "unrelated").unwrap();
        assert!(service.reclaim().await.is_err());
        assert_eq!(fs::read_to_string(path).unwrap(), "unrelated");
    }

    #[tokio::test]
    async fn missing_binaries_are_safe() {
        let tmp = tempfile::tempdir().unwrap();
        let params = Params::open(tmp.path(), "d").unwrap();
        let service = Supervisor {
            params: Some(params.clone()),
            root: tmp.path().join("missing"),
            ..Default::default()
        };
        let view = service.update(None, true).await.unwrap();
        assert_eq!(view["installed"], false);
        assert_eq!(view["enabled"], false);
        assert_eq!(
            service.update(Some(true), false).await,
            Err(StatusCode::CONFLICT)
        );
        params.put_bool(KEY, true).unwrap();
        let view = service.update(None, true).await.unwrap();
        assert_eq!(view["enabled"], true);
        assert_eq!(view["running"], false);
        service.update(Some(false), false).await.unwrap();
        assert!(!params.get_bool(KEY).unwrap());
    }
}
