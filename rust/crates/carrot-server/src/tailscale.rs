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
    fs, io,
    os::unix::fs::{DirBuilderExt, FileTypeExt, PermissionsExt},
    path::PathBuf,
    process::Stdio,
    sync::Arc,
    time::Duration,
};
use tokio::{
    net::UnixStream,
    process::{Child, Command},
    sync::Mutex,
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

pub(crate) struct Supervisor {
    root: PathBuf,
    params: Option<Params>,
    child: Mutex<Option<Child>>,
}

impl Default for Supervisor {
    fn default() -> Self {
        Self {
            root: "/data/tailscale".into(),
            child: Mutex::new(None),
            params: None,
        }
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

    async fn cli(&self, args: &[&str]) -> io::Result<std::process::Output> {
        timeout(
            Duration::from_secs(2),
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

    async fn start(&self, child: &mut Option<Child>) -> io::Result<()> {
        if child.is_none() {
            let state = self.root.join("state");
            fs::DirBuilder::new()
                .mode(0o700)
                .recursive(true)
                .create(&state)?;
            fs::set_permissions(&state, fs::Permissions::from_mode(0o700))?;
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
            let proc = child.insert(command.spawn()?);
            timeout(Duration::from_secs(8), async {
                loop {
                    if proc.try_wait()?.is_some() {
                        return Err(io::Error::other("tailscaled exited"));
                    }
                    if self.listener().await?.is_some() {
                        return Ok(());
                    }
                    sleep(Duration::from_millis(50)).await;
                }
            })
            .await??;
        }
        // An unauthenticated/offline daemon may outlive the bounded CLI call.
        match self.cli(UP).await {
            Ok(out) if out.status.success() => Ok(()),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(()),
            _ => Err(io::Error::other("tailscale up failed")),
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

    async fn update(&self, change: Option<bool>, boot: bool) -> Result<Json, StatusCode> {
        let params = self.params.as_ref();
        let mut child = self.child.lock().await;
        if let Some(proc) = child.as_mut() {
            if proc
                .try_wait()
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
                .is_some()
            {
                *child = None;
            }
        }
        let installed = self.installed();
        if let Some(enabled) = change {
            if enabled && !installed {
                return Err(StatusCode::CONFLICT);
            }
            params
                .ok_or(StatusCode::SERVICE_UNAVAILABLE)?
                .put_bool(KEY, enabled)
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        }
        let enabled = params
            .map(|p| p.get_bool(KEY))
            .transpose()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
            .unwrap_or(false);
        if change.is_some() || boot {
            if self.root.is_dir() {
                fs::set_permissions(&self.root, fs::Permissions::from_mode(0o700))
                    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
            }
            if child.is_none() {
                self.reclaim()
                    .await
                    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
            }
            if enabled && installed {
                if self.start(&mut child).await.is_err() {
                    if let Some(proc) = child.take() {
                        self.stop(proc).await;
                    }
                    if change == Some(true) {
                        params
                            .ok_or(StatusCode::SERVICE_UNAVAILABLE)?
                            .put_bool(KEY, false)
                            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
                    }
                    return Err(StatusCode::SERVICE_UNAVAILABLE);
                }
            } else if let Some(proc) = child.take() {
                self.stop(proc).await;
            }
        }
        let raw = if child.is_some() && installed {
            self.cli(&["status", "--json", "--peers=false"])
                .await
                .ok()
                .and_then(|out| serde_json::from_slice(&out.stdout).ok())
                .unwrap_or(Json::Null)
        } else {
            Json::Null
        };
        Ok(status(installed, enabled, child.is_some(), &raw))
    }

    async fn restore(&self) {
        // Re-read the setting after each backoff so an intervening OFF wins.
        for delay in [0, 500, 1500] {
            if delay != 0 {
                sleep(Duration::from_millis(delay)).await;
            }
            match self.update(None, true).await {
                Ok(_) => return,
                Err(code) => eprintln!("Tailscale startup attempt failed ({code})"),
            }
        }
    }
}

pub(crate) fn boot(app: Arc<Application>) {
    tokio::spawn(async move { app.tailscale.restore().await });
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
    let result = tokio::spawn(async move { app.tailscale.update(change, false).await })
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
            ..Default::default()
        };
        let cli = tmp.path().join("tailscale");
        fs::write(
            &cli,
            r#"#!/bin/sh
cd "$(dirname "$0")"
echo "$2" >> calls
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
        let daemon = tmp.path().join("tailscaled");
        fs::write(&daemon, DAEMON).unwrap();
        fs::set_permissions(daemon, fs::Permissions::from_mode(0o755)).unwrap();
        drop(std::os::unix::net::UnixListener::bind(tmp.path().join("tailscaled.sock")).unwrap());
        fs::set_permissions(tmp.path(), fs::Permissions::from_mode(0o755)).unwrap();
        fs::write(tmp.path().join("fail-once"), "").unwrap();
        service
            .params
            .as_ref()
            .unwrap()
            .put_bool(KEY, true)
            .unwrap();
        service.restore().await;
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
        assert_eq!(
            fs::read_to_string(tmp.path().join("calls")).unwrap(),
            "failed\nstart\nup\nstatus\nstatus\ndown\nexit\n"
        );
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
        assert!(service.child.lock().await.is_none());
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
