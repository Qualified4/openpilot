use super::*;
use openpilot_update_notify::{Component, Identity, Producer};
use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Read, Write},
    net::{TcpListener, TcpStream},
    process::Command,
    sync::{atomic::AtomicU64, mpsc},
    thread,
};

const TEST_DEVICE: &str = "11111111111111111111111111111111";

#[derive(Clone, Copy)]
enum Reply {
    Status(u16, &'static str),
    Limited,
    Dropped,
    Stalled,
    Redirect,
}

struct Request {
    when: Instant,
    timestamp: String,
    nonce: String,
    event: Value,
}

struct Fake {
    origin: String,
    client: Client,
    requests: mpsc::Receiver<Request>,
}

impl Fake {
    fn new(responses: Vec<Reply>) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let origin = format!("https://{}", listener.local_addr().unwrap());
        let keys = tempfile::tempdir().unwrap();
        let openssl = |args: &[&str]| {
            let output = Command::new("openssl")
                .args(args)
                .current_dir(keys.path())
                .output()
                .unwrap();
            assert!(
                output.status.success(),
                "could not create loopback TLS fixture"
            );
            output.stdout
        };
        openssl(&[
            "req",
            "-x509",
            "-newkey",
            "ec",
            "-pkeyopt",
            "ec_paramgen_curve:P-256",
            "-noenc",
            "-subj",
            "/CN=127.0.0.1",
            "-addext",
            "subjectAltName=IP:127.0.0.1",
            "-addext",
            "basicConstraints=critical,CA:FALSE",
            "-out",
            "cert.pem",
            "-keyout",
            "key.pem",
            "-days",
            "2",
        ]);
        let cert = openssl(&["x509", "-in", "cert.pem", "-outform", "DER"]);
        let key = openssl(&[
            "pkcs8", "-topk8", "-nocrypt", "-in", "key.pem", "-outform", "DER",
        ]);
        let root = reqwest::Certificate::from_der(&cert).unwrap();
        let provider = rustls::crypto::aws_lc_rs::default_provider();
        let tls = rustls::ServerConfig::builder_with_provider(Arc::new(provider))
            .with_safe_default_protocol_versions()
            .unwrap()
            .with_no_client_auth()
            .with_single_cert(
                vec![cert.into()],
                rustls::pki_types::PrivatePkcs8KeyDer::from(key).into(),
            )
            .unwrap();
        let tls = Arc::new(tls);
        let (send, requests) = mpsc::channel();
        thread::spawn(move || {
            for reply in responses {
                let (tcp, _) = listener.accept().unwrap();
                tcp.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
                tcp.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
                let connection = rustls::ServerConnection::new(Arc::clone(&tls)).unwrap();
                let mut stream = rustls::StreamOwned::new(connection, tcp);
                send.send(read_request(&mut stream)).unwrap();
                if matches!(reply, Reply::Dropped) {
                    continue;
                }
                if matches!(reply, Reply::Stalled) {
                    thread::spawn(move || {
                        thread::sleep(Duration::from_secs(3));
                        drop(stream);
                    });
                    continue;
                }
                let (status, extra, body) = match reply {
                    Reply::Status(status, body) => (status, "", body),
                    Reply::Limited => (429, "Retry-After: 2\r\n", "{}"),
                    Reply::Redirect => (302, "Location: https://127.0.0.1:1/forbidden\r\n", "{}"),
                    _ => unreachable!(),
                };
                write!(stream, "HTTP/1.1 {status} Test\r\n{extra}Connection: close\r\nContent-Length: {}\r\n\r\n{body}", body.len()).unwrap();
                stream.flush().unwrap();
            }
        });
        let client = client_builder().add_root_certificate(root).build().unwrap();
        Self {
            origin,
            client,
            requests,
        }
    }

    fn next(&self) -> Request {
        self.requests.recv_timeout(Duration::from_secs(9)).unwrap()
    }
}

fn read_request(stream: &mut rustls::StreamOwned<rustls::ServerConnection, TcpStream>) -> Request {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    reader.read_line(&mut line).unwrap();
    assert_eq!(line.trim(), "POST /api/device/update-events HTTP/1.1");
    let mut headers = std::collections::HashMap::new();
    loop {
        line.clear();
        reader.read_line(&mut line).unwrap();
        if line.trim().is_empty() {
            break;
        }
        let (name, value) = line.trim().split_once(':').unwrap();
        headers.insert(name.to_ascii_lowercase(), value.trim().to_owned());
    }
    assert_eq!(headers["user-agent"], "CarrotPilot-RoadViewer/1.0");
    assert_eq!(headers["x-rv-device"], TEST_DEVICE);
    assert!(headers["x-rv-signature"].len() == 64);
    let mut data = vec![0; headers["content-length"].parse().unwrap()];
    reader.read_exact(&mut data).unwrap();
    assert!(data.len() <= 2048);
    Request {
        when: Instant::now(),
        timestamp: headers.remove("x-rv-timestamp").unwrap(),
        nonce: headers.remove("x-rv-nonce").unwrap(),
        event: serde_json::from_slice(&data).unwrap(),
    }
}

struct Fixture {
    _dir: tempfile::TempDir,
    root: PathBuf,
    staging: PathBuf,
    credentials: PathBuf,
    stop: Arc<AtomicBool>,
    synchronized: Arc<AtomicBool>,
    jump: Arc<AtomicU64>,
    sender: Option<thread::JoinHandle<()>>,
}

impl Fixture {
    fn new() -> Self {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("openpilot");
        let staging = notify::staging(&root);
        fs::create_dir(&root).unwrap();
        fs::create_dir(&staging).unwrap();
        let credentials = dir.path().join("pairing.json");
        Self {
            _dir: dir,
            root,
            staging,
            credentials,
            stop: Arc::new(AtomicBool::new(false)),
            synchronized: Arc::new(AtomicBool::new(true)),
            jump: Arc::new(AtomicU64::new(0)),
            sender: None,
        }
    }

    fn pair(&self, origin: &str, device: &str, secret_byte: &str) {
        let temp = self.credentials.with_extension("tmp");
        fs::write(
            &temp,
            json!({
                "url": origin, "device_id": device, "device_secret": secret_byte.repeat(64),
            })
            .to_string(),
        )
        .unwrap();
        fs::rename(temp, &self.credentials).unwrap();
    }

    fn start(&mut self, server: &Fake) {
        let (root, credentials, client) = (
            self.root.clone(),
            self.credentials.clone(),
            server.client.clone(),
        );
        let (stop, synchronized, jump) = (
            self.stop.clone(),
            self.synchronized.clone(),
            self.jump.clone(),
        );
        self.sender = Some(thread::spawn(move || {
            run_with(root, true, &stop, &credentials, client, || {
                let now = notify::unix_seconds() + jump.load(Ordering::Relaxed);
                (now, synchronized.load(Ordering::Relaxed).then_some(now))
            });
        }));
    }

    fn wait_for_bound(&self) {
        eventually(|| {
            self.staging
                .join(notify::DIRECTORY)
                .join("state.json")
                .is_file()
        });
    }

    fn send(&self, kind: Kind) {
        let producer = Producer::new(self.staging.clone(), Trigger::CarrotWeb);
        producer.emit(kind);
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.sender.take() {
            thread.join().unwrap();
        }
    }
}

fn eventually(check: impl Fn() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !check() {
        assert!(Instant::now() < deadline, "condition timed out");
        thread::sleep(Duration::from_millis(20));
    }
}

#[test]
fn stale_timestamp_retries_immediately_after_a_clock_jump() {
    let server = Fake::new(vec![
        Reply::Status(401, r#"{"error":"stale_timestamp"}"#),
        Reply::Status(200, r#"{"accepted":false}"#),
    ]);
    let mut fixture = Fixture::new();
    fixture.pair(&server.origin, TEST_DEVICE, "a");
    fixture.synchronized.store(false, Ordering::Relaxed);
    fixture.start(&server);
    fixture.wait_for_bound();
    let mut signal = Observation::new(Kind::Prepare, Trigger::CarrotWeb);
    signal.attempt = Some("clock-test".into());
    signal.timestamp = None;
    signal.send(&fixture.staging);
    assert!(server
        .requests
        .recv_timeout(Duration::from_millis(650))
        .is_err());

    fixture.synchronized.store(true, Ordering::Relaxed);
    let first = server.next();
    fixture.jump.store(90, Ordering::Relaxed);
    let second = server.next();
    assert!(second.when.duration_since(first.when) < Duration::from_secs(2));
    assert_eq!(first.event, second.event);
    assert!(first.event["timestamp"].is_null());
    assert_ne!(first.nonce, second.nonce);
    assert_ne!(first.timestamp, second.timestamp);
    let index = fixture.staging.join(notify::DIRECTORY).join("state.json");
    eventually(|| {
        fs::read(&index)
            .ok()
            .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
            .is_some_and(|state| state["entries"].as_array().is_some_and(Vec::is_empty))
    });
}

#[test]
fn lost_ack_server_errors_retry_after_timeout_and_duplicate_ack() {
    let server = Fake::new(vec![
        Reply::Dropped,
        Reply::Status(409, r#"{"error":"nonce_replayed"}"#),
        Reply::Limited,
        Reply::Stalled,
        Reply::Status(500, "{}"),
        Reply::Status(200, r#"{"accepted":false}"#),
    ]);
    let mut fixture = Fixture::new();
    fixture.pair(&server.origin, TEST_DEVICE, "a");
    fixture.start(&server);
    fixture.wait_for_bound();
    fixture.send(Kind::Prepare);
    let requests: Vec<_> = (0..6).map(|_| server.next()).collect();
    for pair in requests.windows(2) {
        assert_eq!(pair[0].event, pair[1].event);
        assert_ne!(pair[0].nonce, pair[1].nonce);
    }
    assert!(requests[3].when.duration_since(requests[2].when) >= Duration::from_secs(2));
    let timeout_and_retry = requests[4].when.duration_since(requests[3].when);
    assert!((Duration::from_secs(3)..Duration::from_secs(5)).contains(&timeout_and_retry));
}

#[test]
fn invalid_signature_and_forbidden_wait_for_pairing_rotation() {
    let server = Fake::new(vec![
        Reply::Status(401, r#"{"error":"invalid_signature"}"#),
        Reply::Status(403, "{}"),
        Reply::Status(200, "{}"),
    ]);
    let mut fixture = Fixture::new();
    fixture.pair(&server.origin, TEST_DEVICE, "a");
    fixture.start(&server);
    fixture.wait_for_bound();
    fixture.send(Kind::Prepare);
    let first = server.next();
    assert!(server
        .requests
        .recv_timeout(Duration::from_millis(700))
        .is_err());
    fixture.pair(&server.origin, TEST_DEVICE, "b");
    let second = server.next();
    assert!(server
        .requests
        .recv_timeout(Duration::from_millis(700))
        .is_err());
    fixture.pair(&server.origin, TEST_DEVICE, "c");
    let third = server.next();
    assert_eq!(first.event, second.event);
    assert_eq!(first.event, third.event);
}

#[test]
fn missing_endpoint_keeps_events_and_redirects_are_not_followed() {
    let server = Fake::new(vec![Reply::Redirect, Reply::Status(404, "{}")]);
    let mut fixture = Fixture::new();
    fixture.pair(&server.origin, TEST_DEVICE, "a");
    fixture.start(&server);
    fixture.wait_for_bound();
    fixture.send(Kind::Prepare);
    let first = server.next();
    let second = server.next();
    assert_eq!(first.event, second.event);
    let request = fs::read_dir(fixture.staging.join(notify::DIRECTORY))
        .unwrap()
        .flatten()
        .any(|entry| entry.file_name().to_string_lossy().starts_with("event-"));
    assert!(request);
}

#[test]
fn pending_after_counts_down_and_requests_are_spaced() {
    let server = Fake::new(vec![Reply::Status(200, "{}"); 5]);
    let mut fixture = Fixture::new();
    fixture.synchronized.store(false, Ordering::Relaxed);
    fixture.pair(&server.origin, TEST_DEVICE, "a");
    fixture.start(&server);
    fixture.wait_for_bound();
    for _ in 0..5 {
        fixture.send(Kind::Prepare);
    }
    let directory = fixture.staging.join(notify::DIRECTORY);
    eventually(|| {
        fs::read_dir(&directory)
            .unwrap()
            .flatten()
            .filter(|entry| entry.file_name().to_string_lossy().starts_with("event-"))
            .count()
            == 5
    });
    fixture.synchronized.store(true, Ordering::Relaxed);
    let events: Vec<_> = (0..5).map(|_| server.next()).collect();
    assert!(events[4].when.duration_since(events[0].when) >= Duration::from_secs(1));
    for (index, item) in events.iter().enumerate() {
        assert_eq!(item.event["pending_after"], 4 - index);
        if index > 0 {
            let spacing = item.when.duration_since(events[index - 1].when);
            assert!(spacing >= Duration::from_millis(230), "{spacing:?}");
        }
    }
}

#[test]
fn absent_corrupt_and_changed_pairing_cannot_receive_old_events() {
    let old = Fake::new(vec![Reply::Status(200, "{}")]);
    let new = Fake::new(vec![Reply::Status(200, "{}")]);
    // Use a client which would fail TLS for the old origin but the queue must
    // switch bindings before any requests can be attempted.
    let mut fixture = Fixture::new();
    fixture.synchronized.store(false, Ordering::Relaxed);
    fixture.start(&new);
    fixture.send(Kind::Prepare);
    assert!(new
        .requests
        .recv_timeout(Duration::from_millis(300))
        .is_err());
    fs::write(&fixture.credentials, b"malformed").unwrap();
    fixture.send(Kind::Prepare);
    assert!(new
        .requests
        .recv_timeout(Duration::from_millis(300))
        .is_err());
    fixture.pair(&old.origin, TEST_DEVICE, "a");
    fixture.wait_for_bound();
    fixture.send(Kind::Prepare);
    let queue = fixture.staging.join(notify::DIRECTORY);
    eventually(|| queue.join("event-1-1.json").is_file());
    fixture.pair(&new.origin, TEST_DEVICE, "b");
    eventually(|| !queue.join("event-1-1.json").exists());
    fixture.synchronized.store(true, Ordering::Relaxed);
    fixture.send(Kind::Prepare);
    assert_eq!(new.next().event["update_generation"], 2);
    assert!(old.requests.try_recv().is_err());
}

#[test]
fn retry_deadlines_keep_clock_and_pairing_classes_independent() {
    let now = Instant::now();
    let mut retry = Retry::new(now);
    let stale = DiagResult {
        status: 401,
        error: "stale_timestamp".into(),
        ..Default::default()
    };
    for seconds in [5, 10, 20, 60, 60] {
        retry.record(now, &stale, None);
        assert_eq!(retry.until, now + Duration::from_secs(seconds));
    }
    for status in [401, 403, 404] {
        retry.record(
            now,
            &DiagResult {
                status,
                ..Default::default()
            },
            None,
        );
        assert_eq!(retry.until, now + Duration::from_secs(600));
        retry.wake(Hold::Clock, now);
        retry.wake(Hold::Network, now);
        assert_eq!(retry.until, now + Duration::from_secs(600));
    }
}

#[test]
fn reconstructs_trial_and_both_rollback_triggers_from_real_git_checkouts() {
    for (reason, trigger) in [
        ("returned by hand", "manual_rollback"),
        (
            "the updated version stopped while starting (exit 7)",
            "automatic_rollback",
        ),
    ] {
        let fixture = Fixture::new();
        let run_git = |root: &Path, args: &[&str]| {
            let result = Command::new("git")
                .args(args)
                .current_dir(root)
                .output()
                .unwrap();
            assert!(result.status.success());
            String::from_utf8(result.stdout).unwrap().trim().to_owned()
        };
        run_git(&fixture.root, &["init", "-q"]);
        let commit = |message| {
            run_git(
                &fixture.root,
                &[
                    "-c",
                    "user.name=test",
                    "-c",
                    "user.email=test@example.invalid",
                    "commit",
                    "--allow-empty",
                    "-qm",
                    message,
                ],
            )
        };
        commit("before");
        let previous = run_git(&fixture.root, &["rev-parse", "HEAD"]);
        commit("after");
        let target = run_git(&fixture.root, &["rev-parse", "HEAD"]);
        let id = Identity {
            previous,
            target,
            nonce: "abc123".into(),
        };
        let markers = Markers::new(fixture.root.clone(), fixture.staging.clone());
        let directory = fixture.staging.join(notify::DIRECTORY);
        private_directory(&directory).unwrap();
        let mut queue = Outbox::open(directory.clone()).unwrap();
        queue
            .bind(
                &Binding {
                    origin: "https://test.invalid".into(),
                    device: TEST_DEVICE.into(),
                },
                &[],
            )
            .unwrap();
        let finalized = fixture.staging.join("finalized");
        fs::create_dir(&finalized).unwrap();
        let ready = json!({"schema":1,"previous_commit":id.previous,"target_commit":id.target,"nonce":id.nonce});
        fs::write(
            finalized.join(".runtime-update-ready.json"),
            ready.to_string(),
        )
        .unwrap();
        fs::write(finalized.join(".overlay_consistent"), b"").unwrap();
        run_git(&fixture.root, &["checkout", "--detach", &id.previous]);
        for event in markers.recover(queue.tracked()).unwrap() {
            queue.add(event, true, Some(2)).unwrap();
        }
        fs::remove_dir_all(finalized).unwrap();
        run_git(&fixture.root, &["checkout", "--detach", &id.target]);
        let trial = fixture.staging.join(".update-trial");
        let backup = fixture.staging.join(format!("old_openpilot.{}", id.nonce));
        fs::write(
            &trial,
            format!(
                "backup={}\nprevious={}\ntarget={}\n",
                backup.display(),
                id.previous,
                id.target
            ),
        )
        .unwrap();
        for event in markers.recover(queue.tracked()).unwrap() {
            queue.add(event, true, Some(3)).unwrap();
        }
        let last = trial.with_file_name(".update-last");
        fs::rename(&trial, &last).unwrap();
        for event in markers.recover(queue.tracked()).unwrap() {
            queue.add(event, true, Some(4)).unwrap();
        }
        drop(queue);
        let mut queue = Outbox::open(directory).unwrap();
        // Emulate the unchanged rollback script's post-exchange state.
        let rejected = fixture.staging.join(format!("rejected-{}", id.target));
        run_git(
            &fixture.staging,
            &[
                "clone",
                "-q",
                fixture.root.to_str().unwrap(),
                rejected.to_str().unwrap(),
            ],
        );
        run_git(&rejected, &["checkout", "--detach", &id.target]);
        fs::write(
            rejected.join(".runtime-update-ready.json"),
            ready.to_string(),
        )
        .unwrap();
        fs::write(rejected.join("reason.txt"), reason).unwrap();
        run_git(&fixture.root, &["checkout", "--detach", &id.previous]);
        fs::remove_file(last).unwrap();
        for _ in 0..2 {
            for event in markers.recover(queue.tracked()).unwrap() {
                queue.add(event, true, Some(5)).unwrap();
            }
        }
        let mut events: Vec<Value> = Vec::new();
        while let Some(body) = queue.next_body().unwrap() {
            events.push(serde_json::from_slice(&body).unwrap());
            queue.acknowledge().unwrap();
        }
        assert_eq!(events.len(), 6);
        let phases: Vec<_> = events
            .iter()
            .map(|event| event["phase"].as_str().unwrap())
            .collect();
        assert_eq!(
            phases,
            [
                "prepared",
                "exchange",
                "stabilize",
                "stabilize",
                "rollback",
                "rollback"
            ]
        );
        assert!(events
            .iter()
            .all(|event| event["update_id"] == events[0]["update_id"]));
        assert_eq!(events[5]["trigger"], trigger);
        assert_eq!(events[5]["running_sha"], id.previous);
    }
}

#[test]
fn unavailable_or_full_notification_socket_returns_immediately() {
    let fixture = Fixture::new();
    let producer = Producer::new(fixture.staging.clone(), Trigger::Boot);
    let start = Instant::now();
    for _ in 0..100 {
        producer.emit(Kind::Prepare);
    }
    let owner = Owner::acquire(&fixture.staging.join(notify::DIRECTORY)).unwrap();
    for _ in 0..1000 {
        producer.emit(Kind::Download);
    }
    assert!(start.elapsed() < Duration::from_secs(1));
    let mut bytes = [0; notify::MAX_SIGNAL_BYTES];
    let mut received = 0;
    while owner.socket.recv(&mut bytes).is_ok() {
        received += 1;
    }
    assert!((1..1000).contains(&received));
    drop(owner);
    fs::remove_file(fixture.staging.join(notify::DIRECTORY).join(notify::SOCKET)).unwrap();
    fs::write(
        fixture.staging.join(notify::DIRECTORY).join(notify::SOCKET),
        b"bad socket",
    )
    .unwrap();
    producer.emit(Kind::Verify);
    let mut partial = producer.event(Kind::Download);
    partial.component = Some(Component::Installer);
    assert!(observed_sample(&partial).is_none());
}
