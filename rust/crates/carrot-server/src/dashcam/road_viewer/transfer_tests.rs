use super::*;
use http_body_util::{BodyExt, Full};
use hyper::body::{Bytes, Incoming};
use sha2::{Digest, Sha256};
use std::collections::HashMap;

const MIB: usize = 1024 * 1024;
const ROUTE: &str = "2026-12-01--10-00-00";
const UPLOADS: &str = "/api/device/uploads";

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Streaming,
    Reject,
    Omit,
}

#[derive(Default)]
struct Trace {
    begins: Vec<(u64, bool, String)>,
    chunks: Vec<(u64, usize, usize)>,
    status_requests: usize,
    deleted: usize,
    finished: Vec<u64>,
    gateway_errors: usize,
    sessions: HashMap<String, Session>,
}

struct Session {
    batch_id: String,
    segment: u64,
    received: usize,
    streaming: bool,
}

struct Peer {
    mode: Mode,
    content: Vec<u8>,
    sha: String,
    scenario: Scenario,
    put_started: Notify,
    put_release: Notify,
    trace: Mutex<Trace>,
}

#[derive(Clone, Copy, PartialEq)]
enum Scenario {
    Normal,
    StaleOnce,
    Recovery,
    Restart,
    Cancel,
    // The first PUT gets a non-JSON 502 page from a gateway.
    Gateway,
    // Every PUT gets a non-JSON 502 page.
    GatewayDown,
}

const GATEWAY_PAGE: &str = "<html><body><h1>502 Bad Gateway</h1></body></html>";

impl Peer {
    async fn reply(&self, request: Request<Incoming>) -> (StatusCode, Json) {
        let (parts, body) = request.into_parts();
        let body = body.collect().await.unwrap().to_bytes();
        let ok = StatusCode::OK;
        if parts.uri.path() == UPLOADS {
            assert_eq!(parts.method, Method::POST);
            let manifest: Json = serde_json::from_slice(&body).unwrap();
            let segment = manifest["segments"][0]["segment"].as_u64().unwrap();
            let file = &manifest["segments"][0]["files"][0];
            assert_eq!(file["kind"], "rlog.zst");
            assert_eq!(file["size"], self.content.len());
            let streaming = parts.headers.get("X-RV-Checksum").is_some();
            if streaming {
                assert_eq!(parts.headers["X-RV-Checksum"], client::STREAM);
                assert!(file["sha256"].is_null());
            } else {
                assert_eq!(file["sha256"], self.sha);
            }
            let mut trace = self.trace.lock().unwrap();
            let batch_id = manifest["batch_id"].as_str().unwrap().to_owned();
            trace.begins.push((segment, streaming, batch_id.clone()));
            if self.scenario == Scenario::StaleOnce && trace.begins.len() == 1 {
                return (StatusCode::UNAUTHORIZED, json!({"error":"stale_timestamp"}));
            }
            if streaming && self.mode == Mode::Reject {
                return (StatusCode::BAD_REQUEST, json!({"error":"invalid_file"}));
            }
            let id = trace
                .sessions
                .iter()
                .find(|(_, session)| session.batch_id == batch_id)
                .map(|(id, _)| id.clone())
                .unwrap_or_else(|| format!("{:032x}", trace.begins.len()));
            let session = trace.sessions.entry(id.clone()).or_insert(Session {
                batch_id,
                segment,
                received: 0,
                streaming,
            });
            let mut reply = self.offsets(session);
            reply["id"] = json!(id);
            reply["token"] = json!("fixture");
            reply["chunk_size"] = json!(client::MAX_CHUNK);
            if streaming && self.mode == Mode::Streaming {
                reply["checksum_mode"] = json!(client::STREAM);
            }
            return (ok, reply);
        }

        let (id, suffix) = parts.uri.path()[UPLOADS.len() + 1..]
            .split_once('/')
            .unwrap_or((&parts.uri.path()[UPLOADS.len() + 1..], ""));
        if parts.method == Method::PUT {
            let offset: usize = parts
                .uri
                .query()
                .unwrap()
                .strip_prefix("offset=")
                .unwrap()
                .parse()
                .unwrap();
            assert_eq!(suffix, "files/0");
            assert!(!body.is_empty() && body.len() <= client::MAX_CHUNK);
            assert_eq!(body[..], self.content[offset..offset + body.len()]);
            if self.scenario == Scenario::Cancel {
                self.put_started.notify_one();
                self.put_release.notified().await;
            }
            let mut trace = self.trace.lock().unwrap();
            if self.scenario == Scenario::GatewayDown
                || (self.scenario == Scenario::Gateway && trace.gateway_errors == 0)
            {
                trace.gateway_errors += 1;
                return (StatusCode::BAD_GATEWAY, Json::String(GATEWAY_PAGE.into()));
            }
            let session = trace.sessions.get_mut(id).unwrap();
            assert_eq!(offset, session.received);
            let segment = session.segment;
            // The receiver accepted only part of this PUT. The sender must
            // query the offset and reconstruct the digest for that prefix.
            let partial = self.scenario == Scenario::Recovery && segment == 1 && offset == 0;
            session.received += if partial {
                body.len() / 2 + 17
            } else {
                body.len()
            };
            let received = session.received;
            trace.chunks.push((segment, offset, body.len()));
            return if partial {
                (StatusCode::CONFLICT, json!({"error":"offset_conflict"}))
            } else if self.scenario == Scenario::Restart && offset == 0 {
                (StatusCode::BAD_REQUEST, json!({"error":"invalid_chunk"}))
            } else {
                (ok, json!({"received":received}))
            };
        }

        let mut trace = self.trace.lock().unwrap();
        match parts.method {
            Method::GET => {
                trace.status_requests += 1;
                (ok, self.offsets(&trace.sessions[id]))
            }
            Method::DELETE => {
                trace.sessions.remove(id).unwrap();
                trace.deleted += 1;
                (ok, json!({"deleted":id}))
            }
            Method::POST => {
                assert_eq!(suffix, "finish");
                let session = trace.sessions.remove(id).unwrap();
                assert_eq!(session.received, self.content.len());
                if session.streaming {
                    let finish: Json = serde_json::from_slice(&body).unwrap();
                    assert_eq!(finish, json!({"sha256":[self.sha]}));
                } else {
                    assert!(body.is_empty());
                }
                trace.finished.push(session.segment);
                (
                    ok,
                    json!({
                        "logs":[{"content_hashes":{"rlog.zst":{"sha256":self.sha}}}],
                        "updated":[], "duplicates":[]
                    }),
                )
            }
            method => panic!("unexpected method {method}"),
        }
    }

    fn offsets(&self, session: &Session) -> Json {
        json!({"files":[{
            "name":format!("{ROUTE}--{}--rlog.zst", session.segment),
            "index":0, "size":self.content.len(), "received":session.received
        }]})
    }
}

struct Fixture {
    _temp: tempfile::TempDir,
    peer: Arc<Peer>,
    service: Arc<Service>,
    uploads: Arc<Uploads>,
    server: JoinHandle<()>,
    selection: Json,
}

impl Fixture {
    fn new(mode: Mode, count: usize, size: usize, scenario: Scenario) -> Self {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("segments");
        let state = temp.path().join("state");
        let socket = temp.path().join("peer.sock");
        let content: Vec<_> = (0..size).map(|i| (i % 251) as u8).collect();
        let segments: Vec<_> = (0..count).map(|i| format!("{ROUTE}--{i}")).collect();
        for segment in &segments {
            std::fs::create_dir_all(root.join(segment)).unwrap();
            std::fs::write(root.join(segment).join("rlog.zst"), &content).unwrap();
        }
        let credentials: Credentials = serde_json::from_value(json!({
            "url":"https://localhost", "device_id":"1".repeat(32), "device_secret":"2".repeat(64)
        }))
        .unwrap();
        credentials
            .save(&state.join("road_viewer_secret.json"))
            .unwrap();

        let peer = Arc::new(Peer {
            mode,
            sha: hex::encode(Sha256::digest(&content)),
            content,
            scenario,
            put_started: Notify::new(),
            put_release: Notify::new(),
            trace: Mutex::default(),
        });
        let listener = UnixListener::bind(&socket).unwrap();
        let acceptor = test_acceptor();
        let remote = Arc::clone(&peer);
        let server = tokio::spawn(async move {
            let mut connections = JoinSet::new();
            loop {
                tokio::select! {
                    Some(result) = connections.join_next(), if !connections.is_empty() => {
                        result.unwrap();
                    }
                    socket = listener.accept() => {
                        let (stream, _) = socket.unwrap();
                        let (acceptor, peer) = (acceptor.clone(), Arc::clone(&remote));
                        connections.spawn(async move {
                            let stream = acceptor.accept(stream).await.unwrap();
                            let handler = service_fn(move |request| {
                                let peer = Arc::clone(&peer);
                                async move {
                                    let (status, body) = peer.reply(request).await;
                                    let body = match body {
                                        Json::String(page) => page,
                                        body => body.to_string(),
                                    };
                                    let mut response = Response::new(Full::new(Bytes::from(body)));
                                    *response.status_mut() = status;
                                    Ok::<_, Infallible>(response)
                                }
                            });
                            let _ = hyper::server::conn::http1::Builder::new()
                                .serve_connection(TokioIo::new(stream), handler)
                                .await;
                        });
                    }
                }
            }
        });
        let uploads = Uploads::for_test(root.clone(), root.join("unused-worker"), None);
        let mut service = Service::new(root, state, Arc::clone(&uploads));
        Arc::get_mut(&mut service).unwrap().test_client = Some(test_transport(socket));
        Self {
            _temp: temp,
            peer,
            service,
            uploads,
            server,
            selection: json!({"segments":segments}),
        }
    }

    async fn start(&self, retry_id: Option<&str>) -> String {
        let mut selection = self.selection.clone();
        if let Some(id) = retry_id {
            selection["retry_job_id"] = json!(id);
        }
        let (status, started) = self.service.operate("start", &selection).await.unwrap();
        assert_eq!(status, StatusCode::OK);
        started["job_id"].as_str().unwrap().to_owned()
    }

    async fn result(&self) -> Json {
        let (id, task) = self.service.control.lock().await.active.take().unwrap();
        // GatewayDown waits through six backoffs (31.5 s) before failing.
        tokio::time::timeout(Duration::from_secs(60), task)
            .await
            .unwrap()
            .unwrap();
        let snapshot = self.uploads.snapshot(id).await.unwrap().encode().unwrap();
        serde_json::from_str::<Json>(&snapshot).unwrap()["result"].clone()
    }
}

impl Fixture {
    async fn snapshot(&self, id: &str) -> Json {
        let snapshot = self
            .uploads
            .snapshot(id.to_owned())
            .await
            .unwrap()
            .encode()
            .unwrap();
        serde_json::from_str(&snapshot).unwrap()
    }

    fn assert_masked(&self, log: &str) {
        let temp = self._temp.path().to_string_lossy().into_owned();
        for secret in [
            "fixture",
            "https://",
            "Bearer",
            "X-RV-",
            "device_secret",
            &"2".repeat(64),
            &format!("{:032x}", 1),
            &temp,
        ] {
            assert!(!log.contains(secret), "{secret} in {log}");
        }
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.server.abort();
    }
}

#[tokio::test]
async fn streams_both_segments_and_reuses_fast_chunks_after_the_first_file() {
    let fixture = Fixture::new(Mode::Streaming, 2, 9 * MIB + 31, Scenario::Recovery);
    fixture.start(None).await;
    let result = fixture.result().await;
    assert_eq!(result["uploaded"], 2, "{result}");
    assert_eq!(result["unconfirmed_files"], 0);
    let trace = fixture.peer.trace.lock().unwrap();
    let begins: Vec<_> = trace
        .begins
        .iter()
        .map(|(segment, stream, _)| (*segment, *stream))
        .collect();
    assert_eq!(begins, [(0, true), (1, true)]);
    assert_eq!(trace.finished, [0, 1]);
    let chunks: Vec<_> = trace
        .chunks
        .iter()
        .filter(|(segment, _, _)| *segment == 1)
        .copied()
        .collect();
    assert_eq!(chunks[0], (1, 0, 8 * MIB));
    assert_eq!(chunks[1], (1, 4 * MIB + 17, 4 * MIB));
    assert_eq!(trace.status_requests, 1);
}

#[tokio::test]
async fn falls_back_once_for_legacy_rejection_or_missing_mode() {
    for mode in [Mode::Reject, Mode::Omit] {
        let fixture = Fixture::new(mode, 2, 1234, Scenario::Normal);
        fixture.start(None).await;
        let result = fixture.result().await;
        assert_eq!(result["uploaded"], 2, "{result}");
        assert_eq!(result["unconfirmed_files"], 0);
        let trace = fixture.peer.trace.lock().unwrap();
        let begins: Vec<_> = trace
            .begins
            .iter()
            .map(|(segment, stream, _)| (*segment, *stream))
            .collect();
        assert_eq!(begins, [(0, true), (0, false), (1, false)]);
        assert_ne!(trace.begins[0].2, trace.begins[1].2);
        assert_eq!(trace.deleted, usize::from(mode == Mode::Omit));
        assert_eq!(trace.finished, [0, 1]);
        assert!(trace.sessions.is_empty());
    }
}

#[tokio::test]
async fn cancel_releases_the_streaming_session_without_finishing() {
    let fixture = Fixture::new(Mode::Streaming, 1, 2 * MIB, Scenario::Cancel);
    let id = fixture.start(None).await;
    tokio::time::timeout(Duration::from_secs(5), fixture.peer.put_started.notified())
        .await
        .unwrap();
    fixture.uploads.cancel(id).await.unwrap();
    fixture.peer.put_release.notify_one();
    let result = fixture.result().await;
    assert_eq!(result["canceled"], true, "{result}");
    let trace = fixture.peer.trace.lock().unwrap();
    assert_eq!(trace.chunks, [(0, 0, MIB)]);
    assert_eq!(trace.deleted, 1);
    assert!(trace.sessions.is_empty());
    assert!(trace.finished.is_empty());
}

#[tokio::test]
async fn restarting_a_job_hashes_the_remote_prefix_including_eof() {
    for size in [MIB, MIB + 17] {
        let fixture = Fixture::new(Mode::Streaming, 1, size, Scenario::Restart);
        let id = fixture.start(None).await;
        let failed = fixture.result().await;
        assert_eq!(failed["error"], "invalid_chunk");
        assert_eq!(failed["retry_job_id"], id);

        fixture.start(Some(&id)).await;
        let result = fixture.result().await;
        assert_eq!(result["uploaded"], 1, "{result}");
        assert_eq!(result["unconfirmed_files"], 0);
        let trace = fixture.peer.trace.lock().unwrap();
        assert_eq!(trace.begins.len(), 2);
        assert_eq!(trace.begins[0], trace.begins[1]);
        assert_eq!(trace.chunks[0], (0, 0, MIB));
        if size > MIB {
            assert_eq!(trace.chunks[1..], [(0, MIB, 17)]);
        } else {
            assert_eq!(trace.chunks.len(), 1);
        }
        assert_eq!(trace.finished, [0]);
    }
}

#[tokio::test]
async fn gateway_html_502_is_retried_once_and_logged_masked() {
    let fixture = Fixture::new(Mode::Streaming, 1, 2 * MIB, Scenario::Gateway);
    let id = fixture.start(None).await;
    let mut retry = None;
    for _ in 0..300 {
        let snapshot = fixture.snapshot(&id).await;
        if snapshot["upload_retry"]["active"] == true {
            retry = Some(snapshot["upload_retry"].clone());
            break;
        }
        if snapshot["done"] == true {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        retry,
        Some(json!({"active":true,"attempt":1,"reason":"http","backoff_ms":500}))
    );
    let result = fixture.result().await;
    assert_eq!(result["uploaded"], 1, "{result}");
    assert_eq!(result["diagnostics"]["counts"]["http"], 1);
    assert_eq!(result["diagnostics"]["outcomes"]["not_delivered"], 1);
    let snapshot = fixture.snapshot(&id).await;
    assert!(snapshot.get("upload_retry").is_none(), "{snapshot}");
    let log = snapshot["log"].as_str().unwrap();
    let lines: Vec<_> = log
        .lines()
        .filter(|line| line.contains("put_fail "))
        .collect();
    assert_eq!(lines.len(), 1, "{log}");
    assert!(
        lines[0].starts_with(
            "road_viewer put_fail kind=http status=502 file=rlog chunk=1048576 offset=0 "
        ),
        "{log}"
    );
    assert!(lines[0].contains(" backoff_ms=500 recovery=not_delivered "));
    assert!(lines[0].ends_with(" host=localhost"), "{log}");
    assert!(log.contains("road_viewer put_fail_summary total=1 logged=1 http=1 host=localhost"));
    fixture.assert_masked(log);
    assert_eq!(fixture.peer.trace.lock().unwrap().gateway_errors, 1);
    assert_eq!(fixture.service.status()["state"], "connected");
}

#[tokio::test]
async fn gateway_html_502_gives_up_after_seven_puts_as_invalid_response() {
    let fixture = Fixture::new(Mode::Streaming, 1, 2 * MIB, Scenario::GatewayDown);
    let id = fixture.start(None).await;
    let result = fixture.result().await;
    assert_eq!(result["error"], "invalid_response", "{result}");
    assert_eq!(result["diagnostics"]["counts"]["http"], 7);
    assert_eq!(result["diagnostics"]["outcomes"]["not_delivered"], 6);
    {
        let trace = fixture.peer.trace.lock().unwrap();
        assert_eq!(trace.gateway_errors, 7);
        assert_eq!(trace.status_requests, 6);
        assert!(trace.chunks.is_empty());
    }
    let snapshot = fixture.snapshot(&id).await;
    assert!(snapshot.get("upload_retry").is_none(), "{snapshot}");
    let log = snapshot["log"].as_str().unwrap();
    let lines: Vec<_> = log
        .lines()
        .filter(|line| line.contains("put_fail "))
        .collect();
    assert_eq!(lines.len(), 7, "{log}");
    assert!(lines[..6]
        .iter()
        .all(|line| line.contains("status=502") && line.contains("recovery=not_delivered")));
    assert!(
        lines[6].contains("backoff_ms=- recovery=- recovery_ms=- "),
        "{log}"
    );
    fixture.assert_masked(log);
    // The final code is unchanged, so the connection state stays connected.
    assert_eq!(fixture.service.status()["state"], "connected");
}

#[tokio::test]
async fn stalled_put_still_refreshes_the_window_speed() {
    let fixture = Fixture::new(Mode::Streaming, 1, 2 * MIB, Scenario::Cancel);
    let id = fixture.start(None).await;
    tokio::time::timeout(Duration::from_secs(5), fixture.peer.put_started.notified())
        .await
        .unwrap();
    // No PUT completes; only the progress tick can move the 3 s window.
    tokio::time::sleep(Duration::from_millis(3600)).await;
    let snapshot = fixture.snapshot(&id).await;
    assert_eq!(snapshot["window_bytes_per_second"], 0, "{snapshot}");
    assert_eq!(snapshot["bytes_per_second"], 0, "{snapshot}");
    fixture.uploads.cancel(id).await.unwrap();
    fixture.peer.put_release.notify_one();
    let result = fixture.result().await;
    assert_eq!(result["canceled"], true, "{result}");
}

#[tokio::test]
async fn clock_recovery_preserves_pairing_and_retries_the_same_batch() {
    let fixture = Fixture::new(Mode::Streaming, 1, MIB, Scenario::StaleOnce);
    let service = &fixture.service;
    service.set_error(Some(client::STALE_TIMESTAMP));
    let boot = service.status_at(std::time::UNIX_EPOCH);
    assert_eq!(boot["error"], "stale_timestamp");
    assert_eq!(service.status()["error"], "");
    assert_eq!(service.status()["state"], "connected");
    fixture.start(None).await;
    let result = fixture.result().await;
    assert_eq!(result["uploaded"], 1, "{result}");
    let trace = fixture.peer.trace.lock().unwrap();
    assert_eq!(trace.begins.len(), 2);
    assert_eq!(trace.begins[0], trace.begins[1]);
    assert_eq!(trace.finished, [0]);
    service.set_error(Some(Fault("invalid_signature")));
    assert_eq!(service.status()["state"], "authentication_failed");
    assert!(!Fault("invalid_signature").transient());
}
