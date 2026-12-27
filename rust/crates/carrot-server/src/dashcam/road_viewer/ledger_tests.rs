use super::*;
use http_body_util::{BodyExt, Full};
use hyper::service::service_fn;
use hyper_util::rt::TokioIo;
use sha2::{Digest, Sha256};
use std::{collections::HashMap, convert::Infallible, time::Duration};
use tokio::{net::UnixListener, task::JoinSet};
use tokio_rustls::rustls::pki_types::{pem::PemObject, CertificateDer, PrivateKeyDer};

const ROAD: &str = "2026-12-01--10-00-00";

struct Upload {
    index: u64,
    files: Vec<Json>,
    contents: Vec<Vec<u8>>,
}

#[derive(Default)]
struct Receiver {
    uploads: HashMap<String, Upload>,
    requests: Vec<(u64, String)>,
    fail_segment: Option<u64>,
    chunk_size: Option<usize>,
    duplicate_video_differs: Option<bool>,
}

impl Receiver {
    fn request(&mut self, method: Method, uri: hyper::Uri, body: &[u8]) -> (StatusCode, Json) {
        if uri.path() == "/api/device/uploads" {
            assert_eq!(method, Method::POST);
            let manifest: Json = serde_json::from_slice(body).unwrap();
            let selected = &manifest["segments"][0];
            let index = selected["segment"].as_u64().unwrap();
            let files = selected["files"].as_array().unwrap().clone();
            assert!(files.iter().any(|file| file["kind"] == "rlog.zst"));
            let id = format!("{:032x}", self.uploads.len());
            let offsets: Vec<_> = files.iter().enumerate().map(|(i, file)| {
                let kind = file["kind"].as_str().unwrap();
                json!({"name":format!("{ROAD}--{index}--{kind}"),"index":i,"size":file["size"],"received":0})
            }).collect();
            let contents = vec![Vec::new(); files.len()];
            self.uploads.insert(
                id.clone(),
                Upload {
                    index,
                    files,
                    contents,
                },
            );
            return (
                StatusCode::CREATED,
                json!({"id":id,"token":"fixture","chunk_size":self.chunk_size.unwrap_or(256),"checksum_mode":client::STREAM,"files":offsets}),
            );
        }
        let tail = uri.path().strip_prefix("/api/device/uploads/").unwrap();
        let (id, operation) = tail.split_once('/').unwrap();
        let upload = self.uploads.get_mut(id).unwrap();
        if method == Method::PUT {
            let index: usize = operation.strip_prefix("files/").unwrap().parse().unwrap();
            let offset: usize = uri
                .query()
                .unwrap()
                .strip_prefix("offset=")
                .unwrap()
                .parse()
                .unwrap();
            let data = &mut upload.contents[index];
            assert_eq!(data.len(), offset);
            data.extend_from_slice(body);
            self.requests.push((
                upload.index,
                upload.files[index]["kind"].as_str().unwrap().into(),
            ));
            return (StatusCode::OK, json!({"received":data.len()}));
        }
        assert_eq!((method, operation), (Method::POST, "finish"));
        if self.fail_segment == Some(upload.index) {
            return (StatusCode::BAD_REQUEST, json!({"error":"invalid_file"}));
        }
        let streaming = if body.is_empty() {
            Json::Null
        } else {
            serde_json::from_slice(body).unwrap()
        };
        let mut hashes = serde_json::Map::new();
        for (i, (file, data)) in upload.files.iter().zip(&upload.contents).enumerate() {
            assert_eq!(file["size"], data.len());
            let hash = hex::encode(Sha256::digest(data));
            let submitted = file["sha256"]
                .as_str()
                .or_else(|| streaming["sha256"][i].as_str());
            assert_eq!(submitted, Some(hash.as_str()));
            hashes.insert(
                file["kind"].as_str().unwrap().into(),
                json!({"sha256":hash}),
            );
        }
        let result = if let Some(differs) = self.duplicate_video_differs {
            json!({"logs":[],"updated":[],"duplicates":[{"id":"known-record","name":format!("{ROAD} / 구간 {}",upload.index),"video_differs":differs}]})
        } else if upload
            .files
            .iter()
            .any(|file| file["kind"] == "fcamera.hevc")
        {
            json!({"logs":[],"updated":[{"content_hashes":hashes}],"duplicates":[]})
        } else {
            json!({"logs":[{"content_hashes":hashes}],"updated":[],"duplicates":[]})
        };
        (StatusCode::CREATED, result)
    }
}

struct Fixture {
    temp: tempfile::TempDir,
    receiver: Arc<Mutex<Receiver>>,
    server: JoinHandle<()>,
    client: reqwest::Client,
}

impl Fixture {
    async fn new() -> Self {
        let temp = tempfile::tempdir().unwrap();
        let socket = temp.path().join("peer.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let tls = tokio_rustls::rustls::ServerConfig::builder_with_provider(Arc::new(
            tokio_rustls::rustls::crypto::ring::default_provider(),
        ))
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_no_client_auth()
        .with_single_cert(
            vec![CertificateDer::from_pem_slice(include_bytes!("test_tls/server.pem")).unwrap()],
            PrivateKeyDer::from_pem_slice(include_bytes!("test_tls/server.key")).unwrap(),
        )
        .unwrap();
        let receiver = Arc::new(Mutex::new(Receiver::default()));
        let fake = Arc::clone(&receiver);
        let acceptor = tokio_rustls::TlsAcceptor::from(Arc::new(tls));
        let server = tokio::spawn(async move {
            let mut connections = JoinSet::new();
            loop {
                tokio::select! {
                    Some(_) = connections.join_next(), if !connections.is_empty() => {}
                    accepted = listener.accept() => {
                        let (stream, _) = accepted.unwrap();
                        let acceptor = acceptor.clone();
                        let fake = Arc::clone(&fake);
                        connections.spawn(async move {
                            let stream = acceptor.accept(stream).await.unwrap();
                            let handler = service_fn(move |request: Request<hyper::body::Incoming>| {
                                let fake = Arc::clone(&fake);
                                async move {
                                    let (parts, body) = request.into_parts();
                                    let bytes = body.collect().await.unwrap().to_bytes();
                                    let (status, payload) = fake.lock().unwrap().request(parts.method, parts.uri, &bytes);
                                    Ok::<_, Infallible>(Response::builder().status(status).body(Full::new(hyper::body::Bytes::from(payload.to_string()))).unwrap())
                                }
                            });
                            let _ = hyper::server::conn::http1::Builder::new()
                                .serve_connection(TokioIo::new(stream), handler).await;
                        });
                    }
                }
            }
        });
        let ca = reqwest::Certificate::from_pem(include_bytes!("test_tls/ca.pem")).unwrap();
        let client = client::builder()
            .unwrap()
            .tls_certs_only([ca])
            .unix_socket(socket)
            .build()
            .unwrap();
        Self {
            temp,
            receiver,
            server,
            client,
        }
    }

    fn service(&self) -> Arc<Service> {
        let root = self.temp.path().join("segments");
        let state = self.temp.path().join("state");
        let uploads = Uploads::for_test(root.clone(), self.temp.path().join("unused-worker"), None);
        let mut service = Service::new(root, state, uploads);
        Arc::get_mut(&mut service).unwrap().test_client = Some(self.client.clone());
        service
    }

    fn put_source(&self, index: u64, name: &str, data: &[u8]) {
        let directory = self
            .temp
            .path()
            .join("segments")
            .join(format!("{ROAD}--{index}"));
        std::fs::create_dir_all(&directory).unwrap();
        std::fs::write(directory.join(name), data).unwrap();
    }

    fn pair(&self, service: &Service, origin: &str, id: &str) {
        let credentials: Credentials = serde_json::from_value(
            json!({"url":origin,"device_id":id.repeat(32),"device_secret":"2".repeat(64)}),
        )
        .unwrap();
        credentials.save(&service.path).unwrap();
    }

    fn sent(&self) -> Vec<(u64, String)> {
        let mut received = std::mem::take(&mut self.receiver.lock().unwrap().requests);
        received.sort();
        received
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        self.server.abort();
    }
}

fn selection(last: u64, only: bool) -> Json {
    json!({
        "segments":(0..=last).map(|index| format!("{ROAD}--{index}")).collect::<Vec<_>>(),
        "only_unuploaded":only,
        "include_front":true,
        "include_wide":true,
    })
}

async fn start(service: &Arc<Service>, body: &Json) -> (Json, Json) {
    start_with_state(service, body, Arc::new(RuntimeState::default)).await
}

async fn start_with_state(service: &Arc<Service>, body: &Json, state: ReadState) -> (Json, Json) {
    let (status, started) = service
        .operate_with_state("start", body, state)
        .await
        .unwrap();
    assert_eq!(status, StatusCode::OK);
    let Some(id) = started["job_id"].as_str() else {
        return (started, Json::Null);
    };
    let (_, task) = service.control.lock().await.active.take().unwrap();
    tokio::time::timeout(Duration::from_secs(10), task)
        .await
        .unwrap()
        .unwrap();
    let snapshot = service
        .uploads
        .snapshot(id.into())
        .await
        .unwrap()
        .encode()
        .unwrap();
    (started, serde_json::from_str(&snapshot).unwrap())
}

fn logs(indices: std::ops::RangeInclusive<u64>) -> Vec<(u64, String)> {
    indices.map(|index| (index, "rlog.zst".into())).collect()
}

fn status(service: &Arc<Service>, dashcam: &super::super::cache::Service) -> Json {
    let payload = super::super::pages::segments_payload(
        dashcam,
        service,
        &super::super::delete::RuntimeState::default(),
        ROAD,
        0,
        1,
        false,
    )
    .unwrap()
    .unwrap();
    serde_json::from_str::<Json>(&payload.encode().unwrap()).unwrap()["road_viewer"].clone()
}

#[tokio::test]
async fn badges_count_default_files_while_selected_originals_remain_queued() {
    let peer = Fixture::new().await;
    let service = peer.service();
    peer.pair(&service, "https://localhost", "1");
    let segment = format!("{ROAD}--0");
    peer.put_source(0, "rlog.zst", b"log");
    peer.put_source(0, "qcamera.ts", b"camera");
    peer.put_source(0, "fcamera.hevc", b"front");
    let dashcam = super::super::cache::Service::for_test(
        service.root.clone(),
        peer.temp.path().join("read.json"),
        None,
        None,
    );
    assert_eq!(
        status(&service, &dashcam)["segments"][&segment],
        "unuploaded"
    );
    start(
        &service,
        &json!({"segments":[segment],"only_unuploaded":true}),
    )
    .await;
    assert_eq!(
        peer.sent(),
        vec![(0, "qcamera.ts".into()), (0, "rlog.zst".into())]
    );

    let routes = super::super::pages::routes_payload(
        &dashcam,
        &service,
        &super::super::delete::RuntimeState::default(),
        0,
        1,
        1,
        false,
    )
    .unwrap();
    let routes: Json = serde_json::from_str(&routes.encode().unwrap()).unwrap();
    let badge = &routes["routes"][0]["road_viewer"];
    assert_eq!(badge["status"], "uploaded");
    assert_eq!(badge["uploaded_segments"], 1);
    assert_eq!(badge["total_segments"], 1);
    assert_eq!(badge["segments"][&segment], "uploaded");
    assert_eq!(status(&service, &dashcam)["segments"][&segment], "uploaded");

    let (_, preview) = service
        .operate(
            "summary",
            &json!({
                "segments":[segment],"only_unuploaded":true,"include_front":true,
            }),
        )
        .await
        .unwrap();
    assert_eq!(preview["queued_segments"], 1);
    assert_eq!(preview["queued_files"], 2);
    let files = preview["summaries"][0]["files"].as_array().unwrap();
    assert!(files.iter().any(|file| file["name"] == "fcamera.hevc"));

    peer.put_source(0, "qcamera.ts", b"changed camera");
    assert_eq!(status(&service, &dashcam)["segments"][&segment], "partial");
}

#[tokio::test]
async fn persists_confirmed_files_and_sends_only_new_or_changed_sources() {
    use std::os::unix::fs::PermissionsExt;
    let peer = Fixture::new().await;
    let mut service = peer.service();
    peer.pair(&service, "https://localhost", "1");
    for index in 0..=2 {
        peer.put_source(index, "rlog.zst", b"log");
    }
    peer.put_source(0, "qcamera.ts", b"q");
    let (_, first) = start(&service, &selection(2, false)).await;
    assert_eq!(first["result"]["unconfirmed_files"], 0);
    let state = peer.temp.path().join("state/road_viewer_uploaded.json");
    assert_eq!(
        std::fs::metadata(&state).unwrap().permissions().mode() & 0o777,
        0o600
    );
    let mut expected = logs(0..=2);
    expected.insert(0, (0, "qcamera.ts".into()));
    assert_eq!(peer.sent(), expected);

    // Reload a new service before checking the ledger and filtering growing routes.
    service = peer.service();
    for index in 3..=4 {
        peer.put_source(index, "rlog.zst", b"new log");
    }
    let dashcam = super::super::cache::Service::for_test(
        service.root.clone(),
        peer.temp.path().join("read.json"),
        None,
        None,
    );
    let routes = super::super::pages::routes_payload(
        &dashcam,
        &service,
        &super::super::delete::RuntimeState::default(),
        0,
        1,
        1,
        false,
    )
    .unwrap();
    let routes: Json = serde_json::from_str(&routes.encode().unwrap()).unwrap();
    assert_eq!(routes["routes"][0]["road_viewer"]["status"], "partial");
    assert_eq!(status(&service, &dashcam)["uploaded_segments"], 3);
    assert_eq!(status(&service, &dashcam)["total_segments"], 5);
    let (second, _) = start(&service, &selection(4, true)).await;
    for (key, expected) in [
        ("queued_segments", 2),
        ("queued_files", 2),
        ("skipped_segments", 3),
        ("skipped_files", 4),
    ] {
        assert_eq!(second[key], expected);
    }
    assert_eq!(peer.sent(), logs(3..=4));
    let sessions = peer.receiver.lock().unwrap().uploads.len();
    let (none, _) = start(&service, &selection(4, true)).await;
    assert_eq!(peer.receiver.lock().unwrap().uploads.len(), sessions);
    assert_eq!(none["already_all_uploaded"], true);
    assert_eq!(none["queued_files"], 0);
    assert_eq!(none["skipped_files"], 6);
    assert!(peer.sent().is_empty());
    assert_eq!(status(&service, &dashcam)["status"], "uploaded");

    // An added camera path still needs rlog for the unmodified 2.4.2 receiver.
    peer.put_source(0, "fcamera.hevc", b"front");
    assert_eq!(
        status(&service, &dashcam)["segments"][format!("{ROAD}--0")],
        "uploaded"
    );
    let (added, _) = start(&service, &selection(4, true)).await;
    assert_eq!(added["queued_files"], 2);
    assert_eq!(added["skipped_files"], 5);
    assert_eq!(
        peer.sent(),
        vec![(0, "fcamera.hevc".into()), (0, "rlog.zst".into())]
    );

    peer.put_source(0, "rlog.zst", b"log which grew");
    let (grown, _) = start(&service, &selection(4, true)).await;
    assert_eq!(grown["queued_files"], 1);
    assert_eq!(peer.sent(), logs(0..=0));
    assert_eq!(
        status(&service, &dashcam)["segments"][format!("{ROAD}--0")],
        "uploaded"
    );

    // Same rlog plus a changed video can return a non-matching duplicate in 2.4.2.
    peer.put_source(0, "fcamera.hevc", b"front which grew");
    peer.receiver.lock().unwrap().duplicate_video_differs = Some(true);
    let (_, changed) = start(&service, &selection(4, true)).await;
    assert_eq!(changed["result"]["unconfirmed_files"], 1);
    assert_eq!(
        peer.sent(),
        vec![(0, "fcamera.hevc".into()), (0, "rlog.zst".into())]
    );
    assert_eq!(
        status(&service, &dashcam)["segments"][format!("{ROAD}--0")],
        "uploaded"
    );
    peer.receiver.lock().unwrap().duplicate_video_differs = Some(false);
    start(&service, &selection(4, true)).await;
    assert_eq!(
        peer.sent(),
        vec![(0, "fcamera.hevc".into()), (0, "rlog.zst".into())]
    );
    assert_eq!(
        status(&service, &dashcam)["segments"][format!("{ROAD}--0")],
        "uploaded"
    );
    peer.receiver.lock().unwrap().duplicate_video_differs = None;

    // Force resend and simulate a server error on the final file in a later job.
    start(&service, &selection(0, false)).await;
    assert_eq!(
        peer.sent(),
        vec![
            (0, "fcamera.hevc".into()),
            (0, "qcamera.ts".into()),
            (0, "rlog.zst".into())
        ]
    );
    for index in 1..=2 {
        peer.put_source(index, "rlog.zst", b"changed");
    }
    peer.receiver.lock().unwrap().fail_segment = Some(2);
    let (_, failed) = start(&service, &selection(2, true)).await;
    assert_eq!(failed["result"]["uploaded"], 1);
    assert_eq!(peer.sent(), logs(1..=2));
    peer.receiver.lock().unwrap().fail_segment = None;
    start(&service, &selection(2, true)).await;
    assert_eq!(peer.sent(), logs(2..=2));

    peer.pair(&service, "https://localhost:444", "1");
    start(&service, &selection(1, true)).await;
    assert!(peer.sent().contains(&(1, "rlog.zst".into())));
    peer.pair(&service, "https://localhost:444", "3");
    assert_eq!(status(&service, &dashcam)["uploaded_segments"], 0);
    start(&service, &selection(1, true)).await;
    assert!(peer.sent().contains(&(1, "rlog.zst".into())));
    service.operate("disconnect", &json!({})).await.unwrap();
    assert_eq!(status(&service, &dashcam)["paired"], false);
    assert_eq!(status(&service, &dashcam)["uploaded_segments"], 0);

    // A malformed or missing state file must never cause skipped uploads.
    std::fs::write(&state, b"malformed").unwrap();
    service = peer.service();
    peer.pair(&service, "https://localhost:444", "3");
    start(&service, &selection(1, true)).await;
    assert!(peer.sent().contains(&(1, "rlog.zst".into())));
    std::fs::remove_file(&state).unwrap();
    service = peer.service();
    start(&service, &selection(1, true)).await;
    assert!(peer.sent().contains(&(1, "rlog.zst".into())));
}

fn stale_fixture(fixture: &Fixture, index: u64, rlog: &[u8]) -> PathBuf {
    fixture.put_source(index, "rlog.zst", rlog);
    fixture.put_source(index, "rlog.lock", b"original lock");
    fixture
        .temp
        .path()
        .join("segments")
        .join(format!("{ROAD}--{index}"))
}

fn age_segment(segment: &std::path::Path) {
    let before = std::time::SystemTime::now() - Duration::from_secs(180);
    for entry in std::fs::read_dir(segment).unwrap() {
        std::fs::File::open(entry.unwrap().path())
            .unwrap()
            .set_modified(before)
            .unwrap();
    }
    std::fs::File::open(segment)
        .unwrap()
        .set_modified(before)
        .unwrap();
}

fn snapshot_sources(
    segment: &std::path::Path,
) -> std::collections::BTreeMap<
    std::ffi::OsString,
    (String, std::time::SystemTime, source::Fingerprint),
> {
    std::fs::read_dir(segment)
        .unwrap()
        .map(|entry| {
            let entry = entry.unwrap();
            let original = entry.metadata().unwrap();
            let bytes = std::fs::read(entry.path()).unwrap();
            (
                entry.file_name(),
                (
                    hex::encode(Sha256::digest(bytes)),
                    original.modified().unwrap(),
                    source::identity(&original).unwrap(),
                ),
            )
        })
        .collect()
}

fn nas_log() -> Vec<u8> {
    std::fs::read(std::env::var_os("ROAD_VIEWER_TEST_NAS_RLOG").unwrap()).unwrap()
}

#[tokio::test]
#[ignore = "requires ROAD_VIEWER_TEST_NAS_RLOG and ROAD_VIEWER_TEST_HEVC fixtures"]
async fn stale_nas_upload_preserves_originals_and_records_original_fingerprint() {
    use openpilot_cereal::log_capnp::event;
    use std::io::Read;

    let fixture = Fixture::new().await;
    let state_staging = fixture.temp.path().join("state/rv-salvage-tmp");
    std::fs::create_dir_all(&state_staging).unwrap();
    std::fs::write(state_staging.join("previous-crash.zst"), b"stale staging").unwrap();
    fixture.receiver.lock().unwrap().chunk_size = Some(256 * 1024);
    let service = fixture.service();
    assert!(!state_staging.exists());
    fixture.pair(&service, "https://localhost", "1");

    let full = nas_log();
    let truncated = &full[..full.len() * 7 / 10];
    assert!(zstd::stream::decode_all(truncated).is_err());
    let segment = stale_fixture(&fixture, 0, truncated);
    let mut ts = vec![0; 2 * 188 + 17];
    ts[0] = 0x47;
    ts[188] = 0x47;
    let hevc = std::fs::read(std::env::var_os("ROAD_VIEWER_TEST_HEVC").unwrap()).unwrap();
    fixture.put_source(0, "qcamera.ts", &ts);
    fixture.put_source(0, "fcamera.hevc", &[0x42; 64]);
    fixture.put_source(0, "ecamera.hevc", &hevc);
    age_segment(&segment);
    let before = snapshot_sources(&segment);
    let (_, preview) = service
        .operate("summary", &selection(0, true))
        .await
        .unwrap();
    assert_eq!(preview["summaries"][0]["files"][1]["size"], truncated.len());
    assert!(!state_staging.exists());
    let (_, ledger) = service.upload_status_snapshot([format!("{ROAD}--0").as_str()]);
    assert!(ledger.is_none());

    let (_, job) = start(&service, &selection(0, true)).await;
    assert_eq!(job["status"], "done", "{job}");
    assert_eq!(job["result"]["uploaded"], 1);
    assert_eq!(job["result"]["unconfirmed_files"], 0);
    {
        let received = fixture.receiver.lock().unwrap();
        assert_eq!(received.uploads.len(), 1);
        let upload = received.uploads.values().next().unwrap();
        let names: Vec<_> = upload
            .files
            .iter()
            .map(|file| file["kind"].as_str().unwrap())
            .collect();
        assert_eq!(names, ["qcamera.ts", "rlog.zst", "ecamera.hevc"]);
        assert_eq!(upload.contents[0], ts[..376]);
        assert_eq!(upload.contents[2], hevc);
        let mut recovered = Vec::new();
        zstd::stream::read::Decoder::new(upload.contents[1].as_slice())
            .unwrap()
            .read_to_end(&mut recovered)
            .unwrap();
        let full_raw = zstd::stream::decode_all(full.as_slice()).unwrap();
        assert!(full_raw.starts_with(&recovered) && full_raw.len() > recovered.len());
        let mut input = recovered.as_slice();
        let mut count = 0;
        let mut models = 0;
        while let Some(message) =
            capnp::serialize::try_read_message(&mut input, Default::default()).unwrap()
        {
            count += 1;
            let event = message.get_root::<event::Reader>().unwrap();
            models += usize::from(matches!(event.which(), Ok(event::Which::ModelV2(Ok(_)))));
        }
        assert!(count > 0 && models > 0);
        println!("NAS original={} truncated={} staged={} decoded={} messages={} modelV2={} TS={}->{} HEVC={}",
            full.len(), truncated.len(), upload.contents[1].len(), recovered.len(), count, models,
            ts.len(), upload.contents[0].len(), upload.contents[2].len());
    }
    assert_eq!(snapshot_sources(&segment), before);
    assert_eq!(std::fs::read_dir(&state_staging).unwrap().count(), 0);
    let name = format!("{ROAD}--0");
    let (_, ledger) = service.upload_status_snapshot([name.as_str()]);
    assert_eq!(
        ledger.unwrap().status(&service.root, &name, true),
        "uploaded"
    );
    let (already, _) = start(&service, &selection(0, true)).await;
    assert_eq!(already["already_all_uploaded"], true);
    assert_eq!(fixture.receiver.lock().unwrap().uploads.len(), 1);
}

#[tokio::test]
async fn stale_without_model_is_skipped_before_remote_admission() {
    let fixture = Fixture::new().await;
    let service = fixture.service();
    fixture.pair(&service, "https://localhost", "1");
    let mut message = capnp::message::Builder::new_default();
    message
        .init_root::<openpilot_cereal::log_capnp::event::Builder>()
        .set_log_message("test");
    let no_model = capnp::serialize::write_message_to_words(&message);
    for (index, raw) in [&[][..], no_model.as_slice()].into_iter().enumerate() {
        let log = zstd::stream::encode_all(raw, 3).unwrap();
        age_segment(&stale_fixture(&fixture, index as u64, &log));
    }
    fixture.put_source(2, "rlog.zst", b"complete segment fast path");
    let (_, job) = start(&service, &selection(2, false)).await;
    assert_eq!(job["status"], "done", "{job}");
    assert_eq!(job["result"]["uploaded"], 1);
    for index in [0, 1] {
        assert_eq!(job["result"]["results"][index]["error"], "unreadable_log");
    }
    assert_eq!(fixture.receiver.lock().unwrap().uploads.len(), 1);
    assert_eq!(
        std::fs::read_dir(fixture.temp.path().join("state/rv-salvage-tmp"))
            .unwrap()
            .count(),
        0
    );
}

#[tokio::test]
#[ignore = "requires ROAD_VIEWER_TEST_NAS_RLOG fixture"]
async fn ignition_during_salvage_removes_staged_file_before_job_finishes() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    let fixture = Fixture::new().await;
    let service = fixture.service();
    fixture.pair(&service, "https://localhost", "1");
    let log = nas_log();
    let segment = stale_fixture(&fixture, 0, &log[..log.len() * 7 / 10]);
    age_segment(&segment);
    let before = snapshot_sources(&segment);
    let stage = fixture.temp.path().join("state/rv-salvage-tmp");
    let started_reads = Arc::new(AtomicUsize::new(0));
    let reads = Arc::clone(&started_reads);
    let async_thread = std::thread::current().id();
    let stage_for_reader = stage.clone();
    let state: ReadState = Arc::new(move || {
        if std::thread::current().id() != async_thread
            && std::fs::read_dir(&stage_for_reader).is_ok_and(|mut files| files.next().is_some())
        {
            reads.fetch_add(1, Ordering::SeqCst);
        }
        RuntimeState {
            is_onroad: reads.load(Ordering::SeqCst) >= 6,
            ..RuntimeState::default()
        }
    });
    let (_, job) = start_with_state(&service, &selection(0, false), state).await;
    assert!(started_reads.load(Ordering::SeqCst) >= 6);
    assert_eq!(job["result"]["error"], "segment_incomplete");
    assert!(fixture.receiver.lock().unwrap().uploads.is_empty());
    assert_eq!(std::fs::read_dir(&stage).unwrap().count(), 0);
    assert_eq!(snapshot_sources(&segment), before);
}

#[test]
fn large_ledger_is_saved_with_few_write_calls() {
    // Counts only this thread, so parallel tests do not disturb it.
    fn write_calls() -> u64 {
        std::fs::read_to_string("/proc/thread-self/io")
            .unwrap()
            .lines()
            .find_map(|line| line.strip_prefix("syscw: "))
            .unwrap()
            .parse()
            .unwrap()
    }

    let temp = tempfile::tempdir().unwrap();
    let source = temp.path().join("rlog.zst");
    std::fs::write(&source, b"source").unwrap();
    let fingerprint = source::identity(&source.metadata().unwrap()).unwrap();
    let credentials: Credentials = serde_json::from_value(
        json!({"url":"https://localhost","device_id":"1".repeat(32),"device_secret":"2".repeat(64)}),
    )
    .unwrap();
    let path = temp.path().join("state/ledger.json");
    let segment = format!("{ROAD}--0");
    let names: Vec<_> = (0..5200).map(|i| format!("camera-{i}.hevc")).collect();

    let store = ledger::Store::new(path.clone());
    let calls = write_calls();
    let started = std::time::Instant::now();
    store
        .record(
            &credentials,
            &segment,
            names.iter().map(|name| (name.clone(), fingerprint)),
        )
        .unwrap();
    let elapsed = started.elapsed();
    let calls = write_calls() - calls;
    let size = path.metadata().unwrap().len();
    println!("ledger save: {size} bytes, {calls} write calls, {elapsed:?}");

    assert!(size > 700_000, "{size}");
    assert!(calls < 10, "{calls} write calls for {size} bytes");
    // The temporary file must have become the ledger.
    assert_eq!(
        std::fs::read_dir(path.parent().unwrap()).unwrap().count(),
        1
    );
    let saved: Json = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    assert_eq!(
        saved["segments"][&segment].as_object().unwrap().len(),
        names.len()
    );
    assert!(ledger::Store::new(path).read().matches(&credentials));
}
