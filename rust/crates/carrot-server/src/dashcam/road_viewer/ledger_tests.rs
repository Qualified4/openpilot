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
                json!({"id":id,"token":"fixture","chunk_size":256,"checksum_mode":client::STREAM,"files":offsets}),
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
    let (status, started) = service.operate("start", body).await.unwrap();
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
