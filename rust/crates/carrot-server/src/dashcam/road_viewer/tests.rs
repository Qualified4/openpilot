use super::*;
use hyper::service::service_fn;
use hyper_util::rt::TokioIo;
use std::{convert::Infallible, path::Path, time::Duration};
use tokio::{net::UnixListener, sync::Notify, task::JoinSet};

#[path = "transfer_tests.rs"]
mod transfer_tests;

#[path = "parallel_tests.rs"]
mod parallel_tests;

#[test]
fn validates_origin_format_and_private_credentials() {
    for bad in [
        "http://demo.invalid",
        "https://demo.invalid/api",
        "https://demo.invalid?",
        "https://demo.invalid:0",
        "https://demo.invalid:",
        "https://-demo.invalid",
        "https://user@demo.invalid",
        "https://demo%2einvalid",
        "https://demo.invalid\\",
        "https://demo.invalid:65536",
    ] {
        assert_eq!(client::normalize_url(bad), Err(Fault("invalid_url")));
    }
    assert_eq!(
        client::normalize_url(" HTTPS://DEMO.INVALID:443/ ").unwrap(),
        "https://demo.invalid:443"
    );
    assert_eq!(
        client::normalize_url("https://[::1]:443/").unwrap(),
        "https://[::1]:443"
    );
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("road_viewer_secret.json");
    let value = json!({"url":"https://demo.invalid","device_id":"1".repeat(32),"device_secret":"2".repeat(64)});
    let credentials: Credentials = serde_json::from_value(value).unwrap();
    credentials.save(&path).unwrap();
    use std::os::unix::fs::PermissionsExt;
    assert_eq!(
        std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
        0o600
    );
    assert!(Credentials::load(&path).unwrap().is_some());
    std::fs::write(&path, b"invalid json").unwrap();
    assert!(matches!(
        Credentials::load(&path),
        Err(Fault("credentials_corrupt"))
    ));
}

#[tokio::test]
#[ignore = "requires the isolated Phase 19 HTTPS-over-Unix fixture"]
async fn isolated_rv1_fixture() {
    let root = PathBuf::from(std::env::var_os("PHASE19_FIXTURE").expect("fixture directory"));
    let uploads = Uploads::for_test(root.join("segments"), root.join("unused-worker"), None);
    let mut service = Service::new(
        root.join("segments"),
        root.join("state"),
        Arc::clone(&uploads),
    );
    let cert =
        reqwest::Certificate::from_pem(&std::fs::read(root.join("cert.pem")).unwrap()).unwrap();
    let transport = client::builder()
        .unwrap()
        .tls_certs_only([cert])
        .unix_socket(root.join("peer.sock"))
        .build()
        .unwrap();
    Arc::get_mut(&mut service).unwrap().test_client = Some(transport);

    let stopped = Arc::new(Notify::new());
    let listener = UnixListener::bind(root.join("carrot.sock")).unwrap();
    let mut connections = JoinSet::new();
    let timeout = tokio::time::sleep(Duration::from_secs(55));
    tokio::pin!(timeout);
    loop {
        tokio::select! {
            _ = &mut timeout => panic!("fixture did not stop"),
            () = stopped.notified() => break,
            Some(_) = connections.join_next(), if !connections.is_empty() => {},
            socket = listener.accept() => {
                let (socket, _) = socket.unwrap();
                let state = Arc::clone(&service);
                let jobs = Arc::clone(&uploads);
                let stopped = Arc::clone(&stopped);
                connections.spawn(async move {
                    let server = service_fn(move |request: Request<hyper::body::Incoming>| {
                        let state = Arc::clone(&state);
                        let jobs = Arc::clone(&jobs);
                        let stopped = Arc::clone(&stopped);
                        async move {
                            let path = request.uri().path().to_owned();
                            let request = crate::http::decode_request(request);
                            let response = if let Some(action) = path.strip_prefix("/api/road-viewer/") {
                                handle(request, &state, action, Arc::new(RuntimeState::default)).await
                            } else if super::super::upload_matches(&path) {
                                super::super::upload_handle(request, jobs).await
                            } else if path == "/quit" {
                                tokio::spawn(async move {
                                    tokio::time::sleep(Duration::from_millis(50)).await;
                                    stopped.notify_one();
                                });
                                text(StatusCode::OK, "fixture complete", false)
                            } else {
                                text(StatusCode::NOT_FOUND, "Not Found", false)
                            };
                            Ok::<_, Infallible>(response)
                        }
                    });
                    let _ = hyper::server::conn::http1::Builder::new().serve_connection(TokioIo::new(socket), server).await;
                });
            }
        }
    }
    service.shutdown().await;
    drop(listener);
    let _ = connections.shutdown().await;
    assert!(Path::new(&root.join("carrot.sock")).exists());
}

/// More segments than the old 50-segment cap are all accepted, queued in one
/// job and sent one batch at a time, in order, with at most `PARALLEL` admitted.
#[tokio::test]
async fn sends_every_selected_segment_in_order_without_a_count_cap() {
    use http_body_util::BodyExt;
    use std::sync::atomic::{AtomicUsize, Ordering};

    const COUNT: usize = 60;
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("segments");
    let route = "2026-12-01--10-00-00";
    let segments: Vec<String> = (0..COUNT).map(|i| format!("{route}--{i}")).collect();
    for segment in &segments {
        std::fs::create_dir_all(root.join(segment)).unwrap();
        std::fs::write(root.join(segment).join("rlog.zst"), segment.as_bytes()).unwrap();
    }
    let state = temp.path().join("state");
    std::fs::create_dir_all(&state).unwrap();
    std::fs::write(
        state.join("road_viewer_secret.json"),
        json!({"url":"https://localhost","device_id":"1".repeat(32),"device_secret":"2".repeat(64)}).to_string(),
    )
    .unwrap();

    let acceptor = test_acceptor();
    let socket = temp.path().join("peer.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let begun = Arc::new(Mutex::new(Vec::<u64>::new()));
    let open = Arc::new(AtomicUsize::new(0));
    let peak = Arc::new(AtomicUsize::new(0));
    let server = {
        let (begun, open, peak) = (Arc::clone(&begun), Arc::clone(&open), Arc::clone(&peak));
        tokio::spawn(async move {
            let mut connections = JoinSet::new();
            loop {
                let (stream, _) = listener.accept().await.unwrap();
                let acceptor = acceptor.clone();
                let (begun, open, peak) =
                    (Arc::clone(&begun), Arc::clone(&open), Arc::clone(&peak));
                connections.spawn(async move {
                    let Ok(stream) = acceptor.accept(stream).await else { return };
                    let reply = service_fn(move |request: Request<hyper::body::Incoming>| {
                        let (begun, open, peak) = (Arc::clone(&begun), Arc::clone(&open), Arc::clone(&peak));
                        async move {
                            assert_eq!(request.uri().path(), "/api/device/uploads");
                            let body = request.into_body().collect().await.unwrap().to_bytes();
                            let manifest: Json = serde_json::from_slice(&body).unwrap();
                            let now = open.fetch_add(1, Ordering::SeqCst) + 1;
                            peak.fetch_max(now, Ordering::SeqCst);
                            begun.lock().unwrap().push(manifest["segments"][0]["segment"].as_u64().unwrap());
                            tokio::time::sleep(Duration::from_millis(2)).await;
                            open.fetch_sub(1, Ordering::SeqCst);
                            let receipt = json!({"state":"completed","result":{"logs":[],"updated":[],"duplicates":[]}});
                            Ok::<_, Infallible>(hyper::Response::new(http_body_util::Full::new(
                                hyper::body::Bytes::from(receipt.to_string()),
                            )))
                        }
                    });
                    let _ = hyper::server::conn::http1::Builder::new()
                        .serve_connection(TokioIo::new(stream), reply)
                        .await;
                });
            }
        })
    };

    let uploads = Uploads::for_test(root.clone(), root.join("unused-worker"), None);
    let mut service = Service::new(root, state, Arc::clone(&uploads));
    Arc::get_mut(&mut service).unwrap().test_client = Some(test_transport(socket));

    let body = json!({ "segments": segments });
    let (status, summary) = service.operate("summary", &body).await.unwrap();
    assert_eq!(status, StatusCode::OK);
    assert_eq!(summary["summaries"].as_array().unwrap().len(), COUNT);
    let (status, started) = service.operate("start", &body).await.unwrap();
    assert_eq!(status, StatusCode::OK);
    assert_eq!(started["segments"].as_array().unwrap().len(), COUNT);
    let (id, task) = service.control.lock().await.active.take().unwrap();
    tokio::time::timeout(Duration::from_secs(60), task)
        .await
        .unwrap()
        .unwrap();

    assert_eq!(
        *begun.lock().unwrap(),
        (0..COUNT as u64).collect::<Vec<_>>()
    );
    assert!(peak.load(Ordering::SeqCst) <= transfer::PARALLEL);
    let snapshot = uploads.snapshot(id).await.unwrap().encode().unwrap();
    let snapshot: Json = serde_json::from_str(&snapshot).unwrap();
    assert_eq!(snapshot["result"]["uploaded"], COUNT);
    assert_eq!(snapshot["result"]["total"], COUNT);
    server.abort();
    service.shutdown().await;
}

fn test_acceptor() -> tokio_rustls::TlsAcceptor {
    use tokio_rustls::rustls::pki_types::{pem::PemObject, CertificateDer, PrivateKeyDer};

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
    tokio_rustls::TlsAcceptor::from(Arc::new(tls))
}

fn test_transport(socket: PathBuf) -> reqwest::Client {
    let ca = reqwest::Certificate::from_pem(include_bytes!("test_tls/ca.pem")).unwrap();
    client::builder()
        .unwrap()
        .tls_certs_only([ca])
        .unix_socket(socket)
        .build()
        .unwrap()
}
