use super::*;
use hyper::service::service_fn;
use hyper_util::rt::TokioIo;
use std::{convert::Infallible, path::Path, time::Duration};
use tokio::{net::UnixListener, sync::Notify, task::JoinSet};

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
                                handle(request, &state, action).await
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
