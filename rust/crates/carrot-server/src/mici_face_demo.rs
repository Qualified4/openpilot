use crate::{
    http::{read_json, Application, Body, RequestBody},
    http_response::{json_response, text},
    Error, Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Mutex,
    },
    time::{SystemTime, UNIX_EPOCH},
};

pub const ROUTE: &str = "/api/mici_face_demo";
pub const DEFAULT_STATE_PATH: &str = "/tmp/mici_face_demo.json";

/// Whitelisted robot face demo actions accepted by `POST /api/mici_face_demo`.
pub const ALLOWED_ACTIONS: [&str; 50] = [
    // Stop
    "stop",
    // Greeting (4)
    "greet_morning",
    "greet_day",
    "greet_evening",
    "greet_night",
    // Single tap (6)
    "tap_wink",
    "tap_smile",
    "tap_surprise",
    "tap_tilt",
    "tap_blink2",
    "tap_shy",
    // Pet & tickle (2)
    "pet_hold",
    "tickle",
    // 30-min drive break (2)
    "drive_30m",
    "drive_90m",
    // Parking ultrasonic proximity (4)
    "pdw_1",
    "pdw_2",
    "pdw_3",
    "pdw_relief",
    // Gaze eye-contact (5)
    "eye_driver",
    "eye_passenger",
    "eye_both_alt",
    "eye_both_shy",
    "eye_both_blink2",
    // Tunnel & park sleep/wake (5)
    "tunnel_day_in",
    "tunnel_day_out",
    "tunnel_night_in",
    "tunnel_night_out",
    "park_sleep_wake",
    // Speed control and limit sign (5)
    "cam_slow",
    "bump_slow",
    "school_slow",
    "curve_slow",
    "limit_change",
    // Driving and warnings (10)
    "drive_calm",
    "lane_left",
    "lane_right",
    "pass_look",
    "bsd_left",
    "bsd_right",
    "lead_close",
    "hands_warn",
    "eyes_warn",
    "reverse_r",
    // Long-drive expressions (2)
    "drive_yawn",
    "drive_cheer",
    // System indicators (4)
    "wifi_on",
    "wifi_search",
    "egpu_on",
    "egpu_off",
];

static DEMO_SEQ: AtomicU64 = AtomicU64::new(0);
static WRITE_LOCK: Mutex<()> = Mutex::new(());

pub fn is_allowed_action(action: &str) -> bool {
    ALLOWED_ACTIONS.contains(&action)
}

fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

fn next_seq() -> u64 {
    DEMO_SEQ.fetch_add(1, Ordering::Relaxed) + 1
}

/// Strict fail-closed check for onroad state.
///
/// ONLY an explicit `IsOnroad == "0"` value is treated as offroad.
/// Missing (`Ok(None)`), read error, poisoned lock, `"1"`, or any other value returns `true`
/// so driving safety fails closed with `409 Conflict`.
fn is_onroad_or_unsafe(app: &Application) -> bool {
    let Ok(params) = app.params.lock() else {
        return true;
    };
    if let Some(native) = params.native_params() {
        return !matches!(native.get("IsOnroad"), Ok(Some(bytes)) if bytes == b"0");
    }
    let val = params.get("IsOnroad", &Value::Null);
    !(val == Value::text("0") || val == Value::integer(0) || val == Value::Bool(false))
}

fn write_command_atomic(path: &Path, action: &str, seq: u64, ts: u64) -> Result<(), Error> {
    let parent = path.parent().unwrap_or_else(|| Path::new("/tmp"));
    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("mici_face_demo.json");
    let temp_path =
        PathBuf::from(parent).join(format!(".{file_name}.tmp.{}.{seq}", std::process::id()));
    let payload = format!(r#"{{"action":"{action}","seq":{seq},"ts":{ts}}}"#);
    let write_res = (|| -> std::io::Result<()> {
        let mut file = fs::File::create(&temp_path)?;
        file.write_all(payload.as_bytes())?;
        file.sync_all()?;
        drop(file);
        fs::rename(&temp_path, path)?;
        Ok(())
    })();
    if let Err(error) = write_res {
        let _ = fs::remove_file(&temp_path);
        return Err(Error::Io(error));
    }
    Ok(())
}

fn json_reply(status: StatusCode, payload: Value, head: bool) -> Response<Body> {
    json_response(status, payload, head, "").unwrap_or_else(|_| {
        text(
            StatusCode::INTERNAL_SERVER_ERROR,
            "500: Internal Server Error",
            head,
        )
    })
}

fn error_payload(message: &str) -> Value {
    Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))])
}

fn process_command(app: &Application, body: &Value, state_path: &Path) -> (StatusCode, Value) {
    if is_onroad_or_unsafe(app) {
        return (StatusCode::CONFLICT, error_payload("onroad"));
    }

    if !matches!(body, Value::Object(_)) {
        return (StatusCode::BAD_REQUEST, error_payload("invalid body"));
    }
    let action_value = body.get("action");
    if !matches!(action_value, Value::Text(_)) {
        return (StatusCode::BAD_REQUEST, error_payload("missing action"));
    }
    let Ok(action) = action_value.string() else {
        return (StatusCode::BAD_REQUEST, error_payload("invalid action"));
    };
    if !is_allowed_action(&action) {
        return (StatusCode::BAD_REQUEST, error_payload("unsupported action"));
    }

    // Serialize seq assignment, temp write, and atomic rename so stop/action ordering never races.
    let _guard = WRITE_LOCK
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());

    // Re-check IsOnroad right before writing under lock to minimize race window.
    if is_onroad_or_unsafe(app) {
        return (StatusCode::CONFLICT, error_payload("onroad"));
    }

    let seq = next_seq();
    let ts = now_unix_ms();
    if write_command_atomic(state_path, &action, seq, ts).is_err() {
        return (
            StatusCode::INTERNAL_SERVER_ERROR,
            error_payload("failed to write demo command"),
        );
    }

    (
        StatusCode::OK,
        Value::object([
            ("ok", Value::Bool(true)),
            ("action", Value::text(&action)),
            ("seq", Value::integer(seq)),
            ("ts", Value::integer(ts)),
        ]),
    )
}

pub(crate) async fn handle(request: Request<RequestBody>, app: Arc<Application>) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    if request.method() != Method::POST {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static("POST"));
        return response;
    }

    if is_onroad_or_unsafe(&app) {
        return json_reply(StatusCode::CONFLICT, error_payload("onroad"), head);
    }

    let body = match read_json(request).await {
        Ok(body) => body,
        Err(error) => {
            if let Some(response) = crate::http_response::parser_response(&error, head) {
                return response;
            }
            return json_reply(StatusCode::BAD_REQUEST, error_payload("invalid json"), head);
        }
    };

    let (status, payload) = process_command(&app, &body, Path::new(DEFAULT_STATE_PATH));
    json_reply(status, payload, head)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{config::Config, params::Backend};
    use openpilot_params::Params;
    use tempfile::tempdir;

    fn test_app(onroad: Option<bool>) -> (tempfile::TempDir, PathBuf, Arc<Application>) {
        let dir = tempdir().expect("tempdir");
        let repo = dir.path().join("repo");
        let web = repo.join("openpilot/selfdrive/carrot/web");
        fs::create_dir_all(&web).expect("web dir");
        let settings = repo.join("openpilot/selfdrive/carrot_settings.json");
        fs::write(&settings, b"{}").expect("settings");
        let data = dir.path().join("data");
        fs::create_dir_all(&data).expect("data dir");
        let params_dir = dir.path().join("params");
        fs::create_dir_all(&params_dir).expect("params dir");
        let native = Params::for_runtime_at(&params_dir).expect("params");
        if let Some(flag) = onroad {
            native
                .put("IsOnroad", if flag { b"1" } else { b"0" })
                .expect("put IsOnroad");
        }
        let backend = Backend::native(native, data.join("state"));
        let config = Config::at(&repo, &data, &settings);
        let app = Application::new(config, backend);
        (dir, params_dir, app)
    }

    #[test]
    fn allowed_action_writes_json_and_returns_200() {
        let (dir, _, app) = test_app(Some(false));
        let state_path = dir.path().join("mici_face_demo.json");
        let body = Value::parse(r#"{"action":"greet_morning"}"#).expect("json");

        let (status, payload) = process_command(&app, &body, &state_path);
        assert_eq!(status, StatusCode::OK);
        assert_eq!(payload.get("ok"), &Value::Bool(true));
        assert_eq!(payload.get("action"), &Value::text("greet_morning"));

        let written = fs::read_to_string(&state_path).expect("state file written");
        assert!(
            written.contains(r#""action":"greet_morning""#),
            "file={written}"
        );
        assert!(written.contains(r#""seq":"#), "file={written}");
        assert!(written.contains(r#""ts":"#), "file={written}");
    }

    #[test]
    fn stop_writes_atomic_stop_command_instead_of_deleting() {
        let (dir, _, app) = test_app(Some(false));
        let state_path = dir.path().join("mici_face_demo.json");
        let start_body = Value::parse(r#"{"action":"tap_wink"}"#).expect("json");
        let stop_body = Value::parse(r#"{"action":"stop"}"#).expect("json");

        let (s1, p1) = process_command(&app, &start_body, &state_path);
        let (s2, p2) = process_command(&app, &stop_body, &state_path);
        assert_eq!(s1, StatusCode::OK);
        assert_eq!(s2, StatusCode::OK);
        assert_ne!(p1.get("seq"), p2.get("seq"));

        let written = fs::read_to_string(&state_path).expect("stop written");
        assert!(written.contains(r#""action":"stop""#), "file={written}");
    }

    #[test]
    fn unsupported_action_returns_400_without_writing_file() {
        let (dir, _, app) = test_app(Some(false));
        let state_path = dir.path().join("mici_face_demo.json");
        let body = Value::parse(r#"{"action":"invalid_expr"}"#).expect("json");

        let (status, payload) = process_command(&app, &body, &state_path);
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert_eq!(payload.get("ok"), &Value::Bool(false));
        assert!(!state_path.exists());
    }

    #[test]
    fn onroad_returns_409_and_never_writes_file() {
        let (dir, _, app) = test_app(Some(true));
        let state_path = dir.path().join("mici_face_demo.json");
        let body = Value::parse(r#"{"action":"tap_wink"}"#).expect("json");

        let (status, payload) = process_command(&app, &body, &state_path);
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(payload.get("ok"), &Value::Bool(false));
        assert_eq!(payload.get("error"), &Value::text("onroad"));
        assert!(!state_path.exists());
    }

    #[test]
    fn missing_is_onroad_fails_closed_with_409() {
        let (dir, _, app) = test_app(None);
        let state_path = dir.path().join("mici_face_demo.json");
        let body = Value::parse(r#"{"action":"tap_wink"}"#).expect("json");

        let (status, payload) = process_command(&app, &body, &state_path);
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(payload.get("error"), &Value::text("onroad"));
        assert!(!state_path.exists());
    }

    #[test]
    fn is_onroad_read_error_fails_closed_with_409() {
        let (dir, params_dir, app) = test_app(None);
        // Corrupt IsOnroad as a directory so reading it returns EISDIR.
        fs::create_dir_all(params_dir.join("d/IsOnroad")).expect("dir IsOnroad");
        let state_path = dir.path().join("mici_face_demo.json");
        let body = Value::parse(r#"{"action":"tap_wink"}"#).expect("json");

        let (status, payload) = process_command(&app, &body, &state_path);
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(payload.get("error"), &Value::text("onroad"));
        assert!(!state_path.exists());
    }

    #[test]
    fn failed_rename_cleans_up_temp_file() {
        let (dir, _, app) = test_app(Some(false));
        // Target path is an existing directory so fs::rename fails.
        let target_dir = dir.path().join("occupied_dir");
        fs::create_dir_all(&target_dir).expect("create target dir");
        let body = Value::parse(r#"{"action":"tap_wink"}"#).expect("json");

        let (status, _) = process_command(&app, &body, &target_dir);
        assert_eq!(status, StatusCode::INTERNAL_SERVER_ERROR);

        let leftover_temps: Vec<_> = fs::read_dir(dir.path())
            .expect("read_dir")
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().contains(".tmp."))
            .collect();
        assert!(leftover_temps.is_empty(), "leftover={leftover_temps:?}");
    }

    #[tokio::test]
    async fn http_dispatch_blocks_onroad_with_409() {
        use tokio::{
            io::{AsyncReadExt, AsyncWriteExt},
            net::{TcpListener, TcpStream},
        };

        let (_dir, _, app_onroad) = test_app(Some(true));
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.expect("bind");
        let addr = listener.local_addr().expect("addr");
        let server = tokio::spawn(async move {
            let (socket, _) = listener.accept().await.expect("accept");
            let io = hyper_util::rt::TokioIo::new(socket);
            let (_tx, rx) = tokio::sync::watch::channel(crate::web_sound::Shutdown::Running);
            let (sound, _rx) = crate::web_sound_http::Sessions::channel(rx);
            let app = Arc::clone(&app_onroad);
            let service = hyper::service::service_fn(move |req| {
                let app = Arc::clone(&app);
                let sound = sound.clone();
                async move {
                    crate::http_routes::dispatch(crate::http::decode_request(req), app, sound).await
                }
            });
            let _ = hyper::server::conn::http1::Builder::new()
                .serve_connection(io, service)
                .await;
        });

        let mut client = TcpStream::connect(addr).await.expect("connect");
        let body = r#"{"action":"tap_wink"}"#;
        let req = format!(
            "POST {ROUTE} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        );
        client.write_all(req.as_bytes()).await.expect("write");
        let mut resp = String::new();
        client.read_to_string(&mut resp).await.expect("read");
        assert!(resp.starts_with("HTTP/1.1 409 Conflict"), "resp={resp}");
        assert!(resp.contains(r#""error": "onroad""#), "resp={resp}");
        let _ = server.await;
    }

    #[test]
    fn every_whitelisted_action_is_accepted_offroad_and_refused_onroad() {
        let (dir, _, parked) = test_app(Some(false));
        let (_driving_dir, _, driving) = test_app(Some(true));
        let state_path = dir.path().join("mici_face_demo.json");
        for (i, action) in ALLOWED_ACTIONS.into_iter().enumerate() {
            assert!(!ALLOWED_ACTIONS[..i].contains(&action), "{action} twice");
            let body = Value::object([("action", Value::text(action))]);
            let (status, _) = process_command(&driving, &body, &state_path);
            assert_eq!(status, StatusCode::CONFLICT, "{action}");
            assert!(!state_path.exists(), "{action} written while driving");
            let (status, _) = process_command(&parked, &body, &state_path);
            assert_eq!(status, StatusCode::OK, "{action}");
            let written = fs::read_to_string(&state_path).expect("state file");
            assert!(written.contains(&format!(r#""action":"{action}""#)));
            fs::remove_file(&state_path).expect("clean up");
        }
    }
}
