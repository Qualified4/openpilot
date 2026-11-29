use super::*;
use serde_json::{Map, Value};

// Golden bodies and signatures from ccnc-hda1 cda210086 road_viewer/diagnostics.py
// (b2-rv-rust-280/golden.py, credentials below, timestamp 1764460000, nonce "nonce-1").
const DEVICE: &str = "0123456789abcdef0123456789abcdef";

fn credentials_file(dir: &Path) -> std::path::PathBuf {
    let path = dir.join("road_viewer_secret.json");
    std::fs::write(
        &path,
        format!(r#"{{"url":"https://harv.example/","device_id":"{DEVICE}","device_secret":"{}"}}"#, "ab".repeat(32)),
    )
    .unwrap();
    path
}
fn device(branch: Option<&str>, commit: Option<&str>, car: Option<&str>) -> Device {
    Device {
        branch: branch.map(Into::into),
        commit: commit.map(Into::into),
        car_name: car.map(Into::into),
    }
}
fn check(path: &str, body: Vec<u8>, expected_body: &str, expected_signature: &str) {
    let dir = tempfile::tempdir().unwrap();
    let creds = Credentials::load(&credentials_file(dir.path())).unwrap().unwrap();
    assert_eq!(String::from_utf8(body.clone()).unwrap(), expected_body);
    assert_eq!(creds.signature("POST", path, 1764460000, "nonce-1", &body), expected_signature);
}

#[test]
fn crash_body_and_signature_match_python() {
    let crash = Crash::new(
        "  modeld ", -11, "한글 tail \u{1b}[0m\n", Some(1764460000.25), Some("1-2-3"), Some(4321),
        Some("SIGSEGV"), Some("ccnc-hda1-rust"), Some("abcdef0"), Some("KIA EV6"),
    )
    .unwrap();
    check(
        CRASH_PATH,
        body(&crash),
        "{\"event_id\":\"1-2-3\",\"process_name\":\"modeld\",\"exit_code\":-11,\"tmux\":\"한글 tail \\u001b[0m\\n\",\"ts\":1764460000.25,\"pid\":4321,\"signal\":\"SIGSEGV\",\"branch\":\"ccnc-hda1-rust\",\"commit\":\"abcdef0\",\"car_name\":\"KIA EV6\"}",
        "e0ebb2757425aa493ae2913bf49ef74b7766c463101406938977d2b52e66d84d",
    );
}

#[test]
fn event_body_and_signature_match_python() {
    let event = Event::new(
        "can_error", "line1\nline2\t\"q\"", Some(1764460001.0), Some("evt_01"), Some("  boom  "),
        &device(Some("ccnc-hda1-rust"), Some(""), None),
    )
    .unwrap();
    check(
        EVENT_PATH,
        body(&event),
        "{\"event_id\":\"evt_01\",\"kind\":\"can_error\",\"tmux_log\":\"line1\\nline2\\t\\\"q\\\"\",\"ts\":1764460001.0,\"message\":\"boom\",\"branch\":\"ccnc-hda1-rust\"}",
        "c177b464f18d8fbd41596d185c2aec6fca92f9be4aaca491f13b2ccf4516f226",
    );
    assert!(Event::new("bogus", "", None, None, None, &Device::default()).is_none());
}

#[test]
fn snapshot_body_and_signature_match_python() {
    let toggles = Map::from_iter([
        ("AutoCruise".to_string(), Value::from("1")),
        ("CarSelected3".to_string(), Value::from("KIA")),
    ]);
    let snapshot = Snapshot::new(
        toggles, Some(1764460002.5), Some("snap.1"), "onroad_60s", Some("tmux"),
        &device(Some("b"), Some("c"), Some("car")),
    )
    .unwrap();
    check(
        SNAPSHOT_PATH,
        body(&snapshot),
        "{\"snapshot_id\":\"snap.1\",\"trigger\":\"onroad_60s\",\"toggle_values\":{\"AutoCruise\":\"1\",\"CarSelected3\":\"KIA\"},\"ts\":1764460002.5,\"tmux_log\":\"tmux\",\"branch\":\"b\",\"commit\":\"c\",\"car_name\":\"car\"}",
        "405fa512dfb7ac8b7f4da26710a5c1fcef499e3b786fbd4bd242a1e56dbd2e5a",
    );
}

#[test]
fn heartbeat_body_and_signature_match_python() {
    let heartbeat = Heartbeat::new("192.168.1.133", true, Some(1764460003.0), 7000, &device(Some("b"), None, Some("car"))).unwrap();
    check(
        HEARTBEAT_PATH,
        body(&heartbeat),
        "{\"local_ip\":\"192.168.1.133\",\"port\":7000,\"is_onroad\":true,\"ts\":1764460003.0,\"branch\":\"b\",\"car_name\":\"car\"}",
        "2c7c62b30e650657566638be3d5ac1b29c2ed3f046bda7e0b94c10b2b4771b63",
    );
    for bad in ["100.64.0.1", "8.8.8.8", "192.168.01.1", "10.0.0", "172.32.0.1"] {
        assert!(!is_rfc1918_ipv4(bad), "{bad}");
    }
    for good in ["10.0.0.1", "172.16.5.4", "172.31.255.255", "192.168.0.0"] {
        assert!(is_rfc1918_ipv4(good), "{good}");
    }
}

#[test]
fn truncation_keeps_utf8_tail_and_ids_fall_back_to_uuid_hex() {
    let crash = Crash::new("p", 1, &format!("가{}", "x".repeat(MAX_CRASH_TMUX_BYTES - 1)), None, Some("bad id!"), Some(-1), None, None, None, None).unwrap();
    assert_eq!(crash.tmux.len(), MAX_CRASH_TMUX_BYTES - 1);
    assert_eq!(crash.event_id.len(), 32);
    assert!(crash.pid.is_none());
    assert!(crash.ts > 1.7e9);
}

#[test]
fn bounded_toggles_drop_the_largest_entries() {
    let values = Map::from_iter([
        ("a".to_string(), Value::from("1")),
        ("b".to_string(), Value::from("x".repeat(40))),
        ("c".to_string(), Value::from("22")),
    ]);
    let bounded = bounded_toggle_values(values, 30);
    assert_eq!(Value::Object(bounded).to_string(), r#"{"a":"1","c":"22"}"#);
}

struct Script {
    replies: Vec<Result<(u16, Vec<u8>), String>>,
    seen: Vec<(String, Vec<(&'static str, String)>)>,
    sleeps: Vec<f64>,
}
impl Transport for Script {
    fn post(&mut self, url: &str, headers: &[(&'static str, String)], _: &[u8], _: f64) -> Result<(u16, Vec<u8>), String> {
        self.seen.push((url.into(), headers.to_vec()));
        self.replies.remove(0)
    }
    fn sleep(&mut self, seconds: f64) -> bool {
        self.sleeps.push(seconds);
        true
    }
}
fn script(replies: Vec<Result<(u16, Vec<u8>), String>>) -> Script {
    Script { replies, seen: Vec::new(), sleeps: Vec::new() }
}

#[test]
fn retries_resign_and_stop_on_permanent_rejection() {
    let dir = tempfile::tempdir().unwrap();
    let path = credentials_file(dir.path());
    let mut transport = script(vec![Err("reset".into()), Ok((503, Vec::new())), Ok((200, b"{}".to_vec()))]);
    let result = post_signed_json(&mut transport, &path, EVENT_PATH, b"{}", 10, 1., &[1., 2.]);
    assert!(result.ok && result.attempts == 3);
    assert_eq!(transport.sleeps, vec![1., 2.]);
    assert_eq!(transport.seen[0].0, "https://harv.example/api/device/diagnostics/event");
    let nonce = |i: usize| transport.seen[i].1.iter().find(|h| h.0 == "X-RV-Nonce").unwrap().1.clone();
    assert_ne!(nonce(0), nonce(1));
    assert!(transport.seen[0].1.contains(&("User-Agent", USER_AGENT.into())));

    let mut transport = script(vec![Ok((413, br#"{"error":"request_too_large"}"#.to_vec()))]);
    let result = post_signed_json(&mut transport, &path, EVENT_PATH, b"{}", 10, 1., &[1., 2.]);
    assert_eq!((result.status, result.retryable, result.error.as_str()), (413, false, "request_too_large"));
    assert!(result.handled());

    let mut transport = script(vec![Ok((401, Vec::new()))]);
    let result = post_signed_json(&mut transport, &path, EVENT_PATH, b"{}", 10, 1., &[1.]);
    assert!(!result.handled() && result.attempts == 1 && result.error == "http_401");

    let mut transport = script(vec![]);
    assert_eq!(post_signed_json(&mut transport, &path, EVENT_PATH, b"0123456789x", 10, 1., &[]).status, 413);
}

#[test]
fn unpaired_or_corrupt_credentials_skip_without_network() {
    let dir = tempfile::tempdir().unwrap();
    let mut transport = script(vec![]);
    let missing = post_signed_json(&mut transport, &dir.path().join("none.json"), EVENT_PATH, b"{}", 10, 1., &[]);
    assert!(missing.skipped && missing.handled() && missing.error == "disconnected");
    for body in [
        r#"{"url":"http://harv.example","device_id":"0123456789abcdef0123456789abcdef","device_secret":"%s"}"#,
        r#"{"url":"https://harv.example/x","device_id":"0123456789abcdef0123456789abcdef","device_secret":"%s"}"#,
        r#"{"url":"https://harv.example","device_id":"short","device_secret":"%s"}"#,
        r#"{"url":"https://harv.example","device_id":"0123456789abcdef0123456789abcdef","device_secret":"%s","extra":1}"#,
    ] {
        let path = dir.path().join("bad.json");
        std::fs::write(&path, body.replace("%s", &"ab".repeat(32))).unwrap();
        let result = post_signed_json(&mut transport, &path, EVENT_PATH, b"{}", 10, 1., &[]);
        assert!(result.skipped && result.error == "credentials_corrupt", "{body}");
    }
    assert!(transport.seen.is_empty());
}
