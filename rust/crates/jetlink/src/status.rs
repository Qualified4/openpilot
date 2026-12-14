//! Source display status: saved HELLO is identity; only fresh telemetry is health.
use crate::peer::{self, Kind};
use serde::Serialize;
use serde_json::{json, Value};
use std::{fs, io::Read, net::IpAddr, path::Path};
pub const LINK_STATUS: &str = "/dev/shm/carrot-jetlink.json";
pub const MODEL_STATUS: &str = "/dev/shm/carrot-jetlink-model.json";
pub const RECOVERY_STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl Badge {
    fn new(text: impl Into<String>, style: &str) -> Self {
        Self {
            text: text.into(),
            style: style.into(),
        }
    }
}
fn numeric(value: &Value) -> Option<f64> {
    value
        .as_f64()
        .or_else(|| value.as_bool().map(|value| if value { 1. } else { 0. }))
}
fn float(value: &Value) -> Option<f64> {
    numeric(value).or_else(|| openpilot_runtime_core::python_float::parse(value.as_str()?))
}
fn truth(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Bool(value) => *value,
        Value::Number(_) => numeric(value) != Some(0.),
        Value::String(value) => !value.is_empty(),
        Value::Array(value) => !value.is_empty(),
        Value::Object(value) => !value.is_empty(),
    }
}
fn text(value: &Value) -> String {
    match value {
        Value::String(value) => value.clone(),
        Value::Null => "None".into(),
        Value::Bool(true) => "True".into(),
        Value::Bool(false) => "False".into(),
        _ => value.to_string(),
    }
}
fn limited(value: &Value) -> String {
    text(value).chars().take(240).collect()
}
pub fn read_json(path: &Path) -> Value {
    fs::read(path)
        .ok()
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}
/// Written within the last 3 s. Callers sample `now` before reading, so a
/// concurrent atomic replacement can carry a timestamp up to that read later
/// than `now` (carrot d3268a253); such a report is fresh, not stale. Status
/// files live in /dev/shm, so no earlier boot's clock can appear here.
pub fn fresh(value: &Value, now: f64) -> bool {
    numeric(&value["updated"]).is_some_and(|updated| (-1. ..3.).contains(&(now - updated)))
}
pub fn read_fresh(path: &Path, now: f64) -> Value {
    let value = read_json(path);
    if fresh(&value, now) {
        value
    } else {
        json!({})
    }
}
pub fn read_link(path: &Path, now: f64) -> Value {
    let value = read_json(path);
    let lease = match (
        value["state"].as_str(),
        value["preparation"]["stage"].as_str(),
    ) {
        (Some("connecting"), Some("usb-setup" | "network-setup")) => 22.,
        (Some("connecting"), _) => 8.,
        _ => 3.,
    };
    if numeric(&value["updated"]).is_some_and(|at| (-1. ..lease).contains(&(now - at))) {
        value
    } else {
        json!({})
    }
}

pub fn connection_event(status: &Value) -> openpilot_logging::Fields {
    use openpilot_logging::Value as LogValue;
    let prep = &status["preparation"];
    let peer = &status["peer"];
    let mut event: openpilot_logging::Fields = [
        ("state", &status["state"]),
        ("stage", &prep["stage"]),
        ("detail", &status["error"]),
        ("message", &prep["message"]),
        ("transport", &status["transport"]),
        ("host", &peer["carrot_host"]),
        ("source_commit", &peer["carrot_source_commit"]),
        ("loaded_sha256", &peer["loaded"]),
        ("requested_sha256", &status["sha256"]),
    ]
    .into_iter()
    .map(|(key, value)| {
        let value = value.as_str().map_or(LogValue::Null, |text| {
            LogValue::Text(text.chars().take(300).collect())
        });
        (key.to_owned(), value)
    })
    .collect();
    if matches!(status["state"].as_str(), Some("retrying" | "blocked")) {
        event.insert("error".into(), LogValue::Bool(true));
    }
    event
}

/// A recovery report is a few hundred bytes.
pub const MAX_RECOVERY_BYTES: u64 = 8 << 10;
/// The report's bytes, or none when it is larger than that or not a regular
/// file. Never follows a link, waits on a pipe or reads past the limit, so the
/// UI thread can call it.
#[must_use]
pub fn read_recovery_bytes(path: &Path) -> Option<Vec<u8>> {
    use rustix::fs::{open, Mode, OFlags};
    let flags = OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::NONBLOCK | OFlags::CLOEXEC;
    let file = fs::File::from(open(path, flags, Mode::empty()).ok()?);
    let metadata = file.metadata().ok()?;
    if !metadata.is_file() || metadata.len() > MAX_RECOVERY_BYTES {
        return None;
    }
    let mut bytes = Vec::new();
    // It may still grow after the size check.
    file.take(MAX_RECOVERY_BYTES + 1)
        .read_to_end(&mut bytes)
        .ok()?;
    (bytes.len() as u64 <= MAX_RECOVERY_BYTES).then_some(bytes)
}
fn read_fresh_recovery(path: &Path, now: f64) -> Value {
    read_recovery_bytes(path)
        .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
        .filter(|value| value.is_object() && fresh(value, now))
        .unwrap_or_else(|| json!({}))
}
pub fn read_recovery(path: &Path, now: f64) -> Value {
    let value = read_fresh_recovery(path, now);
    if matches!(
        value["state"].as_str(),
        Some("waiting" | "recovering" | "ready" | "stopped")
    ) {
        value
    } else {
        json!({})
    }
}
/// Percent of the eGPU start in progress, with the time drivingd reported it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StartupProgress {
    pub percent: u8,
    pub updated: f64,
}
impl StartupProgress {
    /// The same 3 s as `fresh`, counted from the report and not from its read.
    #[must_use]
    pub fn fresh(&self, now: f64) -> bool {
        (-1. ..3.).contains(&(now - self.updated))
    }
}
/// 100 right after the handover; none between attempts, after a stop, from an
/// older build or from a stale report.
#[must_use]
pub fn read_startup_progress(path: &Path, now: f64) -> Option<StartupProgress> {
    let value = read_fresh_recovery(path, now);
    let percent = u8::try_from(value["progress"].as_u64()?).ok()?;
    (percent <= 100).then_some(StartupProgress {
        percent,
        updated: numeric(&value["updated"])?,
    })
}
pub fn read_delivery(cache: &Path) -> Value {
    let value = read_json(&cache.join("status.json"));
    if numeric(&value["schema_version"]) == Some(1.)
        && matches!(
            value["state"].as_str(),
            Some(
                "checking"
                    | "downloading"
                    | "verifying"
                    | "ready"
                    | "waiting_for_ignition"
                    | "compiling"
                    | "compiled"
                    | "error"
                    | "waiting_for_network"
                    | "installing"
                    | "installed"
            )
        )
    {
        value
    } else {
        json!({})
    }
}
pub fn recovery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting" | "recovering" => Badge::new("eGPU RETRY", "loading"),
        "ready" => Badge::new("eGPU READY", "ready"),
        "stopped" => Badge::new("eGPU ERROR", "error"),
        _ => return None,
    })
}
pub fn delivery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting_for_network" => Badge::new(
            if value["error_code"] == "clock" {
                "eGPU CLOCK"
            } else {
                "eGPU NET"
            },
            "loading",
        ),
        "downloading" | "verifying" | "installing" => Badge::new("eGPU SETUP", "loading"),
        "installed" => Badge::new("eGPU NEXT", "ready"),
        "error" => Badge::new(
            if value["error_code"] == "rejected" {
                "eGPU FILE"
            } else {
                "eGPU ERROR"
            },
            "error",
        ),
        _ => return None,
    })
}
pub fn update_badge(value: &Value) -> Badge {
    match value["state"].as_str() {
        Some("waiting_internet") => {
            Badge::new("Jetson 업데이트 필요 · 인터넷 연결 대기", "loading")
        }
        Some("downloading") => {
            let percent = numeric(&value["fraction"])
                .filter(|value| (0. ..=1.).contains(value))
                .map_or_else(String::new, |value| {
                    format!(
                        " {:.0}%",
                        if value == 0. {
                            0.
                        } else {
                            (value * 100.).trunc()
                        }
                    )
                });
            Badge::new(format!("Jetson 업데이트 다운로드 중{percent}"), "loading")
        }
        Some("verifying") => Badge::new("Jetson 업데이트 검증·적용 중", "loading"),
        Some("failed") => Badge::new("Jetson 업데이트 실패 · 재시도 대기", "error"),
        _ => Badge::new("Jetson 업데이트 확인 중", "loading"),
    }
}
pub fn model_name(sha256: &str) -> String {
    match sha256 {
        "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec" => "Cinque v2".into(),
        crate::contract::SHA256 => "Native Cinque v3".into(),
        "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a" => "N16 Nav".into(),
        _ => format!("App model {}", sha256.chars().take(12).collect::<String>()),
    }
}

pub fn host_label(value: &Value, mode: &str) -> &'static str {
    if !value.is_object() {
        return "Jetlink";
    }
    let mode = if mode == "auto" {
        match peer::classify(value, "usb") {
            Some(Kind::Mac) => "usb",
            Some(Kind::Android) => "android",
            _ => "auto",
        }
    } else {
        mode
    };
    if mode == "ios" && peer::classify(value, "tcp") == Some(Kind::Ios) {
        return "iOS";
    }
    if mode == "android" && peer::classify(value, "usb") == Some(Kind::Android) {
        return "Android";
    }
    match value["carrot_host"].as_str() {
        Some("jetson") => return "jetSON",
        Some("mac") => return "MAC",
        _ => {}
    }
    if value["backend"] == "trt"
        && text(value.get("device").unwrap_or(&Value::String(String::new())))
            .to_lowercase()
            .contains("orin")
    {
        return "jetSON";
    }
    if mode == "usb" && peer::classify(value, "usb") == Some(Kind::Mac) {
        return "MAC";
    }
    "Jetlink"
}
#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub label: String,
    pub state: String,
    pub severity: String,
    pub reason: String,
    pub addresses: Vec<String>,
    pub temp_c: Option<Value>,
    pub active: bool,
    pub fresh: bool,
    /// The model the host serves or prepares, for the web's model library.
    pub sha256: Option<String>,
    /// Download/upload/build progress while preparing it.
    pub preparation: Value,
}
fn preparation_text(link: &Value, model: &Value) -> &'static str {
    if truth(&model["active"]) {
        return "";
    }
    let stage = link["preparation"]["stage"].as_str();
    match link["state"].as_str() {
        Some("connecting") => match stage {
            Some("usb-setup") => "USB 연결 준비 중",
            Some("network-setup") => "USB 통신 준비 중",
            Some("runtime-handoff") => "실행 프로그램 시작 중",
            Some("waiting-host") => "응답 대기 중",
            Some("usb-probe") => "응답 확인 중",
            Some("transport-selection") => "연결 장치 확인 중",
            _ => "연결 대기",
        },
        Some("loading") => match stage {
            Some("resident-wait") => "모델 준비 대기 · USB 유지",
            Some("waiting") => "시동 끄고 모델 준비 필요",
            _ => "모델 준비 중",
        },
        Some("ready") if truth(&model["warp_preparing"]) => "콤마 영상 준비 중",
        Some("ready") if !model.as_object().is_none_or(|value| value.is_empty()) => {
            "모델 전환 대기"
        }
        _ => "",
    }
}
pub fn diagnostics(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Diagnostics> {
    if !truth(&saved["peer"])
        && !matches!(
            saved["state"].as_str(),
            Some("connecting" | "loading" | "retrying" | "blocked")
        )
        && !truth(&model["active"])
    {
        return None;
    }
    let mut reason = preparation_text(link, model).to_owned();
    if matches!(
        link["preparation"]["stage"].as_str(),
        Some("waiting" | "resident-wait")
    ) {
        if let Some(message) = link["preparation"]["message"]
            .as_str()
            .filter(|text| !text.is_empty())
        {
            reason.push_str(" · ");
            reason.extend(message.chars().take(160));
        }
    }
    let mut result = Diagnostics {
        label: host_label(&saved["peer"], saved["transport"].as_str().unwrap_or("usb")).into(),
        state: link["state"].as_str().unwrap_or("disconnected").into(),
        severity: "unknown".into(),
        reason,
        addresses: Vec::new(),
        temp_c: None,
        active: truth(&model["active"]),
        fresh: false,
        sha256: link["sha256"]
            .as_str()
            .filter(|sha| sha.len() == 64 && sha.bytes().all(|b| b.is_ascii_hexdigit()))
            .map(str::to_owned),
        preparation: if link["state"] == "loading" {
            let item = &link["preparation"];
            serde_json::json!({
                "stage": item["stage"].as_str().map(|v| v.chars().take(40).collect::<String>()),
                "fraction": item["fraction"].as_f64().filter(|v| (0. ..=1.).contains(v)),
                "message": item["message"].as_str().map(|v| v.chars().take(200).collect::<String>()),
            })
        } else {
            Value::Null
        },
    };
    if link["state"] == "updating" && result.label == "jetSON" {
        let badge = update_badge(&link["host_update"]);
        result.severity = if badge.style == "error" {
            "error"
        } else {
            "warning"
        }
        .into();
        result.reason = badge.text;
        result.fresh = true;
        result.active = false;
        return Some(result);
    }
    let error = if !truth(&model["active"]) && truth(&model["error"]) {
        limited(&model["error"])
    } else {
        String::new()
    };
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error.clone();
    }
    if link["state"] == "waiting" && !truth(&model["active"]) && error.is_empty() {
        result.reason = "Host not connected".into();
        return Some(result);
    }
    if matches!(
        result.state.as_str(),
        "retrying" | "stopped" | "disconnected" | "waiting" | "blocked"
    ) {
        result.severity = "error".into();
        result.reason = if truth(&link["error"]) {
            limited(&link["error"])
        } else {
            "Host connection unavailable".into()
        };
        return Some(result);
    }
    let health = &link["telemetry"]["carrot_health"];
    let age = float(&link["telemetry_updated"])
        .zip(float(&health["age_s"]))
        .map(|(updated, age)| now - updated + age);
    if !age.is_some_and(|age| (0. ..3.).contains(&age)) {
        return Some(result);
    }
    result.fresh = true;
    result.severity = health["severity"]
        .as_str()
        .filter(|value| matches!(*value, "ok" | "warning" | "error" | "unknown"))
        .unwrap_or("unknown")
        .into();
    if result.severity != "ok" || result.reason.is_empty() {
        result.reason = health.get("reason").map_or_else(String::new, limited);
    }
    if numeric(&health["temp_c"])
        .is_some_and(|value| value.is_finite() && (-20. ..=150.).contains(&value))
    {
        result.temp_c = Some(health["temp_c"].clone());
    }
    if let Some(entries) = health["addresses"].as_array() {
        for entry in entries.iter().take(8) {
            let address = entry["address"]
                .as_str()
                .and_then(|value| value.parse::<IpAddr>().ok())
                .or_else(|| {
                    entry["address"]
                        .as_u64()
                        .and_then(|value| u32::try_from(value).ok())
                        .map(|value| IpAddr::V4(value.into()))
                });
            if let Some(address) = address {
                let local = match address {
                    IpAddr::V4(value) => value.is_link_local(),
                    IpAddr::V6(value) => value.is_unicast_link_local(),
                };
                if !address.is_loopback() && !address.is_unspecified() && !local {
                    result.addresses.push(address.to_string());
                }
            }
        }
    }
    if !error.is_empty() {
        result.severity = "error".into();
        result.reason = error;
    }
    Some(result)
}
pub fn badge(saved: &Value, link: &Value, model: &Value, now: f64) -> Option<Badge> {
    let mut label =
        host_label(&link["peer"], link["transport"].as_str().unwrap_or("usb")).to_owned();
    if link["state"] == "updating" && label == "jetSON" {
        return Some(update_badge(&link["host_update"]));
    }
    if let Some(health) = diagnostics(saved, link, model, now) {
        label = health.label;
        if health.state == "waiting" && health.severity == "unknown" {
            return None;
        }
        if health.severity == "error" {
            return Some(Badge::new(format!("{label} ERROR"), "error"));
        }
        if health.severity == "warning" {
            return Some(Badge::new(format!("{label} HOT"), "loading"));
        }
        if label == "jetSON"
            && link["state"] == "ready"
            && (!health.fresh || health.severity == "unknown")
        {
            return Some(Badge::new(format!("{label} DATA?"), "loading"));
        }
    }
    if truth(&model["active"]) {
        if label == "jetSON" {
            label.push_str(" 사용 중");
        }
        return Some(Badge::new(label, "active"));
    }
    let progress = preparation_text(link, model);
    if !progress.is_empty() {
        return Some(Badge::new(format!("{label} {progress}"), "loading"));
    }
    Some(match link["state"].as_str()? {
        "ready" => Badge::new(format!("{label} READY"), "ready"),
        "connecting" | "loading" => Badge::new(format!("{label} WAIT"), "loading"),
        "retrying" => Badge::new(format!("{label} RETRY"), "error"),
        _ => return None,
    })
}
pub fn write(path: &Path, value: &Value) -> std::io::Result<()> {
    let temporary = path.with_extension("tmp");
    fs::write(&temporary, serde_json::to_vec(value)?)?;
    fs::rename(temporary, path)
}

#[cfg(test)]
mod freshness_tests {
    use super::fresh;
    use serde_json::json;

    #[test]
    fn a_report_written_after_the_reader_sampled_its_clock_is_fresh() {
        // carrot d3268a253: the read follows the clock sample, so `updated`
        // can be slightly newer than `now`.
        assert!(fresh(&json!({"updated": 100.2}), 100.));
        assert!(fresh(&json!({"updated": 100.}), 102.9));
        assert!(!fresh(&json!({"updated": 100.}), 103.));
        assert!(!fresh(&json!({"updated": 105.}), 100.));
        assert!(!fresh(&json!({}), 100.));
    }

    #[test]
    fn setup_and_resident_wait_have_distinct_leases_and_nonerror_events() {
        use super::{badge, connection_event, diagnostics, read_link, write};
        use openpilot_logging::record::{Level, Record};

        let root = tempfile::tempdir().unwrap();
        let file = root.path().join("status.json");
        let setup =
            json!({"updated": 100., "state": "connecting", "preparation": {"stage": "usb-setup"}});
        write(&file, &setup).unwrap();
        assert_eq!(read_link(&file, 121.9), setup);
        assert_eq!(read_link(&file, 122.), json!({}));
        let mut waiting = json!({
            "updated":100.,"state":"loading","transport":"usb","peer":{"carrot_host":"jetson"},
            "sha256":"a".repeat(64),
            "preparation":{"stage":"resident-wait","message":"requires ignition off"},
        });
        write(&file, &waiting).unwrap();
        assert_eq!(read_link(&file, 102.9), waiting);
        assert_eq!(read_link(&file, 103.), json!({}));
        let empty = json!({});
        assert!(diagnostics(&waiting, &waiting, &empty, 101.)
            .unwrap()
            .reason
            .contains("requires ignition off"));
        assert_eq!(
            badge(&waiting, &waiting, &empty, 101.).unwrap().style,
            "loading"
        );
        let record = |value: &serde_json::Value| {
            Record::event(
                "jetlinkConnectionState",
                Vec::new(),
                connection_event(value),
            )
            .unwrap()
        };
        assert_eq!(record(&waiting).level, Level::Info);
        waiting["state"] = json!("retrying");
        assert_eq!(record(&waiting).level, Level::Error);
    }
}

#[cfg(test)]
mod startup_progress_tests {
    use super::*;

    #[test]
    fn only_a_fresh_whole_percent_is_shown() {
        let file = tempfile::NamedTempFile::new().unwrap();
        let at = |progress: Value, now: f64| {
            let report = json!({"state": "recovering", "updated": 50., "progress": progress});
            fs::write(file.path(), report.to_string()).unwrap();
            read_startup_progress(file.path(), now).map(|progress| progress.percent)
        };
        assert_eq!(at(json!(64), 51.), Some(64));
        assert_eq!(at(json!(100), 51.), Some(100));
        // An earlier drivingd's report is stale three seconds after it stopped.
        assert_eq!(at(json!(64), 53.), None);
        for odd in [json!(null), json!(101), json!(-1), json!(6.4), json!("64")] {
            assert_eq!(at(odd, 51.), None);
        }
        fs::write(file.path(), r#"{"state":"recovering","updated":50}"#).unwrap();
        assert_eq!(read_startup_progress(file.path(), 51.), None);
        assert_eq!(read_startup_progress(Path::new("/absent"), 51.), None);
    }

    #[test]
    fn oversized_linked_and_special_reports_are_refused_without_waiting() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("report.json");
        let report = r#"{"state":"recovering","updated":50,"progress":64}"#;
        let limit = usize::try_from(MAX_RECOVERY_BYTES).unwrap();
        let shown = |path: &Path| {
            (
                read_startup_progress(path, 51.).map(|progress| progress.percent),
                read_recovery(path, 51.)["state"].as_str().is_some(),
            )
        };
        // Valid JSON on both sides of the limit: only the size differs.
        fs::write(&path, format!("{report:<limit$}")).unwrap();
        assert_eq!(shown(&path), (Some(64), true));
        fs::write(&path, format!("{report:<0$}", limit + 1)).unwrap();
        assert_eq!(shown(&path), (None, false));

        fs::write(&path, report).unwrap();
        let link = root.path().join("link.json");
        std::os::unix::fs::symlink(&path, &link).unwrap();
        assert_eq!(shown(&link), (None, false));
        let pipe = root.path().join("pipe.json");
        rustix::fs::mknodat(
            rustix::fs::CWD,
            &pipe,
            rustix::fs::FileType::Fifo,
            rustix::fs::Mode::RUSR | rustix::fs::Mode::WUSR,
            0,
        )
        .unwrap();
        assert_eq!(shown(&pipe), (None, false));
        assert_eq!(shown(root.path()), (None, false));
    }
}
