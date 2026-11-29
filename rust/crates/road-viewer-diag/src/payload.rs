//! Payload builders with the Python field order, limits and truncation.
use serde::Serialize;
use serde_json::{Map, Value};
use std::net::Ipv4Addr;

pub const EVENT_KINDS: [&str; 6] = [
    "exception",
    "log",
    "can_error",
    "spi_error",
    "egpu_error",
    "tmux_send",
];
pub const SNAPSHOT_TRIGGERS: [&str; 3] = ["onroad_60s", "boot", "manual"];

/// Canonical dotted-quad RFC1918 address only (10/8, 172.16/12, 192.168/16).
pub fn is_rfc1918_ipv4(value: &str) -> bool {
    let canonical = value.split('.').count() == 4
        && value.split('.').all(|part| {
            !part.is_empty()
                && part.len() <= 3
                && part.bytes().all(|b| b.is_ascii_digit())
                && (part == "0" || !part.starts_with('0'))
        });
    canonical && value.parse::<Ipv4Addr>().is_ok_and(|ip| ip.is_private())
}

fn tail(text: &str, max: usize) -> String {
    if text.len() <= max {
        return text.into();
    }
    text[text.ceil_char_boundary(text.len() - max)..].into()
}
fn head(text: &str, max: usize) -> String {
    text[..text.floor_char_boundary(max.min(text.len()))].into()
}
fn clean(value: Option<&str>, max_chars: usize) -> Option<String> {
    let text = value?.trim();
    (!text.is_empty()).then(|| text.chars().take(max_chars).collect())
}
fn client_id(value: Option<&str>) -> String {
    match value {
        Some(id)
            if (1..=64).contains(&id.len())
                && id
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b"_.-".contains(&b)) =>
        {
            id.into()
        }
        _ => uuid::Uuid::new_v4().simple().to_string(),
    }
}
fn timestamp(value: Option<f64>) -> f64 {
    match value {
        Some(ts) if ts.is_finite() && ts > 0. => ts,
        _ => std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0., |value| value.as_secs_f64()),
    }
}

fn compact_len(value: &Value) -> usize {
    serde_json::to_vec(value).map_or(usize::MAX, |bytes| bytes.len())
}
/// Keep whole entries within budget, smallest first (same rule as Python).
pub fn bounded_toggle_values(values: Map<String, Value>, max_bytes: usize) -> Map<String, Value> {
    if compact_len(&Value::Object(values.clone())) <= max_bytes {
        return values;
    }
    let mut items: Vec<(usize, String, Value)> = values
        .into_iter()
        .map(|(key, value)| {
            let size = compact_len(&Value::Object(Map::from_iter([(key.clone(), value.clone())])));
            (size, key, value)
        })
        .collect();
    items.sort_by(|a, b| (a.0, &a.1).cmp(&(b.0, &b.1)));
    let mut used = 2;
    let mut bounded = Map::new();
    for (size, key, value) in items {
        if used + size > max_bytes {
            continue;
        }
        used += size;
        bounded.insert(key, value);
    }
    bounded
}

/// Optional device fields shared by every payload.
#[derive(Clone, Debug, Default)]
pub struct Device {
    pub branch: Option<String>,
    pub commit: Option<String>,
    pub car_name: Option<String>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Crash {
    pub event_id: String,
    pub process_name: String,
    pub exit_code: i64,
    pub tmux: String,
    pub ts: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pid: Option<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub signal: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub commit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub car_name: Option<String>,
}
impl Crash {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        process_name: &str,
        exit_code: i64,
        tmux: &str,
        ts: Option<f64>,
        event_id: Option<&str>,
        pid: Option<i64>,
        signal: Option<&str>,
        branch: Option<&str>,
        commit: Option<&str>,
        car_name: Option<&str>,
    ) -> Option<Self> {
        Some(Self {
            event_id: client_id(event_id),
            process_name: clean(Some(process_name), 128)?,
            exit_code,
            tmux: tail(tmux, crate::MAX_CRASH_TMUX_BYTES),
            ts: timestamp(ts),
            pid: pid.filter(|pid| *pid >= 0),
            signal: clean(signal, 32),
            branch: clean(branch, 128),
            commit: clean(commit, 64),
            car_name: clean(car_name, 128),
        })
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Event {
    pub event_id: String,
    pub kind: String,
    pub tmux_log: String,
    pub ts: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub commit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub car_name: Option<String>,
}
impl Event {
    pub fn new(
        kind: &str,
        tmux_log: &str,
        ts: Option<f64>,
        event_id: Option<&str>,
        message: Option<&str>,
        device: &Device,
    ) -> Option<Self> {
        if !EVENT_KINDS.contains(&kind) {
            return None;
        }
        Some(Self {
            event_id: client_id(event_id),
            kind: kind.into(),
            tmux_log: tail(tmux_log, crate::MAX_EVENT_TMUX_BYTES),
            ts: timestamp(ts),
            message: message
                .map(|m| head(m.trim(), crate::MAX_EVENT_MESSAGE_BYTES))
                .filter(|m| !m.is_empty()),
            branch: clean(device.branch.as_deref(), 128),
            commit: clean(device.commit.as_deref(), 64),
            car_name: clean(device.car_name.as_deref(), 128),
        })
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Snapshot {
    pub snapshot_id: String,
    pub trigger: String,
    pub toggle_values: Map<String, Value>,
    pub ts: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tmux_log: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub commit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub car_name: Option<String>,
}
impl Snapshot {
    pub fn new(
        toggle_values: Map<String, Value>,
        ts: Option<f64>,
        snapshot_id: Option<&str>,
        trigger: &str,
        tmux_log: Option<&str>,
        device: &Device,
    ) -> Option<Self> {
        if !SNAPSHOT_TRIGGERS.contains(&trigger) {
            return None;
        }
        Some(Self {
            snapshot_id: client_id(snapshot_id),
            trigger: trigger.into(),
            toggle_values: bounded_toggle_values(toggle_values, crate::MAX_SNAPSHOT_TOGGLES_BYTES),
            ts: timestamp(ts),
            tmux_log: tmux_log.map(|text| tail(text, crate::MAX_SNAPSHOT_TMUX_BYTES)),
            branch: clean(device.branch.as_deref(), 128),
            commit: clean(device.commit.as_deref(), 64),
            car_name: clean(device.car_name.as_deref(), 128),
        })
    }
}

#[derive(Clone, Debug, Serialize, serde::Deserialize)]
pub struct Heartbeat {
    pub local_ip: String,
    pub port: i64,
    pub is_onroad: bool,
    pub ts: f64,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub branch: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub commit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub car_name: Option<String>,
}
impl Heartbeat {
    pub fn new(local_ip: &str, is_onroad: bool, ts: Option<f64>, port: i64, device: &Device) -> Option<Self> {
        if !is_rfc1918_ipv4(local_ip) || !(1..=65535).contains(&port) {
            return None;
        }
        Some(Self {
            local_ip: local_ip.into(),
            port,
            is_onroad,
            ts: timestamp(ts),
            branch: clean(device.branch.as_deref(), 128),
            commit: clean(device.commit.as_deref(), 64),
            car_name: clean(device.car_name.as_deref(), 128),
        })
    }
}
