//! Road Viewer RV1-Diag client: crash, event, snapshot and heartbeat.
//!
//! Port of ccnc-hda1 `selfdrive/carrot/server/road_viewer/diagnostics.py` (#280).
//! Reuses the pairing file written by Road Viewer pairing and the RV1
//! HMAC-SHA256 signature; nothing is sent while the device is not paired.
#![forbid(unsafe_code)]
mod payload;
#[cfg(feature = "blocking")]
mod blocking;

use hmac::{Hmac, Mac};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{io::Read, path::Path};

pub use payload::{
    bounded_toggle_values, is_rfc1918_ipv4, Crash, Device, Event, Heartbeat, Snapshot, EVENT_KINDS,
    SNAPSHOT_TRIGGERS,
};
#[cfg(feature = "blocking")]
pub use blocking::Blocking;

pub const CRASH_PATH: &str = "/api/device/diagnostics/crash";
pub const EVENT_PATH: &str = "/api/device/diagnostics/event";
pub const SNAPSHOT_PATH: &str = "/api/device/diagnostics/snapshot";
pub const HEARTBEAT_PATH: &str = "/api/device/heartbeat";

pub const MAX_CRASH_TMUX_BYTES: usize = 256 * 1024;
pub const MAX_CRASH_BODY_BYTES: usize = 512 * 1024;
pub const MAX_EVENT_MESSAGE_BYTES: usize = 4 * 1024;
pub const MAX_EVENT_TMUX_BYTES: usize = 512 * 1024;
pub const MAX_EVENT_BODY_BYTES: usize = 1024 * 1024;
pub const MAX_SNAPSHOT_TOGGLES_BYTES: usize = 1024 * 1024;
pub const MAX_SNAPSHOT_TMUX_BYTES: usize = 512 * 1024;
pub const MAX_SNAPSHOT_BODY_BYTES: usize = 2 * 1024 * 1024;
pub const MAX_HEARTBEAT_BODY_BYTES: usize = 4 * 1024;

pub const DEFAULT_DIAG_RETRY_DELAYS: [f64; 2] = [1.0, 2.0];
pub const DEFAULT_TIMEOUT_S: f64 = 15.0;
pub const HEARTBEAT_TIMEOUT_S: f64 = 5.0;
pub const DEFAULT_CREDENTIALS: &str = "/data/carrot/state/road_viewer_secret.json";
/// Cloudflare rejects default library agents with error 1010 (#298).
pub const USER_AGENT: &str = "CarrotPilot-RoadViewer/1.0";
const NON_RETRYABLE_STATUSES: [u16; 5] = [400, 401, 403, 404, 413];

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Credentials {
    pub url: String,
    pub device_id: String,
    device_secret: String,
}

fn lower_hex(value: &str, length: usize) -> bool {
    value.len() == length
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

/// Same acceptance as Python `road_viewer.config.normalize_url`: an https origin only.
fn normalize_url(value: &str) -> Option<String> {
    let trimmed = value.trim();
    if value.len() > 2048
        || trimmed
            .chars()
            .any(|c| c.is_whitespace() || c == '\\' || c.is_control())
        || trimmed.contains(['?', '#'])
    {
        return None;
    }
    let parsed = url::Url::parse(trimmed).ok()?;
    let host = parsed.host_str()?;
    if parsed.scheme() != "https"
        || !parsed.username().is_empty()
        || parsed.password().is_some()
        || !matches!(parsed.path(), "" | "/")
        || host.contains('%')
        || trimmed.trim_end_matches('/').ends_with(':')
    {
        return None;
    }
    Some(parsed.origin().ascii_serialization())
}

impl Credentials {
    /// `Ok(None)` when Road Viewer is not paired; `Err` when the file is unusable.
    pub fn load(path: &Path) -> Result<Option<Self>, String> {
        let file = match std::fs::File::open(path) {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err("credentials_corrupt".into()),
        };
        let mut bytes = Vec::new();
        file.take(8193)
            .read_to_end(&mut bytes)
            .map_err(|_| "credentials_corrupt".to_string())?;
        let mut credentials: Self =
            serde_json::from_slice(&bytes).map_err(|_| "credentials_corrupt".to_string())?;
        if !lower_hex(&credentials.device_id, 32) || !lower_hex(&credentials.device_secret, 64) {
            return Err("credentials_corrupt".into());
        }
        credentials.url = normalize_url(&credentials.url).ok_or("credentials_corrupt")?;
        Ok(Some(credentials))
    }

    /// RV1 signature (Road Viewer `src/auth.rs`). The secret is used as ASCII, never hex-decoded.
    pub fn signature(&self, method: &str, path: &str, timestamp: u64, nonce: &str, body: &[u8]) -> String {
        let canonical = format!(
            "RV1\n{}\n{timestamp}\n{nonce}\n{}\n{path}\n{:x}",
            self.device_id,
            method.to_uppercase(),
            Sha256::digest(body)
        );
        let mut mac = Hmac::<Sha256>::new_from_slice(self.device_secret.as_bytes())
            .expect("HMAC accepts any key length");
        mac.update(canonical.as_bytes());
        hex::encode(mac.finalize().into_bytes())
    }

    /// Headers for one signed POST, besides `User-Agent`.
    pub fn headers(&self, path: &str, timestamp: u64, nonce: &str, body: &[u8]) -> Vec<(&'static str, String)> {
        vec![
            ("Content-Type", "application/json".into()),
            ("X-RV-Device", self.device_id.clone()),
            ("X-RV-Timestamp", timestamp.to_string()),
            ("X-RV-Nonce", nonce.to_owned()),
            ("X-RV-Signature", self.signature("POST", path, timestamp, nonce, body)),
        ]
    }
}

/// `secrets.token_urlsafe(24)`.
pub fn nonce() -> String {
    use base64::Engine;
    let bytes: [u8; 24] = rand::random();
    base64::engine::general_purpose::URL_SAFE_NO_PAD.encode(bytes)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DiagResult {
    pub ok: bool,
    pub status: u16,
    pub skipped: bool,
    pub retryable: bool,
    pub error: String,
    pub attempts: u32,
}
impl DiagResult {
    fn skipped(error: &str) -> Self {
        Self {
            skipped: true,
            error: error.into(),
            ..Self::default()
        }
    }
    /// The caller may stop retrying: delivered, not paired, or permanently rejected.
    pub fn handled(&self) -> bool {
        self.ok || self.skipped || (!self.retryable && matches!(self.status, 400 | 413))
    }
}

/// One HTTP exchange; `Err` is a transport failure (retryable).
pub trait Transport {
    fn post(
        &mut self,
        url: &str,
        headers: &[(&'static str, String)],
        body: &[u8],
        timeout_s: f64,
    ) -> Result<(u16, Vec<u8>), String>;
    /// Wait before the next attempt; `false` stops retrying (shutdown).
    fn sleep(&mut self, seconds: f64) -> bool {
        std::thread::sleep(std::time::Duration::from_secs_f64(seconds.max(0.)));
        true
    }
    fn now(&self) -> u64 {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |value| value.as_secs())
    }
}

fn error_code(raw: &[u8], status: u16) -> String {
    serde_json::from_slice::<serde_json::Value>(raw)
        .ok()
        .and_then(|value| value.get("error").and_then(|e| e.as_str()).map(str::to_owned))
        .filter(|value| !value.is_empty())
        .unwrap_or_else(|| format!("http_{status}"))
}

/// `post_signed_json`: re-signs with a fresh timestamp and nonce on each attempt.
pub fn post_signed_json(
    transport: &mut impl Transport,
    credentials_path: &Path,
    path: &str,
    body: &[u8],
    max_body_bytes: usize,
    timeout_s: f64,
    retry_delays: &[f64],
) -> DiagResult {
    if !path.starts_with('/') || path.contains(['?', '#']) {
        return DiagResult {
            error: "unexpected_query".into(),
            ..DiagResult::default()
        };
    }
    let credentials = match Credentials::load(credentials_path) {
        Ok(Some(credentials)) => credentials,
        Ok(None) => return DiagResult::skipped("disconnected"),
        Err(error) => return DiagResult::skipped(&error),
    };
    if body.len() > max_body_bytes {
        return DiagResult {
            status: 413,
            error: "request_too_large".into(),
            ..DiagResult::default()
        };
    }
    let url = format!("{}{path}", credentials.url);
    let mut last = DiagResult {
        retryable: true,
        error: "unreachable".into(),
        ..DiagResult::default()
    };
    for attempt in 1..=(1 + retry_delays.len() as u32) {
        let mut headers = credentials.headers(path, transport.now(), &nonce(), body);
        headers.push(("User-Agent", USER_AGENT.into()));
        match transport.post(&url, &headers, body, timeout_s) {
            Ok((status, _)) if (200..300).contains(&status) => {
                return DiagResult {
                    ok: true,
                    status,
                    attempts: attempt,
                    ..DiagResult::default()
                }
            }
            Ok((status, raw)) => {
                let retryable = status == 429 || status >= 500;
                last = DiagResult {
                    status,
                    retryable,
                    error: error_code(&raw, status),
                    attempts: attempt,
                    ..DiagResult::default()
                };
                if NON_RETRYABLE_STATUSES.contains(&status) || !retryable {
                    return last;
                }
            }
            Err(error) => {
                last = DiagResult {
                    retryable: true,
                    error: if error.is_empty() { "unreachable".into() } else { error },
                    attempts: attempt,
                    ..DiagResult::default()
                }
            }
        }
        if let Some(delay) = retry_delays.get(attempt as usize - 1) {
            if !transport.sleep(*delay) {
                break;
            }
        }
    }
    last
}

/// Serializes like Python `json.dumps(payload, ensure_ascii=False, separators=(",", ":"))`.
pub fn body<T: serde::Serialize>(payload: &T) -> Vec<u8> {
    serde_json::to_vec(payload).unwrap_or_default()
}

#[cfg(test)]
mod tests;
