use serde::Serialize;

pub use openpilot_road_viewer_diag::{DiagResult, Heartbeat as Payload};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("reporter stopped")]
    Stopped,
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Logging(#[from] openpilot_logging::Error),
    #[error("{0}")]
    Contract(String),
}

/// Same defaults as ccnc-hda1 `cweb_push.RoadViewerHeartbeatReporter`.
#[derive(Clone, Debug)]
pub struct Config {
    /// Road Viewer pairing file; the heartbeat is skipped while it is absent.
    pub credentials: String,
    pub iface: String,
    pub port: i64,
    pub timeout_s: f64,
    pub heartbeat_interval_s: f64,
    pub state_check_interval_s: f64,
    pub fallback_poll_s: f64,
    pub dry_run: bool,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            credentials: openpilot_road_viewer_diag::DEFAULT_CREDENTIALS.into(),
            iface: "wlan0".into(),
            port: 7000,
            timeout_s: 5.,
            heartbeat_interval_s: 45.,
            state_check_interval_s: 5.,
            fallback_poll_s: 5.,
            dry_run: false,
        }
    }
}

/// Device fields the Road Viewer heartbeat carries besides the address.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DeviceState {
    pub is_onroad: bool,
    pub branch: String,
    pub commit: String,
    pub car_name: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StatusKind {
    NoRfc1918Ip,
    DryRun,
    Sent,
    Failed,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Reason {
    IpChange,
    StateChange,
    Periodic,
}

/// One `[cweb_push] {json}` status line (Python `_status`).
#[derive(Clone, Debug, Serialize)]
pub struct Status {
    pub state: StatusKind,
    pub ts: i64,
    pub last_sent_ip: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<Reason>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ip: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub is_onroad: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub http_status: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub attempts: Option<u32>,
}

pub trait Platform {
    fn monotonic(&self) -> f64;
    fn wall_seconds(&self) -> f64;
    /// RFC1918 IPv4 of `iface`, else of the default route, else empty.
    fn local_ip(&mut self, iface: &str) -> String;
    fn device_state(&mut self) -> DeviceState;
    /// Signed POST with these retry delays; `skipped` when not paired.
    fn post(&mut self, payload: &Payload, timeout_s: f64, retry_delays: &[f64]) -> Result<DiagResult, Error>;
    fn emit(&mut self, status: Status) -> Result<(), Error>;
}
