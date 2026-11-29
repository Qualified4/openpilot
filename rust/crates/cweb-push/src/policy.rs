//! Port of ccnc-hda1 `cweb_push.RoadViewerHeartbeatReporter` (#280, #298).
use crate::{Config, Error, Payload, Platform, Reason, Status, StatusKind};
use openpilot_road_viewer_diag::{is_rfc1918_ipv4, Device};

/// Retries right after an IP change ride out post-DHCP routing setup.
pub const IP_CHANGE_RETRY_DELAYS: [f64; 3] = [0.5, 1.0, 2.0];

pub struct Reporter {
    pub config: Config,
    pub last_sent_ip: String,
    pub last_sent_onroad: Option<bool>,
    pub last_sent_branch: Option<String>,
    pub last_sent_at: Option<f64>,
    pub last_failed_at: Option<f64>,
}
impl Reporter {
    pub fn new(mut config: Config) -> Self {
        config.heartbeat_interval_s = config.heartbeat_interval_s.max(5.);
        config.state_check_interval_s = config.state_check_interval_s.max(0.1);
        config.fallback_poll_s = config.fallback_poll_s.max(0.1);
        Self {
            config,
            last_sent_ip: String::new(),
            last_sent_onroad: None,
            last_sent_branch: None,
            last_sent_at: None,
            last_failed_at: None,
        }
    }
    fn status(&self, state: StatusKind, io: &impl Platform) -> Status {
        Status {
            state,
            ts: io.wall_seconds() as i64,
            last_sent_ip: self.last_sent_ip.clone(),
            reason: None,
            ip: None,
            is_onroad: None,
            branch: None,
            http_status: None,
            error: None,
            attempts: None,
        }
    }
    fn tagged(&self, state: StatusKind, io: &impl Platform, reason: Reason, ip: &str) -> Status {
        let mut value = self.status(state, io);
        value.reason = Some(reason);
        value.ip = Some(ip.into());
        value
    }
    fn record(&mut self, ip: &str, onroad: bool, branch: &str, at: f64) {
        self.last_sent_ip = ip.into();
        self.last_sent_onroad = Some(onroad);
        self.last_sent_branch = Some(branch.into());
        self.last_sent_at = Some(at);
    }

    /// One check; `true` when a heartbeat was sent (or dry-run recorded).
    pub fn step(&mut self, io: &mut impl Platform, netlink_event: bool) -> Result<bool, Error> {
        let now = io.monotonic();
        let ip = io.local_ip(&self.config.iface);
        if ip.is_empty() || !is_rfc1918_ipv4(&ip) {
            if netlink_event {
                io.emit(self.status(StatusKind::NoRfc1918Ip, io))?;
            }
            return Ok(false);
        }
        let device = io.device_state();
        let ip_changed = ip != self.last_sent_ip;
        let state_changed = self.last_sent_onroad != Some(device.is_onroad)
            || self.last_sent_branch.as_deref() != Some(device.branch.as_str());
        let periodic_due = self
            .last_sent_at
            .is_none_or(|at| now - at >= self.config.heartbeat_interval_s);
        if !(ip_changed || state_changed || periodic_due) {
            return Ok(false);
        }
        let reason = if ip_changed {
            Reason::IpChange
        } else if state_changed {
            Reason::StateChange
        } else {
            Reason::Periodic
        };
        let retry_delays: &[f64] = if ip_changed { &IP_CHANGE_RETRY_DELAYS } else { &[] };
        if self.config.dry_run {
            self.record(&ip, device.is_onroad, &device.branch, now);
            let mut value = self.tagged(StatusKind::DryRun, io, reason, &ip);
            value.is_onroad = Some(device.is_onroad);
            value.branch = Some(device.branch.clone());
            io.emit(value)?;
            return Ok(true);
        }
        let fields = Device {
            branch: Some(device.branch.clone()),
            commit: Some(device.commit.clone()),
            car_name: Some(device.car_name.clone()),
        };
        let Some(payload) = Payload::new(&ip, device.is_onroad, Some(io.wall_seconds()), self.config.port, &fields) else {
            return Ok(false);
        };
        let result = io.post(&payload, self.config.timeout_s, retry_delays)?;
        if result.ok {
            let at = io.monotonic();
            self.record(&ip, device.is_onroad, &device.branch, at);
            self.last_failed_at = None;
            let mut value = self.tagged(StatusKind::Sent, io, reason, &ip);
            value.is_onroad = Some(device.is_onroad);
            value.http_status = Some(result.status);
            io.emit(value)?;
            return Ok(true);
        }
        if result.skipped {
            // Unpaired or invalid credentials: wait a period instead of spinning.
            self.last_sent_at = Some(io.monotonic());
            self.last_failed_at = None;
            return Ok(false);
        }
        self.last_failed_at = Some(io.monotonic());
        let mut value = self.tagged(StatusKind::Failed, io, reason, &ip);
        value.http_status = Some(result.status);
        value.error = Some(result.error.chars().take(240).collect());
        value.attempts = Some(result.attempts);
        io.emit(value)?;
        Ok(false)
    }

    /// Seconds to wait for a Netlink event (or to sleep) before the next `step`.
    pub fn next_wait_s(&self, io: &impl Platform, netlink_available: bool) -> f64 {
        let base = if netlink_available {
            self.config.state_check_interval_s
        } else {
            self.config.fallback_poll_s
        };
        let now = io.monotonic();
        if let Some(failed) = self.last_failed_at {
            let cooldown = base - (now - failed);
            if cooldown > 0. {
                return cooldown;
            }
        }
        let Some(sent) = self.last_sent_at else {
            return base.min(1.);
        };
        let remaining = self.config.heartbeat_interval_s - (now - sent);
        if remaining <= 0. {
            0.
        } else {
            base.min(remaining)
        }
    }
}
