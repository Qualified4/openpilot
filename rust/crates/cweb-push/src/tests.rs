//! Same scenarios as ccnc-hda1 `road_viewer/tests/test_diagnostics.py`
//! `test_heartbeat_reporter_ip_change_fast_retry_and_45s_keepalive` and
//! `test_heartbeat_reporter_hotspot_switch_disconnect_reconnect_and_backoff`.
use crate::*;

struct Fake {
    now: f64,
    ip: String,
    device: DeviceState,
    result: DiagResult,
    sent: Vec<(Payload, Vec<f64>)>,
    emitted: Vec<Status>,
}
impl Platform for Fake {
    fn monotonic(&self) -> f64 {
        self.now
    }
    fn wall_seconds(&self) -> f64 {
        1795920000.0 + self.now
    }
    fn local_ip(&mut self, _iface: &str) -> String {
        self.ip.clone()
    }
    fn device_state(&mut self) -> DeviceState {
        self.device.clone()
    }
    fn post(&mut self, payload: &Payload, _timeout: f64, retry: &[f64]) -> Result<DiagResult, Error> {
        self.sent.push((payload.clone(), retry.to_vec()));
        Ok(self.result.clone())
    }
    fn emit(&mut self, status: Status) -> Result<(), Error> {
        self.emitted.push(status);
        Ok(())
    }
}
fn fake(ip: &str, commit: &str) -> Fake {
    Fake {
        now: 100.,
        ip: ip.into(),
        device: DeviceState {
            is_onroad: false,
            branch: "ccnc-hda1".into(),
            commit: commit.into(),
            car_name: "HYUNDAI_IONIQ_5".into(),
        },
        result: ok(),
        sent: Vec::new(),
        emitted: Vec::new(),
    }
}
fn ok() -> DiagResult {
    DiagResult {
        ok: true,
        status: 200,
        attempts: 1,
        ..DiagResult::default()
    }
}
const FAST: [f64; 3] = [0.5, 1.0, 2.0];

#[test]
fn ip_change_fast_retry_and_45s_keepalive() {
    let mut io = fake("192.168.1.42", "bd0c18655");
    let mut reporter = Reporter::new(Config::default());

    assert!(reporter.step(&mut io, true).unwrap());
    let (payload, retry) = io.sent.last().unwrap();
    assert_eq!((payload.local_ip.as_str(), payload.port, payload.is_onroad), ("192.168.1.42", 7000, false));
    assert_eq!(payload.commit.as_deref(), Some("bd0c18655"));
    assert_eq!(retry, &FAST);

    io.now += 20.;
    assert!(!reporter.step(&mut io, false).unwrap());
    assert_eq!(io.sent.len(), 1);

    io.now += 25.;
    assert!(reporter.step(&mut io, false).unwrap());
    assert_eq!(io.sent.len(), 2);
    assert!(io.sent[1].1.is_empty());

    io.now += 5.;
    io.device.is_onroad = true;
    assert!(reporter.step(&mut io, false).unwrap());
    assert_eq!(io.sent.len(), 3);
    assert!(io.sent[2].0.is_onroad && io.sent[2].1.is_empty());

    io.ip = "100.64.1.5".into();
    assert!(!reporter.step(&mut io, true).unwrap());
    assert_eq!(io.sent.len(), 3);
    assert_eq!(io.emitted.last().unwrap().state, StatusKind::NoRfc1918Ip);

    io.ip = "10.0.0.55".into();
    assert!(reporter.step(&mut io, true).unwrap());
    assert_eq!(io.sent[3].0.local_ip, "10.0.0.55");
    assert_eq!(io.sent[3].1, FAST);

    io.now += 5.;
    io.device.branch = "ccnc-hda1-rust".into();
    assert!(reporter.step(&mut io, false).unwrap(), "branch change is a state change");
}

#[test]
fn hotspot_switch_disconnect_reconnect_and_backoff() {
    let mut io = fake("192.168.1.133", "b114e16fc");
    let mut reporter = Reporter::new(Config::default());
    assert!(reporter.step(&mut io, false).unwrap());
    assert_eq!(reporter.last_sent_ip, "192.168.1.133");

    io.now += 60.;
    io.ip.clear();
    assert!(!reporter.step(&mut io, true).unwrap());
    assert_eq!(reporter.last_sent_ip, "192.168.1.133");
    assert_eq!(io.sent.len(), 1);

    io.ip = "10.75.244.106".into();
    io.device.is_onroad = true;
    io.result = DiagResult {
        retryable: true,
        error: "unreachable".into(),
        attempts: 4,
        ..DiagResult::default()
    };
    assert!(!reporter.step(&mut io, true).unwrap());
    assert_eq!(io.sent.len(), 2);
    assert_eq!(io.sent[1].1, FAST);
    assert_eq!(reporter.last_sent_ip, "192.168.1.133");
    assert_eq!(reporter.next_wait_s(&io, true), 5.0);

    io.now += 5.;
    assert_eq!(reporter.next_wait_s(&io, true), 0.0);
    io.result = ok();
    assert!(reporter.step(&mut io, false).unwrap());
    assert_eq!(io.sent.len(), 3);
    assert_eq!(reporter.last_sent_ip, "10.75.244.106");
    assert!(reporter.last_failed_at.is_none());
    assert_eq!(reporter.next_wait_s(&io, true), 5.0);
}

#[test]
fn unpaired_waits_and_first_wait_is_short() {
    let mut io = fake("192.168.1.10", "c");
    let mut reporter = Reporter::new(Config::default());
    assert_eq!(reporter.next_wait_s(&io, true), 1.0);
    assert_eq!(reporter.next_wait_s(&io, false), 1.0);
    io.result = DiagResult {
        skipped: true,
        error: "disconnected".into(),
        ..DiagResult::default()
    };
    assert!(!reporter.step(&mut io, false).unwrap());
    assert!(reporter.last_failed_at.is_none());
    assert_eq!(reporter.last_sent_at, Some(100.));
    assert!(io.emitted.is_empty());
    assert_eq!(reporter.next_wait_s(&io, true), 5.0);
}

#[test]
fn dry_run_records_without_posting() {
    let mut io = fake("192.168.1.10", "c");
    let mut reporter = Reporter::new(Config {
        dry_run: true,
        ..Config::default()
    });
    assert!(reporter.step(&mut io, false).unwrap());
    assert!(io.sent.is_empty());
    let line = serde_json::to_string(io.emitted.last().unwrap()).unwrap();
    assert!(line.starts_with(r#"{"state":"dry_run","ts":1795920100,"last_sent_ip":"192.168.1.10","reason":"ip_change""#), "{line}");
}
