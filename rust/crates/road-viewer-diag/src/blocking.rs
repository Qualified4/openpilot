//! Blocking ureq transport for daemons that already run uploads off their main loop.
use crate::{
    post_signed_json, Crash, DiagResult, Event, Snapshot, Transport,
    CRASH_PATH, DEFAULT_CREDENTIALS, DEFAULT_TIMEOUT_S, EVENT_PATH, MAX_CRASH_BODY_BYTES,
    MAX_EVENT_BODY_BYTES, MAX_SNAPSHOT_BODY_BYTES, SNAPSHOT_PATH,
};
use std::{io::Read, path::PathBuf, time::Duration};

pub struct Blocking {
    pub credentials: PathBuf,
}
impl Default for Blocking {
    fn default() -> Self {
        Self {
            credentials: DEFAULT_CREDENTIALS.into(),
        }
    }
}

struct Ureq;
impl Transport for Ureq {
    fn post(
        &mut self,
        url: &str,
        headers: &[(&'static str, String)],
        body: &[u8],
        timeout_s: f64,
    ) -> Result<(u16, Vec<u8>), String> {
        let timeout = Duration::try_from_secs_f64(timeout_s).map_err(|e| e.to_string())?;
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .http_status_as_error(false)
            .max_redirects(0)
            .timeout_global(Some(timeout))
            .accept_encoding("identity")
            .build()
            .into();
        let mut request = agent.post(url);
        for (name, value) in headers {
            request = request.header(*name, value);
        }
        let mut response = request.send(body).map_err(|e| e.to_string())?;
        let status = response.status().as_u16();
        let mut raw = Vec::new();
        let _ = response
            .body_mut()
            .as_reader()
            .take(64 * 1024)
            .read_to_end(&mut raw);
        Ok((status, raw))
    }
}

impl Blocking {
    pub fn send_crash(&self, payload: &Crash, retry_delays: &[f64]) -> DiagResult {
        let body = crate::body(payload);
        post_signed_json(&mut Ureq, &self.credentials, CRASH_PATH, &body, MAX_CRASH_BODY_BYTES, DEFAULT_TIMEOUT_S, retry_delays)
    }
    pub fn send_event(&self, payload: &Event) -> DiagResult {
        let body = crate::body(payload);
        post_signed_json(&mut Ureq, &self.credentials, EVENT_PATH, &body, MAX_EVENT_BODY_BYTES, DEFAULT_TIMEOUT_S, &crate::DEFAULT_DIAG_RETRY_DELAYS)
    }
    pub fn send_snapshot(&self, payload: &Snapshot) -> DiagResult {
        let body = crate::body(payload);
        post_signed_json(&mut Ureq, &self.credentials, SNAPSHOT_PATH, &body, MAX_SNAPSHOT_BODY_BYTES, DEFAULT_TIMEOUT_S, &crate::DEFAULT_DIAG_RETRY_DELAYS)
    }
}
