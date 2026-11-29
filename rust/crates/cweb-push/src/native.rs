use crate::{address, helpers, http::Http, DeviceState, DiagResult, Error, Payload, Platform, Status};
use openpilot_logging::producer::{Factory, Logger};
use openpilot_params::Params;
use openpilot_road_viewer_diag::{post_signed_json, HEARTBEAT_PATH, MAX_HEARTBEAT_BODY_BYTES};
use std::{
    io::Write,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};

pub struct Native {
    params: Params,
    logger: Logger,
    runtime: tokio::runtime::Runtime,
    stop: Arc<AtomicBool>,
    credentials: PathBuf,
    pub fixture_ip: Option<PathBuf>,
}
impl Native {
    pub fn new(
        fixture_ip: Option<PathBuf>,
        credentials: PathBuf,
        stop: Arc<AtomicBool>,
    ) -> Result<Self, Error> {
        Ok(Self {
            params: Params::for_runtime()?,
            logger: Factory::for_runtime()?.logger(),
            runtime: tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()?,
            fixture_ip,
            credentials,
            stop,
        })
    }
    fn param(&mut self, key: &str) -> String {
        openpilot_params_typed::get_string(&self.params, key, &mut self.logger)
            .ok()
            .flatten()
            .map(|value| helpers::strip(&value).to_owned())
            .unwrap_or_default()
    }
}
fn clock(id: rustix::time::ClockId) -> f64 {
    let value = rustix::time::clock_gettime(id);
    value.tv_sec as f64 + value.tv_nsec as f64 * 1e-9
}
impl Platform for Native {
    fn monotonic(&self) -> f64 {
        clock(rustix::time::ClockId::Monotonic)
    }
    fn wall_seconds(&self) -> f64 {
        clock(rustix::time::ClockId::Realtime)
    }
    fn local_ip(&mut self, iface: &str) -> String {
        match &self.fixture_ip {
            Some(path) => std::fs::read_to_string(path)
                .map(|value| helpers::usable_ip(&value))
                .unwrap_or_default(),
            None => address::local_ip(iface),
        }
    }
    fn device_state(&mut self) -> DeviceState {
        let onroad = self.param("IsOnroad");
        DeviceState {
            is_onroad: matches!(onroad.to_lowercase().as_str(), "1" | "true" | "yes" | "on"),
            branch: self.param("GitBranch"),
            commit: self.param("GitCommit"),
            car_name: self.param("CarName"),
        }
    }
    fn post(&mut self, payload: &Payload, timeout_s: f64, retry_delays: &[f64]) -> Result<DiagResult, Error> {
        let body = openpilot_road_viewer_diag::body(payload);
        let mut transport = Http {
            runtime: &self.runtime,
            stop: &self.stop,
        };
        let result = post_signed_json(
            &mut transport,
            &self.credentials,
            HEARTBEAT_PATH,
            &body,
            MAX_HEARTBEAT_BODY_BYTES,
            timeout_s,
            retry_delays,
        );
        if self.stop.load(Ordering::Relaxed) {
            return Err(Error::Stopped);
        }
        Ok(result)
    }
    fn emit(&mut self, status: Status) -> Result<(), Error> {
        let mut output = std::io::stdout().lock();
        writeln!(output, "[cweb_push] {}", serde_json::to_string(&status)?)?;
        output.flush()?;
        Ok(())
    }
}
