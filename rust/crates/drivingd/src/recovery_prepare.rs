//! Source-matched AMD-only preparation, called solely by the recovery worker.
use crate::{
    usb_model::{Controls, UsbModel},
    Error,
};
use openpilot_usbgpu::{
    client::Launch,
    worker_artifact,
    worker_progress::{LoadProgress, PREPARED, WORKER_READY},
};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone)]
pub struct Preparation {
    pub model: PathBuf,
    pub worker: PathBuf,
    pub assets: PathBuf,
    pub camera: [u32; 2],
    pub identity: serde_json::Value,
    pub asset_manifest_sha256: String,
    /// The selected model's SHA-256 (from the selection, not installed.json).
    pub model_sha256: String,
}
impl Preparation {
    fn identity(model: &Path, assets: &Path) -> Result<serde_json::Value, Error> {
        if !openpilot_usbgpu::local_artifact::is_local(model) {
            return openpilot_usbgpu::model_delivery::packaged::identity(model).map_err(|error| {
                openpilot_usbgpu::Error::Protocol(format!("eGPU identity: {error}")).into()
            });
        }
        let current = assets
            .join("local")
            .join(
                model
                    .file_name()
                    .ok_or(Error::Contract("local model filename missing"))?,
            )
            .join("current.json");
        Ok(serde_json::from_slice(&fs::read(current)?).map_err(openpilot_usbgpu::Error::from)?)
    }

    pub fn capture(
        model: &Path,
        worker: &Path,
        assets: &Path,
        camera: [u32; 2],
        model_sha256: &str,
    ) -> Result<Self, Error> {
        let identity = Self::identity(model, assets)?;
        let binding = worker_artifact::bind(model, assets, model_sha256).map_err(|error| {
            openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
        })?;
        Ok(Self {
            model: model.to_owned(),
            worker: worker.to_owned(),
            assets: assets.to_owned(),
            camera,
            identity,
            asset_manifest_sha256: binding.manifest_sha256().into(),
            model_sha256: model_sha256.into(),
        })
    }
    /// `startup`: the drive's first eGPU load. carrot loads it at modeld start
    /// with no memory floor; the floor below is carrot's rule for background
    /// recovery only (egpu_recovery.py). Applying it at startup refused Light
    /// Speed 2 on the IONIQ 9 (comma four) on every drive.
    pub fn prepare(
        self,
        cancelled: Arc<AtomicBool>,
        startup: bool,
        progress: &LoadProgress,
    ) -> Result<UsbModel, String> {
        self.prepare_inner(cancelled, startup, progress)
            .map_err(|error| error.to_string())
    }
    fn prepare_inner(
        self,
        cancelled: Arc<AtomicBool>,
        startup: bool,
        progress: &LoadProgress,
    ) -> Result<UsbModel, Error> {
        let started = Instant::now();
        let identity = Self::identity(&self.model, &self.assets)?;
        if identity != self.identity
            || self
                .model
                .parent()
                .is_none_or(|parent| parent.join("rejected").exists())
        {
            return Err(Error::Contract(
                "eGPU recovery artifact changed or rejected",
            ));
        }
        let available = mem_available(&fs::read_to_string("/proc/meminfo")?)
            .ok_or(Error::Contract("recovery MemAvailable missing"))?;
        if !startup && available < memory_floor(self.model.metadata()?.len()) {
            return Err(Error::Contract(
                "insufficient memory for background eGPU recovery",
            ));
        }
        let binding = worker_artifact::bind(&self.model, &self.assets, &self.model_sha256)
            .map_err(|error| {
                openpilot_usbgpu::Error::Protocol(format!("native model assets: {error}"))
            })?;
        if binding.manifest_sha256() != self.asset_manifest_sha256 {
            return Err(Error::Contract("eGPU recovery asset manifest changed"));
        }
        // On this background thread, never the frame loop: open the eGPU's
        // USB node when udev left it root-only (late enumeration, replug,
        // no rule on a read-only /etc). A no-op when it is already open.
        openpilot_runtime_core::usb_access::grant(
            std::path::Path::new("/"),
            &mut openpilot_runtime_core::usb_access::sudo,
        );
        let launching = Instant::now();
        let mut model = UsbModel::launch_recovery_with_assets(
            Launch {
                worker: &self.worker,
                model: &self.model,
                camera: self.camera,
                timeout: openpilot_usbgpu::client::LOAD_INACTIVITY,
                cancelled: Arc::clone(&cancelled),
                progress: Some(progress),
            },
            &binding,
        )?;
        // Use the artifact identity already verified by this worker.
        model.model_sha256 = identity["pickle"]["sha256"]
            .as_str()
            .or_else(|| identity["pickle_sha256"].as_str())
            .or_else(|| identity["model_sha256"].as_str())
            .map(Box::from);
        let warmup = Instant::now();
        Self::probe(&mut model, &cancelled, progress)?;
        let prepared = Instant::now();
        let _ = progress.timings.set(preparation_timings(
            &model.client.startup_notes().unwrap_or_default(),
            launching - started,
            warmup - launching,
            prepared - warmup,
        ));
        progress.advance(PREPARED);
        Ok(model)
    }
    fn probe(
        model: &mut UsbModel,
        cancelled: &AtomicBool,
        progress: &LoadProgress,
    ) -> Result<(), Error> {
        let frames = vec![0; model.client.info.frame_size];
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        for (index, done) in (0..PROBE_FRAMES).zip(WORKER_READY + 1..) {
            if cancelled.load(Ordering::Acquire) {
                return Err(openpilot_usbgpu::Error::Cancelled.into());
            }
            model.update(Controls {
                desire: 0,
                is_rhd: false,
                lateral_time: 0.2,
                longitudinal_time: 0.2,
            });
            let started = Instant::now();
            model.infer(&frames, &frames, [identity, identity])?;
            if started.elapsed() > probe_frame_limit(index) {
                return Err(Error::Contract("eGPU recovery probe was missing or late"));
            }
            progress.advance(done);
            let delay = Instant::now();
            while delay.elapsed() < Duration::from_millis(50) {
                if cancelled.load(Ordering::Acquire) {
                    return Err(openpilot_usbgpu::Error::Cancelled.into());
                }
                thread::sleep(Duration::from_millis(5));
            }
        }
        model.reset_after_probe()?;
        Ok(())
    }
}
// The three parent intervals partition total_ready_ms. Worker measurements
// are nested in launch_ms (verify_sha in load_pkl, vram_upload in hcq_load).
fn preparation_timings(
    worker: &str,
    preflight: Duration,
    launch: Duration,
    warmup: Duration,
) -> String {
    let ms = |value: Duration| value.as_secs_f64() * 1000.;
    format!(
        "preflight_ms={:.3} launch_ms={:.3} {worker} warmup_ms={:.3} total_ready_ms={:.3}",
        ms(preflight),
        ms(launch),
        ms(warmup),
        ms(preflight + launch + warmup)
    )
}

#[test]
fn startup_summary_counts_nested_worker_time_only_once() {
    let summary = preparation_timings(
        "load_pkl_ms=10.000 verify_sha_ms=7.000",
        Duration::from_millis(2),
        Duration::from_millis(30),
        Duration::from_millis(5),
    );
    assert_eq!(summary, "preflight_ms=2.000 launch_ms=30.000 load_pkl_ms=10.000 verify_sha_ms=7.000 warmup_ms=5.000 total_ready_ms=37.000");
}

pub const PROBE_FRAMES: usize = 5;
/// First probe frame compiles/loads tinygrad warp kernels on comma 4 (~1.25s measured);
/// second warms JIT replay; steady-state frames run 38-45ms idle and need headroom under
/// live background scheduling while internal modeld + camerad + deleter run.
#[must_use]
pub const fn probe_frame_limit(index: usize) -> Duration {
    match index {
        0 => Duration::from_secs(15),
        1 => Duration::from_secs(5),
        _ => Duration::from_millis(250),
    }
}
#[must_use]
pub fn memory_floor(model_bytes: u64) -> u64 {
    (2u64 << 30).max(model_bytes.saturating_mul(2).saturating_add(512 << 20))
}
#[must_use]
pub fn mem_available(value: &str) -> Option<u64> {
    let mut matches = value
        .lines()
        .filter_map(|line| line.strip_prefix("MemAvailable:"));
    let mut fields = matches.next()?.split_whitespace();
    let count = fields.next()?.parse::<u64>().ok()?;
    if fields.next() != Some("kB") || fields.next().is_some() || matches.next().is_some() {
        return None;
    }
    count.checked_mul(1024)
}
