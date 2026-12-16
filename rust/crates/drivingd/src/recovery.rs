//! Bounded source recovery orchestration. Only the prepared worker is handed over.
use crate::{
    recovery_policy::{Budget, Policy, State, MAX_INTERNAL_WORK, TASK_SECONDS},
    recovery_prepare::Preparation,
    recovery_task::{Health, Task},
    usb_model::UsbModel,
    Error,
};
use openpilot_usbgpu::{
    model_delivery::failure,
    worker_progress::{LoadProgress, HANDED_OVER},
};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};
pub const STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
pub const BUDGET: &str = "/dev/shm/carrot-egpu-recovery-budget.json";

type Prepare =
    Arc<dyn Fn(Arc<AtomicBool>, bool, &LoadProgress) -> Result<UsbModel, String> + Send + Sync>;

pub struct Recovery {
    pub policy: Policy,
    preparation: Preparation,
    prepare: Prepare,
    runtime_sha256: String,
    generic: bool,
    task: Option<Task<UsbModel>>,
    task_started: f64,
    /// Owned by the current attempt: an abandoned one cannot raise its successor.
    progress: Arc<LoadProgress>,
    health: Arc<Health>,
    status: PathBuf,
    budget: PathBuf,
    next_status: f64,
    last_wait_reason: Option<&'static str>,
    next_wait_log: f64,
    trace: Trace,
}
/// Internal output while a candidate is prepared, for the eGPU transition log.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Trace {
    pub frames: u32,
    pub late_work: u32,
    pub dropped: u32,
    pub missing: u32,
    pub max_gap: f64,
    pub max_work: f64,
    last: Option<f64>,
    ready_at: Option<f64>,
    next_ready_log: f64,
}
impl Trace {
    fn observe(&mut self, now: f64, published: bool, work: f64, dropped: bool) {
        self.frames += 1;
        if let Some(last) = self.last {
            self.max_gap = self.max_gap.max(now - last);
        }
        if published {
            self.last = Some(now);
            self.max_work = self.max_work.max(work);
            if !(0. ..=MAX_INTERNAL_WORK).contains(&work) {
                self.late_work += 1;
            }
        } else {
            self.missing += 1;
        }
        if dropped {
            self.dropped += 1;
        }
    }
    fn json(&self, started: f64, now: f64) -> serde_json::Value {
        serde_json::json!({"t":round3(now),"since_start_s":round3(now-started),"frames":self.frames,
          "late_work_frames":self.late_work,"dropped_frames":self.dropped,"unpublished_frames":self.missing,
          "max_gap_ms":round3(self.max_gap*1e3),"max_work_ms":round3(self.max_work*1e3)})
    }
}
fn round3(value: f64) -> f64 {
    (value * 1e3).round() / 1e3
}
impl Recovery {
    pub fn new(preparation: Preparation) -> Result<Self, Error> {
        Self::at(preparation, Path::new(STATUS), Path::new(BUDGET))
    }
    pub fn at(preparation: Preparation, status: &Path, budget: &Path) -> Result<Self, Error> {
        let source = preparation.clone();
        let prepare: Prepare = Arc::new(move |cancel, startup, progress| {
            source.clone().prepare(cancel, startup, progress)
        });
        Self::with_prepare(preparation, status, budget, prepare)
    }
    /// `prepare` loads and probes a candidate; production uses `Preparation::prepare`.
    pub fn with_prepare(
        preparation: Preparation,
        status: &Path,
        budget: &Path,
        prepare: Prepare,
    ) -> Result<Self, Error> {
        let saved = match fs::read(budget) {
            Ok(bytes) => Budget::parse(&bytes),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Budget::default(),
            Err(_) => Budget {
                attempts: 3,
                stopped: true,
            },
        };
        let identity = &preparation.identity;
        let runtime_sha256 = identity["runtime"]["sha256"]
            .as_str()
            .or_else(|| identity["runtime_archive_sha256"].as_str())
            .unwrap_or("")
            .to_owned();
        let generic =
            identity["format"] == "comma-generic-onnx" || identity["kind"] == "native-generic-hcq";
        Ok(Self {
            policy: Policy::new(saved),
            preparation,
            prepare,
            runtime_sha256,
            generic,
            task: None,
            task_started: 0.,
            progress: Arc::default(),
            health: Arc::new(Health::default()),
            status: status.to_owned(),
            budget: budget.to_owned(),
            next_status: 0.,
            last_wait_reason: None,
            next_wait_log: 0.,
            trace: Trace::default(),
        })
    }
    fn save(&self) -> Result<(), Error> {
        write(&self.budget, &self.policy.budget)
    }
    pub fn failed(&mut self, now: f64, detail: &str) -> Result<(), Error> {
        let rejected = self
            .preparation
            .model
            .parent()
            .is_none_or(|parent| parent.join("rejected").exists());
        self.policy.failed(
            now,
            retry_allowed(retryable(detail, &self.runtime_sha256)),
            rejected,
            self.generic,
        );
        if self.policy.state == State::Stopped {
            self.save()?;
        }
        self.event_with(
            "fallback",
            detail,
            serde_json::json!({"t":round3(now),"state":self.policy.state,"reason":self.policy.reason}),
        );
        if self.policy.state == State::Waiting {
            self.event(
                "retry_scheduled",
                "USB present and healthy internal output for 3s",
            );
        }
        self.publish(now, true)
    }
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
    ) -> Result<(), Error> {
        let good = published
            && (0. ..=MAX_INTERNAL_WORK).contains(&work)
            && !dropped
            && self.policy.healthy(now);
        self.health.observe(good);
        if self.task.is_some() {
            self.trace.observe(now, published, work, dropped);
        }
        let was_stopped = self.policy.state == State::Stopped;
        let gap = self.policy.last_publication().map(|last| now - last);
        // Only a recovery retry yields to a late internal model. The drive's
        // first start is judged by its own load, as carrot loads it before the
        // internal model runs.
        let retrying = self.task.as_ref().is_some_and(|task| !task.hold);
        if self.policy.observe(now, published, work, dropped, retrying) {
            if let Some(task) = &self.task {
                task.cancelled.store(true, Ordering::Release);
            }
            if !was_stopped {
                self.save()?;
                let mut fields = self.trace.json(self.task_started, now);
                fields["trigger"] = serde_json::json!({"published":published,"work_ms":round3(work*1e3),
                  "gap_ms":gap.map(|gap|round3(gap*1e3)),"dropped":dropped,
                  "limits":{"work_ms":MAX_INTERNAL_WORK*1e3,"gap_ms":crate::recovery_policy::MAX_PUBLICATION_GAP*1e3}});
                self.event_with("retry_stopped", "internal_delayed", fields);
            }
        }
        Ok(())
    }
    pub fn tick(
        &mut self,
        now: f64,
        present: bool,
        may_join: bool,
    ) -> Result<Option<UsbModel>, Error> {
        if let Some(task) = &self.task {
            if now - self.task_started >= TASK_SECONDS
                && !task.ready()
                && self.policy.state != State::Stopped
            {
                self.policy.stop("cleanup_timeout");
                task.cancelled.store(true, Ordering::Release);
                self.save()?;
            }
            if !present {
                task.cancelled.store(true, Ordering::Release);
            }
            if task.finished() {
                let detail = task
                    .error()
                    .unwrap_or_else(|| "worker ended without handover".into());
                let fields = self.trace.json(self.task_started, now);
                self.task = None;
                self.event_with("retry_failed", &detail, fields);
                self.policy.completed(
                    now,
                    retry_allowed(retryable_preparation(&detail, &self.runtime_sha256)),
                );
                self.save()?;
            } else if task.cancelled.load(Ordering::Acquire) {
                self.policy.state = if self.policy.budget.stopped {
                    State::Stopped
                } else {
                    State::Recovering
                };
            } else if task.ready() {
                if self.policy.state != State::Ready {
                    self.policy.state = State::Ready;
                    self.trace.ready_at = Some(now);
                    self.trace.next_ready_log = now + 5.;
                    let mut fields = self.trace.json(self.task_started, now);
                    fields["load_s"] = serde_json::json!(task.load_seconds().map(round3));
                    self.event_with(
                        "retry_ready",
                        "probe passed; waiting for handover permission",
                        fields,
                    );
                }
                if let Some(model) = (may_join && present).then(|| task.claim()).flatten() {
                    let mut fields = self.trace.json(self.task_started, now);
                    fields["load_s"] = serde_json::json!(task.load_seconds().map(round3));
                    fields["ready_wait_s"] =
                        serde_json::json!(self.trace.ready_at.map(|ready| round3(now - ready)));
                    self.task = None;
                    self.progress.advance(HANDED_OVER);
                    self.policy.state = State::Idle;
                    self.event_with("retry_selected", "prepared worker handed to modeld", fields);
                    self.publish(now, true)?;
                    return Ok(Some(model));
                }
                if now >= self.trace.next_ready_log {
                    self.trace.next_ready_log = now + 5.;
                    let mut fields = self.trace.json(self.task_started, now);
                    fields["may_join"] = serde_json::json!(may_join);
                    fields["present"] = serde_json::json!(present);
                    fields["internal_published"] =
                        serde_json::json!(self.health.published_recently());
                    self.event_with(
                        "handover_waiting",
                        "waiting for standstill, driver steering, or fully disengaged controls",
                        fields,
                    );
                }
            }
        }
        let startup = self.policy.starting();
        if self.policy.begin(now, present, self.task.is_some()) {
            // Persist consumption before any preparer thread or child can start.
            self.save()?;
            let source = Arc::clone(&self.prepare);
            let progress = Arc::new(LoadProgress::default());
            self.progress = Arc::clone(&progress);
            let prepare = move |cancel| source(cancel, startup, &progress);
            self.task = Some(if startup {
                Task::start_held(Arc::clone(&self.health), prepare)
            } else {
                Task::start(Arc::clone(&self.health), prepare)
            });
            self.task_started = now;
            self.trace = Trace::default();
            self.event_with(
                "retry_started",
                "internal model remains active",
                serde_json::json!({"t":round3(now),"first_start":startup}),
            );
        }
        if self.policy.state == State::Waiting {
            let reason = if !present {
                "USB absent"
            } else if !self.policy.healthy_for_preparation(now) {
                "internal output not yet healthy for 3s"
            } else {
                "backoff delay"
            };
            if self.last_wait_reason != Some(reason) && now >= self.next_wait_log {
                self.event("retry_waiting", reason);
                self.last_wait_reason = Some(reason);
                self.next_wait_log = now + 5.;
            }
        }
        self.publish(now, false)?;
        Ok(None)
    }
    /// Percent of the running attempt, then 100 at its handover; otherwise none.
    fn shown_progress(&self) -> Option<u8> {
        let percent = self.progress.percent();
        match &self.task {
            Some(task) => (!task.cancelled.load(Ordering::Acquire)).then_some(percent),
            None => (percent == HANDED_OVER && self.policy.state == State::Idle).then_some(percent),
        }
    }
    fn publish(&mut self, now: f64, force: bool) -> Result<(), Error> {
        if force || now >= self.next_status {
            write(
                &self.status,
                &serde_json::json!({"state":self.policy.state,"reason":self.policy.reason,"attempts":self.policy.budget.attempts,
                "limit":3,"updated":now,"retry_in_seconds":(self.policy.next_attempt-now).max(0.).round(),
                "progress":self.shown_progress()}),
            )?;
            self.next_status = now + 1.;
        }
        Ok(())
    }
    fn event(&self, event: &str, detail: &str) {
        self.event_with(event, detail, serde_json::Value::Null);
    }
    fn event_with(&self, event: &str, detail: &str, fields: serde_json::Value) {
        let is_retryable = if event == "retry_failed" {
            retryable_preparation(detail, &self.runtime_sha256)
        } else {
            retryable(detail, &self.runtime_sha256)
        };
        eprintln!(
            "eGPU {}",
            serde_json::json!({"event":event,"model":self.preparation.model.parent().and_then(Path::file_name).and_then(|name|name.to_str()),
              "attempt":self.policy.budget.attempts,"limit":3,"detail":detail,
              "retryable":is_retryable,"active_model":if event=="retry_selected" {"eGPU"} else {"internal"},
              "trace":fields})
        );
    }
}
fn write(path: &Path, value: &impl serde::Serialize) -> Result<(), Error> {
    let stage = path.with_extension(format!("tmp-{}", std::process::id()));
    fs::write(&stage, serde_json::to_vec(value)?)?;
    fs::rename(stage, path)?;
    Ok(())
}
/// A failure that is not retryable still gets one retry when it was the Rust
/// native worker's: the next launch runs carrot's Python worker while the
/// internal model (CD210) keeps driving.
fn retry_allowed(retryable: bool) -> bool {
    let owed = openpilot_usbgpu::client::take_python_retry();
    if owed && !retryable {
        eprintln!("eGPU recovery: Rust native failed; one retry on precompiled_worker.py");
    }
    retryable || owed
}
#[must_use]
pub fn retryable(detail: &str, runtime: &str) -> bool {
    failure::gpu_transport_failure(detail)
        || failure::native_usb_transfer_failure(detail)
        || failure::usb_access_denied(detail)
        || failure::gpu_usb_link_failure(detail, runtime)
        || failure::gpu_unreachable(detail)
        || detail == "precompiled eGPU worker timed out"
}
#[must_use]
pub fn retryable_preparation(detail: &str, runtime: &str) -> bool {
    let line = detail.trim_end().rsplit('\n').next().unwrap_or("");
    let line = line.strip_prefix("RuntimeError: ").unwrap_or(line);
    let pcie = line
        .strip_prefix("PCIe link not up (LTSSM=0x")
        .and_then(|tail| tail.strip_suffix(')'))
        .is_some_and(|digits| {
            !digits.is_empty() && digits.bytes().all(|value| value.is_ascii_hexdigit())
        });
    retryable(detail, runtime)
        || detail == "eGPU ready wait expired"
        || detail.contains("eGPU recovery probe was missing or late")
        || failure::gpu_worker_busy(detail)
        || failure::gpu_bootloader_timeout(detail, "load")
        || pcie
}

#[cfg(test)]
mod probe_recovery_tests {
    use super::{retryable, retryable_preparation};

    #[test]
    fn usb_access_repair_targets_every_egpu_id() {
        assert_eq!(
            openpilot_runtime_core::usb_access::USB_IDS,
            openpilot_usbgpu::hardware::USB_IDS
        );
    }

    #[test]
    fn a_libusb_permission_denial_is_retried() {
        let detail = "RuntimeError: libusb_open: Access denied (insufficient permissions)";
        assert!(retryable(detail, ""));
        assert!(retryable_preparation(detail, ""));
        assert!(retryable("libusb_open failed: LIBUSB_ERROR_ACCESS", ""));
        assert!(!retryable("PermissionError: [Errno 13] /data/log", ""));
    }
    use crate::recovery_prepare::probe_frame_limit;
    use std::time::Duration;

    #[test]
    fn recovery_probe_warmup_and_late_retryability() {
        assert!(probe_frame_limit(0) >= Duration::from_secs(5));
        assert!(probe_frame_limit(1) >= Duration::from_secs(5));
        assert!(probe_frame_limit(2) >= Duration::from_millis(200));
        assert!(retryable_preparation(
            "driving model contract: eGPU recovery probe was missing or late",
            ""
        ));
        assert!(retryable_preparation(
            "eGPU recovery probe was missing or late",
            ""
        ));
        assert!(!retryable_preparation(
            "driving model contract: eGPU recovery artifact changed or rejected",
            ""
        ));
    }

    #[test]
    fn a_native_short_usb_transfer_is_retryable() {
        let detail =
            openpilot_usbgpu::worker::diagnostic(&openpilot_usbgpu::Error::UsbShortTransfer {
                operation: "HCQ USB bulk short transfer",
                actual: 0,
                expected: 4096,
            });
        let bcm_runtime = "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf";
        assert!(super::retryable(&detail, bcm_runtime), "{detail}");
        assert!(retryable_preparation(&detail, bcm_runtime), "{detail}");
    }
}
#[must_use]
pub fn may_join(
    now: f64,
    valid: [bool; 3],
    received: [f64; 3],
    standstill: bool,
    v_ego: f64,
    steering_pressed: bool,
) -> bool {
    valid
        .into_iter()
        .zip(received)
        .all(|(valid, received)| valid && join_sample_fresh(now, received))
        && standstill_or_driver_steering(standstill, v_ego, steering_pressed)
}

pub(crate) fn join_sample_fresh(now: f64, received: f64) -> bool {
    (0. ..0.25).contains(&(now - received))
}

pub(crate) fn standstill_or_driver_steering(
    standstill: bool,
    v_ego: f64,
    steering_pressed: bool,
) -> bool {
    (standstill && v_ego.abs() < 0.01) || steering_pressed
}

#[cfg(test)]
mod handover_tests;
