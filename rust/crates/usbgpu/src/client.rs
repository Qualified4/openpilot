use crate::{
    worker::{Info, Input, Metadata},
    worker_progress::{self, LoadProgress},
    Error,
};
#[cfg(test)]
mod fallback_tests;
mod frame;
#[cfg(test)]
mod late_reply_tests;
mod protocol;
#[cfg(test)]
mod shared_bytes_tests;
mod shared_map;
use protocol::receive;
use rustix::process::{kill_process, Pid, Signal};
use shared_map::SharedMap;
use std::sync::mpsc::SyncSender;
use std::{
    collections::VecDeque,
    io::Write,
    path::Path,
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

static RETIRING: AtomicUsize = AtomicUsize::new(0);

pub struct Frame<'a> {
    pub main: &'a [u8],
    pub extra: &'a [u8],
    pub transforms: [[f32; 9]; 2],
    pub inputs: &'a [f32],
}
pub struct Client {
    child: Option<Child>,
    /// Reserved before the spawn and handed to the reaper with the child, so
    /// live plus retiring workers never exceed `REAP_SLOTS`.
    slot: Option<ReapSlot>,
    shared: tempfile::NamedTempFile,
    progress: Option<tempfile::NamedTempFile>,
    pub info: Info,
    /// Inputs ahead of the camera frames. The frames go from the caller's
    /// buffer straight into `map`, as carrot's client copies them once.
    packed: Vec<u8>,
    map: Option<SharedMap>,
    output: Vec<u8>,
    values: Vec<f32>,
    first: bool,
    cancelled: Arc<AtomicBool>,
    native_generic: bool,
    live: Option<Live>,
}

#[derive(Default)]
struct Live {
    response: Vec<u8>,
    pending: Option<(Instant, bool)>,
    late: VecDeque<Instant>,
}

/// The native eGPU worker is loaded in the background while driving
/// (carrot loads it before modeld runs): on the 3.5 GiB comma four the kernel
/// must kill it first, never a driving process, if memory runs out.
fn oom_first(program: &std::ffi::OsStr) -> Command {
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            "echo 1000 > /proc/self/oom_score_adj 2>/dev/null; exec \"$0\" \"$@\"",
        ])
        .arg(program);
    command
}

fn configure_recovery(command: &mut Command, family: &str) {
    if family.trim_end_matches('\0').trim() != "comma mici" {
        command.env("USBGPU_AMD_ONLY", "1");
    }
}

#[test]
fn recovery_allows_validated_local_warp_only_on_mici() {
    for (family, forced) in [("comma mici\0", false), ("comma tici", true), ("", true)] {
        let mut command = Command::new("worker");
        configure_recovery(&mut command, family);
        assert_eq!(
            command.get_envs().any(|(k, _)| k == "USBGPU_AMD_ONLY"),
            forced
        );
    }
}

static NATIVE_IN_FLIGHT: AtomicBool = AtomicBool::new(false);

/// The single in-flight native load of this process.
struct NativeClaim;
impl NativeClaim {
    fn take() -> Option<Self> {
        NATIVE_IN_FLIGHT
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| Self)
    }
}
impl Drop for NativeClaim {
    fn drop(&mut self) {
        NATIVE_IN_FLIGHT.store(false, Ordering::Release);
    }
}

/// A failed worker is reaped off-thread; give it a moment before the
/// next native attempt claims the eGPU.
fn wait_retired(limit: Duration) {
    let started = Instant::now();
    while RETIRING.load(Ordering::Acquire) != 0 && started.elapsed() < limit {
        thread::sleep(Duration::from_millis(20));
    }
}

pub const LOAD_INACTIVITY: Duration = Duration::from_secs(110);
pub const MAX_LOAD: Duration = Duration::from_secs(240);
#[derive(Clone)]
pub struct Launch<'a> {
    pub worker: &'a Path,
    pub model: &'a Path,
    pub camera: [u32; 2],
    pub timeout: Duration,
    pub cancelled: Arc<AtomicBool>,
    /// Raised while the worker loads; the ready worker never touches it.
    pub progress: Option<&'a LoadProgress>,
}

fn validate(info: &Info, camera: [u32; 2]) -> Result<(), Error> {
    let mut inputs = info
        .layout
        .iter()
        .filter(|(name, _)| {
            matches!(
                name.as_str(),
                "desire" | "traffic_convention" | "action_t" | "navigation" | "nav_map"
            )
        })
        .collect::<Vec<_>>();
    inputs.sort_by_key(|(_, view)| view.offset);
    let metadata = Metadata {
        model_sha256: String::new(),
        checkpoint: info.checkpoint.clone(),
        output_count: info.output_count,
        output_slices: info.output_slices.clone(),
        inputs: inputs
            .into_iter()
            .map(|(name, view)| Input {
                name: name.clone(),
                shape: view.shape.clone(),
            })
            .collect(),
    };
    let [width, height] = camera;
    let plane_bytes = usize::try_from(
        width.next_multiple_of(128)
            * (height.next_multiple_of(32) + (height / 2).next_multiple_of(16)),
    )
    .map_err(|_| Error::Contract("worker camera size overflow"))?;
    let expected = if info.frame_size == plane_bytes {
        Info::new(metadata, camera)?
    } else {
        Info::local(metadata, camera)?
    };
    if &expected != info {
        return Err(Error::Contract("worker ready layout mismatch"));
    }
    Ok(())
}

impl Client {
    pub fn load(worker: &Path, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::launch(Launch {
            worker,
            model,
            camera,
            timeout: LOAD_INACTIVITY,
            cancelled: Arc::new(AtomicBool::new(false)),
            progress: None,
        })
    }
    pub fn launch(launch: Launch<'_>) -> Result<Self, Error> {
        Self::launch_native(launch, None, false)
    }
    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::launch_native(launch, Some(binding), false)
    }
    /// On mici the first live model is also prepared through recovery.
    /// Let the worker validate local warp there before handing it over.
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::launch_native(launch, Some(binding), true)
    }
    fn launch_native(
        launch: Launch<'_>,
        binding: Option<&crate::worker_artifact::Binding>,
        recovery: bool,
    ) -> Result<Self, Error> {
        let mut command = oom_first(launch.worker.as_os_str());
        if let Some(binding) = binding {
            if !binding.native() {
                return Err(Error::Contract(
                    "python_only model lacks native HCQ companions; using internal model",
                ));
            }
            command
                .env("USBGPU_ASSETS_ROOT", binding.root())
                .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
        }
        if recovery {
            let family =
                std::fs::read_to_string("/sys/firmware/devicetree/base/model").unwrap_or_default();
            configure_recovery(&mut command, &family);
        }
        let _claim =
            NativeClaim::take().ok_or(Error::Contract("native eGPU load already running"))?;
        Self::from_command(command, launch)
    }
    pub fn reset(&mut self) -> Result<(), Error> {
        let result = (|| {
            if self
                .live
                .as_ref()
                .is_some_and(|live| live.pending.is_some())
            {
                return Err(Error::Contract("cannot reset a pending model worker"));
            }
            let child = self
                .child
                .as_mut()
                .ok_or(Error::Contract("model worker stopped after failure"))?;
            child
                .stdin
                .as_mut()
                .ok_or(Error::Contract("missing worker input"))?
                .write_all(b"z")?;
            let stdout = child
                .stdout
                .as_mut()
                .ok_or(Error::Contract("missing worker output"))?;
            let expected = b"1\n";
            if receive(stdout, Duration::from_secs(5), &self.cancelled)? != expected {
                return Err(Error::Contract("invalid worker reset response"));
            }
            self.packed.fill(0);
            self.output.fill(0);
            self.values.fill(0.0);
            Ok(())
        })();
        result.map_err(|error| self.fail(error))
    }
    pub fn load_command(command: Command, model: &Path, camera: [u32; 2]) -> Result<Self, Error> {
        Self::from_command(
            command,
            Launch {
                worker: Path::new(""),
                model,
                camera,
                timeout: LOAD_INACTIVITY,
                cancelled: Arc::new(AtomicBool::new(false)),
                progress: None,
            },
        )
    }
    fn from_command(mut command: Command, launch: Launch<'_>) -> Result<Self, Error> {
        let Launch {
            model,
            camera,
            timeout,
            cancelled,
            progress: load,
            ..
        } = launch;
        // A cancel may arrive while a failed worker retires: never spawn after it.
        if cancelled.load(Ordering::Acquire) {
            return Err(Error::Cancelled);
        }
        // The resident reaper polls: give a just-stopped worker its SIGTERM
        // grace and a moment after SIGKILL.
        wait_retired(TERM_GRACE + Duration::from_secs(1));
        if cancelled.load(Ordering::Acquire) {
            return Err(Error::Cancelled);
        }
        if RETIRING.load(Ordering::Acquire) != 0 {
            return Err(Error::Contract("previous eGPU worker is still exiting"));
        }
        // Retiring this worker later must never need a new thread, nor more
        // than the bounded reap slots.
        reaper()?;
        let slot = ReapSlot::reserve(&REAP_SLOTS_USED)
            .ok_or(Error::Contract("too many eGPU workers still exiting"))?;
        if ![[1344, 760], [1928, 1208]].contains(&camera) {
            return Err(Error::Contract("unsupported worker camera size"));
        }
        let shared = tempfile::NamedTempFile::new()?;
        let progress = tempfile::NamedTempFile::new().ok();
        if let Some(progress) = &progress {
            command.env("USBGPU_PROGRESS_PATH", progress.path());
        } else {
            command.env_remove("USBGPU_PROGRESS_PATH");
        }
        command
            .arg(model)
            .arg(shared.path())
            .args(camera.map(|dimension| dimension.to_string()));
        let child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        let placeholder = Info {
            size: 0,
            input_bytes: 0,
            output_count: 0,
            layout: Default::default(),
            input_shapes: Default::default(),
            output_slices: Default::default(),
            checkpoint: String::new(),
            frame_size: 0,
        };
        let mut client = Self {
            child: Some(child),
            slot: Some(slot),
            shared,
            progress,
            info: placeholder,
            packed: Vec::new(),
            map: None,
            output: Vec::new(),
            values: Vec::new(),
            first: true,
            cancelled,
            native_generic: !crate::local_artifact::is_local(model),
            live: None,
        };
        let child = client.child.as_mut().expect("worker just started");
        let pid = child.id();
        let stdout = child
            .stdout
            .as_mut()
            .ok_or(Error::Contract("missing worker output"))?;
        let limit = if timeout == LOAD_INACTIVITY {
            MAX_LOAD
        } else {
            timeout
        };
        let response = protocol::receive_bounded(
            stdout,
            timeout,
            limit,
            &client.cancelled,
            &mut Vec::new(),
            || {
                let record = client.progress.as_ref()?.path();
                if let Some(load) = load {
                    if let Some(percent) =
                        worker_progress::percent(record, pid, model, Path::new("/proc"))
                    {
                        load.advance(percent);
                    }
                }
                worker_progress::upload_generation(record)
            },
        )
        .map_err(|error| client.capture_failure(error))?;
        let info: Info = serde_json::from_slice(&response)?;
        validate(&info, camera)?;
        if client.shared.as_file().metadata()?.len() != info.size as u64 {
            return Err(Error::Contract("worker shared file length mismatch"));
        }
        let head = info.layout["img"].offset;
        if info.layout["big_img"].offset != head + info.frame_size
            || info.input_bytes != head + 2 * info.frame_size
        {
            return Err(Error::Contract("worker frames are not the last inputs"));
        }
        client.map = Some(SharedMap::new(client.shared.as_file(), info.size)?);
        client.packed = vec![0; head];
        client.output = vec![0; info.output_count * 4];
        client.values = vec![0.0; info.output_count];
        client.info = info;
        if let Some(load) = load {
            load.advance(worker_progress::WORKER_READY);
        }
        Ok(client)
    }
    pub fn run(&mut self, frame: Frame<'_>) -> Result<&[f32], Error> {
        self.run_with_prepare(frame, false)?
            .ok_or(Error::Contract("model worker omitted inference output"))
    }
    pub fn run_with_prepare(
        &mut self,
        frame: Frame<'_>,
        prepare_only: bool,
    ) -> Result<Option<&[f32]>, Error> {
        self.run_when_ready(prepare_only, || frame)
    }
    /// The worker process, so the frame thread can give it the live
    /// scheduling it was loaded without.
    pub fn startup_notes(&self) -> Option<String> {
        worker_progress::startup_notes(self.progress.as_ref()?.path())
    }
    pub fn worker_id(&self) -> Option<u32> {
        self.child.as_ref().map(Child::id)
    }
    /// Only a handed-over native generic worker may absorb slow live replies.
    /// Boot smoke and recovery probes require every reply.
    pub fn enter_live(&mut self) {
        if self.native_generic && self.live.is_none() {
            self.live = Some(Live::default());
        }
    }
    /// Build inputs only when the preceding request no longer owns the shared buffer.
    pub fn run_when_ready<'a>(
        &mut self,
        prepare_only: bool,
        frame: impl FnOnce() -> Frame<'a>,
    ) -> Result<Option<&[f32]>, Error> {
        let result = (|| {
            if self.child.is_none() {
                return Err(Error::Contract("model worker stopped after failure"));
            }
            if !self.drain_pending()? {
                return Ok(false);
            }
            self.run_inner(frame(), prepare_only)
        })();
        match result {
            Ok(true) => Ok(Some(&self.values)),
            Ok(false) => Ok(None),
            Err(error) => Err(self.fail(error)),
        }
    }
    pub fn alive(&mut self) -> bool {
        self.child
            .as_mut()
            .is_some_and(|child| matches!(child.try_wait(), Ok(None)))
    }
    pub fn raw_output(&self) -> &[u8] {
        &self.output
    }
    pub fn slow_inference(&self, elapsed: Duration) -> Error {
        self.capture_failure(Error::Protocol(format!(
            "slow_inference: {:.3} ms",
            elapsed.as_secs_f64() * 1000.0
        )))
    }
    fn capture_failure(&self, error: Error) -> Error {
        if matches!(error, Error::Cancelled) {
            return error;
        }
        Error::Worker {
            source: Box::new(error),
            progress: crate::worker_progress::snapshot(
                self.progress
                    .as_ref()
                    .map_or(Path::new(""), |file| file.path()),
                self.child
                    .as_ref()
                    .expect("worker failure before cleanup")
                    .id(),
                Path::new("/proc"),
            ),
        }
    }
    fn fail(&mut self, error: Error) -> Error {
        let Some(_) = self.child else {
            return error;
        };
        let error = self.capture_failure(error);
        let mut child = self.child.take().expect("worker failure before cleanup");
        let slot = self.slot.take().expect("worker slot before cleanup");
        if matches!(child.try_wait(), Ok(Some(_))) {
            return error;
        }
        // A failed child cannot answer a graceful shutdown. An uninterruptible
        // USB wait may outlive SIGKILL, so reap it away from the frame thread.
        let _ = child.kill();
        drop(child.stdin.take());
        drop(child.stdout.take());
        retire(child, None, slot);
        error
    }
    /// SIGTERM, then hand the worker to the reaper at once: it sends SIGKILL
    /// after `TERM_GRACE` and reaps it, so a model switch (CD210 included)
    /// never waits on the worker from the frame thread.
    fn stop(&mut self) {
        let (Some(mut child), Some(slot)) = (self.child.take(), self.slot.take()) else {
            return;
        };
        if matches!(child.try_wait(), Ok(Some(_))) {
            return;
        }
        if let Some(pid) = i32::try_from(child.id()).ok().and_then(Pid::from_raw) {
            let _ = kill_process(pid, Signal::TERM);
        }
        drop(child.stdin.take());
        drop(child.stdout.take());
        retire(child, Some(Instant::now() + TERM_GRACE), slot);
    }
}

/// Live plus retiring workers: the reaper never holds more than this.
const REAP_SLOTS: usize = 16;
static REAP_SLOTS_USED: AtomicUsize = AtomicUsize::new(0);
/// A stopped worker gets this long to exit on SIGTERM before SIGKILL.
const TERM_GRACE: Duration = Duration::from_secs(2);
const REAP_POLL: Duration = Duration::from_millis(50);
static REAPER: std::sync::Mutex<Option<SyncSender<Retired>>> = std::sync::Mutex::new(None);
/// Retired workers the reap channel could not take (only without a reaper):
/// kept (and counted in `RETIRING`) rather than dropped unreaped. Bounded by
/// `REAP_SLOTS`, since each holds its slot.
static UNQUEUED: std::sync::Mutex<Vec<Retired>> = std::sync::Mutex::new(Vec::new());

/// One of `REAP_SLOTS`, reserved before a worker spawns and released only
/// when that worker has exited (or never started).
struct ReapSlot(&'static AtomicUsize);

impl ReapSlot {
    fn reserve(used: &'static AtomicUsize) -> Option<Self> {
        used.fetch_update(Ordering::AcqRel, Ordering::Acquire, |n| {
            (n < REAP_SLOTS).then_some(n + 1)
        })
        .ok()
        .map(|_| Self(used))
    }
}

impl Drop for ReapSlot {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

/// A worker handed to the reaper: SIGKILL once `kill_deadline` passes
/// (`None`: already killed); its slot is released when it is reaped.
struct Retired {
    child: Child,
    kill_deadline: Option<Instant>,
    _slot: ReapSlot,
}

/// The resident reaper, started before the first worker spawns so retiring
/// a worker never needs a new thread. A reaper that cannot start refuses the
/// launch instead.
fn reaper() -> Result<SyncSender<Retired>, Error> {
    let mut reaper = REAPER.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(sender) = reaper.as_ref() {
        return Ok(sender.clone());
    }
    let sender = spawn_reaper(&RETIRING)?;
    *reaper = Some(sender.clone());
    Ok(sender)
}

fn spawn_reaper(retiring: &'static AtomicUsize) -> Result<SyncSender<Retired>, Error> {
    let (sender, receiver) = std::sync::mpsc::sync_channel::<Retired>(REAP_SLOTS);
    thread::Builder::new()
        .name("egpu-reap".into())
        .spawn(move || {
            let mut pending = Vec::with_capacity(REAP_SLOTS);
            loop {
                // Idle, it still wakes to adopt workers left in UNQUEUED.
                let wait = if pending.is_empty() {
                    Duration::from_secs(1)
                } else {
                    REAP_POLL
                };
                match receiver.recv_timeout(wait) {
                    Ok(retired) => pending.push(retired),
                    // Only a test reaper loses its sender; the process one
                    // lives in REAPER for good.
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) if pending.is_empty() => {
                        break;
                    }
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                        thread::sleep(REAP_POLL);
                    }
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
                }
                if let Ok(mut unqueued) = UNQUEUED.try_lock() {
                    pending.append(&mut unqueued);
                }
                pending.retain_mut(|retired| !reaped(retired, retiring));
            }
        })?;
    Ok(sender)
}

/// Poll one retired worker without blocking: SIGKILL once its deadline has
/// passed; reaped only on an exit status or ECHILD (someone already reaped
/// it). Other errors keep it for the next poll; `retiring` (and the slot, on
/// drop) is released only once it is gone.
fn reaped(retired: &mut Retired, retiring: &AtomicUsize) -> bool {
    if retired
        .kill_deadline
        .is_some_and(|deadline| Instant::now() >= deadline)
    {
        let _ = retired.child.kill();
        retired.kill_deadline = None;
    }
    let gone = match retired.child.try_wait() {
        Ok(status) => status.is_some(),
        Err(error) => error.raw_os_error() == Some(rustix::io::Errno::CHILD.raw_os_error()),
    };
    if gone {
        retiring.fetch_sub(1, Ordering::AcqRel);
    }
    gone
}

/// Hand a signalled worker to the resident reaper and return at once: the
/// frame thread never blocks on an uninterruptible USB wait.
fn retire(child: Child, kill_deadline: Option<Instant>, slot: ReapSlot) {
    RETIRING.fetch_add(1, Ordering::AcqRel);
    let retired = Retired {
        child,
        kill_deadline,
        _slot: slot,
    };
    let sender = REAPER.lock().unwrap_or_else(|e| e.into_inner()).clone();
    let retired = match sender {
        Some(sender) => match sender.try_send(retired) {
            Ok(()) => return,
            Err(std::sync::mpsc::TrySendError::Full(retired))
            | Err(std::sync::mpsc::TrySendError::Disconnected(retired)) => retired,
        },
        None => retired,
    };
    eprintln!("eGPU worker reap queue unavailable; keeping the worker until it exits");
    UNQUEUED
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .push(retired);
}
impl Drop for Client {
    fn drop(&mut self) {
        self.stop();
    }
}
