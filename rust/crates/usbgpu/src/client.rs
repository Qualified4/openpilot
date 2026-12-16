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
    path::{Path, PathBuf},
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
    /// carrot's own precompiled_worker.py (pinned tinygrad USB+AMD runtime)
    /// instead of the Rust native worker: only 'r' commands, and '0' means the
    /// worker held the previous output for this cycle.
    python: bool,
    /// A Rust native worker started under the native-first policy: its later
    /// failure sends the next launch in this process to the Python worker.
    native_first: bool,
}

#[derive(Default)]
struct Live {
    response: Vec<u8>,
    pending: Option<(Instant, bool)>,
    late: VecDeque<Instant>,
}

/// carrot's precompiled_worker.py and the repository it runs from, for an
/// artifact installed from carrot's precompiled catalog (model.pkl +
/// installed.json + runtime-<sha>).
/// Only an install that passes [`crate::worker_artifact::python_fallback`]
/// (for the selected model `expected`) qualifies; otherwise the Rust worker runs alone.
fn python_worker(
    worker: &Path,
    model: &Path,
    expected: Option<&str>,
) -> Option<(PathBuf, PathBuf)> {
    if !crate::worker_artifact::python_fallback(model, expected) {
        return None;
    }
    // current_exe can resolve rust/bin into an activated read-only generation.
    let package = worker.parent()?.parent()?.parent()?;
    let repository = package
        .parent()
        .filter(|store| {
            store
                .file_name()
                .is_some_and(|name| name == ".runtime-packages")
        })
        .and_then(Path::parent)
        .filter(|rust| rust.file_name().is_some_and(|name| name == "rust"))
        .and_then(Path::parent)
        .unwrap_or(package);
    let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
    script.is_file().then(|| (script, repository.to_path_buf()))
}

/// An eGPU worker, Rust or Python, is loaded in the background while driving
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

fn python_command(script: &Path, repository: &Path) -> Command {
    let mut command = oom_first(std::ffi::OsStr::new("python3"));
    let mut path = std::ffi::OsString::from(repository.join("pydeps"));
    path.push(":");
    path.push(repository);
    if let Some(existing) = std::env::var_os("PYTHONPATH").filter(|v| !v.is_empty()) {
        path.push(":");
        path.push(existing);
    }
    command
        .arg(script)
        .env("PYTHONPATH", path)
        .current_dir(repository);
    command
}

/// Rust native launches that may fail per process before every later launch
/// (recovery retries included) goes straight to the Python worker.
pub const NATIVE_ATTEMPTS: usize = 1;
static NATIVE_FAILURES: AtomicUsize = AtomicUsize::new(0);
/// A Rust native launch is loading: a concurrent launch takes Python.
static NATIVE_IN_FLIGHT: AtomicBool = AtomicBool::new(false);
/// A native worker failed after its launch returned (late probe, EOF while
/// running), so no Python launch followed it: recovery owes one retry.
static PYTHON_RETRY: AtomicBool = AtomicBool::new(false);

fn record_native_failure(owe_python_retry: bool) -> usize {
    let failures = NATIVE_FAILURES.fetch_add(1, Ordering::AcqRel) + 1;
    if owe_python_retry {
        PYTHON_RETRY.store(true, Ordering::Release);
    }
    failures
}

/// Take the one recovery retry owed to the Python worker after a native
/// failure, even when the failure itself is not retryable. True at most once
/// per native failure.
pub fn take_python_retry() -> bool {
    PYTHON_RETRY.swap(false, Ordering::AcqRel)
}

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

/// Native-first needs the native slot; without it the launch takes Python.
fn claim(plan: WorkerPlan) -> (WorkerPlan, Option<NativeClaim>) {
    if plan != WorkerPlan::NativeThenPython {
        return (plan, None);
    }
    match NativeClaim::take() {
        // A failure recorded just before the claim makes the plan stale.
        Some(_) if NATIVE_FAILURES.load(Ordering::Acquire) >= NATIVE_ATTEMPTS => {
            eprintln!("eGPU worker: Rust native already failed; using precompiled_worker.py");
            (WorkerPlan::Python, None)
        }
        Some(claim) => (plan, Some(claim)),
        None => {
            eprintln!(
                "eGPU worker: a Rust native load is already running; using precompiled_worker.py"
            );
            (WorkerPlan::Python, None)
        }
    }
}

/// Which worker runs a model. A failed eGPU launch falls back to the
/// internal model (CD210) in drivingd, so `NativeThenPython` is the two-stage
/// chain native -> precompiled_worker.py -> CD210.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum WorkerPlan {
    Native,
    Python,
    NativeThenPython,
}

/// `USBGPU_NATIVE_WORKER=1` runs only the Rust worker, `=0` only carrot's
/// Python worker (a launch without it fails, never silently runs native). By default a model with verified native HCQ companions
/// tries the Rust worker first, armed with the Python fallback, until a
/// native launch has failed `NATIVE_ATTEMPTS` times in this process.
fn worker_plan(
    python: bool,
    native_assets: bool,
    setting: Option<&std::ffi::OsStr>,
    native_failures: usize,
) -> WorkerPlan {
    match setting.and_then(std::ffi::OsStr::to_str) {
        Some("1") => WorkerPlan::Native,
        Some("0") => WorkerPlan::Python,
        _ if !python => WorkerPlan::Native,
        _ if native_assets && native_failures < NATIVE_ATTEMPTS => WorkerPlan::NativeThenPython,
        _ => WorkerPlan::Python,
    }
}

/// A failed worker is reaped off-thread; give it a moment before the
/// fallback worker claims the eGPU.
fn wait_retired(limit: Duration) {
    let started = Instant::now();
    while RETIRING.load(Ordering::Acquire) != 0 && started.elapsed() < limit {
        thread::sleep(Duration::from_millis(20));
    }
}

pub const LOAD_INACTIVITY: Duration = Duration::from_secs(110);
pub const MAX_LOAD: Duration = Duration::from_secs(240);
/// The longest one launch can take: a Rust native load, then the Python one.
pub const MAX_LAUNCH: Duration = Duration::from_secs(2 * 240);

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
        Self::launch_planned(launch, None, false)
    }
    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::launch_planned(launch, Some(binding), false)
    }
    /// Background recovery must never allocate or probe the internal QCOM GPU.
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        Self::launch_planned(launch, Some(binding), true)
    }
    fn launch_planned(
        launch: Launch<'_>,
        binding: Option<&crate::worker_artifact::Binding>,
        recovery: bool,
    ) -> Result<Self, Error> {
        let python = python_worker(
            launch.worker,
            launch.model,
            binding.map(crate::worker_artifact::Binding::model_sha256),
        );
        let plan = worker_plan(
            python.is_some(),
            binding.is_some_and(crate::worker_artifact::Binding::native),
            std::env::var_os("USBGPU_NATIVE_WORKER").as_deref(),
            NATIVE_FAILURES.load(Ordering::Acquire),
        );
        let with_assets = |mut command: Command| {
            if let Some(binding) = binding {
                command
                    .env("USBGPU_ASSETS_ROOT", binding.root())
                    .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
            }
            if recovery {
                command.env("USBGPU_AMD_ONLY", "1");
            }
            command
        };
        let (plan, _claim) = claim(plan);
        let native = with_assets(oom_first(launch.worker.as_os_str()));
        let python = python
            .as_ref()
            .map(|(script, repository)| with_assets(python_command(script, repository)));
        Self::run_plan(plan, launch, native, python, recovery)
    }
    fn run_plan(
        plan: WorkerPlan,
        launch: Launch<'_>,
        native: Command,
        python: Option<Command>,
        recovery: bool,
    ) -> Result<Self, Error> {
        // carrot's worker takes '--recovery' after the positional arguments:
        // AMD-only warp and the 'z' reset used after the probe.
        let python_launch = |launch: Launch<'_>| match python {
            Some(command) => Self::from_command(command, launch, true, recovery),
            None => Err(Error::Contract("Python eGPU worker unavailable")),
        };
        match plan {
            WorkerPlan::Native => Self::from_command(native, launch, false, false),
            WorkerPlan::Python => python_launch(launch),
            WorkerPlan::NativeThenPython => {
                eprintln!("eGPU worker: Rust native first, precompiled_worker.py fallback armed");
                let error = match Self::from_command(native, launch.clone(), false, false) {
                    Ok(mut client) => {
                        client.native_first = true;
                        return Ok(client);
                    }
                    Err(Error::Cancelled) => return Err(Error::Cancelled),
                    Err(error) => error,
                };
                // The Python launch below is this failure's fallback.
                let failures = record_native_failure(false);
                eprintln!(
                    "eGPU worker: Rust native failed ({failures}/{NATIVE_ATTEMPTS}), falling back to precompiled_worker.py: {error}"
                );
                wait_retired(Duration::from_secs(5));
                python_launch(launch).map_err(|python_error| {
                    eprintln!(
                        "eGPU worker: precompiled_worker.py fallback failed too, leaving the internal model: {python_error}"
                    );
                    python_error
                })
            }
        }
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
            let expected = if self.python { b"Z\n" } else { b"1\n" };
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
    /// A stand-in for carrot's precompiled_worker.py (host tests of the handover).
    pub fn load_python_command(
        command: Command,
        model: &Path,
        camera: [u32; 2],
    ) -> Result<Self, Error> {
        let mut client = Self::load_command(command, model, camera)?;
        client.python = true;
        Ok(client)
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
            false,
            false,
        )
    }
    fn from_command(
        mut command: Command,
        launch: Launch<'_>,
        python: bool,
        recovery: bool,
    ) -> Result<Self, Error> {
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
        if recovery {
            command.arg("--recovery");
        }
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
            native_generic: !python && !crate::local_artifact::is_local(model),
            live: None,
            python,
            native_first: false,
        };
        if python {
            eprintln!("eGPU worker: carrot precompiled_worker.py (pinned tinygrad runtime)");
        }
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
    /// Only a handed-over native generic worker may absorb slow live replies.
    /// Boot smoke and recovery probes require every reply.
    /// The worker process, so the frame thread can give it the live
    /// scheduling it was loaded without.
    pub fn worker_id(&self) -> Option<u32> {
        self.child.as_ref().map(Child::id)
    }
    pub fn enter_live(&mut self) {
        // carrot's precompiled_runner absorbs late replies for its python
        // worker too (INFERENCE_TIMEOUT / LATE_RESPONSE_LIMIT / LATE_LIMIT_COUNT).
        if (self.native_generic || self.python) && self.live.is_none() {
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
        if !matches!(error, Error::Cancelled) {
            self.abandon_native();
        }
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
    /// A native-first worker failed after its launch returned (a late or
    /// missing probe, EOF while running): later launches use Python and
    /// recovery owes the Python worker one retry.
    pub fn abandon_native(&mut self) {
        if !std::mem::take(&mut self.native_first) {
            return;
        }
        let failures = record_native_failure(true);
        eprintln!(
            "eGPU worker: Rust native failed after start ({failures}/{NATIVE_ATTEMPTS}); later launches use precompiled_worker.py"
        );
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

#[cfg(test)]
mod worker_choice_tests {
    use super::python_worker;
    use serde_json::json;
    use std::fs;

    const DIGEST: &str = "c0ffee00c0ffee00c0ffee00c0ffee00c0ffee00c0ffee00c0ffee00c0ffee00";
    const RUNTIME: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    /// carrot's install of `DIGEST` with runtime `runtime`, extracted.
    fn install(root: &std::path::Path, runtime: &str) -> std::path::PathBuf {
        let installed = root.join("models/precompiled").join(DIGEST);
        let directory = format!("runtime-{}", &runtime[..16]);
        fs::create_dir_all(installed.join(&directory)).unwrap();
        let value = json!({
            "catalog_url": "https://models.example/m/precompiled.json",
            "format": "comma-generic-onnx", "protocol": 1, "model_sha256": DIGEST,
            "gpu_arch": "gfx1200", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": 5, "sha256": DIGEST},
            "runtime": {"url": "runtime.tar.gz", "size": 7, "sha256": runtime},
            "runtime_directory": directory,
        });
        fs::write(installed.join("installed.json"), value.to_string()).unwrap();
        installed.join("model.pkl")
    }

    fn worker(root: &std::path::Path) -> (std::path::PathBuf, std::path::PathBuf) {
        let repository = root.join("openpilot");
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();
        (worker, script)
    }

    #[test]
    fn carrot_precompiled_installs_use_carrots_worker() {
        let root = tempfile::tempdir().unwrap();
        let (worker, script) = worker(root.path());
        let repository = root.path().join("openpilot");
        let model = install(root.path(), RUNTIME);
        crate::library::mark_python_only_for_test(DIGEST, Some((RUNTIME, 7)));
        let (chosen, repo) = python_worker(&worker, &model, Some(DIGEST)).expect("carrot worker");
        assert_eq!(chosen, script);
        assert_eq!(repo, repository);
        let packaged =
            repository.join("rust/.runtime-packages/gen-test/rust/bin/openpilot-usbgpu-worker");
        fs::create_dir_all(packaged.parent().unwrap()).unwrap();
        fs::write(&packaged, "").unwrap();
        assert_eq!(
            python_worker(&packaged.canonicalize().unwrap(), &model, None),
            Some((script, repository))
        );
        // Without the extracted runtime (or for a native/local artifact) the
        // Rust worker stays in use.
        fs::remove_dir(
            model
                .parent()
                .unwrap()
                .join(format!("runtime-{}", &RUNTIME[..16])),
        )
        .unwrap();
        assert!(python_worker(&worker, &model, None).is_none());
    }

    /// A Python install the catalog rejects (no repository runtime pin, as
    /// for LS2; another model; a runtime other than the pin; a runtime
    /// directory for another runtime; unparseable) is never armed as the
    /// native worker's fallback.
    #[test]
    fn a_rejected_python_install_is_not_a_fallback() {
        let root = tempfile::tempdir().unwrap();
        let (worker, _) = worker(root.path());
        let model = install(root.path(), RUNTIME);
        assert!(
            python_worker(&worker, &model, Some(DIGEST)).is_none(),
            "no runtime pin: native only"
        );
        assert!(python_worker(&worker, &model, None).is_none());
        assert!(python_worker(&worker, &model, Some(&"d".repeat(64))).is_none());

        crate::library::mark_python_only_for_test(DIGEST, Some((&"9".repeat(64), 7)));
        assert!(python_worker(&worker, &model, Some(DIGEST)).is_none());

        let other = tempfile::tempdir().unwrap();
        // From here the pin matches; only the runtime directory is wrong.
        crate::library::mark_python_only_for_test(DIGEST, Some((RUNTIME, 7)));
        let (worker, _) = self::worker(other.path());
        let model = install(other.path(), RUNTIME);
        let installed = model.parent().unwrap().join("installed.json");
        let mut value: serde_json::Value =
            serde_json::from_slice(&fs::read(&installed).unwrap()).unwrap();
        value["runtime_directory"] = json!("runtime-ffffffffffffffff");
        fs::create_dir_all(model.parent().unwrap().join("runtime-ffffffffffffffff")).unwrap();
        fs::write(&installed, value.to_string()).unwrap();
        assert!(python_worker(&worker, &model, None).is_none());
        fs::write(&installed, b"{not json").unwrap();
        assert!(python_worker(&worker, &model, None).is_none());
    }
}
