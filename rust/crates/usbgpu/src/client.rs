use crate::{
    worker::{Info, Input, Metadata},
    worker_progress::{self, LoadProgress},
    Error,
};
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
}

#[derive(Default)]
struct Live {
    response: Vec<u8>,
    pending: Option<(Instant, bool)>,
    late: VecDeque<Instant>,
}

/// The original carrot eGPU worker for an artifact installed from carrot's
/// precompiled catalog (model.pkl + installed.json + runtime-<sha>). The Rust
/// native runtime never ran on a real eGPU (IONIQ 9 / comma four failed in it
/// while the same user's eGPU worked on carrot-wip), so the original path is
/// used unless USBGPU_NATIVE_WORKER=1.
fn python_worker(worker: &Path, model: &Path, force_native: bool) -> Option<(PathBuf, PathBuf)> {
    if force_native {
        return None;
    }
    let directory = model.parent()?;
    let installed: serde_json::Value =
        serde_json::from_slice(&std::fs::read(directory.join("installed.json")).ok()?).ok()?;
    let runtime = installed["runtime_directory"].as_str()?;
    if !directory.join(runtime).is_dir() {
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

fn worker_command(worker: &Path, model: &Path) -> (Command, bool) {
    let force_native = std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|value| value == "1");
    match python_worker(worker, model, force_native) {
        Some((script, repository)) => {
            // Loaded in the background while driving (carrot loads it before
            // modeld runs): on the 3.5 GiB comma four the kernel must kill this
            // worker first, never a driving process, if memory runs out.
            let mut command = Command::new("sh");
            command.args([
                "-c",
                "echo 1000 > /proc/self/oom_score_adj 2>/dev/null; exec \"$0\" \"$@\"",
                "python3",
            ]);
            let mut path = std::ffi::OsString::from(repository.join("pydeps"));
            path.push(":");
            path.push(&repository);
            if let Some(existing) = std::env::var_os("PYTHONPATH").filter(|v| !v.is_empty()) {
                path.push(":");
                path.push(existing);
            }
            command
                .arg(script)
                .env("PYTHONPATH", path)
                .current_dir(&repository);
            (command, true)
        }
        None => (Command::new(worker), false),
    }
}

pub const LOAD_INACTIVITY: Duration = Duration::from_secs(110);
pub const MAX_LOAD: Duration = Duration::from_secs(240);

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
        let (command, python) = worker_command(launch.worker, launch.model);
        Self::from_command(command, launch, python, false)
    }
    pub fn launch_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let (mut command, python) = worker_command(launch.worker, launch.model);
        command
            .env("USBGPU_ASSETS_ROOT", binding.root())
            .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256());
        Self::from_command(command, launch, python, false)
    }
    /// Background recovery must never allocate or probe the internal QCOM GPU.
    pub fn launch_recovery_with_assets(
        launch: Launch<'_>,
        binding: &crate::worker_artifact::Binding,
    ) -> Result<Self, Error> {
        let (mut command, python) = worker_command(launch.worker, launch.model);
        command
            .env("USBGPU_ASSETS_ROOT", binding.root())
            .env("USBGPU_ASSETS_MANIFEST_SHA256", binding.manifest_sha256())
            .env("USBGPU_AMD_ONLY", "1");
        // carrot's worker takes '--recovery' after the positional arguments:
        // AMD-only warp and the 'z' reset used after the probe.
        Self::from_command(command, launch, python, python)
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
        if RETIRING.load(Ordering::Acquire) != 0 {
            return Err(Error::Contract("previous eGPU worker is still exiting"));
        }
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
        let mut child = self.child.take().expect("worker failure before cleanup");
        if matches!(child.try_wait(), Ok(Some(_))) {
            return error;
        }
        // A failed child cannot answer a graceful shutdown. An uninterruptible
        // USB wait may outlive SIGKILL, so reap it away from the frame thread.
        let _ = child.kill();
        drop(child.stdin.take());
        drop(child.stdout.take());
        RETIRING.fetch_add(1, Ordering::AcqRel);
        if let Err(reaper_error) =
            thread::Builder::new()
                .name("egpu-reap".into())
                .spawn(move || {
                    if child.wait().is_ok() {
                        RETIRING.fetch_sub(1, Ordering::AcqRel);
                    }
                })
        {
            eprintln!("could not start eGPU worker reaper: {reaper_error}");
        }
        error
    }
    fn stop(&mut self) {
        let Some(mut child) = self.child.take() else {
            return;
        };
        if matches!(child.try_wait(), Ok(Some(_))) {
            return;
        }
        if let Some(pid) = i32::try_from(child.id()).ok().and_then(Pid::from_raw) {
            let _ = kill_process(pid, Signal::TERM);
        }
        let started = Instant::now();
        while started.elapsed() < Duration::from_secs(2) {
            if matches!(child.try_wait(), Ok(Some(_))) {
                return;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let _ = child.kill();
        let _ = child.wait();
    }
}
impl Drop for Client {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod worker_choice_tests {
    use super::python_worker;
    use std::fs;

    #[test]
    fn carrot_precompiled_installs_use_carrots_worker() {
        let root = tempfile::tempdir().unwrap();
        let repository = root.path().join("openpilot");
        let worker = repository.join("rust/bin/openpilot-usbgpu-worker");
        let script = repository.join("openpilot/selfdrive/modeld/precompiled_worker.py");
        fs::create_dir_all(worker.parent().unwrap()).unwrap();
        fs::create_dir_all(script.parent().unwrap()).unwrap();
        fs::write(&script, "").unwrap();
        let installed = root.path().join("models/precompiled/abc");
        fs::create_dir_all(installed.join("runtime-0123456789abcdef")).unwrap();
        fs::write(
            installed.join("installed.json"),
            r#"{"runtime_directory":"runtime-0123456789abcdef"}"#,
        )
        .unwrap();
        let model = installed.join("model.pkl");
        let (chosen, repo) = python_worker(&worker, &model, false).expect("carrot worker");
        assert_eq!(chosen, script);
        assert_eq!(repo, repository);
        let packaged =
            repository.join("rust/.runtime-packages/gen-test/rust/bin/openpilot-usbgpu-worker");
        fs::create_dir_all(packaged.parent().unwrap()).unwrap();
        fs::write(&packaged, "").unwrap();
        assert_eq!(
            python_worker(&packaged.canonicalize().unwrap(), &model, false),
            Some((script, repository))
        );
        assert!(python_worker(&packaged, &model, true).is_none());
        // Without the extracted runtime (or for a native/local artifact) the
        // Rust worker stays in use.
        fs::remove_dir(installed.join("runtime-0123456789abcdef")).unwrap();
        assert!(python_worker(&worker, &model, false).is_none());
    }
}
