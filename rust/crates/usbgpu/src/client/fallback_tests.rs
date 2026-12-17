//! Native load failures go directly back to the caller running the internal model.
use super::{
    oom_first, reaped, spawn_reaper, Client, Launch, NativeClaim, ReapSlot, Retired, REAP_SLOTS,
    RETIRING,
};
use crate::worker::{Info, Input, Metadata};
use std::{
    collections::BTreeMap,
    ffi::OsStr,
    path::Path,
    process::Command,
    sync::{atomic::AtomicBool, atomic::AtomicUsize, atomic::Ordering, Arc, Mutex},
    time::Duration,
};

const CAMERA: [u32; 2] = [1928, 1208];
static SERIAL: Mutex<()> = Mutex::new(());

fn info() -> Info {
    Info::new(
        Metadata {
            model_sha256: String::new(),
            checkpoint: "test".into(),
            inputs: ["desire:8", "traffic_convention:1,2", "action_t:1,2"]
                .map(|spec| {
                    let (name, shape) = spec.split_once(':').unwrap();
                    Input {
                        name: name.into(),
                        shape: shape.split(',').map(|d| d.parse().unwrap()).collect(),
                    }
                })
                .into(),
            output_count: 8,
            output_slices: BTreeMap::from([("plan".into(), [Some(0), Some(8), None])]),
        },
        CAMERA,
    )
    .unwrap()
}

fn ready_worker() -> Command {
    let info = info();
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            r#"truncate -s "$SIZE" "$2" && printf '%s\n' "$INFO" || exit 1
while c=$(dd bs=1 count=1 2>/dev/null) && [ -n "$c" ]; do printf '1\n'; done"#,
            "ready-worker",
        ])
        .env("SIZE", info.size.to_string())
        .env("INFO", serde_json::to_string(&info).unwrap());
    command
}

fn launch() -> Launch<'static> {
    Launch {
        worker: Path::new(""),
        model: Path::new("/nonexistent/model.pkl"),
        camera: CAMERA,
        timeout: Duration::from_secs(5),
        cancelled: Arc::new(AtomicBool::new(false)),
        progress: None,
    }
}

#[test]
fn native_failure_or_timeout_returns_directly_to_the_internal_model() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let root = tempfile::tempdir().unwrap();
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

    let model = install(root.path(), RUNTIME);
    crate::library::mark_python_only_for_test(DIGEST, Some((RUNTIME, 7)));
    let script = root
        .path()
        .join("openpilot/selfdrive/modeld/precompiled_worker.py");
    std::fs::create_dir_all(script.parent().unwrap()).unwrap();
    let marker = root.path().join("python-called");
    std::fs::write(&script, format!("open('{}','w').close()", marker.display())).unwrap();
    let worker = root.path().join("rust/bin/worker");
    std::fs::create_dir_all(worker.parent().unwrap()).unwrap();
    use std::os::unix::fs::PermissionsExt;
    for action in ["exit 3", "exec sleep 10"] {
        std::fs::write(
            &worker,
            format!(
                "#!/bin/sh\necho x >> '{}'\n{action}\n",
                root.path().join("calls").display()
            ),
        )
        .unwrap();
        std::fs::set_permissions(&worker, std::fs::Permissions::from_mode(0o700)).unwrap();
        let error = Client::launch(Launch {
            worker: &worker,
            model: &model,
            timeout: Duration::from_millis(200),
            ..launch()
        })
        .err()
        .unwrap();
        let expected = if action.starts_with("exec") {
            super::protocol::TIMED_OUT
        } else {
            "precompiled eGPU worker exited"
        };
        assert_eq!(error.to_string(), expected);
        assert!(!marker.exists());
    }
    assert_eq!(
        std::fs::read_to_string(root.path().join("calls")).unwrap(),
        "x\nx\n"
    );
}

#[test]
fn python_only_binding_is_refused_before_spawn() {
    let binding = crate::worker_artifact::Binding::python_only(Path::new("/"), "test");
    let error = Client::launch_recovery_with_assets(launch(), &binding)
        .err()
        .unwrap();
    assert!(error.to_string().contains("python_only"));
}

#[test]
fn the_native_worker_is_killed_before_driving_processes_on_low_memory() {
    let command = oom_first(OsStr::new("/rust/bin/openpilot-usbgpu-worker"));
    assert_eq!(command.get_program(), "sh");
    let args: Vec<_> = command.get_args().collect();
    assert!(args[1]
        .to_str()
        .unwrap()
        .starts_with("echo 1000 > /proc/self/oom_score_adj"));
    assert_eq!(args[2], "/rust/bin/openpilot-usbgpu-worker");
}

#[test]
fn only_one_native_load_runs_at_a_time() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let first = NativeClaim::take().unwrap();
    assert!(NativeClaim::take().is_none());
    drop(first);
    assert!(NativeClaim::take().is_some());
}

fn retired(
    child: std::process::Child,
    kill_deadline: Option<std::time::Instant>,
    slots: &'static AtomicUsize,
) -> Retired {
    Retired {
        child,
        kill_deadline,
        _slot: ReapSlot::reserve(slots).expect("free reap slot"),
    }
}

#[test]
fn the_reaper_keeps_a_worker_counted_until_it_exits_and_never_blocks_the_caller() {
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    static SLOTS: AtomicUsize = AtomicUsize::new(0);
    let reaper = spawn_reaper(&COUNT).unwrap();
    let mut stuck = Command::new("sh");
    stuck.args(["-c", "trap '' TERM; sleep 0.6"]);
    let started = std::time::Instant::now();
    for child in [
        stuck.spawn().unwrap(),
        Command::new("true").spawn().unwrap(),
    ] {
        COUNT.fetch_add(1, Ordering::AcqRel);
        reaper.try_send(retired(child, None, &SLOTS)).unwrap();
    }
    assert!(started.elapsed() < Duration::from_millis(200));
    std::thread::sleep(Duration::from_millis(300));
    // The quick one is reaped (and its slot freed) while the slow one runs.
    assert_eq!(COUNT.load(Ordering::Acquire), 1);
    assert_eq!(SLOTS.load(Ordering::Acquire), 1);
    let settle = std::time::Instant::now();
    while COUNT.load(Ordering::Acquire) != 0 && settle.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(COUNT.load(Ordering::Acquire), 0);
    assert_eq!(SLOTS.load(Ordering::Acquire), 0);
}

#[test]
fn the_reaper_kills_a_worker_ignoring_sigterm_at_its_deadline() {
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    static SLOTS: AtomicUsize = AtomicUsize::new(0);
    let reaper = spawn_reaper(&COUNT).unwrap();
    let mut stuck = Command::new("sh");
    stuck.args(["-c", "trap '' TERM; while :; do sleep 0.1; done"]);
    let deadline = std::time::Instant::now() + Duration::from_millis(300);
    COUNT.fetch_add(1, Ordering::AcqRel);
    reaper
        .try_send(retired(stuck.spawn().unwrap(), Some(deadline), &SLOTS))
        .unwrap();
    std::thread::sleep(Duration::from_millis(150));
    assert_eq!(
        COUNT.load(Ordering::Acquire),
        1,
        "killed before its deadline"
    );
    let settle = std::time::Instant::now();
    while COUNT.load(Ordering::Acquire) != 0 && settle.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(COUNT.load(Ordering::Acquire), 0);
    assert_eq!(SLOTS.load(Ordering::Acquire), 0);
}

#[test]
fn reap_slots_are_bounded_and_returned_on_drop() {
    static SLOTS: AtomicUsize = AtomicUsize::new(0);
    let held: Vec<_> = (0..REAP_SLOTS)
        .map(|_| ReapSlot::reserve(&SLOTS).expect("slot"))
        .collect();
    assert!(ReapSlot::reserve(&SLOTS).is_none());
    drop(held);
    assert_eq!(SLOTS.load(Ordering::Acquire), 0);
    assert!(ReapSlot::reserve(&SLOTS).is_some());
}

#[test]
fn stopping_a_worker_returns_at_once_even_if_it_ignores_sigterm() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut stubborn = ready_worker();
    let script = stubborn
        .get_args()
        .nth(1)
        .unwrap()
        .to_str()
        .unwrap()
        .to_owned();
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            &format!("trap '' TERM; {script}\nwhile :; do sleep 0.1; done"),
            "stubborn-worker",
        ])
        .envs(
            stubborn
                .get_envs()
                .filter_map(|(k, v)| Some((k.to_owned(), v?.to_owned()))),
        );
    stubborn = command;
    let client = Client::from_command(stubborn, launch()).expect("ready worker");
    let started = std::time::Instant::now();
    drop(client);
    assert!(
        started.elapsed() < Duration::from_millis(50),
        "{:?}",
        started.elapsed()
    );
    assert_eq!(RETIRING.load(Ordering::Acquire), 1);
    let settle = std::time::Instant::now();
    while RETIRING.load(Ordering::Acquire) != 0 && settle.elapsed() < Duration::from_secs(6) {
        std::thread::sleep(Duration::from_millis(20));
    }
    // SIGKILL after the grace, then reaped.
    assert!(settle.elapsed() >= Duration::from_millis(1500));
    assert_eq!(RETIRING.load(Ordering::Acquire), 0);
}

#[test]
fn an_already_reaped_worker_is_released_and_a_live_one_is_kept() {
    static SLOTS: AtomicUsize = AtomicUsize::new(0);
    let count = AtomicUsize::new(2);
    let mut done = Command::new("true").spawn().unwrap();
    done.wait().unwrap();
    assert!(reaped(&mut retired(done, None, &SLOTS), &count));
    let mut live = retired(
        Command::new("sleep").arg("5").spawn().unwrap(),
        None,
        &SLOTS,
    );
    assert!(!reaped(&mut live, &count));
    assert_eq!(count.load(Ordering::Acquire), 1);
    live.child.kill().unwrap();
    live.child.wait().unwrap();
    drop(live);
    assert_eq!(SLOTS.load(Ordering::Acquire), 0);
}

#[test]
fn a_cancelled_launch_spawns_no_worker() {
    let root = tempfile::tempdir().unwrap();
    let marker = root.path().join("spawned");
    let spawn = || {
        let mut command = Command::new("sh");
        command
            .args(["-c", "touch \"$MARKER\"", "marker"])
            .env("MARKER", &marker);
        command
    };
    let cancelled = launch();
    cancelled.cancelled.store(true, Ordering::Release);
    assert!(matches!(
        Client::from_command(spawn(), cancelled),
        Err(crate::Error::Cancelled)
    ));
    assert!(!marker.exists());
}
