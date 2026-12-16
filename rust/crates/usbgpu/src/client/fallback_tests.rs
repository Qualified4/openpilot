//! Two-stage eGPU fallback: Rust native -> precompiled_worker.py -> (drivingd)
//! internal model. A failed launch here is what sends drivingd to CD210.
use super::{
    claim, oom_first, reaped, spawn_reaper, take_python_retry, worker_plan, Client, Launch,
    ReapSlot, Retired, WorkerPlan, NATIVE_ATTEMPTS, NATIVE_FAILURES, REAP_SLOTS, RETIRING,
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

fn failing_worker() -> Command {
    let mut command = Command::new("sh");
    command.args(["-c", "exit 3", "failing-worker"]);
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
fn native_first_only_with_native_assets_python_fallback_and_attempts_left() {
    assert_eq!(
        worker_plan(true, true, None, 0),
        WorkerPlan::NativeThenPython
    );
    // BCM ships no native HCQ companions yet: straight to Python.
    assert_eq!(worker_plan(true, false, None, 0), WorkerPlan::Python);
    // Once native failed in this process, later launches skip it.
    assert_eq!(
        worker_plan(true, true, None, NATIVE_ATTEMPTS),
        WorkerPlan::Python
    );
    // Without carrot's worker there is nothing to fall back to.
    assert_eq!(worker_plan(false, true, None, 0), WorkerPlan::Native);
    assert_eq!(worker_plan(false, false, None, 9), WorkerPlan::Native);
    // Explicit settings.
    let one = Some(OsStr::new("1"));
    let zero = Some(OsStr::new("0"));
    assert_eq!(worker_plan(true, true, one, 0), WorkerPlan::Native);
    assert_eq!(worker_plan(true, true, zero, 0), WorkerPlan::Python);
    // =0 never silently runs native when the Python worker is missing.
    assert_eq!(worker_plan(false, true, zero, 0), WorkerPlan::Python);
}

#[test]
fn a_failed_native_launch_falls_back_to_the_python_worker() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let before = NATIVE_FAILURES.load(Ordering::Acquire);
    let client = Client::run_plan(
        WorkerPlan::NativeThenPython,
        launch(),
        failing_worker(),
        Some(ready_worker()),
        false,
    )
    .expect("python fallback");
    assert!(client.python);
    assert!(!client.native_first);
    assert_eq!(NATIVE_FAILURES.load(Ordering::Acquire), before + 1);
}

#[test]
fn native_and_python_failing_returns_the_error_that_selects_the_internal_model() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let before = NATIVE_FAILURES.load(Ordering::Acquire);
    assert!(Client::run_plan(
        WorkerPlan::NativeThenPython,
        launch(),
        failing_worker(),
        Some(failing_worker()),
        false,
    )
    .is_err());
    assert_eq!(NATIVE_FAILURES.load(Ordering::Acquire), before + 1);
}

#[test]
fn a_ready_native_worker_is_kept_and_its_later_failure_disables_native() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut client = Client::run_plan(
        WorkerPlan::NativeThenPython,
        launch(),
        ready_worker(),
        Some(failing_worker()),
        false,
    )
    .expect("native worker");
    assert!(!client.python);
    assert!(client.native_first);
    let before = NATIVE_FAILURES.load(Ordering::Acquire);
    let _ = client.fail(crate::Error::Contract("simulated native run failure"));
    assert_eq!(NATIVE_FAILURES.load(Ordering::Acquire), before + 1);
    assert!(!client.native_first);
}

#[test]
fn a_python_only_binding_never_tries_the_native_worker() {
    let binding = crate::worker_artifact::Binding::python_only(Path::new("/assets"), "b6d68f7b");
    assert!(!binding.native());
    assert_eq!(
        worker_plan(true, binding.native(), None, 0),
        WorkerPlan::Python
    );
}

#[test]
fn python_only_setting_without_the_python_worker_fails_clearly() {
    let refused = Client::run_plan(WorkerPlan::Python, launch(), failing_worker(), None, false)
        .err()
        .expect("refused");
    assert!(
        refused
            .to_string()
            .contains("Python eGPU worker unavailable"),
        "{refused}"
    );
}

#[test]
fn a_late_native_failure_owes_recovery_exactly_one_python_retry() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let _ = take_python_retry();
    // The in-launch fallback already ran Python: nothing is owed.
    let _ = Client::run_plan(
        WorkerPlan::NativeThenPython,
        launch(),
        failing_worker(),
        Some(ready_worker()),
        false,
    )
    .expect("python fallback");
    assert!(!take_python_retry());
    // A ready native worker abandoned after a late probe is owed one retry.
    let mut client = Client::run_plan(
        WorkerPlan::NativeThenPython,
        launch(),
        ready_worker(),
        None,
        false,
    )
    .expect("native worker");
    let before = NATIVE_FAILURES.load(Ordering::Acquire);
    client.abandon_native();
    client.abandon_native();
    assert_eq!(NATIVE_FAILURES.load(Ordering::Acquire), before + 1);
    assert!(take_python_retry());
    assert!(!take_python_retry());
}

#[test]
fn a_native_load_timeout_does_not_block_the_python_fallback() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut stuck = Command::new("sh");
    stuck.args([
        "-c",
        "trap '' TERM; while :; do sleep 0.1; done",
        "stuck-worker",
    ]);
    let mut short = launch();
    short.timeout = Duration::from_secs(1);
    let started = std::time::Instant::now();
    let client = Client::run_plan(
        WorkerPlan::NativeThenPython,
        short,
        stuck,
        Some(ready_worker()),
        false,
    )
    .expect("python fallback");
    assert!(client.python);
    assert!(
        started.elapsed() < Duration::from_secs(10),
        "{:?}",
        started.elapsed()
    );
    drop(client);
    let settle = std::time::Instant::now();
    while RETIRING.load(Ordering::Acquire) != 0 && settle.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(RETIRING.load(Ordering::Acquire), 0);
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
    let failures = NATIVE_FAILURES.swap(0, Ordering::AcqRel);
    let (plan, first) = claim(WorkerPlan::NativeThenPython);
    assert_eq!(plan, WorkerPlan::NativeThenPython);
    assert!(first.is_some());
    assert_eq!(claim(WorkerPlan::NativeThenPython).0, WorkerPlan::Python);
    assert_eq!(claim(WorkerPlan::Native).0, WorkerPlan::Native);
    drop(first);
    assert_eq!(
        claim(WorkerPlan::NativeThenPython).0,
        WorkerPlan::NativeThenPython
    );
    NATIVE_FAILURES.store(failures, Ordering::Release);
}

#[test]
fn a_native_failure_recorded_just_before_the_claim_sends_the_launch_to_python() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    // The plan was made while no native launch had failed, but one failed
    // before this launch claimed the native slot.
    let failures = NATIVE_FAILURES.swap(NATIVE_ATTEMPTS, Ordering::AcqRel);
    let (plan, held) = claim(WorkerPlan::NativeThenPython);
    assert_eq!(plan, WorkerPlan::Python);
    assert!(held.is_none());
    // The slot was released, not leaked.
    NATIVE_FAILURES.store(0, Ordering::Release);
    assert_eq!(
        claim(WorkerPlan::NativeThenPython).0,
        WorkerPlan::NativeThenPython
    );
    NATIVE_FAILURES.store(failures, Ordering::Release);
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
    let client = Client::run_plan(
        WorkerPlan::Python,
        launch(),
        failing_worker(),
        Some(stubborn),
        false,
    )
    .expect("ready worker");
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
    for plan in [
        WorkerPlan::NativeThenPython,
        WorkerPlan::Python,
        WorkerPlan::Native,
    ] {
        let error = Client::run_plan(plan, cancelled.clone(), spawn(), Some(spawn()), false)
            .err()
            .expect("cancelled");
        assert!(
            matches!(error, crate::Error::Cancelled),
            "{plan:?}: {error}"
        );
    }
    assert!(!marker.exists());
}
