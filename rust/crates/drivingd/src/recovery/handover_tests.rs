//! The eGPU transition end to end on the host, with a stand-in for the native
//! worker: the drive's first start loading for 16 s while the
//! internal model is late (drive 00000452, 03c33e4f2), handover, live frames,
//! late and missing replies, return to the internal model, and a re-handover.
use super::Recovery;
use crate::{recovery_policy::State, recovery_prepare::Preparation, usb_model::UsbModel};
use openpilot_usbgpu::{
    client::{Client, Frame},
    worker_progress::{LoadProgress, PREPARED},
};
use std::{
    collections::{BTreeMap, VecDeque},
    path::{Path, PathBuf},
    process::Command,
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

const CAMERA: [u32; 2] = [1344, 760];

fn info() -> openpilot_usbgpu::worker::Info {
    use openpilot_usbgpu::worker::{Info, Input, Metadata};
    let input = |name: &str, shape: &[usize]| Input {
        name: name.into(),
        shape: shape.to_vec(),
    };
    Info::new(
        Metadata {
            model_sha256: String::new(),
            checkpoint: "test".into(),
            inputs: vec![
                input("desire", &[8]),
                input("traffic_convention", &[1, 2]),
                input("action_t", &[1, 2]),
            ],
            output_count: 8,
            output_slices: BTreeMap::from([("plan".into(), [Some(0), Some(8), None])]),
        },
        CAMERA,
    )
    .unwrap()
}

/// Ready after LOAD seconds; request n sleeps the n-th DELAYS entry ("exit"
/// ends the worker), then answers "1". Any other command answers "1".
fn worker(load: f64, delays: &str) -> Command {
    let info = info();
    let mut command = Command::new("sh");
    command
        .args([
            "-c",
            r#"sleep "$LOAD"; truncate -s "$SIZE" "$2" && printf '%s\n' "$INFO" || exit 1
set -- $DELAYS
while c=$(dd bs=1 count=1 2>/dev/null) && [ -n "$c" ]; do
  if [ "$c" = r ]; then
    d=${1:-0}; [ $# -gt 0 ] && shift
    [ "$d" = exit ] && exit 3
    sleep "$d"
  fi
  printf '1\n'
done"#,
            "fake-worker",
        ])
        .env("LOAD", load.to_string())
        .env("SIZE", info.size.to_string())
        .env("INFO", serde_json::to_string(&info).unwrap())
        .env("DELAYS", delays);
    command
}

struct Bench {
    recovery: Recovery,
    origin: Instant,
    _directory: tempfile::TempDir,
}
impl Bench {
    /// One worker (load seconds, reply delays) per preparation, in order.
    fn new(workers: &[(f64, &str)]) -> Self {
        let directory = tempfile::tempdir().unwrap();
        let model: PathBuf = directory.path().join("b4dead3e").join("model.pkl");
        std::fs::create_dir_all(model.parent().unwrap()).unwrap();
        let preparation = Preparation {
            model,
            worker: PathBuf::new(),
            assets: PathBuf::new(),
            camera: CAMERA,
            identity: serde_json::json!({"format": "comma-generic-onnx"}),
            asset_manifest_sha256: String::new(),
            model_sha256: String::new(),
        };
        let plan: Arc<Mutex<VecDeque<(f64, String)>>> = Arc::new(Mutex::new(
            workers
                .iter()
                .map(|(load, d)| (*load, (*d).to_owned()))
                .collect(),
        ));
        let prepare = Arc::new(move |_cancel, _startup, progress: &LoadProgress| {
            let (load, delays) = plan.lock().unwrap().pop_front().expect("planned worker");
            progress.advance(42);
            let model = Client::load_command(worker(load, &delays), Path::new("model"), CAMERA)
                .map_err(|error| error.to_string())
                .and_then(|client| UsbModel::from_client(client).map_err(|e| e.to_string()))?;
            progress.advance(PREPARED);
            Ok(model)
        });
        let mut recovery = Recovery::with_prepare(
            preparation,
            &directory.path().join("status.json"),
            &directory.path().join("budget.json"),
            prepare,
        )
        .unwrap();
        recovery.policy.startup();
        Self {
            recovery,
            origin: Instant::now(),
            _directory: directory,
        }
    }
    /// The published report, as the screens read it.
    fn status(&self) -> serde_json::Value {
        let path = self._directory.path().join("status.json");
        serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap()
    }
    fn now(&self) -> f64 {
        self.origin.elapsed().as_secs_f64()
    }
    /// One 20 Hz internal-model frame: observe, then tick, as drivingd does.
    fn internal(&mut self, work: f64, dropped: bool, may_join: bool) -> Option<UsbModel> {
        thread::sleep(Duration::from_millis(50));
        let now = self.now();
        self.recovery.observe(now, true, work, dropped).unwrap();
        self.recovery.tick(now, true, may_join).unwrap()
    }
}

fn live_frame(model: &mut UsbModel) -> (Result<bool, String>, f64) {
    let image = vec![7u8; model.client.info.frame_size];
    let inputs = [0f32; 12];
    let started = Instant::now();
    let result = model
        .client
        .run_when_ready(false, || Frame {
            main: &image,
            extra: &image,
            transforms: [[0.; 9]; 2],
            inputs: &inputs,
        })
        .map(|values| values.is_some())
        .map_err(|error| error.to_string());
    (result, started.elapsed().as_secs_f64())
}

/// The internal model during drive 00000452's first eGPU load: camera drops and
/// frames over the 50 ms work limit right after the worker started.
fn owner_log_frame(index: u32) -> (f64, bool) {
    let dropped = matches!(index, 3 | 4 | 40 | 41);
    let work = if index.is_multiple_of(7) || index < 10 {
        0.08
    } else {
        0.03
    };
    (work, dropped)
}

#[test]
fn discovery_can_prepare_but_cannot_claim_before_publication() {
    let mut bench = Bench::new(&[(0., "0")]);
    assert!(bench.recovery.tick(0., true, false).unwrap().is_none());
    assert_eq!(bench.recovery.policy.state, State::Recovering);
    while bench.recovery.policy.state != State::Ready {
        thread::sleep(Duration::from_millis(10));
        assert!(bench.now() < 5.);
        assert!(bench
            .recovery
            .tick(bench.now(), true, true)
            .unwrap()
            .is_none());
    }
    assert_eq!(bench.recovery.policy.budget.attempts, 0);
    assert!(bench.internal(0.03, false, false).is_none());
    assert!(bench.internal(0.03, false, true).is_some());
}

#[test]
fn first_start_survives_a_late_internal_model_then_hands_over_falls_back_and_returns() {
    let mut bench = Bench::new(&[(16.3, "0 0 0.3 0 2"), (0.5, "0 0")]);
    // 1. The first start loads for 16.3 s while internal frames are late or
    //    dropped. Before the fix the first bad frame stopped eGPU for the boot.
    let mut index = 0;
    let started = bench.now();
    while bench.recovery.policy.state != State::Ready {
        let (work, dropped) = owner_log_frame(index);
        assert!(bench.internal(work, dropped, false).is_none());
        assert_ne!(
            bench.recovery.policy.state,
            State::Stopped,
            "first start stopped at frame {index}: {}",
            bench.recovery.policy.reason
        );
        index += 1;
        assert!(bench.now() - started < 30., "load never finished");
    }
    assert!(bench.now() - started >= 16.0);
    assert!(!bench.recovery.policy.budget.stopped);
    // 2. Handover at the first standstill frame, even one over 50 ms of work.
    let mut model = bench.internal(0.08, false, true).expect("handover");
    model.client.enter_live();
    assert_eq!(bench.recovery.policy.state, State::Idle);
    // 3. Live: normal replies, then a 300 ms reply is absorbed without holding
    //    the frame loop, then a reply still missing at 450 ms falls back.
    assert!(matches!(live_frame(&mut model), (Ok(true), _)));
    assert!(matches!(live_frame(&mut model), (Ok(true), _)));
    let (result, waited) = live_frame(&mut model);
    assert_eq!(result, Ok(false));
    assert!(waited < 0.25, "frame loop held {waited:.3} s");
    // The late reply is consumed within 450 ms of its request; until then a
    // frame is left unpublished, never held for more than 150 ms.
    let consumed = Instant::now();
    loop {
        match live_frame(&mut model) {
            (Ok(true), _) => break,
            (Ok(false), waited) => assert!(waited < 0.25, "frame loop held {waited:.3} s"),
            (Err(error), _) => panic!("a 300 ms reply fell back: {error}"),
        }
        assert!(consumed.elapsed() < Duration::from_millis(450));
    }
    let failure = loop {
        match live_frame(&mut model) {
            (Ok(false), waited) => assert!(waited < 0.25, "frame loop held {waited:.3} s"),
            (Err(error), _) => break error,
            (Ok(true), _) => panic!("a 2 s reply was published"),
        }
    };
    assert_eq!(failure, "precompiled eGPU worker timed out");
    drop(model);
    // 4. Back on the internal model; the timeout is retryable as in carrot.
    let failed_at = bench.now();
    bench.recovery.failed(failed_at, &failure).unwrap();
    assert_eq!(bench.recovery.policy.state, State::Waiting);
    // 5. Retry after the 10 s backoff and 3 s of healthy internal output, then
    //    hand over again.
    let model = loop {
        if let Some(model) = bench.internal(0.03, false, true) {
            break model;
        }
        assert_ne!(bench.recovery.policy.state, State::Stopped);
        assert!(bench.now() - failed_at < 25., "no re-handover");
    };
    assert!(bench.now() - failed_at >= 10.);
    assert_eq!(bench.recovery.policy.budget.attempts, 1);
    drop(model);
}

#[test]
fn a_worker_that_exits_after_handover_returns_to_the_internal_model_at_once() {
    let mut bench = Bench::new(&[(0.2, "0 exit")]);
    let mut model = loop {
        if let Some(model) = bench.internal(0.03, false, true) {
            break model;
        }
        assert!(bench.now() < 10.);
    };
    model.client.enter_live();
    assert!(matches!(live_frame(&mut model), (Ok(true), _)));
    let (result, waited) = live_frame(&mut model);
    let error = result.expect_err("worker exited");
    assert!(waited < 0.5, "frame loop held {waited:.3} s");
    let now = bench.now();
    bench.recovery.failed(now, &error).unwrap();
    eprintln!(
        "worker exit: {error} -> {:?} {}",
        bench.recovery.policy.state, bench.recovery.policy.reason
    );
    assert_ne!(bench.recovery.policy.state, State::Recovering);
}

#[test]
fn a_retry_still_yields_to_a_late_internal_model_as_in_carrot() {
    let mut bench = Bench::new(&[(0.2, ""), (3.0, "")]);
    let model = loop {
        if let Some(model) = bench.internal(0.03, false, true) {
            break model;
        }
        assert!(bench.now() < 10.);
    };
    drop(model);
    let now = bench.now();
    bench
        .recovery
        .failed(now, "precompiled eGPU worker timed out")
        .unwrap();
    while bench.recovery.policy.state != State::Recovering {
        assert!(bench.internal(0.03, false, false).is_none());
        assert!(bench.now() - now < 20.);
    }
    bench.internal(0.08, false, false);
    assert_eq!(bench.recovery.policy.state, State::Stopped);
    assert_eq!(bench.recovery.policy.reason, "internal_delayed");
    assert!(bench.recovery.policy.budget.stopped);
}

#[test]
fn the_report_carries_each_attempts_own_progress_and_none_in_between() {
    let mut bench = Bench::new(&[(2.5, "0"), (2.5, "0")]);
    let start = |bench: &mut Bench| {
        let mut seen = Vec::new();
        while bench.recovery.policy.state != State::Ready {
            assert!(bench.internal(0.03, false, false).is_none());
            if bench.recovery.policy.state == State::Recovering {
                seen.extend(bench.status()["progress"].as_u64());
            }
            assert!(bench.now() < 40.);
        }
        assert!(seen.is_sorted() && seen.contains(&42), "{seen:?}");
        assert!(seen[0] <= 42, "a new attempt starts over: {seen:?}");
        let ready = bench.now();
        while bench.now() - ready < 1.2 {
            assert!(bench.internal(0.03, false, false).is_none());
        }
        assert_eq!(bench.status()["progress"], 99);
        let model = bench.internal(0.03, false, true).expect("handover");
        assert_eq!(bench.status()["progress"], 100);
        assert_eq!(bench.status()["state"], "idle");
        model
    };
    drop(start(&mut bench));
    let now = bench.now();
    bench
        .recovery
        .failed(now, "precompiled eGPU worker timed out")
        .unwrap();
    assert_eq!(bench.status()["state"], "waiting");
    assert!(bench.status()["progress"].is_null());
    drop(start(&mut bench));
}
