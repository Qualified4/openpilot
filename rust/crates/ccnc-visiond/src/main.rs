//! ccnc_visiond: vehicle boxes from the wide camera's side views while the car stands or creeps, and the kind
//! (car, truck, bus) of the radar cars ahead from the road camera.
//! Input: VisionIPC `wideRoad` and `road`, `carState.vEgo`, `liveCalibration` and CcncMap. Output: one CcncVision
//! (`customReserved4`) per processed frame, one with the classifier's answers when it has new ones, and a status
//! message about once a second while nothing is processed. The side views are built from liveCalibration; no side
//! frame is processed before calibrationd says calibrated.
//!
//! The road camera is looked at only while CcncMap has a radar car in FF, LF or RF without a confirmed kind (or one
//! due a recheck), at `gate::FrontPace`, by day and by night (`detect::Detector::run_front`). The classifier runs on
//! its own thread (`classify`) and never holds detection up.
//!
//! Environment:
//! * `CCNC_VISIOND_ASSETS`: directory with the pinned MNN and ORT assets (default `/data/ccnc_visiond`).
//! * `CCNC_VISIOND_ENGINE`: `mnn` (default), `mnn-cpu`, `ort`, or `tract` when built with the `tract` feature.
//! * `CCNC_VISIOND_HALT`: set by the launcher when the assets are missing or their sha256 differs. The process
//!   halts with this reason instead of loading anything.
//! * `CCNC_VISIOND_FIXED_MAPS`: replay checks only. Directory with `map_vL.bin` and `map_vR.bin` used for every
//!   frame instead of liveCalibration, which is then not needed.
//! * `CCNC_VISIOND_POLICY`: `idle` (default, `SCHED_IDLE`), `batch`, or `other`.
//! * `CCNC_VISIOND_CPUS`: CPU affinity list (default `0-2`, or `all`/`none` to inherit).
//! * `CCNC_VISIOND_THREADS`: ORT/tract intra-op threads (default `2`, max `4`).
//! * `CCNC_VISIOND_NICE`: nice value when policy is `other` or `batch` (default `19`).
//! * `CCNC_VISIOND_MIN_PERIOD_MS`: optional minimum interval between inferences in ms (default `0`).
//! * `CCNC_VISIOND_FRONT_MS`, `CCNC_VISIOND_FRONT_STOP_MS`: road camera period (`sched`).

mod assets;
mod calib;
mod classify;
mod detect;
mod dm_pace;
mod engine;
mod gate;
mod mnn;
mod night;
mod nv12;
mod pre;
mod remap;
mod sched;
mod vipc;
mod wcam;
mod yolox;

use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

use ccnc_vision_msg::{Calibration, KindResult, Status, View, VisionBox, VisionOut};
use openpilot_messaging::services;
use openpilot_msgq::{Publisher as Pub, Subscriber as Sub, VisionStream};

const SPEED_SERVICE: &str = "carState";
const CALIBRATION_SERVICE: &str = "liveCalibration";
const MAP_SERVICE: &str = "customReserved3";
const CAMERA_SERVER: &str = "camerad";
/// Sleep while the speed keeps the detector off.
const IDLE: Duration = Duration::from_millis(100);
/// Sleep while waiting for the next camera frame (20 Hz).
const FRAME_WAIT: Duration = Duration::from_millis(5);

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn request_stop(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

fn configure(sched_cfg: &sched::Config) -> io::Result<()> {
    unsafe {
        let parent = libc::getppid();
        let mut action: libc::sigaction = std::mem::zeroed();
        libc::sigemptyset(&mut action.sa_mask);
        action.sa_sigaction = request_stop as *const () as libc::sighandler_t;
        if libc::sigaction(libc::SIGTERM, &action, std::ptr::null_mut()) != 0
            || libc::sigaction(libc::SIGINT, &action, std::ptr::null_mut()) != 0
            || libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0
        {
            return Err(io::Error::last_os_error());
        }
        if libc::getppid() != parent {
            STOP.store(true, Ordering::Relaxed);
            return Ok(());
        }
    }
    // Applied before ORT loads so inference worker threads inherit both affinity and policy.
    let _ = sched_cfg.apply_current()?;
    Ok(())
}

fn sleep_interruptible(mut remaining: Duration) {
    while !remaining.is_zero() && !STOP.load(Ordering::Relaxed) {
        let step = remaining.min(Duration::from_millis(20));
        sleep(step);
        remaining = remaining.saturating_sub(step);
    }
}

fn clock_ns(clock: libc::clockid_t) -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    assert_eq!(unsafe { libc::clock_gettime(clock, &mut ts) }, 0);
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

fn state_path() -> String {
    std::env::var("VISIOND_STATE").unwrap_or_else(|_| "/dev/shm/ccnc_visiond".into())
}

/// Prefer MNN OpenCL with automatic CPU ORT fallback (tract in a tract-only build).
fn engine_name() -> String {
    std::env::var("CCNC_VISIOND_ENGINE").unwrap_or_else(|_| {
        if cfg!(feature = "ort") {
            "mnn"
        } else {
            "tract"
        }
        .into()
    })
}

/// Status messages while no frame is processed, at most this often.
const STATUS_PERIOD: Duration = Duration::from_secs(1);
/// Inference failures in a row before the process stops. One failed frame (a buffer replaced while it was copied,
/// an allocation that failed) is dropped and the next frame is tried. Ten in a row are several seconds at the
/// device's rate: the cause is not passing, and a restart would meet it again.
const MAX_FAILURES: u32 = 10;

/// `sof` (CLOCK_BOOTTIME) on CLOCK_MONOTONIC, from both clocks read at the same moment. The two differ by the time
/// the device was suspended.
fn frame_mono_time(sof: u64, boot_now: u64, mono_now: u64) -> u64 {
    sof.saturating_sub(boot_now.saturating_sub(mono_now))
}

/// Publish with logMonoTime on CLOCK_MONOTONIC, the clock of the Python publishers this process is read next to.
fn send(publisher: &mut Pub, out: &VisionOut) -> anyhow::Result<()> {
    publisher.send(&ccnc_vision_msg::encode(
        out,
        clock_ns(libc::CLOCK_MONOTONIC),
    ))?;
    Ok(())
}

/// The once-a-second message while no frame is published.
struct Quiet {
    last: Option<Instant>,
}

impl Quiet {
    fn report(
        &mut self,
        publisher: &mut Pub,
        status: Status,
        view: View,
        calibration: Calibration,
    ) -> anyhow::Result<()> {
        if self.last.is_some_and(|last| last.elapsed() < STATUS_PERIOD) {
            return Ok(());
        }
        self.last = Some(Instant::now());
        let out = VisionOut {
            status,
            frame_id: 0,
            timestamp_sof: 0,
            frame_mono_time: 0,
            view,
            processing_ms: 0.0,
            night_corrected: false,
            calibration,
            boxes: Vec::new(),
            kinds: Vec::new(),
        };
        send(publisher, &out)
    }

    /// The classifier's answers go out as they come, in a message of their own.
    fn kinds(
        &mut self,
        publisher: &mut Pub,
        kinds: Vec<KindResult>,
        calibration: Calibration,
    ) -> anyhow::Result<()> {
        let out = VisionOut {
            status: Status::Kinds,
            frame_id: 0,
            timestamp_sof: 0,
            frame_mono_time: 0,
            view: View::CropFront,
            processing_ms: 0.0,
            night_corrected: false,
            calibration,
            boxes: Vec::new(),
            kinds,
        };
        send(publisher, &out)
    }

    /// A frame went out: the next status message waits a full period.
    fn frame(&mut self) {
        self.last = Some(Instant::now());
    }
}

/// Stay alive and say so once a second: a restart would fail the same way, and the reason file tells the two
/// apart from a crash.
/// After the detector's first inference, whichever camera it was: catch any ORT worker thread created lazily then.
fn recheck_threads(sched_cfg: &sched::Config, applied: &sched::Applied, done: &mut bool) {
    if *done {
        return;
    }
    let after = sched_cfg.apply_all_threads();
    if after.threads_seen != applied.threads_seen {
        eprintln!(
            "ccnc_visiond: sched after first run active={} tasks={}/{}/{}",
            after.active_cpus, after.policy_ok, after.affinity_ok, after.threads_seen,
        );
    }
    *done = true;
}

fn halt(stage: &str, err: anyhow::Error, publisher: &mut Pub) -> anyhow::Result<()> {
    let reason = format!("{stage}: {err:#}");
    eprintln!("ccnc_visiond: publishing stopped, {reason}");
    let path = format!("{}.halted", state_path());
    if let Err(err) = std::fs::write(&path, format!("{reason}\n")) {
        eprintln!("ccnc_visiond: cannot write {path}: {err}");
    }
    let mut quiet = Quiet { last: None };
    while !STOP.load(Ordering::Relaxed) {
        quiet.report(
            publisher,
            Status::Halted,
            ccnc_vision_msg::View::SideL,
            Calibration::UNKNOWN,
        )?;
        sleep(IDLE);
    }
    Ok(())
}

fn capacity(service: &str) -> usize {
    services::lookup(service)
        .expect("CCNC vision service is registered")
        .queue_size
}

fn run() -> anyhow::Result<()> {
    let sched_cfg = sched::Config::from_env();
    configure(&sched_cfg)?;
    if STOP.load(Ordering::Relaxed) {
        return Ok(());
    }
    let mut speed = Sub::for_runtime(SPEED_SERVICE, true, capacity(SPEED_SERVICE))?;
    // A malformed calibration is ignored while the earlier usable calibration stays active.
    let mut calibration =
        Sub::for_runtime(CALIBRATION_SERVICE, false, capacity(CALIBRATION_SERVICE))?;
    let mut map_sub = Sub::for_runtime(MAP_SERVICE, true, capacity(MAP_SERVICE))?;
    let service = ccnc_vision_msg::SERVICE;
    let mut publisher = Pub::for_runtime(service, capacity(service))?;
    let state = state_path();
    match std::fs::remove_file(format!("{state}.halted")) {
        Ok(()) => {}
        Err(err) if err.kind() == io::ErrorKind::NotFound => {}
        Err(err) => eprintln!("ccnc_visiond: clear halted marker: {err}"),
    }
    let assets = PathBuf::from(
        std::env::var_os("CCNC_VISIOND_ASSETS").unwrap_or_else(|| "/data/ccnc_visiond".into()),
    );
    let library = match assets::verify(&assets) {
        Ok(library) => library,
        Err(err) => return halt("assets", err, &mut publisher),
    };
    let mut backend = engine_name();
    if matches!(backend.as_str(), "mnn" | "mnn-cpu") {
        if let Err(error) = assets::verify_mnn(&assets) {
            eprintln!("ccnc_visiond: classifier=ort-fallback MNN runtime unavailable ({error:#})");
            backend = "ort".into();
        }
    }
    let loaded = detect::Detector::load(&assets, &library, &backend, sched_cfg.threads).and_then(
        |mut detector| {
            if let Some(dir) = std::env::var_os("CCNC_VISIOND_FIXED_MAPS") {
                detector.fixed_maps(std::path::Path::new(&dir))?;
                eprintln!(
                    "ccnc_visiond: fixed side view maps from {}, liveCalibration not used",
                    dir.to_string_lossy()
                );
            }
            Ok(detector)
        },
    );
    let mut detector = match loaded {
        Ok(detector) => detector,
        Err(err) => return halt("load", err, &mut publisher),
    };
    let mut classifier = resolve_kind_dir()
        .and_then(|kind_dir| {
            assets::verify_kind(&kind_dir)?;
            classify::Classifier::start(move || {
                classify::open_engine(&assets, &kind_dir, &library, &backend)
            })
        })
        .map_err(|err| eprintln!("ccnc_visiond: classifier=disabled ({err:#})"))
        .ok();
    let applied = sched_cfg.apply_all_threads();
    eprintln!(
        "ccnc_visiond: sched policy={} cpus={} active={} threads={} min_period_ms={} front_ms={} tasks={}/{}/{}",
        sched_cfg.policy.name(),
        sched_cfg.cpus.format(),
        applied.active_cpus,
        sched_cfg.threads,
        sched_cfg.min_period.as_millis(),
        sched_cfg.front.map_or("off".into(), |p| format!("{}/{}", p.moving_ns / 1_000_000, p.standing_ns / 1_000_000)),
        applied.policy_ok,
        applied.affinity_ok,
        applied.threads_seen,
    );
    let mut camera = vipc::Client::new(VisionStream::WideRoad, CAMERA_SERVER);
    let mut road = vipc::Client::new(VisionStream::Road, CAMERA_SERVER);
    // When the last road frame's detection ended: the pace is the rest after it, so a slow detection never runs
    // back to back.
    let mut last_front = None;
    let front_pace = sched_cfg.front;
    let mut road_wrong_size = None;
    let mut gate = gate::Gate::with_low_speed_only(!detector.is_gpu());
    if !detector.is_gpu() {
        eprintln!(
            "ccnc_visiond: CPU fallback active; wide gate degraded to <= {:.1} m/s",
            gate::STANDING_MAX_SPEED
        );
    }
    let mut calib = calib::Calib::default();
    let mut rejected = None;
    let mut calibrated = false;
    let mut quiet = Quiet { last: None };
    let mut failures = 0;
    let mut wrong_size = None;
    let mut wide_unavailable = false;
    let mut threads_rechecked = false;
    let min_period_ns = sched_cfg.min_period.as_nanos() as u64;
    while !STOP.load(Ordering::Relaxed) {
        let now = clock_ns(libc::CLOCK_MONOTONIC);
        if let Some(bytes) = speed.receive(Duration::ZERO)? {
            if let Some((cs, stamp)) = ccnc_vision_msg::car_state(&bytes)
                .zip(ccnc_vision_msg::event_time(&bytes))
                .filter(|(_, stamp)| *stamp <= now)
            {
                gate.car_state(cs.v_ego, cs.left_blinker, cs.right_blinker, stamp);
            }
        }
        if let Some(bytes) = map_sub.receive(Duration::ZERO)? {
            if let Some(stamp) = ccnc_vision_msg::event_time(&bytes).filter(|stamp| *stamp <= now) {
                if let Some(front_on) = ccnc_vision_msg::map_front_vision_on(&bytes) {
                    gate.front_vision(front_on, stamp);
                }
                if let Some(ask) = ccnc_vision_msg::map_front_kind(&bytes) {
                    gate.front_kind(ask, stamp);
                }
            }
        }
        for _ in 0..64 {
            let Some(bytes) = calibration.receive(Duration::ZERO)? else {
                break;
            };
            let Some(message) = ccnc_vision_msg::live_calibration(&bytes) else {
                continue;
            };
            match calib.update(&message) {
                Ok(()) => rejected = None,
                Err(why) => {
                    if rejected != Some(why) {
                        eprintln!("ccnc_visiond: liveCalibration ignored ({why:?}), the earlier values stay");
                    }
                    rejected = Some(why);
                }
            }
        }
        if calibrated != calib.usable().is_some() {
            calibrated = !calibrated;
            eprintln!(
                "ccnc_visiond: liveCalibration {}",
                if calibrated {
                    "calibrated"
                } else {
                    "not calibrated, nothing is processed"
                }
            );
        }
        let latest = calib.usable().copied().unwrap_or(Calibration::UNKNOWN);
        for (answers, calibration) in classifier.iter().flat_map(classify::Classifier::answers) {
            if !answers.is_empty() {
                quiet.kinds(&mut publisher, answers, calibration)?;
            }
        }
        if classifier.as_ref().is_some_and(|c| !c.alive()) {
            eprintln!("ccnc_visiond: classifier=disabled (thread ended)");
            classifier = None;
        }
        let ready = detector.fixed() || calibrated;
        let phase = gate.phase(clock_ns(libc::CLOCK_MONOTONIC), ready);
        if phase == gate::Phase::Opened {
            // Discard frames from above the speed limit and try the wide stream before its first road turn.
            camera.discard(clock_ns(libc::CLOCK_BOOTTIME));
            wide_unavailable = false;
        }
        // Road camera answers are placed with liveCalibration: none without it.
        if let Some(pace) = front_pace.filter(|_| calibrated) {
            let now = clock_ns(libc::CLOCK_MONOTONIC);
            if gate.front_due(now, last_front, pace)
                && (phase == gate::Phase::Closed
                    || wide_unavailable
                    || !gate.wide_due(now, min_period_ns)
                    || gate.front_fits(now))
            {
                if let Some(frame) = road.poll() {
                    let size = (frame.layout.width, frame.layout.height);
                    if size != wcam::WIDE_SIZE {
                        last_front = Some(now);
                        gate.front_finished(0);
                        if road_wrong_size != Some(size) {
                            eprintln!(
                                "ccnc_visiond: road camera frame {}x{}, not {}x{}; not used",
                                size.0,
                                size.1,
                                wcam::WIDE_SIZE.0,
                                wcam::WIDE_SIZE.1
                            );
                        }
                        road_wrong_size = Some(size);
                        continue;
                    }
                    let started = Instant::now();
                    let found = detector.run_front(frame.layout, &frame.nv12);
                    last_front = Some(clock_ns(libc::CLOCK_MONOTONIC));
                    if found.is_ok() {
                        recheck_threads(&sched_cfg, &applied, &mut threads_rechecked);
                    }
                    match found {
                        Ok(found) => {
                            let (boot_now, mono_now) = (
                                clock_ns(libc::CLOCK_BOOTTIME),
                                clock_ns(libc::CLOCK_MONOTONIC),
                            );
                            let frame_mono =
                                frame_mono_time(frame.timestamp_sof, boot_now, mono_now);
                            let out = front_output(
                                classifier.as_mut(),
                                found,
                                &frame,
                                frame_mono,
                                latest,
                                started,
                            );
                            send(&mut publisher, &out)?;
                            quiet.frame();
                        }
                        Err(err) => eprintln!(
                            "ccnc_visiond: road frame {} dropped: {err:#}",
                            frame.frame_id
                        ),
                    }
                    gate.front_finished(started.elapsed().as_nanos() as u64);
                    continue;
                }
            }
        }
        if phase == gate::Phase::Closed {
            camera.discard(clock_ns(libc::CLOCK_BOOTTIME));
            let status = if ready {
                Status::Resting
            } else {
                Status::NotCalibrated
            };
            quiet.report(&mut publisher, status, gate.next_target().view(), latest)?;
            sleep(IDLE);
            continue;
        }
        if let Some(took) = calib.usable().and_then(|c| detector.calibrate(c)) {
            // Frames that came while building are skipped: the camera gives only the latest one.
            eprintln!(
                "ccnc_visiond: side views built in {:.1} ms for rpyCalib {:?} wideFromDeviceEuler {:?}",
                took.as_secs_f64() * 1000.0,
                latest.rpy_calib,
                latest.wide_from_device_euler
            );
        }
        let wait_ns = gate.wide_wait_ns(clock_ns(libc::CLOCK_MONOTONIC), min_period_ns);
        if wait_ns > 0 {
            sleep_interruptible(Duration::from_nanos(wait_ns).min(Duration::from_millis(20)));
            continue;
        }
        let started = Instant::now();
        let Some(frame) = camera.poll() else {
            // Without a camera server, try again at the idle rate instead of the frame rate.
            if camera.connected() {
                sleep(FRAME_WAIT);
            } else {
                wide_unavailable = true;
                quiet.report(
                    &mut publisher,
                    Status::NoCamera,
                    gate.next_target().view(),
                    latest,
                )?;
                sleep(IDLE);
            }
            continue;
        };
        let size = (frame.layout.width, frame.layout.height);
        if size != wcam::WIDE_SIZE {
            if wrong_size != Some(size) {
                eprintln!("ccnc_visiond: wide camera frame {}x{}, the lens model is for {}x{}; frames are not processed", size.0, size.1, wcam::WIDE_SIZE.0, wcam::WIDE_SIZE.1);
            }
            wrong_size = Some(size);
            wide_unavailable = true;
            quiet.report(
                &mut publisher,
                Status::UnsupportedCamera,
                gate.next_target().view(),
                latest,
            )?;
            sleep(IDLE);
            continue;
        }
        wrong_size = None;
        wide_unavailable = false;
        let target = gate.take_target(clock_ns(libc::CLOCK_MONOTONIC));
        let found = match detector.run(frame.layout, &frame.nv12, target) {
            Ok(found) => {
                failures = 0;
                recheck_threads(&sched_cfg, &applied, &mut threads_rechecked);
                found
            }
            Err(err) => {
                failures += 1;
                if failures >= MAX_FAILURES {
                    return halt("inference", err, &mut publisher);
                }
                if failures == 1 {
                    eprintln!(
                        "ccnc_visiond: frame {} dropped, inference failed: {err:#}",
                        frame.frame_id
                    );
                }
                continue;
            }
        };
        // The view's angles are the ones it was built with. The height is not part of the view: the latest one.
        let calibration = if detector.fixed() {
            found.calibration
        } else {
            Calibration {
                height: latest.height,
                ..found.calibration
            }
        };
        let (boot_now, mono_now) = (
            clock_ns(libc::CLOCK_BOOTTIME),
            clock_ns(libc::CLOCK_MONOTONIC),
        );
        let frame_mono = frame_mono_time(frame.timestamp_sof, boot_now, mono_now);
        if let Some(classifier) = classifier
            .as_mut()
            .filter(|_| classify::SIDE_KINDS && target != gate::Target::Raw && !found.night)
        {
            let picked = classify::pick(&found.boxes, |_| false);
            classifier.submit(classify::Job::new(
                frame_mono,
                target.view(),
                calibration,
                &found.image,
                &picked,
            ));
        }
        let out = VisionOut {
            status: Status::Frame,
            frame_id: frame.frame_id,
            timestamp_sof: frame.timestamp_sof,
            frame_mono_time: frame_mono,
            view: target.view(),
            processing_ms: started.elapsed().as_secs_f32() * 1000.0,
            night_corrected: found.night,
            calibration,
            boxes: found
                .boxes
                .iter()
                .map(|b| VisionBox {
                    xyxy: b.b.map(|v| v as f32),
                    confidence: b.score,
                    class_id: b.cls as u8,
                    cut: false,
                })
                .collect(),
            kinds: Vec::new(),
        };
        send(&mut publisher, &out)?;
        quiet.frame();
        gate.wide_finished(
            target,
            clock_ns(libc::CLOCK_MONOTONIC),
            started.elapsed().as_nanos() as u64,
        );
    }
    Ok(())
}

fn front_output(
    classifier: Option<&mut classify::Classifier>,
    found: detect::FrontFound,
    frame: &vipc::Frame,
    frame_mono: u64,
    latest: Calibration,
    started: Instant,
) -> VisionOut {
    if let Some(classifier) = classifier {
        let dets: Vec<_> = found.boxes.iter().map(|(d, _)| *d).collect();
        let picked = classify::pick(&dets, |d| {
            found.boxes.iter().any(|(b, cut)| *cut && b.b == d.b)
        });
        classifier.submit(classify::Job::new(
            frame_mono,
            View::CropFront,
            latest,
            &found.image,
            &picked,
        ));
    }
    VisionOut {
        status: Status::Frame,
        frame_id: frame.frame_id,
        timestamp_sof: frame.timestamp_sof,
        frame_mono_time: frame_mono,
        view: View::CropFront,
        processing_ms: started.elapsed().as_secs_f32() * 1000.0,
        night_corrected: found.night,
        calibration: latest,
        boxes: found
            .boxes
            .iter()
            .map(|(b, cut)| VisionBox {
                xyxy: b.b.map(|v| v as f32),
                confidence: b.score,
                class_id: b.cls as u8,
                cut: *cut,
            })
            .collect(),
        kinds: Vec::new(),
    }
}

fn resolve_kind_dir() -> anyhow::Result<PathBuf> {
    if let Some(dir) = std::env::var_os("CCNC_VISIOND_KIND_DIR") {
        return Ok(dir.into());
    }
    Ok(std::env::current_exe()?.with_file_name("ccnc_visiond_models"))
}

fn run_warmup_cache() -> io::Result<()> {
    let sched_cfg = sched::Config::from_env();
    let _ = sched_cfg.apply_current();
    let assets = PathBuf::from(
        std::env::var("CCNC_VISIOND_ASSETS").unwrap_or_else(|_| "/data/ccnc_visiond".into()),
    );
    assets::verify_mnn(&assets).map_err(io::Error::other)?;
    let cache_dir = mnn::cache_dir();
    let backend = match std::env::var("CCNC_VISIOND_MNN_BACKEND").as_deref() {
        Ok("cpu") => mnn::Backend::Cpu,
        _ => mnn::Backend::OpenClFp16,
    };
    mnn::warmup_cache(
        &assets,
        &resolve_kind_dir().map_err(io::Error::other)?,
        &cache_dir,
        backend,
        sched_cfg.threads,
    )
    .map_err(|err| io::Error::other(format!("warmup-cache failed: {err:#}")))
}

fn run_check_cache() -> io::Result<()> {
    let assets = PathBuf::from(
        std::env::var("CCNC_VISIOND_ASSETS").unwrap_or_else(|_| "/data/ccnc_visiond".into()),
    );
    assets::verify_mnn(&assets).map_err(io::Error::other)?;
    let cache_dir = mnn::cache_dir();
    mnn::verify_all_caches_ready(
        &assets,
        &resolve_kind_dir().map_err(io::Error::other)?,
        &cache_dir,
    )
    .map_err(|err| io::Error::other(format!("check-cache failed: {err:#}")))
}

fn warmup_if_needed() -> anyhow::Result<()> {
    if openpilot_params::Params::for_runtime()?.get_bool("IsOnroad")? {
        return Ok(());
    }
    let result = if run_check_cache().is_ok() {
        String::from("ready")
    } else {
        match run_warmup_cache() {
            Ok(()) => String::from("warmed"),
            Err(error) => format!("warmup unavailable: {error}"),
        }
    };
    std::fs::write(format!("{}.warmup_done", state_path()), result)?;
    Ok(())
}

fn main() -> std::process::ExitCode {
    if std::env::args().any(|a| a == "--help") {
        println!(
            "Usage: openpilot-ccnc-visiond [--check-cache | --warmup-cache | --warmup-if-needed]"
        );
        return std::process::ExitCode::SUCCESS;
    }
    if std::env::args().any(|a| a == "--warmup-if-needed") {
        return match warmup_if_needed() {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("ccnc_visiond: {error:#}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    if std::env::args().any(|a| a == "--check-cache") {
        return match run_check_cache() {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("ccnc_visiond: {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    if std::env::args().any(|a| a == "--warmup-cache") {
        return match run_warmup_cache() {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("ccnc_visiond: {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    match run() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("ccnc_visiond: {err:#}");
            if std::path::Path::new("/TICI").is_file() {
                if let Err(error) = std::fs::write(
                    format!("{}.failed", state_path()),
                    b"vision worker failed\n",
                ) {
                    eprintln!("ccnc_visiond: failure marker: {error}");
                }
            }
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn road_frame_boxes_survive_a_disabled_classifier() {
        let found = detect::FrontFound {
            boxes: vec![(
                yolox::Det {
                    cls: 3,
                    b: [1., 2., 31., 48.],
                    score: 0.83,
                },
                false,
            )],
            image: pre::Img {
                w: 0,
                h: 0,
                data: vec![],
            },
            night: false,
        };
        let frame = vipc::Frame {
            frame_id: 42,
            timestamp_sof: 15,
            layout: nv12::Layout {
                width: 1344,
                height: 760,
                stride: 1344,
                uv_offset: 1344 * 760,
            },
            nv12: vec![],
        };
        let out = front_output(
            None,
            found,
            &frame,
            17,
            Calibration::UNKNOWN,
            Instant::now(),
        );
        assert_eq!(
            (out.status, out.view, out.frame_id),
            (Status::Frame, View::CropFront, 42)
        );
        assert_eq!(out.boxes.len(), 1);
        assert_eq!(out.boxes[0].class_id, 3);
        assert!(out.kinds.is_empty());
    }

    #[test]
    fn largest_message_fits_the_queue() {
        // One box per detector output row at most. msgq asserts 3 * (8-byte length + message, 8-byte aligned) <= queue.
        let boxes = vec![
            VisionBox {
                xyxy: [0.0; 4],
                confidence: 1.0,
                class_id: 79,
                cut: false
            };
            detect::MAX_BOXES
        ];
        let out = VisionOut {
            status: Status::Frame,
            frame_id: 1,
            timestamp_sof: 1,
            frame_mono_time: 1,
            view: ccnc_vision_msg::View::SideR,
            processing_ms: 1.0,
            night_corrected: true,
            calibration: ccnc_vision_msg::Calibration::UNKNOWN,
            boxes,
            kinds: Vec::new(),
        };
        let bytes = ccnc_vision_msg::encode(&out, 1).len();
        let queue = capacity(ccnc_vision_msg::SERVICE);
        assert!(
            3 * (8 + bytes.div_ceil(8) * 8) <= queue,
            "{bytes} bytes with {} boxes, queue {queue}",
            detect::MAX_BOXES
        );
        // Answers wait at most for one detection: a few jobs' worth.
        let kind = KindResult {
            frame_mono_time: 1,
            view: View::CropFront,
            xyxy: [0.0; 4],
            kind: 2,
            prob: 1.0,
        };
        let answers = VisionOut {
            status: Status::Kinds,
            boxes: Vec::new(),
            kinds: vec![kind; 16 * classify::MAX_CROPS],
            ..out
        };
        assert!(ccnc_vision_msg::encode(&answers, 1).len() < bytes);
    }

    #[test]
    fn frame_time_moves_to_the_monotonic_clock() {
        // A device that was suspended for an hour: CLOCK_BOOTTIME runs 3600 s ahead of CLOCK_MONOTONIC.
        let (mono_now, offset) = (50_000_000_000, 3_600_000_000_000);
        let boot_now = mono_now + offset;
        let sof = boot_now - 120_000_000;
        assert_eq!(
            frame_mono_time(sof, boot_now, mono_now),
            mono_now - 120_000_000
        );
        assert_eq!(frame_mono_time(sof, mono_now, mono_now), sof, "same clocks");
        assert_eq!(
            frame_mono_time(5, boot_now, mono_now),
            0,
            "never below zero"
        );
    }
}
