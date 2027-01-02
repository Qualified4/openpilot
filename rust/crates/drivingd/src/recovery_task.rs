//! A recovery candidate is prepared and destroyed off the camera/frame thread.
use crate::recovery_policy::{MAX_PUBLICATION_GAP, READY_SECONDS, TASK_SECONDS};
use std::{
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

pub struct Health {
    origin: Instant,
    published: AtomicU64,
    good: AtomicBool,
}
impl Default for Health {
    fn default() -> Self {
        Self {
            origin: Instant::now(),
            published: AtomicU64::new(0),
            good: AtomicBool::new(false),
        }
    }
}
impl Health {
    pub fn observe(&self, good: bool) {
        self.published.store(
            self.origin
                .elapsed()
                .as_nanos()
                .clamp(1, u128::from(u64::MAX)) as u64,
            Ordering::Release,
        );
        self.good.store(good, Ordering::Release);
    }
    fn healthy(&self) -> bool {
        self.good.load(Ordering::Acquire) && self.published_recently()
    }
    /// carrot's `EgpuRecovery.healthy()`: the internal model published within
    /// MAX_PUBLICATION_GAP, whatever that frame's work time was.
    pub fn published_recently(&self) -> bool {
        let published = self.published.load(Ordering::Acquire);
        published != 0
            && self
                .origin
                .elapsed()
                .as_nanos()
                .saturating_sub(u128::from(published))
                <= (MAX_PUBLICATION_GAP * 1e9) as u128
    }
}
pub trait Candidate: Send + 'static {
    fn alive(&mut self) -> bool;
}
impl Candidate for crate::usb_model::UsbModel {
    fn alive(&mut self) -> bool {
        self.client.alive()
    }
}
struct Shared<T> {
    candidate: Option<T>,
    ready_at: Option<Instant>,
    load_seconds: Option<f64>,
    error: Option<String>,
    claimed: bool,
}
pub struct Task<T: Candidate> {
    shared: Arc<Mutex<Shared<T>>>,
    pub cancelled: Arc<AtomicBool>,
    health: Arc<Health>,
    done: Arc<AtomicBool>,
    claimed: Arc<AtomicBool>,
    /// The first eGPU start of a drive: once loaded, the idle worker is kept
    /// until the vehicle allows the handover, instead of expiring after
    /// READY_SECONDS and loading the whole model again.
    pub hold: bool,
}
impl<T: Candidate> Task<T> {
    pub fn start(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
    ) -> Self {
        Self::start_with_schedule(health, prepare, retry_scheduling, false)
    }
    pub fn start_held(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
    ) -> Self {
        Self::start_with_schedule(health, prepare, startup_scheduling, true)
    }
    pub fn start_with_schedule(
        health: Arc<Health>,
        prepare: impl FnOnce(Arc<AtomicBool>) -> Result<T, String> + Send + 'static,
        schedule: impl FnOnce() -> std::io::Result<()> + Send + 'static,
        hold: bool,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared {
            candidate: None,
            ready_at: None,
            load_seconds: None,
            error: None,
            claimed: false,
        }));
        let cancelled = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicBool::new(false));
        let worker_shared = Arc::clone(&shared);
        let worker_cancel = Arc::clone(&cancelled);
        let worker_done = Arc::clone(&done);
        let watch_health = Arc::clone(&health);
        let launched = thread::Builder::new()
            .name("egpu-recovery".into())
            .spawn(move || {
                let started = Instant::now();
                if let Err(error) = schedule() {
                    worker_shared.lock().unwrap().error = Some(error.to_string());
                    worker_done.store(true, Ordering::Release);
                    return;
                }
                let watch_shared = Arc::clone(&worker_shared);
                let watch_cancel = Arc::clone(&worker_cancel);
                let watch_done = Arc::clone(&worker_done);
                let watching = thread::Builder::new()
                    .name("egpu-recovery-health".into())
                    .spawn(move || {
                        while !watch_done.load(Ordering::Acquire) {
                            {
                                let mut state = watch_shared.lock().unwrap();
                                if state.claimed {
                                    return;
                                }
                                // The drive's first eGPU start (hold) is judged
                                // only by its own load, as carrot loads it before
                                // the internal model runs. Only a recovery retry
                                // yields to a late internal model.
                                let error = if !hold && !watch_health.healthy() {
                                    Some("internal model publication delayed")
                                } else if started.elapsed().as_secs_f64() >= TASK_SECONDS
                                    && state.ready_at.is_none()
                                {
                                    Some("eGPU recovery task timed out")
                                } else if !hold
                                    && state.ready_at.is_some_and(|ready| {
                                        ready.elapsed().as_secs_f64() >= READY_SECONDS
                                    })
                                {
                                    Some("eGPU ready wait expired")
                                } else {
                                    None
                                };
                                if let Some(error) = error {
                                    state.error = Some(error.into());
                                    watch_cancel.store(true, Ordering::Release);
                                    return;
                                }
                            }
                            thread::sleep(Duration::from_millis(20));
                        }
                    });
                if let Err(error) = watching {
                    worker_shared.lock().unwrap().error = Some(error.to_string());
                    worker_cancel.store(true, Ordering::Release);
                    worker_done.store(true, Ordering::Release);
                    return;
                }
                let prepared = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    prepare(Arc::clone(&worker_cancel))
                }))
                .unwrap_or_else(|_| Err("eGPU recovery preparation panicked".into()));
                match prepared {
                    Ok(candidate) => {
                        if worker_cancel.load(Ordering::Acquire) {
                            drop(candidate);
                        } else {
                            let mut state = worker_shared.lock().unwrap();
                            state.candidate = Some(candidate);
                            state.ready_at = Some(Instant::now());
                            state.load_seconds = Some(started.elapsed().as_secs_f64());
                        }
                    }
                    Err(error) => {
                        let mut state = worker_shared.lock().unwrap();
                        if state.error.is_none() {
                            state.error = Some(error);
                        }
                        worker_cancel.store(true, Ordering::Release);
                    }
                }
                loop {
                    let cleanup = {
                        let mut state = worker_shared.lock().unwrap();
                        if state.claimed {
                            break;
                        }
                        let dead = !worker_cancel.load(Ordering::Acquire)
                            && state
                                .candidate
                                .as_mut()
                                .is_some_and(|candidate| !candidate.alive());
                        if dead {
                            state.error = Some("eGPU prepared worker exited".into());
                            worker_cancel.store(true, Ordering::Release);
                        }
                        if worker_cancel.load(Ordering::Acquire) {
                            Some(state.candidate.take())
                        } else {
                            None
                        }
                    };
                    if let Some(candidate) = cleanup {
                        drop(candidate);
                        break;
                    }
                    thread::sleep(Duration::from_millis(20));
                }
                worker_done.store(true, Ordering::Release);
            });
        if let Err(error) = launched {
            shared.lock().unwrap().error = Some(error.to_string());
            cancelled.store(true, Ordering::Release);
            done.store(true, Ordering::Release);
        }
        Self {
            shared,
            cancelled,
            health,
            done,
            claimed: Arc::new(AtomicBool::new(false)),
            hold,
        }
    }
    /// A busy worker never stalls the frame thread. The caller also applies the
    /// fresh source vehicle-state join gate immediately before taking ownership.
    pub fn claim(&self) -> Option<T> {
        let mut state = self.shared.try_lock().ok()?;
        if self.cancelled.load(Ordering::Acquire)
            || !self.health.published_recently()
            || state
                .ready_at
                .is_none_or(|ready| !self.hold && ready.elapsed().as_secs_f64() >= READY_SECONDS)
        {
            return None;
        }
        // The last look may be 20 ms old: another eGPU may be there by now.
        let model = state.candidate.take_if(Candidate::alive)?;
        state.claimed = true;
        self.claimed.store(true, Ordering::Release);
        Some(model)
    }
    pub fn ready(&self) -> bool {
        !self.cancelled.load(Ordering::Acquire)
            && self
                .shared
                .try_lock()
                .is_ok_and(|state| state.candidate.is_some() && state.ready_at.is_some())
    }
    /// Seconds from the task's start until its candidate was loaded and probed.
    pub fn load_seconds(&self) -> Option<f64> {
        self.shared.try_lock().ok()?.load_seconds
    }
    pub fn finished(&self) -> bool {
        self.done.load(Ordering::Acquire)
    }
    pub fn error(&self) -> Option<String> {
        self.shared.try_lock().ok()?.error.clone()
    }
}
impl<T: Candidate> Drop for Task<T> {
    fn drop(&mut self) {
        if !self.claimed.load(Ordering::Acquire) {
            self.cancelled.store(true, Ordering::Release);
        }
    }
}
/// modeld's live frame scheduling (carrot's `config_realtime_process(7, 54)`).
pub const LIVE_PRIORITY: i32 = 54;
pub const LIVE_CORE: usize = 7;

/// Promote every worker thread and descendant only after a safe handover.
/// FIFO uses RLIMIT_RTPRIO and does not require changing nice.
pub fn live_worker_scheduling(pid: u32) -> std::io::Result<()> {
    schedule_worker(pid, LIVE_CORE)
}

fn schedule_worker(pid: u32, core: usize) -> std::io::Result<()> {
    let proc = std::path::Path::new("/proc");
    for tid in worker_threads(&proc.join(pid.to_string()).join("task"))? {
        schedule_thread(tid, core)?;
    }
    for child in descendants(proc, pid)? {
        // A child may exit between the scan and the change; that is not a failure.
        let Ok(threads) = worker_threads(&proc.join(child.to_string()).join("task")) else {
            continue;
        };
        for tid in threads {
            match schedule_thread(tid, core) {
                Err(error) if error.raw_os_error() == Some(libc::ESRCH) => {}
                other => other?,
            }
        }
    }
    Ok(())
}

/// Every process below `root`, from the parent field of `<proc>/<pid>/stat`.
fn descendants(proc: &std::path::Path, root: u32) -> std::io::Result<Vec<u32>> {
    let mut parent_of = Vec::new();
    for entry in std::fs::read_dir(proc)? {
        let Some(pid) = entry?
            .file_name()
            .to_str()
            .and_then(|name| name.parse::<u32>().ok())
        else {
            continue;
        };
        let Ok(stat) = std::fs::read_to_string(proc.join(pid.to_string()).join("stat")) else {
            continue;
        };
        // The command may contain spaces and parentheses; fields resume after the last ") ".
        let parent = stat
            .rsplit_once(") ")
            .and_then(|(_, rest)| rest.split(' ').nth(1))
            .and_then(|field| field.parse::<u32>().ok());
        if let Some(parent) = parent {
            parent_of.push((pid, parent));
        }
    }
    let mut found = vec![root];
    let mut next = 0;
    while next < found.len() {
        let parent = found[next];
        found.extend(
            parent_of
                .iter()
                .filter(|(_, p)| *p == parent)
                .map(|(pid, _)| *pid),
        );
        next += 1;
    }
    found.remove(0);
    Ok(found)
}

fn worker_threads(tasks: &std::path::Path) -> std::io::Result<Vec<i32>> {
    let mut threads = Vec::new();
    for entry in std::fs::read_dir(tasks)? {
        if let Some(tid) = entry?
            .file_name()
            .to_str()
            .and_then(|name| name.parse().ok())
        {
            threads.push(tid);
        }
    }
    Ok(threads)
}

fn schedule_thread(tid: i32, core: usize) -> std::io::Result<()> {
    let mut cores = rustix::thread::CpuSet::new();
    cores.set(core);
    let thread = rustix::thread::Pid::from_raw(tid)
        .ok_or_else(|| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
    rustix::thread::sched_setaffinity(Some(thread), &cores).map_err(std::io::Error::from)?;
    // SAFETY: sched_param is all integers; it is read only during this call.
    let mut settings: libc::sched_param = unsafe { std::mem::zeroed() };
    settings.sched_priority = LIVE_PRIORITY;
    // SAFETY: as above; tid names one thread of the worker process.
    if unsafe { libc::sched_setscheduler(tid, libc::SCHED_FIFO, &settings) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

fn startup_scheduling() -> std::io::Result<()> {
    // Never lower nice before spawning: comma cannot undo it with RLIMIT_NICE=0.
    schedule_preparation(4..7)
}

fn retry_scheduling() -> std::io::Result<()> {
    background_scheduling()?;
    // Only retries yield CPU priority. FIFO promotion does not touch nice.
    // SAFETY: pid zero targets only the calling thread.
    if unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, 10) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

pub(crate) fn background_scheduling() -> std::io::Result<()> {
    // Discovery is the parent of the startup thread, so preserve nice here too.
    schedule_preparation(0..4)
}

fn schedule_preparation(range: std::ops::Range<usize>) -> std::io::Result<()> {
    // SAFETY: GNU/MUSL sched_param contains only C integers, integer timespecs,
    // and reserved storage; all-zero is valid for every field.
    let mut settings: libc::sched_param = unsafe { std::mem::zeroed() };
    settings.sched_priority = 0;
    // SAFETY: the current thread drops inherited realtime scheduling before
    // spawning inference. The parameter points to initialized storage.
    if unsafe { libc::sched_setscheduler(0, libc::SCHED_OTHER, &settings) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    let mut cores = rustix::thread::CpuSet::new();
    for core in range {
        cores.set(core);
    }
    rustix::thread::sched_setaffinity(None, &cores).map_err(std::io::Error::from)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{Candidate, Health, Task};
    use std::{
        sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        },
        thread,
        time::Duration,
    };

    #[test]
    fn startup_inherits_nice_and_excludes_live_core() {
        thread::spawn(|| {
            let available = rustix::thread::sched_getaffinity(None).unwrap();
            if !(4..7).any(|cpu| available.is_set(cpu)) {
                return;
            }
            let nice = || {
                std::fs::read_to_string("/proc/thread-self/stat")
                    .unwrap()
                    .rsplit_once(") ")
                    .unwrap()
                    .1
                    .split_whitespace()
                    .nth(16)
                    .unwrap()
                    .to_owned()
            };
            let before = nice();
            if (0..4).any(|cpu| available.is_set(cpu)) {
                super::background_scheduling().unwrap();
                assert_eq!(nice(), before, "discovery must not lower inherited nice");
            }
            super::startup_scheduling().unwrap();
            let mask = rustix::thread::sched_getaffinity(None).unwrap();
            for cpu in 0..rustix::thread::CpuSet::MAX_CPU {
                assert_eq!(
                    mask.is_set(cpu),
                    (4..7).contains(&cpu) && available.is_set(cpu)
                );
            }
            assert_eq!(nice(), before);
            // SAFETY: pid zero queries the calling thread.
            assert_eq!(unsafe { libc::sched_getscheduler(0) }, libc::SCHED_OTHER);
        })
        .join()
        .unwrap();
    }

    struct Worker(Arc<AtomicBool>);
    impl Candidate for Worker {
        fn alive(&mut self) -> bool {
            self.0.load(Ordering::Acquire)
        }
    }

    fn started(hold: bool) -> Task<Worker> {
        // Health::default() is not healthy: the internal model has published nothing.
        task(Arc::default(), Arc::new(AtomicBool::new(true)), hold)
    }

    fn task(health: Arc<Health>, alive: Arc<AtomicBool>, hold: bool) -> Task<Worker> {
        Task::start_with_schedule(health, |_| Ok(Worker(alive)), || Ok(()), hold)
    }

    #[test]
    fn a_worker_whose_egpu_was_just_replugged_is_not_handed_over() {
        for plugged in [true, false] {
            let (health, alive) = (Arc::new(Health::default()), Arc::new(AtomicBool::new(true)));
            health.observe(true);
            let task = task(Arc::clone(&health), Arc::clone(&alive), true);
            while !task.ready() {
                thread::sleep(Duration::from_millis(1));
            }
            // Between two looks of the preparer, 20 ms apart.
            alive.store(plugged, Ordering::Release);
            health.observe(true);
            assert_eq!(task.claim().is_some(), plugged);
        }
    }

    #[test]
    fn every_thread_of_the_worker_is_listed() {
        let tasks = tempfile::tempdir().unwrap();
        for name in ["4100", "4101", "4107", "not-a-thread"] {
            std::fs::create_dir(tasks.path().join(name)).unwrap();
        }
        let mut threads = super::worker_threads(tasks.path()).unwrap();
        threads.sort_unstable();
        assert_eq!(threads, [4100, 4101, 4107]);
    }

    #[test]
    fn processes_the_worker_started_are_found_below_it() {
        let proc = tempfile::tempdir().unwrap();
        for (pid, stat) in [
            ("4100", "4100 (python3) S 900 4100"),
            ("4120", "4120 (python3 -c) S 4100 4100"),
            ("4130", "4130 (a) b) (c) S 4120 4100"),
            ("4200", "4200 (other) S 900 4200"),
            ("self", "1 (x) S 0 1"),
        ] {
            std::fs::create_dir(proc.path().join(pid)).unwrap();
            std::fs::write(proc.path().join(pid).join("stat"), stat).unwrap();
        }
        std::fs::create_dir(proc.path().join("4140")).unwrap(); // exited: no stat
        let mut found = super::descendants(proc.path(), 4100).unwrap();
        found.sort_unstable();
        assert_eq!(found, [4120, 4130]);
    }

    #[test]
    fn a_live_worker_thread_runs_with_modeld_scheduling() {
        // Core 0 exists on every host; core 7 is checked on the device. An
        // unprivileged host may refuse SCHED_FIFO after the affinity is set.
        let mut child = std::process::Command::new("sleep")
            .arg("5")
            .spawn()
            .unwrap();
        let pid = child.id();
        let result = super::schedule_worker(pid, 0);
        let status = std::fs::read_to_string(format!("/proc/{pid}/status")).unwrap();
        let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap();
        child.kill().unwrap();
        child.wait().unwrap();
        match result {
            Ok(()) => {
                assert!(status.contains("Cpus_allowed_list:\t0\n"), "{status}");
                // stat fields after the command: 18 priority, 19 nice, 40 rt_priority, 41 policy.
                let fields: Vec<&str> = stat.rsplit_once(") ").unwrap().1.split(' ').collect();
                assert_eq!(fields[16], "0", "nice");
                assert_eq!(fields[37], super::LIVE_PRIORITY.to_string(), "rt_priority");
                assert_eq!(fields[38], libc::SCHED_FIFO.to_string(), "policy");
            }
            Err(error) => {
                assert_eq!(error.kind(), std::io::ErrorKind::PermissionDenied);
                assert!(status.contains("Cpus_allowed_list:\t0\n"), "{status}");
            }
        }
    }

    #[test]
    fn a_worker_loaded_at_nice_10_still_reaches_realtime_scheduling() {
        // A retry inherits the background task's nice 10; raising it back
        // needs RLIMIT_NICE, which must not block the SCHED_FIFO promotion.
        let mut child = std::process::Command::new("nice")
            .args(["-n", "10", "sleep", "5"])
            .spawn()
            .unwrap();
        let pid = child.id();
        std::thread::sleep(std::time::Duration::from_millis(100));
        let rtprio = {
            let mut limit = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            // SAFETY: getrlimit writes only the provided rlimit.
            unsafe { libc::getrlimit(libc::RLIMIT_RTPRIO, &mut limit) };
            limit.rlim_cur
        };
        // SAFETY: geteuid has no preconditions.
        let privileged = unsafe { libc::geteuid() } == 0;
        let result = super::schedule_worker(pid, 0);
        let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap();
        child.kill().unwrap();
        child.wait().unwrap();
        let fields: Vec<&str> = stat.rsplit_once(") ").unwrap().1.split(' ').collect();
        if privileged || rtprio >= super::LIVE_PRIORITY as libc::rlim_t {
            result.unwrap();
            assert_eq!(fields[37], super::LIVE_PRIORITY.to_string(), "rt_priority");
            assert_eq!(fields[38], libc::SCHED_FIFO.to_string(), "policy");
        } else {
            assert_eq!(
                result.unwrap_err().kind(),
                std::io::ErrorKind::PermissionDenied
            );
        }
    }

    #[test]
    fn a_worker_dying_before_handover_is_reported_once_as_exited() {
        struct Dead;
        impl Candidate for Dead {
            fn alive(&mut self) -> bool {
                false
            }
        }
        let task =
            Task::start_with_schedule(Arc::new(Health::default()), |_| Ok(Dead), || Ok(()), true);
        thread::sleep(Duration::from_millis(300));
        assert!(task.finished());
        assert_eq!(task.error().as_deref(), Some("eGPU prepared worker exited"));
    }

    #[test]
    fn a_held_startup_worker_survives_while_it_waits_for_handover() {
        let held = started(true);
        let retry = started(false);
        thread::sleep(Duration::from_millis(300));
        assert!(held.ready(), "held worker must stay loaded");
        assert!(!held.finished());
        assert!(
            !retry.ready(),
            "a recovery retry still yields to the internal model"
        );
        assert!(retry.finished());
        // Handover itself still requires a healthy internal model.
        assert!(held.claim().is_none());
    }

    #[test]
    fn a_first_start_still_loading_ignores_a_late_internal_model() {
        // The internal model publishes, but every frame is late (bad).
        let health = Arc::new(Health::default());
        let feed = Arc::clone(&health);
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let feeding = Arc::clone(&stop);
        let feeder = thread::spawn(move || {
            while !feeding.load(std::sync::atomic::Ordering::Relaxed) {
                feed.observe(false);
                thread::sleep(Duration::from_millis(20));
            }
        });
        let slow = |_| {
            thread::sleep(Duration::from_millis(400));
            Ok(Worker(Arc::new(AtomicBool::new(true))))
        };
        let held = Task::start_with_schedule(Arc::clone(&health), slow, || Ok(()), true);
        let retry = Task::start_with_schedule(Arc::clone(&health), slow, || Ok(()), false);
        thread::sleep(Duration::from_millis(700));
        assert!(held.ready(), "first start must finish its load");
        assert!(held.load_seconds().is_some_and(|seconds| seconds >= 0.4));
        assert!(retry.finished());
        assert_eq!(
            retry.error().as_deref(),
            Some("internal model publication delayed")
        );
        // As carrot's take(): the internal model published within 100 ms.
        assert!(held.claim().is_some());
        stop.store(true, std::sync::atomic::Ordering::Relaxed);
        feeder.join().unwrap();
    }
}
