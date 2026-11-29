//! Small Linux scheduler/signal boundary. No hardware ownership lives here.
use std::io;
pub struct SignalMask(libc::sigset_t, std::marker::PhantomData<std::rc::Rc<()>>);
impl SignalMask {
    pub fn block_all() -> io::Result<Self> {
        // SAFETY: FFI layout and initialization: Linux sigset_t is an integer bitset;
        // both writable values are owned on this stack and borrowed only for each call.
        let mut set: libc::sigset_t = unsafe { std::mem::zeroed() };
        // SAFETY: same sigset_t bitset invariant; pthread_sigmask initializes old on success.
        let mut old: libc::sigset_t = unsafe { std::mem::zeroed() };
        // SAFETY: sigfillset receives a valid exclusive sigset_t pointer for the duration of the call.
        if unsafe { libc::sigfillset(&mut set) } != 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: initialized set and exclusive old are distinct valid stack allocations.
        let result = unsafe { libc::pthread_sigmask(libc::SIG_BLOCK, &set, &mut old) };
        if result != 0 {
            return Err(io::Error::from_raw_os_error(result));
        }
        Ok(Self(old, std::marker::PhantomData))
    }
}
impl Drop for SignalMask {
    fn drop(&mut self) {
        // SAFETY: self.0 was returned by pthread_sigmask and remains initialized;
        // the optional oldset is null because no returned mask is requested.
        let result =
            unsafe { libc::pthread_sigmask(libc::SIG_SETMASK, &self.0, std::ptr::null_mut()) };
        if result != 0 {
            eprintln!(
                "jetlink signal-mask restore: {}",
                io::Error::from_raw_os_error(result)
            );
        }
    }
}
pub fn scheduler(priority: Option<i32>) -> io::Result<()> {
    // SAFETY: libc sched_param contains integer/time fields; zero initializes all
    // Linux GNU/musl fields. The kernel only reads it during sched_setscheduler.
    let mut parameter: libc::sched_param = unsafe { std::mem::zeroed() };
    parameter.sched_priority = priority.unwrap_or(0);
    // SAFETY: initialized parameter is borrowed during this call; pid 0 selects this thread.
    if unsafe {
        libc::sched_setscheduler(
            0,
            if priority.is_some() {
                libc::SCHED_FIFO
            } else {
                libc::SCHED_OTHER
            },
            &parameter,
        )
    } != 0
    {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}
/// carrot daemon.py: the serving loop, the USB reader and the normal-priority
/// watchdog all run on cores 0-3, off modeld/DM's core 7.
pub fn background() {
    if let Err(error) = scheduler(None) {
        eprintln!("jetlink background scheduler: {error}");
    }
    if let Err(error) = small_cores(None) {
        eprintln!("jetlink worker affinity: {error}");
    }
}
/// carrot's daemon.py `update_affinity`: while onroad the daemon's serving
/// thread is realtime at the lowest priority, so a request from modeld or a
/// reply from the peer is not left waiting behind ordinary processes; offroad
/// it is an ordinary thread again. At the same point every thread of the
/// daemon is confined to cores 0-3.
#[derive(Default)]
pub struct OnroadScheduling {
    applied: Option<bool>,
    checked: Option<std::time::Instant>,
}
impl OnroadScheduling {
    /// Re-evaluated at most once a second; `onroad` is only called then.
    pub fn update(&mut self, onroad: impl FnOnce() -> bool) {
        let now = std::time::Instant::now();
        if self
            .checked
            .is_some_and(|checked| now.duration_since(checked).as_secs() < 1)
        {
            return;
        }
        self.checked = Some(now);
        if !std::path::Path::new("/TICI").is_file() {
            return;
        }
        let onroad = onroad()
            && std::fs::read_to_string("/sys/devices/system/cpu/cpu7/online")
                .is_ok_and(|online| online.trim() == "1");
        if self.applied == Some(onroad) {
            return;
        }
        match scheduler(onroad.then_some(1)) {
            Ok(()) => self.applied = Some(onroad),
            Err(error) => eprintln!("jetlink daemon scheduling: {error}"),
        }
        if let Err(error) = every_thread_on_small_cores() {
            eprintln!("jetlink daemon affinity: {error}");
        }
    }
}

/// modeld's scheduling (`config_realtime_process(7, 54)`).
const FRAME_PRIORITY: i32 = 54;
const FRAME_CORE: usize = 7;

/// Scheduling for the thread that carries one frame to the daemon and back.
/// carrot's modeld does this exchange on its own realtime thread; here a
/// separate thread does it while the frame thread waits, so it gets the same
/// core and priority. It is created before modeld schedules its frame thread,
/// so both are set here.
pub fn frame_worker() {
    // Only the device grants realtime scheduling and has core 7; elsewhere keep the default.
    if std::path::Path::new("/TICI").is_file() {
        let mut core = rustix::thread::CpuSet::new();
        core.set(FRAME_CORE);
        if let Err(error) = rustix::thread::sched_setaffinity(None, &core) {
            eprintln!("jetlink worker affinity: {error}");
        }
        if let Err(error) = scheduler(Some(FRAME_PRIORITY)) {
            eprintln!("jetlink worker priority: {error}");
        }
    }
}
/// carrot: `os.sched_setaffinity(..., set(range(min(4, os.cpu_count()))))`.
fn small_cores(thread: Option<rustix::thread::Pid>) -> io::Result<()> {
    let mut cores = rustix::thread::CpuSet::new();
    let count = std::thread::available_parallelism().map_or(1, |n| n.get());
    for cpu in 0..count.min(4) {
        cores.set(cpu);
    }
    rustix::thread::sched_setaffinity(thread, &cores).map_err(io::Error::from)
}
fn every_thread_on_small_cores() -> io::Result<()> {
    for entry in std::fs::read_dir("/proc/self/task")? {
        let Some(thread) = entry?
            .file_name()
            .to_str()
            .and_then(|name| name.parse().ok())
            .and_then(rustix::thread::Pid::from_raw)
        else {
            continue;
        };
        match small_cores(Some(thread)) {
            // A thread may exit between the listing and the call.
            Err(error) if error.raw_os_error() == Some(libc::ESRCH) => {}
            other => other?,
        }
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    #[test]
    fn signal_mask_restores_and_background_scheduler_runs_on_its_thread() {
        // Given a dedicated native thread, when masking and restoring signals and
        // selecting SCHED_OTHER, then every real syscall succeeds without altering the test runner.
        std::thread::spawn(|| {
            let mask = super::SignalMask::block_all().unwrap();
            drop(mask);
            super::scheduler(None).unwrap();
            // carrot's placement: the daemon's threads stay on cores 0-3.
            super::small_cores(None).unwrap();
            let allowed = rustix::thread::sched_getaffinity(None).unwrap();
            assert!((4..1024).all(|cpu| !allowed.is_set(cpu)));
            assert!((0..4).any(|cpu| allowed.is_set(cpu)));
        })
        .join()
        .unwrap();
    }
}
