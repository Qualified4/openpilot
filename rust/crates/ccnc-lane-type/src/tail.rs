//! Switches for the inference tail (p95 / p99).
//! Defaults: core 4 + seq (single-threaded on big core 4 at SCHED_OTHER nice 10, so FIFO 50-51
//! control daemons always preempt immediately), state reuse on, mallopt off. When
//! `ClusterHud=1` (`carrot_cluster` external HUD uses core 4) or `CcncClusterDisplay=1`,
//! automatically falls back to little cores 0-2 + worker unless `STRIPNET_CPUS` or
//! `STRIPNET_SIDES` explicitly overrides it. Runtime transitions in `ClusterHud` /
//! `CcncClusterDisplay` are detected periodically via `PlacementWatcher` when no env override
//! is active.
//!
//! * `STRIPNET_MALLOPT=0|1` — glibc mallopt as strip_extractor.tune_allocator (mmap threshold 64 MB, trim threshold
//!   256 MB, top pad 16 MB), so tract's per-op buffers stay on the heap instead of being returned and faulted in again.
//! * `STRIPNET_SIDES=spawn|worker|seq` — how the second side runs: a new scoped thread per phase (spawn), one resident
//!   worker thread fed through a channel (worker), or both sides one after the other on the caller (seq).
//! * `STRIPNET_TRACT_STATE=0|1` — keep one tract SimpleState per side instead of a new one per run (`model`).
//! * `STRIPNET_CPUS=4` — the daemon's CPU affinity, a list such as `4`, `0-2`, `1-2` or `0,2,5-6` (CPUs 0-63).

use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::OnceLock;
use std::time::Instant;

fn flag(name: &str, default: bool) -> bool {
    std::env::var(name).ok().map_or(default, |v| v == "1")
}

pub fn mallopt_enabled() -> bool {
    static V: OnceLock<bool> = OnceLock::new();
    *V.get_or_init(|| flag("STRIPNET_MALLOPT", false))
}

pub fn tract_state_reuse() -> bool {
    static V: OnceLock<bool> = OnceLock::new();
    *V.get_or_init(|| flag("STRIPNET_TRACT_STATE", true))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sides {
    Spawn,
    Worker,
    Seq,
}

impl Sides {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Spawn => "spawn",
            Self::Worker => "worker",
            Self::Seq => "seq",
        }
    }
}

/// Default CPU affinity mask: big core 4 (SCHED_OTHER nice 10, preemptible by FIFO 50-51).
pub const DEFAULT_CPUS: u64 = 1 << 4;

/// Default absolute nice value under `SCHED_OTHER`.
pub const DEFAULT_NICE: i32 = 10;

/// Safe little-core fallback mask (CPU 0-2) used when `ClusterHud=1` (`carrot_cluster` external
/// HUD shares core 4) or `CcncClusterDisplay=1`. 2026-11-21 device bench: 0-3 had the longest
/// p99 due to pandad on core 3.
pub const FALLBACK_LITTLE_CPUS: u64 = 0b0111;

/// Low-cost runtime polling period (1 Hz) for dynamic `ClusterHud` / `CcncClusterDisplay` changes.
pub const PLACEMENT_CHECK_INTERVAL_NS: i64 = 1_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlacementReason {
    DefaultCore4Seq,
    ClusterHudFallback,
    ClusterDisplayFallback,
    ClusterHudAndDisplayFallback,
    EnvOverride,
}

impl PlacementReason {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::DefaultCore4Seq => "default core 4 seq",
            Self::ClusterHudFallback => "cluster_hud fallback 0-2",
            Self::ClusterDisplayFallback => "cluster_display fallback 0-2",
            Self::ClusterHudAndDisplayFallback => "cluster_hud+cluster_display fallback 0-2",
            Self::EnvOverride => "env override",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placement {
    pub cpu_mask: u64,
    pub sides: Sides,
    pub reason: PlacementReason,
}

/// A CPU list (`0-3`, `1-2`, `4`, `0,2,5-6`) as a mask; None when empty, malformed or above CPU 63.
pub fn parse_cpus(spec: &str) -> Option<u64> {
    let mut mask = 0u64;
    for part in spec.split(',') {
        let (lo, hi) = match part.trim().split_once('-') {
            Some((a, b)) => (a.trim().parse::<u32>().ok()?, b.trim().parse::<u32>().ok()?),
            None => {
                let c = part.trim().parse::<u32>().ok()?;
                (c, c)
            }
        };
        if lo > hi || hi > 63 {
            return None;
        }
        for c in lo..=hi {
            mask |= 1 << c;
        }
    }
    (mask != 0).then_some(mask)
}

fn parse_sides(spec: &str) -> Option<Sides> {
    match spec {
        "spawn" => Some(Sides::Spawn),
        "worker" => Some(Sides::Worker),
        "seq" => Some(Sides::Seq),
        _ => None,
    }
}

fn params_file(key: &str) -> PathBuf {
    let prefix = std::env::var("OPENPILOT_PREFIX").ok();
    let root = match std::env::var_os("PARAMS_ROOT") {
        Some(path) => PathBuf::from(path),
        None if Path::new("/TICI").is_file() => PathBuf::from("/data/params"),
        None => {
            let mut path = std::env::var_os("HOME").unwrap_or_default();
            path.push("/.comma");
            if let Some(p) = prefix.as_deref() {
                path.push(p);
            }
            path.push("/params");
            PathBuf::from(path)
        }
    };
    root.join(prefix.as_deref().unwrap_or("d")).join(key)
}

pub fn param_is_one_at(path: &Path) -> bool {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|raw| raw.trim().parse::<i64>().ok())
        .is_some_and(|v| v == 1)
}

pub fn cluster_hud_enabled_at(path: &Path) -> bool {
    param_is_one_at(path)
}

pub fn cluster_hud_enabled() -> bool {
    cluster_hud_enabled_at(&params_file("ClusterHud"))
}

pub fn cluster_display_enabled_at(path: &Path) -> bool {
    param_is_one_at(path)
}

pub fn cluster_display_enabled() -> bool {
    cluster_display_enabled_at(&params_file("CcncClusterDisplay"))
}

fn resolve_placement_parsed(
    cpus_override: Option<u64>,
    sides_override: Option<Sides>,
    cluster_hud: bool,
    cluster_display: bool,
) -> Placement {
    let (base_cpus, base_sides, base_reason) = match (cluster_hud, cluster_display) {
        (true, true) => (
            FALLBACK_LITTLE_CPUS,
            Sides::Worker,
            PlacementReason::ClusterHudAndDisplayFallback,
        ),
        (true, false) => (
            FALLBACK_LITTLE_CPUS,
            Sides::Worker,
            PlacementReason::ClusterHudFallback,
        ),
        (false, true) => (
            FALLBACK_LITTLE_CPUS,
            Sides::Worker,
            PlacementReason::ClusterDisplayFallback,
        ),
        (false, false) => (DEFAULT_CPUS, Sides::Seq, PlacementReason::DefaultCore4Seq),
    };
    let overridden = cpus_override.is_some() || sides_override.is_some();
    Placement {
        cpu_mask: cpus_override.unwrap_or(base_cpus),
        sides: sides_override.unwrap_or(base_sides),
        reason: if overridden {
            PlacementReason::EnvOverride
        } else {
            base_reason
        },
    }
}

/// Resolves the final CPU affinity mask and side execution mode:
/// - Base policy: core 4 + `seq` by default, or `0-2` + `worker` when `ClusterHud=1` or
///   `CcncClusterDisplay=1`.
/// - Explicit `STRIPNET_CPUS` / `STRIPNET_SIDES` env vars always take highest priority for
///   instant A/B testing and rollback.
pub fn resolve_placement(
    cpus_env: Option<&str>,
    sides_env: Option<&str>,
    cluster_hud: bool,
    cluster_display: bool,
) -> Placement {
    let fallback = cluster_hud || cluster_display;
    let base_cpus = if fallback {
        FALLBACK_LITTLE_CPUS
    } else {
        DEFAULT_CPUS
    };
    let base_sides = if fallback { Sides::Worker } else { Sides::Seq };
    let cpus_override = cpus_env.and_then(|v| match parse_cpus(v) {
        Some(mask) => Some(mask),
        None => {
            eprintln!("STRIPNET_CPUS={v:?} invalid: {base_cpus:#x}");
            None
        }
    });
    let sides_override = sides_env.and_then(|v| match parse_sides(v) {
        Some(mode) => Some(mode),
        None => {
            eprintln!("STRIPNET_SIDES={v:?} unknown: {}", base_sides.as_str());
            None
        }
    });
    resolve_placement_parsed(cpus_override, sides_override, cluster_hud, cluster_display)
}

/// Low-cost runtime placement watcher that monitors `ClusterHud` and `CcncClusterDisplay`
/// periodically and triggers transitions whenever placement changes (unless overridden via env).
pub struct PlacementWatcher {
    cpus_override: Option<u64>,
    sides_override: Option<Sides>,
    cluster_hud_path: PathBuf,
    cluster_display_path: PathBuf,
    current: Placement,
    dirty: bool,
    last_check_ns: i64,
    check_interval_ns: i64,
}

impl PlacementWatcher {
    pub fn new(
        cpus_env: Option<&str>,
        sides_env: Option<&str>,
        cluster_hud_path: PathBuf,
        cluster_display_path: PathBuf,
        now_ns: i64,
        check_interval_ns: i64,
    ) -> Self {
        let cluster_hud = cluster_hud_enabled_at(&cluster_hud_path);
        let cluster_display = cluster_display_enabled_at(&cluster_display_path);
        let fallback = cluster_hud || cluster_display;
        let base_cpus = if fallback {
            FALLBACK_LITTLE_CPUS
        } else {
            DEFAULT_CPUS
        };
        let base_sides = if fallback { Sides::Worker } else { Sides::Seq };
        let cpus_override = cpus_env.and_then(|v| match parse_cpus(v) {
            Some(mask) => Some(mask),
            None => {
                eprintln!("STRIPNET_CPUS={v:?} invalid: {base_cpus:#x}");
                None
            }
        });
        let sides_override = sides_env.and_then(|v| match parse_sides(v) {
            Some(mode) => Some(mode),
            None => {
                eprintln!("STRIPNET_SIDES={v:?} unknown: {}", base_sides.as_str());
                None
            }
        });
        let current =
            resolve_placement_parsed(cpus_override, sides_override, cluster_hud, cluster_display);
        Self {
            cpus_override,
            sides_override,
            cluster_hud_path,
            cluster_display_path,
            current,
            dirty: false,
            last_check_ns: now_ns,
            check_interval_ns: check_interval_ns.max(1),
        }
    }

    pub fn for_runtime(now_ns: i64) -> Self {
        let cpus_env = std::env::var("STRIPNET_CPUS").ok();
        let sides_env = std::env::var("STRIPNET_SIDES").ok();
        Self::new(
            cpus_env.as_deref(),
            sides_env.as_deref(),
            params_file("ClusterHud"),
            params_file("CcncClusterDisplay"),
            now_ns,
            PLACEMENT_CHECK_INTERVAL_NS,
        )
    }

    pub fn current(&self) -> Placement {
        self.current
    }

    pub fn is_env_overridden(&self) -> bool {
        self.cpus_override.is_some() || self.sides_override.is_some()
    }

    #[cfg(test)]
    pub fn is_dirty(&self) -> bool {
        self.dirty
    }

    /// Re-reads `ClusterHud` and `CcncClusterDisplay` at most once per `check_interval_ns`.
    /// Returns `Some(next)` whenever `next` differs from the last committed placement OR the
    /// thread's kernel affinity is marked unverified (`dirty`), WITHOUT mutating `self.current`
    /// until the caller verifies kernel affinity application and calls `commit(next)`.
    /// Never modifies placement when any valid env override (`STRIPNET_CPUS`/`STRIPNET_SIDES`)
    /// is active.
    pub fn poll(&mut self, now_ns: i64) -> Option<Placement> {
        if self.is_env_overridden() {
            return None;
        }
        if now_ns >= self.last_check_ns && now_ns - self.last_check_ns < self.check_interval_ns {
            return None;
        }
        self.last_check_ns = now_ns;
        let cluster_hud = cluster_hud_enabled_at(&self.cluster_hud_path);
        let cluster_display = cluster_display_enabled_at(&self.cluster_display_path);
        let next = resolve_placement_parsed(None, None, cluster_hud, cluster_display);
        if self.dirty
            || next.cpu_mask != self.current.cpu_mask
            || next.sides != self.current.sides
        {
            Some(next)
        } else {
            self.current.reason = next.reason;
            None
        }
    }

    /// Marks the actual kernel affinity as unverified/diverged (e.g. after a partial mask apply
    /// or refusal), ensuring the next `poll()` reconciles even if params revert to `current`.
    pub fn mark_unverified(&mut self) {
        self.dirty = true;
    }

    /// Commits a placement transition after kernel scheduling/affinity application succeeded.
    pub fn commit(&mut self, applied: Placement) {
        self.current = applied;
        self.dirty = false;
    }

    /// Records that the initial target placement could not be verified by the kernel so the
    /// next `poll()` interval retries applying it.
    pub fn mark_unapplied(&mut self, observed_mask: Option<u64>, active_sides: Sides) {
        self.current.cpu_mask = observed_mask.unwrap_or(0);
        self.current.sides = active_sides;
        self.dirty = true;
    }
}

pub fn placement() -> Placement {
    static V: OnceLock<Placement> = OnceLock::new();
    *V.get_or_init(|| {
        let cpus_env = std::env::var("STRIPNET_CPUS").ok();
        let sides_env = std::env::var("STRIPNET_SIDES").ok();
        resolve_placement(
            cpus_env.as_deref(),
            sides_env.as_deref(),
            cluster_hud_enabled(),
            cluster_display_enabled(),
        )
    })
}

pub fn sides() -> Sides {
    placement().sides
}

/// Resolved CPU affinity mask (`STRIPNET_CPUS`, or fallback/default).
#[allow(dead_code)]
pub fn cpu_mask() -> u64 {
    placement().cpu_mask
}

/// Pins the calling thread (and threads it starts later) to `mask`, returning any OS error.
pub fn pin_cpus_result(mask: u64) -> std::io::Result<()> {
    #[cfg(target_os = "linux")]
    {
        extern "C" {
            fn sched_setaffinity(pid: i32, size: usize, mask: *const u64) -> i32;
        }
        let mut set = [0u64; 16];
        set[0] = mask;
        let rc = unsafe { sched_setaffinity(0, std::mem::size_of_val(&set), set.as_ptr()) };
        if rc == 0 {
            return Ok(());
        }
        return Err(std::io::Error::last_os_error());
    }
    #[allow(unreachable_code)]
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "sched_setaffinity requires Linux",
    ))
}

/// Pins the calling thread (and threads it starts later) to `mask`; false when the kernel refuses it (e.g. every
/// CPU in the mask is offline) and the affinity stays as it was.
#[allow(dead_code)]
pub fn pin_cpus(mask: u64) -> bool {
    pin_cpus_result(mask).is_ok()
}

pub fn current_cpu_mask() -> std::io::Result<u64> {
    #[cfg(target_os = "linux")]
    {
        extern "C" {
            fn sched_getaffinity(pid: i32, size: usize, mask: *mut u64) -> i32;
        }
        let mut set = [0u64; 16];
        let rc = unsafe { sched_getaffinity(0, std::mem::size_of_val(&set), set.as_mut_ptr()) };
        if rc == 0 {
            return Ok(set[0]);
        }
        return Err(std::io::Error::last_os_error());
    }
    #[allow(unreachable_code)]
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "sched_getaffinity requires Linux",
    ))
}

pub fn current_sched_policy() -> std::io::Result<i32> {
    #[cfg(target_os = "linux")]
    {
        let policy = unsafe { libc::sched_getscheduler(0) };
        if policy < 0 {
            return Err(std::io::Error::last_os_error());
        }
        return Ok(policy);
    }
    #[allow(unreachable_code)]
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "sched_getscheduler requires Linux",
    ))
}

pub fn current_nice() -> std::io::Result<i32> {
    #[cfg(target_os = "linux")]
    {
        // SAFETY: clearing errno before getpriority distinguishes nice == -1 from an error.
        unsafe {
            *libc::__errno_location() = 0;
            let prio = libc::getpriority(libc::PRIO_PROCESS, 0);
            if prio == -1 {
                let err = std::io::Error::last_os_error();
                if err.raw_os_error().unwrap_or(0) != 0 {
                    return Err(err);
                }
            }
            return Ok(prio);
        }
    }
    #[allow(unreachable_code)]
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "getpriority requires Linux",
    ))
}

pub fn sched_policy_name(policy: i32) -> &'static str {
    #[cfg(target_os = "linux")]
    {
        match policy & !libc::SCHED_RESET_ON_FORK {
            libc::SCHED_OTHER => "SCHED_OTHER",
            libc::SCHED_FIFO => "SCHED_FIFO",
            libc::SCHED_RR => "SCHED_RR",
            libc::SCHED_BATCH => "SCHED_BATCH",
            libc::SCHED_IDLE => "SCHED_IDLE",
            _ => "UNKNOWN",
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = policy;
        "UNKNOWN"
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AppliedScheduling {
    pub policy_ok: bool,
    pub nice_ok: bool,
    pub affinity_ok: bool,
    pub policy_err: Option<i32>,
    pub nice_err: Option<i32>,
    pub affinity_err: Option<i32>,
    pub policy: Option<i32>,
    pub nice: Option<i32>,
    pub cpu_mask: Option<u64>,
}

impl AppliedScheduling {
    /// Returns true only when `sched_setaffinity` succeeded AND the kernel readback
    /// (`sched_getaffinity`) matches `requested_mask`.
    pub fn affinity_verified(&self, requested_mask: u64) -> bool {
        self.affinity_ok && requested_mask != 0 && self.cpu_mask == Some(requested_mask)
    }

    pub fn format_summary(&self, prefix: &str) -> String {
        let fmt_opt_hex = |v: Option<u64>, ok: bool, err: Option<i32>| -> String {
            let base = v.map_or_else(|| "unknown".to_string(), |m| format!("{m:#x}"));
            if ok {
                base
            } else if let Some(e) = err {
                format!("{base}(err={e})")
            } else {
                format!("{base}(failed)")
            }
        };
        let fmt_policy = |v: Option<i32>, ok: bool, err: Option<i32>| -> String {
            let base = v.map_or_else(
                || "unknown".to_string(),
                |p| sched_policy_name(p).to_string(),
            );
            if ok {
                base
            } else if let Some(e) = err {
                format!("{base}(err={e})")
            } else {
                format!("{base}(failed)")
            }
        };
        let fmt_nice = |v: Option<i32>, ok: bool, err: Option<i32>| -> String {
            let base = v.map_or_else(|| "unknown".to_string(), |n| n.to_string());
            if ok {
                base
            } else if let Some(e) = err {
                format!("{base}(err={e})")
            } else {
                format!("{base}(failed)")
            }
        };
        format!(
            "{prefix}_cpus={} {prefix}_policy={} {prefix}_nice={}",
            fmt_opt_hex(self.cpu_mask, self.affinity_ok, self.affinity_err),
            fmt_policy(self.policy, self.policy_ok, self.policy_err),
            fmt_nice(self.nice, self.nice_ok, self.nice_err),
        )
    }
}

/// Explicitly enforces `SCHED_OTHER` (`sched_setscheduler`), absolute `nice`
/// (`setpriority(PRIO_PROCESS, 0, nice)`), and CPU affinity (`sched_setaffinity`), then queries
/// the actual kernel state back for verified logging.
pub fn apply_scheduling(cpu_mask: u64, nice: i32) -> AppliedScheduling {
    #[cfg(target_os = "linux")]
    let (policy_ok, policy_err) = {
        // SAFETY: sched_param is a plain C struct; zero-initialized with priority 0 is valid
        // for SCHED_OTHER.
        let mut param: libc::sched_param = unsafe { std::mem::zeroed() };
        param.sched_priority = 0;
        let rc = unsafe { libc::sched_setscheduler(0, libc::SCHED_OTHER, &param) };
        if rc == 0 {
            (true, None)
        } else {
            (false, std::io::Error::last_os_error().raw_os_error())
        }
    };
    #[cfg(not(target_os = "linux"))]
    let (policy_ok, policy_err) = (false, None);

    #[cfg(target_os = "linux")]
    let (nice_ok, nice_err) = {
        // SAFETY: PRIO_PROCESS with who=0 sets this thread's absolute nice value on Linux.
        let rc = unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, nice) };
        if rc == 0 {
            (true, None)
        } else {
            (false, std::io::Error::last_os_error().raw_os_error())
        }
    };
    #[cfg(not(target_os = "linux"))]
    let (nice_ok, nice_err) = {
        let _ = nice;
        (false, None)
    };

    let (affinity_ok, affinity_err) = match pin_cpus_result(cpu_mask) {
        Ok(()) => (true, None),
        Err(e) => (false, e.raw_os_error()),
    };

    AppliedScheduling {
        policy_ok,
        nice_ok,
        affinity_ok,
        policy_err,
        nice_err,
        affinity_err,
        policy: current_sched_policy().ok(),
        nice: current_nice().ok(),
        cpu_mask: current_cpu_mask().ok(),
    }
}

/// Observes the current thread's kernel scheduling state without modifying it.
pub fn observe_scheduling() -> AppliedScheduling {
    AppliedScheduling {
        policy_ok: true,
        nice_ok: true,
        affinity_ok: true,
        policy_err: None,
        nice_err: None,
        affinity_err: None,
        policy: current_sched_policy().ok(),
        nice: current_nice().ok(),
        cpu_mask: current_cpu_mask().ok(),
    }
}

/// strip_extractor.tune_allocator; true when every mallopt call succeeded (false when off or not glibc).
pub fn tune_allocator() -> bool {
    if !mallopt_enabled() {
        return false;
    }
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        extern "C" {
            fn mallopt(param: i32, value: i32) -> i32;
        }
        // M_MMAP_THRESHOLD, M_TRIM_THRESHOLD, M_TOP_PAD
        return [(-3, 64 << 20), (-1, 256 << 20), (-2, 16 << 20)]
            .iter()
            .all(|&(k, v)| unsafe { mallopt(k, v) } == 1);
    }
    #[allow(unreachable_code)]
    false
}

type Job = Box<dyn FnOnce() + Send + 'static>;

struct SlotPtr<T>(*mut Option<std::thread::Result<T>>);
unsafe impl<T: Send> Send for SlotPtr<T> {}
impl<T> SlotPtr<T> {
    fn get(self) -> *mut Option<std::thread::Result<T>> {
        self.0
    }
}

/// One resident thread that runs the second side's closures.
pub struct Worker {
    jobs: Option<Sender<Job>>,
    done: Receiver<()>,
    handle: Option<std::thread::JoinHandle<()>>,
}

impl Worker {
    pub fn new() -> Self {
        let (jobs, rx) = channel::<Job>();
        let (tx, done) = channel();
        let handle = std::thread::Builder::new()
            .name("stripnet-side".into())
            .spawn(move || {
                for job in rx {
                    job();
                    if tx.send(()).is_err() {
                        break;
                    }
                }
            })
            .expect("spawn the StripNet side worker");
        Worker {
            jobs: Some(jobs),
            done,
            handle: Some(handle),
        }
    }

    /// `a` on the worker and `b` here; returns both results and the ns spent waiting for `a` after `b` finished.
    pub fn join<A: Send, B>(
        &self,
        a: impl FnOnce() -> A + Send,
        b: impl FnOnce() -> B,
    ) -> (A, B, u64) {
        let mut slot: Option<std::thread::Result<A>> = None;
        let ptr = SlotPtr(&mut slot as *mut _);
        let job: Box<dyn FnOnce() + Send + '_> = Box::new(move || {
            let p = ptr.get();
            let r = catch_unwind(AssertUnwindSafe(a));
            unsafe { *p = Some(r) };
        });
        // SAFETY: `job` borrows from this frame; the guard below blocks until the worker has run it (also when `b`
        // panics), so nothing it borrows is gone while it runs.
        let job: Job = unsafe { std::mem::transmute::<Box<dyn FnOnce() + Send + '_>, Job>(job) };
        self.jobs
            .as_ref()
            .expect("StripNet side worker alive")
            .send(job)
            .expect("StripNet side worker alive");
        struct Wait<'a>(&'a Receiver<()>);
        impl Drop for Wait<'_> {
            fn drop(&mut self) {
                let _ = self.0.recv();
            }
        }
        let guard = Wait(&self.done);
        let rb = b();
        let t = Instant::now();
        drop(guard);
        let wait = t.elapsed().as_nanos() as u64;
        match slot.take().expect("StripNet side worker ran the job") {
            Ok(ra) => (ra, rb, wait),
            Err(p) => resume_unwind(p),
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        drop(self.jobs.take());
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

impl Default for Worker {
    fn default() -> Self {
        Self::new()
    }
}

/// Runs `a` (side 1) and `b` (side 0) the `Sides` way: (a, b, ns the caller waited for a).
pub fn pair<A: Send, B>(
    mode: Sides,
    worker: Option<&Worker>,
    a: impl FnOnce() -> A + Send,
    b: impl FnOnce() -> B,
) -> (A, B, u64) {
    match (mode, worker) {
        (Sides::Worker, Some(w)) => w.join(a, b),
        (Sides::Spawn, _) => std::thread::scope(|s| {
            let h = s.spawn(a);
            let rb = b();
            let t = Instant::now();
            let ra = h.join().unwrap_or_else(|p| resume_unwind(p));
            (ra, rb, t.elapsed().as_nanos() as u64)
        }),
        _ => {
            let rb = b();
            (a(), rb, 0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_runs_both_and_borrows() {
        let w = Worker::new();
        let mut left = vec![0u32; 4];
        let right = vec![1u32, 2, 3];
        for i in 0..100 {
            let (a, b, _) = w.join(
                || right.iter().sum::<u32>() + i,
                || {
                    left[0] += 1;
                    left[0]
                },
            );
            assert_eq!((a, b), (6 + i, i + 1));
        }
        for mode in [Sides::Spawn, Sides::Seq, Sides::Worker] {
            let (a, b, _) = pair(mode, Some(&w), || 2, || 3);
            assert_eq!((a, b), (2, 3));
        }
    }

    #[test]
    fn worker_panic_reaches_caller_and_worker_survives() {
        let w = Worker::new();
        let r = catch_unwind(AssertUnwindSafe(|| w.join(|| panic!("side 1"), || 1)));
        assert!(r.is_err());
        assert_eq!(w.join(|| 5, || 6).0, 5);
    }

    #[test]
    fn cpu_lists() {
        assert_eq!(parse_cpus("0-3"), Some(0b1111));
        assert_eq!(DEFAULT_CPUS, parse_cpus("4").unwrap());
        assert_eq!(FALLBACK_LITTLE_CPUS, parse_cpus("0-2").unwrap());
        assert_eq!(parse_cpus("0-2"), Some(0b0111));
        assert_eq!(parse_cpus("1-2"), Some(0b0110));
        assert_eq!(parse_cpus("4"), Some(0b1_0000));
        assert_eq!(parse_cpus(" 0, 2,5-6 "), Some(0b110_0101));
        for bad in ["", "a", "3-1", "64", "0-", ","] {
            assert_eq!(parse_cpus(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn placement_policy_defaults_fallback_and_env_override() {
        // Default: core 4 + seq when both ClusterHud and CcncClusterDisplay are 0
        assert_eq!(
            resolve_placement(None, None, false, false),
            Placement {
                cpu_mask: 1 << 4,
                sides: Sides::Seq,
                reason: PlacementReason::DefaultCore4Seq,
            }
        );
        assert_eq!(
            PlacementReason::DefaultCore4Seq.as_str(),
            "default core 4 seq"
        );

        // ClusterHud=1 (actual carrot_cluster external HUD): fallback to 0-2 + worker
        assert_eq!(
            resolve_placement(None, None, true, false),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::ClusterHudFallback,
            }
        );
        assert_eq!(
            PlacementReason::ClusterHudFallback.as_str(),
            "cluster_hud fallback 0-2"
        );

        // CcncClusterDisplay=1: preserve automatic fallback to 0-2 + worker
        assert_eq!(
            resolve_placement(None, None, false, true),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::ClusterDisplayFallback,
            }
        );
        assert_eq!(
            PlacementReason::ClusterDisplayFallback.as_str(),
            "cluster_display fallback 0-2"
        );

        // Both ClusterHud=1 and CcncClusterDisplay=1: fallback to 0-2 + worker
        assert_eq!(
            resolve_placement(None, None, true, true),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::ClusterHudAndDisplayFallback,
            }
        );
        assert_eq!(
            PlacementReason::ClusterHudAndDisplayFallback.as_str(),
            "cluster_hud+cluster_display fallback 0-2"
        );

        // Explicit env overrides beat default (instant rollback to 0-2 worker)...
        assert_eq!(
            resolve_placement(Some("0-2"), Some("worker"), false, false),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::EnvOverride,
            }
        );
        // ...and beat ClusterHud=1 / CcncClusterDisplay=1 (explicit A/B override to core 4 seq)
        assert_eq!(
            resolve_placement(Some("4"), Some("seq"), true, false),
            Placement {
                cpu_mask: 1 << 4,
                sides: Sides::Seq,
                reason: PlacementReason::EnvOverride,
            }
        );
        assert_eq!(
            resolve_placement(Some("4"), Some("seq"), false, true),
            Placement {
                cpu_mask: 1 << 4,
                sides: Sides::Seq,
                reason: PlacementReason::EnvOverride,
            }
        );
        // Single env override keeps the other setting from base policy and reports env override
        assert_eq!(
            resolve_placement(Some("1-2"), None, false, false),
            Placement {
                cpu_mask: 0b0110,
                sides: Sides::Seq,
                reason: PlacementReason::EnvOverride,
            }
        );
        assert_eq!(
            resolve_placement(None, Some("spawn"), true, false),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Spawn,
                reason: PlacementReason::EnvOverride,
            }
        );
        // Invalid env strings fall back cleanly to the base policy
        assert_eq!(
            resolve_placement(Some("bad"), Some("bogus"), false, false),
            Placement {
                cpu_mask: 1 << 4,
                sides: Sides::Seq,
                reason: PlacementReason::DefaultCore4Seq,
            }
        );
        assert_eq!(
            resolve_placement(Some("bad"), Some("bogus"), true, false),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::ClusterHudFallback,
            }
        );
        assert_eq!(
            resolve_placement(Some("bad"), Some("bogus"), false, true),
            Placement {
                cpu_mask: 0b0111,
                sides: Sides::Worker,
                reason: PlacementReason::ClusterDisplayFallback,
            }
        );
    }

    #[test]
    fn cluster_param_readers_and_dynamic_watcher() {
        let dir = tempfile::tempdir().unwrap();
        let hud_path = dir.path().join("ClusterHud");
        let disp_path = dir.path().join("CcncClusterDisplay");

        assert!(!cluster_hud_enabled_at(&hud_path));
        assert!(!cluster_display_enabled_at(&disp_path));
        for (raw, want) in [
            ("0\n", false),
            ("1", true),
            ("1\n", true),
            (" 1 \n", true),
            ("2\n", false),
            ("", false),
            ("abc", false),
        ] {
            std::fs::write(&hud_path, raw).unwrap();
            std::fs::write(&disp_path, raw).unwrap();
            assert_eq!(cluster_hud_enabled_at(&hud_path), want, "hud raw={raw:?}");
            assert_eq!(
                cluster_display_enabled_at(&disp_path),
                want,
                "disp raw={raw:?}"
            );
        }

        // Dynamic runtime transitions: 0/0 -> ClusterHud=1 -> both=1 -> ClusterHud=0 -> 0/0
        std::fs::write(&hud_path, "0").unwrap();
        std::fs::write(&disp_path, "0").unwrap();
        let mut watcher = PlacementWatcher::new(
            None,
            None,
            hud_path.clone(),
            disp_path.clone(),
            10_000_000_000,
            1_000_000_000,
        );
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert_eq!(watcher.current().sides, Sides::Seq);
        assert!(!watcher.is_env_overridden());

        // Turn on ClusterHud=1; before interval elapses, poll is rate-limited (no change yet)
        std::fs::write(&hud_path, "1").unwrap();
        assert_eq!(watcher.poll(10_500_000_000), None);
        // After interval elapses, detects fallback to 0-2 worker without mutating current yet
        let fallback = Placement {
            cpu_mask: FALLBACK_LITTLE_CPUS,
            sides: Sides::Worker,
            reason: PlacementReason::ClusterHudFallback,
        };
        assert_eq!(watcher.poll(11_000_000_000), Some(fallback));
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert_eq!(watcher.current().sides, Sides::Seq);
        // Without commit() (e.g. affinity refused), next 1 Hz interval retries automatically
        assert_eq!(watcher.poll(12_000_000_000), Some(fallback));
        // After kernel verification succeeds and caller commits, next interval returns None
        watcher.commit(fallback);
        assert_eq!(watcher.current(), fallback);
        assert_eq!(watcher.poll(13_000_000_000), None);

        // Also enable CcncClusterDisplay=1 while ClusterHud=1: cpu_mask/sides unchanged -> None
        std::fs::write(&disp_path, "1").unwrap();
        assert_eq!(watcher.poll(14_000_000_000), None);
        assert_eq!(
            watcher.current().reason,
            PlacementReason::ClusterHudAndDisplayFallback
        );

        // Disable ClusterHud while CcncClusterDisplay=1 remains on -> still 0-2 worker (None)
        std::fs::write(&hud_path, "0").unwrap();
        assert_eq!(watcher.poll(15_000_000_000), None);
        assert_eq!(watcher.current().cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(
            watcher.current().reason,
            PlacementReason::ClusterDisplayFallback
        );

        // Disable CcncClusterDisplay -> returns core 4 seq; stays uncommitted until commit()
        std::fs::write(&disp_path, "0").unwrap();
        let default_core4 = Placement {
            cpu_mask: DEFAULT_CPUS,
            sides: Sides::Seq,
            reason: PlacementReason::DefaultCore4Seq,
        };
        assert_eq!(watcher.poll(16_000_000_000), Some(default_core4));
        assert_eq!(watcher.current().cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(watcher.poll(17_000_000_000), Some(default_core4));
        watcher.commit(default_core4);
        assert_eq!(watcher.current(), default_core4);
        assert!(!watcher.is_dirty());
        assert_eq!(watcher.poll(18_000_000_000), None);

        // When marked unverified (e.g. partial kernel mask), poll() reconciles even if
        // params already match `current`, until commit() clears `dirty`.
        watcher.mark_unverified();
        assert!(watcher.is_dirty());
        assert_eq!(watcher.poll(19_000_000_000), Some(default_core4));
        watcher.commit(default_core4);
        assert!(!watcher.is_dirty());
        assert_eq!(watcher.poll(20_000_000_000), None);

        // Env override freezes watcher: never touches placement even when ClusterHud toggles
        let mut env_watcher = PlacementWatcher::new(
            Some("4"),
            None,
            hud_path.clone(),
            disp_path.clone(),
            20_000_000_000,
            1_000_000_000,
        );
        assert!(env_watcher.is_env_overridden());
        std::fs::write(&hud_path, "1").unwrap();
        assert_eq!(env_watcher.poll(25_000_000_000), None);
        assert_eq!(env_watcher.current().cpu_mask, 1 << 4);
        assert_eq!(env_watcher.current().reason, PlacementReason::EnvOverride);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn apply_scheduling_enforces_sched_other_absolute_nice_and_verifies_kernel_state() {
        // Run on a dedicated thread so affinity/nice changes never leak to other test threads.
        let handle = std::thread::spawn(|| {
            let orig_mask = current_cpu_mask().expect("sched_getaffinity");
            assert_ne!(orig_mask, 0);
            let single_cpu = 1u64 << orig_mask.trailing_zeros();
            let init_nice = current_nice().expect("getpriority");

            let r1 = apply_scheduling(single_cpu, DEFAULT_NICE);
            assert!(r1.policy_ok, "sched_setscheduler failed: {:?}", r1.policy_err);
            assert_eq!(r1.policy.map(|p| p & !libc::SCHED_RESET_ON_FORK), Some(libc::SCHED_OTHER));
            assert!(r1.affinity_ok, "sched_setaffinity failed: {:?}", r1.affinity_err);
            assert!(r1.affinity_verified(single_cpu));
            assert_eq!(r1.cpu_mask, Some(single_cpu));
            if init_nice <= DEFAULT_NICE {
                assert!(r1.nice_ok, "setpriority failed: {:?}", r1.nice_err);
                assert_eq!(r1.nice, Some(DEFAULT_NICE));
            }

            // Calling a second time must keep nice == 10 (absolute setpriority), NOT 20/19 (relative nice(10)).
            let r2 = apply_scheduling(single_cpu, DEFAULT_NICE);
            assert!(r2.policy_ok);
            assert!(r2.affinity_ok);
            assert!(r2.affinity_verified(single_cpu));
            assert_eq!(r2.cpu_mask, Some(single_cpu));
            if init_nice <= DEFAULT_NICE {
                assert!(r2.nice_ok);
                assert_eq!(
                    r2.nice,
                    Some(DEFAULT_NICE),
                    "nice must be absolute 10 across repeated calls"
                );
            }
            let summary = r2.format_summary("applied");
            assert!(
                summary.contains("applied_policy=SCHED_OTHER")
                    && summary.contains(&format!("applied_cpus={single_cpu:#x}")),
                "unexpected summary: {summary}"
            );

            // Empty CPU mask (0) is deterministically rejected with EINVAL on every Linux kernel,
            // independent of host CPU count or taskset mask.
            let r_bad = apply_scheduling(0, DEFAULT_NICE);
            assert!(!r_bad.affinity_ok);
            assert_eq!(r_bad.affinity_err, Some(libc::EINVAL));
            assert!(!r_bad.affinity_verified(0));
            assert_eq!(r_bad.cpu_mask, Some(single_cpu));
            assert!(
                r_bad
                    .format_summary("applied")
                    .contains(&format!("err={}", libc::EINVAL)),
                "refused affinity must include EINVAL in summary: {}",
                r_bad.format_summary("applied")
            );
        });
        handle.join().unwrap();
    }
}
