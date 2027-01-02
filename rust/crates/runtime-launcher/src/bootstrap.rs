mod capture;
mod clock;
mod failure;
mod model;
mod paths;
mod services;
mod system;
use paths::acquire;
pub use paths::Paths;
use services::{background, model_update, recovery};

use crate::{handoff, overlay, package::Manifest, Error};
use std::{
    env,
    ffi::{OsStr, OsString},
    fs::{self, File},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

fn pause(duration: Duration, stopped: &AtomicBool) {
    let until = Instant::now() + duration;
    while !stopped.load(Ordering::Relaxed) {
        let Some(remaining) = until.checked_duration_since(Instant::now()) else {
            break;
        };
        if remaining.is_zero() {
            break;
        }
        thread::sleep(remaining.min(Duration::from_millis(25)));
    }
}

fn wait(stopped: &AtomicBool) {
    while !stopped.load(Ordering::Relaxed) {
        pause(Duration::from_secs(1), stopped);
    }
}

fn error_screen(paths: &Paths, message: &str, stopped: &AtomicBool) {
    if let Err(error) = failure::run(paths, message, stopped) {
        eprintln!("startup recovery unavailable: {error}");
    }
}

/// Set by launch_openpilot.sh when ensure_runtime.sh failed; the value is
/// the one-line reason. The previous generation's launcher then serves
/// recovery instead of the boot logo waiting for a package that is not there.
const INSTALL_FAILURE: &str = "CARROT_RUNTIME_INSTALL_FAILURE";

fn install_failure_message(reason: &str) -> String {
    let reason: String = reason.split_whitespace().collect::<Vec<_>>().join(" ");
    let reason: String = reason.chars().take(300).collect();
    let reason = if reason.is_empty() {
        "unknown error".to_owned()
    } else {
        reason
    };
    format!("Runtime update failed: {reason}\n\nRecovery: port 6999 / Carrot Web: port 7000")
}

fn install_failure(paths: &Paths, reason: &str, stopped: &AtomicBool) {
    if let Err(error) = system::enable_recovery_ssh(paths) {
        eprintln!("recovery ssh: {error}");
    }
    recovery(paths);
    if let Err(error) = background(
        paths,
        "openpilot-carrot-web-watchdog",
        vec![paths.repository.clone().into_os_string()],
        "carrot_server.log",
    ) {
        eprintln!("carrot web startup: {error}");
    }
    error_screen(paths, &install_failure_message(reason), stopped);
    wait(stopped);
}

fn delta_failure(paths: &Paths, lock: &File, error: &Error, stopped: &AtomicBool) {
    // A parent launcher may still hold a duplicate of this lock after handoff.
    if let Err(error) = lock.unlock() {
        eprintln!("recovery checkout unlock: {error}");
    }
    install_failure(paths, &format!("delta recovery pending: {error}"), stopped);
}

/// Boot text over the logo until the returned spinner is dropped, so no step
/// before the manager's UI leaves a silent logo (best effort, never blocks).
fn status(paths: &Paths, text: &str) -> openpilot_runtime_installer::progress::Spinner {
    let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
        paths.binary("openpilot-spinner"),
        paths.repository.clone(),
    );
    spinner.update(text);
    spinner
}

/// Upper bound to wait for manager's health-verified trial-ready signal
/// before aborting the trial boot so launch_openpilot.sh triggers rollback.
const TRIAL_HEALTH_TIMEOUT: Duration = Duration::from_secs(120);

fn on_trial(paths: &Paths) -> bool {
    openpilot_runtime_installer::transaction::trial_marker(&paths.repository).is_file()
}

fn is_disengaged(paths: &Paths) -> bool {
    openpilot_runtime_installer::transaction::confirmed_disengaged(
        &paths.data,
        env::var("OPENPILOT_PREFIX"),
    )
}

fn is_confirmed_offroad(paths: &Paths) -> bool {
    is_confirmed_offroad_with_prefix(paths, env::var("OPENPILOT_PREFIX"))
}

fn is_confirmed_offroad_with_prefix(paths: &Paths, prefix: Result<String, env::VarError>) -> bool {
    openpilot_runtime_installer::transaction::confirmed_offroad(&paths.data, prefix)
}

fn process_state_and_ppid(pid: u32) -> Option<(char, u32)> {
    let stat = fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let (_, rest) = stat.rsplit_once(')')?;
    let mut fields = rest.split_whitespace();
    let state = fields.next()?.chars().next()?;
    let ppid = fields.next()?.parse::<u32>().ok()?;
    Some((state, ppid))
}

fn process_alive_not_zombie(pid: u32) -> bool {
    process_state_and_ppid(pid).is_some_and(|(state, _)| !matches!(state, 'Z' | 'X' | 'x'))
}

fn pid_matches_or_descends_from(pid: u32, ancestor_pid: u32) -> bool {
    const MAX_PPID_DEPTH: usize = 4;
    if pid == 0 || ancestor_pid == 0 {
        return false;
    }
    let Some((state, mut current)) = process_state_and_ppid(pid) else {
        return false;
    };
    if matches!(state, 'Z' | 'X' | 'x') {
        return false;
    }
    if pid == ancestor_pid {
        return true;
    }
    for _ in 0..MAX_PPID_DEPTH {
        if current == ancestor_pid {
            return process_alive_not_zombie(ancestor_pid);
        }
        if current <= 1 {
            return false;
        }
        let Some((state, ppid)) = process_state_and_ppid(current) else {
            return false;
        };
        if matches!(state, 'Z' | 'X' | 'x') || ppid == current {
            return false;
        }
        current = ppid;
    }
    false
}

fn trial_ready_live(path: &std::path::Path, child_pid: u32) -> bool {
    let Ok(text) = fs::read_to_string(path) else {
        return false;
    };
    let mut pid: Option<u32> = None;
    let mut ui_pid: Option<u32> = None;
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        if let Some(value) = line.strip_prefix("pid=") {
            let Ok(parsed) = value.parse::<u32>() else {
                return false;
            };
            if pid.replace(parsed).is_some() {
                return false;
            }
        } else if let Some(value) = line.strip_prefix("ui_pid=") {
            let Ok(parsed) = value.parse::<u32>() else {
                return false;
            };
            if ui_pid.replace(parsed).is_some() {
                return false;
            }
        } else {
            return false;
        }
    }
    let Some(pid) = pid.filter(|&p| p > 0) else {
        return false;
    };
    if !pid_matches_or_descends_from(pid, child_pid) {
        return false;
    }
    let Some(ui_pid) = ui_pid.filter(|&p| p > 0) else {
        return false;
    };
    process_alive_not_zombie(ui_pid)
}

fn trial_watcher(
    paths: &Paths,
) -> impl FnMut(&mut std::process::Child, &handoff::TrialPaths) -> handoff::TickAction + '_ {
    trial_watcher_with_timeout(paths, TRIAL_HEALTH_TIMEOUT)
}

fn trial_watcher_with_timeout(
    paths: &Paths,
    timeout: Duration,
) -> impl FnMut(&mut std::process::Child, &handoff::TrialPaths) -> handoff::TickAction + '_ {
    let mut trial = fs::read_to_string(openpilot_runtime_installer::transaction::trial_marker(
        &paths.repository,
    ))
    .ok();
    let mut healthy =
        openpilot_runtime_installer::transaction::trial_healthy(&paths.repository).unwrap_or(false);
    let mut deadline = None;
    let mut retry_at: Option<Instant> = None;
    let cleanup = paths.data.join("safe_staging/.legacy-cleanup-pending");
    let mut cleanup_at = cleanup.is_file().then(Instant::now);
    let kept_history = paths.data.join(TRIAL_HISTORY_KEPT);
    if trial.is_some() {
        // A timeline left by an earlier trial must not be filed with this one.
        let _ = fs::remove_file(&kept_history);
    }
    move |child, trial_paths| {
        if cleanup_at.is_some_and(|t| Instant::now() >= t) {
            cleanup_at =
                openpilot_runtime_installer::transaction::retry_legacy_cleanup(&paths.repository)
                    .unwrap_or(true)
                    .then(|| Instant::now() + Duration::from_secs(10));
        }
        if let Some(marker) = trial.as_deref() {
            let now = Instant::now();
            let disengaged = is_disengaged(paths);
            if !healthy && (!disengaged || !is_confirmed_offroad(paths)) {
                deadline = Some(now + timeout);
            }
            let limit = *deadline.get_or_insert_with(|| now + timeout);
            // Enforce expiration strictly before accepting a late ready signal.
            if !healthy && now >= limit {
                keep_trial_history(&trial_paths.trial_ready, &kept_history);
                return handoff::TickAction::Abort(trial_timeout_reason(
                    timeout,
                    &trial_paths.trial_ready,
                ));
            }
            let child_pid = child.id();
            if (healthy && !disengaged)
                || retry_at.is_some_and(|t| now < t)
                || !(healthy || trial_ready_live(&trial_paths.trial_ready, child_pid))
            {
                return handoff::TickAction::Continue;
            }
            let proven = healthy;
            let mut alive = || {
                matches!(child.try_wait(), Ok(None))
                    && (proven || trial_ready_live(&trial_paths.trial_ready, child_pid))
            };
            // Without a positive disengagement reading only the small HEALTHY record
            // is written; removing the old generation waits until disengaged.
            let result = if !disengaged {
                openpilot_runtime_installer::transaction::mark_trial_healthy(
                    &paths.repository,
                    marker,
                    now + Duration::from_millis(250),
                    alive,
                )
            } else {
                let limit = if proven {
                    now + Duration::from_secs(1)
                } else {
                    limit
                };
                openpilot_runtime_installer::transaction::confirm_trial_until(
                    &paths.repository,
                    marker,
                    limit,
                    || Instant::now() < limit && is_disengaged(paths) && alive(),
                )
            };
            retry_at = match result {
                Ok(true) if disengaged => {
                    trial = None;
                    cleanup_at = cleanup.is_file().then(Instant::now);
                    None
                }
                Ok(true) => {
                    healthy = true;
                    None
                }
                // Ready marker disappeared, UI died, vehicle changed state, or manager exited.
                Ok(false) => {
                    // A drive can interrupt the cleanup of a committed update.
                    healthy |=
                        openpilot_runtime_installer::transaction::trial_healthy(&paths.repository)
                            .unwrap_or(false);
                    Some(now + Duration::from_millis(250))
                }
                Err(e) => {
                    eprintln!("update trial: {e}");
                    Some(now + Duration::from_secs(1))
                }
            };
            // Staging the next update also finishes a healthy trial.
            if healthy && !on_trial(paths) {
                trial = None;
            }
        }
        handoff::TickAction::Continue
    }
}

/// Where a timed-out trial's gate timeline outlives the rollback (the trial's
/// own copy is in a temporary directory removed when the manager stops). The
/// next trial clears it, so it always belongs to the latest rejection.
const TRIAL_HISTORY_KEPT: &str = "safe_staging/.trial-history";
const TRIAL_HISTORY_LIMIT: u64 = 8 * 1024;

fn keep_trial_history(trial_ready: &std::path::Path, kept: &std::path::Path) {
    let Ok(file) = File::open(trial_ready.with_file_name("trial-history")) else {
        return;
    };
    let mut history = Vec::new();
    if std::io::Read::read_to_end(
        &mut std::io::Read::take(file, TRIAL_HISTORY_LIMIT),
        &mut history,
    )
    .is_err()
        || history.is_empty()
    {
        return;
    }
    let Some(parent) = kept.parent() else {
        return;
    };
    let Ok(mut temp) = tempfile::NamedTempFile::new_in(parent) else {
        return;
    };
    if std::io::Write::write_all(&mut temp, &history).is_ok() && temp.as_file().sync_all().is_ok() {
        let _ = temp.persist(kept);
    }
}

/// The manager's last unmet readiness condition (`trial-unmet` beside
/// `trial-ready`, written by `openpilot_manager::trial_health`).
const TRIAL_UNMET_LIMIT: u64 = 160;

fn trial_timeout_reason(timeout: Duration, trial_ready: &std::path::Path) -> String {
    let mut reason = format!(
        "update trial did not become healthy within {} seconds",
        timeout.as_secs()
    );
    let mut unmet = String::new();
    if let Ok(file) = File::open(trial_ready.with_file_name("trial-unmet")) {
        let _ = std::io::Read::read_to_string(
            &mut std::io::Read::take(file, TRIAL_UNMET_LIMIT * 4),
            &mut unmet,
        );
    }
    let unmet: String = unmet
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .take(TRIAL_UNMET_LIMIT as usize)
        .collect();
    let unmet = unmet.trim();
    if !unmet.is_empty() {
        reason.push_str("; last unmet: ");
        reason.push_str(unmet);
    }
    reason
}

fn verify_agnos_package(paths: &Paths) -> Result<String, Error> {
    if !paths.system.join("AGNOS").is_file() {
        return Err(Error::Configuration("AGNOS runtime required".into()));
    }
    if paths.repository.join("rust/.device-built").try_exists()? {
        return Err(Error::Configuration(
            "device startup requires an AGNOS runtime package, found a device build".into(),
        ));
    }
    verified_manifest_identity(&paths.repository)
}

fn verified_package_identity(repository: &std::path::Path) -> Result<String, Error> {
    // Compiled on this device by rust/tools/device_build.sh, like the original
    // SCons build: the source commit is the identity and there is no package.
    if let Ok(commit) = fs::read(repository.join("rust/.device-built")) {
        let digest = ring::digest::digest(&ring::digest::SHA256, &commit);
        let mut hex = String::with_capacity(64);
        for byte in digest.as_ref() {
            use std::fmt::Write;
            let _ = write!(&mut hex, "{byte:02x}");
        }
        return Ok(hex);
    }
    verified_manifest_identity(repository)
}

fn verified_manifest_identity(repository: &std::path::Path) -> Result<String, Error> {
    let (manifest, digest) = Manifest::read_with_digest(repository)?;
    manifest.verify_identity(repository)?;
    manifest.verify(
        repository,
        &[
            "rust/bin/openpilot-launch",
            "rust/bin/openpilot-runtime-install",
            "rust/bin/openpilot-manager",
            "rust/bin/openpilot-process-child",
            "rust/bin/openpilot-reboot",
            "rust/bin/openpilot-startup-recovery",
            "rust/bin/openpilot-carrot-recovery",
            "rust/bin/openpilot-carrot-web-watchdog",
            "rust/bin/openpilot-carrot-server",
            "rust/bin/openpilot-agnos",
            "rust/bin/openpilot-agnos-updater",
            "rust/bin/openpilot-text-window",
            "rust/bin/openpilot-usbgpu-model",
        ],
    )?;
    Ok(digest)
}

fn model_boot_fallback(
    status: std::process::ExitStatus,
    delivery_failed: bool,
) -> Result<bool, Error> {
    match status.code() {
        Some(0) => Ok(delivery_failed),
        // Any non-zero exit (including EX_TEMPFAIL 75, integrity 76, or other
        // failure) falls back to the internal model rather than blocking boot.
        _ => Ok(true),
    }
}

fn manager_cpu_list(value: &OsStr) -> Option<&str> {
    let value = value.to_str()?.trim();
    let parse_cpu = |cpu: &str| -> Option<u8> {
        if cpu.is_empty() || !cpu.bytes().all(|byte| byte.is_ascii_digit()) {
            return None;
        }
        // AGNOS has four little cores (0–3) and four big cores (4–7).
        cpu.parse::<u8>().ok().filter(|&cpu| cpu <= 7)
    };
    for item in value.split(',') {
        let (first, last) = item.split_once('-').unwrap_or((item, item));
        if parse_cpu(first)? > parse_cpu(last)? {
            return None;
        }
    }
    Some(value)
}

fn manager_command(paths: &Paths, cpus: Option<OsString>) -> Command {
    let manager = paths.binary("openpilot-manager");
    if paths.system.join("AGNOS").is_file() {
        // Unpinned services share the little cores. Daemons with dedicated cores
        // can replace this inherited affinity through sched_setaffinity.
        let mut mask = "0-3";
        if let Some(cpus) = cpus.as_deref() {
            // Check the override against the kernel before starting the manager.
            // The current affinity can be narrower than the available cpuset.
            if let Some(cpus) = manager_cpu_list(cpus).filter(|cpus| {
                Command::new("taskset")
                    .args(["-c", "--", cpus, "/bin/true"])
                    .stderr(Stdio::null())
                    .status()
                    .is_ok_and(|status| status.success())
            }) {
                mask = cpus;
            } else {
                eprintln!("warning: invalid or unavailable OPENPILOT_MANAGER_CPUS; using {mask}");
            }
        }
        let mut command = Command::new("taskset");
        command.args(["-c", "--", mask]).arg(manager);
        command
    } else {
        Command::new(manager)
    }
}

fn ready(
    paths: &Paths,
    lock: &File,
    stopped: &AtomicBool,
    signals: &mut signal_hook::iterator::Signals,
    package_digest: Option<String>,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
) -> Result<(), Error> {
    ready_with_model_limit(
        paths,
        lock,
        stopped,
        signals,
        package_digest,
        spinner,
        model::LIMIT,
    )
}

fn ready_with_model_limit(
    paths: &Paths,
    lock: &File,
    stopped: &AtomicBool,
    signals: &mut signal_hook::iterator::Signals,
    package_digest: Option<String>,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
    model_limit: Duration,
) -> Result<(), Error> {
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    let package_digest = match package_digest {
        Some(digest) => digest,
        None => verified_package_identity(&paths.repository)?,
    };
    if env::var("CARROT_WEB_EXTERNAL").is_ok_and(|value| value == "1") {
        background(
            paths,
            "openpilot-carrot-web-watchdog",
            vec![paths.repository.clone().into_os_string()],
            "carrot_server.log",
        )?;
    }
    let startup_failed = match model::prepare_and_boot_within(paths, stopped, spinner, model_limit) {
        Ok(failed) => failed,
        Err(error) => {
            eprintln!("Selected eGPU model boot check error: {error}; using the internal model.");
            true
        }
    };
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    let ready_sent_at = if !startup_failed {
        let sent_at = Instant::now();
        (spinner.try_update("Starting openpilot\nready") && spinner.is_alive()).then_some(sent_at)
    } else {
        None
    };
    let capture = File::create(paths.temporary.join("launch_log"))?;
    let _ = Command::new("tmux")
        .args(["capture-pane", "-pq", "-S-1500"])
        .stdout(Stdio::from(capture))
        .status();
    if let Err(error) = model_update(paths) {
        eprintln!("external model update: {error}");
    }
    if let Some(sent_at) = ready_sent_at {
        const READY_VISIBLE: Duration = Duration::from_millis(500);
        while !stopped.load(Ordering::Relaxed) && spinner.is_alive() {
            let Some(remaining) = READY_VISIBLE.checked_sub(sent_at.elapsed()) else {
                break;
            };
            if remaining.is_zero() {
                break;
            }
            pause(remaining.min(Duration::from_millis(20)), stopped);
        }
    }
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    // The manager's UI needs the display; the logo shows until it draws.
    spinner.hide();
    let mut manager = manager_command(paths, env::var_os("OPENPILOT_MANAGER_CPUS"));
    Manifest::bind_descendant(&mut manager, &paths.repository, &package_digest)?;
    manager
        .env_remove("CARROT_BIG_MODEL_STARTUP_FAILED")
        .arg("--root")
        .arg(&paths.repository)
        .current_dir(&paths.repository);
    if startup_failed {
        manager.env("CARROT_BIG_MODEL_STARTUP_FAILED", "1");
    }
    let capture = capture::Capture::start(
        &mut manager,
        &paths.temporary.join("carrot_startup_failure.log"),
    )?;
    // An update on trial passes once the manager signals that initialization,
    // core offroad daemons, and the UI first frame are healthy; timing out or
    // stopping abnormally before then triggers rollback (see launch_openpilot.sh).
    let result = handoff::run_with_trial(
        manager,
        lock,
        stopped,
        Some(signals),
        on_trial(paths),
        trial_watcher(paths),
    );
    capture.finish()?;
    let status = result?;
    if !status.success() && !stopped.load(Ordering::Relaxed) {
        return Err(Error::Configuration(format!(
            "native manager failed: {status}"
        )));
    }
    println!("native manager exited: {status}");
    Ok(())
}

fn exec_delta_relaunch(
    paths: &Paths,
    lock: File,
    forwarded_args: &[std::ffi::OsString],
) -> Result<(), Error> {
    // The transaction is durable. Replace this process so it cannot
    // keep the retired generation's executable mapped during trial.
    // The normal entry point takes a fresh boot lock before any work.
    use std::os::unix::process::CommandExt;
    lock.unlock()?;
    drop(lock);
    Err(Command::new(paths.binary("openpilot-launch"))
        .args(forwarded_args)
        .env_remove("CARROT_DELTA_BOOT")
        .env_remove("CARROT_BOOT_LOCK_SOCKET")
        .env_remove(handoff::TRIAL_READY_ENV)
        .env_remove(handoff::UI_READY_ENV)
        .env_remove("AGNOS_VERSION")
        .current_dir(&paths.repository)
        .exec()
        .into())
}

fn should_skip_update_check_banner(
    paths: &Paths,
    staging: &std::path::Path,
    early: Option<&Result<overlay::Outcome, Error>>,
) -> bool {
    matches!(early, Some(Ok(overlay::Outcome::Unchanged)))
        && openpilot_runtime_installer::transaction::delta_trial_active(&paths.repository, staging)
            .unwrap_or(false)
}

pub fn main() -> Result<(), Error> {
    let raw_args: Vec<std::ffi::OsString> = env::args_os().skip(1).collect();
    run_with_args(raw_args)
}

fn run_with_args(raw_args: Vec<std::ffi::OsString>) -> Result<(), Error> {
    let mut paths = Paths::default();
    let mut verification_only = false;
    let mut require_agnos_package = false;
    let mut arguments = raw_args.iter().cloned();
    while let Some(argument) = arguments.next() {
        match argument.to_str() {
            Some("--verify-package") => verification_only = true,
            Some("--require-agnos-package") => require_agnos_package = true,
            Some("--paths") => {
                let file = arguments
                    .next()
                    .ok_or_else(|| Error::Configuration("missing paths file".into()))?;
                paths = serde_json::from_reader(File::open(file)?)?;
            }
            Some("--root") => {
                paths.repository = arguments
                    .next()
                    .ok_or_else(|| Error::Configuration("missing repository".into()))?
                    .into()
            }
            Some("--help" | "-h") => {
                println!("usage: openpilot-launch [--root REPOSITORY] [--paths PATHS_JSON] [--verify-package] [--require-agnos-package]");
                return Ok(());
            }
            _ => return Err(Error::Configuration("unexpected launcher argument".into())),
        }
    }
    paths.repository = paths.repository.canonicalize()?;
    if verification_only {
        if require_agnos_package {
            verify_agnos_package(&paths)?;
        } else {
            verified_package_identity(&paths.repository)?;
        }
        return Ok(());
    }
    paths.environment()?;
    let staging = paths.data.join("safe_staging");
    let delta_boot = openpilot_runtime_installer::transaction::requires_delta_boot(&staging)
        .unwrap_or_else(|error| {
            eprintln!("cannot inspect delta boot state: {error}");
            true
        });
    if !delta_boot {
        openpilot_update_notify::start_sender(&paths.repository);
    }
    fs::create_dir_all(&paths.temporary)?;
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }
    let mut signals = signal_hook::iterator::Signals::new([
        signal_hook::consts::SIGINT,
        signal_hook::consts::SIGTERM,
    ])?;
    let mut notice = None;
    if let Some(reason) = env::var_os(INSTALL_FAILURE).filter(|_| !delta_boot) {
        env::remove_var(INSTALL_FAILURE);
        let reason = reason.to_string_lossy().into_owned();
        match system::checkout_installed_pair(&paths) {
            Ok(commit) => {
                eprintln!("runtime install failed ({reason}); booting the installed runtime's commit {commit}");
                notice = Some(format!(
                    "Runtime update failed: {reason}\nstarting the installed version {}",
                    &commit[..7]
                ));
            }
            Err(error) => {
                eprintln!("installed runtime commit not restored: {error}");
                install_failure(&paths, &reason, &stopped);
                return Ok(());
            }
        }
    }
    let Some(lock) = acquire(&paths, &stopped)? else {
        if !stopped.load(Ordering::Relaxed) {
            recovery(&paths);
            wait(&stopped);
        }
        return Ok(());
    };
    // Recover mixed checkouts before starting executables from a generation
    // that may be the subject of the interrupted transaction.
    let early =
        delta_boot.then(|| overlay::activate(&paths.repository, &staging, require_agnos_package));
    if let Some(Err(e)) = &early {
        if openpilot_runtime_installer::transaction::delta_pending(&staging).unwrap_or(true) {
            delta_failure(&paths, &lock, e, &stopped);
            return Ok(());
        }
    }
    if delta_boot {
        openpilot_update_notify::start_sender(&paths.repository);
    }
    if matches!(early, Some(Ok(overlay::Outcome::Activated))) {
        if !openpilot_runtime_installer::transaction::own_runtime_descendants(&paths.repository)
            .is_empty()
        {
            system::stop_own_services(&paths.repository);
        }
        return exec_delta_relaunch(&paths, lock, &raw_args);
    }
    // One spinner for every step until the manager's UI, so no step leaves a
    // silent logo and the screen is not reinitialized between steps.
    let mut spinner = status(&paths, "Starting openpilot");
    if let Some(notice) = notice {
        spinner.update(&notice);
        pause(Duration::from_secs(5), &stopped);
    }
    if let Err(error) = system::cleanup_lfs(&paths) {
        eprintln!("git-lfs hook cleanup: {error}");
    }
    // Recovery before the update exchange: a prepared update that cannot be
    // installed must never leave the device without SSH and port 6999.
    if let Err(error) = system::enable_recovery_ssh(&paths) {
        eprintln!("recovery ssh: {error}");
    }
    if !delta_boot {
        recovery(&paths);
    }
    if !should_skip_update_check_banner(&paths, &staging, early.as_ref())
        && (staging.join("finalized").exists()
            || staging.join(".runtime-update-journal.json").exists())
    {
        // Checking a downloaded update hashes its whole runtime and checkout.
        spinner.update("Installing the update\nchecking the downloaded update");
    }
    let activated = match early
        .unwrap_or_else(|| overlay::activate(&paths.repository, &staging, require_agnos_package))
    {
        Ok(activated) => activated,
        Err(error) => {
            if openpilot_runtime_installer::transaction::delta_pending(&staging).unwrap_or(true) {
                drop(spinner);
                delta_failure(&paths, &lock, &error, &stopped);
                return Ok(());
            }
            // Keep booting the current checkout and its installed runtime.
            let reason = format!("Update not installed: {error}");
            eprintln!("{reason}");
            match openpilot_runtime_installer::transaction::reject(
                &paths.repository,
                &staging,
                &reason,
            ) {
                Ok(rejected) => eprintln!("prepared update moved to {}", rejected.display()),
                Err(error) => eprintln!("prepared update left in place: {error}"),
            }
            spinner.update(&format!("{reason}\nstarting the current version"));
            pause(Duration::from_secs(5), &stopped);
            overlay::Outcome::Unchanged
        }
    };
    if activated == overlay::Outcome::Activated {
        spinner.update("Installing the update\nstarting the new version");
        // The boot UI and recovery run from the previous checkout's runtime;
        // the new checkout's launcher starts its own.
        system::stop_own_services(&paths.repository);
        drop(spinner);
        if delta_boot {
            return exec_delta_relaunch(&paths, lock, &raw_args);
        }
        let temporary = tempfile::NamedTempFile::new_in(&paths.temporary)?;
        serde_json::to_writer(temporary.as_file(), &paths)?;
        let mut command = Command::new(paths.binary("openpilot-launch"));
        command
            .arg("--paths")
            .arg(temporary.path())
            .env_remove("CARROT_DELTA_BOOT")
            .env_remove(handoff::TRIAL_READY_ENV)
            .env_remove(handoff::UI_READY_ENV)
            .env_remove("AGNOS_VERSION")
            .current_dir(&paths.repository);
        if require_agnos_package {
            command.arg("--require-agnos-package");
        }
        handoff::run_locked_with_signals(command, &lock, &stopped, &mut signals)?;
        if on_trial(&paths) && !stopped.load(Ordering::Relaxed) {
            // launch_openpilot.sh returns to the previous checkout.
            return Err(Error::Configuration(
                "the updated checkout did not start".into(),
            ));
        }
        return Ok(());
    }
    if delta_boot {
        recovery(&paths);
    }
    spinner.update("Starting openpilot\nchecking the runtime package");
    let result = (|| {
        let package_digest = require_agnos_package
            .then(|| verify_agnos_package(&paths))
            .transpose()?;
        system::agnos(&paths, &stopped, &mut spinner)?;
        if stopped.load(Ordering::Relaxed) {
            return Ok(());
        }
        spinner.update("Starting openpilot\nchecking the clock");
        clock::prepare(&paths)?;
        ready(
            &paths,
            &lock,
            &stopped,
            &mut signals,
            package_digest,
            &mut spinner,
        )
    })();
    // The error screen draws its own UI.
    drop(spinner);
    lock.unlock()?;
    if let Err(error) = result {
        if on_trial(&paths) {
            // launch_openpilot.sh returns to the previous checkout.
            return Err(error);
        }
        error_screen(
            &paths,
            &format!("Native startup failed.\n\n{error}\n\nRecovery: port 6999"),
            &stopped,
        );
    }
    wait(&stopped);
    Ok(())
}

#[cfg(test)]
mod boot_fallback_tests {
    use super::{install_failure_message, model_boot_fallback};

    #[test]
    fn install_failure_screen_names_reason_and_recovery_ports() {
        let message = install_failure_message("network unavailable:\n retries exhausted");
        assert_eq!(
            message.lines().next(),
            Some("Runtime update failed: network unavailable: retries exhausted")
        );
        assert!(message.contains("port 6999") && message.contains("port 7000"));
        assert!(install_failure_message(&"x".repeat(500)).len() < 400);
        assert!(install_failure_message("").contains("unknown error"));
    }
    use std::{os::unix::process::ExitStatusExt, process::ExitStatus};

    #[test]
    fn model_smoke_timeout_allows_internal_manager_start() {
        let status = |code: i32| ExitStatus::from_raw(code << 8);
        assert!(!model_boot_fallback(status(0), false).unwrap());
        assert!(model_boot_fallback(status(0), true).unwrap());
        assert!(model_boot_fallback(status(75), false).unwrap());
        assert!(model_boot_fallback(status(1), false).unwrap());
    }
}

#[cfg(test)]
mod manager_cpu_tests {
    use super::*;
    use std::os::unix::ffi::OsStrExt;

    #[test]
    fn affinity_is_agnos_only_and_invalid_overrides_use_the_little_core_default() {
        let system = tempfile::tempdir().unwrap();
        let paths = Paths {
            system: system.path().to_owned(),
            ..Paths::default()
        };
        let manager = paths.binary("openpilot-manager");

        let command = manager_command(&paths, Some("0-5".into()));
        assert_eq!(command.get_program(), manager.as_os_str());
        assert_eq!(command.get_args().count(), 0);

        File::create(paths.system.join("AGNOS")).unwrap();
        let invalid = [
            "", " \t", "-p", "foo", "5-2", "0,,3", "0,", ",3", "0-", "-1", "+1", "0 -3", "0- 3",
            "0-1-3", "0-6:2", "8", "0-8", "255", "١",
        ];
        let invalid = invalid
            .into_iter()
            .map(OsStr::new)
            .chain([OsStr::from_bytes(b"\xff")]);
        for cpus in std::iter::once(None).chain(invalid.map(Some)) {
            assert_eq!(cpus.and_then(manager_cpu_list), None, "{cpus:?}");
            let command = manager_command(&paths, cpus.map(OsString::from));
            assert_eq!(command.get_program(), "taskset");
            assert_eq!(
                command.get_args().collect::<Vec<_>>(),
                [
                    "-c".as_ref(),
                    "--".as_ref(),
                    OsStr::new("0-3"),
                    manager.as_os_str()
                ],
                "{cpus:?}"
            );
        }
    }

    #[test]
    fn parses_trimmed_cpu_lists_and_agnos_core_boundaries() {
        for (input, expected) in [
            (" 0-5 ", "0-5"),
            ("\t0-3\n", "0-3"),
            ("0,1,2,3", "0,1,2,3"),
            ("0-3,5,7", "0-3,5,7"),
            ("0-7", "0-7"),
            ("7", "7"),
            ("7-7", "7-7"),
        ] {
            assert_eq!(manager_cpu_list(OsStr::new(input)), Some(expected));
        }
    }
}

#[cfg(test)]
mod manager_trial_tests {
    use super::*;
    use std::os::unix::net::UnixStream;

    fn setup_trial_fixture() -> (tempfile::TempDir, Paths, std::path::PathBuf) {
        let temp = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: temp.path().join("openpilot"),
            data: temp.path().into(),
            temporary: temp.path().join("tmp"),
            system: temp.path().join("system"),
        };
        fs::create_dir_all(paths.repository.join("rust")).unwrap();
        fs::create_dir_all(paths.data.join("params/d")).unwrap();
        fs::write(paths.data.join("params/d/IsOnroad"), "0").unwrap();
        fs::write(paths.data.join("params/d/IsEngaged"), "0").unwrap();
        let git = |args: &[&str]| {
            let out = Command::new("git")
                .current_dir(&paths.repository)
                .args([
                    "-c",
                    "user.name=fixture",
                    "-c",
                    "user.email=fixture@localhost",
                ])
                .args(args)
                .output()
                .unwrap();
            assert!(out.status.success());
            String::from_utf8(out.stdout).unwrap().trim().to_owned()
        };
        git(&["init", "-q"]);
        git(&["commit", "--allow-empty", "-qm", "release"]);
        let target = git(&["rev-parse", "HEAD"]);
        let staging = paths.data.join("safe_staging");
        fs::create_dir(&staging).unwrap();
        let marker = staging.join(".update-trial");
        fs::write(
            &marker,
            format!(
                "backup={}/old_openpilot.abc123\nprevious={}\ntarget={target}\n",
                staging.display(),
                "a".repeat(40)
            ),
        )
        .unwrap();
        (temp, paths, marker)
    }

    #[test]
    fn manager_stub() {
        let Some(socket) = env::var_os("DELTA_TEST_MANAGER_SOCKET") else {
            return;
        };
        assert_eq!(socket, "handshake");
        let mut stream =
            UnixStream::connect(env::var_os("CARROT_BOOT_LOCK_SOCKET").unwrap()).unwrap();
        let fd = openpilot_process_supervision::receive_boot_lock(&mut stream).unwrap();
        fd.unlock().unwrap();
        if let Some(unmet) = env::var_os("DELTA_TEST_UNMET") {
            let ready_path =
                std::path::PathBuf::from(env::var_os(handoff::TRIAL_READY_ENV).unwrap());
            fs::write(
                ready_path.with_file_name("trial-unmet"),
                unmet.as_encoded_bytes(),
            )
            .unwrap();
            fs::write(
                ready_path.with_file_name("trial-history"),
                b"t=0s boot lock not released\nt=1s holding stable 0s of 10s\n",
            )
            .unwrap();
        }
        let mut grandchild = None;
        if let Some(delay_ms) = env::var_os("DELTA_TEST_READY_DELAY_MS") {
            let delay = delay_ms.to_string_lossy().parse::<u64>().unwrap();
            thread::sleep(Duration::from_millis(delay));
            let ready_path = env::var_os(handoff::TRIAL_READY_ENV).unwrap();
            let ui_path = env::var_os(handoff::UI_READY_ENV).unwrap();
            assert_ne!(ready_path, ui_path);
            if env::var_os("DELTA_TEST_SPAWN_GRANDCHILD").is_some() {
                let child = Command::new("/bin/sh")
                    .args([
                        "-c",
                        "printf 'pid=%s\\nui_pid=%s\\n' \"$$\" \"$$\" > \"$1\"; exec sleep 30",
                        "sh",
                    ])
                    .arg(&ready_path)
                    .stdout(Stdio::null())
                    .stderr(Stdio::null())
                    .spawn()
                    .unwrap();
                grandchild = Some(child);
            } else {
                let pid = env::var("DELTA_TEST_READY_PID")
                    .ok()
                    .unwrap_or_else(|| std::process::id().to_string());
                let ui_pid = env::var("DELTA_TEST_READY_UI_PID")
                    .ok()
                    .unwrap_or_else(|| std::process::id().to_string());
                fs::write(&ready_path, format!("pid={pid}\nui_pid={ui_pid}\n")).unwrap();
            }
        }
        let sleep_ms = env::var("DELTA_TEST_MANAGER_MS")
            .ok()
            .and_then(|value| value.parse::<u64>().ok())
            .unwrap_or(500);
        thread::sleep(Duration::from_millis(sleep_ms));
        if let Some(mut child) = grandchild {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    #[test]
    fn trial_confirms_immediately_on_matching_ready_signal() {
        let (temp, paths, marker) = setup_trial_fixture();
        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "100")
            .env("DELTA_TEST_MANAGER_MS", "600")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let started = Instant::now();
        let mut confirmed_at = None;
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_secs(5));
        let status = handoff::run_with_trial(
            manager,
            &file,
            &stopped,
            None,
            true,
            |child, trial_paths| {
                let action = watch(child, trial_paths);
                if confirmed_at.is_none() && !marker.exists() {
                    confirmed_at = Some(started.elapsed());
                }
                action
            },
        )
        .unwrap();
        assert!(status.success());
        assert!(!marker.exists(), "trial marker should be retired");
        let confirmed_at = confirmed_at.expect("trial should confirm before manager exits");
        assert!(
            confirmed_at < Duration::from_secs(3),
            "expected early confirmation, took {confirmed_at:?}"
        );
    }

    #[test]
    fn trial_aborts_when_health_timeout_expires_without_signal() {
        let (temp, paths, marker) = setup_trial_fixture();
        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_MANAGER_MS", "5000")
            .env("DELTA_TEST_UNMET", "UI first frame missing (ui pid 101)\n")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(300));
        let err = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            watch(child, tp)
        })
        .unwrap_err();
        assert!(
            err.to_string().contains(
                "did not become healthy within 0 seconds; last unmet: UI first frame missing (ui pid 101)"
            ),
            "unexpected error: {err}"
        );
        assert_eq!(
            fs::read_to_string(paths.data.join(TRIAL_HISTORY_KEPT)).unwrap(),
            "t=0s boot lock not released\nt=1s holding stable 0s of 10s\n",
            "the timeline outlives the trial's temporary directory"
        );
        assert!(
            marker.exists(),
            "trial marker must remain so launch_openpilot.sh triggers rollback"
        );
    }

    #[test]
    fn trial_timeout_reason_names_the_bounded_last_unmet_condition() {
        let temp = tempfile::tempdir().unwrap();
        let ready = temp.path().join("trial-ready");
        let plain = "update trial did not become healthy within 120 seconds";
        assert_eq!(trial_timeout_reason(TRIAL_HEALTH_TIMEOUT, &ready), plain);
        fs::write(temp.path().join("trial-unmet"), "  \n").unwrap();
        assert_eq!(trial_timeout_reason(TRIAL_HEALTH_TIMEOUT, &ready), plain);
        fs::write(
            temp.path().join("trial-unmet"),
            format!("pandad not running\n{}", "z".repeat(1000)),
        )
        .unwrap();
        let reason = trial_timeout_reason(TRIAL_HEALTH_TIMEOUT, &ready);
        let unmet = reason
            .strip_prefix(&format!("{plain}; last unmet: "))
            .unwrap();
        assert!(unmet.starts_with("pandad not running z"));
        assert_eq!(unmet.chars().count(), TRIAL_UNMET_LIMIT as usize);
    }

    #[test]
    fn trial_ignores_mismatched_pid_dead_ui_pid_and_stale_files() {
        let (temp, paths, marker) = setup_trial_fixture();
        let stale = temp.path().join("stale-trial-ready");
        fs::write(
            &stale,
            format!(
                "pid={}\nui_pid={}\n",
                std::process::id(),
                std::process::id()
            ),
        )
        .unwrap();
        assert!(trial_ready_live(&stale, std::process::id()));
        assert!(!trial_ready_live(&stale, std::process::id() + 1));

        // Dead UI PID, missing ui_pid, or ui_pid=0 must all be rejected.
        fs::write(
            &stale,
            format!("pid={}\nui_pid=999999999\n", std::process::id()),
        )
        .unwrap();
        assert!(!trial_ready_live(&stale, std::process::id()));
        fs::write(&stale, format!("pid={}\n", std::process::id())).unwrap();
        assert!(!trial_ready_live(&stale, std::process::id()));
        fs::write(&stale, format!("pid={}\nui_pid=0\n", std::process::id())).unwrap();
        assert!(!trial_ready_live(&stale, std::process::id()));

        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "50")
            .env("DELTA_TEST_READY_UI_PID", "999999999")
            .env("DELTA_TEST_MANAGER_MS", "3000")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(300));
        let err = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            watch(child, tp)
        })
        .unwrap_err();
        assert!(err.to_string().contains("did not become healthy"));
        assert!(marker.exists());
    }

    #[test]
    fn trial_confirms_when_ready_written_by_grandchild_descendant() {
        let (temp, paths, marker) = setup_trial_fixture();
        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "100")
            .env("DELTA_TEST_SPAWN_GRANDCHILD", "1")
            .env("DELTA_TEST_MANAGER_MS", "800")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let started = Instant::now();
        let mut confirmed_at = None;
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_secs(5));
        let status = handoff::run_with_trial(
            manager,
            &file,
            &stopped,
            None,
            true,
            |child, trial_paths| {
                let action = watch(child, trial_paths);
                if confirmed_at.is_none() && !marker.exists() {
                    confirmed_at = Some(started.elapsed());
                }
                action
            },
        )
        .unwrap();
        assert!(status.success());
        assert!(
            !marker.exists(),
            "trial marker should be retired when grandchild writes trial-ready"
        );
        let confirmed_at = confirmed_at.expect("trial should confirm before manager exits");
        assert!(
            confirmed_at < Duration::from_secs(3),
            "expected early confirmation, took {confirmed_at:?}"
        );
    }

    #[test]
    fn trial_rejects_unrelated_live_pid() {
        let (temp, paths, marker) = setup_trial_fixture();
        let mut unrelated = Command::new("sleep")
            .arg("30")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let unrelated_pid = unrelated.id();

        let ready_file = temp.path().join("unrelated-trial-ready");
        fs::write(
            &ready_file,
            format!("pid={unrelated_pid}\nui_pid={unrelated_pid}\n"),
        )
        .unwrap();
        assert!(
            trial_ready_live(&ready_file, std::process::id()),
            "direct child PID must be accepted"
        );
        // Spawn a second independent sibling to serve as an unrelated child_pid.
        let mut other_sibling = Command::new("sleep")
            .arg("30")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        assert!(
            !trial_ready_live(&ready_file, other_sibling.id()),
            "unrelated live sibling PID must be rejected"
        );
        let _ = other_sibling.kill();
        let _ = other_sibling.wait();

        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "50")
            .env("DELTA_TEST_READY_PID", unrelated_pid.to_string())
            .env("DELTA_TEST_READY_UI_PID", unrelated_pid.to_string())
            .env("DELTA_TEST_MANAGER_MS", "3000")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(300));
        let err = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            watch(child, tp)
        })
        .unwrap_err();
        let _ = unrelated.kill();
        let _ = unrelated.wait();
        assert!(err.to_string().contains("did not become healthy"));
        assert!(marker.exists());
    }

    #[test]
    fn trial_defers_on_clean_early_manager_exit() {
        let (temp, paths, marker) = setup_trial_fixture();
        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_MANAGER_MS", "150")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_secs(5));
        let status = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            watch(child, tp)
        })
        .unwrap();
        assert!(status.success());
        assert!(
            marker.exists(),
            "clean early exit should leave trial marker for the next boot"
        );
    }

    #[test]
    fn engaged_defers_both_timeout_and_confirm_io() {
        let (temp, paths, marker) = setup_trial_fixture();
        fs::create_dir_all(paths.data.join("params/d")).unwrap();
        let onroad = paths.data.join("params/d/IsOnroad");
        fs::write(&onroad, "1").unwrap();
        fs::write(paths.data.join("params/d/IsEngaged"), "1").unwrap();

        // Fail-closed on non-NotFound read error (IsOnroad is a directory).
        let err_temp = tempfile::tempdir().unwrap();
        let err_paths = Paths {
            data: err_temp.path().into(),
            ..paths.clone()
        };
        fs::create_dir_all(err_paths.data.join("params/d/IsOnroad")).unwrap();
        assert!(!is_confirmed_offroad(&err_paths));

        // Missing IsOnroad (NotFound) must fail closed (false).
        let missing_temp = tempfile::tempdir().unwrap();
        let missing_paths = Paths {
            data: missing_temp.path().into(),
            ..paths.clone()
        };
        assert!(!is_confirmed_offroad_with_prefix(
            &missing_paths,
            Err(env::VarError::NotPresent)
        ));

        // OPENPILOT_PREFIX uses <data>/params/<prefix>/IsOnroad (matching params/src/lib.rs:92,119)
        // and fails closed on NotFound, "1", wrong layout (<prefix>/d/IsOnroad), or invalid prefix.
        let pfx_temp = tempfile::tempdir().unwrap();
        let pfx_paths = Paths {
            data: pfx_temp.path().into(),
            ..paths.clone()
        };
        fs::create_dir_all(pfx_paths.data.join("params/car1/d")).unwrap();
        assert!(!is_confirmed_offroad_with_prefix(
            &pfx_paths,
            Ok("car1".into())
        ));
        fs::write(pfx_paths.data.join("params/car1/d/IsOnroad"), "0").unwrap();
        assert!(!is_confirmed_offroad_with_prefix(
            &pfx_paths,
            Ok("car1".into())
        ));
        fs::write(pfx_paths.data.join("params/car1/IsOnroad"), "1").unwrap();
        assert!(!is_confirmed_offroad_with_prefix(
            &pfx_paths,
            Ok("car1".into())
        ));
        fs::write(pfx_paths.data.join("params/car1/IsOnroad"), "0").unwrap();
        assert!(is_confirmed_offroad_with_prefix(
            &pfx_paths,
            Ok("car1".into())
        ));
        assert!(!is_confirmed_offroad_with_prefix(
            &pfx_paths,
            Ok("../escape".into())
        ));

        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            // Writes ready at 100ms while engaged, stays alive past 250ms timeout.
            .env("DELTA_TEST_READY_DELAY_MS", "100")
            .env("DELTA_TEST_MANAGER_MS", "600")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let started = Instant::now();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(250));
        let status = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            let action = watch(child, tp);
            // While engaged (first 350ms), marker must NOT be confirmed (no heavy I/O).
            if started.elapsed() < Duration::from_millis(350) {
                assert!(marker.exists(), "confirm_trial must not run while engaged");
            }
            action
        })
        .unwrap();
        assert!(
            status.success(),
            "manager must not be aborted while engaged"
        );
        assert!(
            marker.exists(),
            "trial marker must remain deferred while vehicle stays engaged"
        );
    }

    #[test]
    fn engaged_records_a_healthy_delta_trial_and_disengaging_finishes_it_onroad() {
        let (temp, paths, marker) = setup_trial_fixture();
        let onroad = paths.data.join("params/d/IsOnroad");
        fs::write(&onroad, "1").unwrap();
        fs::write(paths.data.join("params/d/IsEngaged"), "1").unwrap();
        let nonce = "abc123def456";
        let (previous, target) = ("a".repeat(40), "b".repeat(40));
        let store = paths.repository.join("rust/.runtime-packages");
        let generation = |sha: &str, suffix: &str| format!("gen-{sha}-{}-{suffix}", "c".repeat(64));
        let (old, new) = (generation(&previous, "old"), generation(&target, nonce));
        for name in [old.as_str(), new.as_str(), ".pins"] {
            fs::create_dir_all(store.join(name)).unwrap();
        }
        std::os::unix::fs::symlink(
            std::path::Path::new(".runtime-packages").join(&new),
            paths.repository.join("rust/.runtime-active"),
        )
        .unwrap();
        let delta = marker.with_file_name("delta").join(nonce);
        fs::create_dir_all(delta.join("backup")).unwrap();
        let journal = delta.join("journal.json");
        fs::write(
            &journal,
            serde_json::json!({
                "state": "TRIAL", "nonce": nonce, "previous": previous, "target": target,
                "old_gen": old, "new_gen": new, "attempt": 1,
                "git_tx_active": false, "lock_paths": [],
            })
            .to_string(),
        )
        .unwrap();
        fs::write(
            delta.join("plan.json"),
            serde_json::json!({
                "schema": 1, "nonce": nonce, "previous": previous, "target": target,
                "branch": null, "tracking": null, "old_gen": old, "new_gen": new,
                "entries": [], "need_bytes": 0,
            })
            .to_string(),
        )
        .unwrap();
        fs::write(
            &marker,
            format!(
                "mode=delta\nnonce={nonce}\nbackup=delta/{nonce}\nprevious={previous}\ntarget={target}\n"
            ),
        )
        .unwrap();

        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "50")
            .env("DELTA_TEST_MANAGER_MS", "2000")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(250));
        let mut healthy_at: Option<Instant> = None;
        let status = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            let action = watch(child, tp);
            match healthy_at {
                None if fs::read_to_string(&journal).is_ok_and(|j| j.contains("HEALTHY")) => {
                    healthy_at = Some(Instant::now());
                }
                // Longer than the trial timeout: a proven update is not aborted.
                Some(at) if at.elapsed() < Duration::from_millis(400) => {
                    assert!(delta.join("backup").is_dir() && store.join(&old).is_dir());
                    assert!(marker.exists());
                }
                Some(_) => fs::write(paths.data.join("params/d/IsEngaged"), "0").unwrap(),
                None => {}
            }
            action
        })
        .unwrap();
        assert!(status.success());
        assert!(healthy_at.is_some(), "driving must record HEALTHY");
        assert!(!marker.exists() && !delta.exists() && !store.join(&old).exists());
        assert!(store.join(&new).is_dir());
    }

    #[test]
    fn trial_confirm_does_not_block_past_deadline_when_package_lock_is_held() {
        let (temp, paths, marker) = setup_trial_fixture();
        let pkg_lock = File::create(paths.repository.join("rust/.runtime-install.lock")).unwrap();
        pkg_lock.lock().unwrap();

        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        let mut manager = Command::new(env::current_exe().unwrap());
        manager
            .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
            .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
            .env("DELTA_TEST_READY_DELAY_MS", "50")
            .env("DELTA_TEST_MANAGER_MS", "5000")
            .stdout(Stdio::null());
        file.lock().unwrap();
        let started = Instant::now();
        let mut watch = trial_watcher_with_timeout(&paths, Duration::from_millis(300));
        let err = handoff::run_with_trial(manager, &file, &stopped, None, true, |child, tp| {
            watch(child, tp)
        })
        .unwrap_err();
        drop(pkg_lock);
        assert!(err.to_string().contains("did not become healthy"));
        assert!(
            started.elapsed() < Duration::from_secs(3),
            "confirm_trial_until must not block past deadline: {:?}",
            started.elapsed()
        );
        assert!(marker.exists());
    }
}

#[cfg(test)]
mod p0_4_launcher_tests {
    use super::*;
    use std::io::Write;
    use std::os::unix::fs::PermissionsExt;
    use std::path::{Path, PathBuf};

    fn git(root: &Path, args: &[&str]) -> String {
        let out = Command::new("git")
            .args(["-c", "user.name=t", "-c", "user.email=t@t"])
            .args(args)
            .current_dir(root)
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap().trim().to_owned()
    }

    fn write_script(path: &Path, body: &str) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, body).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    }

    fn write_paths_json(temp: &Path, paths: &Paths) -> PathBuf {
        let p = temp.join("paths.json");
        fs::write(&p, serde_json::to_vec(paths).unwrap()).unwrap();
        p
    }

    #[test]
    fn launcher_test_child() {
        let mode = env::var("P04_TEST_MODE").unwrap_or_default();
        if mode == "process_child" {
            let req = env::var_os("P04_REQ_FILE").unwrap();
            openpilot_process_supervision::run_child(File::open(req).unwrap()).unwrap();
            return;
        }
        if mode == "handoff_child" {
            let log = PathBuf::from(env::var_os("P04_TEST_LOG").unwrap());
            let tag = env::var("P04_TEST_TAG").unwrap_or_else(|_| "HANDOFF".into());
            let mut stream = std::os::unix::net::UnixStream::connect(
                env::var_os("CARROT_BOOT_LOCK_SOCKET").unwrap(),
            )
            .unwrap();
            let fd = openpilot_process_supervision::receive_boot_lock(&mut stream).unwrap();
            fd.unlock().unwrap();
            let mut file = fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(&log)
                .unwrap();
            writeln!(file, "{tag}:PID={}", std::process::id()).unwrap();
            if env::var("P04_KILL_PARENT").as_deref() == Ok("1") {
                let ppid = rustix::process::getppid().unwrap();
                let _ = rustix::process::kill_process(ppid, rustix::process::Signal::TERM);
            }
            return;
        }
        let Some(paths_file) = env::var_os("P04_TEST_PATHS") else {
            return;
        };
        if mode == "exec_only" {
            let paths: Paths = serde_json::from_reader(File::open(&paths_file).unwrap()).unwrap();
            let lock = File::create(paths.lock()).unwrap();
            lock.lock().unwrap();
            let args = vec![
                std::ffi::OsString::from("--paths"),
                paths_file,
                std::ffi::OsString::from("--sentinel"),
                std::ffi::OsString::from("kept-arg"),
            ];
            let err = exec_delta_relaunch(&paths, lock, &args).unwrap_err();
            eprintln!("exec_delta_relaunch error: {err}");
            std::process::exit(99);
        }
        let args = vec![std::ffi::OsString::from("--paths"), paths_file];
        if let Err(err) = run_with_args(args) {
            eprintln!("launcher run_with_args error: {err}");
            std::process::exit(1);
        }
    }

    #[test]
    fn device_built_identity_uses_ring_sha256() {
        let temp = tempfile::tempdir().unwrap();
        let repo = temp.path().join("openpilot");
        fs::create_dir_all(repo.join("rust")).unwrap();
        fs::write(repo.join("rust/.device-built"), b"abc").unwrap();
        assert_eq!(
            verified_package_identity(&repo).unwrap(),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn exec_delta_relaunch_preserves_pid_argv_cwd_unlocks_lock_and_strips_env() {
        let temp = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: temp.path().join("openpilot"),
            data: temp.path().join("data"),
            temporary: temp.path().join("tmp"),
            system: temp.path().join("sys"),
        };
        fs::create_dir_all(paths.repository.join("rust/bin")).unwrap();
        fs::create_dir_all(&paths.data).unwrap();
        fs::create_dir_all(&paths.temporary).unwrap();
        fs::create_dir_all(&paths.system).unwrap();
        let log = temp.path().join("relaunch.log");
        let lock_path = paths.lock();
        write_script(
            &paths.binary("openpilot-launch"),
            &format!(
                "#!/bin/sh\nset -e\n{{ echo \"PID=$$\"; echo \"PWD=$(pwd)\"; echo \"ARGS=$*\"; echo \"DELTA=${{CARROT_DELTA_BOOT:-UNSET}}\"; echo \"SOCK=${{CARROT_BOOT_LOCK_SOCKET:-UNSET}}\"; echo \"AGNOS=${{AGNOS_VERSION:-UNSET}}\"; }} > \"{}\"\nflock -n \"{}\" true\n",
                log.display(),
                lock_path.display()
            ),
        );
        let paths_file = write_paths_json(temp.path(), &paths);
        let child = Command::new(env::current_exe().unwrap())
            .args([
                "--exact",
                "bootstrap::p0_4_launcher_tests::launcher_test_child",
                "--nocapture",
            ])
            .env("P04_TEST_PATHS", &paths_file)
            .env("P04_TEST_MODE", "exec_only")
            .env("CARROT_DELTA_BOOT", "1")
            .env("CARROT_BOOT_LOCK_SOCKET", "/tmp/fake.sock")
            .env("AGNOS_VERSION", "19.8-carrot-bt1")
            .spawn()
            .unwrap();
        let pid = child.id();
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success(), "{out:?}");
        let text = fs::read_to_string(&log).unwrap();
        assert!(text.contains(&format!("PID={pid}\n")), "{text}");
        assert!(
            text.contains(&format!(
                "PWD={}\n",
                paths.repository.canonicalize().unwrap().display()
            )),
            "{text}"
        );
        assert!(text.contains("--sentinel kept-arg"), "{text}");
        assert!(text.contains("DELTA=UNSET\n"), "{text}");
        assert!(text.contains("SOCK=UNSET\n"), "{text}");
        assert!(text.contains("AGNOS=UNSET\n"), "{text}");
    }

    fn setup_trial_fixture(
        temp: &Path,
        state: &str,
        write_trial_marker: bool,
        use_new_gen: bool,
    ) -> (Paths, PathBuf, String, String, String, String) {
        let paths = Paths {
            repository: temp.join("openpilot"),
            data: temp.join("data"),
            temporary: temp.join("tmp"),
            system: temp.join("sys"),
        };
        let staging = paths.data.join("safe_staging");
        fs::create_dir_all(paths.repository.join("rust/.runtime-packages/.pins")).unwrap();
        fs::create_dir_all(paths.repository.join("scripts")).unwrap();
        fs::create_dir_all(paths.repository.join("rust/tools")).unwrap();
        fs::create_dir_all(paths.data.join("params/d")).unwrap();
        fs::create_dir_all(&paths.temporary).unwrap();
        fs::create_dir_all(&paths.system).unwrap();
        fs::create_dir_all(&staging).unwrap();
        fs::write(paths.data.join("params/d/IsOnroad"), "0").unwrap();
        fs::write(paths.data.join("params/d/IsEngaged"), "0").unwrap();

        git(&paths.repository, &["init", "-q", "-b", "main"]);
        for name in [
            "launch_openpilot.sh",
            "scripts/runtime_rollback.sh",
            "rust/tools/ensure_runtime.sh",
        ] {
            write_script(&paths.repository.join(name), "#!/bin/sh\nexit 0\n");
        }
        fs::write(paths.repository.join("app.txt"), "v1\n").unwrap();
        git(&paths.repository, &["add", "."]);
        git(&paths.repository, &["commit", "-qm", "v1"]);
        let prev = git(&paths.repository, &["rev-parse", "HEAD"]);
        fs::write(paths.repository.join("app.txt"), "v2\n").unwrap();
        git(&paths.repository, &["add", "app.txt"]);
        git(&paths.repository, &["commit", "-qm", "v2"]);
        let target = git(&paths.repository, &["rev-parse", "HEAD"]);

        let nonce = "abcdef123456";
        let old_gen = format!("gen-{prev}-{}-old", "1".repeat(64));
        let new_gen = format!("gen-{target}-{}-{nonce}", "2".repeat(64));
        for g in [&old_gen, &new_gen] {
            fs::create_dir_all(
                paths
                    .repository
                    .join("rust/.runtime-packages")
                    .join(g)
                    .join("rust/bin"),
            )
            .unwrap();
        }
        let active_name = if use_new_gen { &new_gen } else { &old_gen };
        std::os::unix::fs::symlink(
            Path::new(".runtime-packages").join(active_name),
            paths.repository.join("rust/.runtime-active"),
        )
        .unwrap();
        std::os::unix::fs::symlink(
            Path::new(".runtime-active/rust/bin"),
            paths.repository.join("rust/bin"),
        )
        .unwrap();

        let delta_dir = staging.join("delta").join(nonce);
        fs::create_dir_all(delta_dir.join("backup/git")).unwrap();
        let plan = serde_json::json!({
            "schema": 1,
            "nonce": nonce,
            "previous": prev,
            "target": target,
            "branch": "main",
            "tracking": null,
            "old_gen": old_gen,
            "new_gen": new_gen,
            "entries": [],
            "need_bytes": 0,
        });
        fs::write(
            delta_dir.join("plan.json"),
            serde_json::to_vec(&plan).unwrap(),
        )
        .unwrap();
        let journal = serde_json::json!({
            "state": state,
            "nonce": nonce,
            "previous": prev,
            "target": target,
            "old_gen": old_gen,
            "new_gen": new_gen,
            "attempt": 0,
            "git_tx_active": false,
            "lock_paths": [],
        });
        fs::write(
            delta_dir.join("journal.json"),
            serde_json::to_vec(&journal).unwrap(),
        )
        .unwrap();
        if write_trial_marker {
            fs::write(
                staging.join(".update-trial"),
                format!("mode=delta\nnonce={nonce}\nbackup=delta/{nonce}\nprevious={prev}\ntarget={target}\n"),
            )
            .unwrap();
        }
        (paths, staging, prev, target, old_gen, new_gen)
    }

    #[test]
    fn delta_trial_banner_suppressed_only_when_unambiguously_active_trial() {
        let temp = tempfile::tempdir().unwrap();
        let (paths, staging, _, _, _, _) = setup_trial_fixture(temp.path(), "TRIAL", true, true);
        let unchanged = Ok(overlay::Outcome::Unchanged);
        let activated = Ok(overlay::Outcome::Activated);
        // Unambiguous TRIAL + early=Unchanged -> skip "checking the downloaded update"
        assert!(should_skip_update_check_banner(
            &paths,
            &staging,
            Some(&unchanged)
        ));
        // early=None or Activated -> do not skip
        assert!(!should_skip_update_check_banner(&paths, &staging, None));
        assert!(!should_skip_update_check_banner(
            &paths,
            &staging,
            Some(&activated)
        ));
        // Missing trial marker -> ambiguous -> do not skip
        fs::remove_file(staging.join(".update-trial")).unwrap();
        assert!(!should_skip_update_check_banner(
            &paths,
            &staging,
            Some(&unchanged)
        ));
    }

    #[test]
    fn delta_activated_reexec_skips_spinner_and_unchanged_trial_skips_update_check_text() {
        // Case A: TRIAL with old_gen active -> patch::boot switches to new_gen and returns Activated.
        // P0-4 must NOT start spinner or recovery before exec()ing new_gen's openpilot-launch!
        let temp = tempfile::tempdir().unwrap();
        let (paths, staging, _, target, old_gen, new_gen) =
            setup_trial_fixture(temp.path(), "TRIAL", true, false);
        let events = temp.path().join("events.log");
        let old_bin = paths
            .repository
            .join("rust/.runtime-packages")
            .join(&old_gen)
            .join("rust/bin");
        let new_bin = paths
            .repository
            .join("rust/.runtime-packages")
            .join(&new_gen)
            .join("rust/bin");
        let exe = env::current_exe().unwrap();
        for dir in [&old_bin, &new_bin] {
            write_script(
                &dir.join("openpilot-process-child"),
                &format!(
                    "#!/bin/sh\nP04_TEST_MODE=process_child P04_REQ_FILE=\"$1\" exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                    exe.display(),
                ),
            );
            write_script(
                &dir.join("openpilot-spinner"),
                &format!(
                    "#!/bin/sh\nwhile IFS= read -r line; do echo \"SPINNER:$line\" >> \"{}\"; done\n",
                    events.display()
                ),
            );
            write_script(
                &dir.join("openpilot-carrot-recovery"),
                &format!("#!/bin/sh\necho \"RECOVERY\" >> \"{}\"\n", events.display()),
            );
            write_script(&dir.join("openpilot-cweb-push"), "#!/bin/sh\nexit 0\n");
        }
        write_script(
            &new_bin.join("openpilot-launch"),
            &format!(
                "#!/bin/sh\necho \"NEW_LAUNCH:PID=$$:DELTA=${{CARROT_DELTA_BOOT:-UNSET}}\" >> \"{}\"\n",
                events.display()
            ),
        );
        let paths_file = write_paths_json(temp.path(), &paths);
        let child = Command::new(env::current_exe().unwrap())
            .args([
                "--exact",
                "bootstrap::p0_4_launcher_tests::launcher_test_child",
                "--nocapture",
            ])
            .env("P04_TEST_PATHS", &paths_file)
            .env("CARROT_DELTA_BOOT", "1")
            .spawn()
            .unwrap();
        let pid = child.id();
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success(), "{out:?}");
        let log = fs::read_to_string(&events).unwrap();
        assert!(
            log.contains(&format!("NEW_LAUNCH:PID={pid}:DELTA=UNSET")),
            "{log}"
        );
        assert!(
            !log.contains("SPINNER:"),
            "spinner ran before fast exec: {log}"
        );
        assert!(
            !log.contains("RECOVERY"),
            "recovery ran before fast exec: {log}"
        );

        // Case B: TRIAL already on new_gen (2nd boot) with finalized still present ->
        // early=Unchanged, spinner starts, recovery starts, NO "checking the downloaded update"!
        fs::remove_file(&events).unwrap();
        fs::create_dir_all(staging.join("finalized")).unwrap();
        fs::write(
            paths.repository.join("rust/.device-built"),
            target.as_bytes(),
        )
        .unwrap();
        let exe = env::current_exe().unwrap();
        write_script(
            &new_bin.join("openpilot-usbgpu-model"),
            "#!/bin/sh\nif [ \"$1\" = \"--present\" ]; then exit 1; fi\nexit 0\n",
        );
        write_script(
            &new_bin.join("openpilot-carrot-web-watchdog"),
            "#!/bin/sh\nexit 0\n",
        );
        write_script(
            &new_bin.join("openpilot-manager"),
            &format!(
                "#!/bin/sh\nP04_TEST_MODE=handoff_child P04_TEST_LOG=\"{}\" P04_TEST_TAG=MANAGER P04_KILL_PARENT=1 exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                events.display(),
                exe.display(),
            ),
        );
        let out = Command::new(env::current_exe().unwrap())
            .args([
                "--exact",
                "bootstrap::p0_4_launcher_tests::launcher_test_child",
                "--nocapture",
            ])
            .env("P04_TEST_PATHS", &paths_file)
            .env("CARROT_WEB_EXTERNAL", "0")
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        let log = fs::read_to_string(&events).unwrap();
        assert!(log.contains("SPINNER:Starting openpilot"), "{log}");
        assert!(!log.contains("checking the downloaded update"), "{log}");
        assert!(log.contains("RECOVERY"), "{log}");
        assert!(log.contains("MANAGER"), "{log}");
        assert_eq!(
            fs::read_to_string(paths.data.join("params/d/SshEnabled")).unwrap(),
            "1"
        );
    }

    #[test]
    fn delta_pending_error_enters_delta_failure_and_exec_failure_triggers_wrapper_rollback() {
        // 1. Pending delta error (APPLYING with corrupt/missing backup) -> delta_failure (:6999 + SSH + error screen).
        let temp = tempfile::tempdir().unwrap();
        let (paths, staging, _, _, _, new_gen) =
            setup_trial_fixture(temp.path(), "APPLYING", false, true);
        let delta_dir = staging.join("delta/abcdef123456");
        fs::write(delta_dir.join("backup/COMPLETE"), "1").unwrap();
        // Deliberately omit backup/git/index so rollback fails inside early activate.
        let events = temp.path().join("events.log");
        let bin = paths
            .repository
            .join("rust/.runtime-packages")
            .join(&new_gen)
            .join("rust/bin");
        let exe = env::current_exe().unwrap();
        write_script(
            &bin.join("openpilot-process-child"),
            &format!(
                "#!/bin/sh\nP04_TEST_MODE=process_child P04_REQ_FILE=\"$1\" exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                exe.display(),
            ),
        );
        write_script(
            &bin.join("openpilot-carrot-recovery"),
            &format!("#!/bin/sh\necho RECOVERY >> \"{}\"\n", events.display()),
        );
        write_script(
            &bin.join("openpilot-carrot-web-watchdog"),
            &format!("#!/bin/sh\necho WEB >> \"{}\"\n", events.display()),
        );
        write_script(&bin.join("openpilot-carrot-server"), "#!/bin/sh\nexit 0\n");
        write_script(
            &bin.join("openpilot-startup-recovery"),
            &format!(
                "#!/bin/sh\nsleep 0.1\necho \"ERRSCREEN:$*\" >> \"{}\"\nkill -TERM $PPID 2>/dev/null || true\n",
                events.display()
            ),
        );
        write_script(
            &bin.join("openpilot-text-window"),
            &format!(
                "#!/bin/sh\necho \"TEXTWIN:$*\" >> \"{}\"\nkill -TERM $PPID 2>/dev/null || true\n",
                events.display()
            ),
        );
        let paths_file = write_paths_json(temp.path(), &paths);
        let out = Command::new(env::current_exe().unwrap())
            .args([
                "--exact",
                "bootstrap::p0_4_launcher_tests::launcher_test_child",
                "--nocapture",
            ])
            .env("P04_TEST_PATHS", &paths_file)
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        let log = fs::read_to_string(&events).unwrap();
        assert!(log.contains("RECOVERY"), "{log}");
        assert!(log.contains("WEB"), "{log}");
        assert_eq!(
            fs::read_to_string(paths.data.join("params/d/SshEnabled")).unwrap(),
            "1"
        );

        // 2. Real launch_openpilot.sh wrapper invokes scripts/runtime_rollback.sh --auto on non-zero exit during trial.
        let wrap = tempfile::tempdir().unwrap();
        let wrap_root = wrap.path().join("openpilot");
        let wrap_staging = wrap.path().join("safe_staging");
        fs::create_dir_all(wrap_root.join("rust/bin")).unwrap();
        fs::create_dir_all(wrap_root.join("scripts")).unwrap();
        fs::create_dir_all(&wrap_staging).unwrap();
        let src_launch = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../launch_openpilot.sh");
        fs::copy(&src_launch, wrap_root.join("launch_openpilot.sh")).unwrap();
        let rb_log = wrap.path().join("rollback.log");
        write_script(
            &wrap_root.join("scripts/runtime_rollback.sh"),
            &format!(
                "#!/bin/sh\necho \"ROLLBACK:$*\" > \"{}\"\n",
                rb_log.display()
            ),
        );
        write_script(
            &wrap_root.join("rust/bin/openpilot-launch"),
            "#!/bin/sh\nexit 42\n",
        );
        fs::write(wrap_staging.join(".update-trial"), "mode=delta\n").unwrap();
        let out = Command::new("bash")
            .arg(wrap_root.join("launch_openpilot.sh"))
            .output()
            .unwrap();
        assert_eq!(out.status.code(), Some(42), "{out:?}");
        let rb = fs::read_to_string(&rb_log).unwrap();
        assert!(rb.contains("ROLLBACK:--auto"), "{rb}");
        assert!(rb.contains("exit 42"), "{rb}");
    }

    #[test]
    fn non_delta_overlay_activation_uses_handoff_not_fast_delta_exec() {
        let temp = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: temp.path().join("openpilot"),
            data: temp.path().join("data"),
            temporary: temp.path().join("tmp"),
            system: temp.path().join("sys"),
        };
        let staging = paths.data.join("safe_staging");
        let finalized = staging.join("finalized");
        fs::create_dir_all(paths.repository.join("rust/bin")).unwrap();
        fs::create_dir_all(finalized.join("rust/bin")).unwrap();
        fs::create_dir_all(&paths.temporary).unwrap();
        fs::create_dir_all(&paths.system).unwrap();
        git(&paths.repository, &["init", "-q"]);
        git(&paths.repository, &["commit", "--allow-empty", "-qm", "v1"]);
        // Touch .overlay_init AFTER .git so overlay::activate accepts it.
        std::thread::sleep(Duration::from_millis(20));
        fs::write(paths.repository.join(".overlay_init"), "1").unwrap();
        fs::write(finalized.join(".overlay_consistent"), "1").unwrap();
        let events = temp.path().join("events.log");
        write_script(
            &paths.repository.join("rust/bin/openpilot-spinner"),
            &format!(
                "#!/bin/sh\nwhile IFS= read -r line; do echo \"SPINNER:$line\" >> \"{}\"; done\n",
                events.display()
            ),
        );
        write_script(
            &paths.repository.join("rust/bin/openpilot-carrot-recovery"),
            "#!/bin/sh\nexit 0\n",
        );
        let exe = env::current_exe().unwrap();
        write_script(
            &finalized.join("rust/bin/openpilot-launch"),
            &format!(
                "#!/bin/sh\nP04_TEST_MODE=handoff_child P04_TEST_LOG=\"{}\" P04_TEST_TAG=HANDOFF exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                events.display(),
                exe.display(),
            ),
        );
        let paths_file = write_paths_json(temp.path(), &paths);
        let child = Command::new(env::current_exe().unwrap())
            .args([
                "--exact",
                "bootstrap::p0_4_launcher_tests::launcher_test_child",
                "--nocapture",
            ])
            .env("P04_TEST_PATHS", &paths_file)
            .spawn()
            .unwrap();
        let parent_pid = child.id();
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success(), "{out:?}");
        let log = fs::read_to_string(&events).unwrap();
        assert!(log.contains("SPINNER:Starting openpilot"), "{log}");
        assert!(log.contains("HANDOFF:PID="), "{log}");
        assert!(
            !log.contains(&format!("HANDOFF:PID={parent_pid}:")),
            "non-delta must spawn child handoff, not exec in same PID: {log}"
        );
    }

    #[test]
    fn egpu_boot_local_checks_fallback_and_shared_deadline_reach_manager() {
        use std::os::unix::process::ExitStatusExt;
        assert!(!model_boot_fallback(std::process::ExitStatus::from_raw(0), false).unwrap());
        assert!(model_boot_fallback(std::process::ExitStatus::from_raw(0), true).unwrap());
        assert!(model_boot_fallback(std::process::ExitStatus::from_raw(75 << 8), false).unwrap());
        assert!(model_boot_fallback(std::process::ExitStatus::from_raw(76 << 8), false).unwrap());
        assert!(model_boot_fallback(std::process::ExitStatus::from_raw(1 << 8), false).unwrap());

        let run_case = |helper_script: Option<&str>, hold_lock: bool, limit: Duration| -> (String, Duration) {
            let temp = tempfile::tempdir().unwrap();
            let paths = Paths {
                repository: temp.path().join("openpilot"),
                data: temp.path().join("data"),
                temporary: temp.path().join("tmp"),
                system: temp.path().join("sys"),
            };
            fs::create_dir_all(paths.repository.join("rust/bin")).unwrap();
            fs::create_dir_all(&paths.data).unwrap();
            fs::create_dir_all(&paths.temporary).unwrap();
            fs::create_dir_all(paths.system.join("sys/bus/usb/devices")).unwrap();
            git(&paths.repository, &["init", "-q"]);
            let _ = git(&paths.repository, &["commit", "--allow-empty", "-qm", "v1"]);
            let events = temp.path().join("events.log");
            if let Some(script) = helper_script {
                write_script(
                    &paths.repository.join("rust/bin/openpilot-usbgpu-model"),
                    &script.replace("EVENTS_LOG", &events.display().to_string()),
                );
            }
            let exe = env::current_exe().unwrap();
            write_script(
                &paths.repository.join("rust/bin/openpilot-manager"),
                &format!(
                    "#!/bin/sh\necho \"MANAGER:STARTUP_FAILED=${{CARROT_BIG_MODEL_STARTUP_FAILED:-}}\" >> \"{}\"\nP04_TEST_MODE=handoff_child P04_TEST_LOG=\"{}\" P04_TEST_TAG=MANAGER_LOCK exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                    events.display(),
                    events.display(),
                    exe.display(),
                ),
            );
            write_script(
                &paths.repository.join("rust/bin/openpilot-spinner"),
                "#!/bin/sh\ncat >/dev/null\n",
            );
            write_script(
                &paths.repository.join("rust/bin/openpilot-process-child"),
                &format!(
                    "#!/bin/sh\nP04_TEST_MODE=process_child P04_REQ_FILE=\"$1\" exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                    exe.display(),
                ),
            );
            let head = git(&paths.repository, &["rev-parse", "HEAD"]);
            let manifest = serde_json::json!({
                "schema": 1,
                "source_commit": head,
                "agnos_version": "19.8-carrot-bt1",
                "files": [],
            });
            fs::write(
                paths.repository.join("rust/runtime-manifest.json"),
                serde_json::to_vec(&manifest).unwrap(),
            )
            .unwrap();
            let digest = "0".repeat(64);
            let boot_lock = File::create(paths.temporary.join("boot.lock")).unwrap();
            let _update_lock = if hold_lock {
                let lock = fs::OpenOptions::new()
                    .write(true)
                    .create(true)
                    .truncate(false)
                    .open(paths.temporary.join("big_model_update.lock"))
                    .unwrap();
                lock.try_lock().unwrap();
                Some(lock)
            } else {
                None
            };
            let stopped = AtomicBool::new(false);
            let mut signals = signal_hook::iterator::Signals::new([
                signal_hook::consts::SIGTERM,
                signal_hook::consts::SIGINT,
            ])
            .unwrap();
            let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
                paths.binary("openpilot-spinner"),
                paths.repository.clone(),
            );
            let started = Instant::now();
            ready_with_model_limit(
                &paths,
                &boot_lock,
                &stopped,
                &mut signals,
                Some(digest),
                &mut spinner,
                limit,
            )
            .unwrap();
            let elapsed = started.elapsed();
            (fs::read_to_string(&events).unwrap(), elapsed)
        };

        // 1. Local boot checks only (never --prepare-for-startup before manager);
        // integrity failure (76), timeout (75), generic error (1) fall back; 0 succeeds.
        for (boot_rc, expect_fallback) in [(0, ""), (75, "1"), (76, "1"), (1, "1")] {
            let script = format!(
                "#!/bin/sh\necho \"MODEL:$*\" >> \"EVENTS_LOG\"\ncase \"$1\" in\n  --freeze-boot|--present) exit 0 ;;\n  --boot) exit {boot_rc} ;;\n  *) exit 0 ;;\nesac\n"
            );
            let (log, _) = run_case(Some(&script), false, Duration::from_secs(5));
            assert!(
                !log.contains("--prepare-for-startup"),
                "boot must defer downloads to background instead of running --prepare-for-startup: {log}"
            );
            assert!(
                log.lines()
                    .any(|line| line.contains("MODEL:--boot") && line.contains("--local-only")),
                "boot check must pass --local-only to openpilot-usbgpu-model: {log}"
            );
            assert!(
                log.contains(&format!("MANAGER:STARTUP_FAILED={expect_fallback}\n")),
                "boot_rc={boot_rc} expected STARTUP_FAILED={expect_fallback:?}, got:\n{log}"
            );
        }

        // 2. Lock contention falls back to internal model within the shared deadline and enters manager.
        let (log, elapsed) = run_case(
            Some("#!/bin/sh\necho \"MODEL:$*\" >> \"EVENTS_LOG\"\nexit 0\n"),
            true,
            Duration::from_millis(300),
        );
        assert!(elapsed < Duration::from_secs(2), "lock contention exceeded budget: {elapsed:?}");
        assert!(log.contains("MANAGER:STARTUP_FAILED=1\n"), "missing manager entry: {log}");
        assert!(!log.contains("MODEL:--boot"), "budget exhaustion on lock must skip --boot: {log}");

        // 3. Slow --boot is terminated within the shared deadline and enters manager on internal model.
        let (log, elapsed) = run_case(
            Some("#!/bin/sh\necho \"MODEL:$*\" >> \"EVENTS_LOG\"\nif [ \"$1\" = \"--boot\" ]; then sleep 10; fi\nexit 0\n"),
            false,
            Duration::from_millis(350),
        );
        assert!(elapsed < Duration::from_secs(2), "slow --boot exceeded budget: {elapsed:?}");
        assert!(log.contains("MANAGER:STARTUP_FAILED=1\n"), "missing manager entry: {log}");

        // 4. Missing openpilot-usbgpu-model helper binary falls back instead of aborting boot.
        let (log, _) = run_case(None, false, Duration::from_secs(2));
        assert!(log.contains("MANAGER:STARTUP_FAILED=1\n"), "missing helper must enter manager: {log}");
    }

    #[test]
    fn ready_spinner_handoff_timing_and_guards() {
        let setup = |spinner_script: Option<&str>, boot_rc: i32| {
            let temp = tempfile::tempdir().unwrap();
            let paths = Paths {
                repository: temp.path().join("openpilot"),
                data: temp.path().join("data"),
                temporary: temp.path().join("tmp"),
                system: temp.path().join("sys"),
            };
            fs::create_dir_all(paths.repository.join("rust/bin")).unwrap();
            fs::create_dir_all(&paths.data).unwrap();
            fs::create_dir_all(&paths.temporary).unwrap();
            fs::create_dir_all(&paths.system).unwrap();
            git(&paths.repository, &["init", "-q"]);
            let _ = git(&paths.repository, &["commit", "--allow-empty", "-qm", "v1"]);
            let events = temp.path().join("events.log");
            let spinner_pid = temp.path().join("spinner.pid");
            let exe = env::current_exe().unwrap();
            write_script(
                &paths.repository.join("rust/bin/openpilot-usbgpu-model"),
                &format!(
                    "#!/bin/sh\nif [ \"$1\" = \"--boot\" ]; then exit {boot_rc}; fi\nif [ \"$1\" = \"--present\" ]; then exit 1; fi\nexit 0\n"
                ),
            );
            write_script(
                &paths.repository.join("rust/bin/openpilot-manager"),
                &format!(
                    "#!/bin/sh\nnow=$(date +%s%3N)\nalive=0\nif [ -f \"{pid}\" ] && kill -0 \"$(cat \"{pid}\")\" 2>/dev/null; then alive=1; fi\necho \"MANAGER:$now:SPINNER_ALIVE=$alive:FAILED=${{CARROT_BIG_MODEL_STARTUP_FAILED:-}}\" >> \"{ev}\"\nP04_TEST_MODE=handoff_child P04_TEST_LOG=\"{ev}\" P04_TEST_TAG=MANAGER_LOCK exec \"{exe}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                    pid = spinner_pid.display(),
                    ev = events.display(),
                    exe = exe.display(),
                ),
            );
            if let Some(script) = spinner_script {
                write_script(&paths.repository.join("rust/bin/openpilot-spinner"), script);
            }
            write_script(
                &paths.repository.join("rust/bin/openpilot-process-child"),
                &format!(
                    "#!/bin/sh\nP04_TEST_MODE=process_child P04_REQ_FILE=\"$1\" exec \"{}\" --exact bootstrap::p0_4_launcher_tests::launcher_test_child --nocapture\n",
                    exe.display(),
                ),
            );
            let head = git(&paths.repository, &["rev-parse", "HEAD"]);
            let manifest = serde_json::json!({
                "schema": 1,
                "source_commit": head,
                "agnos_version": "19.8-carrot-bt1",
                "files": [],
            });
            fs::write(
                paths.repository.join("rust/runtime-manifest.json"),
                serde_json::to_vec(&manifest).unwrap(),
            )
            .unwrap();
            (temp, paths, events, spinner_pid)
        };

        let run_ready = |paths: &Paths, stopped: &AtomicBool| {
            let digest = "0".repeat(64);
            let lock = File::create(paths.temporary.join("boot.lock")).unwrap();
            let mut signals = signal_hook::iterator::Signals::new([
                signal_hook::consts::SIGTERM,
                signal_hook::consts::SIGINT,
            ])
            .unwrap();
            let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
                paths.binary("openpilot-spinner"),
                paths.repository.clone(),
            );
            ready(paths, &lock, stopped, &mut signals, Some(digest), &mut spinner).unwrap();
        };

        // 1. Normal boot: sends ready -> waits ~0.5s -> hides spinner BEFORE manager starts.
        {
            let (_tmp, paths, events, pid) = setup(None, 0);
            let script = format!(
                "#!/bin/sh\necho $$ > \"{}\"\nwhile IFS= read -r line; do\n  echo \"SPINNER:$(date +%s%3N):$line\" >> \"{}\"\ndone\n",
                pid.display(),
                events.display(),
            );
            write_script(&paths.repository.join("rust/bin/openpilot-spinner"), &script);
            let stopped = AtomicBool::new(false);
            run_ready(&paths, &stopped);
            let log = fs::read_to_string(&events).unwrap();
            let ready_ms: i64 = log
                .lines()
                .find(|l| l.contains("Starting openpilot: ready"))
                .expect("normal boot must send neutral boot ready")
                .split(':')
                .nth(1)
                .unwrap()
                .parse()
                .unwrap();
            assert!(
                !log.contains("USB eGPU model: ready"),
                "must not claim eGPU ready when device is absent: {log}"
            );
            let mgr_line = log
                .lines()
                .find(|l| l.starts_with("MANAGER:"))
                .expect("manager must run");
            assert!(
                mgr_line.contains("SPINNER_ALIVE=0"),
                "spinner must be hidden before manager starts: {log}"
            );
            let mgr_ms: i64 = mgr_line.split(':').nth(1).unwrap().parse().unwrap();
            let delta = mgr_ms - ready_ms;
            assert!(
                (450..=1200).contains(&delta),
                "expected ~500ms ready window before manager, got {delta}ms:\n{log}"
            );
        }

        // 2. Missing spinner binary: does not wait 0.5s.
        {
            let (_tmp, paths, events, _) = setup(None, 0);
            let stopped = AtomicBool::new(false);
            let t0 = Instant::now();
            run_ready(&paths, &stopped);
            let elapsed = t0.elapsed();
            assert!(
                elapsed < Duration::from_millis(400),
                "must not wait when spinner binary is absent, took {elapsed:?}"
            );
            let log = fs::read_to_string(&events).unwrap();
            assert!(log.contains("MANAGER:"), "{log}");
        }

        // 3. Stop signal during ready wait: exits immediately without starting manager.
        {
            let (_tmp, paths, events, pid) = setup(None, 0);
            let script = format!(
                "#!/bin/sh\necho $$ > \"{}\"\nwhile IFS= read -r line; do\n  echo \"SPINNER:$line\" >> \"{}\"\ndone\n",
                pid.display(),
                events.display(),
            );
            write_script(&paths.repository.join("rust/bin/openpilot-spinner"), &script);
            let stopped = std::sync::Arc::new(AtomicBool::new(false));
            let stopper = stopped.clone();
            let ev_clone = events.clone();
            let handle = std::thread::spawn(move || {
                let deadline = Instant::now() + Duration::from_secs(3);
                while Instant::now() < deadline {
                    if fs::read_to_string(&ev_clone)
                        .is_ok_and(|s| s.contains("Starting openpilot: ready"))
                    {
                        stopper.store(true, Ordering::Relaxed);
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(10));
                }
            });
            let t0 = Instant::now();
            run_ready(&paths, &stopped);
            let elapsed = t0.elapsed();
            handle.join().unwrap();
            let log = fs::read_to_string(&events).unwrap();
            assert!(
                log.contains("SPINNER:Starting openpilot: ready"),
                "expected ready before stop: {log}"
            );
            assert!(
                !log.contains("MANAGER:"),
                "must not start manager after stop: {log}"
            );
            assert!(
                elapsed < Duration::from_millis(550),
                "stop signal must abort wait promptly, took {elapsed:?}"
            );
        }

        // 4. Failure / fallback (boot_rc=76 -> startup_failed=true): no ready, no wait.
        {
            let (_tmp, paths, events, pid) = setup(None, 76);
            let script = format!(
                "#!/bin/sh\necho $$ > \"{}\"\nwhile IFS= read -r line; do\n  echo \"SPINNER:$line\" >> \"{}\"\ndone\n",
                pid.display(),
                events.display(),
            );
            write_script(&paths.repository.join("rust/bin/openpilot-spinner"), &script);
            let stopped = AtomicBool::new(false);
            let t0 = Instant::now();
            run_ready(&paths, &stopped);
            let elapsed = t0.elapsed();
            let log = fs::read_to_string(&events).unwrap();
            assert!(
                !log.contains("Starting openpilot: ready") && !log.contains("USB eGPU model: ready"),
                "failure must not send ready: {log}"
            );
            assert!(
                log.contains("SPINNER_ALIVE=0:FAILED=1"),
                "manager must receive FAILED=1 after spinner hidden: {log}"
            );
            assert!(
                elapsed < Duration::from_millis(500),
                "failure must not wait 0.5s, took {elapsed:?}"
            );
        }

        // 5. Pipe full (spinner never reads stdin): ready write fails with WouldBlock, no 0.5s wait.
        {
            let (_tmp, paths, events, pid) = setup(None, 0);
            let script = format!(
                "#!/bin/sh\necho $$ > \"{}\"\nexec sleep 30\n",
                pid.display(),
            );
            write_script(&paths.repository.join("rust/bin/openpilot-spinner"), &script);
            let stopped = AtomicBool::new(false);
            let digest = "0".repeat(64);
            let lock = File::create(paths.temporary.join("boot.lock")).unwrap();
            let mut signals = signal_hook::iterator::Signals::new([
                signal_hook::consts::SIGTERM,
                signal_hook::consts::SIGINT,
            ])
            .unwrap();
            let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
                paths.binary("openpilot-spinner"),
                paths.repository.clone(),
            );
            // Fill the non-blocking pipe completely (down to <2 bytes free) before ready() runs.
            let chunk = "x".repeat(900);
            for _ in 0..256 {
                if !spinner.try_update(&chunk) {
                    break;
                }
            }
            let mut filled = false;
            for _ in 0..1024 {
                if !spinner.try_update("x") {
                    filled = true;
                    break;
                }
            }
            assert!(filled, "expected stalled spinner pipe to fill completely");
            let t0 = Instant::now();
            ready(&paths, &lock, &stopped, &mut signals, Some(digest), &mut spinner).unwrap();
            let elapsed = t0.elapsed();
            let log = fs::read_to_string(&events).unwrap();
            assert!(
                log.contains("SPINNER_ALIVE=0"),
                "stalled spinner must still be hidden before manager: {log}"
            );
            assert!(
                elapsed < Duration::from_millis(350),
                "pipe-full ready write must not wait 0.5s, took {elapsed:?}"
            );
        }

        // 6. pause() sleeps only remaining time on final tick (no 25ms overshoot).
        {
            let stopped = AtomicBool::new(false);
            let t0 = Instant::now();
            pause(Duration::from_millis(30), &stopped);
            let elapsed = t0.elapsed();
            assert!(
                elapsed >= Duration::from_millis(28) && elapsed < Duration::from_millis(48),
                "pause(30ms) overshot: {elapsed:?}"
            );
        }

        // 7. Stale status.json with state=ready from previous boot + local boot check failure:
        // must never emit ready to spinner, and must pass FAILED=1 to manager.
        {
            let (_tmp, paths, events, pid) = setup(None, 0);
            fs::write(paths.system.join("TICI"), b"1").unwrap();
            let cache = paths.data.join("media/0/carrot/models");
            fs::create_dir_all(&cache).unwrap();
            fs::write(
                cache.join("status.json"),
                br#"{"schema_version":1,"state":"ready"}"#,
            )
            .unwrap();
            write_script(
                &paths.repository.join("rust/bin/openpilot-usbgpu-model"),
                "#!/bin/sh\ncase \"$1\" in\n  --freeze-boot|--present) exit 0 ;;\n  --boot) sleep 0.1; exit 1 ;;\n  *) exit 0 ;;\nesac\n",
            );
            let script = format!(
                "#!/bin/sh\necho $$ > \"{}\"\nwhile IFS= read -r line; do\n  echo \"SPINNER:$line\" >> \"{}\"\ndone\n",
                pid.display(),
                events.display(),
            );
            write_script(&paths.repository.join("rust/bin/openpilot-spinner"), &script);
            let stopped = AtomicBool::new(false);
            run_ready(&paths, &stopped);
            let log = fs::read_to_string(&events).unwrap();
            assert!(
                !log.contains("ready"),
                "stale status.json ready must never be forwarded during failing prepare:\n{log}"
            );
            assert!(
                log.contains("SPINNER_ALIVE=0:FAILED=1"),
                "manager must receive FAILED=1:\n{log}"
            );
        }
    }
}
