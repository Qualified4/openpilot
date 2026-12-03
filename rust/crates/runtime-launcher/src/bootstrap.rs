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

use crate::{handoff, overlay, package::Manifest, watchdog::Server, Error};
use std::{
    env,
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
    while !stopped.load(Ordering::Relaxed) && Instant::now() < until {
        thread::sleep(Duration::from_millis(25));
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

const TRIAL_MANAGER_RUN: Duration = Duration::from_secs(120);

fn on_trial(paths: &Paths) -> bool {
    openpilot_runtime_installer::transaction::trial_marker(&paths.repository).is_file()
}

fn trial_watcher(paths: &Paths) -> impl FnMut(&mut std::process::Child) + '_ {
    let mut trial = fs::read_to_string(openpilot_runtime_installer::transaction::trial_marker(
        &paths.repository,
    ))
    .ok();
    let mut deadline = None;
    let cleanup = paths.data.join("safe_staging/.legacy-cleanup-pending");
    let mut cleanup_at = cleanup.is_file().then(Instant::now);
    move |child| {
        if cleanup_at.is_some_and(|t| Instant::now() >= t) {
            cleanup_at =
                openpilot_runtime_installer::transaction::retry_legacy_cleanup(&paths.repository)
                    .unwrap_or(true)
                    .then(|| Instant::now() + Duration::from_secs(10));
        }
        if let Some(marker) = trial.as_deref().filter(|_| {
            Instant::now() >= *deadline.get_or_insert_with(|| Instant::now() + TRIAL_MANAGER_RUN)
        }) {
            match openpilot_runtime_installer::transaction::confirm_trial(
                &paths.repository,
                marker,
                || matches!(child.try_wait(), Ok(None)),
            ) {
                Ok(_) => {
                    trial = None;
                    cleanup_at = cleanup.is_file().then(Instant::now);
                }
                Err(e) => {
                    eprintln!("update trial: {e}");
                    deadline = Some(Instant::now() + Duration::from_secs(1));
                }
            }
        }
    }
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
        use sha2::Digest;
        return Ok(format!("{:x}", sha2::Sha256::digest(commit)));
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
        // EX_TEMPFAIL is reserved by openpilot-usbgpu-model --boot for a
        // bounded smoke timeout; use the existing internal-model startup path.
        Some(75) => Ok(true),
        _ => Err(Error::Configuration("native model readiness failed".into())),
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
    let mut startup_failed = model::prepare(paths, stopped, spinner)?;
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    // The boot smoke can take minutes on the first boot of a new runtime.
    spinner.update("USB eGPU model\nchecking the eGPU for this boot");
    let mut model = Command::new(paths.binary("openpilot-usbgpu-model"));
    model.env_remove("CARROT_BIG_MODEL_STARTUP_FAILED");
    if startup_failed {
        model.env("CARROT_BIG_MODEL_STARTUP_FAILED", "1");
    }
    model
        .args(["--boot", "--root"])
        .arg(&paths.repository)
        .arg("--devices")
        .arg(paths.system.join("sys/bus/usb/devices"))
        .arg("--identity-root")
        .arg(&paths.system)
        .current_dir(&paths.repository);
    let model_status = Server(model.spawn()?).finish(stopped)?;
    if !stopped.load(Ordering::Relaxed) {
        startup_failed = model_boot_fallback(model_status, startup_failed)?;
    }
    if stopped.load(Ordering::Relaxed) {
        return Ok(());
    }
    let capture = File::create(paths.temporary.join("launch_log"))?;
    let _ = Command::new("tmux")
        .args(["capture-pane", "-pq", "-S-1500"])
        .stdout(Stdio::from(capture))
        .status();
    model_update(paths)?;
    // The manager's UI needs the display; the logo shows until it draws.
    spinner.hide();
    let mut manager = if paths.system.join("AGNOS").is_file() {
        let mut command = Command::new("taskset");
        command
            .args(["-c", "0-5"])
            .arg(paths.binary("openpilot-manager"));
        command
    } else {
        Command::new(paths.binary("openpilot-manager"))
    };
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
    // An update on trial passes once its manager has run for two minutes; a
    // manager that stops before then is a failed start (see launch_openpilot.sh).
    let result = handoff::run(manager, lock, stopped, Some(signals), trial_watcher(paths));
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

pub fn main() -> Result<(), Error> {
    let mut paths = Paths::default();
    let mut verification_only = false;
    let mut require_agnos_package = false;
    let mut arguments = env::args_os().skip(1);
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
    if staging.join("finalized").exists() || staging.join(".runtime-update-journal.json").exists() {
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
            // The transaction is durable. Replace this process so it cannot
            // keep the retired generation's executable mapped during trial.
            // The normal entry point takes a fresh boot lock before any work.
            use std::os::unix::process::CommandExt;
            lock.unlock()?;
            drop(lock);
            return Err(Command::new(paths.binary("openpilot-launch"))
                .args(env::args_os().skip(1))
                .env_remove("CARROT_DELTA_BOOT")
                .env_remove("CARROT_BOOT_LOCK_SOCKET")
                .env_remove("AGNOS_VERSION")
                .current_dir(&paths.repository)
                .exec()
                .into());
        }
        let temporary = tempfile::NamedTempFile::new_in(&paths.temporary)?;
        serde_json::to_writer(temporary.as_file(), &paths)?;
        let mut command = Command::new(paths.binary("openpilot-launch"));
        command
            .arg("--paths")
            .arg(temporary.path())
            .env_remove("CARROT_DELTA_BOOT")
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
        assert!(model_boot_fallback(status(1), false).is_err());
    }
}

#[cfg(test)]
mod manager_trial_tests {
    use super::*;
    use std::os::unix::net::UnixStream;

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
        thread::sleep(Duration::from_secs(
            env::var("DELTA_TEST_MANAGER_SECONDS")
                .unwrap()
                .parse()
                .unwrap(),
        ));
    }

    #[test]
    #[ignore = "release qualification measures the actual 120-second window"]
    fn trial_requires_two_minutes_of_live_manager() {
        let temp = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: temp.path().join("openpilot"),
            data: temp.path().into(),
            temporary: temp.path().join("tmp"),
            system: temp.path().join("system"),
        };
        fs::create_dir_all(paths.repository.join("rust")).unwrap();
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
        let file = File::create(temp.path().join("lock")).unwrap();
        let stopped = AtomicBool::new(false);
        for seconds in [1, 122] {
            let mut manager = Command::new(env::current_exe().unwrap());
            manager
                .args(["--exact", "bootstrap::manager_trial_tests::manager_stub"])
                .env("DELTA_TEST_MANAGER_SOCKET", "handshake")
                .env("DELTA_TEST_MANAGER_SECONDS", seconds.to_string())
                .stdout(Stdio::null());
            file.lock().unwrap();
            let started = Instant::now();
            let mut elapsed = None;
            let mut watch = trial_watcher(&paths);
            let status = handoff::run(manager, &file, &stopped, None, |child| {
                watch(child);
                if elapsed.is_none() && !marker.exists() {
                    elapsed = Some(started.elapsed());
                }
            })
            .unwrap();
            assert!(status.success());
            if seconds == 1 {
                assert!(marker.exists());
            } else {
                let elapsed = elapsed.unwrap();
                assert!(elapsed >= TRIAL_MANAGER_RUN);
                eprintln!(
                    "Stable after {:.3}s with a live manager",
                    elapsed.as_secs_f64()
                );
            }
        }
    }
}
