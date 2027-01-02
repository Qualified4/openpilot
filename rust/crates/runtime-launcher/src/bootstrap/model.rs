//! Serialize selected-model local boot checks under a single shared deadline.
//! Downloads are deferred to the background `--ensure-if-egpu` updater.
use super::{model_boot_fallback, pause, Paths};
use crate::{
    watchdog::{Server, WaitOutcome},
    Error,
};
use std::{
    fs::OpenOptions,
    fs::TryLockError,
    process::{Command, ExitStatus},
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

/// Bounded wait before manager startup so a held lock, slow boot check, or
/// child shutdown never stalls booting onto the internal model past 20 s.
pub(super) const LIMIT: Duration = Duration::from_secs(20);

fn command(paths: &Paths, mode: &str) -> Command {
    let mut command = Command::new(paths.binary("openpilot-usbgpu-model"));
    command.arg(mode);
    if mode != "--present" {
        command.arg("--root").arg(&paths.repository);
    }
    command
        .arg("--devices")
        .arg(paths.system.join("sys/bus/usb/devices"))
        .env_remove("CARROT_BIG_MODEL_STARTUP_FAILED")
        .current_dir(&paths.repository);
    command
}

enum StepOutcome {
    Exited(ExitStatus),
    TimedOut,
    Stopped,
    SpawnFailed(std::io::Error),
}

fn run_step(
    mut cmd: Command,
    stopped: &AtomicBool,
    deadline: Instant,
) -> Result<StepOutcome, Error> {
    if stopped.load(Ordering::Relaxed) {
        return Ok(StepOutcome::Stopped);
    }
    if Instant::now() >= deadline {
        return Ok(StepOutcome::TimedOut);
    }
    let child = match cmd.spawn() {
        Ok(child) => child,
        Err(error) => return Ok(StepOutcome::SpawnFailed(error)),
    };
    match Server(child).finish_until(stopped, deadline)? {
        WaitOutcome::Exited(status) => Ok(StepOutcome::Exited(status)),
        WaitOutcome::TimedOut => Ok(StepOutcome::TimedOut),
        WaitOutcome::Stopped => Ok(StepOutcome::Stopped),
    }
}

/// Runs local eGPU selection freeze, presence check, lock wait, and `--boot`
/// verification under a single shared deadline. Returns `true` when this boot
/// should fall back to the internal model. Cancellation never starts manager.
pub(super) fn prepare_and_boot_within(
    paths: &Paths,
    stopped: &AtomicBool,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
    limit: Duration,
) -> Result<bool, Error> {
    let deadline = Instant::now() + limit;
    spinner.update("USB eGPU model\nchecking the selected model");
    // carrot launch: accept the pending external model once per real boot,
    // before delivery and modeld read the selection.
    match run_step(command(paths, "--freeze-boot"), stopped, deadline)? {
        StepOutcome::Stopped => return Ok(false),
        StepOutcome::SpawnFailed(error) => {
            eprintln!("External model helper failed to start (--freeze-boot): {error}; using the internal model.");
            return Ok(true);
        }
        StepOutcome::TimedOut => {
            eprintln!(
                "External model --freeze-boot exceeded {} s budget; using the internal model.",
                limit.as_secs_f64()
            );
            return Ok(true);
        }
        StepOutcome::Exited(status) if !status.success() => {
            eprintln!("Big model selection could not be frozen for this boot.");
        }
        StepOutcome::Exited(_) => {}
    }

    let present = match run_step(command(paths, "--present"), stopped, deadline)? {
        StepOutcome::Stopped => return Ok(false),
        StepOutcome::SpawnFailed(error) => {
            eprintln!("External model helper failed to start (--present): {error}; using the internal model.");
            return Ok(true);
        }
        StepOutcome::TimedOut => {
            eprintln!(
                "External model --present exceeded {} s budget; using the internal model.",
                limit.as_secs_f64()
            );
            return Ok(true);
        }
        StepOutcome::Exited(status) => status.success(),
    };

    if present {
        let lock = match OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(false)
            .open(paths.temporary.join("big_model_update.lock"))
        {
            Ok(file) => file,
            Err(error) => {
                eprintln!("External model update lock open failed: {error}; using the internal model.");
                return Ok(true);
            }
        };
        loop {
            if stopped.load(Ordering::Relaxed) {
                return Ok(false);
            }
            let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                eprintln!(
                    "External model update lock held past {} s budget; using the internal model.",
                    limit.as_secs_f64()
                );
                return Ok(true);
            };
            if remaining.is_zero() {
                eprintln!(
                    "External model update lock held past {} s budget; using the internal model.",
                    limit.as_secs_f64()
                );
                return Ok(true);
            }
            match lock.try_lock() {
                Ok(()) => break,
                Err(TryLockError::WouldBlock) => {
                    pause(remaining.min(Duration::from_millis(50)), stopped);
                }
                Err(TryLockError::Error(error)) => {
                    eprintln!("External model update lock failed: {error}; using the internal model.");
                    return Ok(true);
                }
            }
        }
        drop(lock);
    }

    if stopped.load(Ordering::Relaxed) {
        return Ok(false);
    }
    if Instant::now() >= deadline {
        eprintln!(
            "External model boot budget ({} s) exhausted before --boot; using the internal model.",
            limit.as_secs_f64()
        );
        return Ok(true);
    }

    spinner.update("USB eGPU model\nchecking the eGPU for this boot");
    let mut boot = command(paths, "--boot");
    boot.arg("--local-only").arg("--identity-root").arg(&paths.system);
    match run_step(boot, stopped, deadline)? {
        StepOutcome::Stopped => Ok(false),
        StepOutcome::SpawnFailed(error) => {
            eprintln!("External model helper failed to start (--boot): {error}; using the internal model.");
            Ok(true)
        }
        StepOutcome::TimedOut => {
            eprintln!(
                "External model --boot exceeded {} s shared budget; using the internal model.",
                limit.as_secs_f64()
            );
            Ok(true)
        }
        StepOutcome::Exited(status) => model_boot_fallback(status, false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn held_lock_slow_boot_and_missing_helper_fall_back_within_budget() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: dir.path().to_path_buf(),
            data: dir.path().to_path_buf(),
            temporary: dir.path().to_path_buf(),
            system: dir.path().to_path_buf(),
        };
        let stopped = AtomicBool::new(false);
        let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
            dir.path().join("missing-spinner"),
            dir.path().to_path_buf(),
        );

        // 1. Missing helper binary falls back to internal model instead of aborting boot.
        let failed = prepare_and_boot_within(&paths, &stopped, &mut spinner, Duration::from_millis(250))
            .unwrap();
        assert!(failed);

        let binary = paths.binary("openpilot-usbgpu-model");
        std::fs::create_dir_all(binary.parent().unwrap()).unwrap();
        std::fs::write(
            &binary,
            "#!/bin/sh\nif [ \"$1\" = \"--boot\" ]; then sleep 10; fi\nexit 0\n",
        )
        .unwrap();
        std::fs::set_permissions(&binary, std::fs::Permissions::from_mode(0o755)).unwrap();

        // 2. Held update lock falls back within shared deadline without running --boot.
        let lock = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(false)
            .open(paths.temporary.join("big_model_update.lock"))
            .unwrap();
        lock.try_lock().unwrap();
        let t0 = Instant::now();
        let failed = prepare_and_boot_within(&paths, &stopped, &mut spinner, Duration::from_millis(250))
            .unwrap();
        assert!(failed);
        assert!(t0.elapsed() < Duration::from_secs(1));
        drop(lock);

        // 3. Slow --boot is terminated within the same shared deadline (including shutdown).
        let t1 = Instant::now();
        let failed = prepare_and_boot_within(&paths, &stopped, &mut spinner, Duration::from_millis(300))
            .unwrap();
        assert!(failed);
        assert!(t1.elapsed() < Duration::from_secs(1));
    }
}
