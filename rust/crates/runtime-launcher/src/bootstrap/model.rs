//! Serialize selected-model delivery before boot admission and manager startup.
use super::{pause, Paths};
use crate::{watchdog::Server, Error};
use std::{
    env,
    fs::{File, OpenOptions, TryLockError},
    io::Read,
    path::PathBuf,
    process::Command,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant, SystemTime},
};

/// `openpilot-usbgpu-model --prepare-for-startup` exit code for "no network
/// yet" (usbgpu `STARTUP_NETWORK_UNAVAILABLE_EXIT`, EX_UNAVAILABLE).
const NETWORK_UNAVAILABLE: i32 = 69;

/// Bounded wait before manager startup so a held lock or slow download never
/// stalls booting onto the internal model.
const LIMIT: Duration = Duration::from_secs(20);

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

/// Returns true only for a terminal delivery failure. Cancellation never starts manager.
pub(super) fn prepare(
    paths: &Paths,
    stopped: &AtomicBool,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
) -> Result<bool, Error> {
    prepare_within(paths, stopped, spinner, LIMIT)
}

fn prepare_within(
    paths: &Paths,
    stopped: &AtomicBool,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
    limit: Duration,
) -> Result<bool, Error> {
    let started = Instant::now();
    let over = || started.elapsed() >= limit;
    spinner.update("USB eGPU model\nchecking the selected model");
    // carrot launch: accept the pending external model once per real boot,
    // before delivery and modeld read the selection.
    if !Server(command(paths, "--freeze-boot").spawn()?)
        .finish_when(|| stopped.load(Ordering::Relaxed) || over())?
        .success()
    {
        if stopped.load(Ordering::Relaxed) {
            return Ok(false);
        }
        if over() {
            eprintln!(
                "External model --freeze-boot took over {} s; starting on the internal model.",
                limit.as_secs_f64()
            );
            return Ok(false);
        }
        eprintln!("Big model selection could not be frozen for this boot.");
    }
    if !Server(command(paths, "--present").spawn()?)
        .finish_when(|| stopped.load(Ordering::Relaxed) || over())?
        .success()
        || stopped.load(Ordering::Relaxed)
    {
        return Ok(false);
    }
    if over() {
        eprintln!(
            "External model preparation exceeded {} s before lock; starting on the internal model.",
            limit.as_secs_f64()
        );
        return Ok(false);
    }
    let lock = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .open(paths.temporary.join("big_model_update.lock"))?;
    loop {
        if stopped.load(Ordering::Relaxed) {
            return Ok(false);
        }
        if over() {
            eprintln!(
                "External model update lock held over {} s; starting on the internal model.",
                limit.as_secs_f64()
            );
            return Ok(false);
        }
        match lock.try_lock() {
            Ok(()) => break,
            Err(TryLockError::WouldBlock) => pause(Duration::from_millis(50), stopped),
            Err(TryLockError::Error(error)) => return Err(error.into()),
        }
    }
    spinner.update("USB eGPU model\nchecking model catalog");
    let prepare_started = SystemTime::now();
    let mut child = Server(
        // No `--retry-network`: the boot never waits on a missing network.
        // A network failure exits NETWORK_UNAVAILABLE at once and the
        // background `--ensure-if-egpu --retry-network` keeps retrying.
        command(paths, "--prepare-for-startup")
            .arg("--defer-companion-verify")
            .spawn()?,
    );
    let mut refreshed = Instant::now();
    while !stopped.load(Ordering::Relaxed) {
        if let Some(status) = child.0.try_wait()? {
            if status.success() {
                return Ok(false);
            }
            // No network yet is not a model failure: start on the internal
            // model without the boot-wide failure flag, so the background
            // delivery (`--ensure-if-egpu --retry-network`) can finish and
            // drivingd's discovery loop loads the eGPU once it is ready.
            if status.code() == Some(NETWORK_UNAVAILABLE) {
                eprintln!(
                    "Selected eGPU model is waiting for the network; using the internal model until it is delivered."
                );
                return Ok(false);
            }
            eprintln!(
                "Selected eGPU model preparation failed; using the internal model this boot."
            );
            return Ok(true);
        }
        if over() {
            let _ = child.finish_when(|| true);
            eprintln!(
                "Selected eGPU model preparation took over {} s; deferring to background update.",
                limit.as_secs_f64()
            );
            return Ok(false);
        }
        if refreshed.elapsed() >= Duration::from_millis(250) {
            if let Some(text) = progress(paths, prepare_started) {
                spinner.update(&text);
            }
            refreshed = Instant::now();
        }
        pause(Duration::from_millis(25), stopped);
    }
    child.finish(stopped)?;
    Ok(false)
}

fn progress(paths: &Paths, not_before: SystemTime) -> Option<String> {
    status_text(&read_status(paths, not_before)?)
}

fn read_status(paths: &Paths, not_before: SystemTime) -> Option<serde_json::Value> {
    let cache = env::var_os("CARROT_BIG_MODEL_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            paths
                .system
                .join("TICI")
                .is_file()
                .then(|| paths.data.join("media/0/carrot/models"))
        })
        .or_else(|| home::home_dir().map(|p| p.join(".comma/models")))?;
    let file = File::open(cache.join("status.json")).ok()?;
    let modified = file.metadata().ok()?.modified().ok()?;
    if modified < not_before {
        return None;
    }
    let mut bytes = Vec::new();
    file.take(32769).read_to_end(&mut bytes).ok()?;
    if bytes.len() > 32768 {
        return None;
    }
    serde_json::from_slice(&bytes).ok()
}

fn status_text(value: &serde_json::Value) -> Option<String> {
    if value.get("schema_version")?.as_u64()? != 1 {
        return None;
    }
    let state = value.get("state")?.as_str()?;
    // Preparation progress must never emit a final ready signal; bootstrap sends the
    // single authoritative boot-ready signal only after final verification succeeds.
    if state == "ready" {
        return None;
    }
    let detail = if state == "waiting_for_network" {
        format!(
            "Waiting for network ({}); retrying in 30s",
            value
                .get("error_code")
                .and_then(|v| v.as_str())
                .unwrap_or("network")
        )
    } else if state == "downloading"
        && value
            .get("total_bytes")
            .and_then(|v| v.as_u64())
            .is_some_and(|v| v > 0)
    {
        let total = u128::from(value["total_bytes"].as_u64()?);
        let done = u128::from(
            value
                .get("downloaded_bytes")
                .and_then(|v| v.as_u64())
                .unwrap_or(0),
        );
        format!("Downloading {}%", 100 * done / total)
    } else {
        value
            .get("detail")
            .and_then(|v| v.as_str())
            .filter(|v| !v.is_empty())
            .map_or_else(|| state.replace('_', " "), str::to_owned)
    };
    Some(format!("USB eGPU model\n{detail}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn source_status_labels_preserve_network_and_integer_progress() {
        use serde_json::json;
        for (value, expected) in [
            (json!({"state":"checking"}), "checking"),
            (
                json!({"state":"waiting_for_network","error_code":"dns"}),
                "Waiting for network (dns); retrying in 30s",
            ),
            (
                json!({"state":"downloading","downloaded_bytes":2,"total_bytes":3}),
                "Downloading 66%",
            ),
            (
                json!({"state":"installing","detail":"verified model"}),
                "verified model",
            ),
            (
                json!({"state":"waiting_for_ignition","detail":""}),
                "waiting for ignition",
            ),
        ] {
            let mut value = value;
            value["schema_version"] = json!(1);
            assert_eq!(
                status_text(&value),
                Some(format!("USB eGPU model\n{expected}"))
            );
        }
        assert_eq!(
            status_text(&json!({"schema_version":2,"state":"ready"})),
            None
        );
        assert_eq!(
            status_text(&json!({"schema_version":1,"state":"ready"})),
            None
        );
    }

    #[test]
    fn stale_status_json_before_prepare_start_is_ignored() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("data/media/0/carrot/models");
        std::fs::create_dir_all(&cache).unwrap();
        let sys = dir.path().join("sys");
        std::fs::create_dir_all(&sys).unwrap();
        std::fs::write(sys.join("TICI"), b"1").unwrap();
        let status_file = cache.join("status.json");
        std::fs::write(
            &status_file,
            br#"{"schema_version":1,"state":"downloading","downloaded_bytes":1,"total_bytes":2}"#,
        )
        .unwrap();
        let paths = Paths {
            repository: dir.path().to_path_buf(),
            data: dir.path().join("data"),
            temporary: dir.path().to_path_buf(),
            system: sys,
        };
        let future = SystemTime::now() + Duration::from_secs(60);
        assert_eq!(read_status(&paths, future), None);
        let past = SystemTime::now() - Duration::from_secs(60);
        assert!(read_status(&paths, past).is_some());
    }

    #[test]
    fn held_lock_and_slow_prepare_do_not_stall_past_limit() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: dir.path().to_path_buf(),
            data: dir.path().to_path_buf(),
            temporary: dir.path().to_path_buf(),
            system: dir.path().to_path_buf(),
        };
        let binary = paths.binary("openpilot-usbgpu-model");
        std::fs::create_dir_all(binary.parent().unwrap()).unwrap();
        std::fs::write(
            &binary,
            "#!/bin/sh\nif [ \"$1\" = \"--prepare-for-startup\" ]; then sleep 10; fi\nexit 0\n",
        )
        .unwrap();
        std::fs::set_permissions(&binary, std::fs::Permissions::from_mode(0o755)).unwrap();

        let lock = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(false)
            .open(paths.temporary.join("big_model_update.lock"))
            .unwrap();
        lock.try_lock().unwrap();
        let stopped = AtomicBool::new(false);
        let mut spinner = openpilot_runtime_installer::progress::Spinner::new(
            dir.path().join("missing-spinner"),
            dir.path().to_path_buf(),
        );
        let t0 = Instant::now();
        let failed = prepare_within(&paths, &stopped, &mut spinner, Duration::from_millis(250))
            .unwrap();
        assert!(!failed);
        assert!(t0.elapsed() < Duration::from_secs(2));
        drop(lock);

        let t1 = Instant::now();
        let failed = prepare_within(&paths, &stopped, &mut spinner, Duration::from_millis(250))
            .unwrap();
        assert!(!failed);
        assert!(t1.elapsed() < Duration::from_secs(3));
    }
}
