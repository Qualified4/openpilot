use super::{pause, wait, Paths};
use crate::{watchdog::Server, Error};
use std::{
    env, fs,
    os::unix::fs::PermissionsExt,
    process::Command,
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

fn available(name: &str) -> bool {
    env::split_paths(&env::var_os("PATH").unwrap_or_default()).any(|path| {
        fs::metadata(path.join(name))
            .is_ok_and(|metadata| metadata.is_file() && metadata.permissions().mode() & 0o111 != 0)
    })
}

pub(super) fn cleanup_lfs(paths: &Paths) -> Result<(), Error> {
    if available("git-lfs") {
        return Ok(());
    }
    let output = Command::new("git")
        .arg("-C")
        .arg(&paths.repository)
        .args(["rev-parse", "--absolute-git-dir"])
        .output()?;
    if !output.status.success() {
        return Ok(());
    }
    let directory =
        std::path::PathBuf::from(String::from_utf8_lossy(&output.stdout).trim_end_matches('\n'));
    for hook in ["post-checkout", "post-commit", "post-merge", "pre-push"] {
        let path = directory.join("hooks").join(hook);
        if fs::read_to_string(&path).is_ok_and(|text| {
            text.contains("command -v git-lfs") && text.contains(&format!("git lfs {hook}"))
        }) {
            println!("Removing stale git-lfs hook: {}", path.display());
            fs::remove_file(path)?;
        }
    }
    Ok(())
}

pub(super) fn enable_recovery_ssh(paths: &Paths) -> Result<(), Error> {
    let params = paths.data.join("params/d");
    fs::create_dir_all(&params)?;
    if !params.join("GithubSshKeys").is_file() {
        fs::write(params.join("GithubUsername"), "openpilot")?;
        match fs::read(paths.system.join("usr/comma/setup_keys")) {
            Ok(keys) => fs::write(params.join("GithubSshKeys"), keys)?,
            Err(error) => eprintln!("recovery SSH setup keys: {error}"),
        }
    }
    if fs::read(params.join("SshEnabled")).ok().as_deref() != Some(b"1") {
        fs::write(params.join("SshEnabled"), "1")?;
    }
    Ok(())
}

/// The manifest to update AGNOS with, or `None` to leave AGNOS alone: already
/// the wanted version, `/VERSION` unreadable, or no rule for this model.
fn agnos_update_manifest(paths: &Paths) -> Option<std::path::PathBuf> {
    use openpilot_runtime_core::agnos_target;
    let Some(current) = agnos_target::current(&paths.system) else {
        eprintln!("AGNOS check skipped: /VERSION unreadable");
        return None;
    };
    let Some(target) = agnos_target::wanted(&paths.repository, &paths.system) else {
        eprintln!("AGNOS check skipped: no AGNOS rule for this device model");
        return None;
    };
    (current != target.version).then(|| paths.repository.join(target.manifest))
}

pub(super) fn agnos(
    paths: &Paths,
    stopped: &AtomicBool,
    spinner: &mut openpilot_runtime_installer::progress::Spinner,
) -> Result<(), Error> {
    if !paths.system.join("AGNOS").is_file() {
        return Ok(());
    }
    if let Ok(entries) = fs::read_dir(paths.data.join("etc/NetworkManager/system-connections")) {
        for entry in entries.flatten() {
            if entry.file_name().to_string_lossy().ends_with(".nmmeta") {
                let _ = fs::remove_file(entry.path());
            }
        }
    }
    let _ = fs::remove_file(paths.data.join("scons_cache/config.lock"));
    let _ = Command::new("sudo")
        .args(["abctl", "--set_success"])
        .status();
    let devices = [
        paths.system.join("dev/adsprpc-smd"),
        paths.system.join("dev/ion"),
        paths.system.join("dev/kgsl-3d0"),
    ];
    let _ = Command::new("sudo")
        .args(["chgrp", "gpu"])
        .args(&devices)
        .status();
    let _ = Command::new("sudo")
        .args(["chmod", "660"])
        .args(&devices)
        .status();
    // AGNOS has no udev rule for the eGPU: its node stays root:root 0664.
    let mut sudo = openpilot_runtime_core::usb_access::sudo;
    openpilot_runtime_core::usb_access::install_rules(&paths.system, &mut sudo);
    openpilot_runtime_core::usb_access::grant(&paths.system, &mut sudo);
    let confirmation = env::var_os("AGNOS_UPDATE_CONFIRMATION_FILE")
        .map_or_else(|| paths.data.join("agnos-update-confirmed"), Into::into);
    let Some(manifest) = agnos_update_manifest(paths) else {
        let _ = fs::remove_file(confirmation);
        return Ok(());
    };
    let updater = paths.binary("openpilot-agnos");
    spinner.update("Starting openpilot\nchecking AGNOS");
    let verify = Command::new(&updater)
        .arg("--verify")
        .arg(&manifest)
        .spawn()?;
    if Server(verify).finish(stopped)?.success() {
        if stopped.load(Ordering::Relaxed) {
            return Ok(());
        }
        if Command::new("sudo").arg("reboot").status()?.success() {
            wait(stopped);
            return Ok(());
        }
        return Err(Error::Configuration(
            "verified AGNOS update is ready, but reboot failed".into(),
        ));
    }
    // The AGNOS updater draws its own UI.
    spinner.hide();
    let log = paths.data.join("agnos-updater-ui.log");
    fs::write(&log, "")?;
    for attempt in 1..=3 {
        if stopped.load(Ordering::Relaxed) {
            return Ok(());
        }
        println!(
            "Starting AGNOS updater UI ({attempt}/3); log {}",
            log.display()
        );
        let output = fs::OpenOptions::new().append(true).open(&log)?;
        let child = Command::new(paths.binary("openpilot-agnos-updater"))
            .arg(&updater)
            .arg(&manifest)
            .current_dir(&paths.repository)
            .stdout(output.try_clone()?)
            .stderr(output)
            .spawn()?;
        let status = Server(child).finish(stopped)?;
        println!("AGNOS updater UI exited: {status}");
        pause(Duration::from_secs(2), stopped);
    }
    Err(Error::Configuration("AGNOS automatic updater stopped three times; inspect agnos-updater-ui.log and use recovery port 6999".into()))
}

/// Stop the previous checkout's boot UI and recovery services before handoff.
pub(super) fn stop_own_services(root: &std::path::Path) {
    use rustix::process::{kill_process, Pid, Signal};
    use std::time::{Duration, Instant};
    let descendants = || openpilot_runtime_installer::transaction::own_runtime_descendants(root);
    for (signal, wait) in [
        (Signal::TERM, Duration::from_secs(2)),
        (Signal::KILL, Duration::from_secs(1)),
    ] {
        let pids = descendants();
        if pids.is_empty() {
            return;
        }
        for pid in pids {
            if let Some(pid) = Pid::from_raw(pid as i32) {
                let _ = kill_process(pid, signal);
            }
        }
        let deadline = Instant::now() + wait;
        while Instant::now() < deadline && !descendants().is_empty() {
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

/// After a manual `git pull`/`reset` whose runtime could not be installed
/// (no network), go back to the commit the installed runtime was built from,
/// so the device boots a matching pair instead of waiting for a download.
/// Only a clean tracked tree is moved; nothing local is discarded.
pub(super) fn checkout_installed_pair(paths: &Paths) -> Result<String, Error> {
    let manifest: serde_json::Value = serde_json::from_reader(fs::File::open(
        paths.repository.join("rust/runtime-manifest.json"),
    )?)?;
    let commit = manifest
        .get("source_commit")
        .and_then(serde_json::Value::as_str)
        .filter(|sha| sha.len() == 40 && sha.bytes().all(|b| b.is_ascii_hexdigit()))
        .ok_or_else(|| Error::Configuration("installed runtime has no source commit".into()))?
        .to_owned();
    let git = |args: &[&str]| {
        Command::new("git")
            .args([
                "-c",
                "core.hooksPath=/dev/null",
                "-c",
                "core.fsmonitor=false",
            ])
            .args(args)
            .current_dir(&paths.repository)
            .output()
    };
    let status = git(&[
        "status",
        "--porcelain",
        "--untracked-files=no",
        "--ignore-submodules=all",
    ])?;
    if !status.status.success() || !status.stdout.is_empty() {
        return Err(Error::Configuration("checkout has local changes".into()));
    }
    if !git(&["cat-file", "-e", &format!("{commit}^{{commit}}")])?
        .status
        .success()
    {
        return Err(Error::Configuration(format!(
            "installed runtime commit {commit} is not in the checkout"
        )));
    }
    let reset = git(&["reset", "--quiet", "--keep", &commit])?;
    if !reset.status.success() {
        return Err(Error::Configuration(format!(
            "git reset to {commit} failed: {}",
            String::from_utf8_lossy(&reset.stderr).trim()
        )));
    }
    Ok(commit)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn paths(model: Option<&str>, version: Option<&str>) -> (tempfile::TempDir, Paths) {
        let root = tempfile::tempdir().unwrap();
        let system = root.path().join("system");
        let model_file = system.join("sys/firmware/devicetree/base/model");
        fs::create_dir_all(model_file.parent().unwrap()).unwrap();
        if let Some(model) = model {
            fs::write(&model_file, format!("{model}\0")).unwrap();
        }
        if let Some(version) = version {
            fs::write(system.join("VERSION"), version).unwrap();
        }
        let repository = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let paths = Paths {
            repository,
            data: root.path().into(),
            temporary: root.path().into(),
            system,
        };
        (root, paths)
    }

    fn manifest(model: Option<&str>, version: Option<&str>) -> Option<String> {
        let (_root, paths) = paths(model, version);
        agnos_update_manifest(&paths)
            .map(|path| path.file_name().unwrap().to_string_lossy().into_owned())
    }

    #[test]
    fn update_only_for_a_known_model_on_another_version() {
        assert_eq!(
            manifest(Some("comma tizi"), Some("19.8-carrot-bt1\n")).as_deref(),
            Some("agnos.json")
        );
        assert_eq!(manifest(Some("comma tizi"), Some("20.8\n")), None);
        assert_eq!(
            manifest(Some("comma tici"), Some("20.8\n")).as_deref(),
            Some("agnos-tici.json")
        );
        assert_eq!(
            manifest(Some("comma tici"), Some("19.8-carrot-bt1\n")),
            None
        );
    }

    #[test]
    fn unknown_model_or_unreadable_version_never_updates() {
        assert_eq!(manifest(None, Some("19.8-carrot-bt1\n")), None);
        assert_eq!(manifest(Some(""), Some("19.8-carrot-bt1\n")), None);
        assert_eq!(
            manifest(Some("comma c3x-clone"), Some("19.8-carrot-bt1\n")),
            None
        );
        assert_eq!(manifest(Some("comma tizi"), None), None);
        assert_eq!(manifest(Some("comma tici"), Some("")), None);
    }
}
