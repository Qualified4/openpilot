use std::{env, fs, os::unix::fs::PermissionsExt, process::Command};

// Exercise the normal launcher entry point and the real process-child protocol.
// The screen fixture terminates the launcher after observing the reason.
#[test]
fn pending_delta_failure_starts_recovery_without_manager() {
    if let Some(request) = env::var_os("TEST_PROCESS_CHILD_REQUEST") {
        openpilot_process_supervision::run_child(fs::File::open(request).unwrap()).unwrap();
        return;
    }
    let temp = tempfile::tempdir().unwrap();
    let data = temp.path();
    let root = data.join("openpilot");
    let bin = root.join("rust/bin");
    fs::create_dir_all(&bin).unwrap();
    let script = |name: &str, body: &str| {
        let path = bin.join(name);
        fs::write(&path, format!("#!/bin/sh\n{body}\n")).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    };
    script("openpilot-process-child", "export TEST_PROCESS_CHILD_REQUEST=\"$1\"; exec \"$TEST_EXE\" --exact pending_delta_failure_starts_recovery_without_manager");
    script("openpilot-carrot-recovery", "echo \"$@\" > recovery.args");
    script(
        "openpilot-startup-recovery",
        "echo \"$@\" > screen.args; kill -TERM \"$PPID\"",
    );
    script("openpilot-manager", "touch manager.started");
    let journal = data.join("safe_staging/delta/broken");
    fs::create_dir_all(&journal).unwrap();
    fs::write(journal.join("journal.json"), "{").unwrap();
    let paths = data.join("paths.json");
    fs::write(
        &paths,
        serde_json::to_vec(&serde_json::json!({
            "repository": root, "data": data, "temporary": data.join("tmp"), "system": data
        }))
        .unwrap(),
    )
    .unwrap();
    let result = Command::new("timeout")
        .arg("10")
        .arg(env!("CARGO_BIN_EXE_openpilot-launch"))
        .arg("--paths")
        .arg(paths)
        .env_remove("CARROT_BOOT_LOCK_SOCKET")
        .env("CARROT_REPO_LOCK_PATH", data.join("boot.lock"))
        .env("TEST_EXE", env::current_exe().unwrap())
        .output()
        .unwrap();
    assert!(result.status.success(), "{result:?}");
    assert_eq!(fs::read(data.join("params/d/SshEnabled")).unwrap(), b"1");
    assert_eq!(
        fs::read(root.join("recovery.args")).unwrap(),
        b"--port 6999\n"
    );
    assert!(fs::read_to_string(root.join("screen.args"))
        .unwrap()
        .contains("delta recovery pending:"));
    assert!(!root.join("manager.started").exists());
}
