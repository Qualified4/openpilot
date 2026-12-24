//! `openpilot-process-child` for tests: this test binary run again as the child.
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

#[test]
fn process_child() {
    if let Some(request) = std::env::var_os("TEST_PROCESS_CHILD_REQUEST") {
        // The script parked the real stdout on 9, away from libtest's own lines.
        let stdout = fs::OpenOptions::new()
            .write(true)
            .open("/proc/self/fd/9")
            .unwrap();
        rustix::stdio::dup2_stdout(stdout).unwrap();
        let request = fs::File::open(request).unwrap();
        openpilot_process_supervision::run_child(request).unwrap();
    }
}

pub(crate) fn script(path: &Path, body: &str) {
    fs::create_dir_all(path.parent().unwrap()).unwrap();
    fs::write(path, format!("#!/bin/sh\n{body}\n")).unwrap();
    fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
}

pub(crate) fn install(directory: &Path) -> PathBuf {
    let launcher = directory.join("process-child");
    script(
        &launcher,
        &format!(
            "exec 9>&1 >/dev/null\nTEST_PROCESS_CHILD_REQUEST=\"$1\" exec '{}' --exact test_launcher::process_child --nocapture",
            std::env::current_exe().unwrap().display()
        ),
    );
    launcher
}

pub(crate) fn git(directory: &Path, args: &[&str]) -> String {
    let output = std::process::Command::new("git")
        .args(["-c", "user.name=t", "-c", "user.email=t@t"])
        .args(args)
        .current_dir(directory)
        .output()
        .unwrap();
    assert!(output.status.success(), "{args:?}: {output:?}");
    String::from_utf8(output.stdout).unwrap().trim().to_owned()
}

/// Makes the next fetch from `origin` hang after creating `marker`.
pub(crate) fn slow_fetch(repository: &Path, marker: &Path) {
    let pack = marker.with_extension("upload-pack");
    script(
        &pack,
        &format!("touch '{}'\nexec sleep 30", marker.display()),
    );
    git(
        repository,
        &["config", "remote.origin.uploadpack", pack.to_str().unwrap()],
    );
}

pub(crate) async fn wait_for(marker: &Path) {
    tokio::time::timeout(std::time::Duration::from_secs(10), async {
        while !marker.exists() {
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
}
