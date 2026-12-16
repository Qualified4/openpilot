//! At shutdown (an AGNOS update reboots the device) the tmux pane that owns
//! the launcher's stdout/stderr goes away first. Writing there then fails;
//! the launcher must not panic (exit 101), which launch_openpilot.sh took for
//! a failed update trial and rolled the update back.
use std::{
    fs,
    process::{Command, Stdio},
};

fn closed_pipe() -> std::io::PipeWriter {
    let (reader, writer) = std::io::pipe().unwrap();
    drop(reader);
    writer
}

#[test]
fn output_to_a_closed_pipe_does_not_panic() {
    let status = Command::new(env!("CARGO_BIN_EXE_openpilot-launch"))
        .arg("--help")
        .stdout(closed_pipe())
        .stderr(closed_pipe())
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(0), "{status}");
}

#[test]
fn a_startup_error_is_recorded_for_the_rollback_reason() {
    let dir = tempfile::tempdir().unwrap();
    let record = dir.path().join("exit.txt");
    let status = Command::new(env!("CARGO_BIN_EXE_openpilot-launch"))
        .arg("--bogus")
        .env("CARROT_LAUNCH_EXIT_FILE", &record)
        .stdout(Stdio::null())
        .stderr(closed_pipe())
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(1), "{status}");
    assert_eq!(
        fs::read_to_string(record).unwrap(),
        "native startup: runtime launcher: unexpected launcher argument"
    );
}

fn fail_with_record(record: &std::path::Path) -> std::process::ExitStatus {
    Command::new(env!("CARGO_BIN_EXE_openpilot-launch"))
        .arg("--bogus")
        .env("CARROT_LAUNCH_EXIT_FILE", record)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .unwrap()
}

#[test]
fn a_child_record_is_kept_over_the_parent_summary() {
    let dir = tempfile::tempdir().unwrap();
    let record = dir.path().join("exit.txt");
    fs::write(&record, "panic: child detail").unwrap();
    assert_eq!(fail_with_record(&record).code(), Some(1));
    assert_eq!(fs::read_to_string(record).unwrap(), "panic: child detail");
}

#[test]
fn the_record_never_follows_a_symlink_or_blocks_on_a_fifo() {
    let dir = tempfile::tempdir().unwrap();
    let target = dir.path().join("target");
    fs::write(&target, "").unwrap();
    let link = dir.path().join("link");
    std::os::unix::fs::symlink(&target, &link).unwrap();
    assert_eq!(fail_with_record(&link).code(), Some(1));
    assert_eq!(fs::read_to_string(&target).unwrap(), "");

    let fifo = dir.path().join("fifo");
    assert!(Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap()
        .success());
    // No reader: a blocking open would hang here.
    let mut child = Command::new(env!("CARGO_BIN_EXE_openpilot-launch"))
        .arg("--bogus")
        .env("CARROT_LAUNCH_EXIT_FILE", &fifo)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if std::time::Instant::now() > deadline {
            child.kill().unwrap();
            panic!("launcher blocked on a FIFO record");
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    };
    assert_eq!(status.code(), Some(1));
}
