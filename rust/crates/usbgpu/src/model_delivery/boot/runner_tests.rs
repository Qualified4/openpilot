use super::{wait, OwnedChild, BOOT_SMOKE_BUDGET};
use crate::model_delivery::Error;
use rustix::process::{set_child_subreaper, waitpid, Pid, WaitOptions};
use std::{
    io::{BufRead, BufReader},
    os::unix::process::CommandExt,
    process::{Command, Stdio},
    sync::atomic::AtomicBool,
    time::{Duration, Instant},
};

#[test]
fn timeout_reaps_runner_and_terminates_noncooperative_worker() -> std::io::Result<()> {
    // Given an owned runner and worker that both ignore TERM.
    // QEMU8.2 does not emulate this setup prctl. The native test launcher can
    // verify/set it on the same host process before exec; the cleanup below is unchanged.
    let inherited =
        std::env::var_os("OPENPILOT_TEST_SUBREAPER_INHERITED").is_some_and(|value| value == "1");
    if !inherited {
        set_child_subreaper(Pid::from_raw(1))?;
    }
    let mut command = Command::new("/bin/sh");
    command
        .process_group(0)
        .arg("-c")
        .arg("trap '' TERM; /bin/sleep 60 & echo $!; wait")
        .stdout(Stdio::piped());
    let mut child = OwnedChild {
        child: command.spawn()?,
        stopped: false,
    };
    let runner = child.child.id();
    let mut line = String::new();
    BufReader::new(
        child
            .child
            .stdout
            .take()
            .ok_or_else(|| std::io::Error::other("owned runner output unavailable"))?,
    )
    .read_line(&mut line)?;
    let raw = line.trim().parse::<i32>().map_err(std::io::Error::other)?;
    let worker =
        Pid::from_raw(raw).ok_or_else(|| std::io::Error::other("owned worker PID unavailable"))?;
    let before = std::fs::read_to_string(format!("/proc/{raw}/stat"))?;
    let start_time = before
        .rsplit_once(") ")
        .and_then(|(_, fields)| fields.split_whitespace().nth(19))
        .ok_or_else(|| std::io::Error::other("owned worker identity unavailable"))?;

    // When the production wait helper expires with an accelerated test-only bound.
    let started = Instant::now();
    let result = wait(
        &mut child,
        &AtomicBool::new(false),
        &tempfile::tempfile()?,
        Duration::from_secs(1),
        Duration::from_millis(50),
    );

    // Then its group is killed and both exact children can be reaped.
    assert!(
        matches!(&result, Err(Error::Io(error)) if error.kind() == std::io::ErrorKind::TimedOut)
    );
    assert!(child.child.try_wait()?.is_some());
    let reaped = loop {
        if let Some((pid, status)) = waitpid(Some(worker), WaitOptions::NOHANG)? {
            assert_eq!(pid, worker);
            break status.terminating_signal().is_some();
        }
        assert!(started.elapsed() < Duration::from_secs(4));
        std::thread::sleep(Duration::from_millis(5));
    };
    if !inherited {
        set_child_subreaper(None)?;
    }
    assert!(reaped);
    assert!(!std::path::Path::new(&format!("/proc/{raw}")).exists());
    println!(
        "{}",
        serde_json::json!({"runner":runner,"worker":raw,"worker_start_time":start_time,
            "runner_reaped":true,"worker_reaped":reaped,"seconds":started.elapsed().as_secs_f64(),
            "helper_limit_ms":50,"production_limit_seconds":BOOT_SMOKE_BUDGET.as_secs()})
    );
    Ok(())
}

#[test]
fn normal_exit_keeps_group_leader_unreaped_until_final_signal() -> std::io::Result<()> {
    // Given a normal owned runner whose numeric PID also names its group.
    let mut child = OwnedChild {
        child: Command::new("/bin/sh")
            .process_group(0)
            .args(["-c", "exit 0"])
            .spawn()?,
        stopped: false,
    };
    let pid = child.child.id();
    let path = format!("/proc/{pid}/stat");
    let started = Instant::now();

    // When the production observer detects completion without reaping it.
    let status = loop {
        if let Some(status) = child.observe()? {
            break status;
        }
        assert!(started.elapsed() < Duration::from_secs(2));
        std::thread::yield_now();
    };
    let fields = std::fs::read_to_string(&path)?;
    let state = fields
        .rsplit_once(") ")
        .and_then(|(_, fields)| fields.split_whitespace().next());

    // Then the leader remains a zombie until stop sends its final group signal/reaps.
    assert_eq!(status.exit_status(), Some(0));
    assert_eq!(state, Some("Z"));
    child.stop()?;
    assert!(!std::path::Path::new(&path).exists());
    println!(
        "{}",
        serde_json::json!({"runner":pid,"unreaped_state":state,"exit":0,
            "runner_reaped_after_stop":true,"observer":"waitid WNOWAIT"})
    );
    Ok(())
}

fn run_logged(script: &str, limit: Duration) -> Result<bool, Error> {
    let log = tempfile::tempfile()?;
    let mut child = OwnedChild {
        child: Command::new("/bin/sh")
            .process_group(0)
            .args(["-c", script])
            .stderr(log.try_clone()?)
            .spawn()?,
        stopped: false,
    };
    let result = wait(
        &mut child,
        &AtomicBool::new(false),
        &log,
        Duration::from_millis(400),
        limit,
    );
    assert!(child.child.try_wait()?.is_some());
    result
}

#[test]
fn stderr_progress_keeps_runner_alive_past_stall_interval() {
    let script = "for i in 1 2 3 4 5 6; do echo upload >&2; sleep 0.1; done";
    assert!(run_logged(script, Duration::from_secs(4)).unwrap());
}

#[test]
fn silent_runner_stalls_before_total_limit() {
    let error = run_logged("echo started >&2; exec sleep 5", Duration::from_secs(3)).unwrap_err();
    assert!(
        matches!(error, Error::Io(e) if e.kind() == std::io::ErrorKind::TimedOut && e.to_string().contains("no progress"))
    );
}

#[test]
fn continuous_progress_cannot_extend_total_limit() {
    let error = run_logged(
        "while true; do echo upload >&2; sleep 0.05; done",
        Duration::from_millis(700),
    )
    .unwrap_err();
    assert!(
        matches!(error, Error::Io(e) if e.kind() == std::io::ErrorKind::TimedOut && e.to_string().contains("total limit"))
    );
}
