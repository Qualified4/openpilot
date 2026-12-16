use super::Config;
use crate::model_delivery::{failure::Kind, Error};
use rustix::process::{
    kill_process_group, waitid, Pid, Signal, WaitId, WaitIdOptions, WaitIdStatus,
};
use std::{
    io::{Read, Seek, Write},
    os::unix::process::CommandExt,
    path::Path,
    process::{Child, Command, Stdio},
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant},
};

const BOOT_STALL: Duration = Duration::from_secs(90);
const BOOT_SMOKE_BUDGET: Duration = crate::client::MAX_LOAD;

#[cfg(test)]
#[path = "runner_tests.rs"]
mod tests;

pub(super) struct Failed {
    pub detail: String,
    pub kind: Kind,
    pub worker: Option<serde_json::Value>,
}
impl From<Error> for Failed {
    fn from(error: Error) -> Self {
        let worker = match &error {
            Error::Native(error) => error.worker_snapshot().cloned(),
            _ => None,
        };
        let native = match &error {
            Error::Native(error) => Some(error.worker_cause()),
            _ => None,
        };
        let kind = match (&error, native) {
            (Error::Io(error), _) | (_, Some(crate::Error::Io(error))) => match error.kind() {
                std::io::ErrorKind::TimedOut => Kind::Timeout,
                std::io::ErrorKind::BrokenPipe => Kind::BrokenPipe,
                _ => Kind::Detail,
            },
            _ => Kind::Detail,
        };
        Self {
            detail: error.to_string(),
            kind,
            worker,
        }
    }
}

struct OwnedChild {
    child: Child,
    stopped: bool,
}
impl OwnedChild {
    fn pid(&self) -> std::io::Result<Pid> {
        i32::try_from(self.child.id())
            .ok()
            .and_then(Pid::from_raw)
            .ok_or_else(|| std::io::Error::other("invalid owned runner PID"))
    }
    fn observe(&self) -> std::io::Result<Option<WaitIdStatus>> {
        loop {
            match waitid(
                WaitId::Pid(self.pid()?),
                WaitIdOptions::EXITED | WaitIdOptions::NOHANG | WaitIdOptions::NOWAIT,
            ) {
                Err(rustix::io::Errno::INTR) => continue,
                result => return result.map_err(std::io::Error::from),
            }
        }
    }
    fn signal(&self, signal: Signal) -> std::io::Result<()> {
        match kill_process_group(self.pid()?, signal) {
            Ok(()) | Err(rustix::io::Errno::SRCH) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn stop(&mut self) -> std::io::Result<()> {
        if self.stopped {
            return Ok(());
        }
        self.signal(Signal::TERM)?;
        let started = Instant::now();
        while self.observe()?.is_none() && started.elapsed() < Duration::from_secs(2) {
            thread::sleep(Duration::from_millis(5));
        }
        // Keep the leader unreaped until the last group signal reserves its numeric PGID.
        self.signal(Signal::KILL)?;
        self.stopped = true;
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            if self.child.try_wait()?.is_some() {
                return Ok(());
            }
            if Instant::now() >= deadline {
                // SIGKILL is pending if the kernel has the runner in D state.
                // This optional boot check cannot wait for the device driver.
                return Err(std::io::Error::new(
                    std::io::ErrorKind::TimedOut,
                    "eGPU smoke runner did not exit after SIGKILL",
                ));
            }
            thread::sleep(Duration::from_millis(5));
        }
    }
}
impl Drop for OwnedChild {
    fn drop(&mut self) {
        if let Err(error) = self.stop() {
            eprintln!("model boot cleanup/reap: {error}");
        }
    }
}

fn wait(
    child: &mut OwnedChild,
    cancelled: &AtomicBool,
    log: &std::fs::File,
    stall: Duration,
    limit: Duration,
) -> Result<bool, Error> {
    let started = Instant::now();
    let mut last_progress = started;
    let mut log_bytes = 0;
    loop {
        if cancelled.load(Ordering::Relaxed) {
            child.stop()?;
            return Err(crate::Error::Cancelled.into());
        }
        if let Some(exit) = child.observe()? {
            child.stop()?;
            return Ok(exit.exit_status() == Some(0));
        }
        // Worker stderr is inherited from the runner. Inspect growth without
        // seeking the shared file description while either process writes.
        let bytes = log.metadata()?.len();
        let now = Instant::now();
        if bytes > log_bytes {
            log_bytes = bytes;
            last_progress = now;
        }
        let hard_cap = now.duration_since(started) >= limit;
        if hard_cap || now.duration_since(last_progress) >= stall {
            child.stop()?;
            let reason = if hard_cap {
                "total limit"
            } else {
                "no progress"
            };
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                format!("precompiled boot validation timed out ({reason})"),
            )
            .into());
        }
        thread::sleep(Duration::from_millis(5));
    }
}

pub(super) fn validate(
    config: &Config,
    model: &Path,
    cameras: &[[u32; 2]],
    binding: &crate::worker_artifact::Binding,
    cancelled: &AtomicBool,
) -> Result<Option<Failed>, Error> {
    let mut log = tempfile::tempfile()?;
    let mut command = Command::new(&config.runner);
    command
        .process_group(0)
        .arg("--smoke")
        .arg(model)
        .arg("--worker")
        .arg(&config.worker)
        .arg("--assets")
        .arg(binding.root())
        .arg("--expect-assets-manifest")
        .arg(binding.manifest_sha256())
        .arg("--expect-model-sha256")
        .arg(binding.model_sha256());
    for camera in cameras {
        command
            .arg("--camera")
            .arg(format!("{}x{}", camera[0], camera[1]));
    }
    let started_wall = super::smoke::wall_time()?;
    let mut child = OwnedChild {
        child: command
            .stdin(Stdio::null())
            .stdout(log.try_clone()?)
            .stderr(log.try_clone()?)
            .spawn()?,
        stopped: false,
    };
    let result = wait(&mut child, cancelled, &log, BOOT_STALL, BOOT_SMOKE_BUDGET);
    if matches!(result, Err(Error::Native(crate::Error::Cancelled))) {
        return result.map(|_| None);
    }
    log.rewind()?;
    let mut bytes = Vec::new();
    log.read_to_end(&mut bytes)?;
    let detail = match &result {
        Err(Error::Io(error)) if error.kind() == std::io::ErrorKind::TimedOut => {
            String::from_utf8_lossy(&bytes).into_owned()
        }
        _ => String::from_utf8(bytes).map_err(crate::Error::from)?,
    };
    std::io::stdout().lock().write_all(detail.as_bytes())?;
    let worker = super::failure::worker_since(model, started_wall);
    match result {
        Ok(true) => Ok(None),
        Ok(false) => Ok(Some(Failed {
            detail,
            kind: Kind::Detail,
            worker,
        })),
        Err(error) => {
            let mut failed = Failed::from(error);
            failed.worker = worker.or(failed.worker);
            if !detail.is_empty() {
                if matches!(failed.kind, Kind::Timeout) {
                    failed.detail.push('\n');
                    failed.detail.push_str(&detail);
                } else {
                    failed.detail = detail;
                }
            }
            Ok(Some(failed))
        }
    }
}
