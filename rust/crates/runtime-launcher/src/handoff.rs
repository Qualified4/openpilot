use crate::Error;
use rustix::process::{kill_process, Pid, Signal};
use signal_hook::iterator::Signals;
use std::{
    fs::File,
    os::{fd::AsFd, unix::net::UnixListener},
    path::PathBuf,
    process::{Child, Command, ExitStatus},
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant},
};

pub(crate) const TRIAL_READY_ENV: &str = "CARROT_TRIAL_READY_FILE";
pub(crate) const UI_READY_ENV: &str = "CARROT_UI_READY_FILE";

#[derive(Clone, Debug)]
pub(crate) struct TrialPaths {
    pub(crate) trial_ready: PathBuf,
    pub(crate) ui_ready: PathBuf,
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum TickAction {
    Continue,
    Abort(String),
}

const CHILD_TERM_TIMEOUT: Duration = Duration::from_secs(5);
const CHILD_KILL_TIMEOUT: Duration = Duration::from_secs(2);

struct OwnedChild(Child);
impl OwnedChild {
    fn terminate_bounded(&mut self, term_timeout: Duration, kill_timeout: Duration) {
        if matches!(self.0.try_wait(), Ok(Some(_))) {
            return;
        }
        if let Err(error) = self.signal(Signal::TERM) {
            eprintln!("startup child termination: {error}");
        }
        let term_deadline = Instant::now() + term_timeout;
        loop {
            match self.0.try_wait() {
                Ok(Some(_)) => return,
                Ok(None) => {
                    if Instant::now() >= term_deadline {
                        break;
                    }
                    thread::sleep(Duration::from_millis(25));
                }
                Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(error) => {
                    eprintln!("startup child reap: {error}");
                    return;
                }
            }
        }
        if let Err(error) = self.signal(Signal::KILL) {
            eprintln!("startup child SIGKILL: {error}");
        }
        let kill_deadline = Instant::now() + kill_timeout;
        loop {
            match self.0.try_wait() {
                Ok(Some(_)) => return,
                Ok(None) => {
                    if Instant::now() >= kill_deadline {
                        eprintln!("startup child did not exit within bounded termination timeout");
                        return;
                    }
                    thread::sleep(Duration::from_millis(25));
                }
                Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(error) => {
                    eprintln!("startup child reap after SIGKILL: {error}");
                    return;
                }
            }
        }
    }
    fn signal(&self, signal: Signal) -> Result<(), Error> {
        let pid = i32::try_from(self.0.id())
            .ok()
            .and_then(Pid::from_raw)
            .ok_or_else(|| Error::Configuration("startup child PID out of range".into()))?;
        match kill_process(pid, signal) {
            Ok(()) | Err(rustix::io::Errno::SRCH) => Ok(()),
            Err(error) => Err(std::io::Error::from(error).into()),
        }
    }
    fn forward(
        &self,
        stopped: &AtomicBool,
        signals: &mut Option<&mut Signals>,
        sent: &mut bool,
    ) -> Result<(), Error> {
        if let Some(signals) = signals {
            for signal in signals.pending() {
                self.signal(match signal {
                    signal_hook::consts::SIGINT => Signal::INT,
                    signal_hook::consts::SIGTERM => Signal::TERM,
                    _ => return Err(Error::Configuration("unexpected startup signal".into())),
                })?;
                *sent = true;
            }
        } else if stopped.load(Ordering::Relaxed) && !*sent {
            self.signal(Signal::TERM)?;
            *sent = true;
        }
        Ok(())
    }
    fn finish(
        mut self,
        stopped: &AtomicBool,
        signals: &mut Option<&mut Signals>,
        mut sent: bool,
        tick: &mut impl FnMut(&mut Child) -> TickAction,
    ) -> Result<ExitStatus, Error> {
        loop {
            self.forward(stopped, signals, &mut sent)?;
            match self.0.try_wait() {
                Ok(Some(status)) => return Ok(status),
                Ok(None) => {
                    if !sent {
                        if let TickAction::Abort(reason) = tick(&mut self.0) {
                            let _ = self.signal(Signal::TERM);
                            return Err(Error::Configuration(reason));
                        }
                    }
                    thread::sleep(Duration::from_millis(25));
                }
                Err(error) if error.kind() == std::io::ErrorKind::Interrupted => {}
                Err(error) => return Err(error.into()),
            }
        }
    }
}
impl Drop for OwnedChild {
    fn drop(&mut self) {
        self.terminate_bounded(CHILD_TERM_TIMEOUT, CHILD_KILL_TIMEOUT);
    }
}

pub fn run_locked(
    command: Command,
    lock: &File,
    stopped: &AtomicBool,
) -> Result<ExitStatus, Error> {
    run_with_trial(command, lock, stopped, None, false, |_, _| {
        TickAction::Continue
    })
}

pub fn run_locked_with_signals(
    command: Command,
    lock: &File,
    stopped: &AtomicBool,
    signals: &mut Signals,
) -> Result<ExitStatus, Error> {
    run_with_trial(command, lock, stopped, Some(signals), false, |_, _| {
        TickAction::Continue
    })
}

pub(crate) fn run_with_trial(
    mut command: Command,
    lock: &File,
    stopped: &AtomicBool,
    mut signals: Option<&mut Signals>,
    inject_trial_env: bool,
    mut tick: impl FnMut(&mut Child, &TrialPaths) -> TickAction,
) -> Result<ExitStatus, Error> {
    let directory = tempfile::Builder::new()
        .prefix("op-boot-")
        .tempdir_in("/tmp")?;
    let path = directory.path().join("lock.sock");
    let trial_paths = TrialPaths {
        trial_ready: directory.path().join("trial-ready"),
        ui_ready: directory.path().join("ui-first-frame"),
    };
    let listener = UnixListener::bind(&path)?;
    listener.set_nonblocking(true)?;
    command
        .env("CARROT_BOOT_LOCK_SOCKET", &path)
        .env_remove("CARROT_BOOT_LOCK_FD");
    if inject_trial_env {
        command
            .env(TRIAL_READY_ENV, &trial_paths.trial_ready)
            .env(UI_READY_ENV, &trial_paths.ui_ready);
    } else {
        command.env_remove(TRIAL_READY_ENV).env_remove(UI_READY_ENV);
    }
    let mut child = OwnedChild(command.spawn()?);
    let deadline = Instant::now() + Duration::from_secs(60);
    let mut sent = false;
    loop {
        child.forward(stopped, &mut signals, &mut sent)?;
        if stopped.load(Ordering::Relaxed) || sent {
            return child.finish(stopped, &mut signals, sent, &mut |child| {
                tick(child, &trial_paths)
            });
        }
        if let Some(status) = child.0.try_wait()? {
            return Err(Error::Configuration(format!(
                "startup child exited before taking repository lock: {status}"
            )));
        }
        match listener.accept() {
            Ok((mut stream, _)) => {
                stream.set_read_timeout(Some(Duration::from_secs(2)))?;
                stream.set_write_timeout(Some(Duration::from_secs(2)))?;
                openpilot_process_supervision::send_boot_lock(&mut stream, lock.as_fd())?;
                break;
            }
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(error) => return Err(error.into()),
        }
        if Instant::now() >= deadline {
            return Err(Error::Configuration(
                "startup child did not request repository lock within 60 seconds".into(),
            ));
        }
        thread::sleep(Duration::from_millis(10));
    }
    drop(listener);
    let _ = std::fs::remove_file(&path);
    let result = child.finish(stopped, &mut signals, sent, &mut |child| {
        tick(child, &trial_paths)
    });
    drop(directory);
    result
}
