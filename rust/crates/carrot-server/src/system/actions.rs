use crate::{params::Backend, Error, Value};

pub enum Action {
    Reboot,
    Poweroff,
    Recalibrate,
}

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("Disengage first")]
    Engaged,
    #[error(transparent)]
    Boundary(#[from] Error),
}

pub fn run(action: Action, params: &mut Backend, engaged: bool) -> Result<Value, Failure> {
    if engaged {
        return Err(Failure::Engaged);
    }
    if !params.has_params() {
        match action {
            Action::Reboot => {
                spawn_reboot(0.0)?;
                return Ok(Value::object([("ok", Value::Bool(true))]));
            }
            Action::Poweroff | Action::Recalibrate => {
                return Err(Error::Source("params unavailable".into()).into())
            }
        }
    }
    let fresh = super::fresh::reopen(params.native_params())?
        .ok_or_else(|| Error::Source("params unavailable".into()))?;
    let mut params = Backend::native(fresh, std::path::PathBuf::new());
    match action {
        Action::Reboot => {
            let stored = params.put("DoReboot", &Value::Bool(true), None);
            request_restart(
                stored,
                || {
                    openpilot_update_notify::reboot_requested(
                        openpilot_update_notify::Trigger::CarrotWeb,
                    );
                },
                || {
                    let device = ["/AGNOS", "/TICI"]
                        .iter()
                        .any(|path| std::path::Path::new(path).exists());
                    device
                        && spawn_reboot(5.0)
                            .inspect_err(|error| {
                                eprintln!("reboot fallback spawn failed: {error}");
                            })
                            .is_ok()
                },
            )?;
        }
        Action::Poweroff => params.put("DoShutdown", &Value::Bool(true), None)?,
        Action::Recalibrate => {
            for key in [
                "CalibrationParams",
                "LiveTorqueParameters",
                "LiveParameters",
                "LiveParametersV2",
                "LiveDelay",
            ] {
                match params.remove(key) {
                    Ok(()) | Err(_) => {}
                }
            }
            for key in ["OnroadCycleRequested", "DoReboot"] {
                match params.put(key, &Value::Bool(true), None) {
                    Ok(()) | Err(_) => {}
                }
            }
        }
    }
    Ok(Value::object([("ok", Value::Bool(true))]))
}

/// The manager acts on the stored flag; `fallback` covers a manager that is
/// stopped or stuck and reports whether it started. It needs no storage, so a
/// full disk, a likely reason to restart, fails the request only without it.
fn request_restart(
    stored: Result<(), Error>,
    notify: impl FnOnce(),
    fallback: impl FnOnce() -> bool,
) -> Result<(), Error> {
    match stored {
        Ok(()) => {
            notify();
            fallback();
        }
        Err(error) if !fallback() => return Err(error),
        Err(error) => {
            eprintln!("restart flag not stored, using the fallback: {error}");
            notify();
        }
    }
    Ok(())
}

/// The shared helper checks device admission before a new session is created.
/// Its owned child completes the bounded chime/reboot sequence independently of
/// the request, while this reaper collects its exit status.
pub(crate) fn spawn_reboot(delay: f64) -> Result<(), Error> {
    let config = openpilot_hardware_control::reboot::Config::for_runtime()
        .map_err(|error| Error::Source(error.to_string()))?;
    let mut child = openpilot_hardware_control::reboot::spawn(&config, delay)
        .map_err(|error| Error::Source(error.to_string()))?;
    std::thread::spawn(move || match child.process.wait() {
        Ok(status) if !status.success() => eprintln!("reboot child exited with {status}"),
        Ok(_) => {}
        Err(error) => eprintln!("reboot child: {error}"),
    });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    /// Only stand-ins run here: this host must never be restarted by a test.
    fn request(stored: bool, starts: bool) -> (Result<(), Error>, Vec<&'static str>) {
        let steps = RefCell::new(Vec::new());
        let stored = if stored {
            Ok(())
        } else {
            Err(std::io::Error::from_raw_os_error(libc::ENOSPC).into())
        };
        let result = request_restart(
            stored,
            || steps.borrow_mut().push("notify"),
            || {
                steps.borrow_mut().push("fallback");
                starts
            },
        );
        (result, steps.into_inner())
    }

    #[test]
    fn a_full_disk_still_restarts_through_the_fallback() {
        let (result, steps) = request(false, true);
        assert!(result.is_ok());
        assert_eq!(steps, ["fallback", "notify"]);
    }

    #[test]
    fn the_save_error_is_returned_when_the_fallback_fails_too() {
        let (result, steps) = request(false, false);
        assert!(matches!(
            result,
            Err(Error::Io(error)) if error.raw_os_error() == Some(libc::ENOSPC)
        ));
        assert_eq!(
            steps,
            ["fallback"],
            "no notice of a restart that will not happen"
        );
    }

    #[test]
    fn a_stored_request_succeeds_whether_or_not_the_fallback_starts() {
        for starts in [true, false] {
            let (result, steps) = request(true, starts);
            assert!(result.is_ok());
            assert_eq!(steps, ["notify", "fallback"]);
        }
    }
}
