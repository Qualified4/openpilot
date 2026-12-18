//! Pure conditions from services/auto_update.py; callers supply observed time and state.
use crate::{param_changes::text, state::trim, Error, Value};
use num_bigint::BigInt;

pub const READY_DELAY: f64 = 10.;
pub const DISENGAGED_DELAY: f64 = 1.;
pub const COOLDOWN: f64 = 300.;
const SAMPLE_GAP: f64 = 2.5;
const ERROR_DETAIL_LIMIT: usize = 2000;

/// `error_code` while the running update still awaits its confirmation.
pub const TRIAL_PENDING: &str = "trial_pending";

/// Whether the recorded failure or wait is already over: the running checkout
/// is its target, the checkout is up to date, or the awaited trial has ended.
/// A state that could not be saved is a fault of the device, which being up to
/// date does not disprove: only the update it interrupted ends it.
pub fn settled(state: &Value, head: &str, latest: bool, on_trial: bool) -> bool {
    let status = |name| state.get("status").text_eq(name);
    let trial = status("waiting") && state.get("error_code").text_eq(TRIAL_PENDING);
    if trial && !on_trial {
        return true;
    }
    let current = latest && !state.get("error_code").text_eq("state_write_failed");
    (trial || status("error") || status("reboot_blocked"))
        && (current || (!head.is_empty() && state.get("target_head").text_eq(head)))
}

/// `error_code` of a head startup could not install (`rejected-<head>`).
pub const UPDATE_REJECTED: &str = "update_rejected";

/// A startup rejection names one head; it says nothing about a newer one.
/// `remote_target` is the verified remote head, empty when there is none or
/// when it was rejected as well.
pub fn rejection_outlived(state: &Value, remote_target: &str) -> bool {
    state.get("status").text_eq("error")
        && state.get("error_code").text_eq(UPDATE_REJECTED)
        && !remote_target.is_empty()
        && !state.get("target_head").text_eq(remote_target)
}

pub struct ManagerReady {
    delay: f64,
    last_sample: Option<f64>,
    ready_since: Option<f64>,
}

impl ManagerReady {
    pub const fn new(delay: f64) -> Self {
        Self {
            delay,
            last_sample: None,
            ready_since: None,
        }
    }

    pub fn update(&mut self, now: f64, valid: bool) -> bool {
        if self.last_sample.is_some_and(|last| now - last > SAMPLE_GAP) {
            self.ready_since = None;
        }
        self.last_sample = Some(now);
        if !valid {
            self.ready_since = None;
            return false;
        }
        let since = self.ready_since.get_or_insert(now);
        now - *since >= self.delay
    }
}

#[derive(Clone, Copy)]
enum RebootMode {
    Off,
    Park,
    Disengaged,
}

pub struct RebootSample<'a> {
    pub now: f64,
    pub selfdrive_valid: bool,
    pub engaged: bool,
    pub car_state_valid: bool,
    pub gear_shifter: &'a Value,
    pub device_state_valid: bool,
    pub device_started: bool,
}

pub struct AutoRebootCondition {
    mode: RebootMode,
    delay: f64,
    ready_since: Option<f64>,
}

impl AutoRebootCondition {
    pub fn new(mode: &str, delay: f64) -> Self {
        let mode = match mode {
            "park" => RebootMode::Park,
            "disengaged" => RebootMode::Disengaged,
            _ => RebootMode::Off,
        };
        Self {
            mode,
            delay: delay.max(0.),
            ready_since: None,
        }
    }

    pub fn update(&mut self, sample: &RebootSample<'_>) -> bool {
        match self.mode {
            RebootMode::Off => false,
            RebootMode::Park => {
                sample.selfdrive_valid
                    && !sample.engaged
                    && sample.car_state_valid
                    && is_park(sample.gear_shifter)
            }
            RebootMode::Disengaged => {
                // A conflicting deviceState must never override engagement.
                let offroad = sample.device_state_valid && !sample.device_started;
                if sample.engaged || !(sample.selfdrive_valid || offroad) {
                    self.ready_since = None;
                    return false;
                }
                let since = self.ready_since.get_or_insert(sample.now);
                sample.now - *since >= self.delay
            }
        }
    }
}

fn is_park(gear: &Value) -> bool {
    let Ok(Value::Text(points)) = gear.py_string() else {
        return false;
    };
    let Some(component) = trim(&points)
        .rsplit(|point| *point == u32::from('.'))
        .next()
    else {
        return false;
    };
    let Some(text) = component
        .iter()
        .copied()
        .map(char::from_u32)
        .collect::<Option<String>>()
    else {
        return false;
    };
    text.to_lowercase() == "park"
}

pub fn verified_update_target(status: &Value) -> Result<(BigInt, Value), Error> {
    let empty = || (BigInt::from(0), Value::text(""));
    if !status.get("available").truth() || !status.get("state").text_eq("ok") {
        return Ok(empty());
    }
    let value = status.get("behind");
    let behind = if value.truth() {
        value.int()?
    } else {
        BigInt::from(0)
    }
    .max(BigInt::from(0));
    let head = text::stripped(status.get("target_head"), true)?;
    Ok(if behind > BigInt::from(0) && head.truth() {
        (behind, head)
    } else {
        empty()
    })
}

pub fn short_error(output: &Value, fallback: &[u32]) -> Result<Value, Error> {
    let Value::Text(points) = text::string(output, true)? else {
        return Err(Error::Source("expected Python string".into()));
    };
    let mut detail = Vec::with_capacity(points.len());
    for word in points.split(|point| {
        char::from_u32(*point)
            .is_some_and(|c| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
    }) {
        if word.is_empty() {
            continue;
        }
        if !detail.is_empty() {
            detail.push(u32::from(' '));
        }
        detail.extend_from_slice(word);
    }
    let detail = if detail.is_empty() { fallback } else { &detail };
    Ok(Value::Text(
        detail[detail.len().saturating_sub(ERROR_DETAIL_LIMIT)..].to_vec(),
    ))
}

#[test]
fn engagement_overrides_offroad_and_restarts_reboot_delay() {
    let mut gate = AutoRebootCondition::new("disengaged", 1.);
    let mut sample = RebootSample {
        now: 0.,
        selfdrive_valid: true,
        engaged: false,
        car_state_valid: false,
        gear_shifter: &Value::Null,
        device_state_valid: true,
        device_started: false,
    };
    assert!(!gate.update(&sample));
    sample.engaged = true;
    sample.now = 1.;
    assert!(!gate.update(&sample));
    sample.engaged = false;
    sample.device_started = true;
    sample.now = 2.;
    assert!(!gate.update(&sample));
    sample.now = 3.;
    assert!(gate.update(&sample));
}

#[cfg(test)]
mod settled_tests {
    use super::{rejection_outlived, settled, Value, TRIAL_PENDING, UPDATE_REJECTED};

    #[test]
    fn a_rejection_ends_once_the_remote_moves_to_another_head() {
        let rejected = state("error", UPDATE_REJECTED, "bad");
        assert!(rejection_outlived(&rejected, "next"));
        assert!(!rejection_outlived(&rejected, "bad"));
        assert!(!rejection_outlived(&rejected, ""));
        assert!(!rejection_outlived(
            &state("error", "pull_failed", "bad"),
            "next"
        ));
        assert!(!rejection_outlived(
            &state("waiting", UPDATE_REJECTED, "bad"),
            "next"
        ));
    }

    fn state(status: &str, code: &str, target: &str) -> Value {
        Value::object([
            ("status", Value::text(status)),
            ("error_code", Value::text(code)),
            ("target_head", Value::text(target)),
        ])
    }

    #[test]
    fn a_failure_ends_once_its_target_runs_or_the_checkout_is_current() {
        let failed = state("error", "runtime_package_failed", "new");
        assert!(settled(&failed, "new", false, false));
        assert!(settled(&failed, "newer", true, false));
        assert!(!settled(&failed, "old", false, false));
        assert!(!settled(
            &state("error", "pull_failed", ""),
            "",
            false,
            false
        ));
        assert!(!settled(&state("updated", "", "new"), "new", true, false));
    }

    #[test]
    fn an_unwritable_state_stays_reported_until_its_own_update_runs() {
        let failed = state("error", "state_write_failed", "next");
        assert!(!settled(&failed, "running", false, false));
        assert!(!settled(&failed, "running", true, false));
        assert!(settled(&failed, "next", false, false));
    }

    #[test]
    fn a_trial_wait_ends_with_the_trial() {
        let waiting = state("waiting", TRIAL_PENDING, "next");
        assert!(!settled(&waiting, "running", false, true));
        assert!(settled(&waiting, "running", false, false));
        assert!(!settled(
            &state("waiting", "git_busy", "next"),
            "running",
            false,
            false
        ));
    }
}
