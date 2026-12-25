//! Pinned Hyundai CAN-FD zero-aReq stopping sequence, without release/retry.
use openpilot_control_policy::math::{uphill_gravity, STOP_ACCEL};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
pub const DT: f64 = 0.02;
/// From 0.4 s after StopReq the car brakes harder by about 1 m/s² every second until it stands. Asked
/// at 0.5-0.7 m/s it stops from -0.9 m/s² with a jolt of 1.3 (IMU, 147 logged stops), at 0.18 m/s
/// from -0.3 with 0.5 (104 stops). The lamps have to be kept on by the request before.
pub const ENTRY_SPEED: f64 = 0.18;
/// The signal-stop object claims a standing obstacle: only once the car all but stands.
pub const OBJECT_SPEED: f64 = 0.18;
pub const FALLBACK_ENTRY_SPEED: f64 = 0.70;
pub const APPROACH_STALL_TIMEOUT: f64 = 1.5;
pub const APPROACH_MAX_LOW_SPEED_TIME: f64 = 4.0;
pub const APPROACH_PROGRESS_DELTA: f64 = 0.03;
pub const MOVING_SPEED: f64 = 0.10;
pub const STOP_LOWER_BAND: f64 = 0.20;
pub const PRECHARGE_CLOSE_LEAD_DIST: f64 = 2.80;
pub(super) fn approach_accel_floor(pitch_rad: f64) -> f64 {
    STOP_ACCEL - uphill_gravity(pitch_rad)
}

#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StopPhase {
    #[default]
    Idle,
    Approach,
    Request,
    Held,
}
impl StopPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Approach => "approach",
            Self::Request => "request",
            Self::Held => "held",
        }
    }
}
#[derive(Clone, Copy, Deserialize, Serialize)]
pub struct StopInput {
    pub active: bool,
    pub requested: bool,
    pub speed: f64,
    pub held: bool,
    pub accel: f64,
    pub previous_value: f64,
    pub jerk_u: f64,
    pub jerk_l: f64,
    #[serde(default)]
    pub pitch_rad: f64,
    #[serde(default)]
    pub soft_hold: bool,
    #[serde(default)]
    pub close_lead: bool,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct StopCommand {
    pub stop_req: u8,
    pub raw: f64,
    pub value: f64,
    pub lower: f64,
}
#[derive(Debug, Deserialize, Serialize)]
#[serde(default)]
pub struct CanfdStopping {
    pub last_scc_stop_req: u8,
    pub last_scc_jerk_upper: f64,
    pub phase: StopPhase,
    pub reason: Cow<'static, str>,
    pub stopped_time: f64,
    pub low_speed_approach_time: f64,
    pub stall_time: f64,
    #[serde(skip)]
    pub stall_ref_speed: f64,
    #[serde(skip)]
    pub warnings: Vec<String>,
    #[serde(skip)]
    pub stop_object_active: bool,
}
impl Default for CanfdStopping {
    fn default() -> Self {
        Self {
            last_scc_stop_req: 0,
            last_scc_jerk_upper: 1.,
            phase: StopPhase::Idle,
            reason: Cow::Borrowed("inactive"),
            stopped_time: 0.,
            low_speed_approach_time: 0.,
            stall_time: 0.,
            stall_ref_speed: f64::INFINITY,
            warnings: Vec::new(),
            stop_object_active: false,
        }
    }
}
impl CanfdStopping {
    pub fn limit_scc_jerk_upper(&mut self, stop_req: u8, mut jerk_upper: f64) -> f64 {
        if stop_req == 1 && self.last_scc_stop_req != 1 {
            jerk_upper = if self.last_scc_jerk_upper < jerk_upper {
                self.last_scc_jerk_upper
            } else {
                jerk_upper
            };
        }
        self.last_scc_stop_req = stop_req;
        self.last_scc_jerk_upper = jerk_upper;
        jerk_upper
    }
    pub fn reset(&mut self) {
        self.phase = StopPhase::Idle;
        self.reason = Cow::Borrowed("inactive");
        self.stopped_time = 0.;
        self.low_speed_approach_time = 0.;
        self.stall_time = 0.;
        self.stall_ref_speed = f64::INFINITY;
    }
    pub fn enter(&mut self, phase: StopPhase, reason: impl Into<Cow<'static, str>>) {
        self.phase = phase;
        self.reason = reason.into();
    }
    pub fn update(&mut self, i: StopInput) -> Option<StopCommand> {
        if !i.active || !i.requested {
            self.reset();
            return None;
        }
        if self.phase == StopPhase::Idle {
            if i.speed > ENTRY_SPEED {
                self.enter(StopPhase::Approach, "stop_requested");
                if i.speed <= FALLBACK_ENTRY_SPEED {
                    self.low_speed_approach_time = DT;
                    self.stall_time = DT;
                    self.stall_ref_speed = i.speed;
                }
            } else {
                self.enter(StopPhase::Request, "stop_requested");
            }
        } else if self.phase == StopPhase::Approach {
            if i.speed <= ENTRY_SPEED {
                self.enter(StopPhase::Request, "entry_speed");
            } else if i.speed <= FALLBACK_ENTRY_SPEED {
                // Progress-failure safety fallback: if persistent creep or speed-channel
                // offset prevents reaching ENTRY_SPEED (0.18 m/s), fall back to the
                // proven FALLBACK_ENTRY_SPEED (0.70 m/s) StopReq=1 handover in finite time.
                self.low_speed_approach_time += DT;
                if i.speed <= self.stall_ref_speed - APPROACH_PROGRESS_DELTA {
                    self.stall_ref_speed = i.speed;
                    self.stall_time = 0.;
                } else {
                    if !self.stall_ref_speed.is_finite() {
                        self.stall_ref_speed = i.speed;
                    }
                    self.stall_time += DT;
                }
                if self.stall_time >= APPROACH_STALL_TIMEOUT - 1e-9
                    || self.low_speed_approach_time >= APPROACH_MAX_LOW_SPEED_TIME - 1e-9
                {
                    self.enter(StopPhase::Request, "approach_stall_fallback");
                }
            } else {
                self.low_speed_approach_time = 0.;
                self.stall_time = 0.;
                self.stall_ref_speed = f64::INFINITY;
            }
        }
        self.stopped_time = if i.speed <= 0.05 {
            self.stopped_time + DT
        } else {
            0.
        };
        if (i.held && i.speed <= MOVING_SPEED) || self.stopped_time >= 0.2 {
            if self.phase != StopPhase::Held {
                self.enter(StopPhase::Held, "stop_observed");
            }
        } else if self.phase == StopPhase::Held {
            self.enter(StopPhase::Request, "motion_after_hold");
        }
        if matches!(self.phase, StopPhase::Request | StopPhase::Held) {
            return Some(StopCommand {
                stop_req: 1,
                raw: 0.,
                value: 0.,
                lower: STOP_LOWER_BAND,
            });
        }
        // Preserve Python min/max operand order as well as approach braking.
        let floor = approach_accel_floor(i.pitch_rad);
        let raw = if floor < i.accel { floor } else { i.accel };
        let upper = i.previous_value + i.jerk_u * DT;
        let limited = if upper < raw { upper } else { raw };
        let lower = i.previous_value - i.jerk_l * DT;
        let limited = if limited > lower { limited } else { lower };
        let value = if limited < 0. { limited } else { 0. };
        Some(StopCommand {
            stop_req: 0,
            raw,
            value,
            lower: STOP_LOWER_BAND,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn approach_stall_fallback_triggers_just_above_entry_speed() {
        let mut s = CanfdStopping::default();
        let mut entered = None;
        for step in 0..100 {
            let cmd = s
                .update(StopInput {
                    active: true,
                    requested: true,
                    speed: ENTRY_SPEED + 0.01,
                    held: false,
                    accel: -0.35,
                    previous_value: -0.30,
                    jerk_u: 1.0,
                    jerk_l: 1.5,
                    pitch_rad: 0.0,
                    soft_hold: false,
                    close_lead: false,
                })
                .unwrap();
            if cmd.stop_req == 1 {
                entered = Some(step);
                break;
            }
        }
        let step =
            entered.expect("must fall back to StopReq=1 on a stall just above the entry speed");
        assert!(step <= 76, "fallback took too long: step={step}");
        assert_eq!(s.phase, StopPhase::Request);
        assert_eq!(s.reason, "approach_stall_fallback");
    }
}
