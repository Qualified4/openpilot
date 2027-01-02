//! Hyundai CAN-FD stop handover, without release/retry.
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
pub const DT: f64 = 0.02;
// Bound the overlap even if ESC confirmation or wheel speed gets stuck.
const HANDOVER_TIMEOUT: f64 = 1.5;
pub const ENTRY_SPEED: f64 = 0.18;
pub const FALLBACK_ENTRY_SPEED: f64 = 0.70;
pub const APPROACH_STALL_TIMEOUT: f64 = 1.5;
pub const APPROACH_MAX_LOW_SPEED_TIME: f64 = 4.0;
pub const APPROACH_PROGRESS_DELTA: f64 = 0.03;
pub const MOVING_SPEED: f64 = 0.10;
/// The brake is held at least this hard until the car stands. plannerd ends its stops with the same
/// value. The car makes up for a hill by itself: a share for it here made uphill stops nod.
pub(super) const APPROACH_ACCEL: f64 = -0.30;
pub const STOP_LOWER_BAND: f64 = 0.20;
pub const PRECHARGE_CLOSE_LEAD_DIST: f64 = 2.80;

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
    pub request_time: f64,
    pub low_speed_approach_time: f64,
    pub stall_time: f64,
    #[serde(skip)]
    pub stall_ref_speed: f64,
    #[serde(skip)]
    pub warnings: Vec<String>,
}
impl Default for CanfdStopping {
    fn default() -> Self {
        Self {
            last_scc_stop_req: 0,
            last_scc_jerk_upper: 1.,
            phase: StopPhase::Idle,
            reason: Cow::Borrowed("inactive"),
            request_time: 0.,
            low_speed_approach_time: 0.,
            stall_time: 0.,
            stall_ref_speed: f64::INFINITY,
            warnings: Vec::new(),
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
        self.request_time = 0.;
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
        if i.held && i.speed <= MOVING_SPEED {
            if self.phase != StopPhase::Held {
                self.enter(StopPhase::Held, "stop_observed");
            }
        } else if self.phase == StopPhase::Held && i.speed > MOVING_SPEED {
            self.enter(StopPhase::Request, "motion_after_hold");
        }
        if matches!(self.phase, StopPhase::Request | StopPhase::Held) {
            // Keep the brake already on the bus until ESC takes over. Wheel
            // speed can reach zero first. Never introduce drive or a stronger
            // brake, and do not restart the overlap on a hold signal dropout.
            let brake = if self.phase == StopPhase::Request && self.request_time < HANDOVER_TIMEOUT
            {
                self.request_time += DT;
                i.previous_value.min(0.)
            } else {
                0.
            };
            return Some(StopCommand {
                stop_req: 1,
                raw: brake,
                value: brake,
                lower: STOP_LOWER_BAND,
            });
        }
        // Preserve Python min/max operand order as well as approach braking.
        let raw = if APPROACH_ACCEL < i.accel {
            APPROACH_ACCEL
        } else {
            i.accel
        };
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
    fn handover_waits_for_esc_but_is_bounded_and_releases_immediately() {
        let mut s = CanfdStopping::default();
        let mut i = StopInput {
            active: true,
            requested: true,
            speed: 0.3,
            held: false,
            accel: -0.52,
            previous_value: -0.52,
            jerk_u: 1.,
            jerk_l: 1.,
            soft_hold: false,
            close_lead: false,
        };
        for held in [true, false] {
            i.speed = 0.3;
            i.held = false;
            i.requested = true;
            assert_eq!(s.update(i).unwrap().stop_req, 0);
            i.speed = 0.;
            for _ in 0..60 {
                let cmd = s.update(i).unwrap();
                assert_eq!((cmd.stop_req, cmd.raw, cmd.value), (1, -0.52, -0.52));
            }
            i.held = held;
            if !held {
                for _ in 0..15 {
                    s.update(i).unwrap();
                }
            }
            let cmd = s.update(i).unwrap();
            assert_eq!((cmd.stop_req, cmd.raw, cmd.value), (1, 0., 0.));
            i.requested = false;
            assert!(s.update(i).is_none());
            assert_eq!(s.phase, StopPhase::Idle);
        }
    }

    #[test]
    fn approach_stall_fallback_triggers_at_019_mps() {
        let mut s = CanfdStopping::default();
        let mut entered = None;
        for step in 0..100 {
            let cmd = s
                .update(StopInput {
                    active: true,
                    requested: true,
                    speed: 0.19, // just above ENTRY_SPEED = 0.18 m/s
                    held: false,
                    accel: -0.35,
                    previous_value: -0.30,
                    jerk_u: 1.0,
                    jerk_l: 1.5,
                    soft_hold: false,
                    close_lead: false,
                })
                .unwrap();
            if cmd.stop_req == 1 {
                entered = Some(step);
                break;
            }
        }
        let step = entered.expect("must fall back to StopReq=1 at 0.19 m/s stall");
        assert!(step <= 76, "fallback took too long: step={step}");
        assert_eq!(s.phase, StopPhase::Request);
        assert_eq!(s.reason, "approach_stall_fallback");
    }
}
