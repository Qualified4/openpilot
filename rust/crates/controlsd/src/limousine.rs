use crate::inputs::{Inputs, LongPlan};
use openpilot_control_policy::drive::{CONTROL_N, TIMES};

pub const EMERGENCY: f64 = -2.5;
pub const MIN_ACTIVE_SPEED: f64 = 0.5;
const DT: f64 = 0.01;
const MIN_CLEARANCE: f64 = 2.5;

fn smoothstep(x: f64) -> f64 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}

fn uphill(pitch: f64) -> f64 {
    if pitch.is_finite() && pitch > 0. {
        (9.81 * pitch.sin()).clamp(0., 0.80)
    } else {
        0.
    }
}

fn stop_distance(plan: &LongPlan) -> Option<f64> {
    let n = plan.speeds.len().min(CONTROL_N);
    if n < 2 {
        return None;
    }
    let mut distance = 0.0_f64;
    for (i, pair) in plan.speeds[..n].windows(2).enumerate() {
        let (v0, v1) = (pair[0], pair[1]);
        if !v0.is_finite() || !v1.is_finite() {
            return None;
        }
        if v0 <= 0.05 {
            return distance.is_finite().then_some(distance);
        }
        let dt = TIMES[i + 1] - TIMES[i];
        if v1 <= 0.05 {
            let fraction = ((v0 - 0.05) / (v0 - v1).max(1e-6)).clamp(0., 1.);
            distance += 0.5 * (v0 + 0.05) * dt * fraction;
            return distance.is_finite().then_some(distance);
        }
        distance += 0.5 * (v0 + v1) * dt;
    }
    let v_end = plan.speeds[n - 1];
    let a_end = *plan.accels.get(n - 1)?;
    if !a_end.is_finite() || a_end >= -0.1 {
        return None;
    }
    distance += v_end.powi(2) / (2. * a_end.abs());
    distance.is_finite().then_some(distance)
}

#[derive(Default)]
pub struct Stop {
    pub active: bool,
    pub safety_override: bool,
    last: f64,
}

impl Stop {
    pub fn update(
        &mut self,
        cmd: f64,
        previous: f64,
        input: &Inputs,
        enabled: bool,
        stopping: bool,
        pitch: f64,
    ) -> f64 {
        let v = input.car.speed;
        let plan = &input.longitudinal;
        let lead = &input.radar.lead;
        let floor = -0.42 - uphill(pitch);
        if !enabled
            || input.car.cruise_standstill
            || plan.fcw
            || ![cmd, previous, v].into_iter().all(f64::is_finite)
            || cmd >= floor
            || !(MIN_ACTIVE_SPEED < v && v <= 3.5)
        {
            *self = Self::default();
            return cmd;
        }
        let stopping_context = stopping
            || plan.stop
            || matches!(plan.x_state, 3 | 5)
            || (lead.status && lead.speed.is_finite() && lead.speed <= 1.5)
            || (plan.speed.is_finite() && plan.speed <= 0.5);
        if cmd >= EMERGENCY && !stopping_context {
            *self = Self::default();
            return cmd;
        }
        let mut target = floor - smoothstep((v - 0.7) / (3.5 - 0.7)) * (1.8 - floor.abs());
        let required = |distance: f64| -v.powi(2) / (2. * distance);
        let zone = if lead.status {
            let equivalent = lead.distance + lead.speed.max(0.).powi(2) / 8.;
            Some((equivalent - MIN_CLEARANCE, equivalent - 3.))
        } else {
            stop_distance(plan).map(|distance| (distance, distance))
        };
        self.safety_override = cmd < EMERGENCY
            || (lead.status
                && (!lead.distance.is_finite()
                    || !lead.speed.is_finite()
                    || lead.distance <= MIN_CLEARANCE + 0.3))
            || zone.is_some_and(|(hard, _)| hard <= 0.2 || required(hard) <= cmd);
        if self.safety_override {
            self.active = false;
            self.last = cmd;
            return cmd;
        }
        if let Some((hard, tolerance)) = zone {
            target = target.min(required(if tolerance <= 0.2 { hard } else { tolerance }));
        }
        target = target.min(floor);
        if target < cmd - 1e-6 || (!self.active && target <= cmd) {
            self.active = false;
            self.last = cmd;
            return cmd;
        }
        let last = if self.active {
            self.last
        } else {
            previous.min(cmd)
        };
        self.active = true;
        self.last = cmd.max(floor.min(target.min(last + 1.2 * DT)));
        self.last
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum LaunchMode {
    #[default]
    Idle,
    Standstill,
    Reaccel,
}

#[derive(Default)]
pub struct Launch {
    mode: LaunchMode,
    last: f64,
    release: f64,
    stationary_time: f64,
    ramp_time: f64,
    broken_away: bool,
    was_stopping: bool,
    decel_timer: f64,
    pub shaped_jerk: Option<f64>,
    pub tracking_upstream: bool,
}

impl Launch {
    pub fn notify_stopping(&mut self) {
        *self = Self {
            was_stopping: true,
            decel_timer: 0.60,
            ..Self::default()
        };
    }

    fn disengage(&mut self) {
        *self = Self {
            last: self.last,
            was_stopping: self.was_stopping,
            decel_timer: self.decel_timer,
            ..Self::default()
        };
    }

    pub fn update(
        &mut self,
        cmd: f64,
        previous: f64,
        input: &Inputs,
        enabled: bool,
        starting: bool,
        pitch: f64,
    ) -> f64 {
        let v = input.car.speed;
        let plan = &input.longitudinal;
        if !enabled || plan.fcw || ![cmd, previous, v].into_iter().all(f64::is_finite) {
            *self = Self::default();
            return cmd;
        }
        if plan.stop || input.car.cruise_standstill {
            if v <= 0.35 || input.car.cruise_standstill {
                self.notify_stopping();
            } else {
                self.disengage();
                self.decel_timer = 0.60;
            }
            return cmd;
        }
        if cmd <= 0. {
            self.disengage();
            self.decel_timer = if cmd <= -0.10 || previous <= -0.10 {
                0.60
            } else {
                (self.decel_timer - DT).max(0.)
            };
            self.last = cmd;
            return cmd;
        }

        if self.mode == LaunchMode::Idle {
            self.mode = if self.was_stopping || starting || (v <= 0.35 && previous <= 0.) {
                self.broken_away = v > 0.04;
                LaunchMode::Standstill
            } else if v <= 12. && (self.decel_timer > 0. || previous <= -0.10) {
                self.release = previous.min(0.);
                LaunchMode::Reaccel
            } else {
                self.decel_timer = (self.decel_timer - DT).max(0.);
                self.last = cmd;
                return cmd;
            };
            self.last = previous.max(0.);
            self.was_stopping = false;
            self.decel_timer = 0.;
        }

        let gravity = uphill(pitch);
        let bonus = 0.5 * gravity;
        if self.mode == LaunchMode::Standstill && !self.broken_away {
            self.broken_away = v > 0.04;
            if !self.broken_away {
                self.stationary_time += DT;
                self.shaped_jerk = Some(1.40 + bonus);
                self.tracking_upstream = false;
                self.last = cmd.min(smoothstep(self.stationary_time / 0.38) * (0.70 + gravity));
                return self.last;
            }
        }
        if self.mode == LaunchMode::Reaccel && self.release < 0. && v <= 12. {
            self.release = (self.release + 2.50 * DT).min(0.);
            self.shaped_jerk = Some(2.50);
            self.tracking_upstream = false;
            self.last = 0.;
            return 0.;
        }

        self.ramp_time += DT;
        let (initial_jerk, peak_jerk) = if self.mode == LaunchMode::Standstill {
            (1.40, 3.60)
        } else {
            (0.85, 2.40)
        };
        let shaped =
            initial_jerk + smoothstep(self.ramp_time / 0.45) * (peak_jerk - initial_jerk) + bonus;
        let output = cmd.min(self.last + shaped * DT);
        if (self.ramp_time >= 0.45 && output >= cmd - 1e-3) || v > 12. {
            self.disengage();
            self.last = cmd;
            return cmd;
        }
        self.shaped_jerk = Some(shaped);
        self.tracking_upstream = self.mode == LaunchMode::Standstill && output < cmd - 1e-2;
        self.last = output;
        output
    }
}
