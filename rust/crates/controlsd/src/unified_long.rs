//! Continuous longitudinal trajectory and physical envelope from ccnc-hda1 unified_long.py.
use crate::longitudinal::State;
use openpilot_control_policy::math::{uphill_gravity, StopHill, STEEP, STOP_ACCEL};

#[cfg(test)]
#[path = "unified_long_golden.rs"]
mod golden;

pub(crate) const DEFAULT_STOP_DISTANCE: f64 = 4.;
pub(crate) const MIN_SAFE_STOP_DISTANCE: f64 = 2.5;
const STOP_TOLERANCE_MARGIN: f64 = 0.50;
const STOP_RESPONSE_LAG: f64 = 0.25;
const STOP_MARGIN_MIN_AVAIL: f64 = 0.15;
const V_EASE_START: f64 = 2.20;
/// The easing is complete here, before card sends StopReq, so a stop ends at steady braking.
const V_EASE_END: f64 = 0.50;
const V_EASE_MIN: f64 = 0.18;
/// plannerd's landing curve starts here, and sooner uphill (m/s per m/s^2 of the slope's share).
const V_LANDING: f64 = 6.0;
const V_LANDING_SLOPE: f64 = 4.0;
/// Room for the pitch error, so that easing does not end below the braking that keeps the lamps on.
pub(crate) const LAMP_MARGIN: f64 = 0.04;
const V_BREAKAWAY: f64 = 0.04;
const SCURVE_RAMP_TIME: f64 = 0.45;
const CITY_V_END: f64 = 14.;

fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn smoothstep(u: f64) -> f64 {
    let t = clamp(u, 0., 1.);
    t * t * (3. - 2. * t)
}

fn finite_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value
    } else {
        fallback
    }
}

#[derive(Default, Debug)]
pub(crate) struct UnifiedLongController {
    pub a_ref: f64,
    pub j_ref: f64,
    tau_pos: f64,
    tau_stat: f64,
    v_zero_cross: f64,
    pub hold_latched: bool,
    precharge_latched: bool,
    pub envelope_limited: bool,
    launch_armed: bool,
    pub initialized: bool,
    stop_relief_active: bool,
    launch_shaping_active: bool,
    safety_override: bool,
    last_j_u_shaped: Option<f64>,
    hill: StopHill,
}

#[derive(Debug)]
#[cfg_attr(test, derive(serde::Deserialize))]
pub(crate) struct UnifiedLongInput {
    pub active: bool,
    pub dt: f64,
    pub v_ego: f64,
    pub a_ego: f64,
    pub a_des: f64,
    pub a_target: f64,
    pub v_target_now: f64,
    pub j_target_now: f64,
    pub accel_min: f64,
    pub accel_max: f64,
    pub should_stop: bool,
    pub soft_hold: bool,
    pub brake_pressed: bool,
    pub gas_pressed: bool,
    pub cruise_standstill: bool,
    pub fcw: bool,
    pub has_lead: bool,
    pub d_rel: f64,
    pub v_lead: f64,
    pub pitch_rad: f64,
    pub is_e2e_stop: bool,
    pub plan_stop_dist: Option<f64>,
    pub stopping_accel_cfg: f64,
    pub cp_stop_accel: f64,
    pub cp_stopping_decel_rate: f64,
    pub cp_starting_state: bool,
    pub cp_v_starting: f64,
    pub cp_start_accel: f64,
    pub d_stop_cfg: f64,
    pub prev_scc_areq_val: f64,
}

#[derive(Debug)]
pub(crate) struct UnifiedLongOutput {
    pub a_cmd: f64,
    pub j_cmd: f64,
    pub j_u_shaped: Option<f64>,
    pub mode: State,
    pub safety_override: bool,
    pub precharge_latched: bool,
    pub hold_latched: bool,
    pub stop_relief_active: bool,
    pub launch_shaping_active: bool,
}

impl UnifiedLongInput {
    fn stop_margins(&self) -> Option<[f64; 3]> {
        if self.has_lead {
            if !self.d_rel.is_finite() || !self.v_lead.is_finite() {
                return None;
            }
            let v_lead = self.v_lead.max(0.);
            let d_lead_eq = self.d_rel + (v_lead * v_lead) / (2. * 4.);
            let d_cfg = if self.d_stop_cfg.is_finite() && self.d_stop_cfg >= MIN_SAFE_STOP_DISTANCE
            {
                self.d_stop_cfg
            } else {
                DEFAULT_STOP_DISTANCE
            };
            Some([
                d_lead_eq - MIN_SAFE_STOP_DISTANCE,
                d_lead_eq - MIN_SAFE_STOP_DISTANCE.max(d_cfg - STOP_TOLERANCE_MARGIN),
                d_lead_eq - d_cfg,
            ])
        } else if self.is_e2e_stop {
            self.plan_stop_dist
                .filter(|d| d.is_finite())
                .map(|d| [d.max(0.); 3])
        } else {
            None
        }
    }
}

impl UnifiedLongController {
    pub fn sync_external_state(&mut self, a_ref: f64, in_stopping: bool) {
        if a_ref.is_finite() {
            self.a_ref = a_ref;
            self.initialized = true;
        }
        if in_stopping {
            self.hold_latched = true;
            self.launch_armed = true;
            self.tau_pos = 0.;
        }
    }

    fn output(&self, j_cmd: f64, mode: State) -> UnifiedLongOutput {
        UnifiedLongOutput {
            a_cmd: self.a_ref,
            j_cmd,
            j_u_shaped: self.last_j_u_shaped,
            mode,
            safety_override: self.safety_override,
            precharge_latched: self.precharge_latched,
            hold_latched: self.hold_latched,
            stop_relief_active: self.stop_relief_active,
            launch_shaping_active: self.launch_shaping_active,
        }
    }

    fn clear_shaping(&mut self) {
        self.precharge_latched = false;
        self.stop_relief_active = false;
        self.launch_shaping_active = false;
        self.last_j_u_shaped = None;
    }

    pub fn update(&mut self, i: &UnifiedLongInput) -> UnifiedLongOutput {
        if !i.active {
            *self = Self::default();
            return self.output(0., State::Off);
        }

        if !(i.dt > 0.
            && [i.dt, i.v_ego, i.a_ego, i.a_des, i.accel_min, i.accel_max]
                .into_iter()
                .all(f64::is_finite))
        {
            self.a_ref = clamp(finite_or(i.a_des, 0.), -3.5, 2.);
            self.j_ref = 0.;
            self.clear_shaping();
            self.safety_override = true;
            return self.output(0., State::Pid);
        }

        let a_target = finite_or(i.a_target, i.a_des);
        let j_target = finite_or(i.j_target_now, 0.);
        let v_target = finite_or(i.v_target_now, i.v_ego);
        let v = i.v_ego.max(0.);
        let dt = i.dt;
        let clip_accel = |a| clamp(a, i.accel_min, i.accel_max);
        if !self.initialized {
            self.a_ref = clip_accel(i.a_des);
            self.initialized = true;
        }

        let g_up = uphill_gravity(i.pitch_rad);
        let steep = self.hill.update(g_up, v, dt) >= STEEP;
        let a_lamp = STOP_ACCEL - g_up;
        let margins = i.stop_margins();
        let a_req_hard = margins.map_or(-1e9, |d| -(v * v) / (2. * f64::max(d[0], 0.05)));
        let d_avail_tol = margins.map(|d| d[1] - v * STOP_RESPONSE_LAG);
        let a_req_tol = match d_avail_tol {
            Some(d) if d > STOP_MARGIN_MIN_AVAIL => -(v * v) / (2. * d),
            _ => -1e9,
        };
        let landing = v < V_LANDING + V_LANDING_SLOPE * g_up
            && a_target < 0.
            && (i.has_lead || i.should_stop)
            && !steep;
        let a_demand = if i.should_stop || landing {
            i.a_des.min(a_target)
        } else {
            i.a_des
        };
        let close_lead = i.has_lead && i.d_rel.is_finite() && i.d_rel < 4.;
        let emergency = i.fcw
            || i.a_des < -2.5
            || a_target < -2.5
            || (a_demand < 0.
                && v > 0.05
                && ((i.has_lead && i.d_rel.is_finite() && i.d_rel <= 2.8)
                    || (v <= V_EASE_START
                        && margins
                            .is_some_and(|d| d[0] <= 0.20 || a_req_hard <= a_demand.min(a_lamp)))));
        self.safety_override = false;

        // Pedals take priority over emergency shaping. Both paths apply in the current tick.
        if i.brake_pressed || i.gas_pressed || emergency {
            self.clear_shaping();
            self.launch_armed = false;
            self.tau_pos = 0.;
            self.tau_stat = 0.;
            self.envelope_limited = false;
            let (a_out, j_out) = if i.brake_pressed || i.gas_pressed {
                if i.soft_hold || (i.brake_pressed && (i.should_stop || self.hold_latched)) {
                    self.hold_latched = true;
                } else if i.gas_pressed {
                    self.hold_latched = false;
                }
                (
                    clip_accel(if i.soft_hold {
                        i.cp_stop_accel
                    } else {
                        i.a_des
                    }),
                    j_target,
                )
            } else {
                self.safety_override = true;
                let a_out = clip_accel(a_demand);
                if i.soft_hold
                    || (i.should_stop
                        && (i.a_ego > i.stopping_accel_cfg || (i.has_lead && i.d_rel < 4.)))
                {
                    self.hold_latched = true;
                } else if !i.should_stop && !i.cruise_standstill {
                    self.hold_latched = false;
                }
                let jerk = if a_out < self.a_ref {
                    j_target.min((a_out - self.a_ref) / dt)
                } else {
                    j_target
                };
                (a_out, jerk)
            };
            self.j_ref = (a_out - self.a_ref) / dt;
            self.a_ref = a_out;
            let mode = if self.hold_latched {
                State::Stopping
            } else {
                State::Pid
            };
            return self.output(j_out, mode);
        }

        let stop_ctx = i.should_stop
            || i.is_e2e_stop
            || (i.has_lead && i.v_lead.is_finite() && i.v_lead <= 1.5)
            || v_target <= 0.5;
        let lead_pulling_away = i.has_lead
            && i.v_lead.is_finite()
            && (i.v_lead > 1.35 || (i.v_lead > 0.85 && i.v_lead > v + 0.25));
        self.precharge_latched = false;

        let hold_flicker =
            i.a_des <= -0.05 && a_target <= -0.05 && v_target <= 0.20 && !lead_pulling_away;
        if self.hold_latched {
            if !i.should_stop && !i.cruise_standstill && !i.soft_hold && !hold_flicker {
                self.hold_latched = false;
                // StopReq falling edge seeds the new reference from the downstream release.
                self.a_ref = finite_or(i.prev_scc_areq_val, 0.).max(0.);
                self.tau_stat = 0.;
                self.tau_pos = 0.;
                self.v_zero_cross = v;
                self.launch_armed = true;
            }
        } else if i.soft_hold
            || i.cruise_standstill
            || (i.should_stop && (i.a_ego + g_up > i.stopping_accel_cfg || close_lead))
        {
            self.hold_latched = true;
        }

        let mut a_env_max = i.accel_max;
        let effective_stop = i.should_stop || (self.hold_latched && !i.soft_hold);
        let hold_cap = a_lamp;
        let mut a_goal;
        self.stop_relief_active = false;
        if i.soft_hold {
            a_goal = i.cp_stop_accel;
            a_env_max = a_env_max.min(i.cp_stop_accel);
        } else {
            let mut a_des = i.a_des;
            if !self.hold_latched
                && i.cp_starting_state
                && v <= i.cp_v_starting
                && i.cp_start_accel > 0.
                && a_des > 0.
            {
                a_des = i.cp_start_accel;
            }
            if landing && (v > V_EASE_MIN || !self.hold_latched) {
                // The plan's landing curve already ends at the braking that keeps the lamps on. The
                // speed loop easing it would let the lamps go out or move that braking to the end.
                a_des = a_des.min(a_target);
            } else if stop_ctx && !steep && v > V_EASE_MIN && a_target < 0. {
                a_des = a_des.min(a_target.max(a_lamp - LAMP_MARGIN));
            }
            a_goal = a_des;
            let tol_margin_ok = d_avail_tol.is_none_or(|d| d > STOP_MARGIN_MIN_AVAIL);
            if stop_ctx && tol_margin_ok && V_EASE_MIN < v && v <= V_EASE_START {
                let a_base = if self.hold_latched {
                    a_des.min(self.a_ref)
                } else {
                    a_des
                };
                if a_base < a_lamp {
                    let ease = smoothstep((v - V_EASE_END) / (V_EASE_START - V_EASE_END));
                    let a_ease = a_lamp - ease * (1.8_f64.max(a_lamp.abs()) - a_lamp.abs());
                    let a_relief = if d_avail_tol.is_some() {
                        (a_lamp - LAMP_MARGIN).min(a_ease).min(a_req_tol)
                    } else {
                        (a_lamp - LAMP_MARGIN).min(a_ease)
                    };
                    a_goal = a_base.max(a_relief);
                    self.stop_relief_active = a_goal > a_base + 1e-6 || self.a_ref < a_goal - 1e-6;
                }
            }

            if effective_stop && v <= V_EASE_END {
                a_env_max = a_env_max.min(hold_cap);
                if v <= V_EASE_MIN && self.hold_latched {
                    a_goal = if self.a_ref <= hold_cap {
                        self.a_ref
                    } else {
                        a_goal.min(hold_cap)
                    };
                }
            }

            if !self.hold_latched && a_des > 0. && v <= V_BREAKAWAY {
                self.tau_stat += dt;
                let cap = if g_up > 0.25 {
                    (0.70 + g_up).min(0.65 + 0.80 * g_up)
                } else {
                    0.70 + g_up
                };
                let breakaway = smoothstep(self.tau_stat / 0.38) * cap;
                a_env_max = a_env_max.min(breakaway);
            } else {
                if self.tau_stat > 0. && v > V_BREAKAWAY && !self.hold_latched && a_des > 0. {
                    self.a_ref = self.a_ref.min(0.70_f64.max(0.65 + 0.80 * g_up));
                }
                self.tau_stat = 0.;
            }
        }
        a_goal = clamp(a_goal, i.accel_min, a_env_max);

        if self.hold_latched || self.a_ref <= -0.10 {
            self.launch_armed = true;
            self.tau_pos = 0.;
            self.v_zero_cross = v;
        } else if v >= CITY_V_END {
            self.launch_armed = false;
        }

        let da = a_goal - self.a_ref;
        let mut j_dn = f64::INFINITY;
        let mut j_up = f64::INFINITY;
        let mut j_u_shaped = None;
        self.launch_shaping_active = false;
        if da < -1e-9 {
            if effective_stop
                && v <= V_EASE_END
                && !i.soft_hold
                && self.hold_latched
                && self.a_ref > hold_cap
            {
                let floor: f64 = if self.a_ref > a_lamp + 1e-6 {
                    1.20
                } else {
                    0.10
                };
                j_dn = floor.max(i.cp_stopping_decel_rate);
            }
        } else if da > 1e-9 {
            if self.a_ref < -1e-9 {
                if a_goal <= 0. {
                    if self.stop_relief_active || (stop_ctx && v < 6.5) {
                        let u = smoothstep((v - V_EASE_START) / (6.5 - V_EASE_START));
                        j_up = 1.2 + (3.5 - 1.2) * u;
                        j_u_shaped = Some(j_up);
                        if a_goal <= a_lamp + 1e-6 {
                            self.stop_relief_active = true;
                        }
                    }
                } else if v < CITY_V_END {
                    j_up = 2.5;
                    j_u_shaped = Some(j_up);
                    self.tau_pos = 0.;
                    self.v_zero_cross = v;
                    self.launch_shaping_active = true;
                }
            } else if self.launch_armed && v < CITY_V_END {
                if v > V_BREAKAWAY {
                    self.tau_pos += dt;
                }
                let eta_launch = 1. - smoothstep((self.v_zero_cross - 0.20) / 0.60);
                let eta_city = 1. - smoothstep((v - 10.) / (CITY_V_END - 10.));
                let j0 = 0.85 + 0.55 * eta_launch + 0.50 * g_up;
                let j_peak = 2.40 + 1.20 * eta_launch + 0.50 * g_up;
                let j_scurve = j0 + smoothstep(self.tau_pos / SCURVE_RAMP_TIME) * (j_peak - j0);
                j_up = eta_city * j_scurve + (1. - eta_city) * 5.;
                if v > V_BREAKAWAY {
                    j_u_shaped = Some(if da >= j_up * dt - 1e-9 || j_target <= 0. {
                        j_up
                    } else {
                        j_up.min(j_target)
                    });
                }
                self.launch_shaping_active = true;
            }
        } else if self.launch_armed && self.a_ref >= 0. && a_goal > 0. {
            if v > V_BREAKAWAY {
                self.tau_pos += dt;
                if self.tau_pos >= SCURVE_RAMP_TIME {
                    self.launch_armed = false;
                } else {
                    self.launch_shaping_active = true;
                }
            } else {
                self.launch_shaping_active = true;
            }
        }

        let step = clamp(da, -j_dn * dt, j_up * dt);
        let a_next =
            if self.a_ref < -1e-9 && a_goal > 0. && v < CITY_V_END && self.a_ref + step > 0. {
                self.tau_pos = 0.;
                self.v_zero_cross = v;
                0.
            } else if step == da {
                a_goal
            } else {
                self.a_ref + step
            };
        let a_next = clip_accel(a_next);
        if self.launch_armed && a_next >= a_goal - 1e-4 && self.tau_pos >= SCURVE_RAMP_TIME {
            self.launch_armed = false;
        }
        self.envelope_limited = (a_next - i.a_des).abs() > 1e-3;
        self.j_ref = (a_next - self.a_ref) / dt;
        self.a_ref = a_next;
        self.last_j_u_shaped = j_u_shaped;
        let mode = if self.hold_latched {
            State::Stopping
        } else if i.cp_starting_state && v <= i.cp_v_starting && a_next > 0. {
            State::Starting
        } else {
            State::Pid
        };
        self.output(j_u_shaped.unwrap_or(j_target), mode)
    }
}

#[cfg(test)]
mod landing_tests {
    use super::*;

    /// Feeds a landing plan while the speed loop asks for nothing.
    fn command(v: f64, plan: f64, d_rel: f64) -> f64 {
        let mut c = UnifiedLongController::default();
        c.sync_external_state(plan, false);
        let i = UnifiedLongInput {
            active: true,
            dt: 0.01,
            v_ego: v,
            a_ego: plan,
            a_des: -0.1,
            a_target: plan,
            v_target_now: v,
            j_target_now: 0.,
            accel_min: -3.5,
            accel_max: 2.,
            should_stop: false,
            soft_hold: false,
            brake_pressed: false,
            gas_pressed: false,
            cruise_standstill: false,
            fcw: false,
            has_lead: true,
            d_rel,
            v_lead: 0.,
            pitch_rad: 0.,
            is_e2e_stop: false,
            plan_stop_dist: None,
            stopping_accel_cfg: -0.5,
            cp_stop_accel: -2.,
            cp_stopping_decel_rate: 0.8,
            cp_starting_state: false,
            cp_v_starting: 0.1,
            cp_start_accel: 0.,
            d_stop_cfg: 3.5,
            prev_scc_areq_val: 0.,
        };
        (0..50).map(|_| c.update(&i).a_cmd).fold(-9., f64::max)
    }

    #[test]
    fn the_speed_loop_does_not_ease_a_landing() {
        // Close to the lead the emergency branch runs; it must not ease the plan either.
        for (v, d_rel) in [(3., 8.), (1.5, 5.), (1.5, 3.), (0.6, 3.6), (0.3, 3.3)] {
            let a = command(v, -0.6, d_rel);
            assert!(a <= -0.4, "{v} m/s at {d_rel} m: {a}");
        }
    }
}
