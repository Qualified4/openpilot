//! Speed ceiling for sharp ramp curves announced by stock navigation (0x4BA type 1).
use crate::curve::{ModelPath, NO_LIMIT_KPH};

/// Reference lateral-acceleration budget at `AutoCurveSpeedFactor = 100`.
/// At factor 80 this is `1.76 / 0.8 = 2.2` m/s² (R2-5: matches torque-limit onset while
/// passing K1, K2, K5–K8 on all 60 design + 10 holdout events; camera side stays 1.9).
pub const LATERAL_BUDGET_BASE: f64 = 1.76;
const APPROACH_DECEL: f64 = 0.9;
const FALL_DECEL: f64 = 0.9;
const RESPONSE_TIME: f64 = 1.4;
const RISE_KPH_S: f64 = 7.2;
const FALL_ABOVE_EGO_KPH_S: f64 = 14.4;
const MIN_CURVATURE: f64 = 1. / 100.;
const MAX_GAP_S: f64 = 0.5;
const RECALC_HOLD_MAX_S: f64 = 3.0;
const PASSED_CONFIRM_RATIO: f64 = 0.3;
/// Near-ahead horizon (m) for confirming a curve whose start has already been passed.
/// Kept short (30 m) so an unrelated bend 55–60 m down a straightaway cannot confirm it.
const PASSED_CONFIRM_HORIZON_M: f64 = 30.;
const REJECTED_CURV_TOL: f64 = 1e-4;
const ROUTE_STATE_ACTIVE: u8 = 1;
const ROUTE_STATE_RECALCULATING: u8 = 2;

/// Controlling curve point from `card` (`vehicleNaviCurveDistance`, `vehicleNaviCurveCurvature`).
/// `distance == 0` means the vehicle has passed the point's start and is inside the curve.
/// `curvature` is signed in 1/m (positive left, negative right).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NaviCurvePoint {
    pub distance: f64,
    pub curvature: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct NaviCurveInput {
    pub v_ego: f64,
    pub sensitivity: f64,
    pub lower_limit_kph: f64,
    pub speed_ratio: f64,
    pub cruise_kph: f64,
    pub route_state: u8,
}

#[derive(Clone, Debug)]
pub struct NaviCurveSpeed {
    output: f64,
    direction: f64,
    last_tick: Option<f64>,
    recalc_budget_s: f64,
    recalc_armed: bool,
    rejected_curv: Option<f64>,
    ahead: Option<CurveAhead>,
}

/// A curve that has not begun yet: metres to its start and the speed to have there, m/s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveAhead {
    pub distance: f64,
    pub speed: f64,
}

impl Default for NaviCurveSpeed {
    fn default() -> Self {
        Self {
            output: NO_LIMIT_KPH,
            direction: 1.,
            last_tick: None,
            recalc_budget_s: 0.,
            recalc_armed: false,
            rejected_curv: None,
            ahead: None,
        }
    }
}

impl NaviCurveSpeed {
    pub fn output(&self) -> f64 {
        self.output
    }

    /// The curve that plannerd slows down for by distance. Only while guidance is active: from the
    /// curve's start on `output` alone holds the speed.
    pub fn ahead(&self) -> Option<CurveAhead> {
        self.ahead
    }

    pub fn reset(&mut self) {
        self.ahead = None;
        self.output = NO_LIMIT_KPH;
        self.recalc_budget_s = 0.;
        self.recalc_armed = false;
        self.rejected_curv = None;
    }

    /// Computes the navigation-curve speed candidate (signed like `vTurnSpeed`: negative left,
    /// positive right, or `NO_LIMIT_KPH` when inactive).
    pub fn update(
        &mut self,
        point: Option<NaviCurvePoint>,
        input: NaviCurveInput,
        model: Option<&ModelPath>,
        now: f64,
    ) -> f64 {
        self.ahead = None;
        let dt = self.last_tick.map_or(0., |last| now - last);
        self.last_tick = now.is_finite().then_some(now);
        let usable = now.is_finite()
            && input.v_ego.is_finite()
            && input.v_ego >= 0.
            && input.sensitivity.is_finite()
            && input.sensitivity > 0.
            && input.lower_limit_kph.is_finite()
            && input.cruise_kph.is_finite();
        if !(0. ..=MAX_GAP_S).contains(&dt) || !usable {
            self.reset();
            return NO_LIMIT_KPH;
        }

        // R2-3 / CHECK-3: One 3 s recalculation hold budget per valid active demand.
        // Never refilled without a new valid demand; boundary ticks release the excess past 3 s;
        // ending/invalid guidance (state 0 or 3) disarms holding so an old target is never re-held.
        if input.route_state == ROUTE_STATE_RECALCULATING {
            self.rejected_curv = None;
            let release_dt =
                if self.recalc_armed && self.output < NO_LIMIT_KPH && self.recalc_budget_s > 0. {
                    let hold = dt.min(self.recalc_budget_s);
                    self.recalc_budget_s -= hold;
                    dt - hold
                } else {
                    dt
                };
            if release_dt > 0. {
                self.output = NO_LIMIT_KPH.min(self.output + RISE_KPH_S * release_dt);
            }
            return if self.output < NO_LIMIT_KPH {
                self.output * self.direction
            } else {
                NO_LIMIT_KPH
            };
        }
        if input.route_state != ROUTE_STATE_ACTIVE {
            self.recalc_armed = false;
            self.recalc_budget_s = 0.;
        }

        let ratio =
            if input.speed_ratio.is_finite() && input.speed_ratio > 0.5 && input.speed_ratio <= 1.2
            {
                input.speed_ratio
            } else {
                1.
            };
        let budget = LATERAL_BUDGET_BASE / input.sensitivity.clamp(0.5, 3.);
        let floor = input.lower_limit_kph.max(5.) * ratio / 3.6;

        let mut target = NO_LIMIT_KPH;
        let mut hold_unknown_passed = false;
        let mut valid_demand = false;
        if let Some(p) = point {
            let valid_point = p.distance.is_finite()
                && p.distance >= 0.
                && p.curvature.is_finite()
                && p.curvature.abs() >= MIN_CURVATURE;
            if !valid_point
                || p.distance > 0.
                || self
                    .rejected_curv
                    .is_some_and(|rc| (p.curvature - rc).abs() >= REJECTED_CURV_TOL)
            {
                self.rejected_curv = None;
            }

            // R2-2 / CHECK-5: Once past the start of the navi point (distance == 0):
            // - A previously rejected point stays rejected until cleared or replaced.
            // - If the camera model is unavailable/invalid, do not lower output further.
            // - If the camera model contradicts (< 30% within 30 m), reject and latch.
            let status = if !valid_point {
                PassedConfirm::Rejected
            } else if p.distance > 0. {
                PassedConfirm::Confirmed
            } else if self.rejected_curv.is_some() {
                PassedConfirm::Rejected
            } else {
                match model.map_or(PassedConfirm::Unknown, |m| {
                    camera_confirm_passed_curve(m, p.curvature)
                }) {
                    PassedConfirm::Confirmed => PassedConfirm::Confirmed,
                    PassedConfirm::Unknown => PassedConfirm::Unknown,
                    PassedConfirm::Rejected => {
                        self.rejected_curv = Some(p.curvature);
                        PassedConfirm::Rejected
                    }
                }
            };

            match status {
                PassedConfirm::Confirmed => {
                    let curve = (budget / p.curvature.abs()).sqrt().max(floor);
                    self.ahead = (p.distance > 0. && input.route_state == ROUTE_STATE_ACTIVE)
                        .then_some(CurveAhead {
                            distance: p.distance,
                            speed: curve,
                        });
                    let room = (p.distance - RESPONSE_TIME * input.v_ego).max(0.);
                    let kph = (curve * curve + 2. * APPROACH_DECEL * room).sqrt() * 3.6 / ratio;
                    if kph < target {
                        target = kph;
                        self.direction = -p.curvature.signum();
                        valid_demand = true;
                    }
                }
                PassedConfirm::Unknown => {
                    hold_unknown_passed = true;
                }
                PassedConfirm::Rejected => {}
            }
        } else {
            self.rejected_curv = None;
        }

        if valid_demand && input.route_state == ROUTE_STATE_ACTIVE {
            self.recalc_budget_s = RECALC_HOLD_MAX_S;
            self.recalc_armed = true;
        }

        if hold_unknown_passed {
            return if self.output < NO_LIMIT_KPH {
                self.output * self.direction
            } else {
                NO_LIMIT_KPH
            };
        }

        let ego = input.v_ego * 3.6 / ratio;
        let ceiling = (input.cruise_kph + 1.).max(ego + 3.);
        if target < ceiling {
            self.output = self.output.min(ceiling);
        }
        if target > self.output {
            self.output = target.min(self.output + RISE_KPH_S * dt);
        } else {
            let above = ((self.output - ego).max(0.) / FALL_ABOVE_EGO_KPH_S).min(dt);
            let next = self.output - FALL_ABOVE_EGO_KPH_S * above - FALL_DECEL * 3.6 * (dt - above);
            self.output = target.max(next);
        }
        if self.output < NO_LIMIT_KPH {
            self.output * self.direction
        } else {
            NO_LIMIT_KPH
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PassedConfirm {
    Confirmed,
    Rejected,
    Unknown,
}

/// Checks whether the camera model path within 30 m ahead shows same-direction curvature
/// of at least 30% of `navi_curvature` (left positive). Returns `Unknown` if model data
/// is missing, malformed, or has no valid velocity samples in the near window.
pub fn camera_confirm_passed_curve(model: &ModelPath, navi_curvature: f64) -> PassedConfirm {
    let n = model.x.len();
    if n < 3
        || model.y.len() != n
        || model.velocity.len() != n
        || model.yaw_rate.len() != n
        || !navi_curvature.is_finite()
        || navi_curvature == 0.
    {
        return PassedConfirm::Unknown;
    }
    let mut dist = [0.; 33];
    let len = n.min(33);
    for i in 1..len {
        let dx = model.x[i] - model.x[i - 1];
        let dy = model.y[i] - model.y[i - 1];
        if !dx.is_finite() || !dy.is_finite() {
            return PassedConfirm::Unknown;
        }
        dist[i] = dist[i - 1] + (dx * dx + dy * dy).sqrt();
    }
    let mut raw = [0.; 33];
    let mut valid_samples = 0usize;
    for (i, slot) in raw.iter_mut().enumerate().take(len) {
        let v = model.velocity[i];
        let w = model.yaw_rate[i];
        if v.is_finite() && w.is_finite() && v >= 3. {
            *slot = -w / v;
            valid_samples += 1;
        }
    }
    if valid_samples < 3 {
        return PassedConfirm::Unknown;
    }
    let sign = navi_curvature.signum();
    let threshold = PASSED_CONFIRM_RATIO * navi_curvature.abs();
    let mut max_aligned = f64::NEG_INFINITY;
    for (i, &d) in dist.iter().enumerate().take(len) {
        if d > PASSED_CONFIRM_HORIZON_M {
            break;
        }
        let s = i.saturating_sub(1).min(len - 3);
        let mut win = [raw[s], raw[s + 1], raw[s + 2]];
        win.sort_by(f64::total_cmp);
        let aligned = win[1] * sign;
        if aligned > max_aligned {
            max_aligned = aligned;
        }
    }
    if !max_aligned.is_finite() {
        return PassedConfirm::Unknown;
    }
    if max_aligned >= threshold {
        PassedConfirm::Confirmed
    } else {
        PassedConfirm::Rejected
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(v_ego: f64, route_state: u8) -> NaviCurveInput {
        NaviCurveInput {
            v_ego,
            sensitivity: 0.8,
            lower_limit_kph: 30.,
            speed_ratio: 1.,
            cruise_kph: 90.,
            route_state,
        }
    }

    fn flat_model(curvature_left_pos: f64) -> ModelPath {
        let v = 15.;
        let x: Vec<f64> = (0..33).map(|i| f64::from(i) * 3.).collect();
        let y = vec![0.; 33];
        let z = vec![0.; 33];
        let velocity = vec![v; 33];
        // model yaw_rate is negative for left curves (-w/v == curvature_left_pos).
        let yaw_rate = vec![-curvature_left_pos * v; 33];
        ModelPath {
            x,
            y,
            z,
            velocity,
            yaw_rate,
            cruise_cluster_kph: None,
        }
    }

    #[test]
    fn inactive_curvature_returns_exact_no_limit_bits() {
        let mut nc = NaviCurveSpeed::default();
        let out = nc.update(None, input(20., 1), None, 1.0);
        assert_eq!(out.to_bits(), NO_LIMIT_KPH.to_bits());
        let out2 = nc.update(
            Some(NaviCurvePoint {
                distance: 100.,
                curvature: 1. / 120.,
            }),
            input(20., 1),
            None,
            1.05,
        );
        assert_eq!(out2.to_bits(), NO_LIMIT_KPH.to_bits());
    }

    #[test]
    fn only_a_curve_ahead_on_an_active_route_is_handed_to_the_planner() {
        let mut nc = NaviCurveSpeed::default();
        let point = |distance| {
            Some(NaviCurvePoint {
                distance,
                curvature: 1. / 50.,
            })
        };
        nc.update(point(200.), input(20., 1), None, 1.0);
        let ahead = nc.ahead().unwrap();
        // 2.2 m/s2 of lateral acceleration on a radius of 50 m.
        assert!(ahead.distance == 200. && (ahead.speed - 110_f64.sqrt()).abs() < 1e-9);
        for (time, point, state) in [(1.05, point(0.), 1), (1.1, None, 1), (1.15, point(50.), 2)] {
            nc.update(point, input(20., state), None, time);
            assert_eq!(nc.ahead(), None, "{time}");
        }
        nc.update(point(50.), input(20., 1), None, 1.2);
        assert!(nc.ahead().is_some());
        nc.update(point(50.), input(f64::NAN, 1), None, 1.25);
        assert_eq!(nc.ahead(), None);
    }

    #[test]
    fn approach_and_release_respect_rate_limits() {
        let mut nc = NaviCurveSpeed::default();
        let pt = NaviCurvePoint {
            distance: 80.,
            curvature: 1. / 50.,
        };
        let mut prev = nc.update(Some(pt), input(20., 1), None, 1.0);
        assert!(prev < 0., "left curve must be signed negative");
        for step in 1..=40 {
            let t = 1.0 + f64::from(step) * 0.05;
            let cur = nc.update(Some(pt), input(20., 1), None, t);
            assert!(cur < 0.);
            prev = cur;
        }
        let lowered = prev.abs();
        assert!(lowered < 72.);
        // Release when point disappears: rise <= 7.2 * 0.05 = 0.36 km/h per tick.
        let mut last = lowered;
        for step in 41..=60 {
            let t = 1.0 + f64::from(step) * 0.05;
            let cur = nc.update(None, input(20., 1), None, t).abs();
            assert!(cur - last <= 0.36 + 1e-9, "step rise {}", cur - last);
            last = cur;
        }
    }

    #[test]
    fn recalculation_holds_lowered_target_for_3s_then_releases() {
        let mut nc = NaviCurveSpeed::default();
        let pt = NaviCurvePoint {
            distance: 50.,
            curvature: -1. / 50., // right curve -> positive
        };
        for step in 0..=60 {
            nc.update(Some(pt), input(20., 1), None, 1.0 + f64::from(step) * 0.05);
        }
        let held = nc.output();
        assert!(held < 68.);
        // 60 ticks of 0.05 s = 3.0 s in recalculation (state 2): output must hold exact value.
        for step in 1..=60 {
            let t = 4.0 + f64::from(step) * 0.05;
            let out = nc.update(None, input(20., 2), None, t);
            assert_eq!(out, held, "held at step {step}");
        }
        // After 3.0 s, release at <= 0.36 km/h per tick.
        let next = nc.update(None, input(20., 2), None, 7.05);
        assert!(next > held && next - held <= 0.36 + 1e-9);
    }

    #[test]
    fn recalculation_without_prior_demand_creates_no_demand() {
        let mut nc = NaviCurveSpeed::default();
        let out = nc.update(
            Some(NaviCurvePoint {
                distance: 50.,
                curvature: 1. / 50.,
            }),
            input(20., 2),
            None,
            1.0,
        );
        assert_eq!(out.to_bits(), NO_LIMIT_KPH.to_bits());
    }

    #[test]
    fn passed_point_drops_when_camera_curvature_below_30_percent() {
        let mut nc = NaviCurveSpeed::default();
        let pt_ahead = NaviCurvePoint {
            distance: 40.,
            curvature: 1. / 50.,
        };
        for step in 0..=40 {
            nc.update(
                Some(pt_ahead),
                input(20., 1),
                Some(&flat_model(0.)),
                1.0 + f64::from(step) * 0.05,
            );
        }
        let lowered = nc.output();
        assert!(lowered < 72.);
        // At distance == 0 with camera seeing 35% of navi curvature, point is kept (continues lowering).
        let pt_passed = NaviCurvePoint {
            distance: 0.,
            curvature: 1. / 50.,
        };
        let kept = nc
            .update(
                Some(pt_passed),
                input(20., 1),
                Some(&flat_model(0.35 / 50.)),
                3.05,
            )
            .abs();
        assert!(kept < lowered);
        // With straight camera (0 < 30% of 1/50), target is dropped and releases.
        let released = nc
            .update(Some(pt_passed), input(20., 1), Some(&flat_model(0.)), 3.10)
            .abs();
        assert!(released > kept && released - kept <= 0.36 + 1e-9);
    }

    #[test]
    fn invalid_inputs_and_time_gap_reset_to_no_limit() {
        let mut nc = NaviCurveSpeed::default();
        let pt = NaviCurvePoint {
            distance: 40.,
            curvature: 1. / 50.,
        };
        nc.update(Some(pt), input(20., 1), None, 1.0);
        assert!(nc.output() < NO_LIMIT_KPH);
        assert_eq!(
            nc.update(Some(pt), input(f64::NAN, 1), None, 1.05)
                .to_bits(),
            NO_LIMIT_KPH.to_bits()
        );
        assert_eq!(
            nc.update(Some(pt), input(-1., 1), None, 1.10).to_bits(),
            NO_LIMIT_KPH.to_bits()
        );
        nc.update(Some(pt), input(20., 1), None, 1.15);
        assert!(nc.output() < NO_LIMIT_KPH);
        assert_eq!(
            nc.update(Some(pt), input(20., 1), None, 2.0).to_bits(),
            NO_LIMIT_KPH.to_bits()
        );
    }

    #[test]
    fn check3_recalc_budget_single_3s_no_refill_boundary_and_guidance_end() {
        let mut nc = NaviCurveSpeed::default();
        let pt = NaviCurvePoint {
            distance: 50.,
            curvature: -1. / 50.,
        };
        let mut t = 1.0;
        for _ in 0..=80 {
            nc.update(Some(pt), input(20., 1), None, t);
            t += 0.05;
        }
        let start = nc.output();
        assert!(start < 65.);
        // CHECK-3 exact sequence: 4x (59 ticks state 2 + 1 tick empty state 1) = 12 s total.
        // Only 3 s total may be held; remaining ~9 s must release at 7.2 km/h/s (~64.8 km/h rise).
        for _ in 0..4 {
            for _ in 0..59 {
                nc.update(None, input(20., 2), None, t);
                t += 0.05;
            }
            nc.update(None, input(20., 1), None, t);
            t += 0.05;
        }
        assert!(
            nc.output() > start + 60.,
            "repeated state-2/empty-state-1 must not refill 3 s budget: start={start} end={}",
            nc.output()
        );

        // Boundary tick: remaining budget 0.05 s with dt = 0.20 s must release 7.2 * 0.15 = 1.08 km/h.
        let mut b = NaviCurveSpeed::default();
        let mut tb = 1.0;
        for _ in 0..=80 {
            b.update(Some(pt), input(20., 1), None, tb);
            tb += 0.05;
        }
        let held = b.output();
        for _ in 0..59 {
            b.update(None, input(20., 2), None, tb);
            tb += 0.05;
        }
        assert_eq!(b.output(), held);
        // 0.05 s remaining in budget; step by 0.20 s -> 0.15 s excess released = 1.08 km/h.
        tb += 0.15; // total dt = 0.20 since last update (tb already had +0.05)
        let after = b.update(None, input(20., 2), None, tb);
        assert!(
            (after - (held + 7.2 * 0.15)).abs() < 1e-6,
            "boundary tick: held={held} after={after}"
        );

        // Guidance end (state 0 or 3) disarms holding so subsequent state 2 does not re-hold.
        for end_state in [0u8, 3] {
            let mut g = NaviCurveSpeed::default();
            let mut tg = 1.0;
            for _ in 0..=80 {
                g.update(Some(pt), input(20., 1), None, tg);
                tg += 0.05;
            }
            let before = g.update(None, input(20., end_state), None, tg);
            tg += 0.05;
            let next = g.update(None, input(20., 2), None, tg);
            assert!(
                (next - (before + 0.36)).abs() < 1e-6,
                "state {end_state} must disarm recalc hold: before={before} next={next}"
            );
        }
    }

    #[test]
    fn check5_passed_point_unknown_model_latch_and_far_bend() {
        let mut nc = NaviCurveSpeed::default();
        let pt_ahead = NaviCurvePoint {
            distance: 40.,
            curvature: 1. / 50.,
        };
        let pt_passed = NaviCurvePoint {
            distance: 0.,
            curvature: 1. / 50.,
        };
        let mut t = 1.0;
        for _ in 0..=60 {
            nc.update(Some(pt_ahead), input(20., 1), Some(&flat_model(0.)), t);
            t += 0.05;
        }
        let lowered = nc.output();
        // 1. Missing model (None) at distance == 0 must NOT lower output further.
        let with_none = nc.update(Some(pt_passed), input(20., 1), None, t).abs();
        assert_eq!(with_none, lowered);
        t += 0.05;
        // 2. Distant bend only at 57–60 m (3 m spacing -> indices 19, 20) must be rejected by 30 m window.
        let mut far_bend = flat_model(0.);
        far_bend.yaw_rate[19] = -0.0064 * 15.;
        far_bend.yaw_rate[20] = -0.0064 * 15.;
        let after_far = nc
            .update(Some(pt_passed), input(20., 1), Some(&far_bend), t)
            .abs();
        assert!(
            after_far > lowered,
            "57-60 m bend must not confirm passed straight point"
        );
        t += 0.05;
        // 3. Latch: once rejected, the same passed point cannot re-enter even if model flickers back.
        let latched = nc
            .update(
                Some(pt_passed),
                input(20., 1),
                Some(&flat_model(0.5 / 50.)),
                t,
            )
            .abs();
        assert!(
            latched > after_far,
            "rejected passed point must stay latched: after_far={after_far} latched={latched}"
        );
    }

    #[test]
    fn check6_below_ego_descent_rate_and_30_percent_threshold_boundary() {
        // Mutation killer 1: below-ego descent must be <= 0.9 m/s2 * 3.6 * 0.05 = 0.162 km/h per tick.
        let mut nc = NaviCurveSpeed::default();
        let pt = NaviCurvePoint {
            distance: 20.,
            curvature: 1. / 40.,
        };
        let mut t = 1.0;
        let mut prev = nc.update(Some(pt), input(20., 1), None, t).abs();
        let mut checked_below = 0;
        for _ in 0..80 {
            t += 0.05;
            let cur = nc.update(Some(pt), input(20., 1), None, t).abs();
            if prev <= 72. + 1e-6 {
                let drop = prev - cur;
                assert!(
                    drop <= 0.162 + 1e-6,
                    "below-ego descent {drop} exceeded 0.162 km/h per 50 ms"
                );
                if drop > 0.05 {
                    checked_below += 1;
                }
            }
            prev = cur;
        }
        assert!(checked_below >= 10);

        // Mutation killer 2: 29.9% rejected, 30.0% confirmed.
        let curv = 1. / 50.;
        assert_eq!(
            camera_confirm_passed_curve(&flat_model(0.299 * curv), curv),
            PassedConfirm::Rejected
        );
        assert_eq!(
            camera_confirm_passed_curve(&flat_model(0.300 * curv), curv),
            PassedConfirm::Confirmed
        );
    }
}
