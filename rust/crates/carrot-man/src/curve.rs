//! Source: curve_speed.py, geometry envelope and fresh-frame release policy.
use serde::{Deserialize, Serialize};

pub const NO_LIMIT_KPH: f64 = 250.;
/// Fastest descent (m/s2) of the published curve target.
pub const FALL_RATE: f64 = 2.2;
/// Seconds of travel kept for the planner before the 1 m/s2 approach to a curve.
const RESPONSE_TIME: f64 = 1.4;
// The first 25 model timestamps (10 * (i / 32)^2) are within six seconds.
const CURVE_POINTS: usize = 25;
const MAX_GAP: f64 = 0.5;
const EMA_TAU: f64 = 0.35;
const MAX_STEP_TIME: f64 = 0.08;
const RISE_KPH_S: f64 = 14.4;
const NORMAL_RISE_KPH_S: f64 = 7.2;
const SHARP_RECOVERY_S: f64 = 2.;
const FALL_ABOVE_EGO_KPH_S: f64 = 40.;
const SHARP_FALL_KPH_S: f64 = 48.;
const SHARP_CONFIRM_S: f64 = 0.12;
const SHARP_HOLD_S: f64 = 0.25;

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct ModelPath {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
    pub velocity: Vec<f64>,
    pub yaw_rate: Vec<f64>,
    #[serde(default)]
    pub cruise_cluster_kph: Option<f64>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveInput {
    pub v_ego: f64,
    pub sensitivity: f64,
    pub lower_limit_kph: f64,
    pub speed_ratio: f64,
    pub a_ego: f64,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveSpeed {
    pub approach_kph: f64,
    pub curve_kph: f64,
    pub distance: f64,
    pub direction: f64,
    #[serde(default)]
    sharp: Option<SharpCurve>,
    #[serde(default)]
    cruise_cluster_kph: Option<f64>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
struct SharpCurve {
    target: f64,
    direction: f64,
}

impl Default for CurveSpeed {
    fn default() -> Self {
        Self {
            approach_kph: NO_LIMIT_KPH,
            curve_kph: NO_LIMIT_KPH,
            distance: 0.,
            direction: 1.,
            sharp: None,
            cruise_cluster_kph: None,
        }
    }
}

pub fn curve_speed(model: &ModelPath, input: CurveInput) -> Option<CurveSpeed> {
    let CurveInput {
        v_ego,
        sensitivity,
        lower_limit_kph,
        speed_ratio,
        a_ego,
    } = input;
    if [v_ego, sensitivity, lower_limit_kph, speed_ratio, a_ego]
        .iter()
        .any(|v| !v.is_finite())
        || sensitivity <= 0.
        || v_ego < 0.
        || [
            &model.x,
            &model.y,
            &model.z,
            &model.velocity,
            &model.yaw_rate,
        ]
        .iter()
        .any(|v| v.len() != 33)
    {
        return None;
    }
    let ratio = if speed_ratio > 0.5 && speed_ratio <= 1.2 {
        speed_ratio
    } else {
        1.
    };
    if [&model.x, &model.y, &model.z]
        .iter()
        .any(|v| v[..CURVE_POINTS].iter().any(|x| !x.is_finite()))
    {
        return None;
    }
    let mut distance = [0.; CURVE_POINTS];
    for i in 1..CURVE_POINTS {
        let sum = (model.x[i] - model.x[i - 1]).powi(2)
            + (model.y[i] - model.y[i - 1]).powi(2)
            + (model.z[i] - model.z[i - 1]).powi(2);
        distance[i] = distance[i - 1] + sum.sqrt();
    }
    let valid: [bool; CURVE_POINTS] = std::array::from_fn(|i| {
        model.velocity[i].is_finite() && model.yaw_rate[i].is_finite() && model.velocity[i] >= 3.
    });
    let curvature: [f64; CURVE_POINTS] = std::array::from_fn(|i| {
        if valid[i] {
            model.yaw_rate[i] / model.velocity[i]
        } else {
            0.
        }
    });
    let max_distance = 180_f64.min(30_f64.max(v_ego * 6.));
    // carrot reserved 1.6-2.4 s of travel (v * (1 + (a + 1) / 1.6)) before
    // the 1 m/s2 approach: at 76 km/h it ignored the first ~36 m of a curve
    // it already saw and left the rest to a late, steep drop. One second
    // was too short for a sharp curve at 95 km/h: the planner reached
    // -0.5 m/s2 only 0.5 s before the apex.
    let _ = a_ego;
    let response_distance = RESPONSE_TIME * v_ego;
    let floor = lower_limit_kph.max(5.) * ratio / 3.6;
    let lateral_budget = 1.9 / sensitivity.clamp(0.5, 3.);
    let sharp_distance = (3.5 * v_ego).clamp(40., 60.);
    let mut best = CurveSpeed::default();
    let mut sharp: Option<SharpCurve> = None;
    let mut found = false;
    for i in 0..CURVE_POINTS {
        let start = i.saturating_sub(1).min(CURVE_POINTS - 3);
        if distance[i] > max_distance
            || valid[start..start + 3].iter().any(|v| !v)
            || distance[start + 2] - distance[start] < 0.05
        {
            continue;
        }
        found = true;
        let mut nodes = [curvature[start], curvature[start + 1], curvature[start + 2]];
        nodes.sort_by(f64::total_cmp);
        let curve = nodes[1];
        if curve.abs() < 1e-6 {
            continue;
        }
        if !curve.is_finite() || !distance[i].is_finite() {
            continue;
        }
        let curve_ms = floor.max((lateral_budget / curve.abs()).sqrt());
        let curve_kph = NO_LIMIT_KPH.min(curve_ms * 3.6 / ratio);
        let approach = (curve_ms.powi(2) + 2. * (distance[i] - response_distance).max(0.)).sqrt();
        let approach_kph = NO_LIMIT_KPH.min(approach * 3.6 / ratio);
        let direction = 1_f64.copysign(curve);
        if curve_kph <= 52.
            && distance[i] <= sharp_distance
            && sharp.is_none_or(|previous| approach_kph < previous.target)
        {
            sharp = Some(SharpCurve {
                target: approach_kph,
                direction,
            });
        }
        if approach_kph < best.approach_kph {
            best = CurveSpeed {
                approach_kph,
                curve_kph,
                distance: distance[i],
                direction,
                ..CurveSpeed::default()
            };
        }
    }
    best.sharp = sharp;
    best.cruise_cluster_kph = model.cruise_cluster_kph;
    found.then_some(best)
}

#[derive(Clone, Debug, Serialize)]
pub struct VisionCurveSpeed {
    pub output: f64,
    #[serde(skip)]
    pub ego_kph: Option<f64>,
    ema: Option<f64>,
    prior_raw: Option<(f64, f64)>,
    target: f64,
    ceiling: f64,
    direction: f64,
    last_tick: Option<f64>,
    last_model: Option<u64>,
    last_good: Option<(u64, f64)>,
    sharp_pending: Option<(f64, u64)>,
    sharp: Option<(SharpCurve, f64)>,
    last_sharp_confirmation: Option<f64>,
    direction_pending: Option<(f64, u64, u8)>,
    trend: f64,
    reversal_since: Option<f64>,
}

impl Default for VisionCurveSpeed {
    fn default() -> Self {
        Self {
            output: NO_LIMIT_KPH,
            ego_kph: None,
            ema: None,
            prior_raw: None,
            target: NO_LIMIT_KPH,
            ceiling: NO_LIMIT_KPH,
            direction: 1.,
            last_tick: None,
            last_model: None,
            last_good: None,
            sharp_pending: None,
            sharp: None,
            last_sharp_confirmation: None,
            direction_pending: None,
            trend: 0.,
            reversal_since: None,
        }
    }
}

impl VisionCurveSpeed {
    pub fn update(&mut self, result: Option<CurveSpeed>, now: f64, model_time: Option<f64>) -> f64 {
        let seconds = model_time.unwrap_or(now);
        let stamp = (seconds.is_finite() && seconds >= 0.)
            .then(|| ((seconds * 1e9) as u64).saturating_add(1));
        self.update_nanos(result, now, stamp)
    }

    fn reset(&mut self) -> f64 {
        *self = Self::default();
        self.output
    }

    pub fn update_nanos(
        &mut self,
        result: Option<CurveSpeed>,
        now: f64,
        model_time: Option<u64>,
    ) -> f64 {
        let Some(stamp) = model_time.filter(|stamp| *stamp > 0) else {
            return self.reset();
        };
        let dt = self.last_tick.map_or(0., |previous| now - previous);
        if !now.is_finite()
            || self
                .ego_kph
                .is_some_and(|speed| !speed.is_finite() || speed < 0.)
            || self.last_tick.is_some() && (dt <= 0. || dt > MAX_GAP)
            || self.last_model.is_some_and(|prior| stamp < prior)
        {
            return self.reset();
        }
        self.last_tick = Some(now);
        let ego_boundary = self
            .ego_kph
            .filter(|v| v.is_finite() && *v >= 0.)
            .map(|v| v + 3.);
        if self.last_model != Some(stamp) {
            self.last_model = Some(stamp);
            if let Some(result) = result.filter(valid_result) {
                if self
                    .last_good
                    .is_some_and(|(prior, _)| stamp - prior > 500_000_000)
                {
                    return self.reset();
                }
                self.accept(result, stamp, now, ego_boundary);
            } else {
                self.sharp_pending = None;
                self.direction_pending = None;
                self.prior_raw = None;
            }
        }
        if self
            .last_good
            .is_some_and(|(_, good_at)| now - good_at > MAX_GAP)
        {
            return self.reset();
        }
        if self
            .sharp
            .is_some_and(|(_, seen)| now - seen > SHARP_HOLD_S)
        {
            self.sharp = None;
        }
        let sharp = self.sharp.map(|(curve, _)| curve.target);
        let target = sharp.map_or(self.target, |value| self.target.min(value));
        self.slew(
            target,
            sharp.is_some(),
            ego_boundary,
            now,
            dt.min(MAX_STEP_TIME),
        );
        self.output * self.direction
    }

    fn accept(&mut self, result: CurveSpeed, stamp: u64, now: f64, ego_boundary: Option<f64>) {
        let dt_model = self
            .last_good
            .map_or(0., |(previous, _)| (stamp - previous) as f64 * 1e-9);
        self.last_good = Some((stamp, now));
        self.update_direction(result, stamp, now);

        let ceiling = result
            .cruise_cluster_kph
            .filter(|speed| (5. ..=200.).contains(speed))
            .map_or(115., |speed| speed + 1.)
            .max(ego_boundary.unwrap_or(0.))
            .min(NO_LIMIT_KPH);
        self.ceiling = ceiling;
        let raw = result.approach_kph;
        let active = raw < ceiling;
        let mut previous = self.ema.unwrap_or(raw);
        if active {
            previous = previous.min(ceiling);
            let unbound_gap = self.output - ceiling;
            // A nearby, already tracked target can approach the ceiling continuously.
            if ego_boundary.is_some()
                && (unbound_gap > 45. || (self.sharp.is_some() && unbound_gap > 12.))
            {
                self.output = ceiling;
                self.reversal_since = None;
                self.trend = -1.;
            }
        }
        let alpha = -(-dt_model / EMA_TAU).exp_m1();
        let ema = previous + alpha * (raw - previous);
        self.ema = Some(ema);
        // Preserve a coherent trough while the time filter rejects single-frame noise.
        let confirmed = self.prior_raw.filter(|(previous, direction)| {
            *direction == result.direction
                && (raw - previous).abs() <= 8.
                && dt_model <= SHARP_CONFIRM_S
                && raw < NO_LIMIT_KPH
        });
        self.target = confirmed.map_or(ema, |(previous, _)| ema.min(previous.max(raw) + 0.75));
        // Pre-position the output in the non-binding band before engagement.
        if self.output > ceiling {
            self.target = self.target.min(raw.max(ceiling));
        }
        self.prior_raw = Some((raw, result.direction));
    }

    fn update_direction(&mut self, result: CurveSpeed, stamp: u64, now: f64) {
        if let Some(curve) = result.sharp {
            let confirmed = self.sharp_pending.is_some_and(|(direction, previous)| {
                direction == curve.direction && (stamp - previous) as f64 * 1e-9 <= SHARP_CONFIRM_S
            });
            self.sharp_pending = Some((curve.direction, stamp));
            if confirmed {
                self.last_sharp_confirmation = Some(now);
                // An improving sample cannot extend the lifetime of the previous minimum.
                let keep_minimum = self.sharp.is_some_and(|(prior, min_seen)| {
                    prior.direction == curve.direction
                        && curve.target > prior.target
                        && now - min_seen < SHARP_HOLD_S
                });
                if !keep_minimum {
                    self.sharp = Some((curve, now));
                }
                self.direction = curve.direction;
                self.direction_pending = None;
                return;
            }
        } else {
            self.sharp_pending = None;
        }

        if result.approach_kph == NO_LIMIT_KPH || result.direction == self.direction {
            self.direction_pending = None;
            return;
        }
        let (first, count) = self
            .direction_pending
            .filter(|(direction, _, _)| *direction == result.direction)
            .map_or((stamp, 1), |(_, time, count)| {
                (time, count.saturating_add(1))
            });
        if count >= 3 && stamp - first >= 100_000_000 {
            self.direction = result.direction;
            if self
                .sharp
                .is_some_and(|(curve, _)| curve.direction != self.direction)
            {
                self.sharp = None;
            }
            self.direction_pending = None;
        } else {
            self.direction_pending = Some((result.direction, first, count));
        }
    }

    fn slew(&mut self, target: f64, sharp: bool, boundary: Option<f64>, now: f64, step: f64) {
        let delta = target - self.output;
        let urgent = sharp && delta < 0.;
        let direction = delta.signum();
        let reversing = self.trend * direction < 0.;
        // Keep the confirmed trough, but ignore small reversals when it falls out of the EMA.
        let deadband = if sharp {
            0.
        } else if reversing {
            1.25
        } else {
            0.75
        };
        if delta.abs() <= deadband {
            self.reversal_since = None;
            return;
        }
        let steering_to_ceiling =
            delta < 0. && target >= self.ceiling && self.output > self.ceiling;
        if !urgent && !steering_to_ceiling && reversing {
            let since = *self.reversal_since.get_or_insert(now);
            if now - since < 0.15 {
                return;
            }
        }
        self.reversal_since = None;
        self.trend = direction;
        if delta > 0. {
            let recovering = self.output < self.ceiling
                && self
                    .last_sharp_confirmation
                    .is_some_and(|time| now - time <= SHARP_RECOVERY_S);
            let rate = if recovering {
                RISE_KPH_S
            } else {
                NORMAL_RISE_KPH_S
            };
            self.output = target.min(self.output + rate * step);
            return;
        }
        let above = if sharp {
            SHARP_FALL_KPH_S
        } else {
            FALL_ABOVE_EGO_KPH_S
        };
        let boundary = boundary.unwrap_or(self.output);
        let upper_time = ((self.output - boundary).max(0.) / above).min(step);
        let next = self.output - upper_time * above - (step - upper_time) * (FALL_RATE * 3.6);
        self.output = target.max(next);
    }
}

fn valid_result(result: &CurveSpeed) -> bool {
    (0. ..=NO_LIMIT_KPH).contains(&result.approach_kph)
        && (0. ..=NO_LIMIT_KPH).contains(&result.curve_kph)
        && result.distance.is_finite()
        && matches!(result.direction, -1. | 1.)
        && result.sharp.is_none_or(|sharp| {
            (0. ..=NO_LIMIT_KPH).contains(&sharp.target) && matches!(sharp.direction, -1. | 1.)
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn six_second_window_includes_the_last_curve_sample_only() {
        let end = (0_u32..33)
            .take_while(|i| f64::from(*i).powi(2) / 1024. * 10. <= 6.)
            .count();
        assert_eq!(CURVE_POINTS, end);
        let mut model = ModelPath {
            x: (0..33).map(f64::from).collect(),
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![10.; 33],
            yaw_rate: vec![0.; 33],
            ..Default::default()
        };
        let input = CurveInput {
            v_ego: 25.,
            sensitivity: 1.,
            lower_limit_kph: 5.,
            speed_ratio: 1.,
            a_ego: 0.,
        };
        model.x[end] = f64::NAN;
        model.yaw_rate[end - 2..end].fill(-0.2);
        let speed = curve_speed(&model, input).unwrap();
        assert_eq!(speed.distance, 23.);
        assert_eq!(speed.direction, -1.);
        assert_eq!(speed.curve_kph.to_bits(), (95_f64.sqrt() * 3.6).to_bits());
        assert_eq!(speed.approach_kph.to_bits(), speed.curve_kph.to_bits());
        model.velocity[end - 1] = 2.;
        assert_eq!(curve_speed(&model, input).unwrap().curve_kph, NO_LIMIT_KPH);
        model.x[end - 1] = f64::NAN;
        assert!(curve_speed(&model, input).is_none());
    }

    fn frame(target: f64, direction: f64, sharp: bool) -> CurveSpeed {
        CurveSpeed {
            approach_kph: target,
            curve_kph: target,
            distance: 32.,
            direction,
            sharp: sharp.then_some(SharpCurve { target, direction }),
            cruise_cluster_kph: Some(60.),
        }
    }

    fn send(vision: &mut VisionCurveSpeed, tick: u32, curve: CurveSpeed) -> f64 {
        vision.ego_kph = Some(30.);
        vision.update_nanos(
            Some(curve),
            f64::from(tick) * 0.05,
            Some(u64::from(tick) * 50_000_000 + 1),
        )
    }

    #[test]
    fn a_sharp_turn_engages_from_cruise_with_a_limited_step_and_keeps_its_floor() {
        let mut vision = VisionCurveSpeed::default();
        assert_eq!(send(&mut vision, 0, frame(250., 1., false)), 250.);
        let mut last = send(&mut vision, 1, frame(30., -1., true));
        assert!((59. ..=61.).contains(&last.abs()));
        for tick in 2..30 {
            let next = send(&mut vision, tick, frame(30., -1., true));
            assert!(next.is_finite() && next.abs() >= 30.);
            assert!((last.abs() - next.abs()).abs() < 5.);
            if tick == 2 {
                assert!(next < 0. && next.abs() < 59.);
            }
            last = next;
        }
        assert_eq!(last, -30.);
        for tick in 30..45 {
            let next = send(&mut vision, tick, frame(250., 1., false));
            assert!((last.abs() - next.abs()).abs() <= 0.721);
            last = next;
        }
    }

    #[test]
    fn an_unwinding_corner_cannot_keep_a_stale_apex_speed() {
        let mut vision = VisionCurveSpeed::default();
        for tick in 0..35 {
            send(&mut vision, tick, frame(30., -1., true));
        }
        assert_eq!(vision.output, 30.);

        // Once through the apex, sharper-looking model nodes remain visible
        // while the target and the cluster speed rise out of the corner.
        for tick in 35_u32..65 {
            let elapsed = f64::from(tick - 35) * 0.05;
            let cluster = 29. + 5. * elapsed;
            let (target, still_sharp) = match tick {
                35..=39 => (37., true),
                40..=44 => (42., true),
                45..=49 => (50., true),
                _ => (80., false),
            };
            let previous = vision.output;
            vision.ego_kph = Some(cluster);
            let current = vision
                .update_nanos(
                    Some(frame(target, -1., still_sharp)),
                    f64::from(tick) * 0.05,
                    Some(u64::from(tick) * 50_000_000 + 1),
                )
                .abs();
            assert!(current - previous <= 0.721);
            if elapsed >= 0.5 {
                assert!(
                    current > 30. && current >= cluster,
                    "{elapsed}: {current} < {cluster}"
                );
            }
        }
        assert!(vision.output >= 45.);
    }

    #[test]
    fn a_new_confirmed_sharp_direction_changes_the_sign_on_the_same_tick() {
        let mut vision = VisionCurveSpeed::default();
        send(&mut vision, 0, frame(30., -1., true));
        assert!(send(&mut vision, 1, frame(30., -1., true)) < 0.);
        assert!(send(&mut vision, 2, frame(31., 1., true)) < 0.);
        assert!(send(&mut vision, 3, frame(31., 1., true)) > 0.);
    }

    #[test]
    fn unusable_samples_and_discontinuous_time_reset_instead_of_reusing_geometry() {
        let mut vision = VisionCurveSpeed::default();
        let sample = frame(35., -1., true);
        for now in [0., 0.51, f64::NAN, f64::INFINITY, -0.01] {
            send(&mut vision, 0, sample);
            assert_eq!(vision.update_nanos(Some(sample), now, Some(2)), 250.);
        }
        send(&mut vision, 0, sample);
        let boundary = vision.update_nanos(Some(sample), 0.5, Some(500_000_001));
        assert!((57. ..61.).contains(&boundary.abs()));
        assert_eq!(vision.update_nanos(None, 0.55, None), 250.);
        send(&mut vision, 0, sample);
        let invalid = frame(f64::NAN, -1., true);
        for tick in 1..11 {
            send(&mut vision, tick, invalid);
        }
        assert_eq!(send(&mut vision, 11, invalid), 250.);
        assert_eq!(send(&mut vision, 12, sample), 61.);
    }

    /// One node carries the curve; everything before it is straight.
    fn curve_at(distance: f64, curvature: f64, speed: f64) -> ModelPath {
        let x: Vec<_> = (0_u32..33)
            .map(|i| speed * 10. * f64::from(i).powi(2) / 1024.)
            .collect();
        ModelPath {
            yaw_rate: x
                .iter()
                .map(|x| {
                    if *x >= distance {
                        curvature * speed
                    } else {
                        0.
                    }
                })
                .collect(),
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![speed; 33],
            cruise_cluster_kph: Some(100.),
            x,
        }
    }

    fn approach_to(distance: f64, curvature: f64, v_ego: f64) -> CurveSpeed {
        curve_speed(
            &curve_at(distance, curvature, v_ego),
            CurveInput {
                v_ego,
                sensitivity: 0.8,
                lower_limit_kph: 30.,
                speed_ratio: 1.,
                a_ego: 0.,
            },
        )
        .unwrap()
    }

    #[test]
    fn a_sharp_curve_binds_before_the_apex_but_not_from_far_away() {
        // 26.5 m/s into a curve for about 23.5 m/s.
        let (speed, curvature) = (26.5, 0.0043);
        let far = approach_to(120., curvature, speed);
        assert!(far.approach_kph > speed * 3.6, "{}", far.approach_kph);
        let near = approach_to(60., curvature, speed);
        assert!(near.approach_kph < speed * 3.6, "{}", near.approach_kph);
        assert!(near.approach_kph > near.curve_kph);
    }

    #[test]
    fn a_mild_curve_never_limits_the_current_speed() {
        for distance in [5., 30., 60., 120.] {
            assert!(approach_to(distance, 0.0025, 26.5).approach_kph > 26.5 * 3.6);
        }
    }

    #[test]
    fn the_published_target_descends_at_the_fall_rate_below_the_current_speed() {
        let mut vision = VisionCurveSpeed::default();
        let mut outputs = Vec::new();
        for tick in 0_u32..40 {
            vision.ego_kph = Some(90.);
            outputs.push(vision.update_nanos(
                Some(frame(60., 1., false)),
                f64::from(tick) * 0.05,
                Some(u64::from(tick) * 50_000_000 + 1),
            ));
        }
        let steps: Vec<_> = outputs
            .windows(2)
            .filter(|pair| pair[0] < 92. && pair[1] > 62.)
            .map(|pair| pair[0] - pair[1])
            .collect();
        assert!(steps.len() > 5);
        assert!(steps
            .iter()
            .all(|step| (step - FALL_RATE * 3.6 * 0.05).abs() < 1e-9));
    }

    #[test]
    fn duplicate_stamp_does_not_confirm_a_sharp_turn() {
        let mut vision = VisionCurveSpeed::default();
        let sample = frame(35., -1., true);
        send(&mut vision, 0, sample);
        assert!(vision.update_nanos(Some(sample), 0.05, Some(1)) > 0.);
        assert!(send(&mut vision, 2, sample) < 0.);
    }
}
