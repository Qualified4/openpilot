//! ABI 12 path curve fit used by the extended cluster panel.

use ccnc_map::{
    mode0::Model,
    radar::lanes::{numpy_interp, valid_curve, Curve, GeometryInput},
};

use super::LaneFrame;

fn lookahead(speed: f64) -> f64 {
    30. + ((speed - 20.) / 80.).clamp(0., 1.) * 50.
}

fn fit_samples(y: [f64; 5], span: f64, residual: bool) -> (f64, f64) {
    let half = span * 0.5;
    let quadratic = (4. * y[0] - 2. * y[1] - 4. * y[2] - 2. * y[3] + 4. * y[4]) / 7.;
    let slope = (-y[0] - 0.5 * y[1] + 0.5 * y[3] + y[4]) / (2.5 * half);
    let curvature = -3600. * quadratic / (half * half * (1. + slope * slope).powf(1.5));
    let max_error = if residual {
        let mean = y.into_iter().sum::<f64>() / 5.;
        [-1., -0.5, 0., 0.5, 1.]
            .into_iter()
            .zip(y)
            .map(|(t, y)| {
                let fitted = mean - quadratic * 0.5 + slope * half * t + quadratic * t * t;
                (y - fitted).abs()
            })
            .fold(0., f64::max)
    } else {
        0.
    };
    (curvature, max_error)
}

fn fit_curve(path: &Curve, start: f64, end: f64, residual: bool) -> (f64, f64) {
    let step = (end - start) * 0.25;
    let y = [
        start,
        start + step,
        start + 2. * step,
        start + 3. * step,
        end,
    ]
    .map(|x| numpy_interp(path, x));
    fit_samples(y, end - start, residual)
}

fn clip_curve(curvature: f64) -> f64 {
    curvature.clamp(-15., 15.)
}

fn road_curve(
    mut path: Curve,
    stds: &[f64],
    lines: &GeometryInput,
    speed: f64,
    changing: bool,
) -> Option<f64> {
    if path.0.len() != path.1.len()
        || path.0.len() != stds.len()
        || !stds.iter().all(|v| v.is_finite())
    {
        return None;
    }
    let trusted = stds.iter().position(|&std| std > 0.8).unwrap_or(stds.len());
    path.0.truncate(trusted);
    path.1.truncate(trusted);
    if !valid_curve(&path) {
        return None;
    }
    let available = path.0[trusted - 1];
    let end = (lookahead(speed) + if changing { speed / 3.6 * 2. } else { 0. }).min(available);
    let start = if changing {
        20_f64.max(end * 0.5)
    } else {
        0_f64.max(path.0[0])
    };
    if end - start < 20. {
        return None;
    }
    let target = clip_curve(fit_curve(&path, start, end, false).0);
    if !changing
        || path.0[0] > 0.
        || fit_curve(&path, 0., end, true).1 <= 0.02
        || lines.lines.len() < 3
    {
        return Some(target);
    }
    let inner = [&lines.lines[1], &lines.lines[2]];
    if !inner
        .into_iter()
        .all(|line| valid_curve(line) && line.0[0] <= 0. && line.0[line.0.len() - 1] >= 30.)
    {
        return Some(target);
    }
    let [left, right] = inner.map(|line| [0., 7.5, 15., 22.5, 30.].map(|x| numpy_interp(line, x)));
    let left_curve = fit_samples(left, 30., false).0;
    let right_curve = fit_samples(right, 30., false).0;
    if !right
        .into_iter()
        .zip(left)
        .all(|(r, l)| (2.3..=4.8).contains(&(r - l)))
        || (right_curve - left_curve).abs() > 3.
    {
        return Some(target);
    }
    let local = (left_curve + right_curve) * 0.5;
    Some(
        if (fit_curve(&path, 0., 30., false).0 - local).abs() > 0.5 {
            clip_curve(local)
        } else {
            target
        },
    )
}

pub(super) struct Curvature {
    value: f64,
    valid_time: f64,
    target: Option<f64>,
    in_fallback: bool,
}

impl Default for Curvature {
    fn default() -> Self {
        Self {
            value: 0.,
            valid_time: f64::NEG_INFINITY,
            target: None,
            in_fallback: false,
        }
    }
}

impl Curvature {
    pub(super) fn update(
        &mut self,
        model: Option<&Model>,
        frame: LaneFrame,
        speed: f64,
        steering: f64,
        changing: bool,
        absent: bool,
    ) -> Option<f64> {
        if frame.fresh {
            self.target = model.and_then(|m| {
                road_curve(m.path.clone(), &m.path_std, &m.geometry, speed, changing)
            });
            if self.target.is_some() {
                self.valid_time = frame.now;
            }
        }
        let expired = frame.now - self.valid_time > 0.35;
        if model.is_none() || expired {
            self.target = None;
        }
        let use_fallback = absent || (self.target.is_none() && expired);
        if use_fallback {
            self.in_fallback = true;
            if steering.is_finite() {
                self.value = clip_curve(steering / 3.);
                Some((steering / 3.).round_ties_even())
            } else {
                let step = -self.value * -(-frame.dt / 0.25).exp_m1();
                self.value += step.clamp(-10. * frame.dt, 10. * frame.dt);
                None
            }
        } else {
            if self.in_fallback {
                self.in_fallback = false;
                let current = if steering.is_finite() {
                    clip_curve(steering / 3.)
                } else {
                    0.
                };
                if current * self.value <= 0. || current.abs() < self.value.abs() {
                    self.value = current;
                }
            }
            let target = self.target.unwrap_or(self.value);
            let step = (target - self.value) * -(-frame.dt / 0.25).exp_m1();
            self.value += step.clamp(-10. * frame.dt, 10. * frame.dt);
            Some(self.value.round_ties_even())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ccnc_lane_curve_ignores_heading_and_untrusted_tail() {
        let x = vec![0., 10., 20., 30., 40., 80., 1.];
        let y = x.iter().map(|x| x * 0.1).collect();
        let lines = GeometryInput {
            lines: vec![],
            probs: vec![],
            edges: vec![],
        };
        let path = (x, y);
        let stds = [0., 0., 0., 0., 0., 0., 0.9];
        assert!(road_curve(path, &stds, &lines, 60., false).unwrap().abs() < 1e-12);
    }

    #[test]
    fn ccnc_lane_curve_rejects_invalid_paths() {
        let lines = GeometryInput::default();
        for (xs, ys, stds) in [
            (vec![], vec![], vec![]),
            (vec![0., 30.], vec![], vec![0., 0.]),
            (vec![0., 30.], vec![0., f64::NAN], vec![0., 0.]),
            (vec![0., 30.], vec![0., 1.], vec![0., f64::NAN]),
        ] {
            assert_eq!(road_curve((xs, ys), &stds, &lines, 60., true), None);
        }
    }

    #[test]
    fn expired_steering_fallback_tracks_value_and_avoids_zero_snap_on_recovery() {
        let mut curvature = Curvature::default();
        let make_frame = |now: f64| LaneFrame {
            now,
            dt: 0.05,
            fresh: true,
            alpha: 0.2,
        };
        let short_model = Model {
            stamp: 1,
            geometry: GeometryInput::default(),
            path: (vec![0., 5., 10.], vec![0., 0.5, 2.0]),
            path_std: vec![0.1, 0.1, 0.1],
            road_edge_stds: vec![1., 1.],
            first_lead: None,
            yaw: 0.,
            lane_change_direction: None,
            lane_change_active: false,
            lane_change_pending: false,
            leads: Vec::new(),
        };
        // Drive expired fallback during a sharp right turn (steering = -180 deg -> -60 raw, clamped -15).
        for i in 0..20 {
            let out = curvature.update(
                Some(&short_model),
                make_frame(1.0 + i as f64 * 0.05),
                18.,
                -180.,
                false,
                false,
            );
            assert_eq!(out, Some(-60.));
        }
        // Recover road_curve (trusted path >= 20 m) while still turning right: must NOT snap to 0.
        let recovered_model = Model {
            path: (vec![0., 10., 20., 30.], vec![0., 0.1, 0.4, 0.9]),
            path_std: vec![0.1; 4],
            ..short_model
        };
        let recovered = curvature
            .update(
                Some(&recovered_model),
                make_frame(2.0),
                19.,
                -168.,
                false,
                false,
            )
            .unwrap();
        assert!(
            recovered <= -14.,
            "curvature must continue smoothly from fallback (-15) instead of snapping to 0, got {recovered}"
        );
    }

    #[test]
    fn expired_fallback_recovery_clears_residual_on_straight_and_opposite_turn() {
        let make_frame = |now: f64| LaneFrame {
            now,
            dt: 0.05,
            fresh: true,
            alpha: 0.2,
        };
        let make_model = |path: (Vec<f64>, Vec<f64>), path_std: Vec<f64>| Model {
            stamp: 1,
            geometry: GeometryInput::default(),
            path,
            path_std,
            road_edge_stds: vec![1., 1.],
            first_lead: None,
            yaw: 0.,
            lane_change_direction: None,
            lane_change_active: false,
            lane_change_pending: false,
            leads: Vec::new(),
        };
        let short_model = make_model((vec![0., 5., 10.], vec![0., 0.5, 2.0]), vec![0.1; 3]);

        // (b) Sharp right turn (-180 deg) followed by straight steering (0 deg) + straight road_curve:
        // must immediately converge to 0 without -14 residual.
        let mut straight_crv = Curvature::default();
        for i in 0..20 {
            assert_eq!(
                straight_crv.update(
                    Some(&short_model),
                    make_frame(1.0 + i as f64 * 0.05),
                    18.,
                    -180.,
                    false,
                    false,
                ),
                Some(-60.)
            );
        }
        let straight_model = make_model((vec![0., 10., 20., 30.], vec![0., 0., 0., 0.]), vec![0.1; 4]);
        let out_straight = straight_crv
            .update(Some(&straight_model), make_frame(2.0), 25., 0., false, false)
            .unwrap();
        assert_eq!(
            out_straight, 0.,
            "straight recovery after sharp fallback must not retain -14 residual, got {out_straight}"
        );

        // (c) Sharp right turn (-180 deg) followed by opposite left steering (+30 deg) + left road_curve:
        // must immediately adopt positive sign without negative residual.
        let mut opposite_crv = Curvature::default();
        for i in 0..20 {
            assert_eq!(
                opposite_crv.update(
                    Some(&short_model),
                    make_frame(1.0 + i as f64 * 0.05),
                    18.,
                    -180.,
                    false,
                    false,
                ),
                Some(-60.)
            );
        }
        let left_curve_model = make_model(
            (vec![0., 10., 20., 30.], vec![0., -0.2, -0.8, -1.8]),
            vec![0.1; 4],
        );
        let out_opposite = opposite_crv
            .update(
                Some(&left_curve_model),
                make_frame(2.0),
                25.,
                30.,
                false,
                false,
            )
            .unwrap();
        assert!(
            out_opposite > 0.,
            "opposite-turn recovery must not retain negative fallback sign, got {out_opposite}"
        );
    }
}
