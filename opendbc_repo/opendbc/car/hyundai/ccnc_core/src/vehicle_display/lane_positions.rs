//! The 0x161 lane panel and the lane positions shared with rear vehicle offsets.

use std::collections::VecDeque;

use ccnc_map::cmap::{MapOut, STATUS_SPINE_LOCKED};
use pyo3::exceptions::PyIndexError;
use pyo3::intern;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyFloat};

use crate::display_filter::{self, fixed, value};
use crate::model_v2::{numpy_interp, valid_curve, GeometryInput};
use crate::pymath::{py_max, py_min};

use super::lane_curvature::Curvature;

/// Hysteresis half-band around the ±0.50 lane boundary when wrapping `u_ego` into `[-0.5, +0.5]`.
const SPINE_WRAP_HYST: f64 = 0.02;
/// Exponential blend time constant (seconds) after `World-Spine Lock` releases.
const SPINE_UNLOCK_BLEND_TAU: f64 = 0.60;
/// Maximum duration to keep blending after unlock (`3 * tau`, weight < 5%).
const SPINE_UNLOCK_BLEND_MAX: f64 = 1.80;

/// Modulo-wrap physical lateral lane coordinate `u_ego` into `[-0.5, +0.5]` with ±0.02 hysteresis
/// at the exact lane boundary (±0.50), returning `(u_161, wrapped_across_boundary)`.
fn wrap_spine_u(u_ego: f64, prev: Option<f64>) -> (f64, bool) {
    let mut u_norm = u_ego - u_ego.round();
    if u_norm < -0.5 {
        u_norm += 1.0;
    } else if u_norm > 0.5 {
        u_norm -= 1.0;
    }
    if let Some(p) = prev {
        if (u_norm - p).abs() > 0.5 {
            if p > 0.0 && u_norm < 0.0 && (u_norm + 0.5) < SPINE_WRAP_HYST {
                return (0.5, false);
            }
            if p < 0.0 && u_norm > 0.0 && (0.5 - u_norm) < SPINE_WRAP_HYST {
                return (-0.5, false);
            }
            return (u_norm, true);
        }
    }
    (u_norm, false)
}

/// Convert wrapped normalized lateral coordinate `u_161 in [-0.5, +0.5]` and lane width `w`
/// into left/right cluster lane distances `[d_L, d_R]`.
fn spine_lane_distances(u_161: f64, w: f64) -> [f64; 2] {
    [
        (w * (0.5 + u_161)).clamp(0.0, w),
        (w * (0.5 - u_161)).clamp(0.0, w),
    ]
}

#[pyclass]
struct LanePositions {
    last: Option<f64>,
    reader: Option<Py<PyAny>>,
    stamp: Option<u64>,
    direction: Option<bool>,
    motion: VecDeque<(f64, f64, f64)>,
    hold_start: Option<f64>,
    hold_speed: f64,
    phase_min: f64,
    escaped: usize,
    draw_center: bool,
    hold: bool,
    alpha: f64,
    width: f64,
    curvature: Curvature,
    // #277 Plan B: World-Spine Lock direct 0x161 lane position state.
    spine_was_locked: bool,
    spine_prev_u: Option<f64>,
    spine_crossed: bool,
    spine_last_pos: Option<[f64; 2]>,
    spine_unlock_t: Option<f64>,
}

impl LanePositions {
    fn new() -> Self {
        Self {
            last: None,
            reader: None,
            stamp: None,
            direction: None,
            motion: VecDeque::new(),
            hold_start: None,
            hold_speed: 0.,
            phase_min: 10.,
            escaped: 0,
            draw_center: false,
            hold: false,
            alpha: 0.2,
            width: 3.,
            curvature: Curvature::default(),
            spine_was_locked: false,
            spine_prev_u: None,
            spine_crossed: false,
            spine_last_pos: None,
            spine_unlock_t: None,
        }
    }

    fn clear_spine(&mut self) {
        self.spine_was_locked = false;
        self.spine_prev_u = None;
        self.spine_crossed = false;
        self.spine_last_pos = None;
        self.spine_unlock_t = None;
    }

    fn clear_motion(&mut self) {
        self.motion.clear();
        self.direction = None;
        self.hold_start = None;
        self.hold_speed = 0.;
    }

    fn clear_phase(&mut self) {
        self.phase_min = 10.;
        self.escaped = 0;
        self.draw_center = false;
        self.hold = false;
    }

    fn start_hold(&mut self, now: f64) {
        self.hold_start = Some(now);
        self.hold_speed = 0.;
        let m = &self.motion;
        if m.len() < 4
            || now - m.back().unwrap().0 > 0.15
            || m.back().unwrap().0 - m[0].0 < 0.15
            || m.iter()
                .zip(m.iter().skip(1))
                .any(|(a, b)| !(0. < b.0 - a.0 && b.0 - a.0 <= 0.15))
        {
            return;
        }
        let mut speed = [0.; 2];
        for (i, speed) in speed.iter_mut().enumerate() {
            let mut values: Vec<_> = m.iter().map(|p| if i == 0 { p.1 } else { p.2 }).collect();
            if !values.iter().all(|v| v.is_finite()) {
                return;
            }
            values.sort_by(f64::total_cmp);
            if values[values.len() - 1] - values[0] > 0.6 {
                return;
            }
            let middle = values.len() / 2;
            *speed = if values.len() % 2 == 0 {
                (values[middle - 1] + values[middle]) / 2.
            } else {
                values[middle]
            };
        }
        if speed.into_iter().all(|v| (0.1..=1.5).contains(&v)) && (speed[0] - speed[1]).abs() <= 0.4
        {
            self.hold_speed = py_min(speed[0], speed[1]);
        }
    }

    fn observe(&mut self, lines: &GeometryInput, left: bool, fresh: bool, now: f64, speed: f64) {
        if self.direction != Some(left) {
            self.clear_motion();
        }
        self.direction = Some(left);
        if self.draw_center || !fresh {
            return;
        }
        let left_line = &lines.lines[1];
        let right_line = &lines.lines[2];
        if !(2.3..=4.8).contains(&(right_line.1[0] - left_line.1[0])) {
            self.motion.clear();
            return;
        }
        if ![left_line, right_line]
            .into_iter()
            .all(|curve| valid_curve(curve) && curve.0[0] <= 0. && curve.0[curve.0.len() - 1] >= 5.)
        {
            self.motion.clear();
            return;
        }
        let sign = if left { 1. } else { -1. };
        let [l, r] = [left_line, right_line].map(|curve| {
            let [y0, y1, y2] = [0., 2.5, 5.].map(|x| numpy_interp(curve, x));
            sign * speed / 3.6 * (-3. * y0 + 4. * y1 - y2) / 5.
        });
        if self.motion.len() == 8 {
            self.motion.pop_front();
        }
        self.motion.push_back((now, l, r));
    }

    #[allow(clippy::too_many_arguments)]
    fn draw<'py>(
        &mut self,
        display: &Bound<'py, PyDict>,
        state: &Bound<'py, PyAny>,
        out: &Bound<'py, PyAny>,
        md: &Bound<'py, PyAny>,
        raw: Option<&[u8]>,
        lines: &GeometryInput,
        now: f64,
        drive_speed: f64,
        desire: i64,
        lat_enabled: bool,
        map_out: Option<&MapOut>,
    ) -> PyResult<()> {
        let py = state.py();
        let left = get!(state, "l_lane_f");
        let right = get!(state, "r_lane_f");
        let filters = [&left, &right];
        let elapsed = self.last.map(|last| now - last);
        let clock_reset = elapsed.is_none_or(|dt| !(0. ..=0.15).contains(&dt));
        if clock_reset {
            self.clear_motion();
            self.clear_phase();
            self.clear_spine();
            self.alpha = 0.2;
            self.curvature = Curvature::default();
            self.stamp = None;
            self.reader = None;
            if elapsed.is_some() {
                for filter in filters {
                    put!(filter, "_alpha" => get!(filter, "_a_min"));
                }
            }
        }
        let dt = elapsed
            .filter(|&dt| dt >= 0.)
            .map_or(0.05, |dt| py_min(0.15, py_max(0., dt)));
        self.last = Some(now);
        let stamp: Option<u64> = md
            .getattr_opt(intern!(py, "timestampEof"))?
            .map_or(Ok(None), |v| v.extract())?;
        let fresh = !md.is_none()
            && if stamp.is_some_and(|v| v > 0) {
                stamp != self.stamp
            } else {
                self.reader.as_ref().is_none_or(|old| !old.bind(py).is(md))
            };
        self.stamp = stamp;
        self.reader = if md.is_none() {
            None
        } else {
            Some(md.clone().unbind())
        };

        let left_blinker = get!(out, "leftBlinker").is_truthy()?;
        let right_blinker = get!(out, "rightBlinker").is_truthy()?;
        let auto = matches!(desire, 3 | 4);
        let blinking = left_blinker != right_blinker;
        let changing = auto || (blinking && drive_speed > 20.);
        let absent = model_absent(lines);
        let curvature = self.curvature.update(
            out,
            md,
            raw,
            lines,
            drive_speed,
            now,
            dt,
            fresh,
            absent,
            changing,
        )?;
        display.set_item(
            intern!(py, "LANELINE_CURVATURE"),
            py_min(curvature.abs(), 15.) as i64 - i64::from(curvature < 0.),
        )?;
        display.set_item(
            intern!(py, "LANELINE_CURVATURE_DIRECTION"),
            i64::from(curvature < 0.),
        )?;

        if lines.probs.len() < 3 {
            return Err(PyIndexError::new_err("missing lane probability"));
        }
        let target_alpha = if changing { 0.6 } else { 0.2 };
        let alpha = self.alpha + py_min(py_max(target_alpha - self.alpha, -2. * dt), 2. * dt);
        if alpha != self.alpha {
            self.alpha = alpha;
            for filter in filters {
                put!(filter, "_alpha" => py_min(py_max(alpha, 0.001), 1.));
            }
        }

        let current = |i: usize| {
            lines
                .lines
                .get(i)
                .and_then(|c| c.1.first())
                .map(|v| v.abs())
                .ok_or_else(|| PyIndexError::new_err("missing lane position"))
        };
        let mut targets = [current(1)?, current(2)?];
        let l_valid = lines.probs[1] > 0.3 || auto || blinking;
        let r_valid = lines.probs[2] > 0.3 || auto || blinking;
        match (l_valid, r_valid) {
            (false, false) => targets = [1.5; 2],
            (false, true) => targets[0] = self.width - targets[1],
            (true, false) => targets[1] = self.width - targets[0],
            (true, true) => {}
        }

        let apply = |targets: [f64; 2]| -> PyResult<[f64; 2]> {
            Ok([
                fixed(filters[0], PyFloat::new(py, targets[0]).as_any())?,
                fixed(filters[1], PyFloat::new(py, targets[1]).as_any())?,
            ])
        };

        // #277 Plan B: When ccnc_mapd reports World-Spine Lock with a valid lane width [2.5, 4.5],
        // drive 0x161 directly from the physical lateral coordinate u_ego wrapped at ±0.50 (±0.02 hyst),
        // bypassing the model RNN interpolation flip/hold heuristic. On lock release, blend smoothly
        // back to the model lane positions with tau = 0.60 s.
        let spine_input = map_out.and_then(|map| {
            let locked = (map.status & STATUS_SPINE_LOCKED) != 0;
            let w = f64::from(map.lane_width);
            let u = f64::from(map.ego_lane_coord);
            (locked && u.is_finite() && (2.5..=4.5).contains(&w)).then_some((u, w))
        });

        let positions = if let Some((u_ego, w)) = spine_input {
            if !self.spine_was_locked {
                self.clear_motion();
                self.clear_phase();
                self.spine_was_locked = true;
                self.spine_prev_u = None;
                self.spine_crossed = false;
                self.spine_unlock_t = None;
            }
            let (u_161, wrapped) = wrap_spine_u(u_ego, self.spine_prev_u);
            if wrapped {
                self.spine_crossed = true;
            }
            self.spine_prev_u = Some(u_161);
            self.width = w;
            let pos = spine_lane_distances(u_161, w);
            self.spine_last_pos = Some(pos);
            for i in 0..2 {
                display_filter::reset(filters[i], pos[i])?;
            }
            if auto {
                if self.spine_crossed {
                    display.set_item(intern!(py, "LANE_HIGHLIGHT"), 1)?;
                    display.set_item(intern!(py, "LANE_HIGHLIGHT_DISTANCE"), 60)?;
                } else {
                    display.set_item(
                        if desire == 3 {
                            intern!(py, "LANE_LEFT")
                        } else {
                            intern!(py, "LANE_RIGHT")
                        },
                        1,
                    )?;
                }
            }
            pos
        } else {
            if self.spine_was_locked {
                self.spine_was_locked = false;
                self.spine_prev_u = None;
                self.spine_crossed = false;
                self.spine_unlock_t = Some(now);
            }
            let blending = self
                .spine_unlock_t
                .and_then(|t0| {
                    let dt_unlock = now - t0;
                    (dt_unlock >= 0.0 && dt_unlock < SPINE_UNLOCK_BLEND_MAX)
                        .then_some((-dt_unlock / SPINE_UNLOCK_BLEND_TAU).exp())
                })
                .zip(self.spine_last_pos);

            if let Some((w_old, last_pos)) = blending {
                self.clear_motion();
                self.clear_phase();
                let model_pos = apply(targets)?;
                let pos = [
                    w_old * last_pos[0] + (1.0 - w_old) * model_pos[0],
                    w_old * last_pos[1] + (1.0 - w_old) * model_pos[1],
                ];
                let width = pos[0] + pos[1];
                if 2. < width && width < 4.6 {
                    self.width = width;
                }
                pos
            } else {
                self.spine_unlock_t = None;
                self.spine_last_pos = None;
                if changing {
            let moving_left = if auto { desire == 3 } else { left_blinker };
            let side = usize::from(!moving_left);
            if self.direction.is_some_and(|other| other != moving_left) {
                self.clear_motion();
                self.clear_phase();
            }
            if !self.draw_center {
                let raw = targets[side];
                let shifted = raw < 0.1 || (self.phase_min < 0.5 && raw - self.phase_min > 0.3);
                self.phase_min = py_min(self.phase_min, raw);
                if shifted {
                    self.start_hold(now);
                    self.draw_center = true;
                    self.hold = true;
                    self.phase_min = 6.;
                    self.escaped = 0;
                    display_filter::reset(filters[1 - side], value(filters[side])?)?;
                }
            }
            let positions = if self.hold {
                let swapped = targets[1 - side];
                self.phase_min = py_min(self.phase_min, swapped);
                if swapped - self.phase_min > 0.1 {
                    self.escaped += usize::from(fresh);
                    if self.escaped >= 2 {
                        self.hold = false;
                    }
                } else {
                    self.escaped = 0;
                }
                let progress = self.hold_start.map_or(0., |start| {
                    let t = py_min(0.6, py_max(0., now - start));
                    py_min(0.45, self.hold_speed * (t - t * t / 1.2))
                });
                let hold = py_max(progress, self.escaped as f64 * 0.1);
                let targets = if moving_left {
                    [self.width - hold, hold]
                } else {
                    [hold, self.width - hold]
                };
                for i in 0..2 {
                    display_filter::reset(filters[i], targets[i])?;
                }
                targets
            } else if self.draw_center {
                let step = 3. * dt;
                for i in 0..2 {
                    let previous = value(filters[i])?;
                    targets[i] = previous + py_min(py_max(targets[i] - previous, -step), step);
                }
                apply(targets)?
            } else {
                apply(targets)?
            };
            if auto {
                if self.draw_center {
                    display.set_item(intern!(py, "LANE_HIGHLIGHT"), 1)?;
                    display.set_item(intern!(py, "LANE_HIGHLIGHT_DISTANCE"), 60)?;
                } else {
                    display.set_item(
                        if desire == 3 {
                            intern!(py, "LANE_LEFT")
                        } else {
                            intern!(py, "LANE_RIGHT")
                        },
                        1,
                    )?;
                }
            } else if (positions[0] - positions[1]).abs() < self.width / 5. {
                self.clear_phase();
            }
            self.observe(lines, moving_left, fresh, now, drive_speed);
            positions
        } else {
            self.clear_motion();
            self.clear_phase();
            let positions = apply(targets)?;
            let width = positions[0] + positions[1];
            if 2. < width && width < 4.6 {
                self.width = width;
            }
            positions
        }
            }
        };
        let encode = |x| (py_min(py_max(x, 0.), 3.) * 10.).round_ties_even();
        let l = encode(positions[0]);
        let r = encode(positions[1]);
        if !l.is_finite() || !r.is_finite() {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "nonfinite lane position",
            ));
        }
        display.set_item(intern!(py, "LANELINE_LEFT_POSITION"), l as i64)?;
        display.set_item(intern!(py, "LANELINE_RIGHT_POSITION"), r as i64)?;

        if lat_enabled {
            let lca = |warning: bool,
                       other: bool,
                       available: &Bound<'py, pyo3::types::PyString>|
             -> PyResult<i32> {
                Ok(if warning {
                    1
                } else if other || !get!(md, "meta").getattr(available)?.is_truthy()? {
                    4
                } else {
                    2
                })
            };
            let left = lca(
                get!(out, "leftBlindspot").is_truthy()?,
                right_blinker,
                intern!(py, "laneChangeAvailableLeft"),
            )?;
            display.set_item(intern!(py, "LCA_LEFT_ICON"), left)?;
            let right = lca(
                get!(out, "rightBlindspot").is_truthy()?,
                left_blinker,
                intern!(py, "laneChangeAvailableRight"),
            )?;
            display.set_item(intern!(py, "LCA_RIGHT_ICON"), right)?;
        }
        Ok(())
    }
}

pub(super) type LanePanel<'py> = (Bound<'py, PyDict>, i64, bool, Option<i64>);

fn model_absent(lines: &GeometryInput) -> bool {
    lines.probs.len() < 3
        || lines.lines.len() < 3
        || lines.lines[1].1.is_empty()
        || lines.lines[2].1.is_empty()
}

fn highlight(previous: i64, accel: f64, mode: i64, speed: f64) -> i64 {
    if (previous == 4 && accel < -1. && speed > 1.) || (previous == 5 && mode != 4 && accel > 5.) {
        previous
    } else if accel < -10. {
        4
    } else if mode == 4 || accel > 10. {
        5
    } else if mode < 3 {
        3
    } else {
        0
    }
}

fn hdp_alert(state: &Bound<'_, PyAny>, display: &Bound<'_, PyDict>, absent: bool) -> PyResult<()> {
    const HDP_ALERT_SENDS: i64 = 100; // Five seconds at 20 Hz.
    let pending = get!(state, "hdp_alert_pending").is_truthy()?;
    let armed = get!(state, "hdp_alert_armed").is_truthy()?;
    let mut left: i64 = get!(state, "hdp_alert_left").extract()?;
    if pending || (absent && armed) {
        put!(state, "hdp_alert_pending" => false, "hdp_alert_armed" => false);
        left = HDP_ALERT_SENDS;
    }
    if !absent && (!armed || pending) {
        put!(state, "hdp_alert_armed" => true);
    }
    let alert = intern!(state.py(), "ALERTS_5");
    if left > 0 {
        put!(state, "hdp_alert_left" => left - 1);
        if !display
            .get_item(alert)?
            .map_or(Ok(false), |v| v.is_truthy())?
        {
            display.set_item(alert, 19)?;
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
pub(super) fn draw<'py>(
    state: &Bound<'py, PyAny>,
    cs: &Bound<'py, PyAny>,
    md: &Bound<'py, PyAny>,
    raw: Option<&[u8]>,
    frame: i64,
    lines: &GeometryInput,
    panel: &LanePanel<'py>,
    map_out: Option<&MapOut>,
) -> PyResult<()> {
    let (_, desire, lat_enabled, drive_mode) = *panel;
    let display = &panel.0;
    let py = state.py();
    let out = get!(cs, "out");
    let speed = get!(out, "vEgo").extract::<f64>()? * 3.6;
    if let Some(mode) = drive_mode {
        let accel = get!(out, "aEgo").extract::<f64>()? * 3.6;
        let color = get!(state, "drive_lane_color");
        let value = highlight(get!(color, "state").extract()?, accel, mode, speed);
        put!(color, "state" => value);
        let scaled = py_max(0., py_min(1., speed / 80.));
        display.set_item(
            intern!(py, "LANE_HIGHLIGHT_DISTANCE"),
            (3. + 57. * scaled.powf(1.5)) as i64,
        )?;
        display.set_item(intern!(py, "LANE_HIGHLIGHT"), value)?;
    }
    hdp_alert(state, display, model_absent(lines))?;
    let geometry = get!(state, "lane_geometry");
    let name = intern!(py, "_rust_lanes");
    let lane = if let Some(previous) = geometry.getattr_opt(name)? {
        previous.cast_into::<LanePositions>()?
    } else {
        let lane = Bound::new(py, LanePositions::new())?;
        geometry.setattr(name, &lane)?;
        lane
    };
    let result = lane.try_borrow_mut()?.draw(
        display,
        state,
        &out,
        md,
        raw,
        lines,
        frame as f64 * 0.01,
        speed,
        desire,
        lat_enabled,
        map_out,
    );
    if result.is_err() {
        if !model_absent(lines) {
            for (key, value) in [
                ("LANELINE_LEFT_POSITION", 30),
                ("LANELINE_RIGHT_POSITION", 30),
                ("LANE_HIGHLIGHT", 3),
                ("LANE_HIGHLIGHT_DISTANCE", 60),
                ("LANE_LEFT", 1),
                ("LANE_RIGHT", 1),
                ("LKA_ICON", 1),
            ] {
                display.set_item(key, value)?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spine_u_wraps_smoothly_at_lane_boundary_with_hysteresis_and_coshifting() {
        // Right lane change: u_ego advances 0.0 -> +0.49 -> +0.51 (held by hyst) -> +0.53 (wraps)
        // -> +0.54 -> co-shift to -0.45 (continuous!) -> 0.0.
        let (u0, w0) = wrap_spine_u(0.0, None);
        assert!((u0 - 0.0).abs() < 1e-9 && !w0);
        assert_eq!(spine_lane_distances(u0, 3.5), [1.75, 1.75]);

        let (u1, w1) = wrap_spine_u(0.49, Some(u0));
        assert!((u1 - 0.49).abs() < 1e-9 && !w1);
        let d1 = spine_lane_distances(u1, 3.5);
        assert!((d1[0] - 3.465).abs() < 1e-6 && (d1[1] - 0.035).abs() < 1e-6);

        // Within +0.02 hysteresis past +0.50: stays clamped at +0.50 without chattering.
        let (u2, w2) = wrap_spine_u(0.51, Some(u1));
        assert!((u2 - 0.50).abs() < 1e-9 && !w2);
        let d2 = spine_lane_distances(u2, 3.5);
        assert!((d2[0] - 3.5).abs() < 1e-6 && d2[1].abs() < 1e-6);

        // Past +0.52: wraps cleanly to -0.47 (left line near 0, right line near W).
        let (u3, w3) = wrap_spine_u(0.53, Some(u2));
        assert!((u3 - (-0.47)).abs() < 1e-9 && w3);
        let d3 = spine_lane_distances(u3, 3.5);
        assert!((d3[0] - 0.105).abs() < 1e-6 && (d3[1] - 3.395).abs() < 1e-6);

        // Jitter back to +0.495 does not bounce across boundary due to hysteresis.
        let (u4, w4) = wrap_spine_u(0.495, Some(u3));
        assert!((u4 - (-0.50)).abs() < 1e-9 && !w4);

        // Co-shift at u_ego = +0.55 -> -0.45 is continuous (no wrap jump).
        let (u5, w5) = wrap_spine_u(-0.45, Some(u3));
        assert!((u5 - (-0.45)).abs() < 1e-9 && !w5);
        let d5 = spine_lane_distances(u5, 3.5);
        assert!((d5[0] - 0.175).abs() < 1e-6 && (d5[1] - 3.325).abs() < 1e-6);
    }
}
