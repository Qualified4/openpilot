//! Filtered model lanes for the extended cluster and the mode 0 rear offsets.

use std::collections::VecDeque;

use ccnc_map::{
    cmap::{MapOut, STATUS_SPINE_LOCKED},
    input::map_events::CarState,
    mode0::Model,
    radar::lanes::{numpy_interp, valid_curve, GeometryInput},
};

mod curvature;
use curvature::Curvature;

#[derive(Clone, Copy, Default)]
pub struct LaneOutput {
    pub model_lanes_present: bool,
    pub positions: Option<[f64; 2]>,
    pub curvature: Option<f64>,
    pub parked: bool,
    pub crossed: bool,
    pub auto_side: Option<usize>,
}

struct LaneFilter {
    value: f64,
    samples: VecDeque<f64>,
}

impl Default for LaneFilter {
    fn default() -> Self {
        Self {
            value: 1.5,
            samples: VecDeque::from([1.5; 3]),
        }
    }
}

impl LaneFilter {
    fn apply(&mut self, target: f64, alpha: f64) -> f64 {
        if self.samples.len() == 3 {
            self.samples.pop_front();
        }
        self.samples.push_back(target);
        let mut ordered = [0.; 3];
        let samples = &mut ordered[..self.samples.len()];
        for (out, &sample) in samples.iter_mut().zip(&self.samples) {
            *out = sample;
        }
        samples.sort_by(f64::total_cmp);
        self.value = alpha * samples[samples.len() / 2] + (1. - alpha) * self.value;
        self.value
    }

    fn reset(&mut self, value: f64) {
        self.value = value;
        self.samples.clear();
    }
}

struct Change {
    side: usize,
    minimum: f64,
    crossed: bool,
    hold: Option<(f64, f64)>,
    escaped: usize,
    motion: VecDeque<(f64, [f64; 2])>,
}

impl Change {
    fn new(side: usize) -> Self {
        Self {
            side,
            minimum: 10.,
            crossed: false,
            hold: None,
            escaped: 0,
            motion: VecDeque::new(),
        }
    }

    fn observe(&mut self, lines: &GeometryInput, fresh: bool, now: f64, speed: f64) {
        if !fresh || self.crossed {
            return;
        }
        let (Some(left), Some(right)) = (lines.lines.get(1), lines.lines.get(2)) else {
            self.motion.clear();
            return;
        };
        if ![left, right]
            .into_iter()
            .all(|line| valid_curve(line) && line.0[0] <= 0. && line.0[line.0.len() - 1] >= 5.)
            || !(2.3..=4.8).contains(&(right.1[0] - left.1[0]))
        {
            self.motion.clear();
            return;
        }
        let sign = if self.side == 0 { 1. } else { -1. };
        let velocities = [left, right].map(|line| {
            let [near, mid, far] = [0., 2.5, 5.].map(|x| numpy_interp(line, x));
            sign * speed * (-3. * near + 4. * mid - far) / 5.
        });
        if self.motion.len() == 8 {
            self.motion.pop_front();
        }
        self.motion.push_back((now, velocities));
    }

    fn crossing_speed(&self, now: f64) -> f64 {
        let motion = &self.motion;
        if motion.len() < 4
            || now - motion.back().unwrap().0 > 0.15
            || motion.back().unwrap().0 - motion[0].0 < 0.15 - 1e-9
            || motion.iter().zip(motion.iter().skip(1)).any(|(a, b)| {
                let dt = b.0 - a.0;
                dt <= 0. || dt > 0.15
            })
        {
            return 0.;
        }
        let mut median = [0.; 2];
        for (side, value) in median.iter_mut().enumerate() {
            let mut samples = [0.; 8];
            let samples = &mut samples[..motion.len()];
            for (out, (_, speed)) in samples.iter_mut().zip(motion) {
                *out = speed[side];
            }
            if !samples.iter().all(|v| v.is_finite()) {
                return 0.;
            }
            samples.sort_by(f64::total_cmp);
            if samples.last().unwrap() - samples[0] > 0.6 {
                return 0.;
            }
            let m = samples.len() / 2;
            *value = (samples[m] + samples[(samples.len() - 1) / 2]) * 0.5;
        }
        if median.iter().all(|v| (0.1..=1.5).contains(v)) && (median[0] - median[1]).abs() <= 0.4 {
            median[0].min(median[1])
        } else {
            0.
        }
    }

    fn positions(
        &mut self,
        filters: &mut [LaneFilter; 2],
        mut targets: [f64; 2],
        width: f64,
        frame: LaneFrame,
    ) -> [f64; 2] {
        let side = self.side;
        if !self.crossed {
            let raw = targets[side];
            let shifted = raw < 0.1 || (self.minimum < 0.5 && raw - self.minimum > 0.3);
            self.minimum = self.minimum.min(raw);
            if shifted {
                self.hold = Some((frame.now, self.crossing_speed(frame.now)));
                self.crossed = true;
                self.minimum = 6.;
                let previous = filters[side].value;
                filters[1 - side].reset(previous);
            }
        }
        if let Some((start, velocity)) = self.hold {
            let swapped = targets[1 - side];
            self.minimum = self.minimum.min(swapped);
            if swapped - self.minimum > 0.1 {
                self.escaped += usize::from(frame.fresh);
                if self.escaped >= 2 {
                    self.hold = None;
                }
            } else {
                self.escaped = 0;
            }
            let t = (frame.now - start).clamp(0., 0.6);
            let travel = (velocity * (t - t * t / 1.2)).min(0.45);
            let hold = travel.max(self.escaped as f64 * 0.1);
            targets[side] = width - hold;
            targets[1 - side] = hold;
            for (filter, target) in filters.iter_mut().zip(targets) {
                filter.reset(target);
            }
            return targets;
        }
        if self.crossed {
            for (target, filter) in targets.iter_mut().zip(filters.iter()) {
                let step = 3. * frame.dt;
                *target = filter.value + (*target - filter.value).clamp(-step, step);
            }
        }
        std::array::from_fn(|i| filters[i].apply(targets[i], frame.alpha))
    }
}

#[derive(Clone, Copy)]
struct LaneFrame {
    now: f64,
    dt: f64,
    fresh: bool,
    alpha: f64,
}

#[derive(Default)]
struct Parking {
    hidden: bool,
    distance: f64,
    exit_distance: f64,
    fast_s: f64,
    guard_until: Option<f64>,
    no_model_s: f64,
}

impl Parking {
    fn update(&mut self, frame: LaneFrame, model: Option<&Model>, speed: f64, changing: bool) {
        let Some((probs, edges)) =
            model.and_then(|m| Some((m.geometry.probs.get(1..3)?, m.road_edge_stds.get(..2)?)))
        else {
            self.no_model_s += frame.dt;
            if self.no_model_s >= 1. {
                self.hidden = false;
                self.distance = 0.;
            }
            return;
        };
        self.no_model_s = 0.;
        if changing {
            self.guard_until = Some(frame.now + 3.);
        }
        let probability = probs[0].max(probs[1]);
        if !self.hidden {
            if self.guard_until.is_some_and(|until| frame.now < until) {
                self.distance = 0.;
            } else if speed >= 0.5 {
                let lot = probability < 0.2 && edges[0].min(edges[1]) > 1.5 && speed <= 4.5;
                self.distance = if lot {
                    self.distance + speed * frame.dt
                } else {
                    0.
                };
                if self.distance >= 5. {
                    self.hidden = true;
                    self.exit_distance = 0.;
                    self.fast_s = 0.;
                }
            }
        } else {
            self.fast_s = if speed >= 24. / 3.6 {
                self.fast_s + frame.dt
            } else {
                0.
            };
            if speed >= 0.5 {
                self.exit_distance = if probability >= 0.5 {
                    self.exit_distance + speed * frame.dt
                } else {
                    0.
                };
            }
            if self.exit_distance >= 10. || self.fast_s >= 1. {
                self.hidden = false;
                self.distance = 0.;
            }
        }
    }
}

pub(super) struct LanePanel {
    filters: [LaneFilter; 2],
    width: f64,
    alpha: f64,
    last: Option<u64>,
    model_stamp: Option<u64>,
    change: Option<Change>,
    curvature: Curvature,
    parking: Parking,
    spine: Spine,
}

#[derive(Default)]
struct Spine {
    previous: Option<f64>,
    crossed: bool,
    positions: Option<[f64; 2]>,
    unlocked_at: Option<f64>,
}

impl Spine {
    fn update(&mut self, now: f64, map: Option<&MapOut>) -> Option<[f64; 2]> {
        let locked = map.and_then(|map| {
            let u = f64::from(map.ego_lane_coord);
            let w = f64::from(map.lane_width);
            (map.status & STATUS_SPINE_LOCKED != 0 && u.is_finite() && (2.5..=4.5).contains(&w))
                .then_some((u, w))
        });
        if let Some((u, width)) = locked {
            let mut u = u - u.round();
            if let Some(previous) = self.previous {
                if (u - previous).abs() > 0.5 {
                    if u.is_sign_negative() != previous.is_sign_negative() && 0.5 - u.abs() < 0.02 {
                        u = 0.5_f64.copysign(previous);
                    } else {
                        self.crossed = true;
                    }
                }
            }
            self.previous = Some(u);
            self.unlocked_at = None;
            self.positions = Some([width * (0.5 + u), width * (0.5 - u)]);
            self.positions
        } else {
            if self.previous.take().is_some() {
                self.crossed = false;
                self.unlocked_at = Some(now);
            }
            None
        }
    }

    fn blend(&mut self, now: f64) -> Option<(f64, [f64; 2])> {
        let age = now - self.unlocked_at?;
        if (0. ..1.80).contains(&age) {
            self.positions.map(|pos| ((-age / 0.60).exp(), pos))
        } else {
            *self = Self::default();
            None
        }
    }
}

impl Default for LanePanel {
    fn default() -> Self {
        Self {
            filters: Default::default(),
            width: 3.,
            alpha: 0.2,
            last: None,
            model_stamp: None,
            change: None,
            curvature: Curvature::default(),
            parking: Parking::default(),
            spine: Spine::default(),
        }
    }
}

impl LanePanel {
    pub(super) fn positions(&self) -> [f64; 2] {
        std::array::from_fn(|i| self.filters[i].value)
    }

    pub(super) fn update(
        &mut self,
        now: u64,
        model: Option<&Model>,
        car: CarState,
        steering: f64,
        map: Option<&MapOut>,
    ) -> LaneOutput {
        let model_lanes_present = model.is_some_and(|model| {
            let geometry = &model.geometry;
            geometry.probs.len() >= 3
                && geometry.lines.get(1..=2).is_some_and(|inner| {
                    inner
                        .iter()
                        .all(|line| line.1.first().is_some_and(|y| y.is_finite()))
                })
        });
        if car.reverse || !car.speed.is_finite() {
            self.change = None;
            self.parking = Parking::default();
            self.last = None;
            self.spine = Spine::default();
            return LaneOutput {
                model_lanes_present,
                ..Default::default()
            };
        }
        let elapsed = self
            .last
            .replace(now)
            .and_then(|last| now.checked_sub(last));
        if elapsed.is_none_or(|dt| dt > 150_000_000) {
            self.change = None;
            self.curvature = Curvature::default();
            self.alpha = 0.2;
            self.model_stamp = None;
            self.spine = Spine::default();
        }
        let dt = elapsed.map_or(0.05, |dt| dt.min(150_000_000) as f64 * 1e-9);
        let stamp = model.map(|m| m.stamp);
        let fresh = stamp.is_some() && stamp != self.model_stamp;
        self.model_stamp = stamp;
        let auto_side = model.and_then(|m| m.lane_change_direction);
        let blinking = car.blinkers[0] != car.blinkers[1];
        let speed = car.speed * 3.6;
        let side = auto_side
            .or_else(|| (blinking && speed > 20.).then_some(usize::from(!car.blinkers[0])));
        let target_alpha = if side.is_some() { 0.6 } else { 0.2 };
        self.alpha += (target_alpha - self.alpha).clamp(-2. * dt, 2. * dt);
        let frame = LaneFrame {
            now: now as f64 * 1e-9,
            dt,
            fresh,
            alpha: self.alpha,
        };
        let parking_guard =
            blinking || auto_side.is_some() || model.is_some_and(|model| model.lane_change_pending);
        self.parking.update(frame, model, car.speed, parking_guard);

        let geometry = model.map(|m| &m.geometry);
        let observed: [Option<f64>; 2] = std::array::from_fn(|i| {
            let g = geometry?;
            let &p = g.probs.get(i + 1)?;
            let y = g.lines.get(i + 1)?.1.first()?.abs();
            (y.is_finite() && (p > 0.3 || auto_side.is_some() || blinking)).then_some(y)
        });
        let (spine, blend) = if model_lanes_present {
            (
                self.spine.update(frame.now, map),
                self.spine.blend(frame.now),
            )
        } else {
            (None, None)
        };
        let positions = if let Some(positions) = spine {
            self.change = None;
            self.width = positions[0] + positions[1];
            for (filter, value) in self.filters.iter_mut().zip(positions) {
                filter.reset(value);
            }
            Some(positions)
        } else if let Some(g) = geometry.filter(|g| g.lines.len() >= 3 && g.probs.len() >= 3) {
            let targets = match observed {
                [Some(left), Some(right)] => [left, right],
                [Some(left), None] => [left, self.width - left],
                [None, Some(right)] => [self.width - right, right],
                [None, None] if g.lines[1..=2].iter().all(|line| line.1.is_empty()) => {
                    self.change = None;
                    return LaneOutput {
                        curvature: self.curvature.update(
                            model,
                            frame,
                            speed,
                            steering,
                            side.is_some(),
                            true,
                        ),
                        parked: self.parking.hidden,
                        ..Default::default()
                    };
                }
                [None, None] => [1.5; 2],
            };
            let positions = if let Some((old_weight, old)) = blend {
                self.change = None;
                let positions = std::array::from_fn(|i| {
                    old_weight * old[i]
                        + (1. - old_weight) * self.filters[i].apply(targets[i], self.alpha)
                });
                let width = positions[0] + positions[1];
                if (2. ..4.6).contains(&width) {
                    self.width = width;
                }
                positions
            } else if let Some(side) = side {
                if self
                    .change
                    .as_ref()
                    .is_none_or(|change| change.side != side)
                {
                    self.change = Some(Change::new(side));
                }
                let change = self.change.as_mut().unwrap();
                let positions = change.positions(&mut self.filters, targets, self.width, frame);
                change.observe(g, fresh, frame.now, car.speed);
                if auto_side.is_none() && (positions[0] - positions[1]).abs() < self.width / 5. {
                    self.change = None;
                }
                positions
            } else {
                self.change = None;
                let positions =
                    std::array::from_fn(|i| self.filters[i].apply(targets[i], self.alpha));
                let width = positions[0] + positions[1];
                if 2. < width && width < 4.6 {
                    self.width = width;
                }
                positions
            };
            Some(positions)
        } else {
            self.change = None;
            None
        };
        LaneOutput {
            model_lanes_present,
            positions,
            curvature: self.curvature.update(
                model,
                frame,
                speed,
                steering,
                side.is_some(),
                positions.is_none(),
            ),
            parked: self.parking.hidden,
            crossed: (model_lanes_present && self.spine.crossed)
                || self.change.as_ref().is_some_and(|change| change.crossed),
            auto_side: if blend.is_some() { None } else { auto_side },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(stamp: u64, ys: [f64; 2], probs: [f64; 2], change: Option<usize>) -> Model {
        Model {
            stamp,
            geometry: GeometryInput {
                lines: vec![
                    (Vec::new(), Vec::new()),
                    (vec![0., 40.], vec![ys[0]; 2]),
                    (vec![0., 40.], vec![ys[1]; 2]),
                ],
                probs: vec![0., probs[0], probs[1]],
                edges: Vec::new(),
            },
            path: (vec![0., 40.], vec![0.; 2]),
            path_std: vec![0.; 2],
            road_edge_stds: vec![2.; 2],
            first_lead: None,
            yaw: 0.,
            lane_change_direction: change,
            lane_change_active: change.is_some(),
            lane_change_pending: change.is_some(),
            leads: Vec::new(),
        }
    }

    #[test]
    fn ccnc_lane_panel_exchanges_holds_and_releases_on_fresh_model_reports() {
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let tick = |i: u64| 1_000_000_000 + i * 50_000_000;
        let lanes = |i, y| model(tick(i), y, [1.; 2], Some(0));

        let at_line = lanes(0, [-0.05, 2.95]);
        let output = panel.update(tick(0), Some(&at_line), car, 0., None);
        assert!(output.crossed);
        assert_eq!(output.positions, Some([3., 0.]));
        let renamed = lanes(1, [-2.95, 0.05]);
        panel.update(tick(1), Some(&renamed), car, 0., None);
        let advancing = lanes(2, [-2.75, 0.25]);
        panel.update(tick(2), Some(&advancing), car, 0., None);
        panel.update(tick(3), Some(&advancing), car, 0., None);
        assert!(panel.change.as_ref().unwrap().hold.is_some());
        let advancing = lanes(4, [-2.65, 0.35]);
        let ending = panel.update(tick(4), Some(&advancing), car, 0., None);
        assert_eq!(ending.positions, Some([2.8, 0.2]));
        assert!(panel.change.as_ref().unwrap().hold.is_none());
        let centered = model(tick(5), [-1.5, 1.5], [1.; 2], None);
        assert!(
            !panel
                .update(tick(5), Some(&centered), car, 0., None)
                .crossed
        );
    }

    #[test]
    fn ccnc_lane_panel_preserves_width_with_one_line_and_reverses_out_of_parking() {
        let mut car = CarState {
            speed: 4.,
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut now = 1_000_000_000;
        for _ in 0..40 {
            let centered = model(now, [-1.5, 2.5], [1.; 2], None);
            panel.update(now, Some(&centered), car, 0., None);
            now += 50_000_000;
        }
        let width = panel.width;
        assert!((3.99..4.01).contains(&width));
        let left_lost = model(now, [-4., 2.5], [0., 1.], None);
        let positions = panel
            .update(now, Some(&left_lost), car, 0., None)
            .positions
            .unwrap();
        assert!((positions.iter().sum::<f64>() - width).abs() < 0.01);
        for _ in 0..27 {
            now += 50_000_000;
            let garage = model(now, [-1.5, 1.5], [0.; 2], None);
            panel.update(now, Some(&garage), car, 0., None);
        }
        assert!(panel.parking.hidden);
        car.reverse = true;
        let reverse = panel.update(now + 50_000_000, None, car, 0., None);
        assert!(!reverse.parked && !reverse.crossed && reverse.positions.is_none());
    }

    #[test]
    fn spine_overrides_model_handoff_with_one_wrap_then_blends() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let model = model(1_000_000_000, [-1.5, 1.5], [1.; 2], Some(0));
        let mut map = MapOut {
            radar_log_mono_time: 1_000_000_000,
            generation: 1,
            status: STATUS_SPINE_LOCKED,
            ego_lane_coord: 0.48,
            lane_width: 3.5,
            slots: [None; 5],
            valid: true,
        };
        let mut frame = |tick: u64, map: Option<&MapOut>| {
            panel.update(
                1_000_000_000 + 50_000_000 * tick,
                Some(&model),
                car,
                0.,
                map,
            )
        };
        let hidden =
            LanePanel::default().update(map.radar_log_mono_time, None, car, 0., Some(&map));
        assert!(!hidden.model_lanes_present && hidden.positions.is_none() && !hidden.crossed);
        assert!(!frame(0, Some(&map)).crossed);
        map.ego_lane_coord = 0.51;
        assert_eq!(frame(1, Some(&map)).positions, Some([3.5, 0.]));
        map.ego_lane_coord = 0.53;
        let wrapped = frame(2, Some(&map));
        assert!(wrapped.crossed);
        assert!(wrapped.positions.unwrap()[0] < 0.2);
        let first = frame(3, None);
        assert_eq!(first.positions, wrapped.positions);
        assert!(!first.crossed);
        assert!(frame(4, None).positions.unwrap()[0] > first.positions.unwrap()[0]);
    }
}
