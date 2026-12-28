//! Filtered model lanes for the extended cluster and the mode 0 rear offsets.

use std::collections::VecDeque;

use ccnc_map::{
    cmap::{MapOut, STATUS_SPINE_LOCKED},
    input::map_events::CarState,
    mode0::Model,
    radar::lanes::{numpy_interp, valid_curve, GeometryInput},
};

mod curvature;
#[cfg(test)]
mod replay;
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
        allow_crossing: bool,
        signed_crossing: bool,
        observed: bool,
    ) -> [f64; 2] {
        let side = self.side;
        // An inferred distance can reach zero solely because the lane widens.
        if !self.crossed && allow_crossing && (observed || signed_crossing) {
            let raw = targets[side];
            let shifted =
                signed_crossing || raw < 0.1 || (self.minimum < 0.5 && raw - self.minimum > 0.3);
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
        if self.crossed || !allow_crossing {
            if !self.crossed {
                self.minimum = 10.;
            }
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
    fn update(&mut self, now: f64, dt: f64, model: Option<&Model>, speed: f64, changing: bool) {
        let Some((probs, edges)) =
            model.and_then(|m| Some((m.geometry.probs.get(1..3)?, m.road_edge_stds.get(..2)?)))
        else {
            self.no_model_s += dt;
            if self.no_model_s >= 1. {
                self.hidden = false;
                self.distance = 0.;
            }
            return;
        };
        self.no_model_s = 0.;
        if changing {
            self.guard_until = Some(now + 3.);
        }
        let probability = probs[0].max(probs[1]);
        if !self.hidden {
            if self.guard_until.is_some_and(|until| now < until) {
                self.distance = 0.;
            } else if speed >= 0.5 {
                let lot = probability < 0.2 && edges[0].min(edges[1]) > 1.5 && speed <= 4.5;
                self.distance = if lot {
                    self.distance + speed * dt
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
                self.fast_s + dt
            } else {
                0.
            };
            if speed >= 0.5 {
                self.exit_distance = if probability >= 0.5 {
                    self.exit_distance + speed * dt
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
    width_filter: LaneFilter,
    alpha: f64,
    last: Option<u64>,
    model_stamp: Option<u64>,
    change: Option<Change>,
    manual_crossing: ManualCrossing,
    curvature: Curvature,
    parking: Parking,
    spine: Spine,
    shown: Option<[f64; 2]>,
    sharp_turn: bool,
}

/// Track the indicated line as it approaches the car. Repeated manual wraps
/// need new crossing evidence because model relabels can recur during a single maneuver.
#[derive(Default)]
struct ManualCrossing {
    side: Option<usize>,
    crossed: bool,
    approach: Option<(f64, f64, f64)>,
    ready_until: Option<f64>,
}

impl ManualCrossing {
    fn observe(
        &mut self,
        side: Option<usize>,
        frame: LaneFrame,
        geometry: Option<&GeometryInput>,
    ) -> Option<usize> {
        if self.side != side {
            *self = Self {
                side,
                ..Self::default()
            };
        }
        let side = side.filter(|_| frame.fresh)?;
        let distance = geometry.and_then(|g| {
            let y = *g.lines.get(side + 1)?.1.first()?;
            let distance = if side == 0 { -y } else { y };
            (distance.is_finite() && *g.probs.get(side + 1)? >= 0.3).then_some(distance)
        });
        let Some(distance) = distance else {
            self.approach = None;
            return None;
        };
        let previous = self.approach.filter(|&(time, previous, _)| {
            let dt = frame.now - time;
            (0. ..=0.15).contains(&dt)
                && (distance - previous).abs() <= SPINE_MAX_LATERAL_SPEED * dt + 0.12
        });
        let start = previous.map_or(distance, |(_, _, start)| start.max(distance));
        self.approach = Some((frame.now, distance, start));
        if (-0.25..=0.25).contains(&distance) && start - distance >= 0.6 {
            self.ready_until = Some(frame.now + 0.5);
            // With no map, the actual signed line can pass between two model frames:
            // the absolute distances in Change::positions may both miss the origin.
            return previous
                .is_some_and(|(_, previous, _)| previous > 0. && distance <= 0.)
                .then_some(side);
        }
        None
    }

    fn ready(&self, side: usize, now: f64) -> bool {
        self.side == Some(side) && self.ready_until.is_some_and(|until| now <= until)
    }

    fn allows(&self, side: usize, auto_side: Option<usize>, now: f64) -> bool {
        !self.is_repeat(side, auto_side) || self.ready(side, now)
    }

    fn is_repeat(&self, side: usize, auto_side: Option<usize>) -> bool {
        self.side == Some(side) && self.crossed && auto_side != Some(side)
    }

    fn accept(&mut self, side: usize) {
        if self.side == Some(side) {
            self.crossed = true;
            self.approach = None;
            self.ready_until = None;
        }
    }
}

/// The fastest the car moves across the locked lanes: 1.5 m/s in the quickest lane change on the
/// 11-30 drives. Faster means the locked spine no longer follows the road (2.4 to 10 m/s on 00000497).
const SPINE_MAX_LATERAL_SPEED: f64 = 2.0;
const SPINE_SPEED_WINDOW: f64 = 0.5;
const SPINE_SPEED_MIN_SPAN: f64 = 0.25;

// Compare centres when possible: the 12-27 turn approach had a 4.55 m model
// lane over a 3.3 m map lane. Allow more uncertainty for a single boundary.
// At 0.3 m/s, 0.6 m plus 0.3 s releases after about 2.3 s of drift.
const CENTRE_DRIFT: f64 = 0.6;
const SINGLE_LINE_DRIFT: f64 = 0.8;
const DRIFT_DURATION: f64 = 0.3;
// Exclude turn noise (0.00-0.03) while retaining the 0.10 automatic change case.
const LANE_CHANGE_MIN_PROB: f64 = 0.05;

/// The car crossed a lane line when the model renames its inner lines: both jump the same way by
/// most of a lane within half a second, and the line on that side was under the car just before.
#[derive(Default)]
struct LineCrossing {
    lines: VecDeque<(f64, [f64; 2])>,
    last: Option<(f64, usize)>,
}

impl LineCrossing {
    fn model_relabel(&mut self, now: f64, lines: [f64; 2]) -> Option<usize> {
        if !lines.iter().all(|y| y.is_finite()) {
            self.lines.clear();
            return None;
        }
        self.lines.push_back((now, lines));
        while self.lines.len() > 2 && now - self.lines[1].0 >= 0.5 {
            self.lines.pop_front();
        }
        let (_, before) = self.lines[0];
        let moved = [lines[0] - before[0], lines[1] - before[1]];
        if moved.iter().all(|&d| d <= -1.5) && before[0].abs() < 1.2 {
            Some(0)
        } else if moved.iter().all(|&d| d >= 1.5) && before[1].abs() < 1.2 {
            Some(1)
        } else {
            None
        }
    }

    /// Returns the crossed side: 0 left, 1 right.
    fn observe(
        &mut self,
        now: f64,
        lines: Option<[f64; 2]>,
        manual: &ManualCrossing,
        auto_side: Option<usize>,
        spine_crossing: Option<usize>,
        gradual_crossing: Option<usize>,
    ) -> Option<usize> {
        let side = lines
            .and_then(|lines| self.model_relabel(now, lines))
            .or(gradual_crossing)?;
        let model_approach = manual.allows(side, auto_side, now);
        if !model_approach && spine_crossing != Some(side) {
            self.lines.clear();
            return None;
        }
        if self.last.is_some_and(|(last, last_side)| {
            now - last < 2.5
                && !(model_approach && last_side == side && manual.is_repeat(side, auto_side))
        }) {
            return None;
        }
        self.last = Some((now, side));
        self.lines.clear();
        Some(side)
    }
}

/// ccnc_mapd's World-Spine Lock position in lane widths: the car's motion across the road held
/// from before the lane change. mapd re-centres its coordinate by a whole lane past 0.55, so it is
/// unwrapped into one continuous coordinate. The lock starts from where the cluster shows the car
/// (`anchor`). A crossing moves it to the same line seen from the new lane: one crossing, one wrap.
#[derive(Default)]
struct Spine {
    anchor: Option<f64>,
    lanes: VecDeque<(f64, f64)>,
    recent_seam: Option<(f64, usize)>,
    crossing: LineCrossing,
    rejected: bool,
    crossed: bool,
    saturation: Option<(f64, f64)>,
    drift: Option<(f64, f64)>,
    model_aligned: bool,
    unlocked_at: Option<f64>,
}

/// Lane positions on the line just crossed to `side` (0 left, 1 right), seen from the new lane.
fn on_line(side: usize, width: f64) -> [f64; 2] {
    if side == 0 {
        [width, 0.]
    } else {
        [0., width]
    }
}

fn lane_coordinate(positions: [f64; 2]) -> f64 {
    let width = positions[0] + positions[1];
    if positions.iter().all(|v| v.is_finite()) && width > 1. {
        (positions[0] / width - 0.5).clamp(-0.5, 0.5)
    } else {
        0.
    }
}

impl Spine {
    fn drifting(
        &mut self,
        now: f64,
        u: f64,
        width: f64,
        lines: Option<[f64; 2]>,
        geometry: Option<&GeometryInput>,
    ) -> bool {
        if self.drift.is_some_and(|(_, last)| now - last > 0.25) {
            self.drift = None;
        }
        let Some([l, r]) = lines else { return false };
        let Some([lp, rp]) = geometry.and_then(|g| g.probs.get(1..3)) else {
            return false;
        };
        let (error, threshold) = match (*lp > 0.3, *rp > 0.3) {
            (true, true) if (2.5..=5.5).contains(&(r - l)) => {
                ((u * width + (l + r) * 0.5).abs(), CENTRE_DRIFT)
            }
            (true, false) if l.is_finite() => ((width * (0.5 + u) + l).abs(), SINGLE_LINE_DRIFT),
            (false, true) if r.is_finite() => ((width * (0.5 - u) - r).abs(), SINGLE_LINE_DRIFT),
            _ => return false,
        };
        // A near lane-width jump is a relabel, owned by LineCrossing.
        if !(threshold < error && error < width - SINGLE_LINE_DRIFT) {
            self.drift = None;
            return false;
        }
        let (start, last) = self.drift.get_or_insert((now, now));
        *last = now;
        now - *start >= DRIFT_DURATION
    }

    fn update(
        &mut self,
        now: f64,
        map: Option<&MapOut>,
        shown: [f64; 2],
        geometry: Option<&GeometryInput>,
        manual: &mut ManualCrossing,
        auto_side: Option<usize>,
        change_side: Option<usize>,
    ) -> Option<[f64; 2]> {
        let lines =
            geometry.and_then(|g| Some([*g.lines.get(1)?.1.first()?, *g.lines.get(2)?.1.first()?]));
        let locked = map.and_then(|map| {
            let u = f64::from(map.ego_lane_coord);
            let w = f64::from(map.lane_width);
            (map.status & STATUS_SPINE_LOCKED != 0 && u.is_finite() && (2.5..=4.5).contains(&w))
                .then_some((u, w))
        });
        let motion = locked.map(|(u, width)| {
            let coordinate = self
                .lanes
                .back()
                .map_or(u, |&(_, last)| u + (last - u).round());
            if self.lanes.len() == 16 {
                self.lanes.pop_front();
            }
            self.lanes.push_back((now, coordinate));
            while self.lanes.len() > 2 && now - self.lanes[1].0 >= SPINE_SPEED_WINDOW {
                self.lanes.pop_front();
            }
            let (since, start) = self.lanes[0];
            let span = now - since;
            let travel = (coordinate - start).abs();
            let speed = travel * width / span.max(SPINE_SPEED_MIN_SPAN);
            // During hand-back, use the locked coordinate only as crossing evidence.
            // The 497 left change exceeds the display's 2 m/s limit (2.3 m/s here).
            let start_lane = (start + 0.5).floor();
            let lane = (coordinate + 0.5).floor();
            let crossing = (span >= SPINE_SPEED_MIN_SPAN
                && speed <= 2.5
                && lane != start_lane
                && travel >= 0.10)
                .then_some(usize::from(lane > start_lane));
            let too_fast = span >= SPINE_SPEED_MIN_SPAN && speed > SPINE_MAX_LATERAL_SPEED;
            (coordinate, width, crossing, too_fast)
        });
        let spine_crossing = motion.and_then(|(_, _, crossing, _)| crossing);
        if let Some(side) = spine_crossing {
            self.recent_seam = Some((now, side));
        }
        // A gradual model relabel can stay below the jump threshold. The physical
        // seam and tracked approach can confirm it even just after map hand-back.
        let rejecting_now = !self.rejected && motion.is_some_and(|(_, _, _, too_fast)| too_fast);
        let gradual_crossing = self
            .recent_seam
            .filter(|&(time, side)| !rejecting_now && now - time <= 0.20 && manual.ready(side, now))
            .map(|(_, side)| side);
        let crossing = self.crossing.observe(
            now,
            lines,
            manual,
            auto_side,
            spine_crossing,
            gradual_crossing,
        );
        let Some((coordinate, width, _, _)) = motion.filter(|_| !self.rejected && !rejecting_now)
        else {
            // After hand-back, Change owns automatic crossings. With only a blinker,
            // a model relabel can still wrap the display immediately.
            let handing_back = self.anchor.is_some()
                || self.hand_back_age(now).is_some()
                || (self.rejected && auto_side.is_none() && manual.side.is_some());
            self.rejected = locked.is_some();
            self.drift = None;
            if locked.is_none() {
                self.lanes.clear();
            }
            if self.anchor.is_some() {
                self.release(now);
            }
            if let Some(side) = crossing.filter(|_| handing_back) {
                manual.accept(side);
                self.unlocked_at = None;
                return Some(on_line(side, shown[0] + shown[1]));
            }
            return None;
        };
        let anchor = *self
            .anchor
            .get_or_insert_with(|| lane_coordinate(shown) - coordinate);
        self.unlocked_at = None;
        if let Some(side) = crossing {
            manual.accept(side);
            self.crossed = true;
            self.model_aligned = false;
            self.drift = None;
            self.saturation = None;
            self.anchor = Some(if side == 0 { 0.5 } else { -0.5 } - coordinate);
            return Some(on_line(side, width));
        }
        let u = (coordinate + anchor).clamp(-0.5, 0.5);
        if !self.crossed && self.drifting(now, u, width, lines, geometry) {
            self.rejected = true;
            self.release(now);
            return None;
        }
        // Once the renamed lines are reliable in the new lane, hand back
        // before a diverging map can carry the display to the next line.
        let inside =
            lines.filter(|&[l, r]| l < -0.65 && r > 0.65 && (2.5..=4.5).contains(&(r - l)));
        // Wide ramps can briefly exceed 4.5 m while both lines remain well clear of ego;
        // do not let that reset an active at_edge saturation check.
        let inside_saturated =
            lines.filter(|&[l, r]| l < -0.65 && r > 0.65 && (2.5..=5.5).contains(&(r - l)));
        // The cluster encodes decimetres, so the last half-step also displays zero.
        let at_edge = width * (0.5 - u.abs()) <= 0.05;
        if self.crossed {
            if let Some([l, r]) = lines.filter(|&[l, r]| {
                (2.5..=4.5).contains(&(r - l))
                    && geometry
                        .and_then(|g| g.probs.get(1..3))
                        .is_some_and(|p| p.iter().all(|&p| p > 0.3))
            }) {
                let model_u = -l / (r - l) - 0.5;
                let agrees = (u - model_u).abs() * width <= 0.65;
                if self.model_aligned && !agrees && inside.is_some() {
                    self.rejected = true;
                    self.release(now);
                    return None;
                }
                self.model_aligned |= agrees;
            }
        } else if let Some([l, r]) = inside_saturated.filter(|_| at_edge) {
            let model_u = -l / (r - l) - 0.5;
            let contradiction = (u - model_u).abs() * width;
            let saturated_side = usize::from(u > 0.);
            let changing_toward_edge = change_side == Some(saturated_side);
            let probs = geometry.and_then(|g| g.probs.get(1..3));
            let reliable_both = probs.is_some_and(|p| p.iter().all(|&p| p > 0.3));
            let reliable_any = probs.is_some_and(|p| p.iter().any(|&p| p > 0.3));
            if !changing_toward_edge && u * model_u < 0. && contradiction > 0.8 && reliable_both {
                self.rejected = true;
                self.release(now);
                return None;
            }
            let start = self
                .saturation
                .filter(|&(_, last)| now - last <= 0.25)
                .map_or(now, |(start, _)| start);
            self.saturation = Some((start, now));
            let window = if !changing_toward_edge && contradiction > 0.8 && reliable_any {
                0.20
            } else {
                SPINE_SPEED_WINDOW
            };
            if now - start >= window {
                self.rejected = true;
                self.release(now);
                return None;
            }
        } else if !at_edge
            || lines.is_some_and(|[l, r]| !(l < -0.65 && r > 0.65))
            || self
                .saturation
                .is_some_and(|(_, last)| now - last > 0.25)
        {
            self.saturation = None;
        }
        Some([width * (0.5 + u), width * (0.5 - u)])
    }

    fn release(&mut self, now: f64) {
        self.anchor = None;
        self.drift = None;
        self.saturation = None;
        self.crossed = false;
        self.unlocked_at = Some(now);
    }

    // Keep crossing ownership through hand-back so a new model-only tracker
    // cannot count the same approaching line again.
    fn hand_back_age(&self, now: f64) -> Option<f64> {
        let age = now - self.unlocked_at?;
        (0. ..1.8).contains(&age).then_some(age)
    }
}

impl Default for LanePanel {
    fn default() -> Self {
        Self {
            filters: Default::default(),
            width: 3.,
            width_filter: LaneFilter {
                value: 3.,
                samples: VecDeque::from([3.; 3]),
            },
            alpha: 0.2,
            last: None,
            model_stamp: None,
            change: None,
            manual_crossing: ManualCrossing::default(),
            curvature: Curvature::default(),
            parking: Parking::default(),
            spine: Spine::default(),
            shown: None,
            sharp_turn: false,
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
        let elapsed = self
            .last
            .replace(now)
            .and_then(|last| now.checked_sub(last));
        let dt = elapsed.map_or(0.05, |dt| dt.min(150_000_000) as f64 * 1e-9);
        let auto_side = model.and_then(|m| m.lane_change_direction);
        let blinking = car.blinkers[0] != car.blinkers[1];
        let parking_guard =
            blinking || auto_side.is_some() || model.is_some_and(|model| model.lane_change_pending);
        let seconds = now as f64 * 1e-9;
        if car.speed.is_finite() {
            self.parking.update(seconds, dt, model, car.speed, parking_guard);
        } else {
            self.parking = Parking::default();
        }
        let reset_motion = car.reverse || !car.speed.is_finite();
        if reset_motion || elapsed.is_none_or(|dt| dt > 150_000_000) {
            self.change = None;
            self.curvature = Curvature::default();
            self.alpha = 0.2;
            self.model_stamp = None;
            self.spine = Spine::default();
            self.sharp_turn = false;
        }
        if reset_motion {
            self.manual_crossing = ManualCrossing::default();
            self.shown = None;
            return LaneOutput {
                parked: self.parking.hidden,
                model_lanes_present,
                ..Default::default()
            };
        }
        let stamp = model.map(|m| m.stamp);
        let fresh = stamp.is_some() && stamp != self.model_stamp;
        self.model_stamp = stamp;
        let blinker_side = blinking.then_some(usize::from(!car.blinkers[0]));
        let speed = car.speed * 3.6;
        let side = auto_side.or(blinker_side.filter(|_| speed > 20.));
        let target_alpha = if side.is_some() { 0.6 } else { 0.2 };
        self.alpha += (target_alpha - self.alpha).clamp(-2. * dt, 2. * dt);
        let frame = LaneFrame {
            now: seconds,
            dt,
            fresh,
            alpha: self.alpha,
        };

        let geometry = model.map(|m| &m.geometry);
        let signed_crossing = self.manual_crossing.observe(blinker_side, frame, geometry);
        if !steering.is_finite() || steering.abs() > 60. {
            self.sharp_turn = true;
        } else if steering.abs() <= 50. {
            self.sharp_turn = false;
        }
        // Model-confirmed automatic lane changes stay exempt from steering angle limits;
        // manual blinker bypass and Spine saturation protection share the 50/60 deg hysteresis
        // to block intersection turns without chattering around the threshold.
        let manual_side_allowed = blinker_side.filter(|_| speed > 20. && !self.sharp_turn);
        let spine_change_side = auto_side.or(manual_side_allowed);
        let lane_change_bypass = spine_change_side.is_some();
        let observed: [Option<f64>; 2] = std::array::from_fn(|i| {
            let g = geometry?;
            let &p = g.probs.get(i + 1)?;
            let y = g.lines.get(i + 1)?.1.first()?.abs();
            (y.is_finite() && (p > 0.3 || (lane_change_bypass && p > LANE_CHANGE_MIN_PROB)))
                .then_some(y)
        });
        let was_crossed = self.spine.crossed;
        let spine = if model_lanes_present {
            self.spine.update(
                frame.now,
                map,
                self.shown.unwrap_or_else(|| self.positions()),
                geometry.filter(|_| fresh),
                &mut self.manual_crossing,
                auto_side,
                spine_change_side,
            )
        } else {
            None
        };
        let hand_back = self
            .spine
            .hand_back_age(frame.now)
            .filter(|_| model_lanes_present);
        let positions = if let Some(positions) = spine {
            self.change = None;
            self.width = positions[0] + positions[1];
            self.width_filter.reset(self.width);
            for (filter, value) in self.filters.iter_mut().zip(positions) {
                filter.reset(value);
            }
            Some(positions)
        } else if let Some(g) = geometry.filter(|g| g.lines.len() >= 3 && g.probs.len() >= 3) {
            let single_side = |known: f64| {
                let inferred = self.width - known;
                if side.is_some() {
                    inferred
                } else {
                    inferred.max(1.0)
                }
            };
            let both_reliable = g
                .probs
                .get(1..3)
                .is_some_and(|p| p.iter().all(|&p| p > 0.3))
                && observed[0].is_some()
                && observed[1].is_some();
            let targets = match observed {
                [Some(left), Some(right)] => [left, right],
                [Some(left), None] => [left, single_side(left)],
                [None, Some(right)] => [single_side(right), right],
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
            let positions = if was_crossed && !self.spine.crossed {
                self.change = None;
                for (filter, target) in self.filters.iter_mut().zip(targets) {
                    filter.reset(target);
                }
                targets
            } else if let Some(age) = hand_back {
                self.change = None;
                // After four panel ticks only the median of model observations remains.
                let alpha = if age < 0.20 { 0.6 } else { 1. };
                let positions = std::array::from_fn(|i| self.filters[i].apply(targets[i], alpha));
                let measured_width = targets[0] + targets[1];
                if both_reliable && (2. ..4.6).contains(&measured_width) {
                    self.width = self.width_filter.apply(measured_width, alpha);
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
                let crossed = change.crossed;
                let allowed = self.manual_crossing.allows(side, auto_side, frame.now);
                let positions = change.positions(
                    &mut self.filters,
                    targets,
                    self.width,
                    frame,
                    allowed,
                    signed_crossing == Some(side),
                    observed[side].is_some(),
                );
                if !crossed && change.crossed {
                    self.manual_crossing.accept(side);
                }
                change.observe(g, fresh, frame.now, car.speed);
                if auto_side.is_none() && (positions[0] - positions[1]).abs() < self.width / 5. {
                    self.change = None;
                }
                positions
            } else {
                self.change = None;
                let positions =
                    std::array::from_fn(|i| self.filters[i].apply(targets[i], self.alpha));
                let measured_width = targets[0] + targets[1];
                if both_reliable && 2. < measured_width && measured_width < 4.6 {
                    self.width = self.width_filter.apply(measured_width, self.alpha);
                }
                positions
            };
            Some(positions)
        } else {
            self.change = None;
            None
        };
        self.shown = positions;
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
            auto_side: if hand_back.is_some() { None } else { auto_side },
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
    fn ccnc_lane_panel_preserves_width_with_one_line_and_keeps_parking_hidden_in_reverse() {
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
        assert!(reverse.parked && !reverse.crossed && reverse.positions.is_none());
        // Losing the model for a full second still releases parking in reverse.
        for step in 2..=21 {
            panel.update(now + step * 50_000_000, None, car, 0., None);
        }
        assert!(!panel.parking.hidden);
    }

    fn spine_map(u: f32) -> MapOut {
        MapOut {
            radar_log_mono_time: 1_000_000_000,
            generation: 1,
            status: STATUS_SPINE_LOCKED,
            ego_lane_coord: u,
            lane_width: 3.5,
            slots: [None; 5],
            valid: true,
        }
    }

    /// Feeds one mapd coordinate and model inner lines per 50 ms tick; returns the left positions.
    fn spine_run(panel: &mut LanePanel, ticks: &[(f32, [f64; 2])], start: u64) -> Vec<f64> {
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        ticks
            .iter()
            .enumerate()
            .map(|(i, &(u, lines))| {
                let now = 1_000_000_000 + 50_000_000 * (start + i as u64);
                let model = model(now, lines, [1.; 2], None);
                let map = spine_map(u);
                panel
                    .update(now, Some(&model), car, 0., Some(&map))
                    .positions
                    .unwrap()[0]
            })
            .collect()
    }

    fn wraps(left: &[f64]) -> usize {
        left.windows(2)
            .filter(|w| (w[0] - w[1]).abs() >= 2.)
            .count()
    }

    /// mapd's coordinate re-centred by a lane past 0.55, as on the wire.
    fn wire(u: f32) -> f32 {
        u - (u + 0.45).floor()
    }

    #[test]
    fn centre_drift_releases_after_sustained_disagreement() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 10.,
            blinkers: [true, false],
            ..Default::default()
        };
        for i in 0..=50 {
            let now = 1_000_000_000 + i * 50_000_000;
            let m = model(now, [-2.275, 2.275], [0.9; 2], None);
            let map = spine_map(i as f32 * 0.015 / 3.5);
            panel.update(now, Some(&m), car, 0., Some(&map));
            // At 0.3 m/s, the threshold is reached at 2 s (one tick of f32 rounding).
            if i < 46 {
                assert!(!panel.spine.rejected);
            }
            if i >= 48 {
                assert!(panel.spine.rejected);
            }
        }
    }

    #[test]
    fn turning_lane_drift_releases_before_the_edge() {
        for (side, lines, probs) in [
            (1, [-1.73, 1.5], [0.43, 0.08]),
            (0, [-1.4, 1.4], [0.87, 0.58]),
        ] {
            let mut panel = LanePanel::default();
            let car = CarState {
                speed: 10.,
                blinkers: [side == 0, side == 1],
                ..Default::default()
            };
            for i in 0..=32 {
                let now = 1_000_000_000 + i * 50_000_000;
                let map = spine_map(if side == 0 { -0.012 } else { 0.012 } * i as f32);
                let m = model(now, lines, probs, None);
                let output = panel.update(now, Some(&m), car, 0., Some(&map));
                assert!(!output.crossed);
                assert!(output.positions.unwrap()[side] > 0.3);
            }
            assert!(panel.spine.rejected);
        }
    }

    #[test]
    fn wide_lane_and_full_width_relabel_do_not_release_the_lock() {
        let mut panel = LanePanel::default();
        spine_run(&mut panel, &[(0., [-2.6, 2.6]); 10], 0);
        // The old left line was far from ego, so this relabel is not a crossing.
        let ticks: Vec<_> = (0..25)
            .map(|i| (i as f32 * 0.015 / 3.5, [-5.25, -1.75]))
            .collect();
        assert_eq!(wraps(&spine_run(&mut panel, &ticks, 10)), 0);
        assert!(panel.spine.anchor.is_some());
        assert!(!panel.spine.crossed);
    }

    #[test]
    fn blinker_change_wraps_once_without_a_centre_bounce() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 12.,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut left = Vec::new();
        for i in 0..60 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = 0.012 * i as f32;
            let right = if i < 44 { 1.75 } else { 5.25 } - 3.5 * f64::from(u);
            let m = model(now, [right - 3.5, right], [0.1; 2], Some(1));
            let map = spine_map(wire(u));
            let output = panel.update(now, Some(&m), car, 0., Some(&map));
            left.push(output.positions.unwrap()[0]);
        }
        assert_eq!(wraps(&left), 1);
        assert!(left.windows(2).all(|w| {
            let step = (w[1] - w[0]).abs();
            step <= 0.5 || step >= 3.
        }));
    }

    #[test]
    fn single_side_inference_never_triggers_a_change_or_sets_its_minimum() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 10.,
            blinkers: [true, false],
            ..Default::default()
        };
        for i in 0..12 {
            let now = 1_000_000_000 + i * 50_000_000;
            let m = model(now, [-0.02, panel.width - 0.05], [0.02, 0.9], Some(0));
            let output = panel.update(now, Some(&m), car, 0., None);
            assert!(!output.crossed);
            assert!(panel.change.as_ref().unwrap().minimum > 0.5);
        }
    }

    #[test]
    fn spine_wraps_once_and_unlocks_directly_into_the_new_lane() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let hidden =
            LanePanel::default().update(1_000_000_000, None, car, 0., Some(&spine_map(0.)));
        assert!(!hidden.model_lanes_present && hidden.positions.is_none() && !hidden.crossed);

        // 0.8 m/s to the right; the locked road puts the car past the line before the model does.
        let ticks: Vec<(f32, [f64; 2])> = (0..60)
            .map(|i| {
                let u = 0.012 * i as f32;
                let y = 3.5 * f64::from(u);
                let lines = if i < 50 {
                    [-1.75 - y, 1.75 - y]
                } else {
                    [1.75 - y, 5.25 - y]
                };
                (wire(u), lines)
            })
            .collect();
        let left = spine_run(&mut panel, &ticks, 0);
        assert_eq!(left[0], 1.75, "starts where the cluster showed the car");
        assert_eq!(left[49], 3.5, "on the line until the model crosses it");
        assert_eq!(wraps(&left), 1);
        assert!(left[50] < 1.);
        assert!(panel.spine.crossed);

        let model = model(
            1_000_000_000 + 50_000_000 * 60,
            [-0.35, 3.15],
            [1.; 2],
            None,
        );
        let mut frame = |tick: u64| {
            panel.update(
                1_000_000_000 + 50_000_000 * tick,
                Some(&model),
                car,
                0.,
                None,
            )
        };
        let first = frame(60);
        assert_eq!(first.positions, Some([0.35, 3.15]));
        assert!(!first.crossed);
        assert_eq!(panel.positions(), [0.35, 3.15]);
    }

    #[test]
    fn physical_boundary_wraps_during_a_gradual_model_relabel() {
        let car = CarState {
            speed: 10.,
            blinkers: [false, true],
            ..Default::default()
        };
        for (crosses_boundary, loses_lock) in [(true, false), (true, true), (false, true)] {
            let mut panel = LanePanel::default();
            let mut left = Vec::new();
            for i in 0..90 {
                let now = 1_000_000_000 + i * 50_000_000;
                let right = if i <= 44 {
                    1.75 - 0.0355 * i as f64
                } else {
                    0.188 + 0.058 * (i - 44) as f64
                };
                let model = model(now, [right - 3.5, right], [0.8; 2], None);
                let coordinate = 0.012 * i as f32;
                let map = spine_map(wire(if crosses_boundary {
                    coordinate
                } else {
                    coordinate.min(0.40)
                }));
                let locked = !loses_lock || i <= 42;
                let output = panel.update(now, Some(&model), car, 0., locked.then_some(&map));
                left.push(output.positions.unwrap()[0].clamp(0., 3.));
            }
            assert_eq!(
                wraps(&left),
                usize::from(crosses_boundary),
                "boundary={crosses_boundary}, loses_lock={loses_lock}"
            );
            if crosses_boundary {
                assert!(left[42] >= 2.8 && left[44] < 0.5);
            }
        }
    }

    #[test]
    fn model_only_panel_keeps_the_sign_of_a_tracked_line_between_frames() {
        let car = CarState {
            speed: 10.,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        for i in 0..20 {
            let now = 1_000_000_000 + i * 50_000_000;
            let right = if i < 19 {
                1.185 - 0.06 * i as f64
            } else {
                -0.105
            };
            let model = model(now, [right - 3.5, right], [0.8; 2], None);
            let output = panel.update(now, Some(&model), car, 0., None);
            assert_eq!(output.crossed, i == 19);
            if i == 19 {
                assert_eq!(output.positions.unwrap()[0], 0.);
            }
        }
    }

    #[test]
    fn held_blinker_needs_a_new_tracked_approach_for_a_second_wrap() {
        let car = CarState {
            speed: 10.,
            blinkers: [false, true],
            ..Default::default()
        };
        for (locked, reliable_second_line, spine_confirms) in [
            (false, false, false),
            (false, true, false),
            (true, false, false),
            (true, true, true),
            (true, false, true),
        ] {
            let mut panel = LanePanel::default();
            let mut left = Vec::new();
            for i in 0..100 {
                let now = 1_000_000_000 + i * 50_000_000;
                let travel = i as f64 * if reliable_second_line { 0.075 } else { 0.0625 };
                let right = (1.75 - travel).rem_euclid(3.5);
                let probs = if !reliable_second_line && (4.25..=5.25).contains(&travel) {
                    [0.05; 2]
                } else {
                    [1.; 2]
                };
                let model = model(now, [right - 3.5, right], probs, None);
                let spine_travel = if spine_confirms {
                    travel
                } else {
                    travel.min(4.2)
                };
                let map = spine_map(wire((spine_travel / 3.5) as f32));
                let output = panel.update(now, Some(&model), car, 0., locked.then_some(&map));
                left.push(output.positions.unwrap()[0].clamp(0., 3.));
            }
            assert_eq!(
                wraps(&left),
                1 + usize::from(reliable_second_line || spine_confirms),
                "locked={locked}, reliable second line={reliable_second_line}, spine confirms={spine_confirms}",
            );
        }
    }

    #[test]
    fn sustained_in_lane_observations_release_both_saturated_edges() {
        for sign in [-1., 1.] {
            let mut panel = LanePanel::default();
            let ticks: Vec<_> = (0..90)
                .map(|i| (wire(sign * (0.01 * i as f32).min(0.55)), [-1.75, 1.75]))
                .collect();
            let left = spine_run(&mut panel, &ticks, 0);
            assert_eq!(wraps(&left), 0);
            assert!(panel.spine.rejected);
            assert!((left[89] - 1.75).abs() < 0.02);
            assert!(left.iter().filter(|&&p| p < 0.05 || p > 3.45).count() <= 13);
        }
    }

    #[test]
    fn rejected_lock_wraps_on_manual_left_relabel() {
        let car = CarState {
            speed: 19.87,
            blinkers: [true, false],
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let map = spine_map(0.08);
        let now = 866_223_000_000;
        panel.last = Some(now - 50_000_000);
        panel.spine.rejected = true;

        let approach = model(now, [-1.096, 2.289], [0.17, 0.06], None);
        panel.update(now, Some(&approach), car, 0., Some(&map));
        let now = now + 51_000_000;
        let relabel = model(now, [-2.848, 0.648], [0.60, 0.30], None);
        let output = panel.update(now, Some(&relabel), car, 0., Some(&map));
        assert_eq!(output.positions.unwrap()[1], 0.);
    }

    #[test]
    fn rejected_lock_leaves_late_auto_crossing_to_change() {
        let mut panel = LanePanel::default();
        let ticks: Vec<_> = (0..120)
            .map(|i| (wire((0.01 * i as f32).min(0.55)), [-1.75, 1.75]))
            .collect();
        spine_run(&mut panel, &ticks, 0);
        assert!(panel.spine.rejected);
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let map = spine_map(wire(0.55));
        let mut previous_left = 0.;
        let relabel_tick = 69; // 0.32 m past the line at 0.6 m/s.
        for i in 0..75 {
            let now = 1_000_000_000 + (120 + i) * 50_000_000;
            let right = 1.75 - 0.03 * i as f64;
            let lines = if i < relabel_tick {
                [right - 3.5, right]
            } else {
                [right, right + 3.5]
            };
            let m = model(now, lines, [1.; 2], Some(1));
            let out = panel.update(now, Some(&m), car, 0., Some(&map));
            let left = out.positions.unwrap()[0];
            if right < 0.1 {
                assert!(out.crossed);
            }
            if i == relabel_tick {
                assert!(previous_left > 0.5 && left >= previous_left);
            }
            previous_left = left;
        }
    }

    #[test]
    fn gradual_crossing_uses_the_tracked_line_when_the_display_lags() {
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 10.,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut crossed = false;
        for i in 0..50 {
            let now = 1_000_000_000 + i * 50_000_000;
            let right = 1.76 - i as f64 * 0.082;
            let m = model(now, [right - 3.5, right], [0.8; 2], None);
            // The lock starts with a pre-existing lateral offset.
            let map = spine_map(wire(0.30 + i as f32 * 0.011));
            let previous_right = panel.positions()[1];
            let output = panel.update(now, Some(&m), car, 0., Some(&map));
            if output.crossed && !crossed {
                assert!(previous_right > 0.65);
                assert_eq!(output.positions, Some([0., 3.5]));
                crossed = true;
            }
        }
        assert!(crossed);
    }

    #[test]
    fn reverse_clears_a_saturated_lock_in_hidden_parking() {
        let mut panel = LanePanel::default();
        panel.parking.hidden = true;
        panel.spine.anchor = Some(0.5);
        panel.spine.saturation = Some((0., 0.45));
        let car = CarState {
            reverse: true,
            ..Default::default()
        };
        let model = model(1_000_000_000, [-1.5, 1.5], [0.; 2], None);
        let out = panel.update(model.stamp, Some(&model), car, 0., Some(&spine_map(0.)));
        assert!(out.parked && out.positions.is_none() && !out.crossed);
        assert!(panel.spine.anchor.is_none() && panel.spine.saturation.is_none());
    }

    #[test]
    fn spine_never_changes_lane_without_the_model_crossing_a_line() {
        let mut panel = LanePanel::default();
        let ticks: Vec<(f32, [f64; 2])> = (0..30)
            .map(|i| i as f32 / 60.)
            .chain((0..60).map(|i| 0.5 + 0.08 * if i % 6 < 3 { 1. } else { -1. }))
            .map(|u| (wire(u), [-1.5, 1.5]))
            .collect();
        assert_eq!(wraps(&spine_run(&mut panel, &ticks, 0)), 0);
    }

    #[test]
    fn spine_that_outruns_the_car_hands_back_to_the_model_until_the_lock_ends() {
        // 00000497 20:13: 10 lanes in 12 s on a ramp without a blinker.
        let mut panel = LanePanel::default();
        let ticks: Vec<(f32, [f64; 2])> = (0..120)
            .map(|i| (wire(0.1 + 0.05 * i as f32), [-1.5, 1.5]))
            .collect();
        let left = spine_run(&mut panel, &ticks, 0);
        assert_eq!(wraps(&left), 0);
        assert!(panel.spine.rejected);
        assert!((left[119] - 1.5).abs() < 0.1, "model lanes after hand-back");

        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let now = 1_000_000_000 + 50_000_000 * 120;
        let model = model(now, [-1.5, 1.5], [1.; 2], None);
        panel.update(now, Some(&model), car, 0., None);
        assert!(!panel.spine.rejected);
    }

    #[test]
    fn sharp_or_low_speed_turn_with_blinker_does_not_bypass_lane_prob_gate() {
        // Low-speed (18 km/h) or sharp-steering (-120 deg at 21 km/h) intersection turn with
        // blinker on and unmarked road (p <= 0.02) must ignore hallucinated lines ([-2.7, 0.6]).
        for (speed_kph, steer_deg) in [(18.0, -250.0), (21.5, -120.0)] {
            let mut panel = LanePanel::default();
            let car = CarState {
                speed: speed_kph / 3.6,
                blinkers: [false, true],
                ..Default::default()
            };
            let mut last = [1.5, 1.5];
            for i in 0..30 {
                let now = 1_000_000_000 + i * 50_000_000;
                let m = model(now, [-2.7, 0.6], [0.02, 0.01], None);
                last = panel
                    .update(now, Some(&m), car, steer_deg, None)
                    .positions
                    .unwrap();
            }
            assert!(
                (last[0] - 1.5).abs() < 0.05 && (last[1] - 1.5).abs() < 0.05,
                "speed={speed_kph} steer={steer_deg} must stay neutral [1.5, 1.5], got {last:?}"
            );
        }

        // Normal lane change (45 km/h, 15 deg steering, blinker on) still bypasses p > 0.3.
        let mut panel = LanePanel::default();
        let car = CarState {
            speed: 45.0 / 3.6,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut last = [1.5, 1.5];
        for i in 0..10 {
            let now = 1_000_000_000 + i * 50_000_000;
            let m = model(now, [-2.3, 1.1], [0.15, 0.15], None);
            last = panel.update(now, Some(&m), car, 15.0, None).positions.unwrap();
        }
        assert!(last[0] > 2.0 && last[1] < 1.25, "normal lane change must track model lines, got {last:?}");
    }

    #[test]
    fn spine_saturation_releases_on_opposite_contradiction_and_wide_ramp() {
        let car = CarState {
            speed: 12.,
            ..Default::default()
        };

        // Case 1: Spine saturated on LEFT edge (u=-0.5 -> L=0) while reliable model puts ego RIGHT
        // of center ([-1.82, 1.44], probs [0.79, 0.62]): must release immediately without L=0 lock.
        let mut panel = LanePanel::default();
        let mut zero_left_ticks = 0;
        for i in 0..30 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = (-0.025 * i as f32).max(-0.55);
            let m = model(now, [-1.82, 1.44], [0.79, 0.62], None);
            let map = spine_map(wire(u));
            let pos = panel.update(now, Some(&m), car, 0., Some(&map)).positions.unwrap();
            if pos[0] < 0.05 {
                zero_left_ticks += 1;
            }
        }
        assert!(panel.spine.rejected);
        assert_eq!(zero_left_ticks, 0, "opposite-side reliable contradiction must release immediately");

        // Case 2: Wide ramp where r - l briefly exceeds 4.5 m ([-3.03, 1.51] = 4.54 m) during
        // right-edge saturation must NOT reset the saturation timer and must release within <= 5 ticks.
        let mut ramp_panel = LanePanel::default();
        let mut zero_right_ticks = 0;
        for i in 0..40 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = (0.025 * i as f32).min(0.55);
            let lines = if i % 3 == 0 { [-3.03, 1.51] } else { [-2.94, 1.15] };
            let m = model(now, lines, [0.65, 0.15], None);
            let map = spine_map(wire(u));
            let pos = ramp_panel
                .update(now, Some(&m), car, 0., Some(&map))
                .positions
                .unwrap();
            if pos[1] < 0.05 {
                zero_right_ticks += 1;
            }
        }
        assert!(ramp_panel.spine.rejected);
        assert!(
            zero_right_ticks <= 5,
            "wide ramp saturation must release early without timer reset, got {zero_right_ticks} ticks"
        );
    }

    #[test]
    fn single_side_wide_lane_does_not_collapse_other_line_below_half_width() {
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut now = 1_000_000_000;
        // Establish normal 3.6 m width first.
        for _ in 0..30 {
            let m = model(now, [-1.8, 1.8], [0.9, 0.9], None);
            panel.update(now, Some(&m), car, 0., None);
            now += 50_000_000;
        }
        assert!((3.55..=3.65).contains(&panel.width));

        // Wide ramp: left reliable at 3.10 m, right low-prob at +1.30 m (self.width - 3.10 = 0.50 < 0.9).
        let mut pos = [1.5, 1.5];
        for _ in 0..25 {
            let m = model(now, [-3.10, 1.30], [0.70, 0.15], None);
            pos = panel.update(now, Some(&m), car, -45., None).positions.unwrap();
            now += 50_000_000;
        }
        assert!(
            pos[1] >= 0.95 && pos[1] <= 1.35,
            "must stay well above vehicle half-width (0.9 m) using valid raw right instead of collapsing to 0.50 m, got {pos:?}"
        );

        // If raw right is untrusted/collapsed (< 0.9 m), clamp floor at >= 0.9 m.
        let mut floor_panel = LanePanel::default();
        let mut t = 1_000_000_000;
        for _ in 0..30 {
            let m = model(t, [-1.8, 1.8], [0.9, 0.9], None);
            floor_panel.update(t, Some(&m), car, 0., None);
            t += 50_000_000;
        }
        let mut floor_pos = [1.5, 1.5];
        for _ in 0..25 {
            let m = model(t, [-3.10, 0.40], [0.70, 0.10], None);
            floor_pos = floor_panel.update(t, Some(&m), car, 0., None).positions.unwrap();
            t += 50_000_000;
        }
        assert!(
            floor_pos[1] >= 0.89,
            "single-side inferred distance must not collapse below vehicle half-width 0.9 m, got {floor_pos:?}"
        );
    }

    #[test]
    fn single_side_low_prob_raw_line_does_not_jump_or_pollute_width() {
        // Codex Major 2 regression: stable 3.60 m lane, left=2.72 m (p=0.80),
        // untrusted raw right=2.90 m (p=0.01). Right display must stay clamped near 1.0 m
        // without jumping toward 2.90 m within 3 ticks or polluting self.width.
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut now = 1_000_000_000;
        for _ in 0..40 {
            let m = model(now, [-2.70, 0.90], [0.9, 0.9], None);
            panel.update(now, Some(&m), car, 0., None);
            now += 50_000_000;
        }
        assert!((3.58..=3.62).contains(&panel.width));
        let before = panel.positions();

        for tick in 0..10 {
            let m = model(now, [-2.72, 2.90], [0.80, 0.01], None);
            let pos = panel.update(now, Some(&m), car, 0., None).positions.unwrap();
            if tick < 3 {
                assert!(
                    (pos[1] - before[1]).abs() < 0.25,
                    "tick {tick}: low-prob raw right must not jump, before={before:?} now={pos:?}"
                );
            }
            assert!(
                (0.89..=1.10).contains(&pos[1]),
                "tick {tick}: right must stay near 1.0 m half-width floor, got {pos:?}"
            );
            now += 50_000_000;
        }
        assert!(
            (3.58..=3.62).contains(&panel.width),
            "single-side clamp must not pollute self.width, got {}",
            panel.width
        );
    }

    #[test]
    fn spine_saturation_survives_wide_glitch_and_respects_active_lane_change() {
        let car = CarState {
            speed: 12.,
            ..Default::default()
        };

        // Case A: A transient 1-tick >5.5 m wide frame ([-3.2, 2.6] = 5.8 m) while both lines
        // stay >0.65 m from ego must NOT reset saturation timer.
        let mut wide_panel = LanePanel::default();
        let mut zero_ticks = 0;
        for i in 0..35 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = (0.025 * i as f32).min(0.55);
            let lines = if i == 22 { [-3.2, 2.6] } else { [-2.94, 1.15] };
            let m = model(now, lines, [0.65, 0.15], None);
            let map = spine_map(wire(u));
            let pos = wide_panel
                .update(now, Some(&m), car, 0., Some(&map))
                .positions
                .unwrap();
            if pos[1] < 0.05 {
                zero_ticks += 1;
            }
        }
        assert!(wide_panel.spine.rejected);
        assert!(
            zero_ticks <= 6,
            "transient >5.5 m glitch must not reset saturation timer, got {zero_ticks} ticks"
        );

        // Case B: Active lane change toward the saturated edge (right blinker, u=+0.5) must NOT
        // early-release at 0.20 s; it must hold until SPINE_SPEED_WINDOW (0.50 s) so pre-relabel
        // crossings are not interrupted.
        let changing_car = CarState {
            speed: 12.,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut lc_panel = LanePanel::default();
        let mut sat_ticks_before_release = 0;
        for i in 0..40 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = (0.025 * i as f32).min(0.55);
            let m = model(now, [-2.94, 1.15], [0.65, 0.15], None);
            let map = spine_map(wire(u));
            let pos = lc_panel
                .update(now, Some(&m), changing_car, 0., Some(&map))
                .positions
                .unwrap();
            if pos[1] < 0.05 && !lc_panel.spine.rejected {
                sat_ticks_before_release += 1;
            }
        }
        assert!(
            sat_ticks_before_release >= 9,
            "active lane change toward saturated edge must not early-release before 0.5 s, got {sat_ticks_before_release} ticks"
        );
    }

    #[test]
    fn manual_steering_boundary_hysteresis_and_auto_lane_change_exemption() {
        // Case A: Manual blinker oscillating 61 <-> 59 deg must stay gated off without chattering,
        // and only re-enable once steering unwinds to <= 50 deg.
        let car = CarState {
            speed: 45.0 / 3.6,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut now = 1_000_000_000;
        for &steer in &[61.0, 59.0, 61.0, 59.0, 55.0, 59.0, 61.0, 59.0] {
            let m = model(now, [-2.7, 0.6], [0.05, 0.05], None);
            let pos = panel.update(now, Some(&m), car, steer, None).positions.unwrap();
            assert!(
                panel.sharp_turn && (pos[0] - 1.5).abs() < 0.05 && (pos[1] - 1.5).abs() < 0.05,
                "manual blinker at {steer} deg after exceeding 60 deg must stay neutral, got {pos:?}"
            );
            now += 50_000_000;
        }
        // Unwinding below 50 deg re-enables manual bypass.
        let mut last = [1.5, 1.5];
        for _ in 0..8 {
            let m = model(now, [-2.3, 1.1], [0.15, 0.15], None);
            last = panel.update(now, Some(&m), car, 45.0, None).positions.unwrap();
            now += 50_000_000;
        }
        assert!(
            !panel.sharp_turn && last[0] > 2.0,
            "unwinding <= 50 deg must re-enable manual bypass, got {last:?}"
        );

        // Case B: Model-confirmed automatic lane change (auto_side = Some(1)) stays exempt at
        // >60 deg AND NaN steering.
        for steer in [-75.0, f64::NAN] {
            let mut auto_panel = LanePanel::default();
            let auto_car = CarState {
                speed: 45.0 / 3.6,
                ..Default::default()
            };
            let mut auto_pos = [1.5, 1.5];
            for i in 0..10 {
                let t = 1_000_000_000 + i * 50_000_000;
                let m = model(t, [-2.3, 1.1], [0.10, 0.10], Some(1));
                auto_pos = auto_panel
                    .update(t, Some(&m), auto_car, steer, None)
                    .positions
                    .unwrap();
            }
            assert!(
                auto_pos[0] > 2.0 && auto_pos[1] < 1.25,
                "auto_side must stay exempt at steer={steer}, got {auto_pos:?}"
            );
        }
    }

    #[test]
    fn single_tick_both_reliable_recovery_does_not_contaminate_width_with_clamped_filter() {
        // Codex R2 Major 1 regression: 3.60 m lane, left=3.10 m & right=0.50 m, right drops
        // to p=0.01 (filter clamps right to 1.0 m), then both lines recover for 1 tick before
        // right drops back to p=0.01. self.width must remain ~3.60 m (never 4.094 m), and
        // subsequent left=1.80 m must display right near 1.80 m (never distorted to ~2.30 m).
        let car = CarState {
            speed: 10.,
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut now = 1_000_000_000;
        for _ in 0..40 {
            let m = model(now, [-3.10, 0.50], [0.9, 0.9], None);
            panel.update(now, Some(&m), car, 0., None);
            now += 50_000_000;
        }
        assert!((3.58..=3.62).contains(&panel.width));

        // Right becomes untrusted -> right position filter converges to 1.0 m floor.
        for _ in 0..25 {
            let m = model(now, [-3.10, 0.50], [0.9, 0.01], None);
            panel.update(now, Some(&m), car, 0., None);
            now += 50_000_000;
        }
        assert!((3.58..=3.62).contains(&panel.width));

        // 1-tick recovery of both reliable lines ([-3.10, 0.50] -> true width 3.60 m).
        let recover = model(now, [-3.10, 0.50], [0.9, 0.9], None);
        panel.update(now, Some(&recover), car, 0., None);
        now += 50_000_000;
        assert!(
            (3.58..=3.62).contains(&panel.width),
            "1-tick both-reliable recovery must not save clamped filter sum (~4.10 m), got {}",
            panel.width
        );

        // Right drops to p=0.01 again while ego centers at left=1.80 m: right must converge to ~1.80 m.
        let mut pos = [1.5, 1.5];
        for _ in 0..30 {
            let m = model(now, [-1.80, 1.80], [0.9, 0.01], None);
            pos = panel.update(now, Some(&m), car, 0., None).positions.unwrap();
            now += 50_000_000;
        }
        assert!(
            (1.75..=1.85).contains(&pos[1]),
            "subsequent single-side right must stay ~1.80 m instead of ~2.30 m, got {pos:?}"
        );
    }

    #[test]
    fn sharp_turn_manual_blinker_does_not_delay_spine_contradiction_release() {
        // Codex R2 Minor 1 regression: 43.2 km/h (12 m/s), right blinker on, sharp -120 deg
        // steering, auto_side=None, both lines p=0.65 placing ego left of center while Spine
        // saturates on right edge (u=+0.5 -> R=0): must release immediately (0 ticks of R=0),
        // not wait 0.50 s (10 ticks) under lane-change protection.
        let car = CarState {
            speed: 43.2 / 3.6,
            blinkers: [false, true],
            ..Default::default()
        };
        let mut panel = LanePanel::default();
        let mut zero_right_ticks = 0;
        for i in 0..30 {
            let now = 1_000_000_000 + i * 50_000_000;
            let u = (0.025 * i as f32).min(0.55);
            let m = model(now, [-1.44, 1.82], [0.65, 0.65], None);
            let map = spine_map(wire(u));
            let pos = panel
                .update(now, Some(&m), car, -120.0, Some(&map))
                .positions
                .unwrap();
            if pos[1] < 0.05 {
                zero_right_ticks += 1;
            }
        }
        assert!(panel.spine.rejected);
        assert_eq!(
            zero_right_ticks, 0,
            "sharp-turn manual blinker must not protect contradicting Spine edge for 0.50 s"
        );
    }
}
