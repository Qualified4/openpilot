//! Confidence-gated laneless centring. The model's path error at lookahead
//! provides the proportional term and the ego offset at 5 m the leaking
//! integral. Traffic and manoeuvre gates constrain the requested correction;
//! the controller withdraws previously applied correction under its jerk limit.

const DT: f64 = 0.01;
const DT_MDL: f64 = 0.05;
/// Below this the correction is off (Block::Speed); from here it ramps in.
const MIN_SPEED: f64 = 20. / 3.6;
/// The low-speed ramp reaches its full weight here.
const FULL_SPEED: f64 = 30. / 3.6;
const LOOKAHEAD_S: f64 = 2.;
const LOOKAHEAD_MIN: f64 = 15.;
const LOOKAHEAD_MAX: f64 = 50.;
const CAR_POINT: f64 = 5.;
/// m/s² of integral per metre of car offset per second, at 100 %.
const INTEGRAL_GAIN: f64 = 0.02;
/// m/s² per metre of car offset in a curve, at 100 %: the model cutting the
/// inside of a bend is pulled back now, not only through the slow integral.
const CAR_CURVE_GAIN: f64 = 0.12;
/// The car offset the curve term uses at most, m.
const CAR_CURVE_OFFSET_MAX: f64 = 0.6;
/// The road's lateral acceleration over which the curve term ramps in, m/s².
const CAR_CURVE_RAMP: (f64, f64) = (0.3, 1.0);
/// Time constant of the car offset that may open the straight cap, s.
const STRAIGHT_OFFSET_TAU_S: f64 = 1.;
/// A held car offset over which the straight cap opens (0 → 1), m.
const STRAIGHT_OFFSET_RAMP: (f64, f64) = (0.12, 0.25);
const INTEGRAL_MAX: f64 = 0.08;
const INTEGRAL_LEAK_S: f64 = 2.;
/// At 100 %; scales with the setting up to `STRENGTH_MAX`.
const ACCEL_MAX: f64 = 0.15;
/// m/s² of cap added per m/s² of the road's lateral acceleration, at 100 %.
const CURVE_CAP_GAIN: f64 = 0.15;
/// The road's lateral acceleration past which the curve allowances stop growing.
const CURVE_ACCEL_MAX: f64 = 3.;
/// Where the offset allowances reach their curve values.
const CURVE_FULL: f64 = 1.5;
const RAMP_IN_S: f64 = 1.;
const LINE_PROB_MIN: f64 = 0.5;
/// Both lines at least this sure let a curve accept the larger offsets below.
const CONFIDENT_PROB: f64 = 0.6;
const WIDTH_MIN: f64 = 2.6;
const WIDTH_MAX: f64 = 4.3;
const CAR_OFFSET_MAX: f64 = 0.8;
const CAR_OFFSET_MAX_CONFIDENT: f64 = 1.5;
const PATH_OFFSET_MAX: f64 = 0.6;
const PATH_OFFSET_MAX_CURVE: f64 = 0.9;
const PATH_OFFSET_MAX_CONFIDENT: f64 = 2.0;
const CURVATURE_MAX: f64 = 1. / 80.;
/// With sure lines: where N16 cuts a 95 m curve it asks for a 60 m one.
const CURVATURE_MAX_CONFIDENT: f64 = 1. / 50.;
/// A move of the lane centre at the car point this large between two steps
/// is the model swapping lanes, not the car moving: hold off `LANE_JUMP_HOLD_S`.
const LANE_JUMP: f64 = 0.7;
const LANE_JUMP_HOLD_S: f64 = 1.;
/// The correction's time constant: the model's frames jitter within 0.1-0.2 s.
const ACCEL_TAU_S: f64 = 0.5;
/// m/s² per second the correction may change at 100 %; scales with the setting.
const ACCEL_RATE_MAX: f64 = 0.4;
/// `LanelessCentering` 200 %: every gain and limit above at most doubles.
const STRENGTH_MAX: f64 = 2.;

const STD_RAMP: (f64, f64) = (0.20, 0.40);
const MERGE_MAX_DW: f64 = 0.5;
const ACQUIRE_FRAMES: u8 = 3;
const CAR_OFFSET_MEMORY_S: f64 = 0.5;
pub(crate) const URGENT_BLOCKS: u32 = Block::Input as u32
    | Block::Curvature as u32
    | Block::Width as u32
    | Block::Jump as u32
    | Block::Merge as u32
    | Block::LaneChange as u32
    | Block::Driver as u32;
const MERGE_MAX_RATE: f64 = 0.3;
const LANE_CHANGE_REST_S: f64 = 1.;
const DRIVER_REST_S: f64 = 0.5;
const BSD_HOLD_S: f64 = 0.5;
/// m: level with the car or just ahead.
const SIDE_DREL: (f64, f64) = (-5., 10.);
const SIDE_MIN_VLEAD: f64 = 2.;
/// A side whose room between the ego line and the road edge, plus the edge's
/// std, stays under this at 0, 5 and 10 m has no lane for a car.
const NO_LANE_GAP: f64 = 2.6;
/// An outer line this sure and this far from the ego line marks a lane.
const OUTER_LANE_PROB: f64 = 0.3;
const OUTER_LANE_GAP: f64 = 2.5;
/// The side-lane test reads edges and outer lines to here, m.
const SIDE_REACH: f64 = 10.;
/// The road edge std the side-lane test trusts at most, m.
const EDGE_STD_MAX: f64 = 1.0;
/// The ego line a trusted edge is measured from must be at least this sure.
const EDGE_LINE_PROB: f64 = 0.5;
/// Radar puts barrier returns up to about a metre inside the model's edge
/// (000004aa/a6/a7: 10th percentile −0.7 to −1.1 m): a track this close
/// inside it, or beyond, and outside the ego line by `LINE_MARGIN`, is the edge.
const EDGE_MARGIN: f64 = 1.5;
const LINE_MARGIN: f64 = 0.3;
/// Only a track no faster than this share of the ego speed may be the edge.
const EDGE_VLEAD_RATIO: f64 = 0.5;
/// No correction toward a road edge (less its std) closer than this to the
/// lane centre the correction aims at, at 0, 5 or 10 m: half a car and a
/// 0.6 m margin, m. A closer centre is a misread line, not a lane.
const EDGE_CLEARANCE: f64 = 1.6;
/// desireState turn/lane-change probabilities, summed.
const TURN_DESIRE_MIN: f64 = 0.2;
const LANE_CHANGE_DESIRE_MIN: f64 = 0.1;
/// log.Desire laneChangeLeft / laneChangeRight.
const LANE_CHANGE_LEFT: usize = 3;
const LANE_CHANGE_RIGHT: usize = 4;
/// Single-line anchor. Both lines this sure, with the lane this wide at 5 m,
/// are a good lane whose width the anchor remembers.
const ANCHOR_STRONG_PROB: f64 = 0.8;
const ANCHOR_STRONG_STD: f64 = 0.2;
const ANCHOR_GOOD_WIDTH: (f64, f64) = (2.8, 3.9);
const ANCHOR_WIDTH_TAU_S: f64 = 2.;
const ANCHOR_HALF_WIDTH: (f64, f64) = (1.45, 1.80);
/// A line this unsure is weak.
const ANCHOR_WEAK_PROB: f64 = 0.5;
const ANCHOR_WEAK_STD: f64 = 0.5;
/// A line that moved this far outward within `ANCHOR_SPREAD_FRAMES` while
/// the lane grew past `ANCHOR_WIDE` (or the good width plus `ANCHOR_WIDE_MARGIN`)
/// is spreading into a pocket or shoulder: weak too.
const ANCHOR_SPREAD: f64 = 0.4;
const ANCHOR_SPREAD_FRAMES: usize = 20;
const ANCHOR_WIDE: f64 = 3.6;
const ANCHOR_WIDE_MARGIN: f64 = 0.5;
/// The anchor line at 0 m may move this much per model frame and this much
/// from where it was in the last good lane; more is another line.
const ANCHOR_STEP_MAX: f64 = 0.15;
const ANCHOR_DRIFT_MAX: f64 = 0.6;
/// From the last good lane, full weight to `ANCHOR_FADE_S`, then a linear
/// fade to nothing at `ANCHOR_FADE_END_S`; the anchor ends at `ANCHOR_HOLD_S`,
/// once the smoothed correction has followed the fade down.
const ANCHOR_FADE_S: f64 = 3.;
const ANCHOR_FADE_END_S: f64 = 7.;
const ANCHOR_HOLD_S: f64 = 8.;
/// Sure-line floor: a line sure (`ANCHOR_STRONG_*`) and continuous for
/// `ACQUIRE_FRAMES` frames keeps the car the anchor half width from it. The
/// correction per metre inside that, m/s² at strength 1.
const FLOOR_GAIN: f64 = 0.55;
/// A shortfall only the model's path at the lookahead shows counts this much.
const FLOOR_FAR_WEIGHT: f64 = 0.5;
/// Once acting, the floor holds to this curvature; it starts only within
/// `CURVATURE_MAX_CONFIDENT`.
const FLOOR_CURVATURE_HOLD: f64 = 1. / 45.;
/// Time constant of the floor's correction falling back, s, and the size
/// below which it has ended, m/s².
const FLOOR_RELEASE_TAU_S: f64 = 0.18;
const FLOOR_END: f64 = 5e-3;
/// In a curve the path term may take at most this share of the road's
/// lateral acceleration toward the outside (a model cutting the curve).
const OUTWARD_PATH_SHARE: f64 = 0.15;
/// It may take more by what the car itself sits inside the centre beyond this, m.
const OUTWARD_INSIDE_DEADBAND: f64 = 0.2;
/// |road lateral acceleration| (m/s²) over which that limit comes in.
const OUTWARD_RAMP: (f64, f64) = (0.1, 0.25);

/// Why the correction is off or ramping out this step, as bits of `block`
/// (ccnc-hda1 controlsState.lanelessCenteringBlock).
/// `anchor` is a state, not a block: the lane centre came from one line.
pub const BLOCK_REASONS: [&str; 17] = [
    "input",
    "speed",
    "curvature",
    "prob",
    "width",
    "offset",
    "jump",
    "std",
    "merge",
    "lanechange",
    "driver",
    "side",
    "bsd",
    "off",
    "anchor",
    "floor",
    "guard",
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u32)]
pub enum Block {
    Input = 1,
    Speed = 1 << 1,
    Curvature = 1 << 2,
    Prob = 1 << 3,
    Width = 1 << 4,
    Offset = 1 << 5,
    Jump = 1 << 6,
    Std = 1 << 7,
    Merge = 1 << 8,
    LaneChange = 1 << 9,
    Driver = 1 << 10,
    Side = 1 << 11,
    Bsd = 1 << 12,
    Off = 1 << 13,
    /// The lane centre came from one sure line and the remembered width.
    Anchor = 1 << 14,
    /// The sure-line floor set the correction this step (a state).
    Floor = 1 << 15,
    /// Predictive boundary correction is acting (a state).
    Guard = 1 << 16,
}

/// The names of the bits set in `mask`, in `BLOCK_REASONS` order.
pub fn block_names(mask: u32) -> Vec<&'static str> {
    BLOCK_REASONS
        .iter()
        .enumerate()
        .filter(|(i, _)| mask & (1 << i) != 0)
        .map(|(_, name)| *name)
        .collect()
}

/// One radarState.leadsLeft / leadsRight entry.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SideLead {
    pub status: bool,
    pub radar: bool,
    pub d_rel: f64,
    pub y_rel: f64,
    pub v_lead: f64,
    pub v_lat: f64,
}

/// The ego lane lines (laneLines[1] left, [2] right), their probabilities and
/// standard deviations, and modelV2.position. Present only when modelV2 has
/// four lane lines, probabilities and stds and at least two path points.
#[derive(Clone, Copy)]
pub struct Lane<'a> {
    pub left_x: &'a [f64],
    pub left_y: &'a [f64],
    pub right_x: &'a [f64],
    pub right_y: &'a [f64],
    pub path_x: &'a [f64],
    pub path_y: &'a [f64],
    pub left_prob: f64,
    pub right_prob: f64,
    pub left_std: f64,
    pub right_std: f64,
}

/// modelV2 road edges (roadEdges[0] left, [1] right), their stds, and the
/// lines beyond the ego lane (laneLines[0] left, [3] right) with their
/// probabilities. Without them every side track stays a vehicle.
#[derive(Clone, Copy)]
pub struct Bounds<'a> {
    pub left_edge_x: &'a [f64],
    pub left_edge_y: &'a [f64],
    pub right_edge_x: &'a [f64],
    pub right_edge_y: &'a [f64],
    pub left_edge_std: f64,
    pub right_edge_std: f64,
    pub left_outer_x: &'a [f64],
    pub left_outer_y: &'a [f64],
    pub right_outer_x: &'a [f64],
    pub right_outer_y: &'a [f64],
    pub left_outer_prob: f64,
    pub right_outer_prob: f64,
}

/// What one control step needs from modelV2, carState, carrotMan and radarState.
#[derive(Clone, Copy)]
pub struct Sample<'a> {
    /// `LanelessCentering` / 100 (see `strength_from_param`); 0 switches it off.
    pub strength: f64,
    pub speed: f64,
    pub model_curvature: f64,
    pub lane: Option<Lane<'a>>,
    pub bounds: Option<Bounds<'a>>,
    /// modelV2.frameId; zero is a valid frame number.
    pub frame_id: u32,
    /// modelV2.meta.desire as its raw value.
    pub desire: u16,
    /// modelV2.meta.laneChangeState is not off.
    pub lane_change: bool,
    pub desire_state: &'a [f64],
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub steering_pressed: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    /// carrotMan.atcType.
    pub atc_type: &'a str,
    pub leads_left: &'a [SideLead],
    pub leads_right: &'a [SideLead],
    /// radarState received valid within the last 0.2 s.
    pub radar_valid: bool,
}

/// `LanelessCentering` (%) as the gain scale, 0..`STRENGTH_MAX`.
pub fn strength_from_param(percent: i32) -> f64 {
    (f64::from(percent).max(0.) / 100.).min(STRENGTH_MAX)
}

/// carrotMan.atcType of an automatic turn or lane change under way (a prepare phase is not).
pub fn atc_active(atc_type: &str) -> bool {
    !(matches!(atc_type, "" | "none" | "straight") || atc_type.ends_with(" prepare"))
}

/// Distances are positive outwards on either side. Trust and approach rate
/// advance only on a new model frame, independently of the anchor's sure line.
#[derive(Default)]
struct GuardLine {
    good: u8,
    bad: u8,
    low: u8,
    trusted: bool,
    last: Option<f64>,
    rate: f64,
}

impl GuardLine {
    fn predict(&mut self, distance: f64, prob: f64, std: f64) -> f64 {
        let good = prob >= 0.7 && std <= 0.3;
        self.good = consecutive(self.good, good);
        self.bad = consecutive(self.bad, !good);
        self.low = consecutive(self.low, prob < 0.3);
        if self.low >= 3 {
            *self = Self::default();
        } else if self.bad >= 10 {
            self.trusted = false;
        } else if self.good >= 3 {
            self.trusted = true;
        }
        if let Some(last) = self.last.replace(distance) {
            let delta = distance - last;
            if delta.abs() <= 0.20 {
                let rate = (delta / DT_MDL).clamp(-0.6, 0.6);
                self.rate += (rate - self.rate) * DT_MDL / (0.4 + DT_MDL);
            }
        }
        let approach = self.rate - self.rate.clamp(-0.10, 0.10);
        const HORIZON_S: f64 = 1.;
        distance + (HORIZON_S * approach).max(-0.30)
    }
}

#[derive(Default)]
struct BoundaryGuard {
    lines: [GuardLine; 2],
    target: f64,
    accel: f64,
    input_hold: f64,
    return_accel: f64,
}

impl BoundaryGuard {
    // Short plans may not reach 24 m. Missing curvature must not reset line trust.
    fn road_curvature(lane: &Lane<'_>) -> Option<f64> {
        let bend = |x: &[f64], y: &[f64]| {
            let y0 = at(x, y, 0.)?;
            [12., 6., 3.]
                .into_iter()
                .find_map(|h| Some((at(x, y, 2. * h)? - 2. * at(x, y, h)? + y0) / (h * h)))
        };
        match (
            bend(lane.left_x, lane.left_y),
            bend(lane.right_x, lane.right_y),
        ) {
            (Some(l), Some(r)) => Some(
                (lane.left_prob * l + lane.right_prob * r)
                    / (lane.left_prob + lane.right_prob).max(0.01),
            ),
            (l, r) => l.or(r),
        }
    }

    fn observe(
        &mut self,
        lane: &Lane<'_>,
        half_width: f64,
        sample: &Sample<'_>,
        ordinary: f64,
    ) -> Option<()> {
        // Positive is rightward. Only credit steering beyond the bend itself.
        let relative = Self::road_curvature(lane).map_or(0., |road| {
            (sample.model_curvature - road) * sample.speed.powi(2) + ordinary
        });
        self.return_accel += (relative - self.return_accel) * DT_MDL / (0.2 + DT_MDL);
        let distances = [
            -at(lane.left_x, lane.left_y, 0.)?,
            at(lane.right_x, lane.right_y, 0.)?,
        ];
        let probs = [lane.left_prob, lane.right_prob];
        let stds = [lane.left_std, lane.right_std];
        // Trust bridges short gaps, but a fading line loses authority now.
        let confidence = probs.map(|p| ((p - 0.45) / (0.70 - 0.45)).clamp(0., 1.));
        let safe = (half_width - 0.35).min(1.20);
        let spare = [0, 1].map(|i| {
            let predicted = self.lines[i].predict(distances[i], probs[i], stds[i]);
            1.8 * (predicted - safe)
        });
        let push = |i: usize, other: usize| {
            if !self.lines[i].trusted {
                return 0.;
            }
            let away = if i == 0 {
                self.return_accel
            } else {
                -self.return_accel
            };
            let need = ((-spare[i]).clamp(0., 0.45) - away.max(0.)).max(0.);
            let force = if probs[other] >= 0.5 {
                need.min(spare[other].max(0.))
            } else {
                need
            };
            force * confidence[i]
        };
        self.target = push(0, 1) - push(1, 0);
        Some(())
    }

    fn step(&mut self, enabled: bool, speed_ramp: f64) -> f64 {
        let target = self.target * speed_ramp;
        if !enabled || self.input_hold > 0. || speed_ramp == 0. {
            self.accel = 0.;
        } else if target.abs() < self.accel.abs() || target * self.accel < 0. {
            self.accel += (target - self.accel) * DT / 0.2;
            if target == 0. && self.accel.abs() < 0.001 {
                self.accel = 0.;
            }
        } else {
            self.accel += (target - self.accel).clamp(-0.8 * DT, 0.8 * DT);
        }
        self.input_hold = (self.input_hold - DT).max(0.);
        self.accel
    }
}

pub(crate) fn guarded_accel(base: f64, guard: f64) -> f64 {
    if base * guard < 0. {
        guard
    } else {
        (base + guard).clamp(-0.60, 0.60)
    }
}

/// Preserve the ordinary controller's request and its vetoes through a guard.
#[derive(Clone, Copy)]
pub(crate) struct OrdinaryRequest {
    pub accel: f64,
    pub limits: (f64, f64),
    pub urgent: bool,
}

#[derive(Default)]
pub struct Centering {
    guard: BoundaryGuard,
    pub(crate) ordinary: Option<OrdinaryRequest>,
    pub(crate) path: PathTarget,
    pub(crate) blend: f64,
    integral: f64,
    /// Smoothed, rate-limited target before the blend, m/s².
    accel: f64,
    /// Combined request including the boundary guard, m/s².
    pub accel_out: f64,
    /// The correction's curvature range the side traffic allows (left, right).
    pub curvature_limits: (f64, f64),
    /// `Block` bits of this step.
    pub block: u32,
    /// Signed share (−1..1) of the straight cap's extra room a held car
    /// offset opens; + allows a larger + correction.
    pub straight_boost: f64,
    /// The car offset held over `STRAIGHT_OFFSET_TAU_S`, m.
    car_held: f64,
    last_car: Option<f64>,
    last_car_age: f64,
    hold: f64,
    lc_rest: f64,
    driver_rest: f64,
    bsd_left: f64,
    bsd_right: f64,
    frame: Option<u32>,
    prob: bool,
    prob_count: u8,
    offset_confident: bool,
    offset_count: u8,
    offset_weak_count: u8,
    noisy: bool,
    std_count: u8,
    merge_direction: i8,
    merge_count: u8,
    merge_clear: u8,
    w_filtered: Option<f64>,
    merge: bool,
    merge_geometry_valid: bool,
    anchor: Anchor,
    /// The line the lane centre came from this step: −1 left, +1 right, 0 none.
    pub anchor_side: i8,
    /// The controller withdraws the correction at once (`URGENT_BLOCKS`),
    /// unless the sure-line floor is what acts.
    pub urgent: bool,
    /// Last step's output came from the sure-line floor, or from the centre.
    floor_on: bool,
    centre_on: bool,
    /// Last step's output was the centre's correction decaying while its
    /// weight was 0 without a block.
    release_on: bool,
}

/// What the single-line anchor remembers between model frames. Index 0 is
/// the left line, 1 the right.
#[derive(Default)]
struct Anchor {
    /// The lane width at 5 m while both lines were good, smoothed.
    good_width: Option<f64>,
    /// Seconds since the last good lane.
    age: f64,
    /// Each line at 0 m in the last good lane, and in the last frame.
    good_y0: [f64; 2],
    last_y0: [f64; 2],
    /// Each line has stayed sure and continuous since the last good lane.
    tracked: [bool; 2],
    /// Each line's outward position at 5 m over the last frames.
    outward: [[f64; 2]; ANCHOR_SPREAD_FRAMES],
    outward_len: usize,
    outward_next: usize,
    spreading: [bool; 2],
    /// The anchor line, when the centre comes from it.
    side: Option<usize>,
    /// Consecutive frames a line has been the candidate (to start), or the
    /// anchor line has not been (to stop): one-frame flicker changes nothing.
    pending: (Option<usize>, u8),
    lost: u8,
    /// Consecutive frames each line has been sure and moved at most
    /// `ANCHOR_STEP_MAX`, for the sure-line floor.
    sure: [u8; 2],
}

impl Anchor {
    fn forget(&mut self) {
        self.sure = [0; 2];
        self.tracked = [false; 2];
        self.spreading = [false; 2];
        self.outward_len = 0;
        self.side = None;
        self.pending = (None, 0);
        self.lost = 0;
    }

    /// Per model frame: whether one sure, continuously tracked line should
    /// set the lane centre, and which.
    fn update_frame(&mut self, lane: &Lane<'_>) {
        let points = [
            at(lane.left_x, lane.left_y, 0.),
            at(lane.right_x, lane.right_y, 0.),
            at(lane.left_x, lane.left_y, CAR_POINT),
            at(lane.right_x, lane.right_y, CAR_POINT),
        ];
        let [Some(l0), Some(r0), Some(l5), Some(r5)] = points else {
            self.forget();
            return;
        };
        let y0 = [l0, r0];
        let outward = [-l5, r5];
        let width = r5 - l5;
        let prob = [lane.left_prob, lane.right_prob];
        let std = [lane.left_std, lane.right_std];
        let strong = |i: usize| prob[i] >= ANCHOR_STRONG_PROB && std[i] <= ANCHOR_STRONG_STD;
        if strong(0) && strong(1) && (ANCHOR_GOOD_WIDTH.0..=ANCHOR_GOOD_WIDTH.1).contains(&width) {
            let alpha = DT_MDL / (ANCHOR_WIDTH_TAU_S + DT_MDL);
            self.good_width = Some(self.good_width.map_or(width, |w| w + alpha * (width - w)));
            self.age = 0.;
            self.good_y0 = y0;
            self.tracked = [true; 2];
            self.spreading = [false; 2];
            self.side = None;
            self.pending = (None, 0);
        } else {
            for i in 0..2 {
                self.tracked[i] &= strong(i)
                    && (y0[i] - self.last_y0[i]).abs() <= ANCHOR_STEP_MAX
                    && (y0[i] - self.good_y0[i]).abs() <= ANCHOR_DRIFT_MAX;
            }
            let wide = self
                .good_width
                .is_some_and(|w| width > ANCHOR_WIDE.max(w + ANCHOR_WIDE_MARGIN));
            let rise = [0, 1].map(|i| {
                outward[i]
                    - self.outward[..self.outward_len]
                        .iter()
                        .map(|o| o[i])
                        .fold(f64::INFINITY, f64::min)
            });
            for i in 0..2 {
                self.spreading[i] = wide && (self.spreading[i] || rise[i] >= ANCHOR_SPREAD);
            }
            // The car drifting toward the spreading side moves the other line
            // outward too: only the line that moved out more is spreading.
            if self.spreading == [true; 2] {
                self.spreading = [rise[0] > rise[1], rise[1] > rise[0]];
            }
            let weak = |i: usize| {
                prob[i] < ANCHOR_WEAK_PROB || std[i] >= ANCHOR_WEAK_STD || self.spreading[i]
            };
            let candidate = match (weak(0), weak(1)) {
                (true, false) => Some(1),
                (false, true) => Some(0),
                _ => None,
            };
            let candidate = candidate.filter(|&i| {
                self.tracked[i] && self.good_width.is_some() && self.age <= ANCHOR_HOLD_S
            });
            match self.side {
                // A broken track or the hold running out ends it at once.
                Some(i) if !self.tracked[i] || self.age > ANCHOR_HOLD_S => self.side = None,
                Some(i) if candidate == Some(i) => self.lost = 0,
                Some(_) => {
                    self.lost += 1;
                    if self.lost >= ACQUIRE_FRAMES {
                        self.side = None;
                    }
                }
                None => {
                    self.pending = match (candidate, self.pending) {
                        (Some(i), (Some(j), count)) if i == j => (Some(i), count.saturating_add(1)),
                        (Some(i), _) => (Some(i), 1),
                        (None, _) => (None, 0),
                    };
                    if self.pending.1 >= ACQUIRE_FRAMES {
                        self.side = self.pending.0;
                        self.pending = (None, 0);
                        self.lost = 0;
                    }
                }
            }
        }
        self.sure = [0, 1].map(|i| {
            let steady = (y0[i] - self.last_y0[i]).abs() <= ANCHOR_STEP_MAX;
            consecutive(self.sure[i], strong(i) && (steady || self.sure[i] == 0))
        });
        self.last_y0 = y0;
        self.outward[self.outward_next] = outward;
        self.outward_next = (self.outward_next + 1) % ANCHOR_SPREAD_FRAMES;
        self.outward_len = (self.outward_len + 1).min(ANCHOR_SPREAD_FRAMES);
    }

    /// The weight left as the hold runs out.
    fn fade(&self) -> f64 {
        clip(
            (ANCHOR_FADE_END_S - self.age) / (ANCHOR_FADE_END_S - ANCHOR_FADE_S),
            0.,
            1.,
        )
    }

    fn half_width(&self) -> f64 {
        self.good_width.map_or(ANCHOR_HALF_WIDTH.0, |w| {
            clip(w / 2., ANCHOR_HALF_WIDTH.0, ANCHOR_HALF_WIDTH.1)
        })
    }

    /// Sure-line floor: how far (m, + right) to move the car so that no sure
    /// line is nearer than the half width, and each sure line's shortfall now
    /// and at 5 m with the car carried along the curve. The push also counts
    /// (at `FLOOR_FAR_WEIGHT`) where the model's path puts the car at the
    /// lookahead. A lane narrower than two half widths gets nothing.
    ///
    /// Also whether each sure line is that close now, even where both are
    /// and the push and per-line shortfall are 0.
    fn floor(&self, lane: &Lane<'_>, speed: f64, kappa: f64) -> (f64, [f64; 2], [bool; 2]) {
        let floor = self.half_width();
        let projected = kappa * CAR_POINT.powi(2) / 2.;
        let l = lookahead(speed);
        let path_l = at(lane.path_x, lane.path_y, l);
        let lines = [
            (lane.left_x, lane.left_y, -1.),
            (lane.right_x, lane.right_y, 1.),
        ];
        // Outward clearance of line i now and at 5 m, and from the path at l.
        let clearance = |i: usize| {
            let (x, y, sign) = lines[i];
            let near = at(x, y, 0.).zip(at(x, y, CAR_POINT))?;
            let far = at(x, y, l).zip(path_l)?;
            Some((
                (near.0 * sign).min((near.1 - projected) * sign),
                (far.0 - far.1) * sign,
            ))
        };
        let (Some(left), Some(right)) = (clearance(0), clearance(1)) else {
            return (0., [0.; 2], [false; 2]);
        };
        // Lines that cross are a confused model.
        if left.0 <= -right.0 {
            return (0., [0.; 2], [false; 2]);
        }
        let sure = |i: usize, value: f64| {
            if self.sure[i] >= ACQUIRE_FRAMES {
                value
            } else {
                0.
            }
        };
        let close = [0, 1].map(|i| sure(i, (floor - [left, right][i].0).max(0.)));
        let deficit = [0, 1].map(|i| {
            let far = (floor - [left, right][i].1).max(0.);
            sure(i, close[i].max(FLOOR_FAR_WEIGHT * far))
        });
        let near = close.map(|c| c > 0.);
        if deficit[0] > 0. && deficit[1] > 0. {
            return (0., [0.; 2], near);
        }
        // Never closer to the other line than its own floor.
        let room = [left, right].map(|(near, _)| (near - floor).max(0.));
        (
            deficit[0].min(room[1]) - deficit[1].min(room[0]),
            close,
            near,
        )
    }
}

/// The path term `path_term` (m/s²) when it pulls toward the outside of a
/// curve of `kappa` (a model cutting it): at most `OUTWARD_PATH_SHARE` of the
/// road's lateral acceleration, plus `per_m` (m/s² per m) for each metre the
/// car offset `car` (lane centre − car, m) puts the car inside the centre past
/// `OUTWARD_INSIDE_DEADBAND`. It ramps in from the term itself over
/// `OUTWARD_RAMP`, so a straight keeps the term as it is and it never grows.
fn limit_outward(path_term: f64, kappa: f64, road_accel: f64, car: f64, per_m: f64) -> f64 {
    // A term, curvature or road that is not finite keeps the term as it was.
    if path_term.is_finite() && path_term * kappa < 0. && road_accel.abs() > OUTWARD_RAMP.0 {
        let ramp = clip(
            (road_accel.abs() - OUTWARD_RAMP.0) / (OUTWARD_RAMP.1 - OUTWARD_RAMP.0),
            0.,
            1.,
        );
        let inside = (-car * kappa.signum() - OUTWARD_INSIDE_DEADBAND).max(0.);
        let limit = OUTWARD_PATH_SHARE * road_accel.abs() + per_m * inside;
        let p = path_term.abs();
        path_term.signum() * (p + (p.min(limit) - p) * ramp)
    } else {
        path_term
    }
}

/// numpy.clip: NaN passes through, bounds may be infinite.
fn clip(value: f64, low: f64, high: f64) -> f64 {
    if value < low {
        low
    } else if value > high {
        high
    } else {
        value
    }
}

fn lookahead(speed: f64) -> f64 {
    clip(speed * LOOKAHEAD_S, LOOKAHEAD_MIN, LOOKAHEAD_MAX)
}

/// Linear interpolation of y at x along increasing xs; None outside the data
/// or for bad input.
fn at(xs: &[f64], ys: &[f64], x: f64) -> Option<f64> {
    if xs.len() < 2
        || xs.len() != ys.len()
        || !x.is_finite()
        || !(xs[0] <= x && x <= xs[xs.len() - 1])
    {
        return None;
    }
    let index = xs.windows(2).position(|w| x <= w[1])?;
    let (x0, x1) = (xs[index], xs[index + 1]);
    if !x0.is_finite() || !x1.is_finite() || x1 <= x0 || x < x0 {
        return None;
    }
    let value = if x == x1 {
        ys[index + 1]
    } else {
        (ys[index + 1] - ys[index]) / (x1 - x0) * (x - x0) + ys[index]
    };
    value.is_finite().then_some(value)
}

/// Lane width at x, measured across the lane's heading there.
fn normal_width(lane: &Lane<'_>, x: f64) -> Option<f64> {
    let left = at(lane.left_x, lane.left_y, x)?;
    let right = at(lane.right_x, lane.right_y, x)?;
    let x1 = (x - 1.).max(0.);
    let ends = [
        at(lane.left_x, lane.left_y, x + 1.)?,
        at(lane.right_x, lane.right_y, x + 1.)?,
        at(lane.left_x, lane.left_y, x1)?,
        at(lane.right_x, lane.right_y, x1)?,
    ];
    let yaw = ((ends[0] + ends[1]) / 2. - (ends[2] + ends[3]) / 2.).atan2(x + 1. - x1);
    Some((right - left) * yaw.cos())
}

/// One side of the road as the side-lane test sees it, in metres outward
/// from the car (left: −y, right: +y).
struct Side<'a> {
    line_x: &'a [f64],
    line_y: &'a [f64],
    line_prob: f64,
    /// The ego lane's other line, for its centre.
    other_x: &'a [f64],
    other_y: &'a [f64],
    edge_x: &'a [f64],
    edge_y: &'a [f64],
    edge_std: f64,
    /// The edge is finite with x increasing to `SIDE_REACH`; the edge and
    /// outer arrays are cut there.
    edge_known: bool,
    outer_x: &'a [f64],
    outer_y: &'a [f64],
    outer_prob: f64,
    /// −1 left, +1 right: model y times this is outward.
    sign: f64,
}

impl Side<'_> {
    /// The road edge `y` m outward of the car at x when this side certainly has
    /// no lane beyond the ego line; None whenever that is not sure.
    fn edge_without_lane(&self, x: f64) -> Option<f64> {
        // `at` gives finite values only and `valid_lane` checked the probability.
        if !self.edge_std.is_finite()
            || self.edge_std < 0.
            || self.edge_std > EDGE_STD_MAX
            || !self.outer_prob.is_finite()
            || self.line_prob < EDGE_LINE_PROB
        {
            return None;
        }
        for point in [0., 5., 10.] {
            let line = at(self.line_x, self.line_y, point)? * self.sign;
            let edge = at(self.edge_x, self.edge_y, point)? * self.sign;
            // An edge inside the ego lane is a confused model, not a narrow side.
            if edge - line + self.edge_std >= NO_LANE_GAP || edge - line <= -0.5 {
                return None;
            }
            if self.outer_prob >= OUTER_LANE_PROB {
                let outer = at(self.outer_x, self.outer_y, point)? * self.sign;
                if outer - line >= OUTER_LANE_GAP {
                    return None;
                }
            }
        }
        Some(at(self.edge_x, self.edge_y, x)? * self.sign)
    }

    /// The road edge, less its std, is within `EDGE_CLEARANCE` of the lane
    /// centre. An edge that does not reach `SIDE_REACH` counts as close.
    fn edge_too_close(&self) -> bool {
        if !self.edge_known {
            return true;
        }
        // A std that is not a finite number counts as close.
        let std = if self.edge_std.is_finite() {
            self.edge_std.max(0.)
        } else {
            f64::INFINITY
        };
        [0., 5., 10.].into_iter().any(|x| {
            let centre = at(self.line_x, self.line_y, x)
                .zip(at(self.other_x, self.other_y, x))
                .map(|(line, other)| (line + other) / 2.);
            at(self.edge_x, self.edge_y, x)
                .zip(centre)
                .is_some_and(|(edge, centre)| (edge - centre) * self.sign - std < EDGE_CLEARANCE)
        })
    }

    fn line_outward(&self, x: f64) -> Option<f64> {
        Some(at(self.line_x, self.line_y, x)? * self.sign)
    }

    /// A track the radar puts at or beyond an edge with no lane before it:
    /// guardrail or barrier returns, not traffic.
    fn is_edge(&self, lead: &SideLead, speed: f64) -> bool {
        // radarState yRel is + left; model y is + right.
        let outward = -lead.y_rel * self.sign;
        let x = clip(lead.d_rel, 0., SIDE_DREL.1);
        lead.v_lead <= EDGE_VLEAD_RATIO * speed
            && self
                .line_outward(x)
                .is_some_and(|line| outward >= line + LINE_MARGIN)
            && self
                .edge_without_lane(x)
                .is_some_and(|edge| outward >= edge - EDGE_MARGIN)
    }
}

/// The two sides for the side-lane test, or None without lane or bounds.
fn sides<'a>(lane: Option<&Lane<'a>>, bounds: Option<&Bounds<'a>>) -> Option<[Side<'a>; 2]> {
    let (lane, b) = (lane?, bounds?);
    // Only the first `SIDE_REACH` m is read: a hairpin's far edge may turn back.
    let reaching = |x: &'a [f64], y: &'a [f64]| {
        near(x, y, SIDE_REACH).filter(|(x, _)| x[x.len() - 1] >= SIDE_REACH)
    };
    let left_edge = reaching(b.left_edge_x, b.left_edge_y);
    let right_edge = reaching(b.right_edge_x, b.right_edge_y);
    let (left_outer_x, left_outer_y) = reaching(b.left_outer_x, b.left_outer_y).unwrap_or_default();
    let (right_outer_x, right_outer_y) =
        reaching(b.right_outer_x, b.right_outer_y).unwrap_or_default();
    let (left_edge_x, left_edge_y) = left_edge.unwrap_or_default();
    let (right_edge_x, right_edge_y) = right_edge.unwrap_or_default();
    Some([
        Side {
            line_x: lane.left_x,
            line_y: lane.left_y,
            line_prob: lane.left_prob,
            other_x: lane.right_x,
            other_y: lane.right_y,
            edge_x: left_edge_x,
            edge_y: left_edge_y,
            edge_std: b.left_edge_std,
            edge_known: left_edge.is_some(),
            outer_x: left_outer_x,
            outer_y: left_outer_y,
            outer_prob: b.left_outer_prob,
            sign: -1.,
        },
        Side {
            line_x: lane.right_x,
            line_y: lane.right_y,
            line_prob: lane.right_prob,
            other_x: lane.left_x,
            other_y: lane.left_y,
            edge_x: right_edge_x,
            edge_y: right_edge_y,
            edge_std: b.right_edge_std,
            edge_known: right_edge.is_some(),
            outer_x: right_outer_x,
            outer_y: right_outer_y,
            outer_prob: b.right_outer_prob,
            sign: 1.,
        },
    ])
}

/// Adjacent tracks and a held BSD are directional vetoes, including parallel
/// traffic. Keep a cached close track conservative while radar is stale. A
/// track is dropped only as a return of a road edge with no lane before it;
/// BSD always vetoes. A road edge within `EDGE_CLEARANCE` vetoes as traffic.
fn side_limit(leads: &[SideLead], bsd: bool, side: Option<&Side<'_>>, speed: f64) -> (f64, u32) {
    let traffic = leads.iter().any(|lead| {
        SIDE_DREL.0 <= lead.d_rel
            && lead.d_rel <= SIDE_DREL.1
            && lead.v_lead > SIDE_MIN_VLEAD
            && !side.is_some_and(|side| side.is_edge(lead, speed))
    }) || side.is_some_and(Side::edge_too_close);
    let reasons = u32::from(traffic) * Block::Side as u32 | u32::from(bsd) * Block::Bsd as u32;
    (if reasons == 0 { f64::INFINITY } else { 0. }, reasons)
}

/// `x` and `y` up to the first x at `reach` (all of them if none is), when
/// they are the same length, finite there and x strictly increases there.
fn near<'a>(x: &'a [f64], y: &'a [f64], reach: f64) -> Option<(&'a [f64], &'a [f64])> {
    if x.len() < 2 || x.len() != y.len() {
        return None;
    }
    let end = x
        .iter()
        .position(|v| *v >= reach)
        .map_or(x.len(), |i| i + 1);
    let (x, y) = (&x[..end], &y[..end]);
    let ok = x.len() >= 2
        && x.iter().chain(y).all(|v| v.is_finite())
        && x.windows(2).all(|w| w[1] - w[0] > 0.);
    ok.then_some((x, y))
}

/// The ego lane over the range the correction reads (to the first point at
/// `lookahead + 1` m) when every value there is finite and each x strictly
/// increases. A sharp curve's far plan may turn back; it is dropped, not the lane.
fn valid_lane<'a>(lane: Option<Lane<'a>>, speed: f64) -> Option<Lane<'a>> {
    let lane = lane?;
    let reach = lookahead(speed) + 1.;
    let (left_x, left_y) = near(lane.left_x, lane.left_y, reach)?;
    let (right_x, right_y) = near(lane.right_x, lane.right_y, reach)?;
    let (path_x, path_y) = near(lane.path_x, lane.path_y, reach)?;
    let probabilities = [lane.left_prob, lane.right_prob]
        .into_iter()
        .all(|p| (0. ..=1.).contains(&p));
    let deviations = [lane.left_std, lane.right_std]
        .into_iter()
        .all(|std| std.is_finite() && std >= 0.);
    (probabilities && deviations).then_some(Lane {
        left_x,
        left_y,
        right_x,
        right_y,
        path_x,
        path_y,
        ..lane
    })
}

fn consecutive(count: u8, pass: bool) -> u8 {
    if pass {
        count.saturating_add(1)
    } else {
        0
    }
}

/// The correction's cap, m/s², at `scale` on a road of `model_accel` m/s².
pub fn accel_cap(scale: f64, model_accel: f64) -> f64 {
    let opening_cap = if scale <= 1.4 {
        0.50 * scale / 1.4
    } else {
        0.50 + 0.25 * (scale - 1.4)
    };
    ((ACCEL_MAX + CURVE_CAP_GAIN * model_accel.abs().min(CURVE_ACCEL_MAX)) * scale).min(opening_cap)
}

/// Position errors in metres. Only the safety envelope is sampled at 100 Hz.
#[derive(Default)]
pub(crate) struct PathTarget {
    pub h: f64,
    pub z: f64,
    pub quality: f64,
    pub error: f64,
    pub weights: [f64; 2],
    pub urgent: [bool; 2],
    rest: [u8; 2],
    merge_rest: u8,
    pub range: f64,
    rate: f64,
    aligned: bool,
    gap: bool,
}

fn ramp(x: f64, lo: f64, hi: f64) -> f64 {
    openpilot_control_policy::math::smoothstep((x - lo) / (hi - lo))
}

impl PathTarget {
    fn observe(&mut self, s: &Sample<'_>, lane: &Lane<'_>) -> Option<f64> {
        let center =
            |x| Some((at(lane.left_x, lane.left_y, x)? + at(lane.right_x, lane.right_y, x)?) * 0.5);
        let x = 1.5 * s.speed;
        let path = center(x)? - at(lane.path_x, lane.path_y, x)?;
        self.error = center(CAR_POINT)? - 12.5 * s.model_curvature;
        let w =
            at(lane.right_x, lane.right_y, CAR_POINT)? - at(lane.left_x, lane.left_y, CAR_POINT)?;
        self.quality = ramp(lane.left_prob.min(lane.right_prob), 0.8, 0.95)
            * (1. - ramp(lane.left_std.max(lane.right_std), 0.08, 0.2))
            * ramp(w, 2.8, 3.)
            * (1. - ramp(w, 3.7, 3.9))
            * (1. - ramp(self.range, 0.1, 0.25))
            * (1. - ramp(self.rate.abs(), 0.18, 0.4))
            * ramp(s.speed, MIN_SPEED, FULL_SPEED);
        self.aligned = self.error * path > 0. && self.quality > 0.;
        Some(path)
    }

    fn clearance(&mut self, s: &Sample<'_>, sides: Option<&[Side<'_>; 2]>) -> Option<()> {
        let sides = sides?;
        for (i, side) in sides.iter().enumerate() {
            if !side.edge_known || !side.edge_std.is_finite() || side.edge_std < 0. {
                return None;
            }
            let center = |x| {
                Some((at(side.line_x, side.line_y, x)? + at(side.other_x, side.other_y, x)?) * 0.5)
            };
            for x in [0., 5., 10.] {
                let room =
                    side.sign * (at(side.edge_x, side.edge_y, x)? - center(x)?) - side.edge_std;
                self.weights[i] = self.weights[i].min(ramp(room, 1.6, 1.9));
                self.urgent[i] |= room <= 1.6;
            }
            let leads = if i == 0 { s.leads_left } else { s.leads_right };
            for lead in leads {
                if !lead.status
                    || !lead.radar
                    || !lead.d_rel.is_finite()
                    || !lead.v_lead.is_finite()
                    || !lead.v_lat.is_finite()
                    || !lead.y_rel.is_finite()
                    || -side.sign * lead.y_rel <= 0.
                {
                    return None;
                }
                let d = lead.d_rel;
                if !(-5. ..=30.).contains(&d) || lead.v_lead <= SIDE_MIN_VLEAD {
                    continue;
                }
                if d <= 10. {
                    if side.is_edge(lead, s.speed) {
                        continue;
                    }
                    self.urgent = [true; 2];
                    self.weights = [0.; 2];
                    return Some(());
                }
                let r = (-side.sign * lead.y_rel).min(-side.sign * (lead.y_rel + center(10.)?));
                let a = ramp(r, 3.9, 4.9);
                let far = ramp(d, 10., 20.);
                self.weights[i] = self.weights[i].min(a * far + (1. - a) * ramp(d, 20., 30.));
                self.weights[1 - i] = self.weights[1 - i].min(a + (1. - a) * far);
            }
        }
        Some(())
    }

    fn update(
        &mut self,
        s: &Sample<'_>,
        sides: Option<&[Side<'_>; 2]>,
        block: u32,
        frame: bool,
        reset: bool,
        bsd: bool,
        active: bool,
    ) {
        self.urgent = [bsd || block & URGENT_BLOCKS != 0; 2];
        self.weights = [1.; 2];
        if !s.radar_valid || self.clearance(s, sides).is_none() {
            self.weights = [0.; 2];
        }
        for i in 0..2 {
            if self.weights[i] == 0. {
                self.rest[i] = 100;
            } else if self.rest[i] > 0 {
                self.weights[i] = 0.;
                self.rest[i] -= 1;
            }
        }
        if self.range >= 0.25 || block & Block::Merge as u32 != 0 {
            self.merge_rest = 201;
        } else {
            self.merge_rest = self.merge_rest.saturating_sub(1);
        }
        if reset {
            self.h = 0.;
            self.z = 0.;
            self.aligned = false;
        }
        let mut path = None;
        if frame {
            self.aligned = false;
            self.quality = 0.;
            if !self.gap && block & Block::Input as u32 == 0 {
                path = s.lane.as_ref().and_then(|l| self.observe(s, l));
            }
        }
        let hard = block & !(Block::Prob as u32 | Block::Std as u32) != 0
            || self.gap
            || self.merge_rest > 0
            || bsd
            || !s.radar_valid
            || s.lane.is_none();
        if hard || !active || reset {
            self.weights = [0.; 2];
        }
        if hard {
            let decay = (-DT / 0.5).exp();
            self.h *= decay;
            self.z *= decay;
        } else if frame {
            if let Some(path) = path.filter(|_| self.aligned && block == 0 && !reset) {
                self.h += DT_MDL / 4. * (self.quality * self.error.clamp(-0.25, 0.25) - self.h);
                self.z += DT_MDL / 2. * (self.quality * path.clamp(-0.24, 0.24) - self.z);
            } else {
                self.h *= (-DT_MDL).exp();
                self.z *= (-DT_MDL).exp();
            }
        }
    }

    pub fn distance(&self, strength: f64) -> f64 {
        if !self.aligned || self.z * self.h <= 0. || self.z * self.error <= 0. {
            return 0.;
        }
        let m = (self.z.abs() * (0.9 * strength).min(1.) * ramp(self.h.abs(), 0.03, 0.09))
            .min(0.16875 * strength.min(1.));
        self.z.signum()
            * self.weights[usize::from(self.z > 0.)]
            * m
            * ramp(self.error.abs(), 0., 0.03)
    }
}
impl Centering {
    /// Ordinary centring/floor request before the independent guard, m/s².
    pub fn ordinary_accel(&self) -> f64 {
        self.ordinary
            .map_or(self.accel_out, |request| request.accel)
    }

    pub fn guard_accel(&self) -> f64 {
        self.guard.accel
    }

    /// Clears every state; the next steps ramp in from nothing.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn update_merge(&mut self, lane: &Lane<'_>, speed: f64) -> Option<()> {
        let widths = [
            0.,
            20f64.min(1.2 * speed),
            35f64.min(2. * speed),
            lookahead(speed),
        ]
        .map(|x| normal_width(lane, x));
        let [Some(w0), Some(wm), Some(w2), Some(wl)] = widths else {
            self.merge_count = 0;
            self.merge_clear = 0;
            return None;
        };
        let previous = *self.w_filtered.get_or_insert(wm);
        let filtered = previous + DT_MDL / (0.4 + DT_MDL) * (wm - previous);
        self.w_filtered = Some(filtered);
        let rate = (filtered - previous) / DT_MDL;
        let range = w0.max(wm).max(w2).max(wl) - w0.min(wm).min(w2).min(wl);
        self.path.range = range;
        self.path.rate = rate;
        let slope = wl - w0;
        if range > MERGE_MAX_DW {
            self.merge = true;
        }
        if range <= MERGE_MAX_DW
            && slope.abs() >= 0.35
            && rate.abs() > MERGE_MAX_RATE
            && slope.signum() == rate.signum()
        {
            let direction = slope.signum() as i8;
            self.merge_count = if direction == self.merge_direction {
                self.merge_count.saturating_add(1)
            } else {
                1
            };
            self.merge_direction = direction;
            self.merge |= self.merge_count >= ACQUIRE_FRAMES;
        } else {
            self.merge_count = 0;
        }
        self.merge_clear = consecutive(self.merge_clear, range <= 0.25);
        if self.merge_clear >= ACQUIRE_FRAMES {
            self.merge = false;
        }
        Some(())
    }

    fn update_probability(&mut self, prob: f64, new_frame: bool) {
        if prob < 0.45 {
            self.prob = false;
            self.prob_count = 0;
        } else if new_frame {
            if self.prob {
                self.prob_count = consecutive(self.prob_count, prob < LINE_PROB_MIN);
                if self.prob_count >= 2 {
                    self.prob = false;
                    self.prob_count = 0;
                }
            } else {
                self.prob_count = consecutive(self.prob_count, prob >= 0.55);
                if self.prob_count >= ACQUIRE_FRAMES {
                    self.prob = true;
                    self.prob_count = 0;
                }
            }
            self.offset_count = consecutive(self.offset_count, prob >= CONFIDENT_PROB && self.prob);
            self.offset_weak_count = consecutive(self.offset_weak_count, prob < 0.55);
            if self.offset_count >= ACQUIRE_FRAMES {
                self.offset_confident = true;
            }
        }
        if !self.prob || self.offset_weak_count >= 12 {
            self.offset_confident = false;
            self.offset_count = 0;
        }
    }

    /// The car's offset from the lane centre at 5 m and the path's at the
    /// lookahead, or None (with `Block::Input`) when the lane lacks them.
    fn offsets(
        lane: &Lane<'_>,
        speed: f64,
        kappa: f64,
        confident: bool,
        fails: &mut u32,
    ) -> Option<(f64, f64, f64)> {
        let l = lookahead(speed);
        let points = (
            at(lane.left_x, lane.left_y, CAR_POINT),
            at(lane.right_x, lane.right_y, CAR_POINT),
            at(lane.left_x, lane.left_y, l),
            at(lane.right_x, lane.right_y, l),
            at(lane.path_x, lane.path_y, l),
        );
        let (Some(left5), Some(right5), Some(left_l), Some(right_l), Some(path_l)) = points else {
            *fails |= Block::Input as u32;
            return None;
        };
        if right5 <= left5 || right_l <= left_l {
            *fails |= Block::Input as u32;
            return None;
        }
        let projected_car = kappa * CAR_POINT.powi(2) / 2.;
        let car = (left5 + right5) / 2. - projected_car;
        let path = (left_l + right_l) / 2. - path_l;
        let curve = ((kappa.abs() * speed * speed).min(CURVE_ACCEL_MAX) / CURVE_FULL).min(1.);
        let (path_max, car_max) = if confident {
            (
                PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CONFIDENT - PATH_OFFSET_MAX) * curve,
                CAR_OFFSET_MAX + (CAR_OFFSET_MAX_CONFIDENT - CAR_OFFSET_MAX) * curve,
            )
        } else {
            (
                PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CURVE - PATH_OFFSET_MAX) * curve,
                CAR_OFFSET_MAX,
            )
        };
        let width = right5 - left5;
        if !(WIDTH_MIN..=WIDTH_MAX).contains(&width) || !(2.2..=4.8).contains(&(right_l - left_l)) {
            *fails |= Block::Width as u32;
        }
        let car_margin = (right5 - projected_car).min(projected_car - left5) - 0.05;
        let path_margin = if confident && curve > 0. && car_margin > 0. {
            path_max - path.abs()
        } else {
            (right_l - path_l).min(path_l - left_l) - 0.05
        };
        let margin = (car_max - car.abs())
            .min(path_max - path.abs())
            .min(car_margin)
            .min(path_margin);
        if margin <= 0. {
            *fails |= Block::Offset as u32;
        }
        Some((car, path, clip(margin / 0.10, 0., 1.)))
    }

    /// One controlsd step in laneless mode: the curvature to add, 1/m.
    pub fn update(&mut self, sample: &Sample<'_>) -> f64 {
        let v = sample.speed;
        let kappa = sample.model_curvature;
        let scale = if sample.strength.is_finite() {
            sample.strength.clamp(0., STRENGTH_MAX)
        } else {
            0.
        };
        let mut fails = if scale > 0. { 0 } else { Block::Off as u32 };

        // Rests and holds that run whether or not the correction acts
        let ds = sample.desire_state;
        let lc_now = sample.desire != 0
            || sample.lane_change
            || sample.left_blinker
            || sample.right_blinker
            || atc_active(sample.atc_type)
            || ds.iter().any(|value| !value.is_finite())
            || (ds.len() > LANE_CHANGE_RIGHT
                && (ds[1..5].iter().sum::<f64>() >= TURN_DESIRE_MIN
                    || ds[LANE_CHANGE_LEFT] >= LANE_CHANGE_DESIRE_MIN
                    || ds[LANE_CHANGE_RIGHT] >= LANE_CHANGE_DESIRE_MIN));
        self.lc_rest = if lc_now {
            LANE_CHANGE_REST_S
        } else {
            (self.lc_rest - DT).max(0.)
        };
        if lc_now || self.lc_rest > 0. {
            fails |= Block::LaneChange as u32;
        }
        self.driver_rest = if sample.steering_pressed {
            DRIVER_REST_S
        } else {
            (self.driver_rest - DT).max(0.)
        };
        if sample.steering_pressed || self.driver_rest > 0. {
            fails |= Block::Driver as u32;
        }
        self.bsd_left = if sample.left_blindspot {
            BSD_HOLD_S
        } else {
            (self.bsd_left - DT).max(0.)
        };
        self.bsd_right = if sample.right_blindspot {
            BSD_HOLD_S
        } else {
            (self.bsd_right - DT).max(0.)
        };

        let lane = if v.is_finite() && kappa.is_finite() {
            valid_lane(sample.lane, v)
        } else {
            None
        };
        let new_frame = self.frame != Some(sample.frame_id);
        if new_frame {
            self.path.gap = self
                .frame
                .is_some_and(|previous| sample.frame_id != previous.wrapping_add(1));
            if self.path.gap {
                self.prob_count = 0;
                self.offset_count = 0;
                self.offset_weak_count = 0;
                self.std_count = 0;
                self.merge_count = 0;
                self.merge_clear = 0;
                self.anchor.forget();
            }
            self.frame = Some(sample.frame_id);
        }
        self.last_car_age += DT;
        if self.last_car_age > CAR_OFFSET_MEMORY_S {
            self.last_car = None;
        }
        self.anchor.age += DT;
        let anchor = match &lane {
            Some(lane) => {
                if new_frame {
                    self.anchor.update_frame(lane);
                }
                let anchor = &self.anchor;
                anchor
                    .side
                    .filter(|_| scale > 0. && anchor.age <= ANCHOR_HOLD_S)
            }
            None => {
                self.anchor.forget();
                None
            }
        };
        let (floor_push, floor_close, sure_close) =
            lane.as_ref().map_or((0., [0.; 2], [false; 2]), |lane| {
                self.anchor.floor(lane, v, kappa)
            });
        // Use actual lines, never the anchor's synthetic opposite line.
        let guard_lane = lane;
        // With an anchor the weak line is replaced by the anchor line moved
        // across by the remembered width. Its probability is 0 so the side
        // test never takes a radar track on that side for a road edge.
        let synthetic: Vec<f64>;
        let lane = match (lane, anchor) {
            (Some(lane), Some(side)) => {
                let width = 2. * self.anchor.half_width();
                Some(if side == 0 {
                    synthetic = lane.left_y.iter().map(|y| y + width).collect();
                    Lane {
                        right_x: lane.left_x,
                        right_y: &synthetic,
                        right_prob: 0.,
                        right_std: lane.left_std,
                        ..lane
                    }
                } else {
                    synthetic = lane.right_y.iter().map(|y| y - width).collect();
                    Lane {
                        left_x: lane.right_x,
                        left_y: &synthetic,
                        left_prob: 0.,
                        left_std: lane.right_std,
                        ..lane
                    }
                })
            }
            (lane, _) => lane,
        };
        let mut offsets = None;
        let mut weight = 0.;
        if let Some(lane) = &lane {
            // An anchored lane is as sure as its one real line.
            let (prob, std) = match anchor {
                Some(0) => (lane.left_prob, lane.left_std),
                Some(_) => (lane.right_prob, lane.right_std),
                None => (
                    lane.left_prob.min(lane.right_prob),
                    lane.left_std.max(lane.right_std),
                ),
            };
            let curvature_max = if prob >= CONFIDENT_PROB && std <= STD_RAMP.0 && anchor.is_none() {
                CURVATURE_MAX_CONFIDENT
            } else {
                CURVATURE_MAX
            };
            if kappa.abs() > curvature_max {
                fails |= Block::Curvature as u32;
            }
            self.update_probability(prob, new_frame);
            if !self.prob {
                fails |= Block::Prob as u32;
            }
            if new_frame {
                self.merge_geometry_valid = self.update_merge(lane, v).is_some();
            }
            if !self.merge_geometry_valid {
                fails |= Block::Input as u32;
            }
            if self.merge {
                fails |= Block::Merge as u32;
            }
            let confident = self.offset_confident && anchor.is_none();
            offsets = Self::offsets(lane, v, kappa, confident, &mut fails);
            if let Some((car, _, _)) = offsets {
                if self
                    .last_car
                    .is_some_and(|before| (car - before).abs() > LANE_JUMP)
                {
                    self.hold = LANE_JUMP_HOLD_S;
                }
                self.last_car = Some(car);
                self.last_car_age = 0.;
            }
            if std >= 0.65 {
                self.noisy = true;
                self.std_count = 0;
            } else if new_frame && self.noisy {
                self.std_count = consecutive(self.std_count, std <= 0.50);
                self.noisy = self.std_count < ACQUIRE_FRAMES;
            }
            if self.noisy {
                fails |= Block::Std as u32;
            }
            weight = clip((STD_RAMP.1 - std) / (STD_RAMP.1 - STD_RAMP.0), 0., 1.)
                * clip((prob - 0.45) / 0.05, 0., 1.)
                * offsets.map_or(0., |(_, _, margin)| margin);
        } else {
            fails |= Block::Input as u32;
            self.prob = false;
            self.prob_count = 0;
            self.std_count = 0;
            self.merge_count = 0;
            self.merge_clear = 0;
        }
        if self.hold > 0. {
            fails |= Block::Jump as u32;
        }
        self.hold = (self.hold - DT).max(0.);
        if fails & (Block::Input as u32 | Block::Jump as u32 | Block::Merge as u32) != 0 {
            self.offset_confident = false;
            self.offset_count = 0;
        }
        if v.is_nan() || v < MIN_SPEED {
            fails |= Block::Speed as u32;
        }
        // Scales what is added, not the target, so the output fades to
        // nothing at `MIN_SPEED` however far the smoothed target lags.
        let speed_ramp = if v.is_finite() {
            clip((v - MIN_SPEED) / (FULL_SPEED - MIN_SPEED), 0., 1.)
        } else {
            0.
        };

        let sides = sides(lane.as_ref(), sample.bounds.as_ref());
        let [left_side, right_side] = sides
            .as_ref()
            .map_or([None, None], |[l, r]| [Some(l), Some(r)]);
        let (left, left_reasons) = side_limit(sample.leads_left, self.bsd_left > 0., left_side, v);
        let (right, right_reasons) =
            side_limit(sample.leads_right, self.bsd_right > 0., right_side, v);
        // The floor keeps to the side limits whatever the anchor allows.
        let (floor_lo, floor_hi) = (-left, right);
        // An anchor corrects only back toward its own line.
        let (left, right) = match anchor {
            Some(0) => (left, 0.),
            Some(_) => (0., right),
            None => (left, right),
        };
        let (lo, hi) = (-left, right);
        let speed_squared = if v.is_finite() {
            v.max(MIN_SPEED).powi(2)
        } else {
            MIN_SPEED.powi(2)
        };

        self.block = fails;
        let permit_output = fails == 0 && weight > 0.;
        // The floor guards a curve (ramping in as the car-offset curve term)
        // and never one sharper than the centring trusts at all.
        let road_accel = kappa * speed_squared;
        let floor_accel = {
            let cap = accel_cap(scale, road_accel);
            let ramp =
                (road_accel.abs() - CAR_CURVE_RAMP.0) / (CAR_CURVE_RAMP.1 - CAR_CURVE_RAMP.0);
            clip(
                FLOOR_GAIN * scale * floor_push * clip(ramp, 0., 1.),
                -cap,
                cap,
            )
        };
        let floor_gate = Block::Off as u32
            | Block::Speed as u32
            | Block::LaneChange as u32
            | Block::Driver as u32
            | Block::Input as u32
            | Block::Jump as u32;
        let floor_curvature = if self.floor_on {
            FLOOR_CURVATURE_HOLD
        } else {
            CURVATURE_MAX_CONFIDENT
        };
        let floor_ok = fails & floor_gate == 0 && kappa.abs() <= floor_curvature;
        // An anchor pulls toward its line; a floor pushing off that line wins.
        let floor_against_anchor = matches!(anchor, Some(0) if floor_accel > 0.)
            || matches!(anchor, Some(1) if floor_accel < 0.);
        // The floor acts where the centre may not (or an anchor would hold it
        // off) while a line is too close, and until its correction has fallen back.
        let floor_on = floor_ok
            && (!permit_output || floor_against_anchor || (anchor.is_some() && self.floor_on))
            && (floor_accel != 0. || (self.floor_on && self.accel.abs() > FLOOR_END));
        let centre_on = permit_output && !floor_on;
        let (lo, hi) = if floor_on {
            (floor_lo, floor_hi)
        } else {
            (lo, hi)
        };
        self.curvature_limits = (lo / speed_squared, hi / speed_squared);
        // The anchor's hold fades what it asks for, not whether it may act,
        // so the smoothed correction follows the fade down without a step.
        let weight = if anchor.is_some() {
            weight * self.anchor.fade()
        } else {
            weight
        };
        match offsets {
            Some((car, path, _)) if centre_on => {
                let i_max = INTEGRAL_MAX * scale;
                self.integral = clip(
                    clip(
                        self.integral + INTEGRAL_GAIN * scale * car * DT * weight,
                        -i_max,
                        i_max,
                    ),
                    lo,
                    hi,
                );
                let road_accel = kappa * speed_squared;
                // An anchor keeps the straight-road cap and no curve term.
                let cap = accel_cap(scale, if anchor.is_some() { 0. } else { road_accel });
                let accel_per_m = 2. * (v / lookahead(v)).min(0.5).powi(2);
                // Only where the path agrees the car sits off the centre.
                let car_curve = if car * path > 0. && anchor.is_none() {
                    let ramp = (road_accel.abs() - CAR_CURVE_RAMP.0)
                        / (CAR_CURVE_RAMP.1 - CAR_CURVE_RAMP.0);
                    CAR_CURVE_GAIN
                        * scale
                        * clip(ramp, 0., 1.)
                        * clip(car, -CAR_CURVE_OFFSET_MAX, CAR_CURVE_OFFSET_MAX)
                } else {
                    0.
                };
                let per_m = scale * accel_per_m;
                let path_term = limit_outward(per_m * path, kappa, road_accel, car, per_m);
                let wanted = clip(path_term + car_curve + self.integral, -cap, cap) * weight;
                // The floor fills in what the centre's confidence leaves out,
                // and the centre never moves the car toward a line too close.
                let fill = if floor_ok {
                    floor_accel * (1. - weight)
                } else {
                    0.
                };
                let wanted = if fill > 0. {
                    wanted.max(fill)
                } else if fill < 0. {
                    wanted.min(fill)
                } else {
                    wanted
                };
                let wanted = if floor_close[0] > 0. {
                    wanted.max(0.)
                } else if floor_close[1] > 0. {
                    wanted.min(0.)
                } else {
                    wanted
                };
                self.car_held += (car - self.car_held) * DT / STRAIGHT_OFFSET_TAU_S;
                if wanted < lo || self.accel < lo {
                    self.block |= left_reasons;
                }
                if wanted > hi || self.accel > hi {
                    self.block |= right_reasons;
                }
                let target = clip(wanted, lo, hi);
                self.blend = (self.blend + DT / RAMP_IN_S).min(1.);
                let step = ACCEL_RATE_MAX * scale * DT;
                self.accel += clip((target - self.accel) * DT / ACCEL_TAU_S, -step, step);
            }
            _ if floor_on => {
                if !self.floor_on {
                    // Start from what was applied (a centre ramping in, or
                    // nothing), never from a pull toward the line it guards.
                    let applied = if self.centre_on || self.release_on {
                        self.accel * self.blend
                    } else {
                        0.
                    };
                    self.accel = if applied * floor_accel < 0. {
                        0.
                    } else {
                        applied
                    };
                }
                if floor_accel < lo || self.accel < lo {
                    self.block |= left_reasons;
                }
                if floor_accel > hi || self.accel > hi {
                    self.block |= right_reasons;
                }
                let target = clip(floor_accel, lo, hi);
                // A floor is a limit, not a centre: no ramp-in, a quick release.
                self.blend = 1.;
                let tau = if target * self.accel <= 0. || target.abs() < self.accel.abs() {
                    FLOOR_RELEASE_TAU_S
                } else {
                    ACCEL_TAU_S
                };
                let step = ACCEL_RATE_MAX * scale * DT;
                self.accel += clip((target - self.accel) * DT / tau, -step, step);
                self.integral *= (-DT / INTEGRAL_LEAK_S).exp();
                self.car_held *= (-DT / STRAIGHT_OFFSET_TAU_S).exp();
            }
            _ => {
                if fails & (URGENT_BLOCKS | Block::Off as u32) != 0 {
                    self.blend = 0.;
                    self.accel = 0.;
                    self.car_held = 0.;
                } else {
                    self.accel *= (-DT / ACCEL_TAU_S).exp();
                    self.car_held *= (-DT / STRAIGHT_OFFSET_TAU_S).exp();
                }
                self.integral = if scale > 0. {
                    self.integral * (-DT / INTEGRAL_LEAK_S).exp()
                } else {
                    0.
                };
            }
        }
        self.anchor_side = match anchor {
            _ if floor_on => 0,
            Some(0) => -1,
            Some(_) => 1,
            None => 0,
        };
        if floor_on {
            self.block |= Block::Floor as u32;
        } else if anchor.is_some() {
            self.block |= Block::Anchor as u32;
        }
        // A lane the centre trusts less without any block (weight 0) lets
        // the correction it was giving decay as it does, instead of stepping
        // it out and back in. Only a correction still being given: never one
        // a block, the floor or a close line already stopped, and never
        // toward a sure line that is too close.
        let was_outputting = self.centre_on || self.release_on;
        let release_on = was_outputting
            && !centre_on
            && !floor_on
            && fails == 0
            && !(sure_close[0] && self.accel < 0.)
            && !(sure_close[1] && self.accel > 0.);
        if release_on {
            if self.accel < lo {
                self.block |= left_reasons;
            }
            if self.accel > hi {
                self.block |= right_reasons;
            }
        }
        self.urgent = !floor_on && self.block & URGENT_BLOCKS != 0;
        self.floor_on = floor_on;
        self.centre_on = centre_on;
        self.release_on = release_on;
        self.integral = clip(self.integral, lo, hi);
        self.accel = clip(self.accel, lo, hi);
        self.accel_out = if centre_on || floor_on || release_on {
            self.blend * self.accel * speed_ramp
        } else {
            0.
        };
        let held = self.car_held.abs();
        let opening = clip(
            (held - STRAIGHT_OFFSET_RAMP.0) / (STRAIGHT_OFFSET_RAMP.1 - STRAIGHT_OFFSET_RAMP.0),
            0.,
            1.,
        );
        // Never toward a side the traffic or BSD forbids.
        self.straight_boost =
            if !centre_on || (self.car_held < 0. && lo == 0.) || (self.car_held > 0. && hi == 0.) {
                0.
            } else {
                opening * self.car_held.signum() * weight * speed_ramp
            };
        self.path.update(
            sample,
            sides.as_ref(),
            self.block,
            new_frame,
            scale == 0. || lc_now || sample.steering_pressed,
            self.bsd_left > 0. || self.bsd_right > 0.,
            centre_on,
        );
        // A single-line anchor also sets a zero curvature limit. Preserve
        // physical vetoes separately so only an anchor-only handoff can fade.
        self.path.urgent[0] |= left_reasons != 0;
        self.path.urgent[1] |= right_reasons != 0;
        self.ordinary = None;
        if fails & Block::Input as u32 != 0
            || (new_frame
                && guard_lane
                    .as_ref()
                    .and_then(|l| {
                        self.guard
                            .observe(l, self.anchor.half_width(), sample, self.accel_out)
                    })
                    .is_none())
        {
            self.guard = BoundaryGuard {
                input_hold: LANE_JUMP_HOLD_S,
                ..Default::default()
            };
        }
        let guard = self.guard.step(
            fails & floor_gate == 0 && kappa.abs() <= CURVATURE_MAX_CONFIDENT,
            speed_ramp,
        );
        if guard != 0. {
            self.ordinary = Some(OrdinaryRequest {
                accel: self.accel_out,
                limits: self.curvature_limits,
                urgent: self.urgent,
            });
            self.block |= Block::Guard as u32;
            self.urgent = false;
            self.accel_out = guarded_accel(self.accel_out, guard);
            let request = self.accel_out / speed_squared;
            self.curvature_limits.0 = self.curvature_limits.0.min(request);
            self.curvature_limits.1 = self.curvature_limits.1.max(request);
        }
        self.accel_out / speed_squared
    }
}

#[cfg(test)]
mod tests {
    use super::{Centering, Lane, Sample, ACCEL_MAX, CURVE_CAP_GAIN};

    const XS: [f64; 33] = {
        let mut xs = [0.; 33];
        let mut i = 0;
        while i < 33 {
            // modelV2's x grid is quadratic in index up to ~192 m.
            xs[i] = 192. * (i as f64 / 32.) * (i as f64 / 32.);
            i += 1;
        }
        xs
    };

    /// A straight lane 3.5 m wide whose centre is `centre` m left of the car,
    /// with the model's path `path` m left of the car everywhere.
    fn straight(centre: f64, path: f64) -> ([f64; 33], [f64; 33], [f64; 33]) {
        (
            XS.map(|_| centre - 1.75),
            XS.map(|_| centre + 1.75),
            XS.map(|_| path),
        )
    }

    fn base<'a>(speed: f64, left: &'a [f64], right: &'a [f64], path: &'a [f64]) -> Sample<'a> {
        Sample {
            strength: 1.,
            speed,
            model_curvature: 0.,
            bounds: None,
            lane: Some(Lane {
                left_x: &XS,
                left_y: left,
                right_x: &XS,
                right_y: right,
                path_x: &XS,
                path_y: path,
                left_prob: 0.9,
                right_prob: 0.9,
                left_std: 0.,
                right_std: 0.,
            }),
            frame_id: 0,
            desire: 0,
            lane_change: false,
            desire_state: &[],
            left_blinker: false,
            right_blinker: false,
            steering_pressed: false,
            left_blindspot: false,
            right_blindspot: false,
            atc_type: "",
            leads_left: &[],
            leads_right: &[],
            radar_valid: true,
        }
    }

    fn sample<'a>(speed: f64, lines: &'a ([f64; 33], [f64; 33], [f64; 33])) -> Sample<'a> {
        base(speed, &lines.0, &lines.1, &lines.2)
    }

    // Exercise the same two command histories and final limiter as Controls.
    use super::{Block, Bounds, SideLead};
    use crate::controller::{CenteringHistory, PathTargetInput};
    fn clear<'a>(lines: &'a ([f64; 33], [f64; 33], [f64; 33])) -> Sample<'a> {
        let mut s = with_probs(sample(27., lines), 1., 1.);
        s.bounds = Some(Bounds {
            left_edge_x: &XS,
            left_edge_y: &[-6.; 33],
            right_edge_x: &XS,
            right_edge_y: &[6.; 33],
            left_edge_std: 0.,
            right_edge_std: 0.,
            left_outer_x: &[],
            left_outer_y: &[],
            right_outer_x: &[],
            right_outer_y: &[],
            left_outer_prob: 0.,
            right_outer_prob: 0.,
        });
        s
    }

    #[derive(Default)]
    struct Rig {
        c: Centering,
        history: CenteringHistory,
        command: f64,
        model: f64,
        frame: u32,
    }
    impl Rig {
        fn tick(&mut self, s: Sample<'_>, measured: f64) -> f64 {
            self.gated_tick(s, measured, None)
        }
        fn gated_tick(&mut self, mut s: Sample<'_>, measured: f64, gate: Option<&[f64; 5]>) -> f64 {
            s.frame_id = self.frame / 5;
            self.frame += 1;
            let raw = self.c.update(&s);
            if let Some(&[_, left, right, ul, ur]) = gate {
                self.c.path.weights[0] *= left;
                self.c.path.weights[1] *= right;
                self.c.path.urgent = [ul != 0., ur != 0.];
            }
            let before = self.command;
            self.command = self
                .history
                .select_path_target(
                    &self.c,
                    PathTargetInput {
                        model: self.model,
                        previous: before,
                        measured,
                        speed: s.speed,
                        roll: 0.,
                        raw,
                        strength: s.strength,
                        laneless: true,
                    },
                )
                .unwrap()
                .0;
            assert!((self.command - before).abs() * s.speed.powi(2) <= 0.050001);
            (self.command - self.model) * s.speed.powi(2)
        }
        fn warm(s: Sample<'_>) -> Self {
            let mut r = Self::default();
            for _ in 0..1600 {
                r.tick(s, 0.);
            }
            assert!(r.command * s.speed.powi(2) > 0.08);
            r
        }
    }
    #[test]
    fn straight_path_target_reaches_action() {
        let a = straight(0.2, 0.);
        let b = straight(0.2, 0.08);
        let ra = Rig::warm(clear(&a));
        let rb = Rig::warm(clear(&b));
        assert!(ra.command > rb.command + 0.03 / 729.);
        assert!(ra.command > ra.history.base);
        assert!((ra.history.base - rb.history.base).abs() < 1e-10);
    }
    #[test]
    fn straight_selects_one_target() {
        for sign in [-1., 1.] {
            let lines = straight(sign * 0.22, -sign * 0.02);
            for strength in [0., 0.5, 1., 1.4, 2.] {
                let s = Sample {
                    strength,
                    ..clear(&lines)
                };
                let mut r = Rig::default();
                for _ in 0..2000 {
                    r.tick(s, 0.001);
                }
                let cap = 0.15 * strength.min(1.);
                assert!((r.command * 729. - sign * cap).abs() < 1e-6);
                assert!((r.history.shift - sign * 0.16875 * strength.min(1.)).abs() < 1e-6);
                // Even a one-tick jump into a curve can only withdraw the
                // old shift. The independent base keeps its own rate limit.
                for _ in 0..15 {
                    let base = r.history.base;
                    let before = r.command;
                    r.tick(s, 0.0017);
                    assert_eq!(r.history.shift, 0.);
                    assert!((r.command - before).abs() * 729. <= 0.010001);
                    assert!((r.history.base - base).abs() * 729. <= 0.008001);
                }
                assert_eq!(r.command, r.history.base);
                r.tick(
                    Sample {
                        speed: super::MIN_SPEED,
                        ..s
                    },
                    0.,
                );
                assert_eq!(r.history.shift, 0.);
            }
        }
    }
    #[test]
    fn straight_quality_rest_and_frame_gap() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        let mut r = Rig::warm(s);
        let h = r.c.path.h;
        for _ in 0..10 {
            r.c.update(&Sample { frame_id: 319, ..s });
        }
        assert_eq!(h, r.c.path.h);
        r.tick(with_probs(s, 0.81, 0.81), 0.);
        assert!(r.c.path.h < h && r.c.path.h > 0.94 * h);
        for bad in [
            Sample {
                radar_valid: false,
                ..s
            },
            Sample { lane: None, ..s },
            Sample {
                lane: Some(Lane {
                    path_y: &[f64::NAN; 33],
                    ..s.lane.unwrap()
                }),
                ..s
            },
            Sample {
                lane: Some(Lane {
                    path_x: &XS[..3],
                    path_y: &a.2[..3],
                    ..s.lane.unwrap()
                }),
                ..s
            },
        ] {
            let mut r = Rig::warm(s);
            r.tick(bad, 0.);
            assert_eq!(r.history.shift, 0.);
        }
        for (bad, rest) in [
            (
                Sample {
                    steering_pressed: true,
                    ..s
                },
                50,
            ),
            (
                Sample {
                    lane_change: true,
                    ..s
                },
                100,
            ),
        ] {
            let mut r = Rig::warm(s);
            r.tick(bad, 0.);
            for _ in 1..rest {
                r.tick(s, 0.);
                assert_eq!(r.c.path.h, 0.);
            }
            for _ in 0..6 {
                r.tick(s, 0.);
            }
            assert!(r.c.path.h > 0.);
        }
        let b = straight(-0.2, 0.);
        for _ in 0..1600 {
            r.tick(clear(&b), 0.);
        }
        assert!(r.c.path.h < 0. && r.c.path.z < 0. && r.command < 0.);
    }
    #[test]
    fn straight_veto_and_current_speed_jerk() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        let lead = SideLead {
            status: true,
            radar: true,
            d_rel: 8.,
            y_rel: 3.,
            v_lead: 25.,
            v_lat: 0.,
        };
        let left = [lead];
        let right = [SideLead { y_rel: -3., ..lead }];
        for bad in [
            Sample {
                leads_left: &left,
                ..s
            },
            Sample {
                leads_right: &right,
                ..s
            },
            Sample {
                right_blindspot: true,
                ..s
            },
            Sample { strength: 0., ..s },
            Sample {
                bounds: Some(Bounds {
                    right_edge_y: &[1.7; 33],
                    ..s.bounds.unwrap()
                }),
                ..s
            },
        ] {
            let mut r = Rig::warm(s);
            let mut last = r.command;
            for i in 0..7 {
                r.tick(
                    Sample {
                        speed: 27. + 0.01 * i as f64,
                        ..bad
                    },
                    0.,
                );
                assert_eq!(r.history.shift, 0.);
                assert!(r.command >= 0. && r.command <= last + 1e-12);
                last = r.command;
            }
            assert!((last - r.history.base).abs() < 1e-12);
        }
    }
    #[test]
    fn straight_curve_entry_no_double_count() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        let mut r = Rig::warm(s);
        for i in 0..=100 {
            let k = 0.0008 + i as f64 * 0.00001;
            let total = r.tick(s, k);
            assert!(total <= (r.history.base * 729.).max(0.15) + 1e-6);
            if k >= 0.0017 {
                assert_eq!(r.command, r.history.base);
            }
        }
    }
    #[test]
    fn straight_side_track_20m_continuous_for_far_lane() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        let mut r = Rig::warm(s);
        for i in 0..=20 {
            let lead = SideLead {
                status: true,
                radar: true,
                d_rel: 20.5 - 0.05 * i as f64,
                y_rel: -5.5,
                v_lead: 25.,
                v_lat: 0.,
            };
            let before = r.command;
            r.tick(
                Sample {
                    leads_right: &[lead],
                    ..s
                },
                0.,
            );
            assert!(r.c.path.weights[1] >= 0.9927);
            assert!((r.command - before).abs() * 729. < 0.00151);
        }
    }
    #[test]
    fn straight_disengage_and_driver_override_clears_hz() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        for bad in [
            Sample { strength: 0., ..s },
            Sample {
                steering_pressed: true,
                ..s
            },
            Sample {
                left_blinker: true,
                ..s
            },
            Sample {
                lane_change: true,
                ..s
            },
        ] {
            let mut r = Rig::warm(s);
            r.tick(bad, 0.);
            assert_eq!((r.c.path.h, r.c.path.z), (0., 0.));
            r.tick(s, 0.);
            assert_eq!(r.history.shift, 0.);
            r.history.seed(0.002);
            assert_eq!(r.history.base, 0.002);
            assert_eq!(r.history.correction, 0.);
        }
    }
    #[test]
    fn straight_rejoins_after_reversal_across_curve_boundary() {
        for strength in [1., 1.4, 2.] {
            // Enter just after crossing zero and again after settling.
            for (sign, entry) in [(-1., 16), (1., 16), (-1., 30), (1., 30)] {
                let a = straight(sign * 0.22, 0.);
                let b = straight(-sign * 0.22, 0.);
                let mut r = Rig::default();
                for _ in 0..1600 {
                    r.tick(
                        Sample {
                            strength,
                            ..clear(&a)
                        },
                        0.,
                    );
                }
                // Seed an opposing filtered demand while the previous path
                // still has authority. Keep both command histories intact.
                r.c.accel = -sign * 0.1;
                let s = Sample {
                    strength,
                    ..clear(&b)
                };
                let mut crossed = false;
                for i in 0..60 {
                    let prior = sign * r.command * 729.;
                    let measured = if i < entry { 0.0016 } else { 0.0018 };
                    let total = sign * r.tick(s, measured);
                    assert!((total - prior).abs() <= 0.010001);
                    if prior > 1e-10 && total.abs() < 1e-10 {
                        assert!(sign * r.history.base * 729. < -0.01);
                        crossed = true;
                    } else if crossed && prior <= 0. {
                        assert!(total < 0., "stuck after reversal at {strength}, tick {i}");
                    }
                }
                assert!(crossed);
                assert_eq!(r.command, r.history.base);
            }
        }
    }

    #[test]
    fn straight_rejoin_waits_for_clearance_then_limits_the_base_floor() {
        let lines = straight(0.25, 0.);
        let s = clear(&lines);
        let mut r = Rig::warm(s);
        // Let the rising shadow overtake the withdrawing command while
        // the right-hand clearance is zero.
        let blocked = [1., 1., 0., 0., 0.];
        for _ in 0..20 {
            r.gated_tick(s, 0.0016, Some(&blocked));
        }
        assert_eq!(r.history.shift, 0.);
        let before = r.command * 729.;
        assert!(
            r.history.base * 729. > before + 0.01,
            "base {}, prior {before}",
            r.history.base * 729.
        );
        let next = r.tick(s, 0.0016);
        assert!(r.history.shift > 0.);
        assert!(next > before && next <= before + 0.010001);
    }

    #[test]
    fn straight_small_path_request_does_not_bypass_base_cap_drop() {
        for sign in [-1., 1.] {
            let lines = straight(sign * 0.10, 0.);
            let s = Sample {
                strength: 2.,
                ..clear(&lines)
            };
            let mut r = Rig::default();
            for _ in 0..1600 {
                r.tick(s, 0.00103);
            }
            // A small aligned request leaves the base in charge on both
            // sides of 0.001, even though its straight cap drops by >0.01.
            for _ in 0..101 {
                r.c.path.z = sign * 0.003;
                r.tick(s, 0.00103);
            }
            assert_eq!(r.command, r.history.base);
            let before = sign * r.command * 729.;
            let now = sign * r.tick(s, 0.000997);
            assert!(sign * r.history.shift > 0.);
            assert!(before - sign * r.history.base * 729. > 0.01);
            assert!((before - now - 0.010).abs() < 1e-9);
        }
    }

    #[test]
    fn straight_fast_curve_entry_withdraws_without_a_step() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        let mut r = Rig::warm(s);
        for i in 0..=25 {
            let measured = 0.0009 + 0.00009 * f64::from(i.min(10));
            let before = r.command * 729.;
            let total = r.tick(s, measured);
            let base = r.history.base * 729.;
            if measured >= 0.0017 {
                assert_eq!(r.history.shift, 0.);
            }
            if r.history.shift != 0. {
                assert!(total <= base.max(r.history.shift * 2. / 2.25) + 1e-6);
            }
            assert!(
                (total - before).abs() <= 0.010001,
                "tick {i}: {before} -> {total}"
            );
        }
        assert_eq!(r.command, r.history.base);
    }

    #[test]
    fn straight_anchor_handoff_preserves_traffic_veto() {
        for sign in [-1., 1.] {
            let lines = straight(sign * 0.2, 0.);
            let s = clear(&lines);
            let weak = if sign > 0. {
                with_stds(s, 0., 0.7)
            } else {
                with_stds(s, 0.7, 0.)
            };
            let mut r = Rig::default();
            for _ in 0..1600 {
                r.tick(s, 0.);
            }
            assert!(sign * r.command * 729. > 0.14);
            for _ in 0..11 {
                let before = r.command * 729.;
                let now = r.tick(weak, 0.);
                assert_eq!(r.history.shift, 0.);
                assert!((before - now).abs() <= 0.010001);
            }
            assert_eq!(r.c.anchor_side, -sign as i8);
            assert_eq!(r.c.block, Block::Anchor as u32 | Block::Std as u32);
            let (lo, hi) = r.c.curvature_limits;
            assert_eq!(if sign > 0. { hi } else { lo }, 0.);
            assert!(sign * r.command * 729. > 0.02);
            let stop = Sample {
                left_blindspot: sign < 0.,
                right_blindspot: sign > 0.,
                ..weak
            };
            assert!(r.tick(stop, 0.).abs() < 1e-9);
        }
    }

    #[test]
    fn straight_non_urgent_block_smooth_withdraw() {
        let a = straight(0.2, 0.);
        let s = clear(&a);
        for block in [Block::Std, Block::Prob, Block::Anchor, Block::Floor] {
            let mut r = Rig::warm(s);
            r.c.block = block as u32;
            let next = r
                .history
                .select_path_target(
                    &r.c,
                    PathTargetInput {
                        model: 0.,
                        previous: r.command,
                        measured: 0.,
                        speed: 27.,
                        roll: 0.,
                        raw: 0.,
                        strength: 1.,
                        laneless: true,
                    },
                )
                .unwrap()
                .0;
            let drop = (r.command - next) * 729.;
            assert!(drop > 0. && drop <= 0.010001);
        }
        let mut r = Rig::warm(s);
        let spread = XS.map(|x| 1.95 + 0.3 * (x / 20.).min(1.));
        let bad = Sample {
            lane: Some(Lane {
                right_y: &spread,
                ..s.lane.unwrap()
            }),
            ..s
        };
        let prior = r.command * 729.;
        let next = r.tick(bad, 0.);
        assert!(r.c.path.range >= 0.25 && r.history.shift == 0.);
        assert!((prior - next).abs() <= 0.010001);
        let mut r = Rig::warm(s);
        let before = r.command * 729.;
        assert!(
            before
                - r.tick(
                    Sample {
                        steering_pressed: true,
                        ..s
                    },
                    0.
                )
                > 0.025
        );
    }
    fn closed_loop(
        strength: f64,
        bias: f64,
        v: f64,
        lag: f64,
        sign: f64,
        gates: Option<&[[f64; 5]]>,
    ) -> (f64, f64, f64, f64) {
        use openpilot_control_policy::{drive, math::smooth};
        let mut r = Rig::default();
        let (mut y, mut yaw, mut accel) = (sign * 0.17459, 0., 0.);
        let l = 1.5 * v;
        let mut trace = vec![0.; gates.map_or(3000, |g| g.len())];
        let mut overshoot = 0f64;
        let mut lines = straight(0., 0.);
        let mut action = 0.;
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        let mut last_out = 0;
        for n in 0..trace.len() {
            if n % 5 == 0 {
                let noise = sign * 0.035 * (0.37 * n as f64).sin();
                let center = XS.map(|x| -y - yaw * x + noise);
                lines = (
                    center.map(|c| c - 1.75),
                    center.map(|c| c + 1.75),
                    XS.map(|x| {
                        let t = (x / l).min(1.);
                        (sign * bias - y) * t - yaw * x * (1. - t)
                    }),
                );
                action = 2. * (sign * bias - y - yaw * l) / (l * l);
            }
            r.model = drive::clip_curvature(v, r.model, smooth(action, r.model, 0.05), 0.)
                .unwrap()
                .0;
            let gate = gates.map(|g| &g[n]);
            // Recreate recorded Q using the inverse of smoothstep on p.
            let p = gate.map_or(1., |g| {
                0.8 + 0.15 * (0.5 - ((1. - 2. * g[0]).asin() / 3.).sin())
            });
            r.gated_tick(
                Sample {
                    strength,
                    speed: v,
                    model_curvature: action,
                    ..with_probs(clear(&lines), p, p)
                },
                accel / (v * v),
                gate,
            );
            accel += 0.01 / lag * (r.command * v * v - accel);
            yaw += 0.01 * accel / v;
            y += 0.01 * v * yaw;
            trace[n] = y.abs();
            overshoot = overshoot.max(-sign * y);
            if n + 1000 >= trace.len() {
                lo = lo.min(y);
                hi = hi.max(y);
            }
            if n >= 199 && trace[n - 199..=n].iter().sum::<f64>() > 20. {
                last_out = n + 1;
            }
        }

        (
            hi - lo,
            overshoot,
            last_out as f64 * 0.01,
            trace.iter().sum::<f64>() / trace.len() as f64,
        )
    }
    #[test]
    fn straight_logged_gate_closed_loop() {
        let mut peaks = [0f64; 3];
        let mut runs = 0;
        for strength in [1., 1.4, 2.] {
            for bias in [0., 0.15, 0.18, 0.1959, 0.24] {
                for v in [95.5 / 3.6, 100. / 3.6, 120. / 3.6] {
                    for lag in [0.35, 0.45] {
                        for sign in [-1., 1.] {
                            let (width, over, entry, _) =
                                closed_loop(strength, bias, v, lag, sign, None);
                            peaks[0] = peaks[0].max(width);
                            peaks[1] = peaks[1].max(over);
                            if bias == 0.24 {
                                peaks[2] = peaks[2].max(entry);
                            }
                            runs += 1;
                        }
                    }
                }
            }
        }
        eprintln!("closed loop {runs} width/overshoot/entry {peaks:?}");
        assert_eq!(runs, 180);
        assert!(peaks[0] < 0.025 && peaks[1] <= 0.02 && peaks[2] <= 7.);
        // Private route stays outside the repository. One row per control tick
        // with Q, left/right clearance and left/right urgent flags from replay.
        if let Some(path) = std::env::var_os("CENTERING_LOGGED_GATES") {
            let rows: Vec<[f64; 5]> = std::fs::read_to_string(path)
                .unwrap()
                .lines()
                .map(|line| {
                    line.split(',')
                        .map(|x| x.parse().unwrap())
                        .collect::<Vec<_>>()
                        .try_into()
                        .unwrap()
                })
                .collect();
            assert!(
                rows.len() > 1000
                    && rows.iter().any(|g| g[1] == 0.)
                    && rows.iter().any(|g| g[1] > 0.)
            );
            for lag in [0.35, 0.45] {
                let (_, _, _, mean) = closed_loop(1., 0.1959, 95.5 / 3.6, lag, 1., Some(&rows));
                eprintln!("logged gates {} lag {lag} mean |y| {mean} m", rows.len());
            }
        }
    }
    fn with_probs(mut s: Sample<'_>, left: f64, right: f64) -> Sample<'_> {
        let lane = s.lane.as_mut().unwrap();
        lane.left_prob = left;
        lane.right_prob = right;
        s
    }

    fn settle(centering: &mut Centering, sample: &Sample<'_>, steps: usize) -> f64 {
        let first = centering
            .frame
            .map_or(sample.frame_id, |id| id.wrapping_add(1));
        (0..steps)
            .map(|tick| {
                centering.update(&Sample {
                    frame_id: first.wrapping_add((tick / 5) as u32),
                    ..*sample
                })
            })
            .last()
            .unwrap_or(0.)
    }

    #[test]
    fn steers_toward_the_centre_when_the_model_holds_left_of_it() {
        // Drive 00000ccb without a lead: centre 0.19 m right of the car and of
        // the path. Curvature + is left, so the correction is negative.
        let lines = straight(-0.19, 0.);
        let mut c = Centering::default();
        let curvature = settle(&mut c, &sample(70. / 3.6, &lines), 150);
        assert!(curvature < 0., "{curvature}");
        // 2 s lookahead at 70 km/h: 2 × 0.19 / 2² ≈ 0.095 m/s², plus a little integral.
        assert!((0.09..0.12).contains(&-c.accel), "{}", c.accel);
    }

    /// A curve of `curvature` (+ the same side as + y): lane centre and car on
    /// it, the model's path `inside` m to the curve's inside all the way.
    fn curve(curvature: f64, inside: f64) -> ([f64; 33], [f64; 33], [f64; 33]) {
        let centre = |x: f64| curvature * x * x / 2.;
        (
            XS.map(|x| centre(x) - 1.75),
            XS.map(|x| centre(x) + 1.75),
            XS.map(|x| centre(x) + inside * curvature.signum() * (x / 10.).min(1.)),
        )
    }

    #[test]
    fn steers_out_of_a_curve_the_model_cuts_and_past_the_straight_cap() {
        // 50 km/h on a 150 m radius (1.29 m/s²), the path 0.5 m inside, as
        // N16's sharpest frames on 00000cdf segment 11.
        let speed = 50. / 3.6;
        for curvature in [1. / 150., -1. / 150.] {
            let lines = curve(curvature, 0.5);
            let s = Sample {
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            let mut c = Centering::default();
            let correction = settle(&mut c, &s, 300);
            // toward the outside: against the curve's own sign
            assert!(correction * curvature < 0., "{curvature}: {correction}");
            let road = curvature.abs() * speed * speed;
            assert!(
                c.accel.abs() > ACCEL_MAX,
                "no more than the straight cap: {}",
                c.accel
            );
            assert!(
                c.accel.abs() <= ACCEL_MAX + CURVE_CAP_GAIN * road + 1e-12,
                "{}",
                c.accel
            );
        }
    }

    #[test]
    fn a_path_that_jitters_from_frame_to_frame_moves_the_correction_slowly() {
        // A curve the model cuts 0.4 m inside, its path 30 m ahead jumping
        // ±0.12 m from one 20 Hz model frame to the next as on PHEV 0000000f
        // seg 14; controls run at 100 Hz, so each frame holds 5 steps.
        let speed = 46. / 3.6;
        let curvature = 1. / 120.;
        let strength = 1.5;
        let mut c = Centering::default();
        let mut seed: u32 = 12345;
        let mut accels = vec![];
        for frame in 0..400 {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let jitter = (f64::from(seed >> 16) / 65535. - 0.5) * 0.24;
            let lines = curve(curvature, 0.4 + jitter);
            let s = Sample {
                frame_id: frame,
                strength,
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            for _ in 0..5 {
                c.update(&s);
                if frame >= 200 {
                    accels.push(c.accel);
                }
            }
        }
        let steps = accels.windows(2).map(|w| (w[1] - w[0]).abs() / super::DT);
        let fastest = steps.fold(0., f64::max);
        assert!(
            fastest <= super::ACCEL_RATE_MAX * strength + 1e-9,
            "{fastest} m/s² per s"
        );
        // and it still pulls outward as hard as the steady path asks, on average
        let mean = accels.iter().sum::<f64>() / accels.len() as f64;
        let mut steady = Centering::default();
        let lines = curve(curvature, 0.4);
        settle(
            &mut steady,
            &Sample {
                strength,
                model_curvature: curvature,
                ..sample(speed, &lines)
            },
            2000,
        );
        assert!(
            (mean - steady.accel).abs() < 0.03,
            "{mean} vs {}",
            steady.accel
        );
    }

    #[test]
    fn a_curve_driven_on_its_centre_gets_next_to_nothing() {
        // Only the lane grid's linear interpolation of the bend at 5 m is
        // left (a few mm), well under a twentieth of the straight cap. Without
        // taking the car's own bend off the 5 m point the integral would lean
        // the car 8 cm into this curve.
        let lines = curve(1. / 150., 0.);
        let s = Sample {
            model_curvature: 1. / 150.,
            ..sample(50. / 3.6, &lines)
        };
        let mut c = Centering::default();
        settle(&mut c, &s, 300);
        assert!(c.accel.abs() < ACCEL_MAX / 20., "{}", c.accel);
    }

    #[test]
    fn far_straight_path_blocks_centring_but_not_the_close_line_guard() {
        // 0.8 m off is accepted in a firm curve, not on a straight road
        let lines = straight(-0.8, 0.);
        let mut c = Centering::default();
        let request = settle(&mut c, &sample(70. / 3.6, &lines), 300);
        assert_eq!(c.ordinary_accel(), 0.);
        assert!(request < 0.);
        assert_eq!(c.accel_out, c.guard_accel());
    }

    #[test]
    fn a_centred_path_and_car_get_nothing() {
        let lines = straight(0., 0.);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
    }

    #[test]
    fn the_correction_never_exceeds_its_lateral_acceleration_cap() {
        let lines = straight(-0.55, 0.);
        let mut c = Centering::default();
        let speed = 50. / 3.6;
        let curvature = settle(&mut c, &sample(speed, &lines), 3000);
        assert!(c.accel.abs() <= ACCEL_MAX + 1e-12, "{}", c.accel);
        assert!((curvature * speed * speed).abs() <= ACCEL_MAX + 1e-12);
    }

    #[test]
    fn ramps_in_over_a_second_and_out_when_conditions_end() {
        let lines = straight(-0.19, 0.);
        let mut c = Centering::default();
        let first = c.update(&sample(70. / 3.6, &lines));
        let full = settle(&mut c, &sample(70. / 3.6, &lines), 100);
        assert!(first.abs() < full.abs() * 0.05, "{first} vs {full}");
        let mut off = sample(70. / 3.6, &lines);
        off.steering_pressed = true;
        assert_eq!(c.update(&off), 0.);
        assert_eq!(c.blend, 0.);
        assert_eq!(settle(&mut c, &off, 30), 0.);
    }

    #[test]
    fn does_nothing_when_switched_off_slow_curved_or_unsure_of_the_lane() {
        let lines = straight(-0.19, 0.);
        let base = sample(70. / 3.6, &lines);
        let wide = straight(-0.19, 0.);
        let wide = ([0.; 33].map(|_| -3.), wide.1, wide.2);
        for (why, s) in [
            (
                "off",
                Sample {
                    strength: 0.,
                    ..sample(70. / 3.6, &lines)
                },
            ),
            ("slow", sample(19.9 / 3.6, &lines)),
            (
                "a curve tighter than 50 m",
                Sample {
                    model_curvature: 0.03,
                    ..sample(50. / 3.6, &lines)
                },
            ),
            (
                "faint line",
                with_probs(sample(70. / 3.6, &lines), 0.3, 0.9),
            ),
            ("lane too wide", sample(70. / 3.6, &wide)),
            (
                "driver steering",
                Sample {
                    steering_pressed: true,
                    ..sample(70. / 3.6, &lines)
                },
            ),
        ] {
            let mut c = Centering::default();
            assert_eq!(settle(&mut c, &s, 300), 0., "{why}");
        }
        let _ = base;
    }

    /// A model that steers by pure pursuit toward its own line 0.19 m left
    /// of the lane centre, looking `model_seconds` ahead, a first-order
    /// steering lag of 0.25 s, 70 km/h. Returns the car's offset from the
    /// centre (+ left) after `seconds` and the largest overshoot to the right.
    fn simulate(strength: f64, model_seconds: f64, seconds: f64) -> (f64, f64) {
        let v = 70. / 3.6;
        let preferred = 0.19;
        let model_lookahead = v * model_seconds;
        let (mut y, mut psi, mut curvature) = (preferred, 0., 0.);
        let mut c = Centering::default();
        let mut overshoot: f64 = 0.;
        for tick in 0..(seconds / super::DT) as usize {
            // The lane and the model's path as the car sees them (car frame).
            let left = XS.map(|x| -y - psi * x - 1.75);
            let right = XS.map(|x| -y - psi * x + 1.75);
            let path = XS.map(|x| {
                let toward = (preferred - y) * (x / model_lookahead).min(1.);
                toward - psi * x * (1. - (x / model_lookahead).min(1.))
            });
            let model = 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
                frame_id: (tick / 5) as u32,
                strength,
                model_curvature: model,
                ..base(v, &left, &right, &path)
            };
            let target = model + c.update(&sample);
            curvature += (target - curvature) * super::DT / 0.25;
            psi += v * curvature * super::DT;
            y += v * psi * super::DT;
            overshoot = overshoot.max(-y);
        }
        (y, overshoot)
    }

    #[test]
    fn fast_straight_zoh_stays_bounded_with_lane_noise() {
        for speed in [100. / 3.6, 120. / 3.6] {
            for strength in [1.4, 2.] {
                for lag in [0.35, 0.45] {
                    let mut center = Centering::default();
                    let (mut y, mut psi, mut steer) = (0.19_f64, 0., 0.);
                    let (mut left, mut right, mut path) = straight(0., 0.);
                    let mut model = 0.;
                    let mut minimum_y = y;
                    let mut late_range = (f64::INFINITY, f64::NEG_INFINITY);
                    let l = speed * 1.5;
                    for tick in 0..3000 {
                        if tick % 5 == 0 {
                            let noise = (tick as f64 * 0.37).sin() * 0.035;
                            left = XS.map(|x| -y - psi * x - 1.75 + noise);
                            right = XS.map(|x| -y - psi * x + 1.75 + noise);
                            path = XS.map(|x| {
                                (0.19 - y) * (x / l).min(1.) - psi * x * (1. - (x / l).min(1.))
                            });
                            model = 2. * (0.19 - y - psi * l) / l.powi(2);
                        }
                        let target = model
                            + center.update(&Sample {
                                frame_id: (tick / 5) as u32,
                                strength,
                                model_curvature: model,
                                ..base(speed, &left, &right, &path)
                            });
                        steer += (target - steer) * super::DT / lag;
                        psi += speed * steer * super::DT;
                        y += speed * psi * super::DT;
                        minimum_y = minimum_y.min(y);
                        if tick >= 2000 {
                            late_range.0 = late_range.0.min(y);
                            late_range.1 = late_range.1.max(y);
                        }
                    }
                    assert!(y.abs() < 0.10 && minimum_y > -0.07 && late_range.1 - late_range.0 < 0.025,
                            "{speed} m/s, strength {strength}, lag {lag}: {y}, {minimum_y}, {late_range:?}");
                }
            }
        }
    }

    /// A model that cuts a curve: on a road of `curvature` (+ left) it steers
    /// by pure pursuit, `model_seconds` ahead, toward its own line `inside` m
    /// to the curve's inside, with a first-order steering lag of `lag` s (what
    /// lagd measures, 0.30-0.34 s on the cars logged). Returns the car's
    /// offset from the lane centre toward the inside after `seconds`, and the
    /// furthest it went toward the outside.
    fn simulate_curve(
        strength: f64,
        curvature: f64,
        speed: f64,
        inside: f64,
        model_seconds: f64,
        lag: f64,
        seconds: f64,
    ) -> (f64, f64) {
        simulate_curve_from(
            strength,
            curvature,
            speed,
            inside,
            inside,
            model_seconds,
            lag,
            seconds,
        )
    }

    /// `simulate_curve` with the car starting `start` m to the inside.
    #[allow(clippy::too_many_arguments)]
    fn simulate_curve_from(
        strength: f64,
        curvature: f64,
        speed: f64,
        inside: f64,
        start: f64,
        model_seconds: f64,
        lag: f64,
        seconds: f64,
    ) -> (f64, f64) {
        let preferred = inside * curvature.signum();
        let model_lookahead = speed * model_seconds;
        // y: the car's offset from the centre (+ left), psi: its heading
        // against the road's tangent, starting on the model's own line
        let (mut y, mut psi, mut steer) = (start * curvature.signum(), 0., curvature);
        let mut c = Centering::default();
        let mut outside: f64 = 0.;
        for tick in 0..(seconds / super::DT) as usize {
            // the lane centre and the model's path in the car's frame
            let centre = |x: f64| -y - psi * x + curvature * x * x / 2.;
            let left = XS.map(|x| centre(x) - 1.75);
            let right = XS.map(|x| centre(x) + 1.75);
            let path = XS.map(|x| centre(x) + y + (preferred - y) * (x / model_lookahead).min(1.));
            let model = curvature
                + 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
                frame_id: (tick / 5) as u32,
                strength,
                model_curvature: model,
                ..base(speed, &left, &right, &path)
            };
            let target = model + c.update(&sample);
            steer += (target - steer) * super::DT / lag;
            psi += speed * (steer - curvature) * super::DT;
            y += speed * psi * super::DT;
            outside = outside.max(-y * curvature.signum());
        }
        (y * curvature.signum(), outside)
    }

    #[test]
    fn a_model_that_cuts_a_firm_curve_is_drawn_toward_the_centre() {
        // 00000cdf segment 11: 50 km/h, a 150 m radius (1.29 m/s²), N16
        // 0.35 m inside. 30 s of the same curve, both directions.
        let speed = 50. / 3.6;
        for curvature in [1. / 150., -1. / 150.] {
            let (off, _) = simulate_curve(0., curvature, speed, 0.35, 1.5, 0.3, 30.);
            assert!((off - 0.35).abs() < 0.02, "uncorrected {off}");
            let (on, outside) = simulate_curve(1., curvature, speed, 0.35, 1.5, 0.3, 30.);
            let (raised, outside_raised) =
                simulate_curve(2., curvature, speed, 0.35, 1.5, 0.3, 30.);
            assert!(on < 0.6 * off, "100 %: still {on} m inside");
            assert!(raised < on, "200 %: {raised} m vs {on} m");
            // 100 % stays inside the centre; 200 % may lean a few cm past it
            assert!(outside < 0.05, "100 % swung out {outside} m");
            assert!(outside_raised < 0.12, "200 % swung out {outside_raised} m");
        }
    }

    #[test]
    fn a_hard_cut_gets_bounded_assistance_under_the_opening_cap() {
        // PHEV 0000000f seg 64: 55 km/h, a 95 m radius, N16 heading for a line
        // 1.6 m inside, the car starting on the centre. The lane is 3.5 m and
        // the car about 1.8 m wide, so past 0.85 m a wheel is over the line.
        let speed = 55. / 3.6;
        for curvature in [1. / 95., -1. / 95.] {
            let (off, _) = simulate_curve_from(0., curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            assert!(off > 1.5, "uncorrected {off}");
            let (on, outside) = simulate_curve_from(1.5, curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            // The opening cap deliberately limits how far centring can
            // oppose a strong sustained model bias. This extreme fixture
            // exceeds the lane-keeping authority of that cap.
            assert!(on < 1.05 && on < off - 0.5, "150 %: {on} m vs {off} m");
            assert!(outside < 0.05, "{outside}");
        }
    }

    #[test]
    fn unsure_lines_keep_the_tight_limits() {
        // the same 1.2 m cut with lines at 0.55 is taken for lines gone wrong
        let lines = curve(1. / 95., 1.2);
        let s = with_probs(
            Sample {
                model_curvature: 1. / 95.,
                ..sample(55. / 3.6, &lines)
            },
            0.55,
            0.55,
        );
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &s, 300), 0.);
        let sure = with_probs(s, 0.8, 0.8);
        let mut c = Centering::default();
        assert!(settle(&mut c, &sure, 300) != 0.);
    }

    #[test]
    fn a_lane_the_model_swaps_for_its_neighbour_holds_the_correction_off() {
        // seg 64 at 14 s: the lines jump between two frames (a lane over
        // there; 0.8 m here, so the offset limits alone would still allow it)
        let here = curve(1. / 150., 0.4);
        let next = (here.0.map(|y| y - 0.8), here.1.map(|y| y - 0.8), here.2);
        fn at(lines: &([f64; 33], [f64; 33], [f64; 33])) -> Sample<'_> {
            Sample {
                model_curvature: 1. / 150.,
                ..sample(55. / 3.6, lines)
            }
        }
        let mut c = Centering::default();
        settle(&mut c, &at(&here), 300);
        assert!(c.accel.abs() > 0.05);
        // 0.5 s after the swap the correction is fading out, not chasing the new lane
        let after = settle(&mut c, &at(&next), 50);
        let mut fresh = Centering::default();
        let chasing = settle(&mut fresh, &at(&next), 300);
        assert!(after.abs() < chasing.abs() * 0.5, "{after} vs {chasing}");
    }

    #[test]
    fn a_slower_or_quicker_steering_lag_changes_little() {
        // lagd's estimate moves with the car and the road; the correction
        // looks 2 s ahead and integrates over seconds, so 0.2-0.6 s of lag
        // must not undo it or swing the car out of the curve
        let speed = 50. / 3.6;
        for lag in [0.2, 0.3, 0.45, 0.6] {
            let (on, outside) = simulate_curve(1., 1. / 150., speed, 0.35, 1.5, lag, 30.);
            assert!(
                on < 0.15 && outside < 0.05,
                "lag {lag}: {on} m inside, {outside} m out"
            );
        }
    }

    /// The same curve at each setting, for the drivers' guide:
    /// `cargo test -p openpilot-controlsd curve_settings -- --nocapture --ignored`.
    #[test]
    #[ignore]
    fn curve_settings() {
        for (kmh, radius) in [(50., 150.), (60., 200.), (40., 100.)] {
            let speed = kmh / 3.6;
            for lag in [0.3, 0.45, 0.6] {
                for strength in [0., 1., 1.5, 2.] {
                    let (on, outside) =
                        simulate_curve(strength, 1. / radius, speed, 0.35, 1.5, lag, 30.);
                    eprintln!("{kmh} km/h, {radius} m radius, lag {lag} s, {:>3.0} %: {on:+.2} m inside after 30 s, at most {outside:.2} m outside", strength * 100.);
                }
            }
        }
        // PHEV 0000000f seg 64: 55 km/h, a 95 m radius, N16 1.6 m inside
        for strength in [0., 1., 1.5, 2.] {
            let (on, outside) =
                simulate_curve_from(strength, 1. / 95., 55. / 3.6, 1.6, 0., 1.5, 0.3, 30.);
            eprintln!(
                "seg 64: {:>3.0} %: {on:+.2} m inside after 30 s, at most {outside:.2} m outside",
                strength * 100.
            );
        }
    }

    #[test]
    fn a_left_holding_model_is_brought_to_the_centre_without_swinging_past() {
        let (uncorrected, _) = simulate(0., 1.5, 30.);
        assert!((uncorrected - 0.19).abs() < 0.01, "{uncorrected}");
        let (corrected, overshoot) = simulate(1., 1.5, 30.);
        assert!(corrected.abs() < 0.05, "still {corrected} m off after 30 s");
        assert!(overshoot < 0.05, "swung {overshoot} m past the centre");
    }

    #[test]
    fn a_stiffer_model_needs_and_gets_more_from_a_higher_setting() {
        let (default, _) = simulate(1., 1., 30.);
        let (raised, overshoot) = simulate(2., 1., 30.);
        assert!(raised.abs() < default.abs(), "{raised} vs {default}");
        assert!(raised < 0.12 && overshoot < 0.05, "{raised}, {overshoot}");
    }

    /// ccnc-hda1 `laneless_centering.py` (cda210086) run by
    /// `scripts/centering_golden.py` on the same inputs: every
    /// check historical trigger semantics and the new stricter directional
    /// invariants on every input. Changed probability, geometry, filter state,
    /// and side limits are tested separately rather than regenerating golden.
    #[test]
    fn retains_unchanged_safety_gates_in_the_python_golden_inputs() {
        use super::{strength_from_param, Block, SideLead};
        use serde_json::Value;
        let data: Value = serde_json::from_str(include_str!("centering_golden.json")).unwrap();
        let floats = |v: &Value| -> Vec<f64> {
            v.as_array()
                .unwrap()
                .iter()
                .map(|x| x.as_f64().unwrap())
                .collect()
        };
        let frames: Vec<[Vec<f64>; 8]> = data["frames"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| {
                ["lx", "ly", "rx", "ry", "px", "py", "probs", "stds"].map(|key| floats(&f[key]))
            })
            .collect();
        let leads = |v: &Value| -> Vec<SideLead> {
            v.as_array()
                .unwrap()
                .iter()
                .map(|l| SideLead {
                    status: l[0].as_bool().unwrap(),
                    radar: l[1].as_bool().unwrap(),
                    d_rel: l[2].as_f64().unwrap(),
                    y_rel: l[3].as_f64().unwrap(),
                    v_lead: l[4].as_f64().unwrap(),
                    v_lat: l[5].as_f64().unwrap(),
                })
                .collect()
        };
        let mut steps = 0;
        for scenario in data["scenarios"].as_array().unwrap() {
            let name = scenario["name"].as_str().unwrap();
            let inputs = scenario["inputs"].as_array().unwrap();
            let parsed: Vec<_> = inputs
                .iter()
                .map(|st| {
                    (
                        floats(&st["ds"]),
                        leads(&st["ll"]),
                        leads(&st["lr"]),
                        st["atc"].as_str().unwrap().to_owned(),
                    )
                })
                .collect();
            let mut c = Centering::default();
            let outs = scenario["out"].as_array().unwrap();
            for (i, (index, out)) in scenario["steps"]
                .as_array()
                .unwrap()
                .iter()
                .zip(outs)
                .enumerate()
            {
                let index = index.as_u64().unwrap() as usize;
                let st = &inputs[index];
                let (ds, left, right, atc) = &parsed[index];
                let lane = st["f"].as_u64().map(|f| {
                    let f = &frames[f as usize];
                    Lane {
                        left_x: &f[0],
                        left_y: &f[1],
                        right_x: &f[2],
                        right_y: &f[3],
                        path_x: &f[4],
                        path_y: &f[5],
                        left_prob: f[6][0],
                        right_prob: f[6][1],
                        left_std: f[7][0],
                        right_std: f[7][1],
                    }
                });
                let sample = Sample {
                    strength: strength_from_param((st["s"].as_f64().unwrap() * 100.) as i32),
                    speed: st["v"].as_f64().unwrap(),
                    model_curvature: st["k"].as_f64().unwrap(),
                    lane,
                    bounds: None,
                    frame_id: st["fid"].as_u64().unwrap() as u32,
                    desire: st["desire"].as_u64().unwrap() as u16,
                    lane_change: st["lcs"].as_u64().unwrap() != 0,
                    desire_state: ds,
                    left_blinker: st["lb"].as_bool().unwrap(),
                    right_blinker: st["rb"].as_bool().unwrap(),
                    steering_pressed: st["sp"].as_bool().unwrap(),
                    left_blindspot: st["lbs"].as_bool().unwrap(),
                    right_blindspot: st["rbs"].as_bool().unwrap(),
                    atc_type: atc,
                    leads_left: left,
                    leads_right: right,
                    radar_valid: st["rv"].as_bool().unwrap(),
                };
                let ret = c.update(&sample);
                let golden = out[2].as_u64().unwrap() as u32;
                // These inputs still have the same lane-change and driver
                // rests, minimum speed, and off gates. Geometry and confidence
                // no longer have the Python fixture's thresholds or history.
                let unchanged = Block::LaneChange as u32 | Block::Driver as u32 | Block::Off as u32;
                assert_eq!(c.block & unchanged, golden & unchanged, "{name}, tick {i}");
                // The Python fixture stops at 30 km/h; this ramps in from 20.
                let ramp = (20. / 3.6..30. / 3.6).contains(&sample.speed);
                if sample.lane.is_some() && !ramp {
                    assert_eq!(
                        c.block & Block::Speed as u32,
                        golden & Block::Speed as u32,
                        "{name}, tick {i}"
                    );
                }
                if ramp {
                    assert_eq!(c.block & Block::Speed as u32, 0, "{name}, tick {i}");
                }
                if c.urgent || c.block & Block::Off as u32 != 0 {
                    assert_eq!(ret, 0., "{name}, tick {i}");
                }
                assert!(
                    ret.is_finite() && ret >= c.curvature_limits.0 && ret <= c.curvature_limits.1,
                    "{name}, tick {i}"
                );
                steps += 1;
            }
        }
        assert!(steps > 7000, "{steps}");
    }
    #[test]
    fn first_frame_zero_is_valid_and_repeats_cannot_acquire_confidence() {
        use super::Block;
        let lines = straight(-0.3, 0.);
        let mut input = sample(70. / 3.6, &lines);
        let mut center = Centering::default();
        for _ in 0..50 {
            assert_eq!(center.update(&input), 0.);
            assert_ne!(center.block & Block::Prob as u32, 0);
        }
        input.frame_id = 1;
        assert_eq!(center.update(&input), 0.);
        input.frame_id = 2;
        assert!(center.update(&input) < 0.);
    }

    #[test]
    fn a_missing_frame_cannot_hide_a_lane_jump_or_nonfinite_input() {
        use super::Block;
        let lines = straight(-0.3, 0.);
        let jumped = straight(0.45, 0.);
        let mut center = Centering::default();
        let sample0 = sample(70. / 3.6, &lines);
        settle(&mut center, &sample0, 100);
        let frame = center.frame.unwrap() + 1;
        center.update(&Sample {
            lane: None,
            frame_id: frame,
            ..sample0
        });
        center.update(&Sample {
            frame_id: frame + 1,
            ..sample(70. / 3.6, &jumped)
        });
        assert_ne!(center.block & Block::Jump as u32, 0);

        let mut lane = sample0.lane.unwrap();
        lane.right_std = f64::NAN;
        for input in [
            Sample {
                speed: f64::INFINITY,
                ..sample0
            },
            Sample {
                model_curvature: f64::NAN,
                ..sample0
            },
            Sample {
                lane: Some(lane),
                ..sample0
            },
        ] {
            assert_eq!(center.update(&input), 0.);
            assert_ne!(center.block & Block::Input as u32, 0);
        }
        assert_eq!(
            center.update(&Sample {
                strength: f64::NAN,
                ..sample0
            }),
            0.
        );
        assert_ne!(center.block & Block::Off as u32, 0);
        assert_eq!(
            center.update(&Sample {
                desire_state: &[0., f64::NAN],
                ..sample0
            }),
            0.
        );
        assert_ne!(center.block & Block::LaneChange as u32, 0);
    }

    #[test]
    fn far_split_and_rain_std_limits_hold_until_three_good_frames() {
        use super::Block;
        let lines = straight(-0.3, 0.);
        let split = (
            lines.0,
            XS.map(|x| 1.45 + ((x - 35.) / 15.).clamp(0., 1.) * 0.6),
            lines.2,
        );
        let speed = 110. / 3.6;
        let mut center = Centering::default();
        let base = sample(speed, &lines);
        settle(&mut center, &base, 100);
        let start = center.frame.unwrap() + 1;
        assert_eq!(
            center.update(&Sample {
                frame_id: start,
                ..sample(speed, &split)
            }),
            0.
        );
        assert_ne!(center.block & Block::Merge as u32, 0);

        // Rain raises both lines' std: no single sure line to anchor on.
        let mut lane = base.lane.unwrap();
        lane.right_std = 0.65;
        lane.left_std = 0.65;
        center.update(&Sample {
            frame_id: start + 1,
            lane: Some(lane),
            ..base
        });
        assert_ne!(center.block & Block::Std as u32, 0);
        for frame_id in start + 2..=start + 4 {
            lane.right_std = 0.50;
            lane.left_std = 0.50;
            center.update(&Sample {
                frame_id,
                lane: Some(lane),
                ..base
            });
            assert_eq!(center.block & Block::Std as u32 != 0, frame_id < start + 4);
        }
        assert_eq!(center.block & Block::Merge as u32, 0);
        assert_eq!(center.accel_out, 0.);
    }

    #[test]
    fn offset_margin_fades_and_weak_probability_releases_the_expanded_bound() {
        // Vehicle projection is −0.10 m; the right edge is 0.09 m away.
        let left = XS.map(|_| -3.01);
        let right = XS.map(|_| -0.01);
        let path = XS.map(|_| -1.41);
        let input = base(70. / 3.6, &left, &right, &path);
        let mut fails = 0;
        let (_, _, weight) =
            Centering::offsets(&input.lane.unwrap(), input.speed, -0.008, true, &mut fails)
                .unwrap();
        assert!((weight - 0.4).abs() < 1e-12);
        let mut center = Centering::default();
        for _ in 0..8 {
            center.update_probability(0.75, true);
        }
        assert!(center.offset_confident);
        for _ in 0..12 {
            center.update_probability(0.53, true);
        }
        assert!(!center.offset_confident);
    }

    // Sure-line floor (000004ae--13, 000004b0--5/6): a curve where the
    // centre may not act and one sure line is too close.

    const FLOOR: u32 = super::Block::Floor as u32;
    const FLOOR_SPEED: f64 = 55. / 3.6;
    const FLOOR_CURVE: f64 = 1. / 150.;

    /// A curve of `curvature` with the lines `left` and `right` m from the
    /// car and the model's path `path` m from it, all the way.
    fn bent(curvature: f64, left: f64, right: f64, path: f64) -> ([f64; 33], [f64; 33], [f64; 33]) {
        let c = |x: f64| curvature * x * x / 2.;
        (
            XS.map(|x| c(x) + left),
            XS.map(|x| c(x) + right),
            XS.map(|x| c(x) + path),
        )
    }

    fn on(curvature: f64, lines: &([f64; 33], [f64; 33], [f64; 33])) -> Sample<'_> {
        Sample {
            model_curvature: curvature,
            ..sample(FLOOR_SPEED, lines)
        }
    }

    /// Runs `ticks` steps; per step accel_out and block.
    fn run(c: &mut Centering, s: &Sample<'_>, ticks: usize) -> Vec<(f64, u32)> {
        let first = c.frame.map_or(s.frame_id, |id| id.wrapping_add(1));
        (0..ticks)
            .map(|tick| {
                c.update(&Sample {
                    frame_id: first.wrapping_add((tick / 5) as u32),
                    ..*s
                });
                (c.accel_out, c.block)
            })
            .collect()
    }

    #[test]
    fn guard_trust_counts_frames_and_ignores_distance_spikes_in_the_rate() {
        let mut line = super::GuardLine::default();
        for _ in 0..2 {
            line.predict(1.4, 0.7, 0.3);
            assert!(!line.trusted);
        }
        assert_eq!(line.predict(0.9, 0.7, 0.3), 0.9);
        assert!(line.trusted);
        for _ in 0..9 {
            line.predict(0.9, 0.6, 0.3);
            assert!(line.trusted);
        }
        line.predict(0.9, 0.6, 0.3);
        assert!(!line.trusted);
        for _ in 0..3 {
            line.predict(0.9, 0.8, 0.1);
        }
        for i in 0..3 {
            line.predict(0.9, 0.29, 0.1);
            assert_eq!(line.trusted, i < 2);
        }
    }

    #[test]
    fn guard_non_override_withdrawal_keeps_the_physical_jerk_limit() {
        let lines = guard_case();
        let s = Sample {
            left_blindspot: true,
            ..sample(22., &lines)
        };
        let mut r = Rig::default();
        for _ in 0..120 {
            r.tick(s, 0.);
        }
        assert!(r.tick(s, 0.) <= -0.35);
        let no_input = Sample { lane: None, ..s };
        assert!(r.tick(no_input, 0.) < 0.);
        assert_eq!(r.c.guard_accel(), 0.);
        for _ in 0..12 {
            r.tick(no_input, 0.);
        }
        assert_eq!(r.command, 0.);
    }

    #[test]
    fn guard_gates_and_speed_ramp() {
        let lines = guard_case();
        let s = sample(22., &lines);
        for stop in [
            Sample { strength: 0., ..s },
            Sample {
                speed: 20. / 3.6,
                ..s
            },
            Sample {
                model_curvature: 0.0201,
                ..s
            },
            Sample {
                lane_change: true,
                ..s
            },
            Sample { desire: 3, ..s },
            Sample {
                atc_type: "turn left",
                ..s
            },
            Sample { lane: None, ..s },
        ] {
            let mut c = Centering::default();
            run(&mut c, &s, 120);
            assert!(c.guard_accel() < 0.);
            run(&mut c, &stop, 1);
            assert_eq!(c.guard_accel(), 0.);
        }
        let mut c = Centering::default();
        run(
            &mut c,
            &Sample {
                speed: 25. / 3.6,
                ..s
            },
            120,
        );
        assert!((c.guard_accel() + 0.225).abs() < 1e-9);
    }

    #[test]
    fn guard_override_stops_request_and_slews_command_to_zero() {
        let lines = guard_case();
        let s = sample(22., &lines);
        for driver in [true, false] {
            let mut r = Rig::default();
            for _ in 0..120 {
                r.tick(s, 0.);
            }
            assert!(r.command < 0.);
            let stop = Sample {
                steering_pressed: driver,
                right_blinker: !driver,
                ..s
            };
            let mut previous = r.command;
            for tick in 0..13 {
                r.tick(stop, 0.);
                assert_eq!(r.c.guard_accel(), 0.);
                assert!(r.command >= previous && r.command <= 0.);
                if tick == 0 {
                    assert!(r.command < 0.);
                }
                previous = r.command;
            }
            assert_eq!(r.command, 0.);
        }
    }

    #[test]
    fn guard_probability_scales_the_target_without_losing_trust() {
        let lines = guard_case();
        let s = sample(22., &lines);
        let mut c = Centering::default();
        run(&mut c, &s, 120);
        assert_eq!(c.guard_accel(), -0.45);
        for (p, cap) in [(0.70, 0.45), (0.59, 0.252), (0.45, 0.)] {
            run(&mut c, &with_probs(s, 0.9, p), 1);
            assert!((c.guard.target + cap).abs() < 1e-9);
            assert!(c.guard.lines[1].trusted);
        }
        let held = c.guard_accel();
        assert!(held > -0.45 && held < 0.);
        run(&mut c, &s, 1);
        assert!((c.guard_accel() - held + 0.008).abs() < 1e-9);
    }

    fn guard_case() -> ([f64; 33], [f64; 33], [f64; 33]) {
        bent(0., -2.7, 0.9, 0.)
    }

    #[test]
    fn guard_survives_two_weak_frames() {
        let lines = guard_case();
        let s = sample(22., &lines);
        let mut c = Centering::default();
        run(&mut c, &s, 120);
        let weak = run(&mut c, &with_probs(s, 0.9, 0.6), 10);
        assert!(weak.iter().all(|(a, _)| *a <= -0.35));
        assert!(weak.last().unwrap().0 > weak[0].0);
        assert!(c.guard.lines[1].trusted);
    }

    #[test]
    fn guard_works_beside_radar_traffic_and_bsd() {
        let lines = guard_case();
        let leads = [SideLead {
            status: true,
            radar: true,
            d_rel: 2.,
            y_rel: 3.5,
            v_lead: 15.,
            v_lat: 0.,
        }];
        for (traffic, bsd) in [(&leads[..], false), (&[][..], true)] {
            let s = Sample {
                leads_left: traffic,
                left_blindspot: bsd,
                ..sample(22., &lines)
            };
            let mut c = Centering::default();
            run(&mut c, &s, 120);
            assert!(c.accel_out <= -0.35 && !c.urgent);
            assert!(c.curvature_limits.0 * 22f64.powi(2) <= -0.35);
        }
    }

    #[test]
    fn guard_survives_offset_block() {
        let lines = guard_case();
        let mut c = Centering::default();
        run(&mut c, &sample(22., &lines), 120);
        assert_ne!(c.block & Block::Offset as u32, 0);
        assert!(c.accel_out <= -0.35);
    }

    #[test]
    fn guard_yields_on_the_first_override_tick() {
        let lines = guard_case();
        let s = sample(22., &lines);
        for driver in [true, false] {
            let mut c = Centering::default();
            run(&mut c, &s, 120);
            assert!(c.accel_out <= -0.35);
            assert_eq!(
                c.update(&Sample {
                    steering_pressed: driver,
                    left_blinker: !driver,
                    ..s
                }),
                0.
            );
        }
    }

    #[test]
    fn guard_is_idle_at_lane_centre() {
        let lines = bent(0., -1.5, 1.5, 0.);
        assert!(run(&mut Centering::default(), &sample(22., &lines), 120)
            .iter()
            .all(|(a, _)| *a == 0.));
    }

    #[test]
    fn guard_does_not_double_a_return_command() {
        for (lines, direction) in [(guard_case(), -1.), (bent(0., -0.9, 2.7, 0.), 1.)] {
            let mut s = sample(22., &lines);
            s.model_curvature = direction / s.speed.powi(2);
            let mut c = Centering::default();
            run(&mut c, &s, 120);
            assert_eq!(c.guard_accel(), 0.);
        }
    }

    #[test]
    fn guard_keeps_full_force_when_the_model_steers_toward_the_line() {
        for (lines, direction) in [(guard_case(), -1.), (bent(0., -0.9, 2.7, 0.), 1.)] {
            let mut s = sample(22., &lines);
            s.model_curvature = -direction / s.speed.powi(2);
            let mut c = Centering::default();
            run(&mut c, &s, 120);
            assert_eq!(c.guard_accel(), direction * 0.45);
        }
    }

    #[test]
    fn guard_credits_only_the_return_beyond_a_short_bend() {
        let lines = guard_case();
        let mut s = sample(20., &lines);
        s.model_curvature = -0.002;
        for h in [12., 6., 3.] {
            let x = [0., h, 2. * h];
            let left = x.map(|d| -2.7 - 0.001 * d * d);
            let right = x.map(|d| 0.9 - 0.001 * d * d);
            let lane = Lane {
                left_x: &x,
                left_y: &left,
                right_x: &x,
                right_y: &right,
                ..s.lane.unwrap()
            };
            let mut guard = super::BoundaryGuard::default();
            for _ in 0..100 {
                guard.observe(&lane, 1.8, &s, -0.15).unwrap();
            }
            // Cap first, then deduct the ordinary inward correction one for one.
            assert!((guard.target + 0.30).abs() < 1e-9);
            let short = Lane {
                left_x: &[0., 1.],
                left_y: &[-2.7; 2],
                right_x: &[0., 1.],
                right_y: &[0.9; 2],
                ..lane
            };
            guard.observe(&short, 1.8, &s, -0.15).unwrap();
            assert!((guard.target + 0.33).abs() < 1e-9);
        }
    }

    #[test]
    fn guard_is_symmetric() {
        let left = bent(0., -0.9, 2.7, 0.);
        let right = guard_case();
        let trace = |lines| run(&mut Centering::default(), &sample(22., lines), 120);
        let l = trace(&left);
        assert!(l.last().unwrap().0 >= 0.35);
        for ((a, _), (b, _)) in l.into_iter().zip(trace(&right)) {
            assert_eq!(a, -b);
        }
    }

    #[test]
    fn a_far_plan_that_turns_back_keeps_the_lane_but_a_near_one_does_not() {
        let speed = 55. / 3.6;
        let reach = super::lookahead(speed) + 1.;
        let (left, right, path) = straight(0., 0.);
        let mut far_x = XS;
        let mut near_x = XS;
        // the point after the first one at or past `reach` goes back
        let first = XS.iter().position(|x| *x >= reach).unwrap();
        far_x[first + 1] = far_x[first] - 1.;
        near_x[first - 1] = near_x[first - 2] - 0.1;
        let lane = |path_x: &'static [f64; 33]| Lane {
            path_x,
            ..base(speed, &left, &right, &path).lane.unwrap()
        };
        let far: &'static [f64; 33] = Box::leak(Box::new(far_x));
        let near: &'static [f64; 33] = Box::leak(Box::new(near_x));
        let kept = super::valid_lane(Some(lane(far)), speed).unwrap();
        assert_eq!(kept.path_x.len(), first + 1);
        assert!(super::valid_lane(Some(lane(near)), speed).is_none());
    }

    #[test]
    fn a_wide_lane_curve_keeps_the_car_off_a_sure_line() {
        // 4ae--13: 4.6 m lane (Width), the right line 1.2 m from the car
        let close = bent(FLOOR_CURVE, -3.4, 1.2, 0.);
        let mut c = Centering::default();
        let log = run(&mut c, &on(FLOOR_CURVE, &close), 300);
        let (accel, block) = log[log.len() - 1];
        assert!(block & super::Block::Width as u32 != 0, "{block:b}");
        assert!(block & FLOOR != 0 && !c.urgent, "{block:b}");
        // toward the left, within the curve cap
        assert!(accel < -0.05, "{accel}");
        let road = FLOOR_CURVE * FLOOR_SPEED * FLOOR_SPEED;
        assert!(accel >= -super::accel_cap(1., road) - 1e-12, "{accel}");
        // 1.8 m off it: nothing
        let clear = bent(FLOOR_CURVE, -3.4, 1.8, 0.);
        let mut c = Centering::default();
        let log = run(&mut c, &on(FLOOR_CURVE, &clear), 300);
        assert!(log.iter().all(|(a, b)| *a == 0. && b & FLOOR == 0));
    }

    #[test]
    fn the_floor_lets_go_quickly_once_the_line_is_clear() {
        let mut c = Centering::default();
        run(
            &mut c,
            &on(FLOOR_CURVE, &bent(FLOOR_CURVE, -3.4, 1.2, 0.)),
            300,
        );
        assert!(c.accel_out < -0.05);
        let log = run(
            &mut c,
            &on(FLOOR_CURVE, &bent(FLOOR_CURVE, -3.4, 1.9, 0.)),
            300,
        );
        let end = log.iter().position(|(a, _)| *a == 0.).unwrap();
        // 0.5 s smoothing would hold it for about 2.8 s
        assert!(end <= 80, "{end}");
        assert!(log[end..].iter().all(|(a, b)| *a == 0. && b & FLOOR == 0));
        assert!(log.windows(2).all(|w| w[1].0 >= w[0].0 && w[1].0 <= 0.));
    }

    #[test]
    fn the_floor_never_pushes_toward_traffic_bsd_or_past_the_other_lines_floor() {
        let close = bent(FLOOR_CURVE, -3.4, 1.2, 0.);
        let bsd = Sample {
            left_blindspot: true,
            ..on(FLOOR_CURVE, &close)
        };
        let mut c = Centering::default();
        assert!(run(&mut c, &bsd, 300).iter().all(|(a, _)| *a == 0.));
        let lead = [super::SideLead {
            status: true,
            radar: true,
            d_rel: 2.,
            y_rel: 3.5,
            v_lead: 15.,
            v_lat: 0.,
        }];
        let traffic = Sample {
            leads_left: &lead,
            ..on(FLOOR_CURVE, &close)
        };
        let mut c = Centering::default();
        assert!(run(&mut c, &traffic, 300).iter().all(|(a, _)| *a == 0.));
        // the left line (unsure, so not a floor itself) at its own floor
        let tight_lines = bent(FLOOR_CURVE, -1.45, 1.2, 0.);
        let tight = with_probs(on(FLOOR_CURVE, &tight_lines), 0.4, 0.9);
        let mut c = Centering::default();
        assert!(run(&mut c, &tight, 300).iter().all(|(a, _)| *a == 0.));
    }

    #[test]
    fn a_lane_narrower_than_two_floors_gets_no_floor() {
        let narrow = bent(FLOOR_CURVE, -1.35, 1.35, 0.);
        let mut c = Centering::default();
        let log = run(&mut c, &on(FLOOR_CURVE, &narrow), 300);
        assert!(log.iter().all(|(_, b)| b & FLOOR == 0));
    }

    #[test]
    fn at_zero_percent_the_floor_does_nothing() {
        let close = bent(FLOOR_CURVE, -3.4, 1.2, 0.);
        let off = Sample {
            strength: 0.,
            ..on(FLOOR_CURVE, &close)
        };
        let mut c = Centering::default();
        for (accel, block) in run(&mut c, &off, 300) {
            assert_eq!(accel, 0.);
            assert_eq!(block & FLOOR, 0);
            assert_eq!(c.urgent, block & super::URGENT_BLOCKS != 0);
        }
    }

    #[test]
    fn a_curve_lane_swap_holds_the_floor_off_for_the_jump_hold() {
        // as `a_lane_the_model_swaps_...`, but the swapped lane leaves the
        // right line 0.95 m from the car: the floor must not chase it either
        let here = curve(FLOOR_CURVE, 0.4);
        let next = (here.0.map(|y| y - 0.8), here.1.map(|y| y - 0.8), here.2);
        let mut c = Centering::default();
        run(&mut c, &on(FLOOR_CURVE, &here), 300);
        assert!(c.accel_out.abs() > 0.05);
        let log = run(&mut c, &on(FLOOR_CURVE, &next), 100);
        assert!(log
            .iter()
            .all(|(a, b)| *a == 0. && b & super::Block::Jump as u32 != 0));
    }

    #[test]
    fn a_floor_starting_after_a_soft_block_does_not_replay_the_old_correction() {
        // Curve to the left with the path cutting it: the centre pushes right.
        let k = -FLOOR_CURVE;
        let cut = curve(k, 0.5);
        let mut c = Centering::default();
        run(&mut c, &on(k, &cut), 300);
        assert!(c.accel_out > 0.05, "{}", c.accel_out);
        // The left line goes unsure (Prob, not urgent) and the right one is
        // now 1.2 m away: only leftward output may follow.
        let shifted = bent(k, -2.0, 1.2, -0.4);
        let soft = with_probs(on(k, &shifted), 0.3, 0.9);
        let log = run(&mut c, &soft, 200);
        assert!(log.iter().any(|(_, b)| b & FLOOR != 0));
        assert!(log.iter().all(|(a, _)| *a <= 0.), "{log:?}");
    }

    #[test]
    fn an_acting_floor_holds_to_a_45_m_radius() {
        let speed = 40. / 3.6;
        let lines = |k: f64| bent(k, -3.4, 1.2, 0.);
        let mut c = Centering::default();
        let start = lines(1. / 52.);
        run(
            &mut c,
            &Sample {
                model_curvature: 1. / 52.,
                ..sample(speed, &start)
            },
            200,
        );
        assert!(c.block & FLOOR != 0);
        let tighter = lines(1. / 48.);
        let log = run(
            &mut c,
            &Sample {
                model_curvature: 1. / 48.,
                ..sample(speed, &tighter)
            },
            100,
        );
        assert!(log.iter().all(|(_, b)| b & FLOOR != 0));
        let past = lines(1. / 44.);
        run(
            &mut c,
            &Sample {
                model_curvature: 1. / 44.,
                ..sample(speed, &past)
            },
            1,
        );
        assert!(c.block & FLOOR == 0 && c.urgent);
        // a floor not yet acting does not start past 50 m
        let mut fresh = Centering::default();
        let log = run(
            &mut fresh,
            &Sample {
                model_curvature: 1. / 48.,
                ..sample(speed, &tighter)
            },
            200,
        );
        assert!(log.iter().all(|(a, b)| *a == 0. && b & FLOOR == 0));
    }

    #[test]
    fn the_centre_never_moves_the_car_toward_a_line_already_too_close() {
        // After a 3.2 m lane with the same right line, a straight 3.95 m one (too wide to be
        // remembered): the car 0.625 m right of its centre (1.35 m from the
        // sure right line) and the model's path 0.225 m left of the centre,
        // so the path term pushes right.
        let lines = (XS.map(|_| -2.6), XS.map(|_| 1.35), XS.map(|_| -0.85));
        let good = (XS.map(|_| -1.85), XS.map(|_| 1.35), XS.map(|_| -0.25));
        let s = sample(70. / 3.6, &lines);
        let mut c = Centering::default();
        run(&mut c, &sample(70. / 3.6, &good), 200);
        let log = run(&mut c, &s, 300);
        let deficit = c.anchor.floor(&s.lane.unwrap(), s.speed, 0.).1;
        assert!(
            deficit[0] == 0. && (deficit[1] - 0.25).abs() < 1e-9,
            "{deficit:?}"
        );
        assert!(log.iter().all(|(a, _)| *a <= 0.), "{:?}", log.last());
        // the same lane with the right line short of sure: it does push right
        let mut c = Centering::default();
        run(&mut c, &sample(70. / 3.6, &good), 200);
        let log = run(&mut c, &with_probs(s, 0.9, 0.75), 300);
        assert!(log.iter().any(|(a, _)| *a > 0.02), "{:?}", log.last());
    }

    #[test]
    fn noisy_lines_keep_the_80_m_curvature_limit() {
        // 1/60 needs sure lines with a std within the ramp's start
        let lines = curve(1. / 60., 0.3);
        let s = |std: f64| {
            let mut s = Sample {
                model_curvature: 1. / 60.,
                ..sample(40. / 3.6, &lines)
            };
            let lane = s.lane.as_mut().unwrap();
            lane.left_std = std;
            lane.right_std = std;
            s
        };
        let curvature = super::Block::Curvature as u32;
        let mut c = Centering::default();
        assert!(run(&mut c, &s(0.1), 100)
            .iter()
            .all(|(_, b)| b & curvature == 0));
        let mut c = Centering::default();
        assert!(run(&mut c, &s(0.3), 100)
            .iter()
            .all(|(_, b)| b & curvature != 0));
    }

    #[test]
    fn an_edge_that_turns_back_within_10_m_counts_as_close() {
        let (left, right, path) = straight(0., 0.);
        let lane = base(70. / 3.6, &left, &right, &path).lane.unwrap();
        let far = XS.map(|_| 6.);
        let mut back = XS;
        back[3] = back[2] - 0.5; // x 1.69 m, under 10 m
        let mut far_back = XS;
        far_back[20] = far_back[19] - 1.; // ~70 m
        let bounds = |edge_x: &'static [f64]| super::Bounds {
            left_edge_x: &XS,
            left_edge_y: Box::leak(Box::new(XS.map(|_| -6.))),
            right_edge_x: edge_x,
            right_edge_y: Box::leak(Box::new(far)),
            left_edge_std: 0.2,
            right_edge_std: 0.2,
            left_outer_x: &XS,
            left_outer_y: Box::leak(Box::new(XS.map(|_| -5.))),
            right_outer_x: &XS,
            right_outer_y: Box::leak(Box::new(XS.map(|_| 5.))),
            left_outer_prob: 0.05,
            right_outer_prob: 0.05,
        };
        let back: &'static [f64; 33] = Box::leak(Box::new(back));
        let far_back: &'static [f64; 33] = Box::leak(Box::new(far_back));
        let close = |b: super::Bounds<'static>| {
            let [l, r] = super::sides(Some(&lane), Some(&b)).unwrap();
            (l.edge_too_close(), r.edge_too_close())
        };
        assert_eq!(close(bounds(&XS)), (false, false));
        assert_eq!(close(bounds(far_back)), (false, false));
        assert_eq!(close(bounds(back)), (false, true));
    }

    fn with_stds(mut s: Sample<'_>, left: f64, right: f64) -> Sample<'_> {
        let lane = s.lane.as_mut().unwrap();
        lane.left_std = left;
        lane.right_std = right;
        s
    }

    /// One step on `s` as the next model frame.
    fn next_frame(c: &mut Centering, s: &Sample<'_>) {
        let frame_id = c.frame.map_or(s.frame_id, |id| id.wrapping_add(1));
        c.update(&Sample { frame_id, ..*s });
    }

    /// 15 m/s on a curve whose road lateral acceleration is `road` m/s²
    /// (sign of the curve), lines `left`/`right` and the path `path` m from
    /// the car. Lines short of sure (0.75), so no floor or close line acts.
    fn unsure_curve(road: f64, left: f64, right: f64, path: f64) -> (f64, [[f64; 33]; 3]) {
        let k = road / 225.;
        let (l, r, p) = bent(k, left, right, path);
        (k, [l, r, p])
    }

    fn at_15<'a>(k: f64, lines: &'a [[f64; 33]; 3]) -> Sample<'a> {
        with_probs(
            Sample {
                model_curvature: k,
                ..base(15., &lines[0], &lines[1], &lines[2])
            },
            0.75,
            0.75,
        )
    }

    /// The centre's settled target on `at_15(k, lines)` at strength 1 (weight
    /// 1, no floor): the limited path term, the car-curve term and the integral.
    fn settled_target(c: &Centering, k: f64, lines: &[[f64; 33]; 3]) -> f64 {
        let mut fails = 0;
        let (car, path, margin) =
            Centering::offsets(&at_15(k, lines).lane.unwrap(), 15., k, true, &mut fails).unwrap();
        assert!(margin == 1. && fails == 0);
        let road = k * 225.;
        let ramp = super::clip((road.abs() - 0.3) / 0.7, 0., 1.);
        let car_curve = if car * path > 0. {
            0.12 * ramp * super::clip(car, -0.6, 0.6)
        } else {
            0.
        };
        let cap = super::accel_cap(1., road);
        super::clip(
            super::limit_outward(0.5 * path, k, road, car, 0.5) + car_curve + c.integral,
            -cap,
            cap,
        )
    }

    #[test]
    fn a_weight_that_flickers_to_zero_does_not_step_the_output() {
        // 4b1 seg3: std crossing 0.40 frame by frame, no block
        for k in [FLOOR_CURVE, -FLOOR_CURVE] {
            let cut = curve(k, 0.5);
            let mut c = Centering::default();
            run(&mut c, &with_stds(on(k, &cut), 0.26, 0.26), 300);
            let mut last = c.accel_out;
            assert!(last.abs() > 0.02 && last * k < 0., "{last}");
            for frame in 0..40 {
                let std = if frame % 2 == 0 { 0.43 } else { 0.26 };
                for (tick, (out, block)) in run(&mut c, &with_stds(on(k, &cut), std, std), 5)
                    .into_iter()
                    .enumerate()
                {
                    assert!((out - last).abs() < 0.01, "{frame}.{tick}: {last} -> {out}");
                    assert!(out != 0. || last.abs() <= 0.02, "{frame}.{tick}: dropped");
                    assert_eq!(block, 0, "{frame}.{tick}");
                    last = out;
                }
            }
        }
    }

    #[test]
    fn a_zero_weight_without_a_block_decays_the_output() {
        for k in [FLOOR_CURVE, -FLOOR_CURVE] {
            let cut = curve(k, 0.5);
            let mut c = Centering::default();
            run(&mut c, &on(k, &cut), 300);
            let out0 = c.accel_out;
            assert!(out0.abs() > 0.02 && c.blend == 1., "{out0}");
            // std 0.45: weight 0, short of the Std block
            let log = run(&mut c, &with_stds(on(k, &cut), 0.45, 0.45), 100);
            assert!(log.iter().all(|(a, b)| *b == 0 && a * out0 > 0.), "{log:?}");
            let expected = out0 * (-100. * super::DT / super::ACCEL_TAU_S).exp();
            let out = log[99].0;
            assert!(
                (out - expected).abs() <= 1e-9 * out0.abs(),
                "{out} vs {expected}"
            );
        }
    }

    /// A straight at 70 km/h: the centre pushing toward the right line
    /// (`toward`) or away from it, then that line 1.3 m from the car, sure for
    /// three frames, then the left line at std 0.45 (weight 0, no block).
    fn close_right_line_at_zero_weight(toward: bool) -> (Centering, f64) {
        let speed = 70. / 3.6;
        let path = if toward { -0.3 } else { 0.3 };
        let mut c = Centering::default();
        run(&mut c, &sample(speed, &bent(0., -1.75, 1.75, path)), 300);
        assert!(
            c.accel_out * path < 0. && c.accel_out.abs() > 0.05,
            "{}",
            c.accel_out
        );
        let close = bent(0., -2.2, 1.3, path - 0.45);
        run(&mut c, &sample(speed, &close), 15);
        let accel = c.accel;
        assert!(accel * path < 0., "{accel}");
        (c, accel)
    }

    #[test]
    fn a_decaying_output_never_pushes_toward_a_close_sure_line() {
        let speed = 70. / 3.6;
        let close = bent(0., -2.2, 1.3, -0.75);
        let soft = with_stds(sample(speed, &close), 0.45, 0.);
        // toward it: off at once, and no floor on a straight
        let (mut c, _) = close_right_line_at_zero_weight(true);
        let log = run(&mut c, &soft, 100);
        assert!(c.anchor.sure[1] >= super::ACQUIRE_FRAMES);
        assert!(c.accel > 0., "the residual is still there: {}", c.accel);
        assert!(log.iter().all(|(a, b)| *a == 0. && *b == 0), "{log:?}");
        assert!(!c.floor_on && !c.release_on);
        // away from it: the output decays without a step
        let (mut c, _) = close_right_line_at_zero_weight(false);
        let before = c.accel_out;
        let away = bent(0., -2.2, 1.3, -0.15);
        let away = with_stds(sample(speed, &away), 0.45, 0.);
        let log = run(&mut c, &away, 100);
        assert!(c.release_on && !c.floor_on);
        assert!(log.iter().all(|(a, b)| *a < 0. && *b == 0), "{log:?}");
        assert!((log[0].0 - before).abs() < 0.01, "{before} -> {}", log[0].0);
        assert!(log.windows(2).all(|w| w[1].0.abs() < w[0].0.abs()));
    }

    #[test]
    fn two_sure_close_lines_never_meet_a_zero_weight_release() {
        // `floor` drops `close` when both lines fall short. On a new frame
        // both sure means both strong (std ≤ 0.2, prob ≥ 0.8), so the weight
        // is the offset margin's, and a margin of 0 is an Offset block. (The
        // same frame id with other confidences is the next test.)
        let speed = 70. / 3.6;
        let mut both = 0;
        for (std, prob, path) in [
            (0., 0.9, -0.3),
            (0.1, 0.8, -0.3),
            (0.2, 0.85, 0.3),
            (0.2, 0.9, -1.2),
            (0.45, 0.9, -0.3),
        ] {
            let mut c = Centering::default();
            run(&mut c, &sample(speed, &bent(0., -1.75, 1.75, -0.3)), 300);
            let narrow = bent(0., -1.35, 1.35, path);
            let s = with_probs(with_stds(sample(speed, &narrow), std, std), prob, prob);
            for _ in 0..200 {
                next_frame(&mut c, &s);
                if c.anchor.sure.iter().all(|n| *n >= super::ACQUIRE_FRAMES) {
                    both += 1;
                    assert!(!c.release_on, "{std} {prob} {path}: {:b}", c.block);
                }
            }
        }
        assert!(both > 0);
    }

    #[test]
    fn a_frame_id_repeated_with_an_unsure_line_never_releases_toward_two_close_lines() {
        // Codex S4 Major 1: both lines 1.35 m off and sure, the centre pushing
        // toward the right one; the same frame id then comes with the left
        // line at std 0.45 (weight 0, no block), so `sure` stays from before
        // and `floor` drops both closes.
        let speed = 70. / 3.6;
        let narrow = bent(0., -1.35, 1.35, -0.3);
        let mut c = Centering::default();
        run(&mut c, &sample(speed, &narrow), 300);
        assert!(c.accel_out > 0.05, "{}", c.accel_out);
        let frame_id = c.frame.unwrap();
        assert_eq!(frame_id, 59);
        let unsure = with_stds(sample(speed, &narrow), 0.45, 0.);
        c.update(&Sample { frame_id, ..unsure });
        assert!(c.anchor.sure.iter().all(|n| *n >= super::ACQUIRE_FRAMES));
        assert_eq!(c.anchor.floor(&unsure.lane.unwrap(), speed, 0.).1, [0.; 2]);
        assert!(!c.release_on && !c.floor_on && !c.centre_on);
        assert_eq!((c.accel_out, c.block), (0., 0));
        // and the following ticks stay off
        for _ in 0..20 {
            c.update(&Sample { frame_id, ..unsure });
            assert_eq!(c.accel_out, 0.);
        }
    }

    #[test]
    fn a_curve_the_model_cuts_with_the_car_on_the_centre_loses_at_most_its_share() {
        use super::limit_outward;
        // the term: 0.5 m inside at 0.5 m/s² per m on a 1 m/s² road
        for k in [1. / 225., -1. / 225.0_f64] {
            let term = -k.signum() * 0.25;
            let limited = limit_outward(term, k, k * 225., 0., 0.5);
            assert!(limited * k < 0., "{limited}");
            assert!((limited.abs() - 0.15).abs() < 1e-12, "{limited}");
        }
        // the output: centre on, no integral or car-curve term
        for road in [1., -1.] {
            let (k, lines) = unsure_curve(road, -1.75, 1.75, 0.5 * road);
            let mut c = Centering::default();
            let log = run(&mut c, &at_15(k, &lines), 800);
            let (out, block) = log[799];
            assert!(c.centre_on && block == 0, "{block:b}");
            assert!(out * k < 0., "{out}");
            // the share, less what the integral of a ~1 mm car offset takes
            // (the output trails that integral's slow growth by ~1e-5)
            let expected = settled_target(&c, k, &lines);
            assert!((out - expected).abs() < 5e-5, "{out} vs {expected}");
            assert!((out.abs() - 0.15).abs() < 1e-3, "{out}");
            // unlimited it would be the whole 0.25, inside the curve cap
            assert!(super::accel_cap(1., road) > 0.25 + 0.04);
        }
    }

    #[test]
    fn a_car_cut_inside_still_gets_the_cut_correction() {
        use super::limit_outward;
        // the term (PLAN example): 1.4 × 0.5 m/s² per m, path 0.6 m and car
        // 0.5 m inside on a 1 m/s² road: 0.15 + 0.7 × (0.5 − 0.2) = 0.36 of 0.42
        for k in [1. / 225., -1. / 225.0_f64] {
            let s = k.signum();
            let limited = limit_outward(-s * 0.42, k, s, -s * 0.5, 0.7);
            assert!((limited + s * 0.36).abs() < 1e-12, "{limited}");
            // never more than the term itself
            assert_eq!(limit_outward(-s * 0.42, k, s, -s * 1.2, 0.7), -s * 0.42);
            // the deadband: nothing more up to 0.2 m inside
            let at_deadband = limit_outward(-s * 0.42, k, s, -s * 0.2, 0.7);
            assert!((at_deadband + s * 0.15).abs() < 1e-12, "{at_deadband}");
            assert_eq!(limit_outward(-s * 0.42, k, s, s * 0.5, 0.7), at_deadband);
        }
        // the output: car 0.25 m inside, path 0.5 m inside the centre. The
        // integral saturates (0.08) and the car-curve term adds 0.12 × 0.25.
        let mut centred = 0.;
        for road in [1., -1.] {
            let s = road;
            let (k, lines) = unsure_curve(road, -0.25 * s - 1.75, -0.25 * s + 1.75, 0.25 * s);
            let mut c = Centering::default();
            let log = run(&mut c, &at_15(k, &lines), 2500);
            let (out, block) = log[2499];
            assert!(c.centre_on && block == 0, "{block:b}");
            assert!((c.integral + s * 0.08).abs() < 1e-12, "{}", c.integral);
            let expected = settled_target(&c, k, &lines);
            assert!((out - expected).abs() < 1e-5, "{out} vs {expected}");
            let nominal = -s * (0.15 + 0.5 * (0.25 - 0.2) + 0.12 * 0.25 + 0.08);
            assert!((out - nominal).abs() < 2e-3, "{out} vs {nominal}");
            let (k0, lines0) = unsure_curve(road, -1.75, 1.75, 0.5 * s);
            let mut c0 = Centering::default();
            centred = run(&mut c0, &at_15(k0, &lines0), 800)[799].0;
            assert!(out.abs() > centred.abs() + 0.1, "{out} vs {centred}");
        }
        assert!(centred != 0.);
    }

    #[test]
    fn the_outward_limit_leaves_straights_and_inward_pulls_alone() {
        use super::limit_outward;
        let kappas: [f64; 8] = [0., -0., 1e-300, -1e-300, 1e-6, -1e-6, 1. / 225., -1. / 225.];
        let terms = [-0.5, -0.25, -1e-12, -0., 0., 1e-12, 0.25, 0.5];
        for k in kappas {
            for term in terms {
                for car in [-0.6, -0.2, 0., 0.2, 0.6] {
                    for per_m in [0.5, 1.4] {
                        // |road| up to 0.1: the term as it was, bit for bit
                        for road in [0., 0.05, 0.1] {
                            let road = road * k.signum();
                            let got = limit_outward(term, k, road, car, per_m);
                            assert_eq!(got.to_bits(), term.to_bits(), "{k} {term} {road}");
                        }
                        // inward (or no curve) on any road: unchanged
                        if term * k >= 0. {
                            for road in [0.2, 1., 3.] {
                                let got = limit_outward(term, k, road, car, per_m);
                                assert_eq!(got.to_bits(), term.to_bits(), "{k} {term} {road}");
                            }
                        }
                    }
                }
            }
        }
        // NaN keeps the term, and so does an infinite one (never inf − inf)
        assert!(limit_outward(f64::NAN, 1e-3, 1., 0., 0.5).is_nan());
        for s in [1., -1.] {
            let inf = -s * f64::INFINITY;
            assert_eq!(limit_outward(inf, s * 1e-3, s * 0.2, 0., 0.5), inf);
        }
        assert_eq!(limit_outward(-0.3, f64::NAN, 1., 0., 0.5), -0.3);
        assert_eq!(limit_outward(-0.3, 1e-3, f64::NAN, 0., 0.5), -0.3);
        // the ramp is continuous at both ends, mirrored, and never grows the term
        for s in [1., -1.] {
            let f = |road: f64| limit_outward(-s * 0.3, s * 1e-3, s * road, 0., 0.5);
            assert!((f(0.1 + 1e-9) + s * 0.3).abs() < 1e-8);
            assert!((f(0.25 - 1e-9) - f(0.25)).abs() < 1e-8);
            assert!((f(0.25) + s * 0.0375).abs() < 1e-12, "{}", f(0.25));
            let mut last = 0.3;
            for i in 0..=150 {
                let v = -s * f(0.1 + i as f64 * 1e-3);
                assert!(v <= last + 1e-15 && v > 0., "{i}: {v}");
                last = v;
            }
            assert_eq!(
                limit_outward(-s * 0.3, s * 1e-3, s * 0.2, 0., 0.5),
                -limit_outward(s * 0.3, -s * 1e-3, -s * 0.2, 0., 0.5)
            );
        }
        // update: a gentle curve whose path term is past the cap with an
        // integral against it (Codex M1). The step's target is the clip of
        // the whole sum, as before the limit.
        for road in [0.05, 0.1, -0.05, -0.1] {
            let (mut k, centred) = unsure_curve(road, -1.75, 1.75, 0.);
            while (k * 225.).abs() > road.abs() {
                k = f64::from_bits(k.to_bits() - 1);
            }
            let mut c = Centering::default();
            run(&mut c, &at_15(k, &centred), 100);
            let s = road.signum();
            c.integral = 0.04 * s;
            c.accel = 0.;
            let cut = bent(k, -1.75, 1.75, 0.4 * s);
            let cut = [cut.0, cut.1, cut.2];
            let sample = at_15(k, &cut);
            next_frame(&mut c, &sample);
            assert!(c.centre_on && c.block == 0, "{:b}", c.block);
            assert_eq!(c.curvature_limits, (f64::NEG_INFINITY, f64::INFINITY));
            let mut fails = 0;
            let (_, path, margin) =
                Centering::offsets(&sample.lane.unwrap(), 15., k, false, &mut fails).unwrap();
            assert!(margin == 1. && fails == 0);
            let term = 0.5 * path;
            let cap = super::accel_cap(1., k * 225.);
            assert!(
                term * s < -cap && c.integral * s > 0.03,
                "{term} {}",
                c.integral
            );
            let target = super::clip(term + c.integral, -cap, cap);
            let step = super::ACCEL_RATE_MAX * super::DT;
            let expected = 0. + super::clip(target * super::DT / super::ACCEL_TAU_S, -step, step);
            assert_eq!(c.accel.to_bits(), expected.to_bits(), "{road}");
            // the plan's first form (term capped first) would differ
            let early = super::clip(term, -cap, cap) + c.integral;
            assert!((early - target).abs() > 0.01);
        }
    }

    #[test]
    fn a_floor_taking_over_a_decaying_output_starts_from_it() {
        let k = FLOOR_CURVE;
        let cut = curve(k, 0.5);
        // the centre ramping in (blend < 1), then weight 0 at std 0.45
        let ramping = |c: &mut Centering| {
            run(c, &on(k, &cut), 60);
            run(c, &with_stds(on(k, &cut), 0.45, 0.45), 20);
            assert!(
                c.release_on && c.blend < 1. && c.accel_out < -0.02,
                "{}",
                c.accel_out
            );
        };
        // the inside (right, + y) line comes 1.3 m close and sure: the floor
        // pushes out, as the release does
        let inside = bent(k, -2.2, 1.3, 0.05);
        let inside = with_stds(on(k, &inside), 0.45, 0.);
        let mut c = Centering::default();
        ramping(&mut c);
        let log = run(&mut c, &inside, 100);
        let start = log.iter().position(|(_, b)| b & FLOOR != 0).unwrap();
        let before = if start == 0 { -1. } else { log[start - 1].0 };
        assert!(start > 0 && before < -0.01, "{start} {before}");
        assert!(
            (log[start].0 - before).abs() < 0.01,
            "{before} -> {}",
            log[start].0
        );
        assert!(log[start..].iter().all(|(a, b)| *a < 0. && b & FLOOR != 0));
        // the outside (left) line instead: the floor pushes in, against the
        // release, so it starts from nothing and never pulls toward that line
        let outside = bent(k, -1.3, 2.2, 0.95);
        let outside = with_stds(on(k, &outside), 0., 0.45);
        let mut c = Centering::default();
        ramping(&mut c);
        let log = run(&mut c, &outside, 100);
        let start = log.iter().position(|(_, b)| b & FLOOR != 0).unwrap();
        assert!(log[start - 1].0 < -0.01, "{:?}", log[start - 1]);
        assert!(log[start..].iter().all(|(a, _)| *a >= 0.), "{log:?}");
        assert!(log[start].0 <= super::ACCEL_RATE_MAX * super::DT + 1e-12);
        // a release at exactly 0, or a hair against the floor: from nothing
        for residual in [0., 1e-12] {
            let mut c = Centering::default();
            ramping(&mut c);
            c.accel = residual;
            let log = run(&mut c, &inside, 100);
            let start = log.iter().position(|(_, b)| b & FLOOR != 0).unwrap();
            assert!(
                log[start].0 <= 0. && log[start].0 >= -super::ACCEL_RATE_MAX * super::DT - 1e-12
            );
            assert!(log[start..].iter().all(|(a, _)| *a <= 0.), "{log:?}");
        }
    }

    #[test]
    fn a_correction_a_block_or_close_line_stopped_does_not_come_back_at_zero_weight() {
        // Std block (std 0.7) over a pushing centre, then std 0.45: the block
        // ends with the weight at 0 and the old correction stays off.
        for k in [FLOOR_CURVE, -FLOOR_CURVE] {
            let cut = curve(k, 0.5);
            let mut c = Centering::default();
            run(&mut c, &on(k, &cut), 300);
            assert!(c.accel_out.abs() > 0.05);
            let log = run(&mut c, &with_stds(on(k, &cut), 0.7, 0.7), 50);
            let std = super::Block::Std as u32;
            assert!(log.iter().all(|(a, b)| *a == 0. && b & std != 0));
            let log = run(&mut c, &with_stds(on(k, &cut), 0.45, 0.45), 100);
            assert!(log.iter().any(|(_, b)| *b == 0), "the block ends");
            assert!(c.accel.abs() > 0.005, "a residual remains: {}", c.accel);
            assert!(log.iter().all(|(a, _)| *a == 0.), "{log:?}");
            assert!(!c.release_on);
        }
        // the close-line guard stopped it; the line moves off, weight still 0
        let speed = 70. / 3.6;
        let (mut c, _) = close_right_line_at_zero_weight(true);
        let close = bent(0., -2.2, 1.3, -0.75);
        run(&mut c, &with_stds(sample(speed, &close), 0.45, 0.), 20);
        assert_eq!(c.accel_out, 0.);
        let clear = bent(0., -1.75, 1.75, -0.3);
        let log = run(&mut c, &with_stds(sample(speed, &clear), 0.45, 0.), 100);
        assert!(c.accel > 0., "a residual remains: {}", c.accel);
        assert!(log.iter().all(|(a, b)| *a == 0. && *b == 0), "{log:?}");
    }

    #[test]
    fn traffic_or_bsd_stopping_a_decaying_output_is_logged() {
        let lead = [super::SideLead {
            status: true,
            radar: true,
            d_rel: 2.,
            y_rel: 3.5,
            v_lead: 15.,
            v_lat: 0.,
        }];
        for k in [FLOOR_CURVE, -FLOOR_CURVE] {
            let cut = curve(k, 0.5);
            let soft = with_stds(on(k, &cut), 0.45, 0.45);
            // a left curve's correction is + (right): the right side stops it
            let left = k < 0.;
            for (why, s, bit) in [
                (
                    "bsd",
                    Sample {
                        left_blindspot: !left,
                        right_blindspot: left,
                        ..soft
                    },
                    super::Block::Bsd as u32,
                ),
                (
                    "traffic",
                    Sample {
                        leads_left: if left { &[] } else { &lead },
                        leads_right: if left { &lead } else { &[] },
                        ..soft
                    },
                    super::Block::Side as u32,
                ),
            ] {
                let mut c = Centering::default();
                run(&mut c, &on(k, &cut), 300);
                run(&mut c, &soft, 10);
                assert!(c.release_on && c.accel_out.abs() > 0.02, "{why}");
                let log = run(&mut c, &s, 50);
                assert!(log[0].1 & bit != 0, "{why}: {:b}", log[0].1);
                assert!(log.iter().all(|(a, _)| *a == 0.), "{why}: {log:?}");
                assert_eq!(c.accel, 0., "{why}");
            }
        }
    }
}
