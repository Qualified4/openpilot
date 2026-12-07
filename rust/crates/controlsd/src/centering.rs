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

/// Why the correction is off or ramping out this step, as bits of `block`
/// (ccnc-hda1 controlsState.lanelessCenteringBlock).
/// `anchor` is a state, not a block: the lane centre came from one line.
pub const BLOCK_REASONS: [&str; 15] = [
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

#[derive(Default)]
pub struct Centering {
    pub(crate) blend: f64,
    integral: f64,
    /// Smoothed, rate-limited target before the blend, m/s².
    accel: f64,
    /// blend × accel: what was added this step, m/s².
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
}

impl Anchor {
    fn forget(&mut self) {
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
    if xs.len() < 2 || xs.len() != ys.len() || !(xs[0] <= x && x <= xs[xs.len() - 1]) {
        return None;
    }
    let index = xs.windows(2).position(|w| x <= w[1])?;
    let (x0, x1) = (xs[index], xs[index + 1]);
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
    /// centre. Edges the model does not give leave the correction as before.
    fn edge_too_close(&self) -> bool {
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
    Some([
        Side {
            line_x: lane.left_x,
            line_y: lane.left_y,
            line_prob: lane.left_prob,
            other_x: lane.right_x,
            other_y: lane.right_y,
            edge_x: b.left_edge_x,
            edge_y: b.left_edge_y,
            edge_std: b.left_edge_std,
            outer_x: b.left_outer_x,
            outer_y: b.left_outer_y,
            outer_prob: b.left_outer_prob,
            sign: -1.,
        },
        Side {
            line_x: lane.right_x,
            line_y: lane.right_y,
            line_prob: lane.right_prob,
            other_x: lane.left_x,
            other_y: lane.left_y,
            edge_x: b.right_edge_x,
            edge_y: b.right_edge_y,
            edge_std: b.right_edge_std,
            outer_x: b.right_outer_x,
            outer_y: b.right_outer_y,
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

/// The ego lane when every array is finite and each x strictly increases.
fn valid_lane<'a>(lane: Option<Lane<'a>>) -> Option<Lane<'a>> {
    let lane = lane?;
    let arrays = [
        lane.left_x,
        lane.left_y,
        lane.right_x,
        lane.right_y,
        lane.path_x,
        lane.path_y,
    ];
    let finite = arrays.iter().all(|a| a.iter().all(|v| v.is_finite()));
    let increasing = [lane.left_x, lane.right_x, lane.path_x]
        .iter()
        .all(|xs| xs.windows(2).all(|w| w[1] - w[0] > 0.));
    let sizes = [
        (lane.left_x, lane.left_y),
        (lane.right_x, lane.right_y),
        (lane.path_x, lane.path_y),
    ];
    let arrays_match = sizes
        .iter()
        .all(|(x, y)| x.len() >= 2 && x.len() == y.len());
    let probabilities = [lane.left_prob, lane.right_prob]
        .into_iter()
        .all(|p| (0. ..=1.).contains(&p));
    let deviations = [lane.left_std, lane.right_std]
        .into_iter()
        .all(|std| std.is_finite() && std >= 0.);
    (finite && increasing && arrays_match && probabilities && deviations).then_some(lane)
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

impl Centering {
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
            valid_lane(sample.lane)
        } else {
            None
        };
        let new_frame = self.frame != Some(sample.frame_id);
        if new_frame {
            if self
                .frame
                .is_some_and(|previous| sample.frame_id != previous.wrapping_add(1))
            {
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
            let curvature_max = if prob >= CONFIDENT_PROB && anchor.is_none() {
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
        self.curvature_limits = (lo / speed_squared, hi / speed_squared);

        self.block = fails;
        let permit_output = fails == 0 && weight > 0.;
        // The anchor's hold fades what it asks for, not whether it may act,
        // so the smoothed correction follows the fade down without a step.
        let weight = if anchor.is_some() {
            weight * self.anchor.fade()
        } else {
            weight
        };
        match offsets {
            Some((car, path, _)) if permit_output => {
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
                let wanted = clip(
                    scale * accel_per_m * path + car_curve + self.integral,
                    -cap,
                    cap,
                ) * weight;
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
            Some(0) => -1,
            Some(_) => 1,
            None => 0,
        };
        if anchor.is_some() {
            self.block |= Block::Anchor as u32;
        }
        self.integral = clip(self.integral, lo, hi);
        self.accel = clip(self.accel, lo, hi);
        self.accel_out = if permit_output {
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
        self.straight_boost = if !permit_output
            || (self.car_held < 0. && lo == 0.)
            || (self.car_held > 0. && hi == 0.)
        {
            0.
        } else {
            opening * self.car_held.signum() * weight * speed_ramp
        };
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
    fn a_path_far_off_the_lane_on_a_straight_is_still_taken_for_bad_lines() {
        // 0.8 m off is accepted in a firm curve, not on a straight road
        let lines = straight(-0.8, 0.);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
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
                if c.block & (super::URGENT_BLOCKS | Block::Off as u32) != 0 {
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
}
