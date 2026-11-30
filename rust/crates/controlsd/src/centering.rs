//! Laneless lane centring (`LanelessCentering`, 0 = off, 100 = the gains below).
//!
//! In laneless mode controlsd follows the model's own curvature. On drive
//! 00000ccb N16 held its path about 0.19 m left of the lane centre whenever no
//! lead car was ahead (p90 0.34 m) and was centred behind a lead; controls
//! tracked the model's curvature to within 1e-5, so steer ratio and actuator
//! delay were not the cause and lane mode (`UseLaneLineSpeed`) is too rigid in
//! the city. This adds a small, bounded lateral acceleration on top of the
//! model's, at 100 Hz:
//!
//! * P: the pure-pursuit acceleration that moves the model's path point at
//!   lookahead `L` (2 s of travel, 15..50 m) onto the lane centre at `L`,
//!   `2 (centre - path) v² / L²`. Path and centre bend together in a curve,
//!   so only their offset counts, not the road's curvature.
//! * I: the car's own offset from the lane centre 5 m ahead (less the bend
//!   κ·5²/2 its own curvature puts there), integrated at 0.02 m/s² per m·s,
//!   capped at ±0.08 m/s², leaking over 2 s while off.
//!
//! At 100 % the sum is capped at 0.15 m/s² on a straight road, plus 0.15 per
//! m/s² of the road's lateral acceleration (|κ_model|·v², up to 3 m/s²). The
//! target is smoothed over 0.5 s and may change at most 0.4 m/s² per second;
//! the output ramps in over 1 s and out over 0.5 s. The setting scales the
//! pursuit, the integral gain and limit, the cap and the rate limit together
//! up to 200 %.
//!
//! It acts only above 30 km/h with both ego lines at probability 0.5 or more,
//! 2.6..4.3 m apart at 5 m, a road gentler than an 80 m radius (50 m with
//! both lines at 0.6, which also accept larger offsets in a curve), within the
//! offset limits and not within 1 s of a 0.7 m jump of the lane centre (the
//! model swapping lanes). It keeps the safety conditions of the corner
//! centering it replaced on ccnc-hda1 (`laneless_centering.py`, cda210086):
//!
//! * with traffic beside the car, return toward the lane centre only when
//!   radar shows enough clearance there and the adjacent vehicles are not
//!   approaching laterally. A BSD warning (held 0.5 s) without nearby radar
//!   geometry still blocks that direction. The traffic limit also applies
//!   after smoothing, and controlsd limits the smoothed curvature to it;
//! * none during a lane change, turn desire, automatic turn or turn signal and
//!   for 1 s after; none while the driver steers and for 0.5 s after;
//! * the lane-line standard deviation fades it out over 0.2..0.4 m;
//! * a lane whose width changes along the view (more than 0.5 m over 0..35 m)
//!   or over time (more than 0.3 m/s) is a merge or split: off.
//!
//! The formulas, constants and order of operations follow the Python module
//! one to one; `centering_golden.json` holds its outputs for the same inputs.
//! Lane-line y and the curvature share one sign, as in modelV2.
//! radarState.leadsLeft holds dPath > 0 (left), leadsRight dPath < 0.

const DT: f64 = 0.01;
const DT_MDL: f64 = 0.05;
const MIN_SPEED: f64 = 30. / 3.6;
const LOOKAHEAD_S: f64 = 2.;
const LOOKAHEAD_MIN: f64 = 15.;
const LOOKAHEAD_MAX: f64 = 50.;
const CAR_POINT: f64 = 5.;
/// m/s² of integral per metre of car offset per second, at 100 %.
const INTEGRAL_GAIN: f64 = 0.02;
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
const RAMP_OUT_S: f64 = 0.5;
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
const MERGE_MAX_RATE: f64 = 0.3;
const LANE_CHANGE_REST_S: f64 = 1.;
const DRIVER_REST_S: f64 = 0.5;
const BSD_HOLD_S: f64 = 0.5;
/// m: level with the car or just ahead.
const SIDE_DREL: (f64, f64) = (-5., 10.);
const SIDE_MIN_VLEAD: f64 = 2.;
/// 1.00 m ego + 1.25 m target half-widths, plus 0.35 m.
const SIDE_CLEARANCE_M: f64 = 2.60;
/// CarState's forward corner-radar BSD range.
const BSD_MAX_DREL: f64 = 7.;
/// desireState turn/lane-change probabilities, summed.
const TURN_DESIRE_MIN: f64 = 0.2;
const LANE_CHANGE_DESIRE_MIN: f64 = 0.1;
/// log.Desire laneChangeLeft / laneChangeRight.
const LANE_CHANGE_LEFT: usize = 3;
const LANE_CHANGE_RIGHT: usize = 4;

/// Why the correction is off or ramping out this step, as bits of `block`
/// (ccnc-hda1 controlsState.lanelessCenteringBlock).
pub const BLOCK_REASONS: [&str; 14] = [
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

/// What one control step needs from modelV2, carState, carrotMan and radarState.
pub struct Sample<'a> {
    /// `LanelessCentering` / 100 (see `strength_from_param`); 0 switches it off.
    pub strength: f64,
    pub speed: f64,
    pub model_curvature: f64,
    pub lane: Option<Lane<'a>>,
    /// modelV2.frameId; with the path length it marks a new model frame.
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
    blend: f64,
    integral: f64,
    /// Smoothed, rate-limited target before the blend, m/s².
    accel: f64,
    /// blend × accel: what was added this step, m/s².
    pub accel_out: f64,
    /// The correction's curvature range the side traffic allows (left, right).
    pub curvature_limits: (f64, f64),
    /// `Block` bits of this step.
    pub block: u32,
    last_car: Option<f64>,
    hold: f64,
    lc_rest: f64,
    driver_rest: f64,
    bsd_left: f64,
    bsd_right: f64,
    frame: Option<(u32, usize)>,
    w_filtered: Option<f64>,
    merge: bool,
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

fn lane_center(lane: &Lane<'_>, x: f64) -> Option<f64> {
    Some((at(lane.left_x, lane.left_y, x)? + at(lane.right_x, lane.right_y, x)?) / 2.)
}

/// Signed, lane-normal distance from the lane centre to a radar return.
fn side_clearance(lane: &Lane<'_>, lead: &SideLead, side: f64) -> Option<f64> {
    // Radar yRel/vLat point left, whereas model y points right. dPath is
    // relative to the model path and is used by radard to classify the side.
    if !(lead.status && lead.radar && lead.y_rel.is_finite() && lead.y_rel != 0.) {
        return None;
    }
    let x = lead.d_rel.max(0.);
    let center = lane_center(lane, x)?;
    let ahead = lane_center(lane, x + 1.)?;
    let slope = ahead - center;
    // Behind the car, extend the lane tangent and allow for unobserved bend.
    let rear = lead.d_rel.min(0.);
    let distance = side * (-lead.y_rel - center - rear * slope) / 1f64.hypot(slope);
    Some(distance - 0.5 * CURVATURE_MAX_CONFIDENT * rear.powi(2))
}

/// The largest correction toward `side` (-1 left, +1 right) the traffic there
/// allows, in m/s², and the reasons it is limited.
fn side_limit(
    lane: Option<&Lane<'_>>,
    offsets: Option<(f64, f64)>,
    leads: &[SideLead],
    bsd: bool,
    radar_valid: bool,
    side: f64,
    accel_per_m: f64,
) -> (f64, u32) {
    let traffic: Vec<&SideLead> = leads
        .iter()
        .filter(|lead| {
            SIDE_DREL.0 <= lead.d_rel && lead.d_rel <= SIDE_DREL.1 && lead.v_lead > SIDE_MIN_VLEAD
        })
        .collect();
    let reasons = if traffic.is_empty() {
        0
    } else {
        Block::Side as u32
    } | if bsd { Block::Bsd as u32 } else { 0 };
    if reasons == 0 {
        return (f64::INFINITY, reasons);
    }
    let (Some(offsets), Some(lane)) = (offsets, lane) else {
        return (0., reasons);
    };
    if !radar_valid
        || traffic.is_empty()
        || (bsd && !traffic.iter().any(|lead| lead.d_rel <= BSD_MAX_DREL))
    {
        return (0., reasons);
    }
    for lead in &traffic {
        // Zero lateral velocity is a parallel track. Any inward motion or
        // unavailable velocity keeps the direction blocked.
        if !(lead.v_lat.is_finite() && -side * lead.v_lat >= 0.) {
            return (0., reasons);
        }
        match side_clearance(lane, lead, side) {
            Some(clearance) if clearance >= SIDE_CLEARANCE_M => {}
            _ => return (0., reasons),
        }
    }
    let Some(center) = lane_center(lane, 0.) else {
        return (0., reasons);
    };
    // The car now, the 5 m bend-corrected car position, and the lookahead
    // model path must all have room before the centre in the pushed direction.
    let room = (side * center).min(side * offsets.0).min(side * offsets.1);
    (0f64.max(room) * accel_per_m, reasons)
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
    (finite && increasing).then_some(lane)
}

impl Centering {
    /// Clears every state; the next steps ramp in from nothing.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Once per model frame: a width that changes along the view or over time
    /// is a merge or split.
    fn update_merge(&mut self, sample: &Sample<'_>, lane: &Lane<'_>, speed: f64) {
        let frame = (sample.frame_id, lane.path_x.len());
        if self.frame == Some(frame) {
            return;
        }
        self.frame = Some(frame);
        let widths =
            [0., 20f64.min(1.2 * speed), 35f64.min(2. * speed)].map(|x| normal_width(lane, x));
        let [Some(w0), Some(wm), Some(w2)] = widths else {
            self.merge = true;
            return;
        };
        let w_prev = *self.w_filtered.get_or_insert(wm);
        let filtered = w_prev + DT_MDL / (0.4 + DT_MDL) * (wm - w_prev);
        self.w_filtered = Some(filtered);
        let w_rate = (filtered - w_prev) / DT_MDL;
        let max = w0.max(wm).max(w2);
        let min = w0.min(wm).min(w2);
        self.merge = max - min > MERGE_MAX_DW || w_rate.abs() > MERGE_MAX_RATE;
    }

    /// The car's offset from the lane centre at 5 m and the path's at the
    /// lookahead, or None (with `Block::Input`) when the lane lacks them.
    fn offsets(lane: &Lane<'_>, speed: f64, kappa: f64, fails: &mut u32) -> Option<(f64, f64)> {
        let (pl, pr) = (lane.left_prob, lane.right_prob);
        let sure = pl >= CONFIDENT_PROB && pr >= CONFIDENT_PROB;
        if speed < MIN_SPEED {
            *fails |= Block::Speed as u32;
        }
        let curvature_max = if sure {
            CURVATURE_MAX_CONFIDENT
        } else {
            CURVATURE_MAX
        };
        if kappa.abs() > curvature_max {
            *fails |= Block::Curvature as u32;
        }
        if pl < LINE_PROB_MIN || pr < LINE_PROB_MIN {
            *fails |= Block::Prob as u32;
        }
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
        let car = (left5 + right5) / 2. - kappa * CAR_POINT.powi(2) / 2.;
        let path = (left_l + right_l) / 2. - path_l;
        let curve = ((kappa.abs() * speed * speed).min(CURVE_ACCEL_MAX) / CURVE_FULL).min(1.);
        let (path_max, car_max) = if sure {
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
        if !(WIDTH_MIN <= width && width <= WIDTH_MAX) {
            *fails |= Block::Width as u32;
        }
        if car.abs() > car_max || path.abs() > path_max {
            *fails |= Block::Offset as u32;
        }
        Some((car, path))
    }

    /// One controlsd step in laneless mode: the curvature to add, 1/m.
    pub fn update(&mut self, sample: &Sample<'_>) -> f64 {
        let v = sample.speed;
        let kappa = sample.model_curvature;
        let scale = sample.strength.min(STRENGTH_MAX);
        let mut fails = if scale > 0. { 0 } else { Block::Off as u32 };

        // Rests and holds that run whether or not the correction acts
        let ds = sample.desire_state;
        let lc_now = sample.desire != 0
            || sample.lane_change
            || sample.left_blinker
            || sample.right_blinker
            || atc_active(sample.atc_type)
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

        let lane = valid_lane(sample.lane);
        let mut offsets = None;
        let mut std_w = 0.;
        match &lane {
            None => {
                fails |= Block::Input as u32;
                self.last_car = None;
            }
            Some(lane) => {
                offsets = Self::offsets(lane, v, kappa, &mut fails);
                let car = offsets.map(|(car, _)| car);
                if let (Some(now), Some(before)) = (car, self.last_car) {
                    if (now - before).abs() > LANE_JUMP {
                        self.hold = LANE_JUMP_HOLD_S;
                    }
                }
                self.last_car = car;
                if self.hold > 0. {
                    fails |= Block::Jump as u32;
                }
                self.update_merge(sample, lane, v);
                if self.merge {
                    fails |= Block::Merge as u32;
                }
                let std = lane.left_std.max(lane.right_std);
                std_w = if std <= STD_RAMP.0 {
                    1.
                } else if std >= STD_RAMP.1 {
                    0.
                } else {
                    // numpy.interp: NaN stays NaN
                    1. + (0. - 1.) / (STD_RAMP.1 - STD_RAMP.0) * (std - STD_RAMP.0)
                };
                if std_w <= 0. {
                    fails |= Block::Std as u32;
                }
            }
        }
        self.hold = (self.hold - DT).max(0.);

        let accel_per_m = 2. * v * v / lookahead(v).powi(2);
        let safe_offsets = if fails == 0 { offsets } else { None };
        let left_bsd = self.bsd_left > 0.;
        let right_bsd = self.bsd_right > 0.;
        let (left, left_reasons) = side_limit(
            lane.as_ref(),
            safe_offsets,
            sample.leads_left,
            left_bsd,
            sample.radar_valid,
            -1.,
            accel_per_m,
        );
        let (right, right_reasons) = side_limit(
            lane.as_ref(),
            safe_offsets,
            sample.leads_right,
            right_bsd,
            sample.radar_valid,
            1.,
            accel_per_m,
        );
        let (lo, hi) = (-left, right);
        let speed_squared = v.max(MIN_SPEED).powi(2);
        self.curvature_limits = (lo / speed_squared, hi / speed_squared);

        let mut limits = 0;
        match offsets {
            Some((car, path)) if fails == 0 => {
                let i_max = INTEGRAL_MAX * scale;
                self.integral = clip(
                    clip(
                        self.integral + INTEGRAL_GAIN * scale * car * DT,
                        -i_max,
                        i_max,
                    ),
                    lo,
                    hi,
                );
                let cap = (ACCEL_MAX + CURVE_CAP_GAIN * (kappa.abs() * v * v).min(CURVE_ACCEL_MAX))
                    * scale;
                let wanted = clip(scale * accel_per_m * path + self.integral, -cap, cap) * std_w;
                let target = clip(wanted, lo, hi);
                if wanted < lo {
                    limits |= left_reasons;
                }
                if wanted > hi {
                    limits |= right_reasons;
                }
                self.blend = (self.blend + DT / RAMP_IN_S).min(1.);
                // The 0.5 s filter and rate limit keep small model-frame
                // changes from shaking the wheel (PHEV 0000000f seg 14 at
                // 150 %: 0.17, 0.26, 0.12, 0.20 m/s² 0.2 s apart before them).
                let step = ACCEL_RATE_MAX * scale * DT;
                self.accel += clip((target - self.accel) * DT / ACCEL_TAU_S, -step, step);
            }
            _ => {
                self.blend = (self.blend - DT / RAMP_OUT_S).max(0.);
                self.integral = if scale > 0. {
                    self.integral * (-DT / INTEGRAL_LEAK_S).exp()
                } else {
                    0.
                };
            }
        }

        // A new car or a shrinking centre envelope must also limit the
        // previously smoothed acceleration, including during other fades.
        if self.accel < lo {
            limits |= left_reasons;
        }
        if self.accel > hi {
            limits |= right_reasons;
        }
        self.accel = clip(self.accel, lo, hi);
        self.block = fails | limits;
        if self.blend == 0. {
            self.accel = 0.;
        }
        self.accel_out = self.blend * self.accel;
        if !self.accel_out.is_finite() {
            self.reset();
            return 0.;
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
        (0..steps)
            .map(|_| centering.update(sample))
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
        let half = settle(&mut c, &off, 25);
        assert!(half.abs() < full.abs() * 0.6 && half.abs() > 0.);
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
            ("slow", sample(25. / 3.6, &lines)),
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
        for _ in 0..(seconds / super::DT) as usize {
            // The lane and the model's path as the car sees them (car frame).
            let left = XS.map(|x| -y - psi * x - 1.75);
            let right = XS.map(|x| -y - psi * x + 1.75);
            let path = XS.map(|x| {
                let toward = (preferred - y) * (x / model_lookahead).min(1.);
                toward - psi * x * (1. - (x / model_lookahead).min(1.))
            });
            let model = 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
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
        for _ in 0..(seconds / super::DT) as usize {
            // the lane centre and the model's path in the car's frame
            let centre = |x: f64| -y - psi * x + curvature * x * x / 2.;
            let left = XS.map(|x| centre(x) - 1.75);
            let right = XS.map(|x| centre(x) + 1.75);
            let path = XS.map(|x| centre(x) + y + (preferred - y) * (x / model_lookahead).min(1.));
            let model = curvature
                + 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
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
    fn a_hard_cut_with_sure_lines_is_held_inside_the_lane() {
        // PHEV 0000000f seg 64: 55 km/h, a 95 m radius, N16 heading for a line
        // 1.6 m inside, the car starting on the centre. The lane is 3.5 m and
        // the car about 1.8 m wide, so past 0.85 m a wheel is over the line.
        let speed = 55. / 3.6;
        for curvature in [1. / 95., -1. / 95.] {
            let (off, _) = simulate_curve_from(0., curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            assert!(off > 1.5, "uncorrected {off}");
            let (on, outside) = simulate_curve_from(1.5, curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            assert!(
                on < 0.7,
                "150 %: {on} m inside, a wheel over the line past 0.85"
            );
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
    /// block reason, the rests, the side and BSD limits and a random mix.
    #[test]
    fn matches_the_python_module_step_by_step() {
        use super::{block_names, strength_from_param, SideLead};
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
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-12 + 1e-9 * b.abs();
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
                let expect = |k: usize, infinite: f64| out[k].as_f64().unwrap_or(infinite);
                let block = out[2].as_u64().unwrap() as u32;
                assert_eq!(
                    c.block,
                    block,
                    "{name} step {i}: {:?} vs {:?}",
                    block_names(c.block),
                    block_names(block)
                );
                assert!(
                    close(ret, expect(0, 0.)),
                    "{name} step {i}: curvature {ret} vs {}",
                    expect(0, 0.)
                );
                assert!(
                    close(c.accel_out, expect(1, 0.)),
                    "{name} step {i}: accel {}",
                    c.accel_out
                );
                let (lo, hi) = c.curvature_limits;
                let (want_lo, want_hi) = (expect(3, f64::NEG_INFINITY), expect(4, f64::INFINITY));
                assert!(
                    lo == want_lo || close(lo, want_lo),
                    "{name} step {i}: left limit {lo} vs {want_lo}"
                );
                assert!(
                    hi == want_hi || close(hi, want_hi),
                    "{name} step {i}: right limit {hi} vs {want_hi}"
                );
                steps += 1;
            }
        }
        assert!(steps > 7000, "{steps}");
    }
}
