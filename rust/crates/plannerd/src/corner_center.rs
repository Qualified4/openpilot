//! The ccnc-hda1 G1 correction. The lateral MPC and model action stay unchanged.

use crate::{
    car_state::CarState,
    model::{Model, Trajectory},
    path_geometry::{yaw_from_path, POINTS},
};
use openpilot_cereal::log_capnp::{Desire, LaneChangeState};
use openpilot_control_policy::{corner_center::ramp, math::interp};

// The bits match corner_center.BLOCK_REASONS in ccnc-hda1.
const INPUT: u32 = 1 << 0;
const PROB: u32 = 1 << 1;
const STD: u32 = 1 << 2;
const WIDTH: u32 = 1 << 3;
const MERGE: u32 = 1 << 4;
const CORNER: u32 = 1 << 5;
const KAPPA: u32 = 1 << 6;
const MEASURED: u32 = 1 << 7;
const FOLLOW: u32 = 1 << 8;
const INWARD: u32 = 1 << 9;
const CHANGE: u32 = 1 << 10;
const DRIVER: u32 = 1 << 11;
const SIDE: u32 = 1 << 12;
const BSD: u32 = 1 << 13;
const SPEED: u32 = 1 << 14;
const STARTUP: u32 = 1 << 15;
const INACTIVE: u32 = 1 << 16;
const LANE_MODE: u32 = 1 << 17;
const MPC: u32 = 1 << 18;
const RESIDUAL: u32 = 1 << 19;
const NAN: u32 = 1 << 20;
const INVARIANT: u32 = 1 << 21;
const DT: f64 = 0.05;

#[derive(Clone, Copy, Default)]
pub(crate) struct Output {
    pub curvature: f64,
    pub gate: f64,
    pub block: u32,
}

pub(crate) fn adjacent_traffic(
    radar: openpilot_cereal::log_capnp::radar_state::Reader<'_>,
) -> Result<[bool; 2], capnp::Error> {
    let mut traffic = [false; 2];
    for (side, leads) in traffic
        .iter_mut()
        .zip([radar.get_leads_left()?, radar.get_leads_right()?])
    {
        *side = leads
            .iter()
            .any(|lead| (-5. ..=30.).contains(&lead.get_d_rel()) && lead.get_v_lead() > 2.);
    }
    Ok(traffic)
}

pub(crate) struct Input<'a> {
    pub model: &'a Model,
    pub car: &'a CarState,
    pub time: f64,
    pub blend_pct: i32,
    pub valid: bool,
    pub active: bool,
    pub lane_mode: bool,
    pub mpc_ok: bool,
    pub atc_active: bool,
    pub measured: f64,
    /// Left and right moving traffic in [-5, 30] m. None means unknown.
    pub side_traffic: Option<[bool; 2]>,
    pub custom_delay: f64,
    pub smooth: f64,
    pub live_delay: Option<f64>,
    pub position_std: f64,
    pub path: &'a [[f64; 3]; POINTS],
    pub planned_speed: &'a [f64; POINTS],
    pub planned_ego_speed: f64,
}

#[derive(Default)]
pub(crate) struct CornerCenter {
    last_time: Option<f64>,
    started: Option<f64>,
    width: Option<f64>,
    probability_ok: bool,
    corner_ok: bool,
    measured_ok: bool,
    clear_frames: u32,
    blocked_until: [f64; 4],
    delay: Option<f64>,
    dy: Option<[f64; POINTS]>,
    curvature: f64,
}

fn finite(values: &[f64]) -> bool {
    values.iter().all(|x| x.is_finite())
}

fn increasing(x: &[f64]) -> bool {
    x.windows(2).all(|p| p[0] < p[1])
}

fn sample(x: f64, x_points: &[f64], y_points: &[f64]) -> f64 {
    if x_points.first().is_some_and(|first| x >= *first)
        && x_points.last().is_some_and(|last| x <= *last)
    {
        interp(x, x_points, y_points).unwrap_or(f64::NAN)
    } else {
        f64::NAN
    }
}

fn lane_at(x: f64, line: &Trajectory) -> f64 {
    sample(x, &line.x, &line.y)
}

fn weight(v: f64, lo: f64, hi: f64) -> f64 {
    ((v - lo) / (hi - lo)).clamp(0., 1.)
}

fn mark(mask: &mut u32, bit: u32, blocked: bool) {
    if blocked {
        *mask |= bit;
    }
}

/// Second derivative of the least squares quadratic over the finite 2.5 m samples.
fn curve(values: [f64; 17]) -> Option<f64> {
    let points: Vec<_> = values
        .into_iter()
        .enumerate()
        .filter_map(|(i, y)| y.is_finite().then_some((i as f64 * 2.5, y)))
        .collect();
    if points.len() < 4 {
        return None;
    }
    let mean = points.iter().map(|(x, _)| x).sum::<f64>() / points.len() as f64;
    let variance = points.iter().map(|(x, _)| (x - mean).powi(2)).sum::<f64>();
    let skew = points.iter().map(|(x, _)| (x - mean).powi(3)).sum::<f64>() / variance;
    let (numerator, denominator) = points.iter().fold((0., 0.), |(n, d), (x, y)| {
        let x = x - mean;
        let quadratic = x * x - variance / points.len() as f64 - skew * x;
        (n + quadratic * y, d + quadratic * quadratic)
    });
    Some(2. * numerator / denominator)
}

fn model_accel(model: &Model) -> Option<f64> {
    let t = &model.position.t;
    let vx = &model.velocity.x;
    let vy = &model.velocity.y;
    let rate = &model.orientation_rate.z;
    if [t, vx, vy, rate]
        .iter()
        .any(|v| v.len() != POINTS || !finite(v))
        || !increasing(t)
    {
        return None;
    }
    let mean = |start, end| {
        let (sum, count) = (0..POINTS)
            .filter(|i| (start..=end).contains(&t[*i]))
            .fold((0., 0), |(sum, count), i| {
                (sum + vx[i].hypot(vy[i]) * rate[i], count + 1)
            });
        (count > 0).then(|| sum / f64::from(count))
    };
    let a = mean(0.3, 1.)?;
    let b = mean(1., 1.8)?;
    Some(if a * b > 0. {
        if a.abs() > b.abs() {
            a
        } else {
            b
        }
    } else {
        0.
    })
}

struct Geometry<'a> {
    x: &'a [f64],
    y: &'a [f64],
    left: &'a Trajectory,
    right: &'a Trajectory,
}

impl<'a> Geometry<'a> {
    fn new(model: &'a Model) -> Option<Self> {
        let x = &model.position.x;
        let y = &model.position.y;
        if x.len() != POINTS || y.len() != POINTS || model.lane_lines.len() < 4 {
            return None;
        }
        let n = x.iter().position(|x| *x > 55.).map_or(POINTS, |i| i + 1);
        let x = &x[..n];
        let y = &y[..n];
        let left = &model.lane_lines[1];
        let right = &model.lane_lines[2];
        if !finite(x)
            || !finite(y)
            || !increasing(x)
            || x.last()? < &25.
            || [left, right].iter().any(|line| {
                line.x.len() < 2
                    || line.x.len() != line.y.len()
                    || !finite(&line.x)
                    || !finite(&line.y)
                    || !increasing(&line.x)
            })
        {
            return None;
        }
        Some(Self { x, y, left, right })
    }

    fn center(&self, x: f64) -> f64 {
        (lane_at(x, self.left) + lane_at(x, self.right)) * 0.5
    }

    fn normal_width(&self, x: f64) -> f64 {
        let behind = (x - 1.).max(0.);
        let yaw = (self.center(x + 1.) - self.center(behind)).atan2(x + 1. - behind);
        (lane_at(x, self.right) - lane_at(x, self.left)) * yaw.cos()
    }

    fn following(&self) -> (bool, f64) {
        let mut inside = true;
        let mut bias = 0.;
        for i in 0..7 {
            let x = 10. + f64::from(i) * 2.5;
            let y = sample(x, self.x, self.y);
            let deviation = y - self.center(x);
            bias += deviation;
            inside &= deviation.abs() <= 0.8
                && y >= lane_at(x, self.left) + 0.3
                && y <= lane_at(x, self.right) - 0.3;
        }
        let lane = curve(std::array::from_fn(|i| self.center(i as f64 * 2.5)));
        let model = curve(std::array::from_fn(|i| {
            sample(i as f64 * 2.5, self.x, self.y)
        }));
        let same_direction = lane
            .zip(model)
            .is_some_and(|(l, m)| l.abs() <= 3e-4 || l * m > 0.);
        (inside && same_direction, bias / 7.)
    }
}

impl CornerCenter {
    pub fn update(&mut self, i: &Input<'_>) -> Output {
        if self
            .last_time
            .is_some_and(|t| !(0. ..=0.2).contains(&(i.time - t)) || t == i.time)
        {
            *self = Self::default();
        }
        self.last_time = Some(i.time);
        let start = *self.started.get_or_insert(i.time);
        let time = i.time;
        let change = i.model.meta.desire != Desire::None
            || i.model.meta.lane_change_state != LaneChangeState::Off
            || i.car.left_blinker
            || i.car.right_blinker;
        let probable_change = i
            .model
            .meta
            .desire_state
            .get(3..5)
            .is_some_and(|values| values.iter().any(|v| *v >= 0.1));
        for (until, (active, hold)) in self.blocked_until.iter_mut().zip([
            (change || probable_change || i.atc_active, 1.),
            (i.car.steering_pressed, 0.5),
            (i.car.left_blindspot, 0.5),
            (i.car.right_blindspot, 0.5),
        ]) {
            if active {
                *until = time + hold;
            }
        }
        let mut block = 0;
        mark(&mut block, CHANGE, time < self.blocked_until[0]);
        mark(&mut block, DRIVER, time < self.blocked_until[1]);
        mark(&mut block, STARTUP, time - start < 0.5);
        mark(&mut block, INACTIVE, !i.active);
        mark(&mut block, LANE_MODE, i.lane_mode);
        mark(&mut block, MPC, !i.mpc_ok);
        if !i.mpc_ok {
            self.started = Some(time);
        }
        let speed = i.car.v_ego;
        let action_time = self.delay.unwrap_or(i.smooth) + 0.075;
        let smooth = if i.smooth > 0. {
            (i.smooth * (1. + 2. * weight(i.position_std, 0.15, 0.25))).clamp(0., 0.60)
        } else {
            0.
        };
        if i.custom_delay > 0. {
            self.delay = Some(i.custom_delay + smooth);
        } else if let Some(delay) = i.live_delay {
            self.delay = Some(delay + smooth);
        }

        let geometry = Geometry::new(i.model);
        let accel = model_accel(i.model).filter(|a| a.is_finite());
        let side = i.side_traffic;
        let probs = i.model.lane_line_probs.get(..4).filter(|p| finite(p));
        let stds = i.model.lane_line_stds.get(..4).filter(|s| finite(s));
        let mut gate = 0.;
        let mut target = 0.;
        let mut displacement = self.dy.take().unwrap_or([0.; POINTS]);
        if let (Some(g), Some(a), Some(traffic), Some(probs), Some(stds)) =
            (geometry, accel, side, probs, stds)
        {
            if i.valid && speed.is_finite() && speed > 0. && i.measured.is_finite() {
                let (value, correction) = self.correct(
                    i,
                    &g,
                    a,
                    traffic,
                    probs,
                    stds,
                    action_time,
                    change,
                    &mut block,
                    &mut displacement,
                );
                gate = value;
                target = correction;
            } else {
                block |= INPUT;
            }
        } else {
            block |= INPUT;
        }
        if block & INPUT != 0 {
            self.clear_frames = 0;
            displacement.fill(0.);
        }
        self.dy = Some(displacement);
        self.curvature = if block & (INACTIVE | NAN) != 0 {
            0.
        } else {
            ramp(self.curvature, target, speed, DT)
        };
        Output {
            curvature: self.curvature,
            gate,
            block,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn correct(
        &mut self,
        i: &Input<'_>,
        g: &Geometry<'_>,
        a: f64,
        traffic: [bool; 2],
        probs: &[f64],
        stds: &[f64],
        action_time: f64,
        change: bool,
        block: &mut u32,
        dy: &mut [f64; POINTS],
    ) -> (f64, f64) {
        let speed = i.car.v_ego;
        let sign = if a == 0. { 0. } else { a.signum() };
        let prob_min = if self.probability_ok { 0.5 } else { 0.6 };
        self.probability_ok = probs[1].min(probs[2]) >= prob_min;
        let std_weight = 1. - weight(stds[1].max(stds[2]), 0.2, 0.4);
        mark(block, PROB, !self.probability_ok);
        mark(block, STD, std_weight <= 0.);
        let widths = [0., (1.2 * speed).min(20.), (2. * speed).min(35.)].map(|x| g.normal_width(x));
        mark(block, WIDTH, !(2.5..=4.5).contains(&widths[1]));
        let mut rate = f64::NAN;
        if finite(&widths) {
            let previous = self.width.unwrap_or(widths[1]);
            let filtered = previous + DT / (0.4 + DT) * (widths[1] - previous);
            self.width = Some(filtered);
            rate = (filtered - previous) / DT;
        }
        let spread = widths.into_iter().fold(f64::NEG_INFINITY, f64::max)
            - widths.into_iter().fold(f64::INFINITY, f64::min);
        mark(block, MERGE, !(spread <= 0.5 && rate.abs() <= 0.3));
        self.corner_ok = if self.corner_ok {
            a.abs() >= 0.25
        } else {
            a.abs() > 0.30
        };
        let measured_min = if self.measured_ok { 0.15 } else { 0.20 };
        self.measured_ok = speed.powi(2) * i.measured * sign >= measured_min;
        mark(block, CORNER, !self.corner_ok || sign == 0.);
        mark(block, KAPPA, a.abs() / speed.powi(2) < 0.00055);
        mark(block, MEASURED, !self.measured_ok);
        let (inside, bias) = g.following();
        mark(block, FOLLOW, !inside);
        mark(block, INWARD, bias * sign <= 0.03);
        if sign != 0. {
            // Model y points right. Radar lists name the physical side.
            let outside = usize::from(sign < 0.);
            mark(block, SIDE, traffic[outside]);
            mark(block, BSD, i.time < self.blocked_until[2 + outside]);
        }
        let speed_weight = weight(speed * 3.6, 27., 33.);
        mark(block, SPEED, speed_weight <= 0.);
        self.clear_frames = if *block == 0 {
            self.clear_frames.saturating_add(1)
        } else {
            0
        };
        let gate = if self.clear_frames >= 3 {
            weight(a.abs(), 0.30, 0.60) * speed_weight * std_weight
        } else {
            0.
        };
        if *block & (INACTIVE | LANE_MODE | MPC | SIDE | BSD) != 0
            || i.car.steering_pressed
            || change
        {
            dy.fill(0.);
            return (gate, 0.);
        }

        let length = (speed * 2.5).max(15.);
        let blend = f64::from(i.blend_pct.clamp(0, 50)) * 0.01;
        let mut peak: f64 = 0.;
        let mut nonzero_target = false;
        let mut residual = 0.;
        for (k, value) in dy.iter_mut().enumerate() {
            let mut target = 0.;
            if k < g.x.len() {
                let x = g.x[k];
                // The displacement uses endpoint extrapolation like np.interp in the reference.
                let l = interp(x, &g.left.x, &g.left.y).unwrap_or(f64::NAN);
                let r = interp(x, &g.right.x, &g.right.y).unwrap_or(f64::NAN);
                let outward = ((g.y[k] - (l + r) * 0.5) * sign - 0.03).clamp(0., 0.4);
                let u = weight(x, 0., length);
                target = -sign
                    * gate
                    * blend
                    * outward
                    * (1. - weight(x, 40., 50.))
                    * u
                    * u
                    * (3. - 2. * u);
            }
            *value += 0.056 * (target - *value);
            if k < g.x.len() && (10. ..=25.).contains(&g.x[k]) {
                residual += *value;
            }
            peak = peak.max(value.abs());
            nonzero_target |= target != 0.;
        }
        let near_count = g.x.iter().filter(|x| (10. ..=25.).contains(*x)).count();
        if sign * residual > 1e-6 * near_count as f64 {
            *block |= RESIDUAL;
            dy.fill(0.);
        }
        if !nonzero_target && peak < 0.0005 {
            dy.fill(0.);
        }
        if dy.iter().all(|v| *v == 0.) {
            return (gate, 0.);
        }
        if !(action_time.is_finite() && action_time > 0. && length > 2.5 * speed * action_time) {
            *block |= INVARIANT;
            return (gate, 0.);
        }
        let target = curvature_delta(i, dy, action_time);
        match target {
            Some(target) if target * sign > 0. => {
                *block |= RESIDUAL;
                dy.fill(0.);
                (gate, 0.)
            }
            Some(target) => (gate, target),
            None => {
                *block |= NAN;
                dy.fill(0.);
                (gate, 0.)
            }
        }
    }
}

fn curvature_delta(i: &Input<'_>, dy: &[f64; POINTS], t: f64) -> Option<f64> {
    if !i.path.iter().all(|point| finite(point))
        || !finite(i.planned_speed)
        || !i.planned_ego_speed.is_finite()
        || !finite(dy)
    {
        return None;
    }
    let mut shifted = *i.path;
    for (point, delta) in shifted.iter_mut().zip(dy) {
        point[1] += delta;
    }
    let base = yaw_from_path(i.path, i.planned_speed).ok()?;
    let shifted = yaw_from_path(&shifted, i.planned_speed).ok()?;
    let times = &i.model.position.t;
    let speed = i.planned_ego_speed.max(1.);
    let k = |yaw: &crate::path_geometry::YawPlan| {
        interp(t, times, &yaw.yaw)
            .ok()
            .map(|psi| 2. * psi / (speed * t) - yaw.rate[0] / speed)
    };
    let result = k(&shifted)? - k(&base)?;
    result.is_finite().then_some(result)
}
