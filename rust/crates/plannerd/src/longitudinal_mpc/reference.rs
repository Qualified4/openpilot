//! Layer one of the two-layer ACC: one reference path for the MPC to track.
//!
//! The goal is always next to the lead, `L(t) - D(u(t))`, and depends on the lead alone. How the
//! car gets there is the job of the speed limit below. Keeping clear of the lead is the job of the
//! separate boundary, which uses the unfiltered radar path.
use super::{safety_gap::SafetyGap, trajectory, TIMES};
use crate::lead::Lead;
use openpilot_control_policy::math::smoothstep;

/// Closing speed is shed at a constant rate on the way to the goal: what it takes, in this range.
const APPROACH_DECEL: [f64; 2] = [0.5, 0.8];
/// The reference may brake this hard for comfort, and up to `MAX_BRAKE` if the goal needs it.
const COMFORT_BRAKE: f64 = 1.;
const MAX_BRAKE: f64 = 4.;
/// Time in which a distance that is already missing is regained, s.
const REGAIN_TIME: f64 = 6.;
const ACCEL_FILTER: f64 = 0.2;
const ACCEL_BAND: f64 = 0.25;
/// Lead braking is taken in full from here, and in part below. A dead band would hide half of a
/// steady -0.5 m/s2 and make the car catch up later.
const BRAKE_DOUBT: f64 = 0.4;
const BRAKE_TAU: f64 = 0.2;
/// Lower limit on `aLeadTau` for a braking lead with time to spare. radarState sets zero for hard
/// braking, which says that a pulse 70 m ahead goes on until the lead stands.
const FAR_BRAKE_TAU: f64 = 0.4;
/// Time gap above the boundary at which the lower limit starts and at which it is in full, s.
const FAR_SPARE: [f64; 2] = [1.5, 3.];
/// Room missing to the boundary behind a lead that does not brake hard comes back in about this
/// time, s: the first value when the closing speed needs `REGAIN_NEED`, both when there is none.
const BOUNDARY_REGAIN: [f64; 2] = [1.2, 2.];
const REGAIN_NEED: f64 = 3.;
/// The same time right behind a car that is not faster: closer than the standstill distance and
/// this time gap, s, and in full 2 m below that.
const CLOSE_REGAIN: f64 = 0.8;
const CLOSE_GAP: f64 = 0.25;
/// Filters whose difference tells how fast a lead brakes harder, s.
const TREND_FILTER: f64 = 0.2;
const SLOW_TREND_FILTER: f64 = 0.3;
/// How far ahead a brake that gets harder is followed, in units of its lead over the trend. A slow
/// one stays below `URGENT_ACCEL` until the car brakes, too.
const HEADING_GAIN: f64 = 2.;
/// Where the lead acceleration is heading when full braking is prepared, up to 1 m/s2 more.
const URGENT_ACCEL: f64 = -2.9;
/// Braking for the stop from which it is urgent, up to 1 m/s2 more.
const URGENT_NEED: f64 = 2.5;
/// Braking for the stop from which the request may jump, up to 1 m/s2 more.
const JUMP_NEED: f64 = 3.1;
/// The same for a lead that needs it without braking any harder: as good as a step.
const NO_WAIT: f64 = 4.;
/// Time after which the acceleration of a new track tells something, s.
const NEW_TRACK: f64 = 0.3;
/// Lead braking is let go this slowly, s, unless the lead pulls away. It is taken up at once.
const LET_GO_TIME: f64 = 1.6;
/// The part of it that is let go slowly, m/s2. More would brake twice for one hard brake.
const LET_GO_LIMIT: f64 = 0.8;
/// None of it is held back with this much more room than the steady gap, m, and all of it 4 m below.
const LET_GO_ROOM: f64 = 7.;
/// Behind a lead that is losing speed the car does not close up: it may leave this much more than
/// the steady gap, m, and never more. That room is what makes the next brake of the lead a soft one.
const EXTRA_GAP: f64 = 6.;
/// The lead is losing speed if it has braked this hard, m/s2, in about the last half of `RECENT`,
/// s, and is slower than it was. The speed it had is forgotten at `FORGET`, m/s2, so that a lead
/// whose speed only wavers does not count.
const LOSING_ACCEL: f64 = -0.25;
const RECENT: f64 = 5.;
const FORGET: f64 = 0.2;
/// The room does not grow while the lead brakes harder than this, m/s2, up to 0.4 more: the car
/// would have to brake for the room as well.
const LOSING_LIMIT: f64 = -0.8;
/// Below this speed of the lead the room is given back as it slows down, m/s. Held until the lead
/// stands, all of it would go away at once.
const EXTRA_GAP_SPEED: f64 = 4.;
/// All of this is for town speeds: in full up to here and gone 5 m/s above.
const TOWN_SPEED: f64 = 12.;
/// On the road a small error to the goal is closed this much more slowly, s. The speed of a lead
/// wavers there all the time, and following that is what makes the ride restless.
const ROAD_CLOSE_TIME: f64 = 4.;
/// Closing speed for a wide gap is shed at this rate on the way back to the steady gap, m/s2.
const CHASE_SHED: f64 = 0.15;
/// A lead that brakes harder than this, m/s2, up to 0.5 more, does more than waver.
const WAVER_LIMIT: f64 = -0.6;
/// On the road nothing is added to lead braking from here on, m/s2, up to 0.5 more: it is taken in
/// full already, and more only makes the peak higher.
const DEEPENING_LIMIT: f64 = -1.8;
/// Share of a brake that gets harder which the comfort forecast adds.
const DEEPENING_GAIN: f64 = 1.5;
/// Time from a full brake request to its effect, as if the car did nothing until then, s.
const BRAKE_LAG: f64 = 0.8;
/// How much speed a lead is believed to be going to lose for each second it has been followed,
/// m/s2, on top of what it has lost so far. A track that has just appeared says little about how
/// long its braking will last, and one followed for a few seconds may go on to a stop.
const LOSS_TRUST: f64 = 20.;
const MAX_SAMPLE_GAP_NS: u64 = 500_000_000;

/// 0 in town, 1 at road speeds.
fn road(speed: f64) -> f64 {
    smoothstep((speed - TOWN_SPEED) / 5.)
}

/// Time in which a small error to a goal moving at `speed` is closed, s.
fn close_time(speed: f64) -> f64 {
    (1.7 + 0.1 * speed).min(3.5) + ROAD_CLOSE_TIME * road(speed)
}

/// Time in which the car takes up a higher speed limit, s. Short for a launch.
fn speed_up_time(speed: f64) -> f64 {
    (0.8 + 0.15 * speed).min(2.5)
}

/// How much faster than its lead the car may get by accelerating, m/s. `spare` is the distance left
/// to the goal, m. More than the small error that `close_time` closes allows more speed.
fn chase_speed(lead: f64, spare: f64) -> f64 {
    let base = 0.5 + 0.1 * lead;
    let free = (spare - base * close_time(lead)).max(0.);
    (base.powi(2) + 2. * CHASE_SHED * free).sqrt()
}

/// The lead acceleration used for the comfort forecast. Distance and speed are never filtered.
#[derive(Clone, Copy, Default)]
pub(super) struct AccelForecast {
    track: Option<(i32, u64)>,
    value: f64,
    /// Time the same radar track has been followed, s.
    age: f64,
    /// Time the same lead has been seen, by the radar or the camera, s.
    seen: f64,
    /// The highest speed it had in that time, m/s.
    top: f64,
    trend: f64,
    slow_trend: f64,
    /// 0 to 1: the lead is on its way to hard braking. It leads the measured value by the trend, as
    /// 0.1 s is worth 2 m at highway speed. A new track, such as a cut-in, starts at 0.
    pub urgent: f64,
    /// 0 to 1: at road speed behind a lead that does not brake for anything. It allows a calm plan.
    pub wavers: f64,
    /// Lead braking as the forecast takes it, let go slowly.
    held: f64,
    /// 1 while the lead brakes, then down to 0 over `RECENT`.
    memory: f64,
    /// The speed the lead had, slowly forgotten.
    peak: f64,
    /// 0 to 1: the lead is losing speed in town.
    losing: f64,
    /// How fast the request may get harder, from 0 to `NO_WAIT`. Only a stop that takes nearly all
    /// the braking there is lets it jump.
    pub jump: f64,
}

/// Braking it takes to stay behind a lead that goes on to lose `loss` of its speed at `accel`, m/s2.
/// It stops if it has no more speed than that. `idle` is the share of full braking that the car does
/// not have yet.
fn stopping_need(lead: &Lead, accel: f64, loss: f64, [speed, idle, stop]: [f64; 3]) -> f64 {
    let loss = loss.min(lead.v_lead.max(0.));
    let closing = (speed - (lead.v_lead.max(0.) - loss)).max(0.);
    let lead_brakes = loss.powi(2) / (2. * (-accel).max(0.1));
    let room = lead.d_rel + lead_brakes - stop - BRAKE_LAG * idle * closing;
    closing.powi(2) / (2. * room.max(0.1))
}

impl AccelForecast {
    /// `spare` is the time gap left above the boundary, s. The last argument holds the car's speed,
    /// the share of full braking it does not have yet, the standstill distance and the steady gap.
    pub fn update(
        &mut self,
        lead: &Lead,
        stamp: u64,
        spare: f64,
        [speed, idle, stop, gap]: [f64; 4],
    ) -> f64 {
        let raw = lead.a_lead_k;
        let elapsed = self
            .track
            .filter(|(id, _)| *id == lead.radar_track_id)
            .and_then(|(_, last)| stamp.checked_sub(last))
            .filter(|elapsed| *elapsed <= MAX_SAMPLE_GAP_NS);
        // A new lead, such as a cut-in, is believed at once. A repeated sample changes nothing.
        self.value = elapsed.map_or(raw, |elapsed| {
            let dt = elapsed as f64 * 1e-9;
            self.value + dt / (ACCEL_FILTER + dt) * (raw - self.value)
        });
        self.age = elapsed
            .filter(|_| lead.radar)
            .map_or(0., |elapsed| self.age + elapsed as f64 * 1e-9);
        self.seen = elapsed.map_or(0., |elapsed| self.seen + elapsed as f64 * 1e-9);
        self.top = elapsed.map_or(lead.v_lead, |_| self.top.max(lead.v_lead));
        self.trend = elapsed.map_or(raw, |elapsed| {
            let dt = elapsed as f64 * 1e-9;
            self.trend + dt / (TREND_FILTER + dt) * (raw - self.trend)
        });
        self.slow_trend = elapsed.map_or(raw, |elapsed| {
            let dt = elapsed as f64 * 1e-9;
            self.slow_trend + dt / (SLOW_TREND_FILTER + dt) * (self.trend - self.slow_trend)
        });
        self.wavers = road(speed) * (1. - smoothstep((WAVER_LIMIT - self.trend) / 0.5));
        let ahead = raw - self.trend;
        let heading = raw + ahead * if ahead < 0. { HEADING_GAIN } else { 1. };
        let loss = self.top - lead.v_lead + LOSS_TRUST * self.seen;
        let need = stopping_need(lead, heading, loss, [speed, idle, stop]);
        self.urgent = smoothstep(self.age / NEW_TRACK)
            * smoothstep(URGENT_ACCEL - heading)
            * (1. - far(spare))
            * smoothstep(need - URGENT_NEED);
        let closing = (speed - lead.v_lead).max(0.);
        let room = lead.d_rel - stop - BRAKE_LAG * idle * closing;
        // A lead that needs it even if it kept its speed leaves nothing to wait for.
        self.jump = smoothstep(need - JUMP_NEED)
            .max(NO_WAIT * smoothstep(closing.powi(2) / (2. * room.max(0.1)) - JUMP_NEED));
        self.track = Some((lead.radar_track_id, stamp));
        let hard = smoothstep((-raw - 1.) / 0.5);
        // Stops and launches need every bit of evidence there is.
        let slow = 1. - smoothstep((lead.v_lead - 2.) / 2.);
        let direct = hard.max(slow);
        if direct >= 1. {
            self.value = raw;
        }
        let calm = if self.value < 0. {
            let doubt = (BRAKE_DOUBT * smoothstep(spare / 0.5)).max(1e-3);
            self.value * smoothstep(-self.value / doubt)
        } else {
            (self.value - ACCEL_BAND).max(0.)
        };
        // Go along with a brake that gets harder, or the car has to catch up at the end. The two
        // filters keep noise out, which would lengthen the gap behind a steady lead.
        let deepening =
            (self.trend - self.slow_trend).min(0.) * smoothstep((-self.trend - 0.2) / 0.6);
        let extra = 1. - road(speed) * smoothstep((DEEPENING_LIMIT - raw) / 0.5);
        let taken = direct * raw + (1. - direct) * calm + DEEPENING_GAIN * extra * deepening;
        self.let_go(lead, elapsed, taken, speed, gap)
    }

    /// A lead on its way to a stop brakes in steps. Following each one lets the brake go, closes
    /// up and takes it up again. A lead that pulls away ends all of it, and so does a wide gap.
    fn let_go(
        &mut self,
        lead: &Lead,
        elapsed: Option<u64>,
        taken: f64,
        speed: f64,
        gap: f64,
    ) -> f64 {
        let raw = lead.a_lead_k;
        // 0.1 m/s2 is noise, and enough of it right after the car has slowed more than its lead.
        let leaving = raw > 0.3 || (raw > 0.15 && lead.v_lead > speed + 0.5);
        let Some(elapsed) = elapsed.filter(|_| !leaving) else {
            (self.held, self.peak) = (taken, lead.v_lead);
            (self.memory, self.losing) = (0., 0.);
            return taken;
        };
        let dt = elapsed as f64 * 1e-9;
        self.held = if taken > self.held {
            self.held + dt / (LET_GO_TIME + dt) * (taken - self.held)
        } else {
            taken
        };
        self.memory = if self.trend < LOSING_ACCEL {
            1.
        } else {
            (self.memory - dt / RECENT).max(0.)
        };
        self.peak = (self.peak - FORGET * dt).max(lead.v_lead);
        let town = 1. - road(speed);
        let slower = smoothstep((self.peak - lead.v_lead - 1.) / 1.5);
        let faster = smoothstep((lead.v_lead - speed - 1.5) / 1.5);
        let losing = town * smoothstep(2. * self.memory) * slower * (1. - faster);
        let mut change = losing - self.losing;
        if change > 0. {
            change *= 1. - smoothstep((LOSING_LIMIT - self.trend) / 0.4);
        }
        self.losing += dt / (1. + dt) * change;
        let near = 1. - smoothstep((lead.d_rel - gap - LET_GO_ROOM + 4.) / 4.);
        taken + town * self.losing * near * (self.held.max(-LET_GO_LIMIT) - taken).min(0.)
    }

    /// What to add to the gap behind the lead when it drives `speed`: nothing where it stands.
    pub fn extra_gap(&self, lead: &Lead, speed: f64) -> f64 {
        EXTRA_GAP
            * self.losing
            * (speed / lead.v_lead.max(0.1)).clamp(0., 1.)
            * smoothstep(lead.v_lead / EXTRA_GAP_SPEED)
    }
}

/// `tau`, raised for a lead that is far away: its braking counts, but not all the way to a stop.
fn far_tau(tau: f64, spare: f64) -> f64 {
    tau + far(spare) * (FAR_BRAKE_TAU - tau).max(0.)
}

/// 0 to 1 for a lead that is far away by the time gap left above the boundary.
fn far(spare: f64) -> f64 {
    smoothstep((spare - FAR_SPARE[0]) / (FAR_SPARE[1] - FAR_SPARE[0]))
}

/// Upper limit on `aLeadTau` for a braking lead. One that is nearly standing does stop.
fn brake_tau(lead: f64) -> f64 {
    BRAKE_TAU - 0.15 * (1. - smoothstep((lead - 2.) / 4.))
}

/// The lead path for comfort, with the filtered acceleration.
pub(super) fn forecast(
    lead: &Lead,
    accel: f64,
    speed: f64,
    stop: f64,
    spare: f64,
) -> [[f64; 2]; 13] {
    // radarState lets a mild brake fade within a second. The filter has already seen it last, and
    // a forecast that keeps ending it makes the car catch up with one hard brake later.
    let a_lead_tau = if accel < 0. {
        far_tau(lead.a_lead_tau.min(brake_tau(lead.v_lead)), spare)
    } else {
        lead.a_lead_tau
    };
    let lead = Lead {
        a_lead_k: accel,
        a_lead_tau,
        ..*lead
    };
    trajectory::lead(&lead, speed, stop).2
}

/// The lead path for the boundary. Distance, speed and acceleration are the radar's own.
/// `room` is the distance left to the boundary now, m, and `spare` the same as time, s.
pub(super) fn boundary_path(
    lead: &Lead,
    speed: f64,
    stop: f64,
    room: f64,
    spare: f64,
) -> [[f64; 2]; 13] {
    let mut radar = *lead;
    if lead.a_lead_k < 0. {
        radar.a_lead_tau = far_tau(lead.a_lead_tau, spare);
    }
    let mut path = trajectory::lead(&radar, speed, stop).0;
    // A car that cuts in puts the boundary behind us at once. Only a lead that brakes hard, or is
    // about to stand, is worth full braking to get the whole margin back.
    let missing = (-room).max(0.)
        * (1. - smoothstep(-lead.a_lead_k - 1.5))
        * smoothstep((lead.v_lead - 2.) / 4.);
    if missing > 0. {
        let closing = (speed - lead.v_lead).max(0.);
        let need = closing.powi(2) / (2. * (lead.d_rel - stop).max(0.5));
        let regain =
            BOUNDARY_REGAIN[0] + BOUNDARY_REGAIN[1] * (1. - smoothstep(need / REGAIN_NEED));
        // There is no comfort in staying right behind a car. Go on until the gap opens.
        let close = smoothstep((stop + CLOSE_GAP * speed - lead.d_rel) / 2.)
            * smoothstep((speed - lead.v_lead + 0.5) / 0.5);
        let regain = regain + close * (CLOSE_REGAIN - regain);
        for (row, time) in path.iter_mut().zip(TIMES) {
            // Flat at the start, so that the braking builds up.
            row[0] += missing * (-(time / regain).powi(2)).exp();
        }
    }
    path
}

/// Matched-speed distance to a lead moving at `speed`. The car's own speed is not an input.
pub(super) fn steady_gap(setting: SafetyGap, speed: f64, stop: f64) -> f64 {
    let speed = speed.max(0.);
    stop + setting.following_profile(speed).following(speed) * speed
}

/// Places the car should be at, one per node, and the speed of whatever sets them.
#[derive(Clone, Copy, Debug)]
pub(super) struct Goal {
    pub x: [f64; 13],
    v: [f64; 13],
    /// The last place to stop at, whatever distance is still missing now.
    last: [f64; 13],
}

impl Goal {
    pub fn lead(path: &[[f64; 2]; 13], stop: f64, gap: impl Fn(f64) -> f64) -> Self {
        Self {
            x: path.map(|[x, speed]| x - gap(speed)),
            v: path.map(|[_, speed]| speed),
            last: path.map(|[x, _]| x - stop),
        }
    }

    pub fn stop_line(x: f64) -> Self {
        Self {
            x: [x; 13],
            v: [0.; 13],
            last: [x; 13],
        }
    }

    /// The way back to a goal the car is already past: regain the distance over time.
    fn eased(mut self) -> Self {
        let missing = (-self.x[0]).max(0.);
        for (i, x) in self.x.iter_mut().enumerate() {
            let eased = *x + missing * (-TIMES[i] / REGAIN_TIME).exp();
            *x = eased.min(self.last[i]).max(*x);
        }
        self
    }

    /// Highest speed at `time` and `x` that still meets every later node by shedding speed at
    /// `decel`: `u + sqrt(2 b e)`, and linear in the error `e` close to the goal.
    fn speed_limit(&self, time: f64, x: f64, decel: f64) -> f64 {
        (0..13)
            .filter(|i| TIMES[*i] >= time)
            .map(|i| {
                let left = TIMES[i] - time;
                let error = self.x[i] - self.v[i] * left - x;
                let close = close_time(self.v[i]);
                let span = left.max(close).max((2. * error.max(0.) / decel).sqrt());
                self.v[i] + error / span + 0.5 * decel * (span - close)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Constant braking that meets the goal from `speed`, m/s2.
    fn braking_need(&self, speed: f64) -> f64 {
        (0..13)
            .map(|i| {
                let span = TIMES[i].max(2.5);
                let error = self.x[i] - self.v[i] * TIMES[i];
                2. * (speed - self.v[i] - error / span) / span
            })
            .fold(0., f64::max)
    }
}

pub(super) struct Bounds {
    pub cruise: f64,
    pub minimum_accel: f64,
    pub maximum_accel: f64,
}

#[derive(Debug)]
pub(super) struct Path {
    pub x: [f64; 13],
    pub v: [f64; 13],
    /// Index of the goal that sets the speed now, or `None` for the cruise speed.
    pub source: Option<usize>,
}

/// Roll the car forward from its present speed under the speed limits. The corners stay in: the
/// MPC is the only smoother.
pub(super) fn path(speed: f64, goals: [Option<Goal>; 3], bounds: &Bounds) -> Path {
    const STEP: f64 = 0.1;
    let goals = goals.map(|goal| goal.map(Goal::eased));
    let need = goals
        .iter()
        .flatten()
        .map(|goal| goal.braking_need(speed))
        .fold(0., f64::max);
    let approach = need.clamp(APPROACH_DECEL[0], APPROACH_DECEL[1]);
    let brake = need.clamp(COMFORT_BRAKE, MAX_BRAKE);
    let coast = ((speed - bounds.cruise) / 3.).clamp(0.3, (-bounds.minimum_accel).max(0.3));
    let limit = |time: f64, x: f64| {
        let mut best = (bounds.cruise.max(speed - coast * time), None);
        for (index, goal) in goals.iter().enumerate() {
            if let Some(value) = goal.map(|goal| goal.speed_limit(time, x, approach)) {
                if value < best.0 {
                    best = (value, Some(index));
                }
            }
        }
        best
    };
    let mut out = Path {
        x: [0.; 13],
        v: [speed; 13],
        source: limit(0., 0.).1,
    };
    let (mut x, mut v) = (0., speed);
    for i in 1..13 {
        let span = TIMES[i] - TIMES[i - 1];
        let steps = (span / STEP).ceil();
        let dt = span / steps;
        for step in 1..=steps as u32 {
            let time = (TIMES[i - 1] + dt * f64::from(step)).min(TIMES[i]);
            let (target, source) = limit(time, x + v * dt);
            let next = if target > v {
                // Behind a lead, speed up with it and close the rest gently.
                let (wanted, lead_accel) =
                    source
                        .and_then(|index| goals[index])
                        .map_or((target, 0.), |goal| {
                            let lead = goal.v[i];
                            let spare = goal.x[i] - lead * (TIMES[i] - time) - x;
                            (
                                target.min(lead + chase_speed(lead, spare)),
                                ((lead - goal.v[i - 1]) / span).max(0.),
                            )
                        });
                let accel = lead_accel + (wanted - v) / speed_up_time(v);
                v + accel.clamp(0., bounds.maximum_accel.max(0.)) * dt
            } else {
                target.max(v - brake * dt)
            };
            let next = next.min(v + bounds.maximum_accel * dt).max(0.);
            x += 0.5 * (v + next) * dt;
            v = next;
        }
        out.x[i] = x;
        out.v[i] = v;
    }
    out
}

/// `x + v delay + v^2/(2 b) + margin <= L + u^2/(2 b)`, on the unfiltered lead path.
#[derive(Clone, Copy)]
pub(super) struct Boundary {
    pub delay: f64,
    pub decel: f64,
    pub margin: f64,
}

impl Boundary {
    pub fn new(stop: f64) -> Self {
        Self {
            delay: 0.35,
            decel: 4.,
            margin: stop,
        }
    }

    /// Reaction time to plan with. Longer near a stop, where the car creeps on for a moment, and
    /// for a lead that starts to brake hard, where card and the brakes take about 0.5 s more.
    pub fn planning_delay(&self, speed: f64, urgent: f64) -> f64 {
        self.delay + 0.6 * (1. - smoothstep(speed / 4.)) + 0.5 * urgent
    }

    pub fn obstacle(&self, [position, speed]: [f64; 2]) -> f64 {
        position + speed.powi(2) / (2. * self.decel)
    }

    pub fn distance(&self, speed: f64) -> f64 {
        speed * self.delay + speed.powi(2) / (2. * self.decel) + self.margin
    }
}

/// What layer one decided in this cycle, for logs and tests.
#[derive(Clone, Copy, Debug, Default)]
pub struct Diagnostics {
    /// Distance the goal keeps to the first lead now, m.
    pub goal_gap: f64,
    /// Smallest room to the boundary over the first 5 s of the solved plan, m.
    pub safety_margin: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    const STOP: f64 = 3.5;
    const CAR: [f64; 4] = [15., 1., STOP, 20.];
    const OPEN: Bounds = Bounds {
        cruise: 25.,
        minimum_accel: -2.,
        maximum_accel: 1.6,
    };

    fn setting(lead_decel: f64) -> SafetyGap {
        SafetyGap::update(lead_decel, 0.05, 2.4, 0., &mut None).unwrap()
    }

    fn lead(distance: f64, speed: f64, accel: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: distance,
            v_lead: speed,
            a_lead_k: accel,
            a_lead_tau: 1.5,
            ..Lead::default()
        }
    }

    fn goal(distance: f64, speed: f64, accel: f64, ego: f64) -> Goal {
        let path = forecast(&lead(distance, speed, accel), accel, ego, STOP, 1.);
        Goal::lead(&path, STOP, |u| steady_gap(setting(4.25), u, STOP))
    }

    #[test]
    fn the_goal_stays_next_to_the_lead_however_fast_the_car_arrives() {
        for ego in [10., 15., 25.] {
            let goal = goal(60., 10., 0., ego);
            assert!((60. - goal.x[0] - (STOP + 0.8 * 10.)).abs() < 1e-9, "{ego}");
        }
        // Matched-speed gaps of the four settings, unchanged from the one-layer plan.
        let gaps = crate::following::LEAD_DECELS.map(|d| steady_gap(setting(d), 20., STOP));
        assert!(gaps.windows(2).all(|pair| pair[0] < pair[1]));
        assert_eq!(steady_gap(setting(8.), 0., STOP), STOP);
    }

    #[test]
    fn a_matched_car_at_its_goal_keeps_its_speed() {
        for speed in [3., 10., 25.] {
            let gap = steady_gap(setting(4.25), speed, STOP);
            let path = path(
                speed,
                [Some(goal(gap, speed, 0., speed)), None, None],
                &OPEN,
            );
            assert!(path.v.iter().all(|v| (v - speed).abs() < 1e-6), "{path:?}");
        }
    }

    #[test]
    fn the_reference_stops_at_the_stop_distance_and_never_reverses() {
        for speed in [2_f64, 8., 15.] {
            let distance = STOP + speed.powi(2) + 5.;
            let path = path(
                speed,
                [Some(goal(distance, 0., 0., speed)), None, None],
                &OPEN,
            );
            assert!(path.x[12] <= distance - STOP + 1e-6);
            assert!(path.v.iter().all(|v| *v >= 0.));
            assert!(path.x.windows(2).all(|pair| pair[0] <= pair[1]));
        }
    }

    #[test]
    fn a_wide_gap_is_closed_faster_and_a_small_error_as_before() {
        for lead in [0., 5., 12.7, 22., 30.] {
            let base = 0.5 + 0.1 * lead;
            let near = base * close_time(lead);
            // A missing distance and all errors up to the limit change nothing.
            for spare in [-5., 0., 0.5 * near, near] {
                assert_eq!(chase_speed(lead, spare), base);
            }
            // From there the speed rises without a step, and is shed at a constant rate.
            assert!(chase_speed(lead, near + 0.01) - base < 0.01);
            for free in [5., 20., 60.] {
                let speed = chase_speed(lead, near + free);
                assert!(speed > base);
                assert!((speed.powi(2) - base.powi(2) - 2. * CHASE_SHED * free).abs() < 1e-9);
            }
        }
        // 35 m behind the goal the car speeds up more than it may 5 m behind it.
        let after = |spare: f64| {
            let gap = steady_gap(setting(4.25), 12.7, STOP) + spare;
            path(14., [Some(goal(gap, 12.7, 0., 14.)), None, None], &OPEN).v[8]
        };
        assert!(after(35.) > after(5.) + 1., "{} {}", after(35.), after(5.));
    }

    #[test]
    fn a_missing_distance_is_regained_without_a_hard_brake() {
        let gap = steady_gap(setting(4.25), 20., STOP);
        let path = path(20., [Some(goal(gap - 6., 20., 0., 20.)), None, None], &OPEN);
        let hardest = (1..13)
            .map(|i| (path.v[i] - path.v[i - 1]) / (TIMES[i] - TIMES[i - 1]))
            .fold(0., f64::min);
        assert!(path.v[8] < 20.);
        assert!(hardest >= -COMFORT_BRAKE - 1e-9);
    }

    #[test]
    fn the_nearest_of_two_leads_a_stop_line_and_cruise_sets_the_speed() {
        let far = goal(80., 15., 0., 15.);
        let near = goal(12., 8., 0., 15.);
        let line = Goal::stop_line(20.);
        assert_eq!(
            path(15., [Some(far), Some(near), None], &OPEN).source,
            Some(1)
        );
        assert_eq!(
            path(8., [Some(far), None, Some(line)], &OPEN).source,
            Some(2)
        );
        assert_eq!(path(25., [None; 3], &OPEN).source, None);
    }

    #[test]
    fn small_wobble_is_ignored_and_hard_braking_is_not_delayed() {
        let mut filter = AccelForecast::default();
        let mut run = |accel, tick: u64, spare| {
            filter.update(&lead(20., 15., accel), tick * 50_000_000, spare, CAR)
        };
        // The first sample of a track is taken as it is.
        run(0., 1, 1.);
        for tick in 2..100 {
            let wobble = if tick % 2 == 0 { 0.2 } else { -0.2 };
            assert!(run(wobble, tick, 1.).abs() < 0.01);
        }
        // A sudden one counts for a little more.
        assert!((-2.5..=-2.).contains(&run(-2., 100, 1.)));
        // A steady mild brake is taken in full, or the car would have to catch up. In town the
        // harder one before it is let go slowly, so this is at road speed.
        let mut run = |accel, tick: u64, spare| {
            let car = [TOWN_SPEED + 5., 1., STOP, 25.];
            filter.update(&lead(20., 15., accel), tick * 50_000_000, spare, car)
        };
        for tick in 101..150 {
            run(-0.5, tick, 1.);
        }
        assert!((run(-0.5, 150, 1.) + 0.5).abs() < 1e-3);
        // With no spare room even a mild brake counts in full once the filter has settled.
        for tick in 151..200 {
            run(-0.2, tick, 0.);
        }
        assert!((run(-0.2, 200, 0.) + 0.2).abs() < 1e-3);
    }

    #[test]
    fn a_new_track_or_a_stopping_lead_uses_the_measured_acceleration() {
        let mut filter = AccelForecast::default();
        filter.update(&lead(20., 15., 0.), 50_000_000, 1., CAR);
        let mut other = lead(12., 15., -0.8);
        other.radar_track_id = 9;
        let seen = filter.update(&other, 100_000_000, 0., CAR);
        assert!((seen + 0.8).abs() < 1e-9);
        assert_eq!(
            filter.update(&lead(6., 1.5, -0.4), 150_000_000, 1., CAR),
            -0.4
        );
        assert_eq!(
            filter.update(&lead(6., 1.5, 0.4), 200_000_000, 1., CAR),
            0.4
        );
    }

    #[test]
    fn far_braking_counts_but_does_not_last_to_a_stop() {
        // Hard braking 70 m ahead, as radarState reports it.
        let mut pulse = lead(70., 12., -2.);
        pulse.a_lead_tau = 0.;
        let final_speed = |spare| {
            [
                forecast(&pulse, -2., 13., STOP, spare)[12][1],
                boundary_path(&pulse, 13., STOP, 13. * spare, spare)[12][1],
            ]
        };
        // Close to the boundary the lead is still expected to stop.
        assert!(final_speed(1.).iter().all(|speed| *speed < 1.));
        assert!(final_speed(4.)
            .iter()
            .all(|speed| (6. ..10.).contains(speed)));
        // What the radar says about now is never touched.
        assert_eq!(boundary_path(&pulse, 13., STOP, 52., 4.)[0], [70., 12.]);
        // A lead that speeds up is left alone.
        pulse.a_lead_k = 1.;
        assert_eq!(
            boundary_path(&pulse, 13., STOP, 52., 4.),
            boundary_path(&pulse, 13., STOP, 13., 1.)
        );
    }

    #[test]
    fn a_cut_in_gets_the_margin_back_over_time_but_a_braking_lead_does_not() {
        let boundary = Boundary::new(STOP);
        let short = |accel, speed, node: usize| {
            let lead = lead(16., speed, accel);
            let room = boundary.obstacle([16., speed]) - boundary.distance(15.);
            assert!(room < 0.);
            let path = boundary_path(&lead, 15., STOP, room, room / 15.);
            let raw = trajectory::lead(&lead, 15., STOP).0;
            (path[node][0] - raw[node][0]) / -room
        };
        assert!((short(0., 10., 0) - 1.).abs() < 1e-9);
        assert!((0. ..0.1).contains(&short(0., 10., 11)));
        assert_eq!(short(-3., 10., 0), 0.);
        assert_eq!(short(0., 1.5, 0), 0.);
        // With room left nothing is added.
        let clear = lead(60., 10., 0.);
        assert_eq!(
            boundary_path(&clear, 15., STOP, 40., 2.7),
            trajectory::lead(&clear, 15., STOP).0
        );
    }

    #[test]
    fn only_a_followed_lead_on_its_way_to_hard_braking_is_urgent() {
        let run = |filter: &mut AccelForecast, accel: f64, spare: f64| {
            let stamp = filter.track.map_or(0, |(_, last)| last) + 50_000_000;
            filter.update(&lead(22., 20., accel), stamp, spare, [21., 1., STOP, 27.]);
            filter.urgent
        };
        let mut followed = AccelForecast::default();
        for _ in 0..60 {
            assert_eq!(run(&mut followed, 0., 0.7), 0.);
        }
        let mut other = followed;
        // A brake that deepens slowly is left to the normal plan.
        for step in 0..14 {
            assert!(run(&mut other, -0.12 * f64::from(step), 0.7) < 0.1);
            assert_eq!(other.jump, 0.);
        }
        let mut far_away = followed;
        // One that deepens fast is seen before the lead itself has reached -2 m/s2.
        run(&mut followed, -1.1, 0.7);
        assert!(run(&mut followed, -1.9, 0.7) > 0.5);
        assert!(followed.jump > 0.5);
        assert!(stopping_need(&lead(60., 20., -4.), -4., 20., [21., 1., STOP]) < URGENT_NEED);
        run(&mut far_away, -1.1, 4.);
        assert_eq!(run(&mut far_away, -1.9, 4.), 0.);
        // A car that has just cut in.
        let mut new = AccelForecast::default();
        assert_eq!(run(&mut new, -4., 0.7), 0.);
        // It is believed when it has been followed for less than a second.
        for _ in 0..15 {
            run(&mut new, -4., 0.7);
        }
        assert!(new.urgent > 0.9);
    }

    #[test]
    fn a_standing_car_that_appears_close_may_make_the_request_jump() {
        let jump = |distance: f64, speed: f64| {
            let mut filter = AccelForecast::default();
            filter.update(&lead(distance, speed, 0.), 1, 1., [20., 1., STOP, 26.]);
            filter.jump
        };
        assert_eq!(jump(50., 0.), NO_WAIT);
        // A car that cuts in and only drives slower does not.
        assert_eq!(jump(40., 10.), 0.);
    }

    #[test]
    fn a_short_brake_of_a_new_lead_does_not_make_the_request_jump() {
        // The lead drives 22 m/s 13 m ahead, slightly slower than the car, and brakes at -3.
        let car = [22.5, 1., STOP, 22.];
        let after = |ticks: u64, radar: bool| {
            let mut filter = AccelForecast::default();
            let mut car_ahead = lead(13., 22., 0.);
            car_ahead.radar = radar;
            for tick in 0..ticks {
                filter.update(&car_ahead, tick * 50_000_000, 0.3, car);
            }
            car_ahead.a_lead_k = -3.;
            car_ahead.v_lead = 21.7;
            filter.update(&car_ahead, ticks * 50_000_000, 0.3, car);
            filter.jump
        };
        for radar in [true, false] {
            assert_eq!(after(0, radar), 0.);
            assert_eq!(after(4, radar), 0.);
            // Followed for a while, the same brake may go on to a stop.
            assert_eq!(after(100, radar), 1.);
        }
        // A lead that can lose all its speed is taken to a stop, as is one that already stands.
        let need = |speed, loss| stopping_need(&lead(30., speed, -4.), -4., loss, [20., 1., STOP]);
        assert_eq!(need(18., 18.), need(18., 99.));
        assert_eq!(need(0., 0.), need(0., 99.));
        assert!(need(18., 4.) < 0.5 * need(18., 18.));
    }

    #[test]
    fn a_deepening_brake_is_followed_but_noise_is_not() {
        let run = |filter: &mut AccelForecast, accel: f64| {
            let stamp = filter.track.map_or(0, |(_, last)| last) + 50_000_000;
            filter.update(&lead(20., 12., accel), stamp, 0.7, CAR)
        };
        let mut deepening = AccelForecast::default();
        let mut last = 0.;
        for step in 0..35 {
            last = run(&mut deepening, -0.05 * f64::from(step));
        }
        // 1 m/s3 is 0.3 m/s2 between the two filters.
        assert!((last + 1.7 + 0.3 * DEEPENING_GAIN).abs() < 0.05, "{last}");
        for _ in 0..60 {
            last = run(&mut deepening, -1.7);
        }
        assert!((last + 1.7).abs() < 0.01);
        let mut noisy = AccelForecast::default();
        for step in 0..200 {
            let accel = [0.3, -0.3, 0.1, -0.2][step % 4];
            assert!(run(&mut noisy, accel).abs() < 0.05);
        }
    }

    /// Feeds a lead 14 m ahead that brakes from 14 to 9 m/s, then keeps its speed or not.
    fn slowed() -> AccelForecast {
        let mut filter = AccelForecast::default();
        for tick in 0..100 {
            follow(&mut filter, 14., 14. - 0.05 * f64::from(tick), -0.7);
        }
        filter
    }

    fn follow(filter: &mut AccelForecast, distance: f64, speed: f64, accel: f64) -> f64 {
        let stamp = filter.track.map_or(0, |(_, last)| last) + 50_000_000;
        let car = [10., 1., STOP, 13.];
        filter.update(&lead(distance, speed, accel), stamp, 0.7, car)
    }

    #[test]
    fn a_brake_in_steps_is_let_go_slowly_unless_the_lead_pulls_away() {
        // Harder braking counts at once.
        let mut filter = slowed();
        assert!(follow(&mut filter, 14., 9., -2.) <= -2.);
        // A pause: part of it is still there after a second, and nothing in the end.
        let mut filter = slowed();
        let mut taken = 0.;
        for _ in 0..20 {
            taken = follow(&mut filter, 14., 9., 0.);
        }
        assert!((-0.6..-0.3).contains(&taken), "{taken}");
        for _ in 0..200 {
            taken = follow(&mut filter, 14., 9., 0.);
        }
        assert!(taken > -0.02 && filter.losing < 0.02);
        // The lead speeds up, or is faster and gains speed, or is another one.
        for (speed, accel) in [(9., 0.35), (10.6, 0.2)] {
            let mut filter = slowed();
            // Only the filter for noise is left, as if nothing had been held.
            let taken = follow(&mut filter, 14., speed, accel);
            assert_eq!((filter.held, filter.losing), (taken, 0.));
        }
        let mut filter = slowed();
        let mut other = lead(14., 9., 0.);
        other.radar_track_id = 9;
        assert_eq!(filter.update(&other, 9_000_000_000, 0.7, CAR), 0.);
        assert_eq!(filter.losing, 0.);
    }

    #[test]
    fn no_brake_is_held_and_no_room_is_added_beyond_a_fixed_distance() {
        let after = |distance| {
            let mut filter = slowed();
            (0..10).fold(0., |_, _| follow(&mut filter, distance, 9., 0.))
        };
        // The steady gap is 13 m.
        let free = after(40.);
        assert_eq!(after(13. + LET_GO_ROOM), free);
        assert!(after(14.) < free - 0.1);
        // The room has a limit however long the lead brakes, and is gone where the lead stands.
        let filter = slowed();
        let ahead = lead(14., 9., -1.);
        assert!(filter.extra_gap(&ahead, 9.) > 0.9 * EXTRA_GAP);
        assert!(filter.extra_gap(&ahead, 20.) <= EXTRA_GAP);
        assert_eq!(filter.extra_gap(&ahead, 0.), 0.);
    }

    #[test]
    fn the_room_is_given_back_while_the_lead_comes_to_a_stop() {
        let filter = slowed();
        let room = |speed: f64| filter.extra_gap(&lead(14., speed, -1.), speed);
        let full = EXTRA_GAP * filter.losing;
        // At and above the limit nothing is taken off.
        for speed in [EXTRA_GAP_SPEED, 9., 30.] {
            assert_eq!(room(speed), full);
        }
        // Below it the room shrinks all the way, in steps small enough for a noisy speed.
        let mut last = full;
        for tick in (0..400).rev() {
            let next = room(f64::from(tick) * 0.01);
            assert!(next < last && last - next < 0.004 * EXTRA_GAP, "{tick}");
            last = next;
        }
        assert!(room(0.15) < 0.03);
        assert_eq!(room(0.), 0.);
        assert_eq!(room(-0.3), 0.);
    }

    #[test]
    fn a_hard_brake_adds_no_room() {
        let mut filter = AccelForecast::default();
        for tick in 0..100 {
            follow(&mut filter, 20., 14. - 0.1 * f64::from(tick), -2.);
        }
        assert_eq!(filter.losing, 0.);
        // Room that is there already stays.
        let mut filter = slowed();
        let before = filter.losing;
        follow(&mut filter, 14., 9., -2.);
        assert!(filter.losing > 0.9 * before);
    }

    #[test]
    fn a_wavering_lead_on_the_road_is_followed_calmly() {
        let feed = |speed: f64, accel: f64| {
            let mut filter = AccelForecast::default();
            let mut taken = 0.;
            for tick in 1..60 {
                let car = [speed, 1., STOP, 25.];
                let lead = lead(25., speed, accel);
                taken = filter.update(&lead, tick * 50_000_000, 1., car);
            }
            (filter.wavers, taken)
        };
        assert_eq!(feed(22., -0.4).0, 1.);
        assert_eq!(feed(22., -1.2).0, 0.);
        assert_eq!(feed(12., -0.4).0, 0.);
        assert!((feed(22., -2.5).1 + 2.5).abs() < 1e-3);
        assert_eq!(close_time(22.) - 3.5, ROAD_CLOSE_TIME);
        assert!((close_time(12.) - 2.9).abs() < 1e-9);
    }

    #[test]
    fn the_margin_right_behind_a_car_comes_back_soon() {
        let boundary = Boundary::new(STOP);
        // Share of the missing margin that is still granted after 1 s.
        let granted = |distance, speed| {
            let lead = lead(distance, speed, 0.);
            let room = boundary.obstacle([distance, speed]) - boundary.distance(11.);
            let path = boundary_path(&lead, 11., STOP, room, room / 11.);
            let raw = trajectory::lead(&lead, 11., STOP).0;
            let node = TIMES.iter().position(|time| *time >= 1.).unwrap();
            (path[node][0] - raw[node][0]) / -room
        };
        assert!(granted(3., 9.7) < 0.3);
        assert!(granted(8., 9.7) > 0.8);
        // Once the gap opens there is no hurry.
        assert!(granted(3., 11.6) > 0.8);
    }

    #[test]
    fn a_lead_whose_speed_wavers_is_followed_as_before() {
        let mut filter = AccelForecast::default();
        for tick in 0..600 {
            let phase = f64::from(tick) * 0.05 * 0.4 * std::f64::consts::PI;
            let speed = 11. - 0.48 * phase.cos();
            follow(&mut filter, 16., speed, 0.6 * phase.sin());
            assert!(filter.losing < 0.02, "{tick} {}", filter.losing);
        }
    }

    #[test]
    fn a_repeated_sample_does_not_move_the_filter() {
        let mut filter = AccelForecast::default();
        filter.update(&lead(20., 15., 0.), 50_000_000, 1., CAR);
        filter.update(&lead(20., 15., -0.9), 100_000_000, 0., CAR);
        let value = filter.value;
        filter.update(&lead(20., 15., -0.9), 100_000_000, 0., CAR);
        assert_eq!(filter.value, value);
    }

    #[test]
    fn the_goal_is_outside_the_boundary_at_every_speed_and_setting() {
        let boundary = Boundary::new(STOP);
        for speed in 0..40 {
            let speed = f64::from(speed);
            let gap = steady_gap(setting(4.25), speed, STOP);
            assert!(boundary.obstacle([gap, speed]) >= boundary.distance(speed));
        }
    }
}
