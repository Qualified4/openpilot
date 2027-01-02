//! Everything the car may have to follow or stop for, as one list. The lowest wanted speed wins.
use super::{
    estimate::{Target, DEAD_TIME},
    law::Law,
    solve::{State, Wanted, NODES, STEP},
    spacing, Source, Tuning,
};
use openpilot_control_policy::math::smoothstep;
use serde::{Deserialize, Serialize};

/// A leader and the gap wanted behind it, or a line to stop at.
#[derive(Clone, Copy, Debug)]
pub(super) struct Goal {
    pub source: Source,
    law: Law,
    /// Additional acceleration allowed to follow this lead, m/s2.
    allowance: f64,
    /// Position the car may reach and the goal's speed, per node.
    nodes: [[f64; 2]; NODES],
    /// Metres left to that position now.
    pub room: f64,
    pub wanted_gap: f64,
}

/// What the driver's settings make of the gap behind a lead.
#[derive(Clone, Copy, Debug)]
pub(super) struct Gap {
    pub level: usize,
    /// Following time that HDP gives away, s.
    pub elastic: f64,
    /// Metres still missing that open up by coasting only.
    pub short: f64,
}

impl Gap {
    pub fn behind(&self, speed: f64) -> f64 {
        let full = spacing::gap(self.level, speed);
        let least = spacing::gap(self.level.saturating_sub(1), speed).min(full);
        (full - self.elastic * speed).max(least) - self.short
    }
}

impl Goal {
    /// `credit`: room granted for a lane change, per node.
    pub fn lead(
        source: Source,
        lead: &Target,
        trend: f64,
        gap: Gap,
        credit: &[f64; NODES],
        start: State,
        tuning: Tuning,
    ) -> Self {
        let mut nodes = lead.path(DEAD_TIME);
        let wanted_gap = gap.behind(lead.speed);
        let room = lead.gap - wanted_gap;
        let relative_room = room / wanted_gap.max(1.);
        // A sustained opening needs less evidence from a single frame. When
        // close and rolling, reject small speed changes and brief surges.
        let rolling = smoothstep((start[1] - 2.) / 4.);
        let short = smoothstep((1. - room) / 1.5);
        let away = smoothstep(relative_room / 0.35);
        let sustained = away * smoothstep((trend - 0.25) / 0.35);
        let threshold = 0.3 + 0.9 * rolling * short;
        let accel = lead.accel.min(lead.raw[2]).clamp(0., 2.);
        let opening = lead.speed - start[1];
        // A sustained trend lets a smaller current acceleration count fully.
        let confirmed =
            smoothstep((accel - threshold * (1. - sustained)) / (0.6 - 0.35 * sustained))
                * smoothstep((opening - 0.5 * rolling * (1. - sustained)) / 0.6);
        // A distant lead can raise the ceiling without adding predicted travel.
        let pull = accel * confirmed * smoothstep((1. - relative_room) / 0.5);
        let share = 1. - 0.65 * smoothstep((start[1] - 7.) / 2.);
        let allowance = (share * pull).max(away * confirmed * tuning.match_accel);
        for (i, (node, more)) in nodes.iter_mut().zip(credit).enumerate() {
            let t = DEAD_TIME + time(i);
            let duration = t.min(1.2);
            let gain = pull * duration;
            node[1] += gain;
            node[0] += gain * (t - 0.5 * duration) + more - gap.behind(node[1]);
        }
        let [seen, speed] = lead.at(DEAD_TIME);
        Self {
            source,
            allowance,
            law: Law::new(
                tuning,
                seen - start[0] - gap.behind(speed),
                start[1] - speed,
                speed,
            ),
            nodes,
            room,
            wanted_gap,
        }
    }

    pub fn line(distance: f64, start: State, tuning: Tuning) -> Self {
        Self {
            source: Source::StopLine,
            allowance: 0.,
            law: Law::new(tuning, distance - start[0], start[1], 0.),
            nodes: [[distance, 0.]; NODES],
            room: distance,
            wanted_gap: 0.,
        }
    }

    pub fn end_speed(&self) -> f64 {
        self.nodes[NODES - 1][1]
    }

    fn wanted(&self, node: usize, position: f64) -> Wanted {
        let [reach, goal_speed] = self.nodes[node];
        let (speed, slope) = self.law.speed(reach - position, goal_speed);
        Wanted {
            speed,
            slope,
            sponge: goal_speed,
        }
    }
}

/// A speed that the car must have by a place ahead, such as the start of a curve.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
pub struct SpeedAhead {
    pub distance: f64,
    pub speed: f64,
}

impl SpeedAhead {
    /// Braking of the approach, m/s2, and the time before the place at which it is over, s.
    const DECEL: f64 = 0.5;
    const EARLY: f64 = 1.;
    /// Hardest braking for a place that was seen late, m/s2. Navigation sometimes announces the curve
    /// of the other branch at a fork.
    const HARDEST: f64 = 1.;

    /// `sqrt(v_min^2 + 2 * 0.5 * (x_curve - 1.0 s * v_min - x))` and how fast it falls per metre.
    fn at(&self, position: f64) -> (f64, f64) {
        let room = (self.distance - Self::EARLY * self.speed - position).max(0.);
        let speed = (self.speed * self.speed + 2. * Self::DECEL * room).sqrt();
        let slope = if room > 0. { Self::DECEL / speed } else { 0. };
        (speed, slope)
    }

    /// Steady braking that is enough from here, m/s2. A place seen in time needs `DECEL`. For one
    /// seen late the car does not dive below the line that still gets it there.
    fn enough(&self, now: f64) -> f64 {
        let room = (self.distance - Self::EARLY * self.speed).max(1.);
        ((now * now - self.speed * self.speed) / (2. * room)).clamp(Self::DECEL, Self::HARDEST)
    }
}

/// The set speed after curves, navigation, speed bumps and cameras, approached no faster than the
/// limits allow.
#[derive(Clone, Copy, Debug)]
pub struct SpeedCap {
    pub speed: f64,
    /// A curve that stock navigation has announced. A curve that only the camera sees has no such
    /// place: it lowers `speed`.
    pub ahead: Option<SpeedAhead>,
    /// Lowest acceleration towards a lower cap, m/s2.
    pub floor: f64,
    pub accel_max: f64,
}

impl SpeedCap {
    /// The driver's own lower set speed is reached gently, a curve or a camera is not. A curve that
    /// only navigation knows yet may be the one of the other branch at a fork.
    pub fn floor(below_set: bool, announced_curve: bool) -> f64 {
        if announced_curve {
            -SpeedAhead::HARDEST
        } else if below_set {
            -2.
        } else {
            -1.
        }
    }

    fn at(&self, node: usize, position: f64, now: f64) -> Wanted {
        let here = Wanted {
            speed: self.speed.max(now + self.floor * time(node)).max(0.),
            ..Wanted::default()
        };
        let Some(ahead) = self.ahead else { return here };
        let (mut speed, mut slope) = ahead.at(position);
        let reach = now - ahead.enough(now) * time(node);
        if speed < reach {
            (speed, slope) = (reach, 0.);
        }
        if speed < here.speed {
            Wanted {
                speed,
                slope,
                ..here
            }
        } else {
            here
        }
    }
}

/// Time of a node after the start of the plan, s.
fn time(node: usize) -> f64 {
    (node + 1) as f64 * STEP
}

pub(super) struct Goals<'a> {
    pub list: &'a [Goal],
    pub cap: SpeedCap,
    pub start_speed: f64,
    pub tuning: Tuning,
}

impl Goals<'_> {
    /// The wanted speed at a node and the goal that sets it, `None` for the speed cap.
    pub fn lowest(&self, node: usize, position: f64) -> (Wanted, Option<&Goal>) {
        let cap = self.cap.at(node, position, self.start_speed);
        let mut best = (cap, None);
        for goal in self.list {
            let wanted = goal.wanted(node, position);
            if wanted.speed < best.0.speed {
                best = (wanted, Some(goal));
            }
        }
        let mut wanted = best.0;
        wanted.sponge = self.tuning.sponge * (wanted.sponge / 8.).min(1.);
        // A gap is closed gently, and even the lead's own speed is not chased at the car's limit.
        let now = self.start_speed;
        let gain = |accel: f64| now + self.cap.accel_max.clamp(0., accel) * time(node);
        let reach = best.1.map_or(gain(f64::INFINITY), |goal| {
            let launch = self.tuning.start_accel * (1. - now / 8.);
            let start = launch.max(goal.allowance);
            let match_lead = gain(self.tuning.match_accel + start).min(goal.nodes[node][1]);
            gain(self.tuning.close_accel + start).max(match_lead)
        });
        if wanted.speed > reach {
            (wanted.speed, wanted.slope) = (reach, 0.);
        }
        (wanted, best.1)
    }
}
