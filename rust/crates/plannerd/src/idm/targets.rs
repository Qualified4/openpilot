//! Everything the car may have to follow or stop for, as one list. The lowest wanted speed wins.
use super::{
    estimate::{Target, DEAD_TIME},
    law::Law,
    solve::{State, Wanted, NODES, STEP},
    spacing, Source, Tuning,
};

/// A leader and the gap wanted behind it, or a line to stop at.
#[derive(Clone, Copy, Debug)]
pub(super) struct Goal {
    pub source: Source,
    law: Law,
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
        gap: Gap,
        credit: &[f64; NODES],
        start: State,
        tuning: Tuning,
    ) -> Self {
        let mut nodes = lead.path(DEAD_TIME);
        for (node, more) in nodes.iter_mut().zip(credit) {
            node[0] += more - gap.behind(node[1]);
        }
        let [seen, speed] = lead.at(DEAD_TIME);
        let wanted_gap = gap.behind(lead.speed);
        Self {
            source,
            law: Law::new(
                tuning,
                seen - start[0] - gap.behind(speed),
                start[1] - speed,
                speed,
            ),
            nodes,
            room: lead.gap - wanted_gap,
            wanted_gap,
        }
    }

    pub fn line(distance: f64, start: State, tuning: Tuning) -> Self {
        Self {
            source: Source::StopLine,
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

/// The set speed after curves, navigation, speed bumps and cameras, approached no faster than the
/// limits allow.
#[derive(Clone, Copy, Debug)]
pub struct SpeedCap {
    pub speed: f64,
    /// Lowest acceleration towards a lower cap, m/s2.
    pub floor: f64,
    pub accel_max: f64,
}

impl SpeedCap {
    fn at(&self, node: usize, now: f64) -> f64 {
        self.speed.max(now + self.floor * time(node)).max(0.)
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
        let cap = Wanted {
            speed: self.cap.at(node, self.start_speed),
            ..Wanted::default()
        };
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
            let start = self.tuning.start_accel * (1. - now / 8.).max(0.);
            let match_lead = gain(self.tuning.match_accel + start).min(goal.nodes[node][1]);
            gain(self.tuning.close_accel + start).max(match_lead)
        });
        if wanted.speed > reach {
            (wanted.speed, wanted.slope) = (reach, 0.);
        }
        (wanted, best.1)
    }
}
