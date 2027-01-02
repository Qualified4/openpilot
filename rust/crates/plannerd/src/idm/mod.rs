//! IDM: one law gives the speed that suits the car ahead, and a least-jerk plan over 5 s follows it.
//! Gap keeping, closing up, stopping and starting all come from that law. A safety boundary that
//! shares none of its constants can only ask for more braking.
mod estimate;
mod law;
mod output;
mod safety;
mod solve;
pub mod spacing;
mod targets;
#[cfg(test)]
mod tests;

pub use estimate::{Target, DEAD_TIME};
pub use solve::{NODES, STEP};
pub use targets::{SpeedAhead, SpeedCap};

use crate::lead::Lead;
use estimate::{Change, Response, Tracker};
use openpilot_control_policy::math::smoothstep;
use output::{Motion, Shaper, Stop, ESTABLISHED_BRAKE, FINAL_BRAKE};
use solve::Path;
use targets::{Gap, Goal, Goals};

/// The comfort constants. They hold for every gap, stop and start.
#[derive(Clone, Copy, Debug)]
pub struct Tuning {
    /// Braking that ends an approach, m/s2, and time constant of the last metres, s: behind a
    /// standing goal and behind a moving one.
    pub stop_decel: f64,
    pub follow_decel: f64,
    pub stop_settle_time: f64,
    pub settle_time: f64,
    /// Goal speed from which the values for a moving one hold in full, m/s.
    pub moving: f64,
    /// Rounding of the law below the wanted gap behind a moving lead, m.
    pub cushion: f64,
    /// Speed error that is left to the sponge, m/s.
    pub sponge: f64,
    pub jerk_cost: f64,
    pub accel_cost: f64,
    /// Part of the first jerk step that a request takes, s. Half a step is its mean acceleration.
    pub first: f64,
    /// Fastest gain of speed towards the lead's own, m/s2, on top of it to close the gap, and what a
    /// start adds to both. Chasing every opening at the car's limit was the main part of the unrest
    /// behind a wavering lead.
    pub match_accel: f64,
    pub close_accel: f64,
    pub start_accel: f64,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            stop_decel: 0.7,
            follow_decel: 0.35,
            stop_settle_time: 0.3,
            settle_time: 0.6,
            moving: 0.8,
            cushion: 1.,
            sponge: 0.6,
            jerk_cost: 2.2,
            accel_cost: 0.15,
            first: 0.15,
            match_accel: 0.6,
            close_accel: 0.45,
            start_accel: 2.5,
        }
    }
}

impl Tuning {
    /// Least braking and time constant for a goal at this speed. A car cannot swing past a standing
    /// goal, so the approach to one needs no slow tail: that tail alone kept the car under 10 km/h
    /// for 7 s.
    fn gentle(&self, goal_speed: f64) -> (f64, f64) {
        let share = smoothstep(goal_speed / self.moving);
        (
            self.stop_decel + (self.follow_decel - self.stop_decel) * share,
            self.stop_settle_time + (self.settle_time - self.stop_settle_time) * share,
        )
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    #[default]
    Cruise,
    Lead0,
    Lead1,
    StopLine,
    Safety,
}

/// Why the car does not accelerate although the plan would.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hold {
    #[default]
    None,
    LeadLost,
    Curve,
    Input,
    Standstill,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Status {
    #[default]
    Ok,
    /// No news or no solution for a moment: the last ones are carried on.
    Held,
    /// The same for too long: the car slows down gently.
    Lost,
}

/// One frame of the log: what was wanted and which term decided.
#[derive(Clone, Copy, Debug, Default)]
pub struct Log {
    pub source: Source,
    pub gap_goal: f64,
    pub spare: f64,
    pub speed_goal: f64,
    /// Acceleration at the end of the first plan step, m/s2.
    pub decel: f64,
    pub need: f64,
    pub plan_accel: f64,
    pub safe_accel: f64,
    pub hold: Hold,
    pub hold_time: f64,
    pub status: Status,
}

pub struct Input<'a> {
    pub leads: [&'a Lead; 2],
    /// The leads are from a current and healthy radar frame.
    pub fresh: bool,
    pub speed: f64,
    pub measured_accel: f64,
    /// Not engaged, or a pedal is pressed: follow what the car does.
    pub driver: bool,
    pub level: usize,
    pub hdp: bool,
    pub cap: SpeedCap,
    /// Distance to a red light's stopping point, m.
    pub stop_line: Option<f64>,
    /// Extra room behind the first lead per node, for a lane change.
    pub credit: [f64; NODES],
    pub lane_change: bool,
    /// Current path curvature, 1/m.
    pub curvature: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Plan {
    pub request: f64,
    pub jerk: f64,
    /// Speed the car should have at the next frame, m/s.
    pub speed: f64,
    pub stop: bool,
    /// The goal behind the plan, never `Safety`.
    pub goal: Source,
    /// The driver must look: the needed braking is hard, or the car slows down without input.
    pub warning: bool,
    pub log: Log,
    start_speed: f64,
    path: Path,
}

impl Plan {
    /// Speed, acceleration and jerk `time` seconds from now.
    pub fn at(&self, time: f64) -> [f64; 3] {
        let node = |i: usize| {
            let [_, v, a] = self.path.state[i];
            [v.max(0.), a, self.path.jerk[i]]
        };
        let place = (time - DEAD_TIME) / STEP - 1.;
        let (from, to, part) = if place <= 0. {
            let first = [self.start_speed, self.request, self.jerk];
            (first, node(0), time / (DEAD_TIME + STEP))
        } else {
            let low = (place as usize).min(NODES - 2);
            (node(low), node(low + 1), (place - low as f64).min(1.))
        };
        std::array::from_fn(|i| from[i] + (to[i] - from[i]) * part)
    }
}

/// Keeps the car from speeding up into a gap that has just opened.
#[derive(Debug, Default)]
struct Pending {
    left: f64,
    curve: f64,
    bend: bool,
}

impl Pending {
    const AFTER_LEAD: f64 = 1.;
    const CURVE_AT_MOST: f64 = 3.;
    /// Lateral acceleration of a real bend, m/s2.
    const BEND: f64 = 1.;

    fn update(&mut self, lost: bool, input: &Input<'_>, dt: f64) -> Hold {
        let bend = input.curvature.abs() * input.speed * input.speed > Self::BEND;
        self.left = (self.left - dt).max(0.);
        self.curve = (self.curve - dt).max(0.);
        if lost {
            self.left = Self::AFTER_LEAD;
            self.bend = bend;
            self.curve = if bend { Self::CURVE_AT_MOST } else { 0. };
        } else if self.bend && bend && self.curve > 0. {
            self.left = Self::AFTER_LEAD.min(self.curve);
        }
        match (self.left > 0., self.bend) {
            (false, _) => Hold::None,
            (true, false) => Hold::LeadLost,
            (true, true) => Hold::Curve,
        }
    }
}

pub struct Engine {
    pub tuning: Tuning,
    dt: f64,
    trackers: [Tracker; 2],
    response: Response,
    shaper: Shaper,
    path: Path,
    stop: Stop,
    pending: Pending,
    elastic: spacing::Elastic,
    level: Option<usize>,
    short: f64,
    hold_time: f64,
    /// Time without news from the radar and without a solution, s.
    silent: f64,
    unsolved: f64,
    warned: u32,
    last: Option<Plan>,
}

impl Engine {
    /// Carried on unchanged up to `HELD`, without speeding up until `LOST`, then `FADE` m/s2.
    const HELD: f64 = 0.3;
    const LOST: f64 = 1.;
    const FADE: f64 = -0.5;
    const HARDEST: f64 = -4.;
    /// A lead seen for this long is a car that is followed, s.
    const KNOWN: f64 = 1.;
    /// Slower than this the car starts or lands a stop, and nothing slows its request down, m/s.
    const ROLLS: f64 = 2.;
    /// Missing room is worked off this fast, m/s.
    const OPENING: f64 = 0.5;

    pub fn new(dt: f64) -> Self {
        Self {
            tuning: Tuning::default(),
            dt,
            trackers: Default::default(),
            response: Response::new(dt),
            shaper: Shaper::default(),
            path: Path::default(),
            stop: Stop::default(),
            pending: Pending::default(),
            elastic: spacing::Elastic::default(),
            level: None,
            short: 0.,
            hold_time: 0.,
            silent: 0.,
            unsolved: 0.,
            warned: 0,
            last: None,
        }
    }

    /// Start the next plan from this acceleration: the car's own, or none after a speed bump.
    pub fn restart(&mut self, accel: f64) {
        let accel = if accel.is_finite() {
            accel.clamp(Self::HARDEST, 2.5)
        } else {
            0.
        };
        self.shaper.restart(accel);
        self.response.restart(accel);
        self.path = Path::default();
    }

    /// Drop braking that has lost its reason. The car's answer to it still counts.
    pub fn release_brake(&mut self) {
        let request = self.shaper.request.max(0.);
        self.shaper.restart(request);
        self.path = Path::default();
    }

    pub fn elastic(&self) -> f64 {
        self.elastic.fraction
    }

    pub fn update(&mut self, input: &Input<'_>) -> Plan {
        let dt = self.dt;
        if input.driver {
            self.restart(input.measured_accel);
            self.pending = Pending::default();
        }
        let known = input.speed.is_finite();
        let speed = if known {
            input.speed.max(0.)
        } else {
            self.last.map_or(0., |p| p.speed)
        };
        self.silent = if input.fresh && known {
            0.
        } else {
            self.silent + dt
        };

        let second = self.trackers[1].target;
        // Only a lead that the car really followed leaves a gap that it must not jump into. Among
        // cars that take turns as the lead the pause would never end.
        let followed = self.trackers[0].age >= Self::KNOWN
            && self.last.is_some_and(|plan| plan.goal == Source::Lead0);
        let changes = [0, 1]
            .map(|i| self.trackers[i].update(input.fresh.then_some(input.leads[i]), speed, dt));
        let leads = [0, 1].map(|i| self.trackers[i].target);
        self.settle_short(input, changes[0], leads[0].as_ref(), speed);
        // The second lead was followed all along: it takes over without a pause.
        let handed_over =
            matches!((leads[0], second), (Some(a), Some(b)) if (a.gap - b.gap).abs() < 5.);
        let lost = changes[0] == Change::Lost
            && followed
            && !handed_over
            && !input.lane_change
            && !input.driver;
        let mut hold = self.pending.update(lost, input, dt);

        let elastic = self.elastic.update(&spacing::Room {
            level: input.level,
            hdp: input.hdp,
            inhibit: input.lane_change || input.driver || self.short > 0.,
            speed,
            lead: leads[0].as_ref().filter(|lead| lead.radar),
            dt,
        });
        if self.stop.active && self.leaves(input, &leads, speed) {
            self.stop.active = false;
            if !input.driver {
                self.restart(0.);
            }
        }
        let need = leads
            .iter()
            .flatten()
            .map(|lead| safety::needed(lead.raw[0], speed, lead.raw[1], lead.raw[2]))
            .fold(0., f64::max);
        let safe = safety::limit(need).max(Self::HARDEST);
        self.shaper.settle(safe);
        let start = self.response.after_dead_time(speed, self.shaper.request);
        let mut goals = Vec::with_capacity(3);
        for (index, lead) in leads.iter().enumerate() {
            let Some(lead) = lead else { continue };
            let first = index == 0;
            goals.push(Goal::lead(
                if first { Source::Lead0 } else { Source::Lead1 },
                lead,
                self.trackers[index].trend,
                Gap {
                    level: input.level,
                    elastic: if first { elastic } else { 0. },
                    short: if first { self.short } else { 0. },
                },
                if first { &input.credit } else { &[0.; NODES] },
                start,
                self.tuning,
            ));
        }
        if let Some(distance) = input.stop_line.filter(|d| d.is_finite()) {
            goals.push(Goal::line(distance, start, self.tuning));
        }
        let goals = Goals {
            list: &goals,
            cap: input.cap,
            start_speed: start[1],
            tuning: self.tuning,
        };
        let path = solve::solve(start, &self.path, &self.tuning, |node, x| {
            goals.lowest(node, x).0
        });
        let solved = path.state.iter().flatten().all(|v| v.is_finite());
        if solved {
            self.path = path;
            self.unsolved = 0.;
        } else {
            self.unsolved += dt;
        }
        let path = self.path;

        let planned = self.shaper.request + path.jerk[0] * self.tuning.first;
        let (wanted, binding) = goals.lowest(4, path.state[4][0]);
        let end = goals.lowest(NODES - 1, path.state[NODES - 1][0]).1;

        let ending = end.map_or(input.cap.speed, Goal::end_speed) < 0.3;
        if !self.stop.active
            && ending
            && !(input.driver && speed > 0.1)
            && planned <= 0.
            && start[1] < Stop::HANDOVER
            && path.state[4][1] < Stop::HANDOVER
        {
            self.stop
                .begin(leads[usize::from(leads[0].is_none())].as_ref());
        }

        let mut target = planned.max(-3.5).min(input.cap.accel_max);
        let status = match self.silent.max(self.unsolved) {
            0. => Status::Ok,
            t if t <= Self::HELD => Status::Held,
            _ => Status::Lost,
        };
        if hold != Hold::None {
            target = target.min(0.);
        }
        let fading = self.silent.max(self.unsolved) > Self::LOST && speed > 0.1;
        if status == Status::Lost {
            hold = Hold::Input;
            target = target.min(if fading { Self::FADE } else { 0. });
        }
        if self.stop.active {
            hold = Hold::Standstill;
            let brake = if self.shaper.request <= ESTABLISHED_BRAKE {
                ESTABLISHED_BRAKE
            } else {
                FINAL_BRAKE
            };
            target = target.min(brake);
        } else if let Some(goal) = binding {
            // The same lead is still slowing and the gap is closing. Leave
            // speed caps, distant leads and the last metres to the normal plan.
            let tracker = match goal.source {
                Source::Lead0 => Some(&self.trackers[0]),
                Source::Lead1 => Some(&self.trackers[1]),
                _ => None,
            };
            if let Some(lead) = tracker.filter(|t| t.trend < -0.7).and_then(|t| t.target) {
                if goal.room < 0.6
                    && lead.accel < -0.2
                    && lead.speed > Self::ROLLS
                    && lead.speed < speed
                {
                    target = self.shaper.following_brake(target, lead.speed, Self::ROLLS);
                }
            }
        }
        let follows = [binding, end]
            .into_iter()
            .flatten()
            .any(|goal| matches!(goal.source, Source::Lead0 | Source::Lead1));
        let at_line = |goal: Source| goal == Source::StopLine;
        if self.last.is_some_and(|plan| at_line(plan.goal))
            && !binding.is_some_and(|goal| at_line(goal.source))
        {
            self.shaper.disown();
        }
        let request = if input.driver {
            self.shaper.request
        } else {
            // `need` knows only the leads. A red light, a near curve or missing input must not wait.
            let curve = input.cap.ahead.map_or(0., |ahead| {
                (speed * speed - ahead.speed * ahead.speed) / (2. * ahead.distance.max(1.))
            });
            let calm = input.stop_line.is_none()
                && curve <= safety::NEEDED
                && need <= safety::NEEDED
                && status == Status::Ok
                && !self.stop.active
                && speed > Self::ROLLS;
            let motion = if calm {
                Motion::Calm
            } else if speed < Stop::HANDOVER && follows && !self.stop.active {
                Motion::Launch
            } else {
                Motion::Normal
            };
            self.shaper.step(target, safe, follows, motion, dt)
        };
        self.hold_time = if hold == Hold::None {
            0.
        } else {
            self.hold_time + dt
        };
        self.warned = if need > safety::WARNING && !input.driver {
            self.warned + 1
        } else {
            0
        };
        self.response.send(request);

        let plan = Plan {
            request,
            jerk: self.shaper.jerk,
            speed: (speed + self.response.accel() * dt).max(0.),
            stop: self.stop.active,
            goal: binding.map_or(Source::Cruise, |goal| goal.source),
            warning: self.warned > 2 || (fading && !input.driver),
            log: Log {
                source: match binding {
                    _ if safe < 0. && safe < planned => Source::Safety,
                    Some(goal) => goal.source,
                    None => Source::Cruise,
                },
                gap_goal: goals.list.first().map_or(0., |goal| goal.wanted_gap),
                spare: goals.list.first().map_or(0., |goal| goal.room),
                speed_goal: wanted.speed,
                decel: path.state[0][2],
                need,
                plan_accel: planned,
                safe_accel: safe,
                hold,
                hold_time: self.hold_time,
                status,
            },
            start_speed: speed,
            path,
        };
        self.last = Some(plan);
        plan
    }

    /// The car that stands may go. A red light is left to the driver.
    fn leaves(&mut self, input: &Input<'_>, leads: &[Option<Target>; 2], speed: f64) -> bool {
        if input.driver {
            return speed > 0.1;
        }
        let gap = spacing::STANDSTILL - self.short;
        let nearest = leads
            .iter()
            .flatten()
            .min_by(|a, b| a.gap.total_cmp(&b.gap));
        let free = nearest.is_none_or(|lead| self.stop.lead_leaves(lead, lead.gap - gap));
        free && input.stop_line.is_none() && input.cap.speed > 0.5
    }

    /// A gap that a setting, the driver or a new car made too short opens by coasting. Only a car
    /// that closes in is braked for.
    fn settle_short(
        &mut self,
        input: &Input<'_>,
        change: Change,
        lead: Option<&Target>,
        speed: f64,
    ) {
        self.short = (self.short - Self::OPENING * self.dt).max(0.);
        let wider = self.level.is_some_and(|level| input.level > level);
        self.level = Some(input.level);
        let Some(lead) = lead else {
            self.short = 0.;
            return;
        };
        if (wider || input.driver || change == Change::New) && speed - lead.speed < 0.5 {
            self.short = (spacing::gap(input.level, lead.speed) - lead.gap).max(self.short);
        }
        // Nothing is missing any more once the car has the room.
        self.short = self
            .short
            .min((spacing::gap(input.level, lead.speed) - lead.gap).max(0.));
    }
}

/// No lead there, or one that never asks this car to slow down while it holds its speed for 5 s.
pub fn clear_ahead(lead: &Lead, speed: f64, level: usize) -> bool {
    /// A lead nearer than this is close, however small the gap setting is, s.
    const CLOSE: f64 = 1.5;
    if !lead.status {
        return true;
    }
    let law = law::Law::new(Tuning::default(), f64::INFINITY, 0., speed);
    let seen = Target {
        gap: lead.d_rel,
        speed: lead.v_lead,
        accel: lead.a_lead_k,
        ..Target::default()
    };
    lead.valid_for_tuning()
        && lead.v_rel >= 0.
        && lead.d_rel > CLOSE * speed
        && seen
            .path(0.)
            .iter()
            .enumerate()
            .all(|(node, [gap, lead_speed])| {
                let room =
                    gap - speed * (node + 1) as f64 * STEP - spacing::gap(level, *lead_speed);
                room > 0. && law.speed(room, *lead_speed).0 >= speed
            })
}
