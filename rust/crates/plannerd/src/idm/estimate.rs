//! What the engine knows before it plans: the leads without steps, and the car after the requests
//! that are already on their way.
use super::solve::{State, NODES, STEP};
use crate::lead::Lead;
use std::collections::VecDeque;

/// Dead time and lag of the car's answer to a request, measured over 123 drive segments, s.
pub const DEAD_TIME: f64 = 0.28;
pub const LAG: f64 = 0.18;
/// Time constant of the lead's acceleration, s.
const ACCEL_FILTER: f64 = 0.2;
/// A change between camera and radar is spread over this time, s.
const BLEND: f64 = 0.5;
/// A gap this far from the expected one belongs to another car, m.
const OTHER_CAR: f64 = 5.;

/// One lead as the plan sees it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Target {
    pub gap: f64,
    pub speed: f64,
    pub accel: f64,
    pub track: i32,
    pub radar: bool,
    /// As measured in this frame, for the safety boundary: gap, speed, acceleration. The acceleration
    /// of a lead without radar is the median of three frames.
    pub raw: [f64; 3],
}

impl Target {
    /// Gap and speed at the end of each of `N` steps of `step` seconds, after `delay`. Braking fades
    /// out within about 1 s and is never taken to get harder. Speeding up is not counted on at all:
    /// a lead that gives it up again would leave the car too fast behind it.
    fn walk<const N: usize>(&self, delay: f64, step: f64) -> ([f64; 2], [[f64; 2]; N]) {
        const FINE: f64 = 0.05;
        let accel = self.accel.min(0.);
        let (mut gap, mut speed, mut now) = (self.gap, self.speed.max(0.), 0.);
        let mut until = |time: f64| {
            let parts = ((time - now) / FINE).ceil().max(1.);
            let dt = (time - now) / parts;
            for _ in 0..parts as usize {
                let middle = now + dt / 2.;
                let next = (speed + accel * (-middle * middle / 2.).exp() * dt).max(0.);
                gap += (speed + next) / 2. * dt;
                (speed, now) = (next, now + dt);
            }
            [gap, speed]
        };
        let start = until(delay);
        (
            start,
            std::array::from_fn(|i| until(delay + (i + 1) as f64 * step)),
        )
    }

    /// Gap and speed `time` seconds from now.
    pub fn at(&self, time: f64) -> [f64; 2] {
        self.walk::<0>(time, 0.).0
    }

    /// `at` for every node of the plan, which starts `delay` seconds from now.
    pub fn path(&self, delay: f64) -> [[f64; 2]; NODES] {
        self.path_with_start(delay).1
    }

    /// State at the end of the delay and the subsequent nodes, integrated once.
    pub(super) fn path_with_start(&self, delay: f64) -> ([f64; 2], [[f64; 2]; NODES]) {
        self.walk(delay, STEP)
    }
}

/// How the lead in one slot changed in this frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Change {
    Same,
    /// The slot is empty now or holds a car farther away.
    Lost,
    /// The slot holds a nearer car, or its first one.
    New,
}

#[derive(Debug, Default)]
pub(super) struct Tracker {
    pub target: Option<Target>,
    /// Time that this car has been the lead, s.
    pub age: f64,
    /// Sustained lead acceleration for comfort only. Starts neutral on acquisition.
    pub trend: f64,
    /// Gap and speed still to be worked off after a change of sensor.
    offset: [f64; 2],
    offset_left: f64,
    /// Accelerations measured in the last two frames, m/s2.
    recent: [f64; 2],
}

impl Tracker {
    /// `ego`: this car's speed. `None` for `lead` when the frame carries no news.
    pub fn update(&mut self, lead: Option<&Lead>, ego: f64, dt: f64) -> Change {
        let expected = self.target.map(|t| Target {
            gap: t.gap + (t.speed - ego) * dt,
            speed: (t.speed + t.accel * dt).max(0.),
            // Without news the safety boundary, too, must see the car come nearer.
            raw: [t.raw[0] + (t.raw[1] - ego) * dt, t.raw[1], t.raw[2]],
            ..t
        });
        let Some(lead) = lead else {
            self.target = expected;
            return Change::Same;
        };
        if !lead.valid_for_tuning() {
            *self = Self::default();
            return if expected.is_some() {
                Change::Lost
            } else {
                Change::Same
            };
        }
        let mut raw = [
            lead.d_rel,
            lead.v_lead.max(0.),
            lead.a_lead_k.clamp(-10., 5.),
        ];
        let mut accel = raw[2];
        let mut change = Change::New;
        if let Some(expected) = expected {
            let jump = raw[0] + self.offset[0] * self.share() - expected.gap;
            if jump.abs() < OTHER_CAR {
                change = Change::Same;
                accel = expected.accel + (raw[2] - expected.accel) * dt / (ACCEL_FILTER + dt);
                if lead.radar != expected.radar {
                    self.offset = [expected.gap - raw[0], expected.speed - raw[1]];
                    self.offset_left = BLEND;
                }
            } else {
                self.offset_left = 0.;
                if jump > 0. {
                    change = Change::Lost;
                }
            }
        }
        self.age = if change == Change::Same {
            self.age + dt
        } else {
            0.
        };
        self.trend = if change == Change::Same {
            self.trend + (accel - self.trend) * dt / (2. + dt)
        } else {
            0.
        };
        let measured = raw[2];
        let [one, two] = if change == Change::Same {
            self.recent
        } else {
            [measured; 2]
        };
        self.recent = [measured, one];
        // The camera alone reports braking that is not there for a frame or two. Radar does not, and
        // waiting for it would cost the room that a hard stop needs.
        if !lead.radar {
            raw[2] = measured.clamp(one.min(two), one.max(two));
        }
        let share = self.share();
        self.offset_left = (self.offset_left - dt).max(0.);
        self.target = Some(Target {
            gap: raw[0] + self.offset[0] * share,
            speed: (raw[1] + self.offset[1] * share).max(0.),
            accel,
            track: lead.radar_track_id,
            radar: lead.radar,
            raw,
        });
        change
    }

    fn share(&self) -> f64 {
        self.offset_left / BLEND
    }
}

/// The car's answer to the requests already sent. Nothing is learned from the measured
/// acceleration: feeding that back late is what makes a car rock.
#[derive(Debug)]
pub(super) struct Response {
    sent: VecDeque<f64>,
    accel: f64,
    dt: f64,
}

impl Response {
    pub fn new(dt: f64) -> Self {
        Self {
            sent: VecDeque::new(),
            accel: 0.,
            dt,
        }
    }

    pub fn restart(&mut self, accel: f64) {
        self.sent.clear();
        self.accel = accel;
    }

    /// Takes the request of this frame.
    pub fn send(&mut self, request: f64) {
        let first = self.accel;
        let whole = (DEAD_TIME / self.dt).ceil() as usize + 1;
        while self.sent.len() < whole {
            self.sent.push_back(first);
        }
        self.sent.pop_front();
        self.sent.push_back(request);
        self.accel += (self.delayed(DEAD_TIME) - self.accel) * (1. - (-self.dt / LAG).exp());
    }

    /// The request sent `ago` seconds before the newest one.
    fn delayed(&self, ago: f64) -> f64 {
        let last = self.sent.len().saturating_sub(1);
        let position = (ago / self.dt).min(last as f64);
        let (low, part) = (position.floor() as usize, position.fract());
        let get = |back: usize| self.sent.get(last - back.min(last)).copied();
        match (get(low), get(low + 1)) {
            (Some(a), Some(b)) => a + (b - a) * part,
            _ => self.accel,
        }
    }

    /// Modelled acceleration now, m/s2.
    pub fn accel(&self) -> f64 {
        self.accel
    }

    /// The state from which a new request acts, `DEAD_TIME` from now, written for a car without lag:
    /// same path once the lag has died out. Position counts from here.
    pub fn after_dead_time(&self, speed: f64, request: f64) -> State {
        const FINE: usize = 7;
        let dt = DEAD_TIME / FINE as f64;
        let (mut x, mut v, mut a) = (0., speed.max(0.), self.accel);
        for i in 0..FINE {
            let ago = DEAD_TIME - (i as f64 + 0.5) * dt;
            a += (self.delayed(ago) - a) * (1. - (-dt / LAG).exp());
            let next = f64::max(v + a * dt, 0.);
            x += (v + next) / 2. * dt;
            v = next;
        }
        let behind = a - request;
        [x - behind * LAG * LAG, (v + behind * LAG).max(0.), request]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lead(d_rel: f64, radar: bool) -> Lead {
        Lead {
            status: true,
            d_rel,
            v_lead: 10.,
            radar,
            ..Lead::default()
        }
    }

    #[test]
    fn the_next_lead_does_not_inherit_the_previous_acceleration_trend() {
        let mut tracker = Tracker::default();
        let mut car = lead(20., true);
        car.a_lead_k = 1.;
        for _ in 0..60 {
            tracker.update(Some(&car), 10., 0.05);
        }
        assert!(tracker.trend > 0.7);
        assert_eq!(
            tracker.update(Some(&lead(9., true)), 10., 0.05),
            Change::New
        );
        assert_eq!(tracker.trend, 0.);
    }

    #[test]
    fn a_change_of_sensor_has_no_step_but_a_nearer_car_counts_at_once() {
        let mut t = Tracker::default();
        assert_eq!(t.update(Some(&lead(30., false)), 10., 0.05), Change::New);
        t.update(Some(&lead(27., true)), 10., 0.05);
        let seen = t.target.unwrap();
        assert!((seen.gap - 30.).abs() < 1e-9 && seen.raw[0] == 27.);
        for _ in 0..12 {
            assert_eq!(t.update(Some(&lead(27., true)), 10., 0.05), Change::Same);
        }
        assert!((t.target.unwrap().gap - 27.).abs() < 1e-9);
        assert_eq!(t.update(Some(&lead(60., true)), 10., 0.05), Change::Lost);
        assert_eq!(t.update(Some(&lead(15., true)), 10., 0.05), Change::New);
        assert!((t.target.unwrap().gap - 15.).abs() < 1e-9);
        assert_eq!(t.update(Some(&Lead::default()), 10., 0.05), Change::Lost);
        assert!(t.target.is_none());
    }

    #[test]
    fn two_frames_of_braking_seen_by_the_camera_alone_do_not_reach_the_boundary() {
        for (radar, want) in [
            (false, [0., 0., -1., -1., 0., 0.]),
            (true, [0., -1., -3., 0., 0., 0.]),
        ] {
            let mut t = Tracker::default();
            for (accel, want) in [0., -1., -3., 0., 0., 0.].into_iter().zip(want) {
                let seen = Lead {
                    a_lead_k: accel,
                    ..lead(30., radar)
                };
                t.update(Some(&seen), 10., 0.05);
                assert_eq!(t.target.unwrap().raw[2], want, "{radar}");
            }
        }
        // Real braking passes, two frames late at most. A new car brings no old values.
        let mut t = Tracker::default();
        let braking = |gap| Lead {
            a_lead_k: -4.,
            ..lead(gap, false)
        };
        t.update(Some(&lead(30., false)), 10., 0.05);
        t.update(Some(&braking(30.)), 10., 0.05);
        assert_eq!(t.target.unwrap().raw[2], 0.);
        t.update(Some(&braking(30.)), 10., 0.05);
        assert_eq!(t.target.unwrap().raw[2], -4.);
        t.update(Some(&lead(30., false)), 10., 0.05);
        t.update(Some(&braking(12.)), 10., 0.05);
        assert_eq!(t.target.unwrap().raw[2], -4.);
    }

    #[test]
    fn without_news_the_boundary_sees_the_car_come_nearer() {
        let mut t = Tracker::default();
        t.update(Some(&lead(30., true)), 20., 0.05);
        for _ in 0..10 {
            assert_eq!(t.update(None, 20., 0.05), Change::Same);
        }
        // 10 m/s faster than the lead for half a second.
        let seen = t.target.unwrap();
        assert!((seen.raw[0] - 25.).abs() < 1e-9 && (seen.gap - 25.).abs() < 1e-9);
        assert_eq!(seen.raw[1..], [10., 0.]);
        t.update(Some(&lead(24., true)), 20., 0.05);
        assert_eq!(t.target.unwrap().raw[0], 24.);
    }

    #[test]
    fn braking_of_a_lead_fades_out() {
        let t = Target {
            gap: 30.,
            speed: 20.,
            accel: -3.,
            ..Target::default()
        };
        // The integral of exp(-t^2/2) is 1.2533 s.
        assert!((t.at(5.)[1] - (20. - 3. * 1.2533)).abs() < 0.01);
        let starts = Target { accel: 1., ..t };
        assert_eq!(starts.at(5.)[1], 20.);
        let (first, path) = t.path_with_start(DEAD_TIME);
        assert_eq!(first, t.at(DEAD_TIME));
        for (node, seen) in path.into_iter().enumerate() {
            let want = t.at(DEAD_TIME + (node + 1) as f64 * STEP);
            assert!((seen[0] - want[0]).abs() < 0.02 && (seen[1] - want[1]).abs() < 0.01);
        }
    }

    #[test]
    fn a_request_on_its_way_is_not_made_twice() {
        let mut r = Response::new(0.05);
        r.restart(0.);
        r.send(-2.);
        let [_, first, _] = r.after_dead_time(20., -2.);
        assert!(first > 20.3, "{first}");
        for _ in 0..60 {
            r.send(-2.);
        }
        let [x, v, a] = r.after_dead_time(20., -2.);
        assert!((v - (20. - 2. * DEAD_TIME)).abs() < 1e-3 && a == -2.);
        assert!((x - (20. * DEAD_TIME - DEAD_TIME * DEAD_TIME)).abs() < 1e-3);
    }
}
