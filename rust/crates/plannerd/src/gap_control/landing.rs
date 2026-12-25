//! The last metres of a stop: start late, press once, release once.
//!
//! The lamps light at about `lamp_on` of the brakes' own share and stay lit down to `STOP_ACCEL` of
//! it. Speed shed too early leaves less than that to brake with, and the lamps go out while the car
//! crawls up.

use super::Tuning;
use crate::lead::Lead;
use openpilot_control_policy::math::{smoothstep, uphill_gravity, StopHill, STOP_ACCEL};

/// The gain k (1/s) with which braking at `floor + k * speed` stops the car after `left` metres:
/// one press that eases to `floor` as the car comes to rest. 0 when `floor` alone stops it sooner.
fn landing_gain(speed: f64, left: f64, floor: f64) -> f64 {
    let distance = |k: f64| {
        let x = k * speed / floor;
        // v^2 / floor * (x - ln(1 + x)) / x^2
        speed * speed / floor * (x - x.ln_1p()) / (x * x)
    };
    let (mut low, mut high) = (1e-3, 4.);
    if distance(low) <= left {
        return 0.;
    }
    for _ in 0..20 {
        let middle = 0.5 * (low + high);
        if distance(middle) > left {
            low = middle;
        } else {
            high = middle;
        }
    }
    high
}

/// One tick of an approach to a place where the car has to stand.
pub struct Approach {
    pub speed: f64,
    /// The last request.
    pub accel: f64,
    /// Measured distance (m) to that place.
    pub left: f64,
    /// Measured distance (m) to what the car stops for.
    pub distance: f64,
    /// Its speed (m/s).
    pub moves: f64,
    /// The radar measures it.
    pub radar: bool,
    /// How surely it is a place to stand (0..1).
    pub there: f64,
    /// That place does not move any more.
    pub fixed: bool,
    /// The press may be held back until it is due.
    pub may_wait: bool,
    /// What the plan would do, and the most it lets the request rise.
    pub jerk: f64,
    pub rise: f64,
    pub dt: f64,
}

#[derive(Debug, Default)]
pub struct Landing {
    /// The brakes have been pressed hard enough to light the lamps since the last start.
    lamps: bool,
    lit: bool,
    pressed: f64,
    /// The press has begun.
    pressing: bool,
    /// Distance left (m), smoothed.
    left: Option<f64>,
    /// Distance (m) to the lead or line itself, smoothed, and how long (s) it has been well beyond
    /// that, negative when nearer.
    seen: Option<f64>,
    jumped: f64,
    /// How far (m) it was beyond when that began.
    jump: f64,
    /// A new approach still has to let go of the old one's brake.
    anew: bool,
    /// Distance (m) to the lead or line itself if it has not moved since it stood.
    stood: Option<f64>,
    /// Another car cut in since the last start.
    nearer: bool,
    /// Where that car is (m) if it stands; kept when the radar goes back to the one behind it.
    cut_in: Option<f64>,
    /// Speed of the lead `lead_ahead` from now, smoothed.
    lead_soon: f64,
    /// The same over a longer time, while it counts as standing.
    lead_creep: f64,
    /// The lead counts as standing.
    standing: bool,
}

impl Landing {
    /// The car ends its stop where it is, not at the exact distance.
    pub fn settles(&self) -> bool {
        self.lamps && self.lead_soon < 0.3
    }

    /// A car that cut in stands within `room` (m), seen now or not.
    pub fn blocked(&self, room: f64) -> bool {
        self.cut_in.is_some_and(|distance| distance < room)
    }

    /// The lead drives off, and with it whatever stood before it.
    pub fn clear(&mut self) {
        self.cut_in = None;
    }

    /// How surely the lead stands or is about to (0..1).
    pub fn lead_stands(&mut self, lead: &Lead, speed: f64, dt: f64, t: &Tuning) -> f64 {
        // A lead that brakes counts as standing `lead_ahead` before it does.
        let soon = lead.v_lead + (lead.a_lead_k + 0.2).min(0.) * t.lead_ahead;
        // Radar speed of a standing lead drifts by half a metre per second for a second at times; a
        // lead that keeps such a speed is creeping. A car that stands has to see it go at once.
        let rolling = speed > 0.02;
        self.lead_soon += (soon - self.lead_soon) * if rolling { (dt / 0.2).min(1.) } else { 1. };
        let there = if self.standing && rolling {
            self.lead_creep += (soon.max(0.) - self.lead_creep) * (dt / 1.5).min(1.);
            1. - smoothstep((self.lead_soon - 0.7) / 0.3)
                .max(smoothstep((self.lead_creep - 0.4) / 0.2))
        } else {
            self.lead_creep = 0.;
            1. - smoothstep((self.lead_soon - 0.3) / 0.3)
        };
        self.standing = there >= 1.;
        there
    }

    /// The jerk of the next request. `t.roll_accel` includes the slope's share.
    pub fn jerk(&mut self, i: &Approach, t: &Tuning) -> f64 {
        let (v, a0, dt, there, jerk) = (i.speed, i.accel, i.dt, i.there, i.jerk);
        let slope = STOP_ACCEL - t.roll_accel;
        let floor = -t.roll_accel;
        // Another lead further on, or one that moved up: a new approach, or the car stops far
        // short and has to creep up.
        let seen = self
            .seen
            .map_or(i.distance, |last| last + (i.moves - v) * dt);
        let step = i.distance - seen;
        // A track that has only just been picked up again starts metres off and closes in; another
        // lead stays where it is.
        if self.jumped > 0. && step < self.jump - 0.5 {
            self.jumped = 0.;
        }
        if self.jumped == 0. {
            self.jump = step;
        }
        self.jumped = if step.abs() > t.left_step && step * self.jumped >= 0. {
            // While the radar has lost the lead, the camera's distance is metres off.
            let weight = if step > 0. && !i.radar { 0.15 } else { 1. };
            self.jumped + (dt * weight).copysign(step)
        } else {
            0.
        };
        // A single reading that is off moves it little; a jump is judged against what was before.
        let follow = if step.abs() <= t.left_step {
            (dt / 0.2).min(1.)
        } else {
            0.
        };
        self.seen = Some(seen + step * follow);
        self.stood = self.stood.map(|last| last - v * dt);
        if i.fixed {
            let last = self.stood.unwrap_or(i.distance);
            self.stood = Some(last + (i.distance - last) * dt);
        }
        // A lead that stood and rolls on.
        let rolled = !i.fixed
            && self
                .stood
                .is_some_and(|last| i.distance > last + t.left_roll);
        if rolled || self.jumped >= t.left_step_time {
            self.stood = self.stood.map(|_| i.distance);
            self.seen = Some(i.distance);
            self.jumped = 0.;
            self.left = None;
            self.lamps = false;
            self.lit = false;
            self.pressed = 0.;
            self.pressing = false;
            self.anew = true;
        }
        self.anew = self.anew && a0 < -t.lamp_off - slope;
        self.nearer = v > 0.02 && there > 0. && (self.nearer || self.jumped < -1.5 * dt);
        self.cut_in = match self.cut_in.map(|last| last - v * dt) {
            Some(last) if i.distance > last + t.left_step => Some(last),
            Some(_) => Some(i.distance),
            None if self.nearer => Some(i.distance),
            None => None,
        };
        if self.jumped <= -t.left_step_time {
            self.seen = Some(i.distance);
            self.jumped = 0.;
        }
        // The distance only shrinks, by what the car drives: close up, a radar point that jumps
        // away for a moment must not ease the brakes.
        let left = match self.left {
            Some(last) if there > 0. => {
                let expect = last - v * dt;
                let time = match i.left > expect {
                    // Metres apart, it was the short distance that was wrong.
                    true if i.fixed && i.left - expect < t.left_step => t.left_time,
                    true if i.fixed || v < 4. => 2.,
                    true => 0.3,
                    // Less room is believed sooner.
                    false => 0.1,
                };
                expect + (i.left - expect) * dt / time
            }
            _ => i.left,
        };
        self.left = Some(left);
        // The curve only eases, so its errors all stop the car short.
        let left = left + t.late_aim + t.late_aim_slope * slope.powi(4);
        self.pressed = if a0 <= -t.lamp_on - slope && !self.anew {
            self.pressed + dt
        } else {
            0.
        };
        self.lit = self.pressed >= t.lamp_time || (self.lit && a0 < -t.lamp_off - slope);
        self.lamps = (self.lamps || self.lit) && v > 0.02 && there > 0.;
        // Harder braking than the curve ever asks for is the plan's, and so is its release.
        let release = if a0 < -t.late_accel - slope {
            t.late_release.max(jerk)
        } else {
            t.late_release
        };
        let toward = |goal: f64| ((goal - a0) / dt).clamp(-t.late_jerk, release);
        // Stopping short is allowed only up to `lamp_room`.
        let short = left - v * v / (2. * floor);
        let keep = there * (1. - smoothstep((short - t.lamp_room) / t.lamp_width));
        // The easing of a lit brake starts sooner than a press may be held back.
        let below = if self.lit {
            t.ease_speed + t.ease_speed_slope * slope
        } else {
            t.late_speed
        };
        if there < 1. || v >= below || v <= 0.05 || !(self.lit || i.may_wait) {
            self.pressing = false;
            return if self.lamps {
                jerk.min(toward(-floor * keep))
            } else if a0 > STOP_ACCEL {
                // A landing may have eased the brake already: what is left goes no faster.
                jerk.min(i.rise)
            } else {
                jerk
            };
        }
        // Where the car will be when it answers to this request. A press also takes time to build.
        let delay = t.late_delay + if self.lit { 0. } else { t.late_build };
        let soon = (v + a0.min(0.) * delay).max(0.05);
        let ahead = left - 0.5 * (v + soon) * delay;
        let most = t.late_gain_max * smoothstep(v / t.late_ease);
        let gain = landing_gain(soon, ahead, floor).min(most);
        let curve = -(floor + gain * v);
        // Once lit the braking no longer deepens unless it would stop the car too late: it eases to
        // `floor` without a second press. Too late for a gentle stop at the stop distance, it uses
        // up some of that instead.
        let need = -soon * soon / (2. * (ahead + t.late_slack).max(0.2));
        // A lead that still moves may be braking harder by the moment: then all of it.
        let deepest = -t.late_accel - slope;
        let deepest = match self.lit {
            true if i.fixed => need.max(deepest),
            true => need,
            false => deepest,
        };
        let curve = curve.max(a0.min(deepest));
        self.pressing |= gain >= t.late_gain.min(most);
        let eased = if self.lamps {
            toward(curve * if gain > 0. { 1. } else { keep })
        } else if self.pressing {
            toward(curve.min(-t.lamp_on - 0.05 - slope))
        } else {
            // Not yet. Uphill the slope alone would stop the car short with the lamps off.
            jerk.max(toward(0.))
        };
        // More than `late_miss` past the stop distance the plan may brake harder.
        let spare = if i.fixed { 0.3 } else { 0.1 };
        if landing_gain(soon, ahead + t.late_miss, floor) >= t.late_gain_max
            || need < a0 - spare
            || self.nearer
        {
            jerk.min(eased)
        } else {
            eased
        }
    }
}

/// A stop at a line with no lead before it, along the same curve.
#[derive(Debug, Default)]
pub struct SignalStop {
    landing: Landing,
    uphill: f64,
    hill: StopHill,
}

pub struct Line {
    pub speed: f64,
    /// The last request, and what the plan asks for now.
    pub accel: f64,
    pub plan: f64,
    /// Distance (m) to where the plan stops the car.
    pub left: f64,
    pub pitch: f64,
    pub dt: f64,
}

impl SignalStop {
    pub fn reset(&mut self) {
        self.landing = Landing::default();
    }

    pub fn update(&mut self, i: &Line) -> f64 {
        if ![i.speed, i.accel, i.plan, i.left]
            .iter()
            .all(|x| x.is_finite())
            || i.dt <= 0.
        {
            self.reset();
            return i.plan;
        }
        let mut t = Tuning::DEFAULT;
        // Past the line is worse than short of it.
        t.late_miss = 0.;
        t.late_aim = -0.3;
        t.late_aim_slope = 0.;
        self.uphill += (uphill_gravity(i.pitch) - self.uphill) * (i.dt / 0.5).min(1.);
        let there = 1. - t.steep(self.hill.update(self.uphill, i.speed, i.dt));
        t.roll_accel -= self.uphill * there;
        let jerk = (i.plan - i.accel) / i.dt;
        let next = self.landing.jerk(
            &Approach {
                speed: i.speed,
                accel: i.accel,
                left: i.left,
                // Nothing cuts in here; the line itself is only seen better.
                distance: 0.,
                moves: i.speed,
                radar: true,
                there,
                fixed: false,
                may_wait: true,
                jerk,
                rise: jerk,
                dt: i.dt,
            },
            &t,
        );
        i.accel + next * i.dt
    }
}
