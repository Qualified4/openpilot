//! Crossing a speed bump: when the car really goes over one, and the two small bounces of the face.
//! Thresholds come from the owner's routes 4b6 and 4bb (`livePose`, 20 Hz); the unannounced ones
//! from 4ce, where six bumps the navigation missed peaked at 2.6-5.5 m/s² and 0.27-0.48 rad/s over
//! 9-15 samples while the road's own jolts stayed single samples under 2.2 m/s² and 0.22 rad/s.
use super::{
    math::{clamp, sin},
    signals::Signals,
};
use std::f32::consts::PI;

/// Navigation must have announced the bump within this time...
const GUIDED_NS: u64 = 10_000_000_000;
/// ...and put it this close ahead.
const NEAR_M: f32 = 15.0;
/// The distance drops to zero before the wheels arrive: keep listening this long after it.
const ARM_SECS: f64 = 1.5;
const MIN_SPEED: f32 = 2.0;
const ACC_Z: f32 = 1.3;
const GYRO_Y: f32 = 0.08;
/// Without an announcement only a harder jolt counts.
const UNGUIDED_ACC_Z: f32 = 1.6;
const UNGUIDED_GYRO_Y: f32 = 0.18;
/// Two hits in a row must be this close, or they are not the same impact.
const MAX_PAIR_NS: u64 = 80_000_000;
const COOLDOWN_SECS: f64 = 2.0;
/// Front wheels, rear wheels, then back to rest.
pub const JOLT_SECS: f32 = 0.9;
const FRONT_END: f32 = 0.32;
const REAR_END: f32 = 0.68;

/// One valid `livePose` sample.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PoseSample {
    pub mono_ns: u64,
    /// Vertical acceleration in the device frame, m/s².
    pub acc_z: f32,
    /// Pitch rate in the device frame, rad/s.
    pub gyro_y: f32,
}

impl PoseSample {
    pub fn is_finite(self) -> bool {
        self.acc_z.is_finite() && self.gyro_y.is_finite()
    }

    fn hits(self, listen: Listen) -> bool {
        let (acc_z, gyro_y) = match listen {
            Listen::Guided => (ACC_Z, GYRO_Y),
            Listen::Unguided => (UNGUIDED_ACC_Z, UNGUIDED_GYRO_Y),
        };
        self.acc_z.abs() >= acc_z && self.gyro_y.abs() >= gyro_y
    }
}

/// How hard a jolt must be: softer for a bump the navigation announced close ahead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Listen {
    Guided,
    Unguided,
}

pub struct BumpWatch {
    guided_ns: Option<u64>,
    near_at: f64,
    /// Time of the newest sample, and how it was a hit, if it was one.
    last: Option<(u64, Option<Listen>)>,
    fired_at: f64,
    playing: bool,
}

impl Default for BumpWatch {
    fn default() -> Self {
        Self::new()
    }
}

impl BumpWatch {
    pub const fn new() -> Self {
        Self {
            guided_ns: None,
            near_at: f64::NEG_INFINITY,
            last: None,
            fired_at: f64::NEG_INFINITY,
            playing: false,
        }
    }

    /// Forgets the bump. Only the cooldown survives, moved along if the clock went back.
    pub fn reset(&mut self, now: f64) {
        *self = Self {
            fired_at: self.fired_at.min(now),
            ..Self::new()
        };
    }

    /// Seconds into the bounce, if one is playing. A P0/P1 `warning` ends it and prevents new ones.
    pub fn step(&mut self, now: f64, s: &Signals, warning: bool) -> Option<f32> {
        if !s.started || !s.car_fresh {
            self.reset(now);
            return None;
        }
        if let (Some(pose), Some((newest, _))) = (s.live_pose, self.last) {
            if pose.mono_ns < newest {
                self.reset(now);
                self.last = Some((pose.mono_ns, None));
                return None;
            }
        }
        // A 0 Hz service can stay alive indefinitely. Re-reading it must never
        // move the deadline, even while the distance latch is still armed.
        if let Some(ns) = s.bump_guided_ns.filter(|&ns| ns != 0) {
            self.guided_ns = Some(ns);
        }
        let now_ns = (now * 1e9).round() as u64;
        let guided = self
            .guided_ns
            .and_then(|ns| now_ns.checked_sub(ns))
            .is_some_and(|age| age <= GUIDED_NS);
        if guided && s.bump_distance > 0.0 && s.bump_distance <= NEAR_M {
            self.near_at = now;
        }
        let near = guided && now - self.near_at <= ARM_SECS + 1e-6;
        let listen = (!warning && s.v_ego > MIN_SPEED).then_some(if near {
            Listen::Guided
        } else {
            Listen::Unguided
        });
        let crossed = self.sample(s.live_pose, listen);
        if crossed && now - self.fired_at >= COOLDOWN_SECS - 1e-6 {
            self.fired_at = now;
            self.playing = true;
        }
        let age = (now - self.fired_at) as f32;
        self.playing &= !warning && age < JOLT_SECS;
        self.playing.then_some(age)
    }

    /// True on the second of two consecutive hits heard the same way.
    fn sample(&mut self, pose: Option<PoseSample>, listen: Option<Listen>) -> bool {
        let (Some(pose), Some(listen)) = (pose.filter(|p| p.is_finite()), listen) else {
            self.last = self.last.map(|(at, _)| (at, None));
            return false;
        };
        let hit = pose.hits(listen).then_some(listen);
        match self.last {
            // The UI frame came round before the next sample.
            Some((at, _)) if pose.mono_ns == at => false,
            last => {
                self.last = Some((pose.mono_ns, hit));
                hit.is_some()
                    && last.is_some_and(|(at, was)| was == hit && pose.mono_ns - at < MAX_PAIR_NS)
            }
        }
    }
}

/// What the bounce adds to the pose on screen. It follows the crossing's own clock instead of the
/// springs, which are too slow for 0.3 s hops.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JoltPose {
    /// Pixels, up is negative.
    pub y: f32,
    /// Radians.
    pub tilt: f32,
    /// Eye opening: wider in the air, a short wince on each landing.
    pub open: f32,
}

impl JoltPose {
    pub fn at(age: f32) -> Self {
        if !(0.0..JOLT_SECS).contains(&age) {
            return Self::default();
        }
        let arc = |from: f32, to: f32| sin(PI * clamp((age - from) / (to - from), 0.0, 1.0));
        let (front, rear) = (arc(0.0, FRONT_END), arc(FRONT_END, REAR_END));
        let rest = arc(REAR_END, JOLT_SECS);
        let wince = |at: f32| (1.0 - ((age - at) / 0.09).abs()).max(0.0);
        Self {
            y: -11.0 * front - 6.5 * rear + 1.6 * rest,
            tilt: 0.035 * front - 0.024 * rear + 0.005 * rest,
            open: 0.10 * front + 0.05 * rear - 0.12 * wince(FRONT_END) - 0.07 * wince(REAR_END),
        }
    }
}
