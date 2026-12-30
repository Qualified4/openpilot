//! Where the car is on the speed bump that `hda_bump` slows for.
//!
//! The navigation distance runs out up to 12 m after the wheels reach the bump, so the wheels decide:
//! the front wheels' impact releases the brake, the rear wheels' impact ends the deceleration.
//! After a long announcement the distance can still show 33 m on the bump. An impact that far out
//! may be another bump, so it only releases the brake.
//! Without an impact nothing changes and the distance still ends it.
//! Thresholds come from the owner's routes 4b6 and 4bb (`livePose`, 20 Hz).
use serde::Deserialize;

/// Within this distance an impact is the bump's own: the rear wheels end the deceleration.
const NEAR_M: f64 = 20.;
/// The distance can run out this late. An impact this far out only releases the brake.
const REACH_M: f64 = 35.;
const MIN_SPEED: f64 = 2.;
const ACC_Z: f64 = 1.3;
const GYRO_Y: f64 = 0.08;
/// Two hits in a row must be this close, or they are not the same impact.
const MAX_PAIR_NS: u64 = 80_000_000;
const MAX_AGE: f64 = 0.3;
const MAX_FUTURE: f64 = 0.05;
/// The rear wheels follow the front ones within this time...
const REAR_NS: std::ops::RangeInclusive<u64> = 200_000_000..=900_000_000;
/// ...and after most of the 2.84 m wheelbase.
const REAR_TRAVEL_M: f64 = 1.7;
/// The body keeps bouncing this long after an impact. It must not count for the next bump.
const SETTLE_NS: u64 = 1_000_000_000;
/// A target that moves this far is another bump. Near a bump it never moved by 1 m in the 84 minutes
/// of both routes, and two kinds of bump can be mapped close together.
const OTHER_BUMP_M: f64 = 1.5;

/// One valid `livePose` sample.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct PoseSample {
    pub mono_ns: u64,
    /// Vertical acceleration in the device frame, m/s².
    pub acc_z: f64,
    /// Pitch rate in the device frame, rad/s.
    pub gyro_y: f64,
}

impl PoseSample {
    fn usable(self, now: f64) -> bool {
        let age = now - self.mono_ns as f64 * 1e-9;
        self.mono_ns != 0
            && self.acc_z.is_finite()
            && self.gyro_y.is_finite()
            && (-MAX_FUTURE..=MAX_AGE).contains(&age)
    }

    fn hits(self) -> bool {
        self.acc_z.abs() >= ACC_Z && self.gyro_y.abs() >= GYRO_Y
    }
}

pub(super) struct Sample {
    pub now: f64,
    pub pose: Option<PoseSample>,
    pub odometer: f64,
    /// Distance to the bump that is slowing the car, if there is one.
    pub bump: Option<f64>,
    pub v_ego: f64,
    /// Speed in the unit of the speed targets, km/h.
    pub ego_kph: f64,
}

/// What is left of the bump deceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Limit {
    Full,
    /// The front wheels are over: never ask for less than this speed.
    AtLeast(f64),
    Ended,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    Approaching,
    FrontOver {
        at_ns: u64,
        odometer: f64,
        /// The front impact's pitch direction, until something else follows it.
        impact: Option<bool>,
        hold_kph: f64,
        /// Cleared once something else sets the speed, so that the release is not announced twice.
        announce: bool,
        /// The impact was beyond `NEAR_M`: the rear wheels do not end this bump.
        far: bool,
    },
    Over,
}

#[derive(Clone, Debug)]
pub(super) struct BumpCrossing {
    phase: Phase,
    /// Where the bump of `phase` is on the odometer. It outlives gaps in the announcement.
    target: Option<f64>,
    /// When this bump came within reach. Older samples say nothing about it.
    armed_ns: Option<u64>,
    /// Number of the last front impact.
    crossing: u32,
    /// Newest sample, and whether it was a hit.
    last: Option<(u64, bool)>,
    settled_ns: u64,
    odometer: f64,
}

impl Default for BumpCrossing {
    fn default() -> Self {
        Self {
            phase: Phase::Approaching,
            target: None,
            armed_ns: None,
            crossing: 0,
            last: None,
            settled_ns: 0,
            odometer: 0.,
        }
    }
}

impl BumpCrossing {
    pub fn update(&mut self, s: &Sample) -> Limit {
        if !s.odometer.is_finite() || s.odometer < self.odometer {
            *self = Self {
                crossing: self.crossing,
                ..Self::default()
            };
        }
        self.odometer = s.odometer;
        let bump = s.bump.map(|distance| s.odometer + distance);
        let passed = bump.is_none() && self.target.is_some_and(|target| s.odometer >= target);
        let other = bump.is_some_and(|bump| {
            !self
                .target
                .is_some_and(|target| (bump - target).abs() < OTHER_BUMP_M)
        });
        if passed || other {
            self.phase = Phase::Approaching;
            self.armed_ns = None;
            self.target = None;
        }
        let Some(distance) = s.bump.filter(|_| s.odometer.is_finite()) else {
            self.pause();
            return Limit::Full;
        };
        self.target = bump;
        if distance <= REACH_M && s.v_ego > MIN_SPEED {
            if self.armed_ns.is_none() {
                // A hit from before, on another bump or on none, is no half of this impact.
                self.pause();
                self.armed_ns = Some((s.now.max(0.) * 1e9).round() as u64);
            }
        } else {
            self.armed_ns = None;
        }
        if let Some(pose) = self.hit(s) {
            self.impact(s, distance, pose);
        }
        match &mut self.phase {
            Phase::Approaching => Limit::Full,
            Phase::FrontOver { hold_kph, .. } => {
                if s.ego_kph.is_finite() {
                    // carrotMan carries whole km/h: rounding down would brake.
                    *hold_kph = hold_kph.max(s.ego_kph.ceil());
                }
                Limit::AtLeast(*hold_kph)
            }
            Phase::Over => Limit::Ended,
        }
    }

    /// No bump or no car on this tick. What happened on the bump stays known, but samples on both
    /// sides of the gap are no pair.
    pub fn pause(&mut self) {
        self.last = self.last.map(|(at, _)| (at, false));
    }

    /// The number of the crossing whose braking is over, while the bump sets the speed.
    pub fn announced(&mut self, bump_sets_speed: bool) -> Option<u32> {
        let Phase::FrontOver { announce, .. } = &mut self.phase else {
            return None;
        };
        *announce &= bump_sets_speed;
        announce.then_some(self.crossing)
    }

    fn impact(&mut self, s: &Sample, distance: f64, pose: PoseSample) {
        let near = distance <= NEAR_M;
        match self.phase {
            Phase::FrontOver { far: true, .. } if !near => return,
            Phase::Approaching | Phase::FrontOver { far: true, .. } => {
                self.crossing = self.crossing.wrapping_add(1);
                self.phase = Phase::FrontOver {
                    at_ns: pose.mono_ns,
                    odometer: s.odometer,
                    impact: Some(pose.gyro_y > 0.),
                    hold_kph: 0.,
                    announce: true,
                    far: !near,
                };
            }
            Phase::FrontOver {
                at_ns,
                odometer,
                impact,
                ..
            } if impact != Some(pose.gyro_y > 0.)
                && pose
                    .mono_ns
                    .checked_sub(at_ns)
                    .is_some_and(|age| REAR_NS.contains(&age))
                && s.odometer - odometer >= REAR_TRAVEL_M =>
            {
                self.phase = Phase::Over;
            }
            _ => return,
        }
        self.settled_ns = pose.mono_ns.saturating_add(SETTLE_NS);
    }

    /// The second of two hits in a row on this bump. A repeated, stale, broken or older sample is
    /// never one.
    fn hit(&mut self, s: &Sample) -> Option<PoseSample> {
        let Some(pose) = s.pose.filter(|pose| pose.usable(s.now)) else {
            self.last = None;
            return None;
        };
        match self.last {
            Some((at, _)) if pose.mono_ns == at => return None,
            Some((at, _)) if pose.mono_ns < at => {
                // The clock restarted: times from before it mean nothing.
                self.last = Some((pose.mono_ns, false));
                self.settled_ns = 0;
                self.armed_ns = self.armed_ns.map(|_| pose.mono_ns);
                return None;
            }
            _ => {}
        }
        // Until the front wheels hit, what is left of the last bump does not count either.
        let settled = match self.phase {
            Phase::Approaching | Phase::FrontOver { far: true, .. } => self.settled_ns,
            _ => 0,
        };
        let hit = pose.hits()
            && pose.mono_ns >= settled
            && self.armed_ns.is_some_and(|armed| pose.mono_ns >= armed);
        let pair = hit
            && self
                .last
                .is_some_and(|(at, was)| was && pose.mono_ns - at < MAX_PAIR_NS);
        self.last = Some((pose.mono_ns, hit));
        if let Phase::FrontOver { impact, .. } = &mut self.phase {
            impact.take_if(|_| !hit);
        }
        pair.then_some(pose)
    }
}

#[cfg(test)]
mod tests;
