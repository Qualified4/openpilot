use super::{safety_gap::SafetyGap, trajectory, TIMES};
use crate::{carrot::CarrotPlanner, lead::Lead, types::Personality, Error};

/// How far ahead a lead must stay clear.
const HORIZON: f64 = 5.;
/// A lead nearer than this many seconds is close, however small the gap setting is.
const CLOSE_TIME: f64 = 1.5;

/// The gap this frame's MPC wants to a lead, known before it runs.
pub struct Clearance {
    speed: f64,
    following: f64,
    brake: f64,
    stop: f64,
    safe: Option<SafetyGap>,
}

/// The state this frame's MPC starts from.
pub struct Frame {
    pub personality: Personality,
    pub speed: f64,
    pub acceleration: f64,
    /// The following time of the frame before.
    pub previous_following: f64,
    pub safety_distance: bool,
}

impl Clearance {
    pub fn new(carrot: &CarrotPlanner, frame: &Frame) -> Result<Self, Error> {
        let Frame {
            personality,
            speed,
            acceleration,
            ..
        } = *frame;
        let brake = carrot.comfort_brake;
        let following = carrot
            .next_following_time(personality, speed, acceleration)?
            .max(frame.previous_following);
        let safe = if frame.safety_distance {
            // Without the slow ramp from an earlier setting, which can only make the gap smaller.
            // Uses the immutable gap-tier curve (`for_personality`), independent of deprecated
            // `LeadDecelGap1-4` settings.
            Some(SafetyGap::for_personality(
                personality.index(),
                0.,
                brake,
                acceleration,
                &mut None,
            )?)
        } else {
            None
        };
        Ok(Self {
            speed,
            following,
            brake,
            stop: carrot.config.stop_distance,
            safe,
        })
    }

    /// No lead there, or one that stays farther than the wanted gap while this car holds its speed.
    pub fn of(&self, lead: &Lead) -> bool {
        if !lead.status {
            return true;
        }
        let (path, _, _) = trajectory::lead(lead, self.speed, self.stop);
        // A bump release must clear both the old envelope and the current ACC profile.
        let response = self
            .safe
            .map(|gap| gap.following_profile(self.speed).for_lead(self.speed, lead));
        lead.valid_for_tuning()
            && lead.v_rel >= 0.
            && lead.d_rel > CLOSE_TIME * self.speed
            && TIMES
                .iter()
                .zip(path)
                .filter(|(time, _)| **time < HORIZON)
                .all(|(time, [position, speed])| {
                    // `lead` may move a close lead away for the solver. Measure from where it is.
                    let gap = lead.d_rel + (position - path[0][0]) - self.speed * time;
                    gap > self.wanted(speed)
                        && response.is_none_or(|profile| {
                            gap > profile.desired(self.speed, speed, self.stop)
                        })
                })
    }

    fn wanted(&self, lead_speed: f64) -> f64 {
        let following = trajectory::desired_distance(
            self.speed,
            lead_speed,
            self.following,
            self.brake,
            self.stop,
        );
        match self.safe {
            Some(safe) => following.max(safe.desired(self.speed, lead_speed, self.stop)),
            None => following,
        }
    }

    #[cfg(test)]
    pub fn for_test(speed: f64, following: f64) -> Self {
        Self {
            speed,
            following,
            brake: 2.5,
            stop: 6.,
            safe: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parameters::Parameters;

    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(0)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    fn frame(previous_following: f64, safety_distance: bool) -> Frame {
        Frame {
            personality: Personality::Standard,
            speed: 8.5,
            acceleration: -0.5,
            previous_following,
            safety_distance,
        }
    }

    #[test]
    fn the_gap_uses_this_frames_following_time() {
        let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
        // The previous plan ended with a short gap. This frame asks for more.
        carrot.config.gaps.gaps = [1.8; 4];
        carrot.following.value = 1.7;
        let clearance = Clearance::new(&carrot, &frame(0.8, false)).unwrap();
        assert_eq!(carrot.following.value, 1.7, "only the MPC advances it");
        let mpc = carrot
            .following_time(Personality::Standard, 8.5, -0.5)
            .unwrap();
        assert!(mpc > 1.7);
        assert_eq!(clearance.following, mpc);
        // The other way round the longer one of the frame before still counts.
        let clearance = Clearance::new(&carrot, &frame(2.5, false)).unwrap();
        assert_eq!(clearance.following, 2.5);
    }

    #[test]
    fn the_safety_gap_uses_this_frames_setting() {
        let carrot = CarrotPlanner::new(&mut Settings).unwrap();
        let wanted = |personality| {
            let clearance = Clearance::new(
                &carrot,
                &Frame {
                    personality,
                    ..frame(0., true)
                },
            )
            .unwrap();
            clearance.safe.unwrap().desired(8.5, 8.5, 6.)
        };
        let (before, now) = (
            wanted(Personality::Aggressive),
            wanted(Personality::MoreRelaxed),
        );
        assert!(now > before);
        // What the MPC uses while it still ramps from the old tier is never more.
        let mut ramp = Some(1. / crate::following::LEAD_DECELS[Personality::Aggressive.index()]);
        let ramped = SafetyGap::for_personality(
            Personality::MoreRelaxed.index(),
            0.05,
            carrot.comfort_brake,
            -0.5,
            &mut ramp,
        )
        .unwrap();
        assert!(ramped.desired(8.5, 8.5, 6.) <= now);
    }

    #[test]
    fn bump_release_clearance_ignores_deprecated_lead_decel_setting() {
        let mut carrot_a = CarrotPlanner::new(&mut Settings).unwrap();
        let mut carrot_b = CarrotPlanner::new(&mut Settings).unwrap();
        carrot_a.config.lead_decel = [3.0; 4];
        carrot_b.config.lead_decel = [10.0; 4];
        let f = frame(0., true);
        let ca = Clearance::new(&carrot_a, &f).unwrap();
        let cb = Clearance::new(&carrot_b, &f).unwrap();
        assert_eq!(ca.wanted(8.5), cb.wanted(8.5));
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: 18.0,
            v_lead: 8.5,
            v_rel: 0.0,
            a_lead_k: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        assert_eq!(ca.of(&lead), cb.of(&lead));
    }

    #[test]
    fn the_early_closing_boost_only_widens_the_bump_release_clearance() {
        let carrot = CarrotPlanner::new(&mut Settings).unwrap();
        for (speed, lead_speed) in [(20., 14.), (20., 16.), (16.7, 15.), (12., 10.), (12., 6.)] {
            let clearance = Clearance::new(
                &carrot,
                &Frame {
                    speed,
                    ..frame(0., true)
                },
            )
            .unwrap();
            let safe = clearance.safe.unwrap();
            let raw = safe.distance(speed, clearance.stop) - safe.equivalence(lead_speed)
                + safe.comfort_time * speed
                + safe.raw_closing(speed, lead_speed);
            let wanted = clearance.wanted(lead_speed);
            assert!(
                wanted >= raw - 1e-9,
                "{speed} {lead_speed}: {wanted} < {raw}"
            );
            if lead_speed < 8. {
                assert!((safe.desired(speed, lead_speed, clearance.stop) - raw).abs() < 1e-9);
            }
        }
    }
}
