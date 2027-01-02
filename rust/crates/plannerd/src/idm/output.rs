//! From the plan to the request: rate limits, stop and start.
use super::estimate::Target;
use openpilot_control_policy::math::smoothstep;

/// The hydraulic brake is held at least this hard at the very end of a stop, m/s2. card uses the same.
pub const FINAL_BRAKE: f64 = -0.30;
/// Keep an established brake just below the observed lamp release threshold.
/// Do not step up a gentler stop merely to reach this value.
pub(super) const ESTABLISHED_BRAKE: f64 = -0.52;
/// Fastest change of the planned request, m/s3: the limit of card downwards. Letting go of the brake
/// and picking up drive are gentler, or every flicker of the lead's speed is felt.
const HARDER: f64 = 5.;
const SOFTER: f64 = 0.9;
/// Drive pickup after the stop has been released behind a moving lead, m/s3.
const LAUNCH: f64 = 2.5;
/// Letting go of the brake without a lead to follow, or of one that no lead was the reason for, m/s3.
const FREE: f64 = 4.;
/// Fastest change of the plan's request, m/s3, within this much of zero, m/s2. The gearbox shifts there,
/// and the logs show the least shake for 0.3 to 0.6 m/s3.
const NEAR_ZERO: f64 = 0.55;
const BAND: f64 = 0.35;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Motion {
    Normal,
    Calm,
    Launch,
}

#[derive(Debug, Default)]
pub(super) struct Shaper {
    pub request: f64,
    /// Rate that brings the value on the bus to the request, m/s3. card limits that value by it, so
    /// it must last until the value has arrived.
    pub jerk: f64,
    /// The value on the bus as far as known here.
    sent: f64,
    /// Frames in a row that the boundary has set the request, and the plan's request before them.
    bound: u32,
    before: f64,
    /// The brake comes from the driver, the experimental mode or a stop line that is gone, and the plan
    /// has not agreed to it.
    inherited: bool,
}

impl Shaper {
    /// Only constrain release, never add pressure or weaken a stronger request.
    /// Fade the extra margin out as the lead slows to a crawl.
    pub fn following_brake(&self, target: f64, lead_speed: f64, rolls: f64) -> f64 {
        if self.request > ESTABLISHED_BRAKE {
            return target;
        }
        let brake = ESTABLISHED_BRAKE - 0.16 * smoothstep((lead_speed - rolls) / rolls);
        target.min(self.request.max(brake))
    }

    /// A boundary that is gone after this many frames was a flicker of the lead's data.
    const FLICKER: u32 = 2;

    pub fn restart(&mut self, request: f64) {
        *self = Self {
            request,
            jerk: 0.,
            sent: request,
            bound: 0,
            before: request,
            inherited: request < 0.,
        };
    }

    /// Before the plan is made: after a flicker of the boundary go on from the plan's own request.
    /// The slow release would drag one false frame out into seconds of braking.
    pub fn settle(&mut self, boundary: f64) {
        if self.bound > 0 && boundary >= self.before.min(0.) {
            if self.bound <= Self::FLICKER {
                self.request = self.before;
            }
            self.bound = 0;
        }
    }

    /// The reason for the brake is gone, whatever the plan follows next.
    pub fn disown(&mut self) {
        self.inherited = self.request < 0.;
    }

    /// The lower of the comfort plan and the safety boundary. The plan moves within the jerk limits.
    /// The boundary passes as it is: card limits the value that it sends to 5 m/s3 in any case, and
    /// the same limit here once more would cost the metre that a hard stop is short of.
    /// `Motion::Calm`: the car rolls and needs no hard braking, so the request may take its time around zero.
    pub fn step(
        &mut self,
        target: f64,
        boundary: f64,
        follows: bool,
        motion: Motion,
        dt: f64,
    ) -> f64 {
        self.inherited &= self.request < 0. && target > self.request + SOFTER * dt;
        // At a confirmed launch the brake has already been handed back and the
        // request starts at zero. Leave rolling sign changes and brake release alone.
        let rise = if motion == Motion::Launch && self.request >= 0. {
            LAUNCH
        } else {
            SOFTER
        };
        let mut most = self.request + rise * dt;
        if motion == Motion::Calm && self.request.abs() < BAND {
            most = self.request + NEAR_ZERO * dt;
        }
        if self.request < 0. && (self.inherited || !follows) {
            most = most.max((self.request + FREE * dt).min(0.));
        }
        let mut least = self.request - HARDER * dt;
        if motion == Motion::Calm && self.request > -BAND {
            least = least.max(self.request.min(BAND) - NEAR_ZERO * dt);
        }
        let mut next = target.clamp(least, most);
        if boundary < 0. && boundary < next {
            if self.bound == 0 {
                self.before = next;
            }
            self.bound += 1;
            next = boundary;
        }
        self.request = next;
        self.jerk = (next - self.sent) / dt;
        self.sent += (next - self.sent).clamp(-HARDER * dt, HARDER * dt);
        next
    }
}

/// Standing still behind something, or about to.
#[derive(Debug, Default)]
pub(super) struct Stop {
    pub active: bool,
    /// The nearest that the lead has been since both stand, m.
    nearest: f64,
}

impl Stop {
    /// Below this speed the plan hands the stop over, m/s.
    pub const HANDOVER: f64 = 0.45;
    /// Slower leads are taken to stand, m/s (1.1 km/h).
    const LEAD_MOVES: f64 = 0.3;
    /// Distance that a lead must cover before the car follows it, m.
    const LEAD_LEAVES: f64 = 1.;
    /// Acceleration, m/s2, and distance, m, that show earlier that a moving lead really leaves.
    const LEAD_PULLS: f64 = 0.3;
    const LEAD_PULLED: f64 = 0.25;
    /// Free room that is worth closing from standstill, m.
    const WORTH_CLOSING: f64 = 3.;

    pub fn begin(&mut self, lead: Option<&Target>) {
        self.active = true;
        self.nearest = lead.map_or(f64::INFINITY, |lead| lead.gap);
    }

    /// The lead pulls away: it moves, and it has covered the distance or will have within a second, or
    /// it still gains speed after the first bit of road. Waiting for the whole metre alone would
    /// answer a second late. A lead that shuffles up is slowing down again by then.
    pub fn lead_leaves(&mut self, lead: &Target, room: f64) -> bool {
        self.nearest = self.nearest.min(lead.gap);
        let covered = lead.gap - self.nearest;
        let coming = covered + lead.speed + lead.accel.max(0.) / 2.;
        let pulls = lead.raw[2] > Self::LEAD_PULLS && covered >= Self::LEAD_PULLED;
        room > Self::WORTH_CLOSING
            || (lead.raw[1] > Self::LEAD_MOVES && (coming >= Self::LEAD_LEAVES || pulls))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_brief_lull_does_not_release_or_deepen_an_established_brake() {
        let mut s = Shaper::default();
        s.restart(-1.);
        assert!((s.following_brake(-0.2, 6., 2.) + 0.68).abs() < 1e-9);
        assert_eq!(s.following_brake(-2., 6., 2.), -2.);
        s.restart(-0.55);
        assert_eq!(s.following_brake(-0.2, 6., 2.), -0.55);
        s.restart(-0.3);
        assert_eq!(s.following_brake(-0.2, 6., 2.), -0.2);
    }

    #[test]
    fn the_request_does_not_rest_at_zero_between_drive_and_brake() {
        let steps = |from: f64, target: f64| {
            let mut s = Shaper::default();
            s.restart(from);
            (0..3)
                .map(|_| s.step(target, 0., true, Motion::Normal, 0.05))
                .collect::<Vec<_>>()
        };
        assert_eq!(steps(0.1, -0.2)[1..], [-0.2; 2]);
        let up = steps(-0.03, 0.2);
        assert!(up[0] > 0. && up[1] > up[0], "{up:?}");
    }

    #[test]
    fn a_calm_request_goes_through_zero_slowly_and_without_a_rest() {
        let run = |from: f64, target: f64| {
            let mut s = Shaper::default();
            s.restart(from);
            // Not a brake that somebody else began.
            s.inherited = false;
            let mut last = from;
            (0..60)
                .map(|_| {
                    let next = s.step(target, 0., true, Motion::Calm, 0.05);
                    let step = next - std::mem::replace(&mut last, next);
                    (next, step.abs() / 0.05)
                })
                .collect::<Vec<_>>()
        };
        for (from, target) in [(1., -1.), (-1., 1.)] {
            let rows = run(from, target);
            let near = rows.iter().filter(|(a, _)| a.abs() < BAND - 0.05);
            assert!(near.clone().count() > 15);
            for (accel, rate) in near {
                assert!((rate - NEAR_ZERO).abs() < 1e-9, "{accel}: {rate}");
            }
        }
        assert!(
            (run(1., -1.)[0].0 - 0.75).abs() < 1e-9,
            "quick outside the band"
        );
    }

    #[test]
    fn needed_braking_does_not_wait_around_zero() {
        let first = |motion, boundary| {
            let mut s = Shaper::default();
            s.restart(0.1);
            s.step(-3., boundary, true, motion, 0.05)
        };
        assert!((first(Motion::Normal, 0.) - (0.1 - HARDER * 0.05)).abs() < 1e-12);
        assert_eq!(first(Motion::Calm, -3.), -3., "the boundary passes even so");
    }

    #[test]
    fn one_frame_of_the_plan_never_changes_more_than_the_jerk_limits() {
        let mut s = Shaper::default();
        assert_eq!(s.step(-4., 0., true, Motion::Normal, 0.05), -0.25);
        // A brake of the plan's own behind a lead, the same without a lead, and one taken over.
        s.step(-4., 0., true, Motion::Normal, 0.05);
        assert_eq!(
            s.step(1., 0., true, Motion::Normal, 0.05),
            -0.5 + SOFTER * 0.05
        );
        s.restart(-4.);
        s.step(-4., 0., true, Motion::Normal, 0.05);
        assert_eq!(
            s.step(1., 0., false, Motion::Normal, 0.05),
            -4. + FREE * 0.05
        );
        s.restart(-4.);
        assert_eq!(
            s.step(1., 0., true, Motion::Normal, 0.05),
            -4. + FREE * 0.05
        );
        s.restart(0.);
        assert_eq!(
            s.step(-1., -3., true, Motion::Normal, 0.05),
            -3.,
            "the boundary must not wait"
        );
        assert_eq!(s.jerk, -60.);
    }

    #[test]
    fn a_lead_that_only_shuffles_does_not_start_the_car() {
        let mut stop = Stop::default();
        let lead = |gap, speed| Target {
            gap,
            speed,
            raw: [gap, speed, 0.],
            ..Target::default()
        };
        stop.begin(Some(&lead(3.5, 0.)));
        assert!(!stop.lead_leaves(&lead(3.5, 0.2), 0.));
        assert!(!stop.lead_leaves(&lead(3.9, 0.5), 0.4));
        assert!(stop.lead_leaves(&lead(4.1, 0.5), 0.6));
        assert!(stop.lead_leaves(&lead(7., 0.), 3.5));
    }

    #[test]
    fn a_lead_that_pulls_away_is_followed_after_a_quarter_metre() {
        let leaves = |gap: f64, speed: f64, accel: f64| {
            let lead = |gap, speed, accel| Target {
                gap,
                speed,
                accel,
                raw: [gap, speed, accel],
                ..Target::default()
            };
            let mut stop = Stop::default();
            stop.begin(Some(&lead(3.5, 0., 0.)));
            stop.lead_leaves(&lead(gap, speed, accel), gap - 3.5)
        };
        assert!(leaves(3.8, 0.35, 0.4));
        assert!(
            !leaves(3.6, 0.35, 0.4),
            "the first centimetres prove nothing"
        );
        assert!(!leaves(3.8, 0.35, -0.3), "it stops again");
        assert!(!leaves(3.8, 0.35, 0.), "it only rolls");
        assert!(!leaves(3.8, 0.2, 0.4), "it hardly moves");
    }

    #[test]
    fn a_flicker_of_the_boundary_leaves_no_brake_behind() {
        let after = |frames: usize| {
            let mut s = Shaper::default();
            s.restart(0.);
            for _ in 0..frames {
                s.settle(-3.);
                assert_eq!(
                    s.step(0., -3., true, Motion::Normal, 0.05),
                    -3.,
                    "the boundary acts at once"
                );
            }
            s.settle(0.);
            s.step(0., 0., true, Motion::Normal, 0.05)
        };
        assert_eq!([after(1), after(2)], [0., 0.]);
        // Real braking is let go of gently as before.
        assert!((after(3) - (-3. + SOFTER * 0.05)).abs() < 1e-12);
        // A boundary that only weakens keeps its hold.
        let mut s = Shaper::default();
        s.restart(0.);
        s.step(0., -3., true, Motion::Normal, 0.05);
        s.settle(-1.);
        assert_eq!(s.request, -3.);
    }
}
