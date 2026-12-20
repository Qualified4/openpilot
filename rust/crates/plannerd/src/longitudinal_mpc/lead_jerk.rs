#![allow(dead_code)]
use crate::lead::Lead;
use openpilot_control_policy::math::smoothstep;

/// A drop in lead distance between frames larger than this is a cut-in or a new car, not the same
/// one closing in.
const MAX_DISTANCE_DROP: f64 = 1.5;

/// A lead braking at least this hard now is not smoothed, whatever the margins say.
const HARD_BRAKE: f64 = -2.5;

/// What this frame knows about a present lead before the solve.
#[derive(Clone, Copy)]
pub(super) struct CurrentLead {
    /// Smallest danger margin of this frame's lead path from now to 3 s.
    pub margin: f64,
    pub a_lead: f64,
}

/// The danger margin of the last good ACC solution, kept for the next frame's jerk cost.
#[derive(Default)]
pub(super) struct LeadJerk {
    stored: Option<Stored>,
}

#[derive(Clone, Copy)]
struct Stored {
    margin: f64,
    track: i32,
    distance: f64,
}

impl LeadJerk {
    /// Jerk cost multiplier for this frame, consuming the stored margin.
    ///
    /// With ample danger margin (>= 15 m) the plan is smoothed 5x so the approach spreads its decel
    /// instead of peaking late; at 5 m or less it is 1x, so braking is never slowed. The margin is
    /// the smaller of the last good solution's and this frame's (`current`, one per present lead,
    /// lead two included). Any doubt gives 1x: no stored margin (first frame, after Blended, a
    /// failed solve or a reset), not following a lead, a different lead one than the stored one
    /// (cut-in or a track id gained or lost), a present lead braking at `HARD_BRAKE` or harder, or
    /// a non-finite value.
    pub fn scale(
        &mut self,
        following: bool,
        lead_one: &Lead,
        current: [Option<CurrentLead>; 2],
    ) -> f64 {
        let Some(stored) = self.stored.take() else {
            return 1.;
        };
        if !following || !stored.same_lead(lead_one) {
            return 1.;
        }
        let mut margin = stored.margin;
        for lead in current.into_iter().flatten() {
            if !lead.margin.is_finite() || !lead.a_lead.is_finite() || lead.a_lead <= HARD_BRAKE {
                return 1.;
            }
            margin = margin.min(lead.margin);
        }
        1. + 4. * smoothstep((margin - 5.) / (15. - 5.))
    }

    /// Keep `margin` for the next frame. Only call it after a successful ACC solve that followed
    /// lead one; anything else leaves the next frame at 1x.
    pub fn record(&mut self, margin: f64, lead_one: &Lead) {
        self.stored = margin.is_finite().then_some(Stored {
            margin,
            track: lead_one.radar_track_id,
            distance: lead_one.d_rel,
        });
    }

    pub fn clear(&mut self) {
        self.stored = None;
    }
}

impl Stored {
    fn same_lead(self, lead: &Lead) -> bool {
        // A track id gained or lost is a source switch (vision <-> radar), not proof of the same car.
        let same_track = if self.track >= 0 || lead.radar_track_id >= 0 {
            self.track == lead.radar_track_id
        } else {
            true
        };
        lead.status
            && lead.d_rel.is_finite()
            && self.distance - lead.d_rel < MAX_DISTANCE_DROP
            && same_track
    }
}

#[cfg(test)]
mod tests {
    use super::{CurrentLead, LeadJerk};
    use crate::lead::Lead;

    fn at(margin: f64) -> Option<CurrentLead> {
        Some(CurrentLead { margin, a_lead: 0. })
    }

    fn lead(track: i32, d_rel: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: track,
            d_rel,
            ..Lead::default()
        }
    }

    fn recorded(margin: f64) -> LeadJerk {
        let mut jerk = LeadJerk::default();
        jerk.record(margin, &lead(7, 40.));
        jerk
    }

    #[test]
    fn ample_margin_on_the_same_lead_gives_five_times() {
        for margin in [15., 20., 100., 1000.] {
            let scale = recorded(margin).scale(true, &lead(7, 39.5), [at(30.), None]);
            assert_eq!(scale, 5., "{margin}");
        }
        let mut previous = 1.;
        for step in 0..=200 {
            let margin = 5. + f64::from(step) * 0.05;
            let scale = recorded(margin).scale(true, &lead(7, 40.), [None, None]);
            assert!((1. ..=5.).contains(&scale) && scale >= previous);
            previous = scale;
        }
    }

    #[test]
    fn near_danger_or_without_a_followed_lead_it_is_one() {
        for margin in [-10., 0., 4.9, 5., f64::NAN, f64::INFINITY] {
            assert_eq!(
                recorded(margin).scale(true, &lead(7, 40.), [None, None]),
                1.
            );
        }
        assert_eq!(recorded(30.).scale(false, &lead(7, 40.), [None, None]), 1.);
        let gone = Lead {
            status: false,
            ..lead(7, 40.)
        };
        assert_eq!(recorded(30.).scale(true, &gone, [None, None]), 1.);
    }

    #[test]
    fn a_cut_in_first_frame_is_one() {
        // Another track, or the same track id with the distance suddenly much shorter.
        assert_eq!(
            recorded(30.).scale(true, &lead(9, 39.), [at(30.), None]),
            1.
        );
        assert_eq!(
            recorded(30.).scale(true, &lead(7, 25.), [at(30.), None]),
            1.
        );
        // A vision lead (no track id) still needs the distance to be continuous.
        assert_eq!(
            recorded(30.).scale(true, &lead(-1, 20.), [at(30.), None]),
            1.
        );
    }

    #[test]
    fn this_frames_margin_of_either_lead_wins() {
        // Lead one close now even though the last solution had room.
        assert_eq!(recorded(30.).scale(true, &lead(7, 40.), [at(3.), None]), 1.);
        // Lead two close now.
        assert_eq!(
            recorded(30.).scale(true, &lead(7, 40.), [at(30.), at(2.)]),
            1.
        );
        assert_eq!(
            recorded(30.).scale(true, &lead(7, 40.), [at(30.), at(f64::NAN)]),
            1.
        );
        assert_eq!(
            recorded(30.).scale(true, &lead(7, 40.), [at(30.), at(16.)]),
            5.
        );
    }

    #[test]
    fn a_frame_without_a_good_acc_solve_leaves_the_next_one_at_one() {
        // Blended, a failed solve or reset input: the frame scales but does not record.
        let mut jerk = recorded(30.);
        assert_eq!(jerk.scale(true, &lead(7, 40.), [None, None]), 5.);
        assert_eq!(jerk.scale(true, &lead(7, 40.), [None, None]), 1.);
        // A planner reset.
        let mut jerk = recorded(30.);
        jerk.clear();
        assert_eq!(jerk.scale(true, &lead(7, 40.), [None, None]), 1.);
        // Back in ACC: one good solve brings it back.
        jerk.record(30., &lead(7, 40.));
        assert_eq!(jerk.scale(true, &lead(7, 40.), [None, None]), 5.);
    }

    #[test]
    fn a_track_id_gained_or_lost_is_not_the_same_lead() {
        // Radar 7 -> vision (-1), and vision -> radar 7, at the same distance.
        assert_eq!(
            recorded(30.).scale(true, &lead(-1, 40.), [at(30.), None]),
            1.
        );
        let mut vision = LeadJerk::default();
        vision.record(30., &lead(-1, 40.));
        assert_eq!(vision.scale(true, &lead(7, 40.), [at(30.), None]), 1.);
        // Vision -> vision with a continuous distance is the same lead.
        let mut vision = LeadJerk::default();
        vision.record(30., &lead(-1, 40.));
        assert_eq!(vision.scale(true, &lead(-1, 39.8), [at(30.), None]), 5.);
    }

    #[test]
    fn a_lead_braking_hard_now_is_one_on_its_first_frame() {
        let braking = |a_lead| {
            Some(CurrentLead {
                margin: 30.,
                a_lead,
            })
        };
        // The same car, ample stored and node margins, but braking hard this frame.
        for a_lead in [-2.5, -4., f64::NAN] {
            assert_eq!(
                recorded(30.).scale(true, &lead(7, 40.), [braking(a_lead), None]),
                1.
            );
            assert_eq!(
                recorded(30.).scale(true, &lead(7, 40.), [at(30.), braking(a_lead)]),
                1.
            );
        }
        assert_eq!(
            recorded(30.).scale(true, &lead(7, 40.), [braking(-2.4), None]),
            5.
        );
        // A softer brake that already shrinks this frame's 0-3 s margin is caught by the margin.
        assert_eq!(recorded(30.).scale(true, &lead(7, 40.), [at(4.), None]), 1.);
    }
}
