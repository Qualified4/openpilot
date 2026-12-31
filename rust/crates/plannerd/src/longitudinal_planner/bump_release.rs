use super::{CarrotPlanner, Input, LongitudinalPlanner};
use crate::{
    carrot::XState,
    idm,
    radar::Radar,
    types::{MpcSource, PlannerMode},
    Error,
};

/// What this frame knows before its MPC runs.
pub(super) struct Now<'a> {
    /// The leads the MPC is about to use.
    pub radar: &'a Radar,
    pub cruise: f64,
    pub blocked: bool,
}

impl LongitudinalPlanner {
    /// Once the front wheels are on a speed bump its braking has no purpose, but the plan takes about
    /// half a second to unwind it. Start this plan from zero acceleration instead, once per bump.
    /// Only braking for the cruise target is dropped: whatever else slows the car keeps its plan.
    pub(super) fn release_bump_brake(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        now: Now<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<(), Error> {
        let crossing = input
            .carrot
            .current_navigation(clock)
            .and_then(|navigation| navigation.bump_released);
        let car = input.carrot.car;
        if !is_new(&mut self.bump_released, crossing) || self.target_acceleration >= 0. {
            return Ok(());
        }
        let plan = Plan {
            mode: self.mode,
            source: self.mpc.source,
            solved: self.mpc.solution_status == 0,
            state: carrot.x_state,
            // Fresh carState and radarState: no lead must mean no lead, not no radar.
            observed: input.long_active_checks && input.lead_tuning_checks,
            stopping: self.should_stop
                || self.fcw
                || input.emergency
                || input.force_deceleration
                || car.brake_pressed
                || now.blocked
                || now.cruise < car.v_ego,
        };
        let clear = Clear {
            speed: car.v_ego,
            level: input.carrot.personality.index(),
        };
        let [radar, fast] = &input.reported;
        if plan.brakes_only_for_cruise(&[now.radar, radar, fast], &clear) {
            self.idm.release_brake();
        }
        Ok(())
    }
}

/// True the first time a crossing number is seen. Gaps and other sources in between do not make the
/// same crossing new again.
fn is_new(last: &mut Option<u32>, crossing: Option<u32>) -> bool {
    let Some(crossing) = crossing else {
        return false;
    };
    last.replace(crossing) != Some(crossing)
}

/// How this car drives past the bump.
struct Clear {
    speed: f64,
    level: usize,
}

/// Why the car slows down: the previous plan, and everything in this frame that could take over.
struct Plan {
    mode: PlannerMode,
    source: MpcSource,
    solved: bool,
    state: XState,
    observed: bool,
    stopping: bool,
}

impl Plan {
    /// `radars` are the views of this frame. A lead that is not clear in one of them counts.
    fn brakes_only_for_cruise(&self, radars: &[&Radar], drive: &Clear) -> bool {
        let clear = |radar: &Radar| {
            let leads = [&radar.lead_one, &radar.lead_two, &radar.lead_cut_in_risk];
            leads
                .iter()
                .all(|lead| !lead.fcw && idm::clear_ahead(lead, drive.speed, drive.level))
        };
        self.mode == PlannerMode::Acc
            && self.source == MpcSource::Cruise
            && self.solved
            && self.observed
            && !self.stopping
            && matches!(
                self.state,
                XState::Lead | XState::Cruise | XState::E2eCruise
            )
            && radars.iter().all(|radar| clear(radar))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;

    const SPEED: f64 = 8.5;
    const DRIVE: Clear = Clear {
        speed: SPEED,
        level: 0,
    };

    fn plan() -> Plan {
        Plan {
            mode: PlannerMode::Acc,
            source: MpcSource::Cruise,
            solved: true,
            state: XState::Cruise,
            observed: true,
            stopping: false,
        }
    }

    fn releases(plan: &Plan, radar: &Radar) -> bool {
        plan.brakes_only_for_cruise(&[radar], &DRIVE)
    }

    fn lead(d_rel: f64, v_rel: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            radar_track_id: 3,
            d_rel,
            v_rel,
            v_lead: SPEED + v_rel,
            a_lead_tau: 1.5,
            ..Lead::default()
        }
    }

    /// The same lead in each place radard can report one.
    fn places(lead: Lead) -> [Radar; 3] {
        let none = Radar::default();
        [
            Radar {
                lead_one: lead,
                ..none
            },
            Radar {
                lead_two: lead,
                ..none
            },
            Radar {
                lead_cut_in_risk: lead,
                ..none
            },
        ]
    }

    #[test]
    fn a_free_road_or_a_far_lead_is_cruise_braking() {
        assert!(releases(&plan(), &Radar::default()));
        for radar in places(lead(25., 0.2)) {
            assert!(releases(&plan(), &radar));
        }
    }

    #[test]
    fn a_close_lead_new_in_this_frame_keeps_the_braking() {
        // The previous plan had no lead at all: it only knows the cruise target.
        for (distance, speed) in [(5., 0.), (10., 0.), (12., 0.), (8., 1.)] {
            for radar in places(lead(distance, speed)) {
                assert!(!releases(&plan(), &radar), "{distance} m, {speed} m/s");
            }
        }
    }

    #[test]
    fn a_close_lead_that_pulls_away_is_not_clear_yet() {
        let [close, far] = [12.7, 12.8].map(|distance| places(lead(distance, 3.)));
        assert!(close
            .iter()
            .all(|radar| !plan().brakes_only_for_cruise(&[radar], &DRIVE)));
        assert!(far
            .iter()
            .all(|radar| plan().brakes_only_for_cruise(&[radar], &DRIVE)));
    }

    #[test]
    fn a_dangerous_or_unclear_lead_keeps_the_braking() {
        let changes: [fn(&mut Lead); 8] = [
            |l| l.v_rel = -0.1,
            |l| l.a_lead_k = -2.,
            |l| l.fcw = true,
            |l| l.d_rel = f64::NAN,
            |l| l.v_rel = f64::NAN,
            |l| l.v_lead = f64::NAN,
            |l| l.a_lead_k = f64::NAN,
            |l| l.d_rel = -1.,
        ];
        for (index, change) in changes.iter().enumerate() {
            let mut lead = lead(25., 0.2);
            change(&mut lead);
            for radar in places(lead) {
                assert!(!releases(&plan(), &radar), "{index}");
            }
        }
    }

    #[test]
    fn a_lead_dropped_for_broken_values_keeps_the_braking() {
        let breakages: [fn(&mut Lead); 5] = [
            |l| l.a_lead_tau = -1.,
            |l| l.a_lead_tau = f64::NAN,
            |l| l.d_rel = 0.,
            |l| l.v_lead = f64::INFINITY,
            |l| (l.a_lead_tau, l.fcw) = (-1., true),
        ];
        for breakage in breakages {
            // Far enough to be clear, were its values sound.
            let mut broken = lead(25., 0.2);
            breakage(&mut broken);
            for reported in &places(broken)[..2] {
                let used = reported.without_unusable_leads();
                assert!(!used.lead_one.status && !used.lead_two.status);
                assert!(plan().brakes_only_for_cruise(&[&used], &DRIVE));
                for views in [[&used, reported, &used], [&used, &used, reported]] {
                    assert!(!plan().brakes_only_for_cruise(&views, &DRIVE));
                }
            }
        }
        // A collision warning counts without a lead, too.
        for reported in places(Lead {
            fcw: true,
            ..Lead::default()
        }) {
            assert!(!plan().brakes_only_for_cruise(&[&reported], &DRIVE));
        }
        let sound = places(lead(25., 0.2))[0];
        let used = sound.without_unusable_leads();
        assert!(used.lead_one.status);
        assert!(plan().brakes_only_for_cruise(&[&used, &sound, &sound], &DRIVE));
    }

    #[test]
    fn other_reasons_to_slow_keep_their_braking() {
        let changes: [fn(&mut Plan); 10] = [
            |p| p.source = MpcSource::Lead0,
            |p| p.source = MpcSource::Lead1,
            |p| p.source = MpcSource::E2e,
            |p| p.mode = PlannerMode::Blended,
            |p| p.solved = false,
            |p| p.observed = false,
            |p| p.stopping = true,
            |p| p.state = XState::E2eStop,
            |p| p.state = XState::E2ePrepare,
            |p| p.state = XState::E2eStopped,
        ];
        for change in changes {
            let mut plan = plan();
            change(&mut plan);
            assert!(!releases(&plan, &Radar::default()));
        }
    }

    #[test]
    fn one_crossing_releases_once() {
        let mut last = None;
        let seen = [
            None,
            Some(1),
            Some(1),
            None,
            None,
            Some(1),
            Some(2),
            None,
            Some(2),
        ];
        let new = seen.map(|crossing| is_new(&mut last, crossing));
        let first = [1, 6];
        assert_eq!(new, std::array::from_fn(|i| first.contains(&i)));
    }

    #[test]
    fn only_a_numbered_front_impact_is_a_release() {
        use crate::carrot::bump_released;
        assert_eq!(bump_released("bump_front_over:12"), Some(12));
        for reason in [
            "",
            "hda_bump",
            "bump_front_over",
            "bump_front_over:",
            "bump_front_over:-1",
        ] {
            assert_eq!(bump_released(reason), None);
        }
    }
}
