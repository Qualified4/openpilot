//! Stock-navigation ADASIS city turns (carState `vehicleNaviTurn*`, source 2) as an
//! AutoTurnControl input when no external navigation owns the turn.
//!
//! The result is a per-tick value handed straight to `auto_turn`; it is never written
//! into `NavigationState`, so nothing outlives the tick that produced it.

use super::CarState;

/// card reports the ADASIS receiver as source 2.
const ADASIS_SOURCE: u8 = 2;
/// card holds a passed city turn down to this distance.
const HOLD_END_M: f64 = -35.;
const MAX_DISTANCE_M: f64 = 2500.;
/// A first sighting closer than this (or than 3 s of travel) is a late, unusable turn.
const MIN_FIRST_M: f64 = 43.;
const MIN_FIRST_S: f64 = 3.;
/// Re-sightings of one turn stay within this of the first target, and the gap since the
/// last sighting is short in time or in travel (a dropout while stopped at a light).
const SAME_TARGET_M: f64 = 10.;
const DROPOUT_S: f64 = 3.;
const DROPOUT_M: f64 = 20.;
/// The driver rejects a turn only on its approach: an opposite blinker, or steering
/// against it for this long before the turn itself (`auto_turn`'s 43 m turn zone, where
/// setting up and unwinding the turn both steer against it).
const CANCEL_RANGE_M: f64 = 200.;
const STEER_CANCEL_S: f64 = 1.;
const STEER_CANCEL_MIN_M: f64 = 43.;
/// Steering already this far into the turn means a torque against it is unwinding.
const TURNED_IN_DEG: f64 = 15.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdasisTurn {
    /// 1 left, 2 right (Carrot `xTurnInfo`).
    pub turn_info: i64,
    pub distance: f64,
}

#[derive(Clone, Copy, Debug)]
struct Candidate {
    side: i64,
    target_odo: f64,
    last_seen: f64,
    last_odo: f64,
    usable: bool,
    approached: bool,
}

impl Candidate {
    fn continues(&self, now: f64, odo: f64) -> bool {
        now - self.last_seen <= DROPOUT_S || (odo - self.last_odo).abs() <= DROPOUT_M
    }
}

#[derive(Clone, Copy, Debug)]
struct Canceled {
    side: i64,
    target_odo: f64,
}

#[derive(Clone, Debug, Default)]
pub struct VehicleTurn {
    candidate: Option<Candidate>,
    canceled: Option<Canceled>,
    steer_against_since: Option<f64>,
}

impl VehicleTurn {
    /// `external`: external navigation is active or already supplied a turn.
    pub fn apply(
        &mut self,
        now: f64,
        odo: f64,
        car: Option<&CarState>,
        external: bool,
        auto_turn_control: i64,
    ) -> Option<AdasisTurn> {
        let car = car.filter(|car| {
            (1..=3).contains(&auto_turn_control)
                && !external
                && car.vehicle_navi_turn_source == ADASIS_SOURCE
                && now.is_finite()
                && odo.is_finite()
        });
        let Some(car) = car else {
            *self = Self::default();
            return None;
        };
        if self
            .canceled
            .is_some_and(|c| odo > c.target_odo - HOLD_END_M)
        {
            self.canceled = None;
        }
        let side = i64::from(car.vehicle_navi_turn_info);
        let distance = car.vehicle_navi_turn_distance;
        let observed = matches!(side, 1 | 2)
            && distance.is_finite()
            && distance > HOLD_END_M
            && distance <= MAX_DISTANCE_M;
        if !observed {
            if self.candidate.is_some_and(|c| !c.continues(now, odo)) {
                self.candidate = None;
            }
            self.steer_against_since = None;
            return None;
        }
        let target_odo = odo + distance;
        let same = self.candidate.is_some_and(|c| {
            c.side == side
                && (c.target_odo - target_odo).abs() <= SAME_TARGET_M
                && c.continues(now, odo)
        });
        let candidate = match self.candidate.filter(|_| same) {
            Some(prior) => Candidate {
                last_seen: now,
                last_odo: odo,
                ..prior
            },
            None => {
                self.steer_against_since = None;
                Candidate {
                    side,
                    target_odo,
                    last_seen: now,
                    last_odo: odo,
                    usable: distance >= MIN_FIRST_M.max(car.v_ego * MIN_FIRST_S),
                    approached: false,
                }
            }
        };
        let candidate = Candidate {
            approached: candidate.approached || distance > 0.,
            ..candidate
        };
        self.candidate = Some(candidate);

        if self.driver_rejects(car, side, distance, now) {
            self.canceled = Some(Canceled { side, target_odo });
        }
        let canceled = self
            .canceled
            .is_some_and(|c| c.side == side && (c.target_odo - target_odo).abs() <= SAME_TARGET_M);
        (candidate.usable && candidate.approached && !canceled).then_some(AdasisTurn {
            turn_info: side,
            distance,
        })
    }

    fn driver_rejects(&mut self, car: &CarState, side: i64, distance: f64, now: f64) -> bool {
        // Positive torque and angle steer left.
        let (opposite_blinker, against, turned_in) = if side == 1 {
            (
                car.right_blinker,
                car.steering_torque < 0.,
                car.steering_angle_deg > TURNED_IN_DEG,
            )
        } else {
            (
                car.left_blinker,
                car.steering_torque > 0.,
                car.steering_angle_deg < -TURNED_IN_DEG,
            )
        };
        let approaching = distance > 0. && distance <= CANCEL_RANGE_M;
        let steering = approaching
            && distance > STEER_CANCEL_MIN_M
            && car.steering_pressed
            && against
            && !turned_in;
        if steering {
            self.steer_against_since.get_or_insert(now);
        } else {
            self.steer_against_since = None;
        }
        (approaching && opposite_blinker)
            || self
                .steer_against_since
                .is_some_and(|since| now - since >= STEER_CANCEL_S)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(info: i8, distance: f64) -> CarState {
        CarState {
            v_ego: 10.,
            vehicle_navi_turn_info: info,
            vehicle_navi_turn_distance: distance,
            vehicle_navi_turn_source: ADASIS_SOURCE,
            ..CarState::default()
        }
    }

    /// Drives an approach at 10 m/s, 20 Hz, from `start` m to `end` m before the turn.
    fn approach(
        turn: &mut VehicleTurn,
        info: i8,
        start: f64,
        end: f64,
        mut edit: impl FnMut(f64, &mut CarState),
    ) -> Vec<(f64, Option<AdasisTurn>)> {
        let mut out = Vec::new();
        let mut distance = start;
        let mut tick = 0;
        while distance > end {
            let now = f64::from(tick) * 0.05;
            let odo = start - distance;
            let mut state = car(info, distance);
            edit(now, &mut state);
            out.push((distance, turn.apply(now, odo, Some(&state), false, 2)));
            distance -= 0.5;
            tick += 1;
        }
        out
    }

    #[test]
    fn a_full_left_turn_is_reported_through_the_hold() {
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 1, 2000., -34.9, |_, _| {});
        assert!(out.iter().all(|(d, o)| *o
            == Some(AdasisTurn {
                turn_info: 1,
                distance: *d
            })));
    }

    #[test]
    fn disabled_external_or_other_source_yields_nothing_and_resets() {
        for (mode, external, source) in [
            (0, false, 2),
            (4, false, 2),
            (2, true, 2),
            (2, false, 0),
            (2, false, 1),
        ] {
            let mut turn = VehicleTurn::default();
            let mut state = car(2, 100.);
            state.vehicle_navi_turn_source = source;
            assert_eq!(turn.apply(0., 0., Some(&state), external, mode), None);
            assert!(turn.candidate.is_none());
        }
        let mut turn = VehicleTurn::default();
        assert_eq!(turn.apply(0., 0., None, false, 2), None);
        for mode in [1, 2, 3] {
            let mut turn = VehicleTurn::default();
            assert!(turn
                .apply(0., 0., Some(&car(2, 100.)), false, mode)
                .is_some());
        }
    }

    #[test]
    fn external_navigation_takes_over_immediately_and_reevaluates_on_return() {
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(1, 300.)), false, 2).is_some());
        assert_eq!(turn.apply(0.05, 1., Some(&car(1, 299.)), true, 2), None);
        // Back from external navigation 20 m before the turn: a late first sighting.
        assert_eq!(turn.apply(0.1, 280., Some(&car(1, 20.)), false, 2), None);
    }

    #[test]
    fn late_first_sightings_never_fire() {
        for first in [-13.7, 0., 11.1, 42.9] {
            let mut turn = VehicleTurn::default();
            let out = approach(&mut turn, 2, first, -34.9, |_, _| {});
            assert!(out.iter().all(|(_, o)| o.is_none()), "first {first}");
        }
        // 3 s of travel at 20 m/s is 60 m.
        let mut turn = VehicleTurn::default();
        let mut state = car(2, 55.);
        state.v_ego = 20.;
        assert_eq!(turn.apply(0., 0., Some(&state), false, 2), None);
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(2, 78.6)), false, 2).is_some());
    }

    #[test]
    fn a_short_dropout_keeps_the_turn_without_output() {
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(2, 100.)), false, 2).is_some());
        assert_eq!(turn.apply(1., 10., Some(&car(-1, 0.)), false, 2), None);
        // Back after 2.5 s, 25 m closer to the same target, already inside the late zone.
        assert!(turn.apply(2.5, 75., Some(&car(2, 25.)), false, 2).is_some());
        // Stopped at a light: a long dropout without travel keeps it.
        assert_eq!(turn.apply(3., 75., Some(&car(-1, 0.)), false, 2), None);
        assert!(turn.apply(18., 80., Some(&car(2, 20.)), false, 2).is_some());
        // A dropout longer than 3 s with travel forgets it; the re-sighting is late.
        assert_eq!(turn.apply(21.5, 81., Some(&car(-1, 0.)), false, 2), None);
        assert_eq!(turn.apply(21.55, 102., Some(&car(2, -2.)), false, 2), None);
        assert_eq!(turn.apply(21.6, 103., Some(&car(2, -3.)), false, 2), None);
    }

    #[test]
    fn a_withdrawn_turn_is_not_held() {
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(1, 1700.)), false, 2).is_some());
        for tick in 1..100 {
            let now = f64::from(tick) * 0.05;
            assert_eq!(
                turn.apply(now, now * 10., Some(&car(-1, 0.)), false, 2),
                None
            );
        }
    }

    #[test]
    fn opposite_blinker_cancels_across_a_dropout_until_the_turn_is_passed() {
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(2, 150.)), false, 2).is_some());
        let mut blink = car(2, 149.);
        blink.left_blinker = true;
        assert_eq!(turn.apply(0.05, 1., Some(&blink), false, 2), None);
        assert_eq!(turn.apply(0.1, 2., Some(&car(2, 148.)), false, 2), None);
        // 2.1 s dropout, then the same turn returns.
        assert_eq!(turn.apply(1., 10., Some(&car(-1, 0.)), false, 2), None);
        assert_eq!(turn.apply(2.2, 30., Some(&car(2, 120.)), false, 2), None);
        // Even after the candidate expires, the same turn stays canceled.
        assert_eq!(turn.apply(6., 60., Some(&car(-1, 0.)), false, 2), None);
        assert_eq!(turn.apply(6.05, 61., Some(&car(2, 89.)), false, 2), None);
        // A different turn further on is new.
        assert!(turn
            .apply(7., 200., Some(&car(2, 300.)), false, 2)
            .is_some());
    }

    #[test]
    fn a_far_opposite_blinker_is_a_lane_change_not_a_cancel() {
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 2, 1300., 0., |_, s| {
            s.left_blinker = s.vehicle_navi_turn_distance > 1200.;
        });
        assert!(out.iter().all(|(_, o)| o.is_some()));
    }

    #[test]
    fn same_direction_blinker_does_not_cancel() {
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 1, 300., 0., |_, s| s.left_blinker = true);
        assert!(out.iter().all(|(_, o)| o.is_some()));
    }

    #[test]
    fn sustained_opposite_steering_cancels_but_a_brief_correction_does_not() {
        // Left turn: negative torque steers right, against it.
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 1, 180., 100., |now, s| {
            if (1.0..1.9).contains(&now) {
                s.steering_pressed = true;
                s.steering_torque = -150.;
            }
        });
        assert!(out.iter().all(|(_, o)| o.is_some()));
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 1, 180., 100., |now, s| {
            if now >= 1.0 {
                s.steering_pressed = true;
                s.steering_torque = -150.;
            }
        });
        let first_none = out.iter().position(|(_, o)| o.is_none()).unwrap();
        assert_eq!(first_none, 40);
        assert!(out[first_none..].iter().all(|(_, o)| o.is_none()));
        // Unwinding a right turn before the reported apex is not a rejection.
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 2, 100., 0., |_, s| {
            if s.vehicle_navi_turn_distance < 20. {
                s.steering_pressed = true;
                s.steering_torque = 380.;
                s.steering_angle_deg = -80.;
            }
        });
        assert!(out.iter().all(|(_, o)| o.is_some()));
        // Unwinding past the apex (negative distance) is not a rejection.
        let mut turn = VehicleTurn::default();
        let out = approach(&mut turn, 1, 100., -34.9, |_, s| {
            if s.vehicle_navi_turn_distance < 0. {
                s.steering_pressed = true;
                s.steering_torque = -150.;
            }
        });
        assert!(out.iter().all(|(_, o)| o.is_some()));
    }

    #[test]
    fn non_finite_and_unknown_inputs_fail_open() {
        let mut turn = VehicleTurn::default();
        assert!(turn.apply(0., 0., Some(&car(2, 100.)), false, 2).is_some());
        for (info, distance) in [
            (2, f64::NAN),
            (2, f64::INFINITY),
            (2, f64::NEG_INFINITY),
            (2, 2500.1),
            (2, -35.),
            (3, 50.),
            (5, 50.),
            (8, 50.),
            (9, 50.),
            (10, 50.),
            (127, 50.),
            (0, 50.),
            (-1, 50.),
        ] {
            assert_eq!(
                turn.apply(0.05, 1., Some(&car(info, distance)), false, 2),
                None,
                "{info} {distance}"
            );
        }
        // The NaN tick did not erase the turn.
        assert!(turn.apply(0.1, 2., Some(&car(2, 98.)), false, 2).is_some());
        assert_eq!(turn.apply(f64::NAN, 2., Some(&car(2, 98.)), false, 2), None);
        let mut steer = car(2, 98.);
        steer.steering_pressed = true;
        steer.steering_torque = f64::NAN;
        assert!(turn.apply(0.2, 3., Some(&steer), false, 2).is_some());
    }
}
