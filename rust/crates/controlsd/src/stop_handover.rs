//! plannerd shapes the stop and the start. This only passes its request on, and says when the car
//! is to be held. card then ends the stop with StopReq below 0.18 m/s.
use crate::longitudinal::State;
use openpilot_control_policy::math::uphill_gravity;

/// Brake request while the car stands on level ground, m/s2.
const HOLD_BRAKE: f64 = -0.30;
const STANDING: f64 = 0.05;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Request {
    /// The plan's acceleration, corrected for the speed error.
    pub accel: f64,
    pub plan_stop: bool,
    pub speed: f64,
    pub pitch_rad: f64,
    pub soft_hold: bool,
    pub cruise_standstill: bool,
    pub brake: bool,
    pub gas: bool,
    /// The car's own acceleration for a soft hold.
    pub stop_accel: f64,
    /// A car that wants a fixed push to get going: up to this speed, this acceleration.
    pub starting: Option<[f64; 2]>,
}

/// The state and the request to send. `held`: the car was being stopped or held in the last frame.
pub(crate) fn pass_on(r: &Request, held: bool) -> (State, f64) {
    if r.soft_hold {
        return (State::Stopping, r.stop_accel);
    }
    if r.gas {
        return (State::Pid, r.accel);
    }
    if r.brake {
        let state = if held || r.plan_stop {
            State::Stopping
        } else {
            State::Pid
        };
        return (state, r.accel);
    }
    if r.plan_stop || r.cruise_standstill {
        let hold = if r.speed <= STANDING {
            HOLD_BRAKE - uphill_gravity(r.pitch_rad)
        } else {
            f64::INFINITY
        };
        return (State::Stopping, r.accel.min(hold));
    }
    match r.starting {
        Some([speed, accel]) if r.speed <= speed && r.accel > 0. => {
            let accel = if accel > 0. { accel } else { r.accel };
            (State::Starting, accel)
        }
        _ => (State::Pid, r.accel),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROLLING: Request = Request {
        accel: -0.7,
        plan_stop: true,
        speed: 1.,
        pitch_rad: 0.,
        soft_hold: false,
        cruise_standstill: false,
        brake: false,
        gas: false,
        stop_accel: -2.,
        starting: None,
    };

    #[test]
    fn a_stop_keeps_the_shape_that_the_plan_gave_it() {
        for accel in [-3., -0.7, -0.3] {
            for pitch_rad in [0., 0.05] {
                for speed in [3., 1., 0.2] {
                    let r = Request {
                        accel,
                        pitch_rad,
                        speed,
                        ..ROLLING
                    };
                    assert_eq!(pass_on(&r, false), (State::Stopping, accel));
                }
            }
        }
    }

    #[test]
    fn a_standing_car_is_held_with_the_share_of_the_hill() {
        let still = Request {
            accel: -0.1,
            speed: 0.,
            ..ROLLING
        };
        assert_eq!(pass_on(&still, true), (State::Stopping, -0.30));
        let hill = Request {
            pitch_rad: 0.05,
            ..still
        };
        assert!((pass_on(&hill, true).1 + 0.30 + 9.81 * 0.05_f64.sin()).abs() < 1e-12);
    }

    #[test]
    fn a_start_and_the_pedals_go_through_at_once() {
        let go = Request {
            accel: 0.4,
            plan_stop: false,
            speed: 0.,
            ..ROLLING
        };
        assert_eq!(pass_on(&go, true), (State::Pid, 0.4));
        let push = Request {
            starting: Some([0.2, 1.]),
            ..go
        };
        assert_eq!(pass_on(&push, true), (State::Starting, 1.));
        assert_eq!(
            pass_on(
                &Request {
                    gas: true,
                    ..ROLLING
                },
                true
            )
            .0,
            State::Pid
        );
        let brake = Request { brake: true, ..go };
        assert_eq!(pass_on(&brake, true).0, State::Stopping);
        assert_eq!(pass_on(&brake, false).0, State::Pid);
        let soft = Request {
            soft_hold: true,
            ..go
        };
        assert_eq!(pass_on(&soft, false), (State::Stopping, -2.));
    }
}
