use super::{input, Error, Message};
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    log_capnp::{event, onroad_event::EventName},
};
use openpilot_control_policy::lateral_readiness::{
    Car, Gate, Inputs, LiveParameters, Service, Services, State as StartupState,
};
use openpilot_messaging::state::State;

fn service(state: &State, name: &str) -> Result<Service, Error> {
    let topic = state.topic(name)?;
    Ok(Service {
        seen: topic.seen,
        valid: topic.valid,
        alive: topic.alive,
        checks: state.all_checks(&[name])?,
    })
}
macro_rules! value {
    ($state:expr,$name:literal,$variant:ident) => {
        match $state.topic($name)?.event()?.which()? {
            event::$variant(value) => value?,
            _ => return Err(Error::Event($name)),
        }
    };
}
fn update(gate: &mut Gate, state: &State, car: car_state::Reader<'_>) -> Result<bool, Error> {
    if gate.ready {
        return Ok(true);
    }
    let services = Services {
        boundary: service(state, "carControl")?,
        model: service(state, "modelV2")?,
        live: service(state, "liveParameters")?,
        pose: service(state, "livePose")?,
        selfdrive: service(state, "selfdriveState")?,
        events: service(state, "onroadEvents")?,
    };
    if !services.boundary.ready()
        || ![
            services.model,
            services.live,
            services.pose,
            services.selfdrive,
        ]
        .into_iter()
        .all(Service::ready)
        || !services.events.events_ready()
    {
        return Ok(false);
    }
    let lp = value!(state, "liveParameters", LiveParameters);
    let live = LiveParameters {
        ratio: f64::from(lp.get_steer_ratio()),
        stiffness: f64::from(lp.get_stiffness_factor()),
        offset: f64::from(lp.get_angle_offset_deg()),
        roll: f64::from(lp.get_roll()),
        valid: lp.get_valid(),
        sensor_valid: lp.get_sensor_valid(),
        posenet_valid: lp.get_posenet_valid(),
    };
    if !live.ready(services.live) {
        return Ok(false);
    }
    let pose = value!(state, "livePose", LivePose);
    let startup = StartupState {
        services,
        pose: [
            pose.get_inputs_o_k(),
            pose.get_posenet_o_k(),
            pose.get_sensors_o_k(),
        ],
        initializing: value!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|e| e.get_name() == Ok(EventName::SelfdriveInitializing)),
    };
    Ok(gate.update(Inputs {
        state: &startup,
        live: &live,
        car: Car {
            can_valid: car.get_can_valid(),
            fault_temporary: car.get_steer_fault_temporary(),
            fault_permanent: car.get_steer_fault_permanent(),
            values: [
                car.get_v_ego(),
                car.get_steering_angle_deg(),
                car.get_steering_rate_deg(),
                car.get_steering_torque(),
            ]
            .map(f64::from),
        },
        desired_curvature: f64::from(
            value!(state, "modelV2", ModelV2)
                .get_action()?
                .get_desired_curvature(),
        ),
    }))
}

/// carrot's card.py `native_cancelled`: while the cruise CANCEL latch is set a
/// requested turn signal is not passed to the vehicle.
#[cfg(test)]
pub(super) fn cancelled_blinkers(
    control: car_control::Reader<'_>,
    car: car_state::Reader<'_>,
) -> Result<Option<Message>, Error> {
    cancelled_voice_blinkers(control, car, true)
}

/// carrot card.py: a cruise CANCEL latch, or a native voice id no longer
/// backed by a fresh admitted model request, clears the lamps and the id.
/// `voice_backed` is that freshness check (always true without an id).
pub(super) fn cancelled_voice_blinkers(
    control: car_control::Reader<'_>,
    car: car_state::Reader<'_>,
    voice_backed: bool,
) -> Result<Option<Message>, Error> {
    let id = !control.get_assistant_lane_signal_id()?.is_empty();
    let native_cancelled = car.get_cruise_cancel_state()
        && (control.get_left_blinker() || control.get_right_blinker() || id);
    if !native_cancelled && !(id && !voice_backed) {
        return Ok(None);
    }
    let mut message = Message::new_default();
    message.set_root(control)?;
    let mut control = message.get_root::<car_control::Builder>()?;
    control.set_left_blinker(false);
    control.set_right_blinker(false);
    control.set_assistant_lane_signal_id("");
    Ok(Some(message))
}

/// Ignore a queued or expired HUD request even if other command fields are retained.
pub(super) fn guard_hdp(
    guarded: &mut Option<Message>,
    state: &State,
    now: u64,
) -> Result<(), Error> {
    if let Some(copy) = guarded {
        copy.get_root::<car_control::Builder>()?
            .get_hud_control()?
            .set_hdp_active(false);
        return Ok(());
    }
    let cc = input::control(state)?;
    if !cc.get_hud_control()?.get_hdp_active() {
        return Ok(());
    }
    let topic = state.topic("carControl")?;
    if cc.get_enabled()
        && cc.get_long_active()
        && topic.seen
        && topic.valid
        && topic.alive
        && topic.log_mono_time != 0
        && now
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= 200_000_000)
        && (0. ..=0.2).contains(&(now as f64 * 1e-9 - topic.receive_time))
    {
        return Ok(());
    }
    let mut copy = Message::new_default();
    copy.set_root(cc)?;
    copy.get_root::<car_control::Builder>()?
        .get_hud_control()?
        .set_hdp_active(false);
    *guarded = Some(copy);
    Ok(())
}

/// An independent final application check protects against queued pre-startup commands.
pub(super) fn guard(
    gate: &mut Gate,
    state: &State,
    car: car_state::Reader<'_>,
) -> Result<(bool, Option<Message>), Error> {
    let ready = update(gate, state, car)?;
    Ok((ready, guard_control(ready, state, car)?))
}

fn guard_control(
    ready: bool,
    state: &State,
    car: car_state::Reader<'_>,
) -> Result<Option<Message>, Error> {
    let control = input::control(state)?;
    if !control.get_lat_active() || ready {
        return Ok(None);
    }
    let mut message = Message::new_default();
    message.set_root(control)?;
    let mut control = message.get_root::<car_control::Builder>()?;
    control.set_lat_active(false);
    control.reborrow().get_hud_control()?.set_hdp_active(false);
    let mut actuators = control.get_actuators()?;
    actuators.set_torque(0.);
    actuators.set_steering_angle_deg(car.get_steering_angle_deg());
    actuators.set_curvature(0.);
    Ok(Some(message))
}

/// Final source application-boundary inhibit while an impact reboot is pending.
pub(super) fn reboot(
    control: car_control::Reader<'_>,
    car: car_state::Reader<'_>,
) -> Result<Message, Error> {
    let mut message = Message::new_default();
    message.set_root(control)?;
    let mut control = message.get_root::<car_control::Builder>()?;
    control.set_enabled(false);
    control.set_lat_active(false);
    control.reborrow().get_hud_control()?.set_hdp_active(false);
    control.set_long_active(false);
    control.reborrow().init_actuators();
    let mut cruise = control.get_cruise_control()?;
    cruise.set_resume(false);
    cruise.set_override(false);
    cruise.set_cancel(car.get_cruise_state()?.get_enabled());
    Ok(message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_messaging::state::Options;
    fn packet(name: &str) -> Vec<u8> {
        let mut message = Message::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        match name {
            "carControl" => {
                let mut cc = event.init_car_control();
                cc.set_enabled(true);
                cc.set_lat_active(true);
                cc.set_long_active(true);
                let mut a = cc.init_actuators();
                a.set_torque(0.7);
                a.set_steering_angle_deg(99.);
                a.set_curvature(0.01);
                a.set_accel(0.5);
            }
            "modelV2" => {
                event
                    .init_model_v2()
                    .init_action()
                    .set_desired_curvature(0.01);
            }
            "liveParameters" => {
                let mut lp = event.init_live_parameters();
                lp.set_valid(true);
                lp.set_sensor_valid(true);
                lp.set_posenet_valid(true);
                lp.set_steer_ratio(15.);
                lp.set_stiffness_factor(1.);
            }
            "livePose" => {
                let mut p = event.init_live_pose();
                p.set_inputs_o_k(true);
                p.set_posenet_o_k(true);
                p.set_sensors_o_k(true);
            }
            "selfdriveState" => {
                event.init_selfdrive_state();
            }
            "onroadEvents" => {
                event.init_onroad_events(0);
            }
            _ => panic!("unsupported fixture service"),
        }
        capnp::serialize::write_message_to_words(&message)
    }
    #[test]
    fn hdp_command_expires_without_changing_actuators() {
        let mut state = State::new(
            &crate::core::SERVICES,
            Options {
                simulation: true,
                ..Default::default()
            },
        )
        .unwrap();
        let mut message = Message::new_default();
        let mut e = message.init_root::<event::Builder>();
        e.set_valid(true);
        e.set_log_mono_time(1_000_000_000);
        let mut cc = e.init_car_control();
        cc.set_enabled(true);
        cc.set_long_active(true);
        cc.reborrow().init_actuators().set_accel(0.7);
        cc.init_hud_control().set_hdp_active(true);
        state
            .update(1., &[capnp::serialize::write_message_to_words(&message)])
            .unwrap();
        let mut guarded = None;
        guard_hdp(&mut guarded, &state, 1_100_000_000).unwrap();
        assert!(guarded.is_none());
        for now in [999_999_999, 1_200_000_001] {
            guard_hdp(&mut guarded, &state, now).unwrap();
            let copy = guarded.take().unwrap();
            let cc = copy.get_root_as_reader::<car_control::Reader>().unwrap();
            assert!(!cc.get_hud_control().unwrap().get_hdp_active());
            assert_eq!(cc.get_actuators().unwrap().get_accel(), 0.7);
        }
    }

    #[test]
    fn final_boundary_sanitizes_only_lateral_until_its_independent_latch_then_never_rearms() {
        let mut state = State::new(
            &crate::core::SERVICES,
            Options {
                simulation: true,
                ..Options::default()
            },
        )
        .unwrap();
        state.update(0., &[packet("carControl")]).unwrap();
        let mut car = Message::new_default();
        let mut cs = car.init_root::<car_state::Builder>();
        cs.set_can_valid(true);
        cs.set_v_ego(10.);
        cs.set_steering_angle_deg(5.);
        let mut gate = Gate::default();
        let blocked = guard(
            &mut gate,
            &state,
            car.get_root_as_reader::<car_state::Reader>().unwrap(),
        )
        .unwrap()
        .1
        .unwrap();
        let cc = blocked.get_root_as_reader::<car_control::Reader>().unwrap();
        let a = cc.get_actuators().unwrap();
        assert!(!cc.get_lat_active());
        assert!(cc.get_enabled());
        assert!(cc.get_long_active());
        assert_eq!(
            (
                a.get_torque(),
                a.get_steering_angle_deg(),
                a.get_curvature(),
                a.get_accel()
            ),
            (0., 5., 0., 0.5)
        );
        let packets = [
            "modelV2",
            "liveParameters",
            "livePose",
            "selfdriveState",
            "onroadEvents",
        ]
        .map(packet);
        state.update(0.01, &packets).unwrap();
        assert!(guard(
            &mut gate,
            &state,
            car.get_root_as_reader::<car_state::Reader>().unwrap()
        )
        .unwrap()
        .1
        .is_none());
        assert!(gate.ready);
        state.update(100., &[]).unwrap();
        assert!(guard(
            &mut gate,
            &state,
            car.get_root_as_reader::<car_state::Reader>().unwrap()
        )
        .unwrap()
        .1
        .is_none());
    }

    #[test]
    fn a_turn_signal_request_is_dropped_only_while_cruise_cancel_is_latched() {
        let control = |left, right| {
            let mut message = Message::new_default();
            let mut cc = message.init_root::<car_control::Builder>();
            cc.set_left_blinker(left);
            cc.set_right_blinker(right);
            cc.set_lat_active(true);
            message
        };
        let car = |cancelled| {
            let mut message = Message::new_default();
            message
                .init_root::<car_state::Builder>()
                .set_cruise_cancel_state(cancelled);
            message
        };
        let run = |cc: &Message, cs: &Message| {
            cancelled_blinkers(
                cc.get_root_as_reader().unwrap(),
                cs.get_root_as_reader().unwrap(),
            )
            .unwrap()
        };
        for (left, right) in [(true, false), (false, true), (true, true)] {
            let replaced = run(&control(left, right), &car(true)).expect("blinkers removed");
            let cc = replaced
                .get_root_as_reader::<car_control::Reader>()
                .unwrap();
            assert!(!cc.get_left_blinker() && !cc.get_right_blinker());
            // Nothing else in the command changes.
            assert!(cc.get_lat_active());
            assert!(run(&control(left, right), &car(false)).is_none());
        }
        assert!(run(&control(false, false), &car(true)).is_none());
    }
}
