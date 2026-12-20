use crate::{
    config::Config,
    controller::{Command, Controls},
    inputs::Inputs,
    lateral::Log,
    longitudinal::State,
    parameters::Parameters,
    Error,
};
use capnp::{message::Builder, serialize};
use openpilot_cereal::{
    car_capnp::car_control::{self, actuators::LongControlState},
    log_capnp::{controls_state, event},
};
use openpilot_control_policy::math::minimum;

pub fn state(state: State) -> LongControlState {
    match state {
        State::Off => LongControlState::Off,
        State::Pid => LongControlState::Pid,
        State::Stopping => LongControlState::Stopping,
        State::Starting => LongControlState::Starting,
    }
}
fn write_activation(
    mut cc: car_control::Builder<'_>,
    input: &Inputs,
    config: &Config,
    enabled: bool,
    lateral: bool,
    longitudinal: bool,
) {
    cc.set_enabled(enabled);
    cc.set_lat_active(lateral);
    cc.set_long_active(longitudinal);
    let mut cruise = cc.init_cruise_control();
    cruise.set_override(enabled && !longitudinal && config.openpilot_long);
    cruise.set_cancel(input.car.cruise_enabled && (!enabled || !config.pcm_cruise));
    if let Some(last) = input.longitudinal.speeds.last() {
        cruise.set_resume(enabled && input.car.cruise_standstill && *last > 0.1);
    }
}

pub fn publish(
    controls: &mut Controls,
    input: &Inputs,
    command: &Command,
    params: &mut impl Parameters,
    mut clock: impl FnMut() -> u64,
) -> Result<[Vec<u8>; 2], Error> {
    let mut car = Builder::new_default();
    {
        let mut event = car.init_root::<event::Builder<'_>>();
        event.set_valid(input.car.can_valid && input.selfdrive.current);

        let mut cc = event.init_car_control();
        cc.set_left_blinker(command.left);
        cc.set_right_blinker(command.right);
        cc.set_assistant_lane_signal_id(command.assistant_id.as_str());
        {
            let mut actuators = cc.reborrow().init_actuators();
            actuators.set_long_control_state(state(controls.longitudinal.state));
            actuators.set_accel(command.accel);
            actuators.set_a_target(command.target);
            actuators.set_jerk(command.jerk);
            actuators.set_curvature(command.curvature);
            actuators.set_torque(command.torque);
            actuators.set_steering_angle_deg(command.angle);
        }
        cc.set_current_curvature(controls.curvature as f32);
        if let Some(pose) = &controls.pose {
            let mut orientation = cc.reborrow().init_orientation_n_e_d(3);
            for (i, value) in pose.orientation.iter().enumerate() {
                orientation.set(i as u32, *value as f32);
            }
            let mut angular = cc.reborrow().init_angular_velocity(3);
            for (i, value) in pose.angular.iter().enumerate() {
                angular.set(i as u32, *value as f32);
            }
        }
        let desired = if input.carrot_fresh {
            minimum(input.car.cluster, input.carrot.desired)
        } else {
            input.car.cluster
        };
        write_activation(
            cc.reborrow(),
            input,
            &controls.config,
            command.enabled,
            command.lateral,
            command.longitudinal,
        );
        let mut speed = desired * (1. / 3.6);
        if let Some(last) = input.longitudinal.speeds.last() {
            speed = last
                / if input.car.cluster_ratio > 0.5 {
                    input.car.cluster_ratio
                } else {
                    1.
                };
        }
        crate::hud::write(
            controls,
            input,
            command,
            params,
            cc.init_hud_control(),
            desired,
            speed,
        )?;
    }
    controls.feedback(input, command);
    let mut message = Builder::new_default();
    {
        let mut event = message.init_root::<event::Builder<'_>>();
        event.set_valid(input.car.can_valid);
        event.set_log_mono_time(clock());
        let mut cs = event.init_controls_state();
        cs.set_curvature(controls.curvature as f32);
        cs.set_longitudinal_plan_mono_time(input.long_time);
        cs.set_lateral_plan_mono_time(input.model_time);
        cs.set_desired_curvature(controls.desired as f32);
        cs.set_desired_curvature_target(controls.target as f32);
        cs.set_long_control_state(state(controls.longitudinal.state));
        cs.set_up_accel_cmd(controls.longitudinal.pid.p as f32);
        cs.set_ui_accel_cmd(controls.longitudinal.pid.i as f32);
        cs.set_uf_accel_cmd(controls.longitudinal.pid.f as f32);
        write_monitoring_decel(input, cs.reborrow());
        cs.set_active_lane_line(controls.lane_lines);
        // ccnc-hda1 controlsState.lanelessCenteringAccel/Block: what the
        // centring added this step (m/s²) and why it is off or ramping out.
        let (accel, block) = controls.laneless_centering();
        cs.set_laneless_centering_accel(accel as f32);
        cs.set_laneless_centering_block(block);
        lateral(controls, &command.log, cs.init_lateral_control_state());
    }
    car.get_root::<event::Builder<'_>>()?
        .set_log_mono_time(clock());
    Ok([
        serialize::write_message_to_words(&message),
        serialize::write_message_to_words(&car),
    ])
}
fn write_monitoring_decel(input: &Inputs, mut state: controls_state::Builder<'_>) {
    state.set_force_decel(
        (!input.monitoring_disabled && input.distracted) || input.selfdrive.soft_disabling,
    );
}

fn lateral(
    controls: &Controls,
    log: &Log,
    builder: controls_state::lateral_control_state::Builder<'_>,
) {
    if controls.config.angle {
        let mut out = builder.init_angle_state();
        out.set_active(log.active);
        out.set_steering_angle_deg(log.angle as f32);
        out.set_steering_angle_desired_deg(log.desired as f32);
        out.set_saturated(log.saturated);
    } else if controls.lateral.torque.is_some() {
        let mut out = builder.init_torque_state();
        out.set_active(log.active);
        out.set_error(log.error as f32);
        out.set_p(log.p as f32);
        out.set_i(log.i as f32);
        out.set_d(log.d as f32);
        out.set_f(log.f as f32);
        out.set_output(log.output as f32);
        out.set_actual_lateral_accel(log.actual_accel as f32);
        out.set_desired_lateral_accel(log.desired_accel as f32);
        out.set_desired_lateral_jerk(log.desired_jerk as f32);
        out.set_saturated(log.saturated);
    } else {
        let mut out = builder.init_pid_state();
        out.set_active(log.active);
        out.set_steering_angle_deg(log.angle as f32);
        out.set_steering_rate_deg(log.rate as f32);
        out.set_steering_angle_desired_deg(log.desired as f32);
        out.set_angle_error(log.error as f32);
        out.set_p(log.p as f32);
        out.set_i(log.i as f32);
        out.set_f(log.f as f32);
        out.set_output(log.output as f32);
        out.set_saturated(log.saturated);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "native")]
    #[test]
    fn fault_cancels_cruise_and_clears_hold_output_until_recovery() {
        use crate::{controller::activation, longitudinal::Longitudinal};
        use openpilot_cereal::car_capnp::car_params;

        let mut message = Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder>();
        cp.set_brand("hyundai");
        cp.set_pcm_cruise(true);
        cp.set_openpilot_longitudinal_control(true);
        cp.set_stop_accel(-1.);
        let config = Config::decode(&serialize::write_message_to_words(&message)).unwrap();
        let root = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(root.path(), "d").unwrap();
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        input.selfdrive.enabled = true;
        input.car.cruise_enabled = true;
        input.car.cruise_standstill = true;
        input.longitudinal.speeds.push(1.);
        for (fault, reboot, hold, expected) in [
            (false, false, true, true),
            (true, false, true, false),
            (true, false, false, false),
            (false, false, true, true),
            (true, true, true, false),
            (false, true, true, false),
            (false, false, true, true),
        ] {
            input.vehicle_fault = fault;
            input.car.soft_hold = hold;
            let (enabled, lat, long) = activation(&input, reboot, true, config.openpilot_long);
            let [accel, _, _] = control
                .update(&config, &mut params, long, &input, [-4., 2.])
                .unwrap();
            let mut message = Builder::new_default();
            write_activation(message.init_root(), &input, &config, enabled, lat, long);
            let cc = message.get_root_as_reader::<car_control::Reader>().unwrap();
            assert_eq!(cc.get_enabled(), expected);
            assert_eq!(cc.get_lat_active(), expected);
            assert_eq!(cc.get_long_active(), expected);
            let cruise = cc.get_cruise_control().unwrap();
            assert_eq!(cruise.get_cancel(), !expected);
            assert_eq!(cruise.get_resume(), expected);
            assert!(!cruise.get_override());
            if expected {
                assert!(accel < 0.);
                assert_eq!(control.state, State::Stopping);
            } else {
                assert_eq!(accel, 0.);
                assert_eq!(control.state, State::Off);
            }
        }
    }

    #[test]
    fn monitoring_force_decel_packet_respects_published_disable_and_soft_disabling() {
        for disabled in [false, true] {
            for distracted in [false, true] {
                for soft in [false, true] {
                    let input = Inputs {
                        monitoring_disabled: disabled,
                        distracted,
                        selfdrive: crate::inputs::Selfdrive {
                            soft_disabling: soft,
                            ..Default::default()
                        },
                        ..Inputs::default()
                    };
                    let mut message = Builder::new_default();
                    let event = message.init_root::<event::Builder>();
                    write_monitoring_decel(&input, event.init_controls_state());
                    let bytes = serialize::write_message_to_words(&message);
                    let reader =
                        serialize::read_message(bytes.as_slice(), Default::default()).unwrap();
                    let event = reader.get_root::<event::Reader>().unwrap();
                    let event::ControlsState(state) = event.which().unwrap() else {
                        panic!("wrong event")
                    };
                    assert_eq!(
                        state.unwrap().get_force_decel(),
                        (!disabled && distracted) || soft
                    );
                }
            }
        }
    }

    #[test]
    fn desired_curvature_target_serializes_at_70_alongside_centering_fields() {
        let mut message = Builder::new_default();
        {
            let event = message.init_root::<event::Builder<'_>>();
            let mut cs = event.init_controls_state();
            cs.set_desired_curvature(0.012);
            cs.set_laneless_centering_accel(0.25);
            cs.set_laneless_centering_block(0x4000);
            cs.set_desired_curvature_target(0.018);
        }
        let bytes = serialize::write_message_to_words(&message);
        let reader = serialize::read_message(bytes.as_slice(), Default::default()).unwrap();
        let event = reader.get_root::<event::Reader<'_>>().unwrap();
        let event::ControlsState(state) = event.which().unwrap() else {
            panic!("wrong event");
        };
        let state = state.unwrap();
        assert!((state.get_desired_curvature() - 0.012).abs() < 1e-6);
        assert!((state.get_laneless_centering_accel() - 0.25).abs() < 1e-6);
        assert_eq!(state.get_laneless_centering_block(), 0x4000);
        assert!((state.get_desired_curvature_target() - 0.018).abs() < 1e-6);
    }
}
