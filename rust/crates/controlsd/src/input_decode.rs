use crate::{config::text, inputs::*, Error};
use openpilot_cereal::{
    car_capnp::car_state::GearShifter,
    log_capnp::{self, event},
};
use openpilot_messaging::state::{State, Topic};

macro_rules! service {
    ($state:expr, $name:literal, $variant:ident) => {
        match $state.topic($name)?.event()?.which()? {
            event::$variant(value) => value?,
            _ => return Err(Error::Contract("unexpected subscribed service")),
        }
    };
}
fn floats(values: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    values.iter().map(f64::from).collect()
}
fn side_leads(
    leads: capnp::struct_list::Reader<'_, log_capnp::radar_state::lead_data::Owned>,
) -> Vec<crate::centering::SideLead> {
    leads
        .iter()
        .map(|lead| crate::centering::SideLead {
            status: lead.get_status(),
            radar: lead.get_radar(),
            d_rel: f64::from(lead.get_d_rel()),
            y_rel: f64::from(lead.get_y_rel()),
            v_lead: f64::from(lead.get_v_lead()),
            v_lat: f64::from(lead.get_v_lat()),
        })
        .collect()
}
fn ordinal<T: Into<u16>>(value: Result<T, capnp::NotInSchema>) -> u16 {
    match value {
        Ok(v) => v.into(),
        Err(capnp::NotInSchema(v)) => v,
    }
}

fn driving_gear(gear: Result<GearShifter, capnp::NotInSchema>) -> bool {
    use GearShifter as G;
    matches!(
        gear,
        Ok(G::Drive | G::Sport | G::Low | G::Brake | G::Eco | G::Manumatic)
    )
}

// Both the stop-object display and coasting depend on a current plan and
// radar. A stalled control loop or delayed delivery must not extend 200 ms.
fn current_motion(topic: &Topic, frame: i64, now: f64) -> bool {
    let now_ns = (now * 1e9).round() as u64;
    (0..=20).contains(&frame.saturating_sub(topic.receive_frame))
        && topic.seen
        && topic.valid
        && topic.alive
        && (0. ..=0.2).contains(&(now - topic.receive_time))
        && topic.log_mono_time != 0
        && now_ns
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= 200_000_000)
}

pub fn decode_model(state: &State) -> Result<Model, Error> {
    let model = service!(state, "modelV2", ModelV2);
    let meta = model.get_meta()?;
    let phase = meta.get_lane_change_state().ok();
    let route = meta
        .get_assistant_lane_signal_route()
        .ok()
        .and_then(|t| t.to_str().ok());
    // A malformed route must not fall back to the ordinary lamp path.
    let side = phase
        .and(route)
        .and_then(|_| meta.get_lane_change_direction().ok());
    let mut value = Model {
        desired_curvature: f64::from(model.get_action()?.get_desired_curvature()),
        // An unknown phase inhibits centering but cannot request a lamp.
        lane_change: phase != Some(log_capnp::LaneChangeState::Off),
        lane_left: side == Some(log_capnp::LaneChangeDirection::Left),
        lane_right: side == Some(log_capnp::LaneChangeDirection::Right),
        assistant_id: meta
            .get_assistant_lane_signal_id()
            .ok()
            .and_then(|t| t.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
        assistant_route: route.unwrap_or_default().to_owned(),
        desire: floats(meta.get_desire_state()?),
        orientation_x: floats(model.get_orientation()?.get_x()?),
        orientation_y: floats(model.get_orientation()?.get_y()?),
        acceleration_y: floats(model.get_acceleration()?.get_y()?),
        frame_id: model.get_frame_id(),
        desire_raw: ordinal(meta.get_desire()),
        ..Model::default()
    };
    let lines = model.get_lane_lines()?;
    let probs = model.get_lane_line_probs()?;
    let stds = model.get_lane_line_stds()?;
    let position = model.get_position()?;
    value.path_x = floats(position.get_x()?);
    value.path_y = floats(position.get_y()?);
    value.lanes =
        lines.len() >= 4 && probs.len() >= 4 && stds.len() >= 4 && value.path_x.len() >= 2;
    if value.lanes {
        let (left, right) = (lines.get(1), lines.get(2));
        value.left_x = floats(left.get_x()?);
        value.left_y = floats(left.get_y()?);
        value.right_x = floats(right.get_x()?);
        value.right_y = floats(right.get_y()?);
        value.left_prob = f64::from(probs.get(1));
        value.right_prob = f64::from(probs.get(2));
        value.left_std = f64::from(stds.get(1));
        value.right_std = f64::from(stds.get(2));
        let (outer_left, outer_right) = (lines.get(0), lines.get(3));
        value.outer_left_x = floats(outer_left.get_x()?);
        value.outer_left_y = floats(outer_left.get_y()?);
        value.outer_right_x = floats(outer_right.get_x()?);
        value.outer_right_y = floats(outer_right.get_y()?);
        value.outer_left_prob = f64::from(probs.get(0));
        value.outer_right_prob = f64::from(probs.get(3));
    }
    let edges = model.get_road_edges()?;
    let edge_stds = model.get_road_edge_stds()?;
    value.edges = edges.len() >= 2 && edge_stds.len() >= 2;
    if value.edges {
        let (left, right) = (edges.get(0), edges.get(1));
        value.edge_left_x = floats(left.get_x()?);
        value.edge_left_y = floats(left.get_y()?);
        value.edge_right_x = floats(right.get_x()?);
        value.edge_right_y = floats(right.get_y()?);
        value.edge_left_std = f64::from(edge_stds.get(0));
        value.edge_right_std = f64::from(edge_stds.get(1));
    }
    Ok(value)
}

pub fn decode(state: &State, now: f64) -> Result<Inputs, Error> {
    decode_with_model(state, now, decode_model(state)?)
}

pub fn decode_with_model(state: &State, now: f64, model: Model) -> Result<Inputs, Error> {
    let car = service!(state, "carState", CarState);
    let cruise = car.get_cruise_state()?;
    let gear = car.get_gear_shifter();
    let car = CarState {
        speed: f64::from(car.get_v_ego()),
        accel: f64::from(car.get_a_ego()),
        steer_angle: f64::from(car.get_steering_angle_deg()),
        steer_rate: f64::from(car.get_steering_rate_deg()),
        steer_torque: f64::from(car.get_steering_torque()),
        steering_pressed: car.get_steering_pressed(),
        can_valid: car.get_can_valid(),
        can_timeout: car.get_can_timeout(),
        driving_gear: driving_gear(gear),
        lat_enabled: car.get_lat_enabled(),
        fault_temporary: car.get_steer_fault_temporary(),
        fault_permanent: car.get_steer_fault_permanent(),
        standstill: car.get_standstill(),
        brake: car.get_brake_pressed(),
        gas: car.get_gas_pressed(),
        soft_hold: car.get_soft_hold_active() > 0,
        carrot_cruise: car.get_carrot_cruise() != 0,
        cruise_enabled: cruise.get_enabled(),
        cruise_standstill: cruise.get_standstill(),
        cruise: f64::from(car.get_v_cruise()),
        cluster: f64::from(car.get_v_cruise_cluster()),
        cluster_ratio: f64::from(car.get_v_clu_ratio()),
        steer_curvature: f64::from(car.get_steering_curvature()),
        left_blinker: car.get_left_blinker(),
        right_blinker: car.get_right_blinker(),
        left_blindspot: car.get_left_blindspot(),
        right_blindspot: car.get_right_blindspot(),
    };
    let live = service!(state, "liveParameters", LiveParameters);
    let center_to_front_ratio = f64::from(live.get_center_to_front_ratio());
    let live = LiveParameters {
        stiffness: f64::from(live.get_stiffness_factor()),
        ratio: f64::from(live.get_steer_ratio()),
        offset: f64::from(live.get_angle_offset_deg()),
        roll: f64::from(live.get_roll()),
        valid: live.get_valid(),
        sensor_valid: live.get_sensor_valid(),
        posenet_valid: live.get_posenet_valid(),
    };
    let torque = service!(state, "liveTorqueParameters", LiveTorqueParameters);
    let torque = TorqueParameters {
        use_params: torque.get_use_params(),
        factor: torque.get_lat_accel_factor_filtered(),
        offset: torque.get_lat_accel_offset_filtered(),
        friction: torque.get_friction_coefficient_filtered(),
    };
    let driving = service!(state, "selfdriveState", SelfdriveState);
    let topic = state.topic("selfdriveState")?;
    // Use the service's ordinary ten-period liveness window, including during replay.
    let current = topic.seen
        && topic.valid
        && (0. ..10. / topic.service.frequency).contains(&(now - topic.receive_time));
    let selfdrive = Selfdrive {
        current,
        enabled: current && driving.get_enabled(),
        active: current && driving.get_active(),
        soft_disabling: driving.get_state()
            == Ok(log_capnp::selfdrive_state::OpenpilotState::SoftDisabling),
        personality: ordinal(driving.get_personality()),
        visual_alert: ordinal(driving.get_alert_hud_visual()),
        alert_type: driving
            .get_alert_type()
            .ok()
            .and_then(|text| text.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
    };
    let plan_topic_valid = state.topic("longitudinalPlan")?.valid;
    let plan = service!(state, "longitudinalPlan", LongitudinalPlan);
    let longitudinal = LongPlan {
        valid: plan_topic_valid,
        hdp_active: plan.get_hdp_active()
            && current_motion(state.topic("longitudinalPlan")?, state.frame(), now),
        acceleration: f64::from(plan.get_a_target()),
        speed: f64::from(plan.get_v_target_now()),
        jerk: f64::from(plan.get_j_target_now()),
        stop: plan.get_should_stop(),
        speeds: floats(plan.get_speeds()?),
        accels: floats(plan.get_accels()?),
        has_lead: plan.get_has_lead(),
        x_state: plan.get_x_state(),
        coast_target: f64::from(plan.get_cruise_coasting_target()),
        coast_percent: plan.get_cruise_coasting_percent(),
        cruise_source: plan.get_longitudinal_plan_source()
            == Ok(log_capnp::longitudinal_plan::LongitudinalPlanSource::Cruise),
        fcw: plan.get_fcw(),
        cruise_target: f64::from(plan.get_cruise_target()),
        traffic_state: plan.get_traffic_state(),
        desired_distance: f64::from(plan.get_desired_distance()),
    };
    let radar = service!(state, "radarState", RadarState);
    let errors = radar.get_radar_errors()?;
    let radar_healthy = !errors.get_can_error()
        && !errors.get_radar_fault()
        && !errors.get_wrong_config()
        && !errors.get_radar_unavailable_temporary();
    let lead = radar.get_lead_one()?;
    let radar = Radar {
        lead: Lead {
            status: lead.get_status(),
            distance: f64::from(lead.get_d_rel()),
            relative_speed: f64::from(lead.get_v_rel()),
            speed: f64::from(lead.get_v_lead()),
            radar: lead.get_radar(),
            path: f64::from(lead.get_d_path()),
        },
        lead_two: radar.get_lead_two()?.get_status(),
        cut_in: radar.get_lead_cut_in_risk()?.get_status(),
        leads_left: side_leads(radar.get_leads_left()?),
        leads_right: side_leads(radar.get_leads_right()?),
        fresh: {
            let topic = state.topic("radarState")?;
            topic.seen && topic.valid && state.frame() - topic.receive_frame <= 20
        },
    };
    let output = service!(state, "carOutput", CarOutput).get_actuators_output()?;
    let carrot = service!(state, "carrotMan", CarrotMan);
    let carrot = Carrot {
        desired: f64::from(carrot.get_desired_speed()),
        turn_speed: f64::from(carrot.get_v_turn_speed()),
        active: carrot.get_active_carrot(),
        turn_distance: f64::from(carrot.get_x_dist_to_turn()),
        speed_type: carrot.get_x_spd_type(),
        speed_limit: f64::from(carrot.get_x_spd_limit()),
        turn_type: text(carrot.get_atc_type()?)?,
        road_limit: f64::from(carrot.get_n_road_limit_speed()),
        turn_info: carrot.get_x_turn_info(),
        sdi: text(carrot.get_sz_sdi_descr()?)?,
        desired_source: text(carrot.get_desired_source()?)?,
    };
    let c = state.topic("carrotMan")?;
    let age = now - c.receive_time;
    let carrot_fresh = c.seen
        && c.alive
        && c.valid
        && (0. ..=1.).contains(&age)
        && carrot.desired > 0.
        && carrot.desired <= 250.;
    let model_topic = state.topic("modelV2")?;
    let plan_topic = state.topic("longitudinalPlan")?;
    let radar_topic = state.topic("radarState")?;
    let assistance = state.topic("driverAssistance")?;
    let startup = crate::readiness::decode(state)?;
    let mut input = Inputs {
        startup,
        car,
        live,
        torque,
        selfdrive,
        model,
        longitudinal,
        radar,
        carrot,
        output_torque: f64::from(output.get_torque()),
        output_angle: f64::from(output.get_steering_angle_deg()),
        output_curvature: f64::from(output.get_curvature()),
        delay: f64::from(service!(state, "liveDelay", LiveDelay).get_lateral_delay()),
        override_long: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|event| event.get_override_longitudinal()),
        vehicle_fault: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|event| {
                matches!(
                    event.get_name(),
                    Ok(log_capnp::onroad_event::EventName::PandaCanFault)
                )
            }),
        monitoring_disabled: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_dm2_disabled(),
        distracted: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_no_response_force_decel(),
        assistance_valid: assistance.seen && assistance.valid && assistance.alive,
        torque_checks: state.all_checks(&["liveTorqueParameters"])?,
        model_checks: startup.services.model.checks,
        model_age: if model_topic.seen {
            (state.frame() - model_topic.receive_frame) as f64 * 0.01
        } else {
            0.
        },
        model_fresh: model_topic.seen
            && model_topic.valid
            && state.frame() - model_topic.receive_frame <= 30,
        carrot_fresh,
        // Only export a current, enabled DM warning (including AlwaysOnDM).
        driver_monitoring_alert: {
            let dm = service!(state, "driverMonitoringState", DriverMonitoringState);
            if !state.all_checks(&["driverMonitoringState"])? || dm.get_dm2_disabled() {
                0
            } else {
                match dm.get_alert_level() {
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::One) => 1,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Two) => 2,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Three) => 3,
                    _ => 0,
                }
            }
        },
        center_to_front_ratio,
        stop_object_inputs: radar_healthy
            && current_motion(plan_topic, state.frame(), now)
            && current_motion(radar_topic, state.frame(), now)
            && state.all_checks(&["longitudinalPlan", "radarState"])?,
        frame: state.frame(),
        plan_age: (state.frame() - plan_topic.receive_frame) as f64 * 0.01,
        long_time: plan_topic.log_mono_time,
        model_time: model_topic.log_mono_time,
        ..Inputs::default()
    };
    if input.assistance_valid {
        let assistance = service!(state, "driverAssistance", DriverAssistance);
        input.left_depart = assistance.get_left_lane_departure();
        input.right_depart = assistance.get_right_lane_departure();
    }
    let calibration_topic = state.topic("liveCalibration")?;
    if calibration_topic.seen && calibration_topic.valid {
        let calibration = service!(state, "liveCalibration", LiveCalibration);
        let values = calibration.get_rpy_calib()?;
        let rpy = (values.len() == 3)
            .then(|| [values.get(0), values.get(1), values.get(2)].map(f64::from))
            .filter(|rpy| rpy.iter().all(|angle| angle.is_finite()));
        input.calibration_valid = rpy.is_some()
            && calibration.get_cal_status()?
                == log_capnp::live_calibration_data::Status::Calibrated;
        if calibration_topic.updated {
            input.calibration = rpy;
        }
    }
    let pose_topic = state.topic("livePose")?;
    input.live_pose_valid = pose_topic.seen && pose_topic.alive && pose_topic.valid;
    if pose_topic.updated {
        let pose = service!(state, "livePose", LivePose);
        let orientation = pose.get_orientation_n_e_d()?;
        let angular = pose.get_angular_velocity_device()?;
        input.pose = Some(Pose {
            orientation: [
                orientation.get_x(),
                orientation.get_y(),
                orientation.get_z(),
            ]
            .map(f64::from),
            angular: [angular.get_x(), angular.get_y(), angular.get_z()].map(f64::from),
        });
    }
    Ok(input)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_age_of_the_model_counts_from_its_last_message() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        for i in 0..50 {
            state.update(f64::from(i) * 0.01, &[]).unwrap();
        }
        assert_eq!(decode(&state, 0.5).unwrap().model_age, 0.);
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let _ = event.init_model_v2();
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(0.5, &[bytes]).unwrap();
        assert_eq!(decode(&state, 0.5).unwrap().model_age, 0.);
        for i in 1..=150 {
            state.update(0.5 + f64::from(i) * 0.01, &[]).unwrap();
        }
        assert_eq!(decode(&state, 2.).unwrap().model_age, 1.5);
    }

    #[test]
    fn unknown_gear_cannot_enable_always_lateral() {
        use GearShifter as G;
        let forward = [G::Drive, G::Sport, G::Low, G::Brake, G::Eco, G::Manumatic];
        for gear in forward {
            assert!(driving_gear(Ok(gear)));
        }
        for gear in [G::Park, G::Reverse, G::Neutral, G::Unknown] {
            assert!(!driving_gear(Ok(gear)));
        }
        assert!(!driving_gear(Err(capnp::NotInSchema(u16::MAX))));
    }

    #[test]
    fn expired_lane_departure_is_not_replayed_on_the_hud() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_driver_assistance().set_left_lane_departure(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[bytes]).unwrap();
        assert!(decode(&state, 1.).unwrap().left_depart);
        state.update(3., &[]).unwrap();
        let expired = decode(&state, 3.).unwrap();
        assert!(!expired.assistance_valid && !expired.left_depart);
    }

    #[test]
    fn a_queued_or_future_plan_is_not_made_current_by_delivery() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(1_000_000_000);
        event.init_longitudinal_plan().set_hdp_active(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.05, &[bytes]).unwrap();
        for (time, enabled, long_active, expected) in [
            (1.05, true, true, true),
            (1.05, false, true, false),
            (1.05, true, false, false),
            (1.201, true, true, false),
        ] {
            let mut out = capnp::message::Builder::new_default();
            let mut cc = out.init_root::<openpilot_cereal::car_capnp::car_control::Builder>();
            crate::hud::write_hdp(
                cc.reborrow().init_hud_control(),
                enabled,
                long_active,
                decode(&state, time).unwrap().longitudinal.hdp_active,
            );
            assert_eq!(
                cc.into_reader().get_hud_control().unwrap().get_hdp_active(),
                expected
            );
        }
        assert!(!decode(&state, 1.201).unwrap().longitudinal.hdp_active);
        let plan = state.topic("longitudinalPlan").unwrap();
        let frame = state.frame();
        assert!(current_motion(plan, frame + 20, 1.2));
        assert!(!current_motion(plan, frame + 21, 1.2));
        assert!(!current_motion(plan, frame, 1.200_001));
        assert!(!current_motion(plan, frame, 1.04));
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_log_mono_time(2_000_000_000);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.3, &[bytes]).unwrap();
        assert!(!decode(&state, 1.3).unwrap().longitudinal.hdp_active);
        let future = state.topic("longitudinalPlan").unwrap();
        assert!(!current_motion(future, state.frame(), 1.3));
    }

    #[test]
    fn engagement_expires_between_publications_and_returns_with_a_valid_state() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let mut driving = event.init_selfdrive_state();
        driving.set_active(true);
        driving.set_enabled(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., std::slice::from_ref(&bytes)).unwrap();
        assert!(decode(&state, 1.02).unwrap().selfdrive.enabled);
        let expired = decode(&state, 1.11).unwrap().selfdrive;
        assert!(!expired.current && !expired.active && !expired.enabled);
        state.update(1.12, &[bytes]).unwrap();
        assert!(decode(&state, 1.13).unwrap().selfdrive.active);
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_valid(false);
        state
            .update(1.14, &[capnp::serialize::write_message_to_words(&message)])
            .unwrap();
        assert!(!decode(&state, 1.14).unwrap().selfdrive.enabled);
    }
}
