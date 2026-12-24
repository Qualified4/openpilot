use crate::{
    curve::ModelPath,
    navigation::v2,
    serv::{CarState, GpsInput, InstructionInput, PoseSample},
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, nav_instruction},
};
use openpilot_messaging::state::State;
use openpilot_navd::geometry::Coordinate;

#[path = "bus_v2.rs"]
mod navi;

pub struct Inputs {
    pub car: Option<CarState>,
    pub car_usable: bool,
    pub selfdrive_alive: bool,
    pub distance_traveled: f64,
    pub selfdrive_active: bool,
    pub model: ModelPath,
    pub model_usable: bool,
    pub model_stamp: u64,
    pub gps: GpsInput,
    pub v2: Option<v2::Payload>,
    pub v2_alive: bool,
    pub navd_route: Option<Vec<Coordinate>>,
    pub instruction: Option<InstructionInput>,
    pub x_state: i64,
    pub traffic_state: i64,
    pub network_connected: bool,
    pub pose: Option<PoseSample>,
}

macro_rules! topic {
    ($state:expr,$name:expr,$variant:ident) => {{
        let event::$variant(value) = $state.topic($name)?.event()?.which()? else {
            return Err(Error::Contract("cereal service union"));
        };
        value?
    }};
}

fn text(value: capnp::text::Reader<'_>) -> Result<String, Error> {
    value
        .to_str()
        .map(str::to_owned)
        .map_err(|_| Error::Contract("invalid cereal UTF-8"))
}
pub fn car(reader: car_state::Reader<'_>) -> Result<CarState, Error> {
    Ok(CarState {
        v_ego: f64::from(reader.get_v_ego()),
        a_ego: f64::from(reader.get_a_ego()),
        v_clu_ratio: f64::from(reader.get_v_clu_ratio()),
        v_ego_cluster: f64::from(reader.get_v_ego_cluster()),
        v_cruise: f64::from(reader.get_v_cruise()),
        cruise_speed: f64::from(reader.get_cruise_state()?.get_speed()),
        log_carrot: text(reader.get_log_carrot()?)?,
        speed_limit: f64::from(reader.get_speed_limit()),
        speed_limit_distance: f64::from(reader.get_speed_limit_distance()),
        speed_bump_distance: f64::from(reader.get_speed_bump_distance()),
        school_zone_active: reader.get_school_zone_active(),
        vehicle_navi_active: reader.get_vehicle_navi_active(),
        vehicle_navi_speed: f64::from(reader.get_vehicle_navi_speed()),
        vehicle_navi_section_active: reader.get_vehicle_navi_section_active(),
        vehicle_navi_section_cap: reader.get_vehicle_navi_section_cap(),
        vehicle_navi_camera_points: reader
            .get_vehicle_navi_camera_points()?
            .iter()
            .map(|p| crate::serv::VehicleCameraPoint {
                speed_limit: f64::from(p.get_speed_limit()),
                distance: f64::from(p.get_distance()),
            })
            .collect(),
        vehicle_navi_exclude_virtual_1m: reader.get_vehicle_navi_exclude_virtual1m(),
        vehicle_navi_available: reader.get_vehicle_navi_available(),
        gas_pressed: reader.get_gas_pressed(),
        brake_pressed: reader.get_brake_pressed(),
        steering_pressed: reader.get_steering_pressed(),
        steering_torque: f64::from(reader.get_steering_torque()),
        steering_angle_deg: f64::from(reader.get_steering_angle_deg()),
        corner_exit_inhibited: false,
        left_blinker: reader.get_left_blinker(),
        right_blinker: reader.get_right_blinker(),
        vehicle_navi_turn_info: reader.get_vehicle_navi_turn_info(),
        vehicle_navi_turn_distance: f64::from(reader.get_vehicle_navi_turn_distance()),
        vehicle_navi_turn_source: reader.get_vehicle_navi_turn_source(),
        vehicle_navi_curve_distance: f64::from(reader.get_vehicle_navi_curve_distance()),
        vehicle_navi_curve_curvature: f64::from(reader.get_vehicle_navi_curve_curvature()),
        vehicle_navi_curve_route_state: reader.get_vehicle_navi_curve_route_state(),
        can_valid: reader.get_can_valid(),
        can_timeout: reader.get_can_timeout(),
    })
}

pub fn instruction(reader: nav_instruction::Reader<'_>) -> Result<InstructionInput, Error> {
    Ok(InstructionInput {
        distance_remaining: f64::from(reader.get_distance_remaining()),
        time_remaining: f64::from(reader.get_time_remaining()),
        speed_limit: f64::from(reader.get_speed_limit()),
        maneuver_distance: f64::from(reader.get_maneuver_distance()),
        primary_text: text(reader.get_maneuver_primary_text()?)?,
        kind: text(reader.get_maneuver_type()?)?,
        modifier: text(reader.get_maneuver_modifier()?)?,
    })
}
pub fn fallback(state: &State) -> Result<Option<nav_instruction::Reader<'_>>, Error> {
    let topic = state.topic("navInstruction")?;
    if !topic.alive || !topic.valid {
        return Ok(None);
    }
    Ok(Some(topic!(state, "navInstruction", NavInstruction)))
}

/// `livePose` only refines the end of a bump: whatever is wrong with it reads as no sample.
fn pose(state: &State) -> Option<PoseSample> {
    let topic = state.topic("livePose").ok()?;
    if !topic.alive || !topic.valid {
        return None;
    }
    let event::LivePose(pose) = topic.event().ok()?.which().ok()? else {
        return None;
    };
    let pose = pose.ok()?;
    let acceleration = pose.get_acceleration_device().ok()?;
    let rate = pose.get_angular_velocity_device().ok()?;
    (acceleration.get_valid() && rate.get_valid()).then(|| PoseSample {
        mono_ns: topic.log_mono_time,
        acc_z: f64::from(acceleration.get_z()),
        gyro_y: f64::from(rate.get_y()),
    })
}

pub fn read(state: &State, gps_service: &str) -> Result<Inputs, Error> {
    let car_topic = state.topic("carState")?;
    let mut car = if car_topic.alive {
        Some(car(topic!(state, "carState", CarState))?)
    } else {
        None
    };
    let car_reader = topic!(state, "carState", CarState);
    let selfdrive_topic = state.topic("selfdriveState")?;
    let selfdrive = topic!(state, "selfdriveState", SelfdriveState);
    let model_topic = state.topic("modelV2")?;
    let model = topic!(state, "modelV2", ModelV2);
    let model_stamp = model_topic.log_mono_time;
    let reference = car_topic.log_mono_time.max(selfdrive_topic.log_mono_time);
    let model_fresh = model_time_usable(reference, model_stamp);
    let moving = car_topic.valid
        && !car_reader.get_standstill()
        && car.as_ref().is_some_and(|car| {
            car.can_valid && !car.can_timeout && car.v_ego.is_finite() && car.v_ego > 0.1
        });
    let model_usable = moving && model_topic.alive && model_topic.valid && model_fresh;
    let selfdrive_active = selfdrive_topic.alive && selfdrive.get_active();
    if let Some(car) = &mut car {
        car.corner_exit_inhibited = !moving || !selfdrive_topic.valid || !selfdrive_active;
    }
    let xyz = model.get_position()?;
    let model_path = ModelPath {
        cruise_cluster_kph: Some(f64::from(car_reader.get_v_cruise_cluster())),
        x: xyz.get_x()?.iter().map(f64::from).collect(),
        y: xyz.get_y()?.iter().map(f64::from).collect(),
        z: xyz.get_z()?.iter().map(f64::from).collect(),
        velocity: model
            .get_velocity()?
            .get_x()?
            .iter()
            .map(f64::from)
            .collect(),
        yaw_rate: model
            .get_orientation_rate()?
            .get_z()?
            .iter()
            .map(f64::from)
            .collect(),
    };
    let gps = if gps_service == "gpsLocationExternal" {
        topic!(state, gps_service, GpsLocationExternal)
    } else {
        topic!(state, gps_service, GpsLocation)
    };
    let gps_topic = state.topic(gps_service)?;
    let vehicle = car_reader.get_vehicle_gps()?;
    let gps = GpsInput {
        gps_alive: gps_topic.alive,
        gps_valid: gps_topic.valid,
        gps_received: gps_topic.receive_time,
        gps_speed: f64::from(gps.get_speed()),
        car_valid: car_topic.alive && car_topic.valid,
        vehicle_valid: vehicle.get_valid(),
        vehicle_latitude: vehicle.get_latitude(),
        vehicle_longitude: vehicle.get_longitude(),
        vehicle_stamp: vehicle.get_sample_mono_time() as f64 / 1e9,
        vehicle_heading: vehicle
            .get_heading_valid()
            .then(|| f64::from(vehicle.get_heading_deg())),
        car_updated: car_topic.updated,
        control_updated: state.topic("carControl")?.updated,
        gps_updated: state.topic(gps_service)?.updated,
        has_fix: gps.get_has_fix(),
        bearing_deg: f64::from(gps.get_bearing_deg()),
        latitude: gps.get_latitude(),
        longitude: gps.get_longitude(),
    };
    let navi_topic = state.topic("carrotNavi")?;
    let v2_alive = navi_topic.alive && navi_topic.valid;
    let v2 = if v2_alive && navi_topic.updated {
        Some(navi::read(topic!(state, "carrotNavi", CarrotNavi))?)
    } else {
        None
    };
    let navd_route = if state.topic("navRouteNavd")?.updated {
        Some(
            topic!(state, "navRouteNavd", NavRouteNavd)
                .get_coordinates()?
                .iter()
                .map(|p| Coordinate::new(f64::from(p.get_latitude()), f64::from(p.get_longitude())))
                .collect(),
        )
    } else {
        None
    };
    let instruction = fallback(state)?.map(instruction).transpose()?;
    let plan_topic = state.topic("longitudinalPlan")?;
    let plan = topic!(state, "longitudinalPlan", LongitudinalPlan);
    let device = topic!(state, "deviceState", DeviceState);
    let car_usable = car_topic.alive
        && car_topic.valid
        && car.as_ref().is_some_and(|c| c.can_valid && !c.can_timeout);
    Ok(Inputs {
        car,
        car_usable,
        selfdrive_alive: selfdrive_topic.alive,
        distance_traveled: f64::from(selfdrive.get_distance_traveled()),
        selfdrive_active,
        model: model_path,
        model_usable,
        model_stamp,
        gps,
        v2,
        v2_alive,
        navd_route,
        instruction,
        x_state: if plan_topic.alive {
            i64::from(plan.get_x_state())
        } else {
            0
        },
        traffic_state: if plan_topic.alive {
            i64::from(plan.get_traffic_state())
        } else {
            0
        },
        network_connected: device.get_network_type()?
            != openpilot_cereal::log_capnp::device_state::NetworkType::None,
        pose: pose(state),
    })
}

fn model_time_usable(reference: u64, model: u64) -> bool {
    reference != 0
        && model != 0
        && reference.saturating_sub(model) <= 500_000_000
        && model.saturating_sub(reference) <= 50_000_000
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn section_car_state_round_trip() {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        let old = car(cs.reborrow_as_reader()).unwrap();
        assert!(old.vehicle_navi_camera_points.is_empty() && !old.vehicle_navi_exclude_virtual_1m);
        assert_eq!(old.vehicle_navi_section_cap, 0.);
        cs.set_vehicle_navi_section_cap(84.);
        cs.set_vehicle_navi_exclude_virtual1m(true);
        let mut p = cs.reborrow().init_vehicle_navi_camera_points(1).get(0);
        p.set_speed_limit(60.);
        p.set_distance(30.);
        let bytes = capnp::serialize::write_message_to_words(&message);
        let msg =
            capnp::serialize::read_message(&mut bytes.as_slice(), Default::default()).unwrap();
        let c = car(msg.get_root().unwrap()).unwrap();
        assert_eq!(c.vehicle_navi_section_cap, 84.);
        assert!(c.vehicle_navi_exclude_virtual_1m);
        assert_eq!(
            c.vehicle_navi_camera_points,
            vec![crate::serv::VehicleCameraPoint {
                speed_limit: 60.,
                distance: 30.
            }]
        );
    }

    #[test]
    fn only_a_fully_valid_pose_is_read() {
        let message = |ns, event_valid, fields_valid| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder<'_>>();
            event.set_log_mono_time(ns);
            event.set_valid(event_valid);
            let mut pose = event.init_live_pose();
            let mut acceleration = pose.reborrow().init_acceleration_device();
            acceleration.set_valid(true);
            acceleration.set_z(-2.5);
            let mut rate = pose.init_angular_velocity_device();
            rate.set_valid(fields_valid);
            rate.set_y(0.25);
            capnp::serialize::write_message_to_words(&message)
        };
        let mut state = State::new(&["livePose"], Default::default()).unwrap();
        assert_eq!(pose(&state), None);
        let good = message(1_000_000_000, true, true);
        state.update(1., std::slice::from_ref(&good)).unwrap();
        let sample = PoseSample {
            mono_ns: 1_000_000_000,
            acc_z: -2.5,
            gyro_y: 0.25,
        };
        assert_eq!(pose(&state), Some(sample));
        for bad in [(false, true), (true, false)] {
            let bad = message(1_050_000_000, bad.0, bad.1);
            state.update(1.05, &[bad]).unwrap();
            assert_eq!(pose(&state), None);
        }
        state.update(1.1, &[good]).unwrap();
        state.update(3., &[]).unwrap();
        assert_eq!(pose(&state), None, "a silent service is not alive");
        let other = State::new(&["carState"], Default::default()).unwrap();
        assert_eq!(pose(&other), None);
    }

    #[test]
    fn recorded_time_allows_a_bounded_future_jitter_and_checks_stale_data() {
        let reference = 20_000_000_000;
        assert!(model_time_usable(reference, reference + 50_000_000));
        assert!(!model_time_usable(reference, reference + 50_000_001));
        assert!(model_time_usable(reference, reference - 500_000_000));
        assert!(!model_time_usable(reference, reference - 500_000_001));
        assert!(!model_time_usable(reference, 0));
    }
}
