use super::views::Views;
use crate::{
    car_state::CarState,
    car_state_decode,
    carrot::{self, Navigation},
    idm::SpeedAhead,
    longitudinal_planner,
    model::Model,
    model_decode,
    radar::Radar,
    types::Personality,
    Error,
};

pub struct Decoded {
    pub car: CarState,
    pub model: Model,
    navigation: Option<Navigation>,
    pub curve_speed: f64,
}

impl Decoded {
    pub fn read(views: &Views<'_>) -> Result<Self, Error> {
        let navigation = views.navigation()?;
        let topic = views.0.topic("carrotMan")?;
        Ok(Self {
            car: car_state_decode::state(views.car()?),
            model: model_decode::model(views.model()?)?,
            curve_speed: f64::from(navigation.get_v_turn_speed()),
            navigation: if topic.seen && topic.valid && topic.alive {
                Some(Navigation {
                    atc_type: navigation.get_atc_type()?.to_str()?.into(),
                    traffic_state: navigation.get_traffic_state(),
                    active_carrot: navigation.get_active_carrot(),
                    x_dist_to_turn: f64::from(navigation.get_x_dist_to_turn()),
                    desired_speed: f64::from(navigation.get_desired_speed()),
                    vision_curve: navigation
                        .get_desired_source()?
                        .to_str()
                        .is_ok_and(|source| source == "vturn"),
                    announced_curve: navigation.get_navi_curve_distance() > 0.
                        && navigation
                            .get_desired_source()?
                            .to_str()
                            .is_ok_and(|source| source == "ncurve"),
                    curve_ahead: (navigation.get_navi_curve_distance() > 0.).then(|| SpeedAhead {
                        distance: f64::from(navigation.get_navi_curve_distance()),
                        speed: f64::from(navigation.get_navi_curve_speed()),
                    }),
                    bump_released: navigation
                        .get_decel_reason()?
                        .to_str()
                        .ok()
                        .and_then(carrot::bump_released),
                })
            } else {
                None
            },
        })
    }

    pub fn longitudinal<'a>(
        &'a self,
        views: &Views<'_>,
        radar: &'a Radar,
        radar_valid: bool,
        reported: [Radar; 2],
        now_ns: u64,
    ) -> Result<longitudinal_planner::Input<'a>, Error> {
        use openpilot_cereal::car_capnp::car_state::{button_event::Type, GearShifter};
        let control = views.controls()?;
        let command = views.control()?;
        let orientation = command.get_orientation_n_e_d()?;
        let pitch_rad = if orientation.len() == 3 && orientation.get(1).is_finite() {
            f64::from(orientation.get(1))
        } else {
            0.
        };
        let car = views.car()?;
        let fresh = |service| -> Result<bool, Error> {
            let topic = views.0.topic(service)?;
            Ok(topic.seen
                && topic.valid
                && topic.alive
                && topic.log_mono_time != 0
                && now_ns
                    .checked_sub(topic.log_mono_time)
                    .is_some_and(|age| age <= 200_000_000))
        };
        let lead_tuning_checks = car.get_can_valid()
            && matches!(
                car.get_gear_shifter(),
                Ok(GearShifter::Drive
                    | GearShifter::Sport
                    | GearShifter::Low
                    | GearShifter::Eco
                    | GearShifter::Manumatic)
            )
            && !car
                .get_button_events()?
                .iter()
                .any(|event| event.get_type() == Ok(Type::Cancel) && event.get_pressed())
            && fresh("carState")?
            && fresh("radarState")?;
        let selfdrive = views.selfdrive()?;
        let pose = views.pose()?;
        let angular = pose.get_angular_velocity_device()?;
        Ok(longitudinal_planner::Input {
            carrot: carrot::Input {
                car: &self.car,
                model: &self.model,
                radar,
                personality: Personality::try_from(i32::from(u16::from(
                    selfdrive.get_personality()?,
                )))?,
                navigation: self.navigation.as_ref(),
                navigation_receive_time: Some(views.0.topic("carrotMan")?.receive_time),
                lane_valid: radar_valid && views.available(&["carState", "modelV2"])?,
                model_ns: views.0.topic("modelV2")?.log_mono_time,
                radar_ns: views.0.topic("radarState")?.log_mono_time,
                pose_ns: views.0.topic("livePose")?.log_mono_time,
                pose_valid: views.available(&["livePose"])?
                    && pose.get_inputs_o_k()
                    && pose.get_sensors_o_k()
                    && angular.get_valid(),
                yaw_rate: f64::from(angular.get_z()),
            },
            enabled: selfdrive.get_enabled(),
            tick_ns: now_ns,
            roll: if views.available(&["liveParameters"]).unwrap_or(false) {
                views
                    .live_parameters()
                    .ok()
                    .filter(|v| v.get_valid())
                    .map(|v| f64::from(v.get_roll()))
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.)
            } else {
                0.
            },
            experimental: selfdrive.get_experimental_mode(),
            control_state: control.get_long_control_state()?,
            force_deceleration: control.get_force_decel(),
            emergency: emergency(car, command, views.model()?)?,
            actuator_accel: f64::from(command.get_actuators()?.get_accel()),
            pitch_rad,
            desired_curvature: f64::from(control.get_desired_curvature()),
            curvature: f64::from(control.get_curvature()),
            coasting_checks: radar_valid
                && views.0.all_checks(&[
                    "carState",
                    "controlsState",
                    "selfdriveState",
                    "radarState",
                    "modelV2",
                ])?,
            navigation_seen: views.0.topic("carrotMan")?.seen,
            tesla: tesla_car(views.car()?)?,
            long_active_checks: command.get_long_active()
                && views.0.all_checks(&[
                    "carState",
                    "carControl",
                    "selfdriveState",
                    "controlsState",
                    "modelV2",
                ])?,
            lead_tuning_checks,
            radar_valid,
            reported,
            hdp_enabled: selfdrive.get_hdp_enabled(),
            hdp_fresh: car.get_can_valid()
                && command.get_enabled()
                && fresh("carState")?
                && fresh("selfdriveState")?
                && fresh("controlsState")?
                && fresh("carControl")?
                && fresh("modelV2")?
                && fresh("radarState")?,
            safety_sample_ns: views.0.topic("radarState")?.log_mono_time,
            boot_ns: boot_ns(),
        })
    }
}

/// The car's own AEB or FCW, openpilot's FCW alert, or the model expecting a hard brake.
fn emergency(
    car: openpilot_cereal::car_capnp::car_state::Reader<'_>,
    command: openpilot_cereal::car_capnp::car_control::Reader<'_>,
    model: openpilot_cereal::log_capnp::model_data_v2::Reader<'_>,
) -> Result<bool, Error> {
    use openpilot_cereal::car_capnp::car_control::h_u_d_control::VisualAlert;
    Ok(car.get_stock_aeb()
        || car.get_stock_fcw()
        || command.get_hud_control()?.get_visual_alert() == Ok(VisualAlert::Fcw)
        || model.get_meta()?.get_hard_brake_predicted())
}

/// carrot `CLOCK_BOOTTIME` ns, the domain of CAN sample times.
fn boot_ns() -> u64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
    u64::try_from(now.tv_sec)
        .unwrap_or(0)
        .saturating_mul(1_000_000_000)
        .saturating_add(u64::try_from(now.tv_nsec).unwrap_or(0))
}

/// The carState fields the Tesla stop-line constraint reads.
fn tesla_car(
    cs: openpilot_cereal::car_capnp::car_state::Reader<'_>,
) -> Result<crate::tesla_traffic_stop::Car, Error> {
    use openpilot_cereal::car_capnp::car_state::{tesla_traffic_control::Light, GearShifter};
    let traffic = cs.get_tesla_traffic_control()?;
    Ok(crate::tesla_traffic_stop::Car {
        v_ego: f64::from(cs.get_v_ego()),
        gas_pressed: cs.get_gas_pressed(),
        brake_pressed: cs.get_brake_pressed(),
        drive: cs.get_gear_shifter() == Ok(GearShifter::Drive),
        can_valid: cs.get_can_valid(),
        sensors_invalid: cs.get_vehicle_sensors_invalid(),
        door_open: cs.get_door_open(),
        seatbelt_unlatched: cs.get_seatbelt_unlatched(),
        parking_brake: cs.get_parking_brake(),
        acc_faulted: cs.get_acc_faulted(),
        esp_disabled: cs.get_esp_disabled(),
        valid: traffic.get_valid(),
        sample: traffic.get_sample_mono_time(),
        stop_line_distance: f64::from(traffic.get_stop_line_distance()),
        light: match traffic.get_light() {
            Ok(Light::Red) => 1,
            Ok(Light::Green) => 2,
            Ok(Light::Yellow) => 3,
            _ => 0,
        },
        status: traffic.get_status()?.to_str()?.to_owned(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;
    use openpilot_cereal::{
        car_capnp::{
            car_control::{self, h_u_d_control::VisualAlert},
            car_state,
        },
        log_capnp::model_data_v2,
    };

    #[test]
    fn each_active_collision_warning_is_an_emergency() {
        for active in 0..5 {
            let (mut car, mut command, mut model) = (
                Builder::new_default(),
                Builder::new_default(),
                Builder::new_default(),
            );
            let mut car = car.init_root::<car_state::Builder<'_>>();
            let mut command = command.init_root::<car_control::Builder<'_>>();
            let mut model = model.init_root::<model_data_v2::Builder<'_>>();
            match active {
                1 => car.set_stock_aeb(true),
                2 => car.set_stock_fcw(true),
                3 => command
                    .reborrow()
                    .init_hud_control()
                    .set_visual_alert(VisualAlert::Fcw),
                4 => model.reborrow().init_meta().set_hard_brake_predicted(true),
                _ => {}
            }
            let seen = emergency(
                car.into_reader(),
                command.into_reader(),
                model.into_reader(),
            );
            assert_eq!(seen.unwrap(), active != 0, "{active}");
        }
    }
}
