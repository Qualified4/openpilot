use crate::{lateral_planner, longitudinal_planner, Error};
use capnp::{message::ReaderOptions, serialize};
use openpilot_cereal::car_capnp::car_params;
use openpilot_control_policy::math::maximum;

pub struct Config {
    pub brand: String,
    pub longitudinal: longitudinal_planner::Vehicle,
    pub lateral: lateral_planner::Vehicle,
    pub radar_unavailable: bool,
    pub front_delay: f64,
}

impl Config {
    pub fn decode(bytes: &[u8]) -> Result<Self, Error> {
        let message = serialize::read_message(bytes, ReaderOptions::new())?;
        let cp = message.get_root::<car_params::Reader<'_>>()?;
        let brand = cp.get_brand()?.to_str()?.to_owned();
        let meb = brand == "volkswagen" && cp.get_flags() & 16 != 0;
        // HyundaiFlags CANFD | CAMERA_SCC without HDA2.
        let hda1 =
            brand == "hyundai" && cp.get_flags() & (1 << 13 | 1 << 3 | 1) == (1 << 13 | 1 << 3);
        let tesla_traffic_stop = brand == "tesla"
            && cp.get_openpilot_longitudinal_control()
            && !cp.get_dashcam_only()
            && cp.get_flags() & crate::tesla_traffic_stop::CAN_TRAFFIC_STOP != 0;
        Ok(Self {
            brand,
            longitudinal: longitudinal_planner::Vehicle {
                longitudinal_actuator_delay: f64::from(cp.get_longitudinal_actuator_delay())
                    .max(0.05),
                longitudinal_control: cp.get_openpilot_longitudinal_control(),
                volkswagen_meb: meb,
                tesla_traffic_stop,
                safety_distance: hda1 && !cp.get_dashcam_only(),
            },
            lateral: lateral_planner::Vehicle {
                wheelbase: f64::from(cp.get_wheelbase()),
                center_to_front: f64::from(cp.get_center_to_front()),
                mass: f64::from(cp.get_mass()),
                tire_stiffness_front: f64::from(cp.get_tire_stiffness_front()),
                tire_stiffness_rear: f64::from(cp.get_tire_stiffness_rear()),
            },
            radar_unavailable: cp.get_radar_unavailable(),
            front_delay: if meb {
                0.
            } else {
                maximum(0., f64::from(cp.get_radar_delay()))
            },
        })
    }
    pub fn live_tracks(&self, configured_mode: i32) -> bool {
        self.brand == "hyundai" && configured_mode >= 1
    }
}
