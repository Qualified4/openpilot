use crate::{
    carrot::{self, CarrotPlanner},
    coasting::CruiseCoastingPlan,
    idm,
    longitudinal_mpc::{LongitudinalMpc, Reference},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    types::{MpcSource, PlannerMode},
    Error,
};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::{drive::TIMES, math::interp};
use openpilot_runtime_core::filters::FirstOrderFilter;
use std::path::Path;

mod bump_release;
mod coasting;
mod target;
mod update;

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Vehicle {
    #[serde(default)]
    pub safety_distance: bool,
    pub longitudinal_control: bool,
    pub volkswagen_meb: bool,
    /// carrot `create_tesla_traffic_stop`: Tesla, openpilot longitudinal,
    /// not dashcam-only, CAN_TRAFFIC_STOP.
    pub tesla_traffic_stop: bool,
}

pub struct Input<'a> {
    pub carrot: carrot::Input<'a>,
    pub enabled: bool,
    pub experimental: bool,
    pub control_state: LongControlState,
    pub force_deceleration: bool,
    /// A collision warning or emergency braking is active in this frame.
    pub emergency: bool,
    pub actuator_accel: f64,
    pub pitch_rad: f64,
    pub desired_curvature: f64,
    pub curvature: f64,
    pub coasting_checks: bool,
    pub navigation_seen: bool,
    /// carState fields and `teslaTrafficControl` for the stop-line constraint.
    pub tesla: crate::tesla_traffic_stop::Car,
    /// `carControl.longActive` and all checks of carState, carControl,
    /// selfdriveState, controlsState and modelV2.
    pub long_active_checks: bool,
    /// Current lead and ego measurements, drive gear, and no driver cancel.
    pub lead_tuning_checks: bool,
    /// radarState is current and its radar reports no fault.
    pub radar_valid: bool,
    /// The leads as radarState and the fast radar overlay report them, before any with broken
    /// values is dropped.
    pub reported: [Radar; 2],
    pub hdp_enabled: bool,
    pub hdp_fresh: bool,
    pub safety_sample_ns: u64,
    /// carState `logMonoTime`-domain now (boot time ns).
    pub boot_ns: u64,
}

pub struct LongitudinalPlanner {
    vehicle: Vehicle,
    pub mode: PlannerMode,
    idm: idm::Engine,
    pub idm_log: idm::Log,
    idm_status: idm::Status,
    /// A line for the log. The caller takes it after each update.
    pub note: Option<String>,
    pub hdp_active: bool,
    pub hdp_level: u8,
    pub mpc: LongitudinalMpc,
    pub fcw: bool,
    dt: f64,
    pub desired_acceleration: f64,
    desired_speed: FirstOrderFilter,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    track_ids: [i32; 2],
    pub track_frames: [u64; 2],
    pub speed_trajectory: [f64; 17],
    pub accel_trajectory: [f64; 17],
    pub jerk_trajectory: [f64; 17],
    pub cluster_ratio: f64,
    pub cruise_kph: f64,
    coasting: CruiseCoastingPlan,
    pub coasting_percent: i32,
    pub coasting_target: f64,
    tesla_stop: Option<crate::tesla_traffic_stop::TeslaTrafficStop>,
    pub tesla_decision: Option<crate::tesla_traffic_stop::Decision>,
    tesla_blended: bool,
    /// The last speed bump crossing that was handled.
    bump_released: Option<u32>,
}

impl LongitudinalPlanner {
    pub fn load(
        vehicle: Vehicle,
        directory: &Path,
        speed: f64,
        acceleration: f64,
        dt: f64,
    ) -> Result<Self, Error> {
        let tesla_stop = vehicle
            .tesla_traffic_stop
            .then(crate::tesla_traffic_stop::TeslaTrafficStop::default);
        Ok(Self {
            tesla_stop,
            tesla_decision: None,
            tesla_blended: false,
            bump_released: None,
            vehicle,
            mode: PlannerMode::Acc,
            idm: idm::Engine::new(dt),
            idm_log: idm::Log::default(),
            idm_status: idm::Status::Ok,
            note: None,
            hdp_active: false,
            hdp_level: 0,
            mpc: LongitudinalMpc::load(directory, dt)?,
            fcw: false,
            dt,
            desired_acceleration: acceleration,
            desired_speed: FirstOrderFilter::new(speed, 2., dt, true),
            target_acceleration: 0.,
            base_acceleration: 0.,
            target_speed: 0.,
            target_jerk: 0.,
            should_stop: false,
            track_ids: [-1; 2],
            track_frames: [0; 2],
            speed_trajectory: [0.; 17],
            accel_trajectory: [0.; 17],
            jerk_trajectory: [0.; 17],
            cluster_ratio: 1.,
            cruise_kph: 0.,
            coasting: CruiseCoastingPlan::default(),
            coasting_percent: 0,
            coasting_target: 0.,
        })
    }

    pub fn parse_model(model: &Model) -> Result<Reference, Error> {
        let mut result = Reference {
            x: [0.; 13],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 13],
        };
        if model.position.x.len() == 33
            && model.velocity.x.len() == 33
            && model.acceleration.x.len() == 33
        {
            for (i, time) in crate::longitudinal_mpc::TIMES.iter().enumerate() {
                result.x[i] = interp(*time, &TIMES, &model.position.x)?;
                result.speed[i] = interp(*time, &TIMES, &model.velocity.x)?;
                result.acceleration[i] = interp(*time, &TIMES, &model.acceleration.x)?;
            }
        }
        Ok(result)
    }

    /// Share of the next lower gap setting's difference that HDP uses now.
    pub fn gap_elastic(&self) -> f32 {
        if self.hdp_active && self.mpc.source != MpcSource::Lead1 {
            self.idm.elastic() as f32
        } else {
            0.
        }
    }

    fn update_tracks(&mut self, radar: &Radar) {
        for (index, lead) in [&radar.lead_one, &radar.lead_two].into_iter().enumerate() {
            let id = if lead.status && lead.radar && lead.radar_track_id >= 0 {
                lead.radar_track_id
            } else {
                -1
            };
            if id >= 0 && id == self.track_ids[index] {
                self.track_frames[index] += 1;
            } else if id >= 0 {
                self.track_ids[index] = id;
                self.track_frames[index] = 1;
            } else {
                self.track_ids[index] = -1;
                self.track_frames[index] = 0;
            }
        }
    }

    fn set_speed_filter(&mut self, value: f64) {
        self.desired_speed = FirstOrderFilter::new(value, 2., self.dt, true);
    }
}
