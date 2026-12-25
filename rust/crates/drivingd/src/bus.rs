use crate::Error;
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    custom_capnp::carrot_man,
    log_capnp::{
        controls_state, device_state, driver_monitoring_state, event, frame_data, init_data,
        live_calibration_data, live_delay_data, longitudinal_plan, radar_state, selfdrive_state,
    },
};
use openpilot_messaging::state::State;
use openpilot_modeld::calibration::{CalibrationUpdate, DrivingCalibration};

pub const TOPICS: &[&str] = &[
    "deviceState",
    "carState",
    "roadCameraState",
    "liveCalibration",
    "driverMonitoringState",
    "carControl",
    "controlsState",
    "selfdriveState",
    "liveDelay",
    "carrotMan",
    "radarState",
    "livePose",
    "longitudinalPlan",
];
pub const OUTPUTS: &[&str] = &["modelV2", "drivingModelData", "cameraOdometry"];

pub struct Inputs<'a> {
    pub device: device_state::Reader<'a>,
    pub car: car_state::Reader<'a>,
    pub road: frame_data::Reader<'a>,
    pub calibration: live_calibration_data::Reader<'a>,
    pub monitoring: driver_monitoring_state::Reader<'a>,
    pub selfdrive: selfdrive_state::Reader<'a>,
    pub control: car_control::Reader<'a>,
    pub controls: controls_state::Reader<'a>,
    pub delay: live_delay_data::Reader<'a>,
    pub navigation: carrot_man::Reader<'a>,
    pub radar: radar_state::Reader<'a>,
    pub plan: longitudinal_plan::Reader<'a>,
}

macro_rules! topic {
    ($state:expr, $name:literal, $kind:ident) => {{
        let event::$kind(value) = $state.topic($name)?.event()?.which()? else {
            return Err(Error::Contract(concat!("expected ", $name)));
        };
        value?
    }};
}

impl<'a> Inputs<'a> {
    pub fn read(state: &'a State) -> Result<Self, Error> {
        Ok(Self {
            device: topic!(state, "deviceState", DeviceState),
            car: topic!(state, "carState", CarState),
            road: topic!(state, "roadCameraState", RoadCameraState),
            calibration: topic!(state, "liveCalibration", LiveCalibration),
            monitoring: topic!(state, "driverMonitoringState", DriverMonitoringState),
            selfdrive: topic!(state, "selfdriveState", SelfdriveState),
            control: topic!(state, "carControl", CarControl),
            controls: topic!(state, "controlsState", ControlsState),
            delay: topic!(state, "liveDelay", LiveDelay),
            navigation: topic!(state, "carrotMan", CarrotMan),
            radar: topic!(state, "radarState", RadarState),
            plan: topic!(state, "longitudinalPlan", LongitudinalPlan),
        })
    }

    /// plannerd's `xState`, if a plan arrived with this update.
    pub fn new_signal_state(&self, state: &State) -> Result<Option<i32>, Error> {
        Ok(state
            .topic("longitudinalPlan")?
            .updated
            .then(|| self.plan.get_x_state()))
    }

    pub fn egpu_may_join(&self, state: &State, now: f64) -> Result<bool, Error> {
        for name in ["carState", "selfdriveState", "carControl"] {
            let topic = state.topic(name)?;
            if !(topic.seen
                && topic.valid
                && topic.alive
                && crate::recovery::join_sample_fresh(now, topic.receive_time))
            {
                return Ok(false);
            }
        }
        let disengaged = !self.selfdrive.get_enabled()
            && !self.selfdrive.get_active()
            && !self.control.get_lat_active()
            && !self.control.get_long_active();
        Ok(disengaged
            || crate::recovery::standstill_or_driver_steering(
                self.car.get_standstill(),
                f64::from(self.car.get_v_ego()),
                self.car.get_steering_pressed(),
            ))
    }

    /// commaai #39091: seed previous desired curvature from `controlsState` while
    /// lateral control is inactive, gated on topic liveness/validity and finiteness.
    pub fn seed_curvature(&self, state: &State) -> Result<Option<f64>, Error> {
        let car_control = state.topic("carControl")?;
        let controls = state.topic("controlsState")?;
        if !(car_control.seen
            && car_control.alive
            && !self.control.get_lat_active()
            && controls.seen
            && controls.valid
            && controls.alive)
        {
            return Ok(None);
        }
        let curvature = f64::from(self.controls.get_curvature());
        Ok(curvature.is_finite().then_some(curvature))
    }

    pub fn update_calibration(
        &self,
        state: &State,
        target: &mut DrivingCalibration,
        yaw_trim: i32,
        main_wide: bool,
        use_extra: bool,
    ) -> Result<(), Error> {
        if !state.topic("liveCalibration")?.updated
            || !state.topic("roadCameraState")?.seen
            || !state.topic("deviceState")?.seen
        {
            return Ok(());
        }
        let rpy = self.calibration.get_rpy_calib()?;
        if rpy.len() != 3 {
            return Err(Error::Contract(
                "driving calibration must have three angles",
            ));
        }
        let device = match self.device.get_device_type()? {
            init_data::DeviceType::Unknown => "unknown",
            init_data::DeviceType::Neo => "neo",
            init_data::DeviceType::ChffrAndroid => "chffrAndroid",
            init_data::DeviceType::ChffrIos => "chffrIos",
            init_data::DeviceType::Tici => "tici",
            init_data::DeviceType::Pc => "pc",
            init_data::DeviceType::Tizi => "tizi",
            init_data::DeviceType::Mici => "mici",
        };
        let sensor = match self.road.get_sensor()? {
            frame_data::ImageSensor::Unknown => "unknown",
            frame_data::ImageSensor::Ar0231 => "ar0231",
            frame_data::ImageSensor::Ox03c10 => "ox03c10",
            frame_data::ImageSensor::Os04c10 => "os04c10",
        };
        target.update(CalibrationUpdate {
            updated: true,
            road_seen: true,
            device_seen: true,
            rpy: [rpy.get(0), rpy.get(1), rpy.get(2)],
            calibrated: self.calibration.get_cal_status()?
                == live_calibration_data::Status::Calibrated,
            yaw_trim,
            device,
            sensor,
            main_wide,
            use_extra,
        })?;
        Ok(())
    }
}

#[cfg(test)]
mod handover_tests;
