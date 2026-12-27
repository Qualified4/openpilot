use capnp::Result;
use model::Sides;

use super::finite;
use crate::car_capnp::{car_control, car_output, car_params, car_state};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Gear {
    #[default]
    Unknown,
    Park,
    Drive,
    Neutral,
    Reverse,
    Sport,
    Low,
    Brake,
    Eco,
    Manual,
}

#[derive(Debug, Default)]
pub(crate) struct CarState {
    pub v_ego: f32,
    pub v_ego_cluster: f32,
    pub v_cruise_cluster: f32,
    pub gear: Gear,
    pub gear_step: i16,
    pub steering_angle_deg: f32,
    pub steering_pressed: bool,
    pub gas_pressed: bool,
    pub brake_pressed: bool,
    pub brake_lights: bool,
    pub brake_hold: bool,
    pub soft_hold: bool,
    pub carrot_cruise: bool,
    pub can_valid: bool,
    pub can_timeout: bool,
    pub blinker: Sides<bool>,
    /// 차량 센서와 카메라를 합친 값
    pub blindspot: Sides<bool>,
    /// 둘을 나눠 적은 값을 믿을 수 있다
    pub blindspot_split: bool,
    pub blindspot_oem: Sides<bool>,
    pub blindspot_vision: Sides<bool>,
    pub lane_kinds: [i32; 2],
    /// 순정 내비가 알린 갈림길(1)과 합류(2), 거기까지의 거리(m)
    pub junction_kind: u8,
    pub junction_distance: f32,
    /// 순정 내비가 알린 단속 카메라나 구간단속의 제한속도. 없으면 0
    pub camera_kph: f32,
    /// 앞 왼쪽 · 앞 오른쪽 · 뒤 왼쪽 · 뒤 오른쪽
    pub tires: [Option<f32>; 4],
}

impl CarState {
    pub fn read(&mut self, m: car_state::Reader) -> Result<()> {
        self.v_ego = finite(m.get_v_ego()).unwrap_or_default();
        self.v_ego_cluster = finite(m.get_v_ego_cluster()).unwrap_or_default();
        self.v_cruise_cluster = finite(m.get_v_cruise_cluster()).unwrap_or_default();
        self.gear = m.get_gear_shifter().map_or(Gear::Unknown, gear);
        self.gear_step = m.get_gear_step();
        self.steering_angle_deg = finite(m.get_steering_angle_deg()).unwrap_or_default();
        self.steering_pressed = m.get_steering_pressed();
        self.gas_pressed = m.get_gas_pressed();
        self.brake_pressed = m.get_brake_pressed();
        self.brake_lights = m.get_brake_lights();
        self.brake_hold = m.get_brake_hold_active();
        self.soft_hold = m.get_soft_hold_active() != 0;
        self.carrot_cruise = m.get_carrot_cruise() != 0;
        self.can_valid = m.get_can_valid();
        self.can_timeout = m.get_can_timeout();
        self.blinker = Sides::new(m.get_left_blinker(), m.get_right_blinker());
        self.blindspot = Sides::new(m.get_left_blindspot(), m.get_right_blindspot());
        self.blindspot_split = m.get_blindspot_split_sources_valid();
        self.blindspot_oem = Sides::new(m.get_left_blindspot_oem(), m.get_right_blindspot_oem());
        self.blindspot_vision = Sides::new(m.get_left_blindspot_onnx(), m.get_right_blindspot_onnx());
        self.lane_kinds = [m.get_left_lane_line().into(), m.get_right_lane_line().into()];
        self.junction_kind = m.get_vehicle_navi_junction_type();
        self.junction_distance = finite(m.get_vehicle_navi_junction_distance()).unwrap_or_default();
        self.camera_kph = camera_kph(m);
        let tires = m.get_tpms()?;
        self.tires = [tires.get_fl(), tires.get_fr(), tires.get_rl(), tires.get_rr()].map(finite);
        Ok(())
    }
}

/// 구간 안에서는 카메라까지의 거리가 없어도 단속이 이어진다. 어린이보호구역은 카메라로 적지 않는다.
fn camera_kph(m: car_state::Reader) -> f32 {
    let section = m.get_vehicle_navi_section_active();
    let limit = if m.get_speed_limit_distance() > 0.0 {
        m.get_speed_limit()
    } else if section {
        m.get_vehicle_navi_speed()
    } else {
        0.0
    };
    let shown = (10.0..=200.0).contains(&limit) && (section || !m.get_school_zone_active());
    if shown { limit } else { 0.0 }
}

const fn gear(raw: car_state::GearShifter) -> Gear {
    use car_state::GearShifter as G;
    match raw {
        G::Unknown => Gear::Unknown,
        G::Park => Gear::Park,
        G::Drive => Gear::Drive,
        G::Neutral => Gear::Neutral,
        G::Reverse => Gear::Reverse,
        G::Sport => Gear::Sport,
        G::Low => Gear::Low,
        G::Brake => Gear::Brake,
        G::Eco => Gear::Eco,
        G::Manumatic => Gear::Manual,
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarControl {
    pub enabled: bool,
    pub lat_active: bool,
    pub long_active: bool,
    /// 신호에 서려고 멈춘 물체를 만들어 달라고 한 요청
    pub stop_object_requested: bool,
}

impl CarControl {
    pub fn read(&mut self, m: car_control::Reader) -> Result<()> {
        self.enabled = m.get_enabled();
        self.lat_active = m.get_lat_active();
        self.long_active = m.get_long_active();
        self.stop_object_requested = m.get_hud_control()?.get_signal_stop_object();
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarOutput {
    pub torque: f32,
    pub stop_object_sent: bool,
}

impl CarOutput {
    pub fn read(&mut self, m: car_output::Reader) -> Result<()> {
        let output = m.get_actuators_output()?;
        self.torque = finite(output.get_torque()).unwrap_or_default();
        self.stop_object_sent = output.get_stop_object_active();
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarParams {
    pub max_lateral_accel: f32,
}

impl CarParams {
    pub fn read(&mut self, m: car_params::Reader) {
        self.max_lateral_accel = finite(m.get_max_lateral_accel()).unwrap_or_default();
    }
}
