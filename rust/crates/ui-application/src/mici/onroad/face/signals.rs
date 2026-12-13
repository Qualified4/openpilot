//! One frame of inputs for the face, copied out of the SubMaster and UI state.
//! A topic that is missing or unreadable falls back to the neutral value: the face never fails a frame.
use super::{
    bump::PoseSample,
    pass::{PassObs, PassObsList},
};
use crate::{
    signal_display,
    state::{messages, UiState},
};
use chrono::Timelike;
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{
        device_state::{NetworkStrength, NetworkType},
        driver_monitoring_state::{AlertLevel, MonitoringPolicy},
        event,
        live_calibration_data::Status,
        longitudinal_plan::LongitudinalPlanSource,
        onroad_event::EventName,
        selfdrive_state::AlertStatus,
        LaneChangeState,
    },
};
use openpilot_messaging::state::State;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Gear {
    #[default]
    Other,
    Park,
    Drive,
    Neutral,
    Reverse,
}

/// `carrotMan.desiredSource`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Source {
    #[default]
    None,
    Hda,
    Atc,
    Vturn,
    Bump,
    School,
}

/// openpilot's own driving mode in effect (`longitudinalPlan.myDrivingMode`): MyDrivingMode, or the
/// one MyDrivingModeAuto picked. Not the car's drive mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DriveMode {
    Eco,
    /// Normal (3), unset or unknown.
    #[default]
    Normal,
    Safe,
    High,
}
impl DriveMode {
    pub(super) const fn from_plan(value: i32) -> Self {
        match value {
            1 => Self::Eco,
            2 => Self::Safe,
            4 => Self::High,
            _ => Self::Normal,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Calibration {
    #[default]
    Calibrated,
    Uncalibrated,
    Recalibrating,
    Invalid,
}

/// Wi-Fi as the corner indicator shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Wifi {
    /// Not known yet, or online some other way (cellular, Ethernet).
    #[default]
    Hidden,
    Searching,
    Weak,
    Linked,
}
impl Wifi {
    pub const fn linked(self) -> Option<bool> {
        match self {
            Self::Hidden => None,
            Self::Searching => Some(false),
            Self::Weak | Self::Linked => Some(true),
        }
    }
    pub(super) fn read(kind: Option<NetworkType>, strength: Option<NetworkStrength>) -> Self {
        match (kind, strength) {
            (Some(NetworkType::Wifi), Some(NetworkStrength::Poor)) => Self::Weak,
            (Some(NetworkType::Wifi), _) => Self::Linked,
            (Some(NetworkType::None), _) => Self::Searching,
            _ => Self::Hidden,
        }
    }
}

/// `onroadEvents` the face reacts to, one bit each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Events(pub u32);
impl Events {
    pub const FCW: u32 = 1;
    pub const AEB: u32 = 1 << 1;
    pub const IMPACT: u32 = 1 << 2;
    pub const STEER_SAT: u32 = 1 << 3;
    pub const CALIB_INVALID: u32 = 1 << 4;
    pub const DEVICE: u32 = 1 << 5;
    pub const FAULT: u32 = 1 << 6;
    pub const GAS_OVERRIDE: u32 = 1 << 7;
    pub const STEER_OVERRIDE: u32 = 1 << 8;
    pub const CUTIN: u32 = 1 << 9;
    pub const LANE_BLOCKED: u32 = 1 << 10;
    pub const BRAKE_HOLD: u32 = 1 << 11;
    pub const RESUME: u32 = 1 << 12;
    pub const STAT_LEAD: u32 = 1 << 13;
    pub const PERSONALITY: u32 = 1 << 14;
    pub const BOOKMARK: u32 = 1 << 15;
    pub const UNRESP: u32 = 1 << 16;
    pub const LDW: u32 = 1 << 17;
    pub const REBOOT: u32 = 1 << 18;
    pub const NO_ENTRY: u32 = 1 << 19;
    pub const BRAKE_HOLD_NO_ENTRY: u32 = 1 << 20;
    pub const fn has(self, bit: u32) -> bool {
        self.0 & bit != 0
    }
}

/// Device-state reasons in display order (mockup `device`).
pub const DEVICE_REASONS: [&str; 6] = [
    "과열",
    "저장공간 부족",
    "메모리 부족",
    "모델 지연",
    "eGPU 연결 끊김",
    "카메라 오류",
];
/// Engage refusal reasons (mockup `noengage`).
pub const NO_ENTRY_REASONS: [&str; 8] = [
    "문 열림",
    "안전벨트",
    "기어 확인",
    "주차 브레이크",
    "ESP 꺼짐",
    "크루즈 꺼짐",
    "속도 낮음",
    "켤 수 없음",
];

/// One seat's driver-monitoring face gaze sample from `driverStateV2`.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SeatGaze {
    pub face_prob: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub pitch_std: f32,
    pub yaw_std: f32,
}

impl SeatGaze {
    pub const INACTIVE: Self = Self {
        face_prob: 0.0,
        pitch: 9.9,
        yaw: 9.9,
        pitch_std: 9.9,
        yaw_std: 9.9,
    };

    /// Real-car verified gaze-at-device check (codex rlog 48b):
    /// `faceProb > 0.8`, `std[0..2] < 0.20`, `|yaw| < 0.14 rad`, `|pitch| < 0.20 rad`.
    pub fn looking_at_device(self) -> bool {
        self.face_prob.is_finite()
            && self.pitch.is_finite()
            && self.yaw.is_finite()
            && self.pitch_std.is_finite()
            && self.yaw_std.is_finite()
            && self.face_prob > 0.8
            && self.pitch_std < 0.20
            && self.yaw_std < 0.20
            && self.yaw.abs() < 0.14
            && self.pitch.abs() < 0.20
    }

    pub fn sanitize(&mut self) {
        if !self.face_prob.is_finite() {
            self.face_prob = 0.0;
        }
        for v in [
            &mut self.pitch,
            &mut self.yaw,
            &mut self.pitch_std,
            &mut self.yaw_std,
        ] {
            if !v.is_finite() {
                *v = 9.9;
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Signals {
    /// carState has been received at least once (boot screen until then).
    pub car_seen: bool,
    pub started: bool,
    pub enabled: bool,
    pub engageable: bool,
    pub critical: bool,
    pub refuse_sound: bool,
    pub lat_active: bool,
    pub long_active: bool,
    pub drive_mode: DriveMode,
    pub gear: Gear,
    pub standstill: bool,
    pub v_ego: f32,
    pub a_ego: f32,
    pub car_fresh: bool,
    pub yaw_rate: Option<f32>,
    pub radar_frame: Option<i64>,
    pub lead_track: i32,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub left_blindspot: bool,
    pub right_blindspot: bool,
    pub steering_deg: f32,
    pub v_cruise: f32,
    pub brake_hold: bool,
    pub lead: bool,
    pub lead_d: f32,
    pub lead_v: f32,
    pub fcw: bool,
    /// Confirmed front light only (1 red, 2 green), never predicted trafficState.
    pub traffic: u8,
    pub set_kph: f32,
    pub cluster_ratio: f32,
    /// Cruise target in cluster km/h only while MPC binds on cruise.
    pub binding_cruise: Option<f32>,
    pub lane_change: bool,
    pub face_detected: bool,
    pub dm_level: u8,
    pub dm_vision: bool,
    pub dm_pose: bool,
    pub dm_phone: bool,
    pub awareness: f32,
    pub pose_yaw: f32,
    pub pose_pitch: f32,
    pub lockout: bool,
    pub lockout_recovery: f32,
    pub calibration: Calibration,
    pub cal_perc: f32,
    pub source: Source,
    pub desired_speed: f32,
    /// Set by the director: this slowdown has begun and its limit still caps the car.
    pub cap_held: bool,
    /// Raw HDA limit, before the planner's safety factor and approach ramp.
    pub camera_limit: i32,
    pub road_limit: i32,
    /// -1 left, 1 right, 0 none (`carrotMan.xTurnInfo` 1 = left, 2 = right).
    pub turn_dir: i8,
    pub turn_dist: i32,
    pub atc_active: bool,
    pub vturn_speed: i32,
    pub wifi: Wifi,
    pub egpu_present: bool,
    pub egpu_loading: bool,
    pub egpu_active: bool,
    pub egpu_failed: bool,
    pub personality: i32,
    pub events: Events,
    pub device_reason: u8,
    pub no_entry_reason: u8,
    /// Fresh, verified road speed limit in km/h (0.0 when unknown, stale, initial-30 default, or camera-mixed).
    pub valid_road_limit_kph: f32,
    /// Near-range adjacent-lane passing candidates from fresh `radarState` / `liveTracks` (never 0x162 alone).
    pub pass_obs: PassObsList,
    /// OEM navigation tunnel flag (`carState.naviTunnel`, populated from `0x4A3 HDA_INFO_4A3.TunnelExist`).
    pub navi_tunnel: bool,
    /// Original monotonic timestamp of a valid navigation bump announcement.
    pub bump_guided_ns: Option<u64>,
    /// `carState.speedBumpDistance` in metres, 0 when none is ahead.
    pub bump_distance: f32,
    /// Newest valid `livePose` sample.
    pub live_pose: Option<PoseSample>,
    /// Indirect ambient brightness (`UiState.light_sensor = (100 - wideRoadCameraState.exposureValPercent).max(0)`, or `-1.0` when unavailable).
    pub light_sensor: f32,
    /// CAN-FD 0x165 parking ultrasonic: `0` off/stale, `1..=3` max proximity level, `5` active clear.
    pub parking_proximity: u8,
    /// Current local wall-clock hour `0..=23` for 24h startup greeting (`None` in neutral synthetic signals).
    pub local_hour: Option<u8>,
    /// Monotonic timestamp of the current onroad session (`UiState.started_time`, 0.0 in synthetic signals).
    pub started_time: f64,
    /// True when `driverStateV2` is fresh and valid for gaze-matching.
    pub dm_gaze_fresh: bool,
    /// Driver-side seat gaze (`leftDriverData` on LHD, `rightDriverData` on RHD).
    pub dm_driver_gaze: SeatGaze,
    /// Passenger-side seat gaze (`rightDriverData` on LHD, `leftDriverData` on RHD).
    pub dm_passenger_gaze: SeatGaze,
}

impl Signals {
    pub(super) fn curve_braking(&self) -> bool {
        self.source == Source::Vturn
            && (1..200).contains(&self.vturn_speed.unsigned_abs())
            && self.navigation_braking()
    }

    pub(super) fn camera_braking(&self) -> bool {
        self.source == Source::Hda && self.safety_braking()
    }

    pub(super) fn school_braking(&self) -> bool {
        self.source == Source::School && self.below_cruise()
    }

    // Match carrot-man's vehicle_camera input. The same speed field can be
    // an ordinary road limit once the matching camera distance is gone.
    pub(super) fn read_camera_limit(&mut self, cs: car_state::Reader<'_>) {
        let distance = cs.get_speed_limit_distance();
        let limit = cs.get_speed_limit();
        self.camera_limit = if self.car_fresh
            && distance.is_finite()
            && distance > 0.
            && (10.0..=200.0).contains(&limit)
            && limit.fract() == 0.
        {
            limit as i32
        } else {
            0
        };
    }

    pub(super) fn bump_braking(&self) -> bool {
        self.source == Source::Bump && self.below_cruise()
    }

    fn below_cruise(&self) -> bool {
        (2.0..250.0).contains(&self.v_cruise)
            && self.desired_speed < self.v_cruise
            && self.safety_braking()
    }

    fn safety_braking(&self) -> bool {
        self.started
            && self.desired_speed >= 2.0
            && self.v_ego.is_finite()
            && self.navigation_braking()
    }

    fn navigation_braking(&self) -> bool {
        // navigation() takes min(set, desired); the planner then applies vCluRatio.
        // A candidate or a rising target above ego is not a request to slow down.
        let ratio = if self.cluster_ratio > 0.5 {
            self.cluster_ratio
        } else {
            1.
        };
        self.enabled
            && self.long_active
            && self.car_fresh
            && !self.standstill
            && (0.0..255.0).contains(&self.set_kph)
            && self.desired_speed > 0.
            && self.desired_speed < self.set_kph.min(145.)
            && self.cluster_ratio.is_finite()
            && (self.cap_held
                || (self.binding_cruise == Some(self.desired_speed)
                    && self.desired_speed * ratio < self.v_ego * 3.6))
    }

    pub(super) fn slowing_for_target(&self) -> bool {
        self.curve_braking()
            || self.camera_braking()
            || self.bump_braking()
            || self.school_braking()
    }

    /// Whether a slowdown that has begun still owns the speed. Starting one needs an exact plan
    /// match, but that match drops out on its own: the plan trails every 1 km/h step of the target
    /// by a frame or two, hands over to the lead, and the car settles at the target itself.
    pub(super) fn cap_continues(&self) -> bool {
        self.near_cap(5.0)
    }

    /// A camera limit the car is already at or just under: nothing to brake for, but the limit, not
    /// the set speed, is what the car keeps to. `held` widens the band so it does not chatter.
    pub(super) fn camera_capped(&self, held: bool) -> bool {
        self.source == Source::Hda
            && self.enabled
            && self.long_active
            && self.car_fresh
            && !self.standstill
            && (2.0..self.set_kph.min(145.)).contains(&self.desired_speed)
            && self.set_kph < 255.
            && (held || self.binding_cruise.is_some())
            && self.near_cap(if held { 5.0 } else { 3.0 })
    }

    fn near_cap(&self, margin: f32) -> bool {
        let ratio = if self.cluster_ratio > 0.5 {
            self.cluster_ratio
        } else {
            1.
        };
        self.binding_cruise.is_none_or(|kph| kph < self.set_kph)
            && self.desired_speed * ratio < self.v_ego * 3.6 + margin
    }

    /// Everything off: what the face assumes before any message arrives.
    pub const NEUTRAL: Signals = Signals {
        car_seen: false,
        started: false,
        enabled: false,
        engageable: false,
        critical: false,
        refuse_sound: false,
        lat_active: false,
        long_active: false,
        drive_mode: DriveMode::Normal,
        gear: Gear::Other,
        standstill: false,
        v_ego: 0.0,
        a_ego: 0.0,
        car_fresh: false,
        yaw_rate: None,
        radar_frame: None,
        lead_track: -1,
        left_blinker: false,
        right_blinker: false,
        left_blindspot: false,
        right_blindspot: false,
        steering_deg: 0.0,
        v_cruise: 0.0,
        brake_hold: false,
        lead: false,
        lead_d: 0.0,
        lead_v: 0.0,
        fcw: false,
        traffic: 0,
        set_kph: 0.,
        cluster_ratio: 1.,
        binding_cruise: None,
        lane_change: false,
        face_detected: true,
        dm_level: 0,
        dm_vision: true,
        dm_pose: false,
        dm_phone: false,
        awareness: 100.0,
        pose_yaw: 0.0,
        pose_pitch: 0.0,
        lockout: false,
        lockout_recovery: 100.0,
        calibration: Calibration::Calibrated,
        cal_perc: 100.0,
        source: Source::None,
        desired_speed: 0.0,
        cap_held: false,
        camera_limit: 0,
        road_limit: 0,
        turn_dir: 0,
        turn_dist: 0,
        atc_active: false,
        vturn_speed: 0,
        wifi: Wifi::Hidden,
        egpu_present: false,
        egpu_loading: false,
        egpu_active: false,
        egpu_failed: false,
        personality: 1,
        events: Events(0),
        device_reason: 0,
        no_entry_reason: 0,
        valid_road_limit_kph: 0.0,
        pass_obs: [PassObs {
            valid: false,
            track_id: 0,
            side: 0,
            d_rel: 0.0,
            y_rel: 0.0,
            v_rel: 0.0,
            v_lat: 0.0,
            from_radar_state: false,
        }; 8],
        navi_tunnel: false,
        bump_guided_ns: None,
        bump_distance: 0.0,
        live_pose: None,
        light_sensor: -1.0,
        parking_proximity: 0,
        local_hour: None,
        started_time: 0.0,
        dm_gaze_fresh: false,
        dm_driver_gaze: SeatGaze::INACTIVE,
        dm_passenger_gaze: SeatGaze::INACTIVE,
    };

    /// Reads one frame. Each source is read on its own so one bad topic only neutralises its own fields.
    pub fn read(ui: &UiState, sm: &State, lights: &mut signal_display::Reader) -> Self {
        let mut s = Self::NEUTRAL;
        s.started = ui.started;
        s.started_time = ui.started_time;
        s.personality = ui.personality;
        s.egpu_present = ui.slow.usbgpu_present;
        s.egpu_loading = ui.slow.usbgpu_loading;
        s.egpu_active = ui.slow.usbgpu_active;
        s.egpu_failed = ui.slow.usbgpu_startup_failed;
        s.light_sensor = ui.light_sensor as f32;
        s.local_hour = Some((chrono::Local::now().hour() % 24) as u8);
        s.car_seen = sm.topic("carState").is_ok_and(|topic| topic.seen);
        let _ = car(&mut s, sm);
        let _ = selfdrive(&mut s, sm);
        let _ = control(&mut s, sm);
        let _ = radar(&mut s, sm);
        let _ = passing(&mut s, sm);
        let _ = live_tracks(&mut s, sm);
        let _ = plan(&mut s, sm, lights);
        let _ = model(&mut s, sm);
        let _ = monitoring(&mut s, sm);
        let _ = driver_gaze(&mut s, sm);
        let _ = calibration(&mut s, sm);
        let _ = pose(&mut s, sm);
        let _ = carrot(&mut s, sm);
        let _ = device(&mut s, sm);
        let _ = events(&mut s, sm);
        s.sanitize();
        s
    }

    /// Non-finite numbers become neutral so nothing downstream sees NaN.
    pub fn sanitize(&mut self) {
        let fix = |value: &mut f32, neutral: f32| {
            if !value.is_finite() {
                *value = neutral;
            }
        };
        fix(&mut self.v_ego, 0.0);
        fix(&mut self.a_ego, 0.0);
        fix(&mut self.steering_deg, 0.0);
        fix(&mut self.v_cruise, 0.0);
        fix(&mut self.lead_d, 0.0);
        fix(&mut self.lead_v, 0.0);
        fix(&mut self.awareness, 100.0);
        fix(&mut self.pose_yaw, 0.0);
        fix(&mut self.pose_pitch, 0.0);
        fix(&mut self.lockout_recovery, 100.0);
        fix(&mut self.cal_perc, 100.0);
        fix(&mut self.desired_speed, 0.0);
        fix(&mut self.valid_road_limit_kph, 0.0);
        fix(&mut self.bump_distance, 0.0);
        fix(&mut self.light_sensor, -1.0);
        if !self.started_time.is_finite() || self.started_time < 0.0 {
            self.started_time = 0.0;
        }
        self.live_pose = self.live_pose.filter(|pose| pose.is_finite());
        self.dm_driver_gaze.sanitize();
        self.dm_passenger_gaze.sanitize();
        for obs in &mut self.pass_obs {
            if !obs.valid
                || !obs.d_rel.is_finite()
                || !obs.y_rel.is_finite()
                || !obs.v_rel.is_finite()
                || !obs.v_lat.is_finite()
            {
                *obs = PassObs::default();
            }
        }
    }
}

/// Resolves a fresh, non-camera-mixed road speed limit in km/h for the low-speed/standstill exception.
/// Returns 0.0 whenever the limit is unconfirmed, stale, initial-30 residual, or camera-only.
#[allow(clippy::too_many_arguments)]
pub fn resolve_valid_road_limit(
    carrot_fresh: bool,
    active_carrot: i32,
    road_limit: i32,
    x_spd_type: i32,
    x_spd_limit: i32,
    x_spd_dist: i32,
    vehicle_navi_active: bool,
    vehicle_navi_speed: i32,
    navi_owner: &str,
    navi_owner_age_ms: i32,
) -> f32 {
    if !carrot_fresh {
        return 0.0;
    }
    let veh = if vehicle_navi_active && (20..=140).contains(&vehicle_navi_speed) {
        Some(vehicle_navi_speed as f32)
    } else {
        None
    };
    let owner_fresh = navi_owner.is_empty() || (0..=5000).contains(&navi_owner_age_ms);
    let camera_mixed =
        x_spd_type >= 0 && x_spd_dist > 0 && x_spd_limit > 0 && x_spd_limit == road_limit;
    let ext =
        if active_carrot >= 2 && owner_fresh && (20..=140).contains(&road_limit) && !camera_mixed {
            Some(road_limit as f32)
        } else {
            None
        };
    match (veh, ext) {
        (Some(a), Some(b)) => a.max(b),
        (Some(a), None) => a,
        (None, Some(b)) => b,
        (None, None) => 0.0,
    }
}

fn topic_fresh_against_car(sm: &State, name: &str, max_skew_ns: u64) -> bool {
    let Ok(topic) = sm.topic(name) else {
        return false;
    };
    if !topic.seen || !topic.alive || !topic.valid {
        return false;
    }
    if let Ok(car) = sm.topic("carState") {
        if car.seen
            && car.log_mono_time > 0
            && topic.log_mono_time > 0
            && topic.log_mono_time.abs_diff(car.log_mono_time) > max_skew_ns
        {
            return false;
        }
    }
    true
}

fn push_pass_obs(s: &mut Signals, obs: PassObs) {
    if let Some(existing) = s
        .pass_obs
        .iter_mut()
        .find(|slot| slot.valid && slot.track_id == obs.track_id && slot.side == obs.side)
    {
        if obs.from_radar_state && !existing.from_radar_state {
            *existing = obs;
        }
        return;
    }
    if let Some(slot) = s.pass_obs.iter_mut().find(|slot| !slot.valid) {
        *slot = obs;
    }
}

type Read = Result<(), crate::Error>;

fn car(s: &mut Signals, sm: &State) -> Read {
    let cs = messages::car_state(sm)?;
    s.gear = match cs.get_gear_shifter() {
        Ok(GearShifter::Park) => Gear::Park,
        Ok(GearShifter::Drive | GearShifter::Sport | GearShifter::Low | GearShifter::Eco) => {
            Gear::Drive
        }
        Ok(GearShifter::Neutral) => Gear::Neutral,
        Ok(GearShifter::Reverse) => Gear::Reverse,
        _ => Gear::Other,
    };
    s.standstill = cs.get_standstill();
    s.v_ego = cs.get_v_ego();
    s.a_ego = cs.get_a_ego();
    s.car_fresh = sm
        .topic("carState")
        .is_ok_and(|t| t.seen && t.valid && t.alive)
        && cs.get_can_valid();
    s.read_camera_limit(cs);
    s.yaw_rate = (s.car_fresh && cs.get_yaw_rate().is_finite()).then(|| cs.get_yaw_rate());
    s.left_blinker = cs.get_left_blinker();
    s.right_blinker = cs.get_right_blinker();
    s.left_blindspot = cs.get_left_blindspot();
    s.right_blindspot = cs.get_right_blindspot();
    s.steering_deg = cs.get_steering_angle_deg();
    s.v_cruise = cs.get_v_cruise_cluster();
    s.set_kph = cs.get_v_cruise();
    s.cluster_ratio = cs.get_v_clu_ratio();
    s.brake_hold = cs.get_brake_hold_active();
    s.navi_tunnel = cs.get_navi_tunnel();
    s.bump_distance = cs.get_speed_bump_distance();
    s.parking_proximity = cs.get_parking_proximity();
    Ok(())
}

fn selfdrive(s: &mut Signals, sm: &State) -> Read {
    let ss = messages::selfdrive_state(sm)?;
    s.enabled = ss.get_enabled();
    s.engageable = ss.get_engageable();
    s.critical = ss.get_alert_status() == Ok(AlertStatus::Critical);
    s.refuse_sound = ss.get_alert_sound()
        == Ok(openpilot_cereal::car_capnp::car_control::h_u_d_control::AudibleAlert::Refuse);
    Ok(())
}

fn control(s: &mut Signals, sm: &State) -> Read {
    let cc = messages::car_control(sm)?;
    s.lat_active = cc.get_lat_active();
    s.long_active = cc.get_long_active();
    Ok(())
}

fn radar(s: &mut Signals, sm: &State) -> Read {
    let lead = messages::radar_state(sm)?.get_lead_one()?;
    let topic = sm.topic("radarState")?;
    if !(topic.seen
        && topic.alive
        && topic.valid
        && lead.get_d_rel().is_finite()
        && lead.get_v_rel().is_finite())
    {
        return Ok(());
    }
    s.radar_frame = Some(topic.receive_frame);
    s.lead_track = lead.get_radar_track_id();
    s.lead = lead.get_status();
    s.lead_d = lead.get_d_rel();
    s.lead_v = lead.get_v_rel();
    Ok(())
}

fn passing(s: &mut Signals, sm: &State) -> Read {
    let rs = messages::radar_state(sm)?;
    if topic_fresh_against_car(sm, "radarState", 500_000_000) {
        for (side, list) in [(-1_i8, rs.get_leads_left()?), (1_i8, rs.get_leads_right()?)] {
            for ld in list {
                let tid = ld.get_radar_track_id();
                if !ld.get_status() || (!ld.get_radar() && tid < 0) {
                    continue;
                }
                let d_rel = ld.get_d_rel();
                let y_rel = ld.get_y_rel();
                let v_rel = ld.get_v_rel();
                let v_lat = ld.get_v_lat();
                if (0.5..=28.0).contains(&d_rel)
                    && (1.6..=4.8).contains(&y_rel.abs())
                    && v_rel >= 2.5
                    && v_lat.abs() <= 1.8
                {
                    push_pass_obs(
                        s,
                        PassObs {
                            valid: true,
                            track_id: if tid >= 0 {
                                tid as u64
                            } else {
                                // Stable synthetic bucket when track_id is unavailable
                                0x8000_0000_0000_0000 | if side < 0 { 1 } else { 2 }
                            },
                            side,
                            d_rel,
                            y_rel,
                            v_rel,
                            v_lat,
                            from_radar_state: true,
                        },
                    );
                }
            }
        }
    }
    Ok(())
}

fn live_tracks(s: &mut Signals, sm: &State) -> Read {
    if !topic_fresh_against_car(sm, "liveTracks", 500_000_000) {
        return Ok(());
    }
    let topic = sm.topic("liveTracks")?;
    let event::Which::LiveTracks(value) = topic.event()?.which()? else {
        return Ok(());
    };
    let rd = value?;
    if let Ok(err) = rd.get_errors() {
        if err.get_can_error()
            || err.get_radar_fault()
            || err.get_wrong_config()
            || err.get_radar_unavailable_temporary()
        {
            return Ok(());
        }
    }
    let display = rd.get_display_points()?;
    let pts = if rd.get_has_display_data() && !display.is_empty() {
        display
    } else {
        rd.get_points()?
    };
    for p in pts {
        if !p.get_measured() {
            continue;
        }
        let d_rel = p.get_d_rel();
        let y_rel = p.get_y_rel();
        let v_rel = p.get_v_rel();
        let v_lat = p.get_yv_rel();
        if (0.5..=28.0).contains(&d_rel)
            && (1.6..=4.8).contains(&y_rel.abs())
            && v_rel >= 2.5
            && v_lat.abs() <= 1.8
        {
            let side = if y_rel > 0.0 { -1 } else { 1 };
            push_pass_obs(
                s,
                PassObs {
                    valid: true,
                    track_id: p.get_track_id(),
                    side,
                    d_rel,
                    y_rel,
                    v_rel,
                    v_lat,
                    from_radar_state: false,
                },
            );
        }
    }
    Ok(())
}

fn fresh(sm: &State, name: &str) -> bool {
    sm.topic(name)
        .is_ok_and(|topic| topic.seen && topic.valid && topic.alive)
}

pub(super) fn confirmed_color(color: u8, tracks: &[signal_display::Track]) -> u8 {
    let expected = match color {
        1 => "red",
        2 => "green",
        _ => return 0,
    };
    // Same front region as plannerd::signal::start::front. Never reuse held boxes.
    let mut found = false;
    for track in tracks {
        let [x1, y1, x2, y2] = track.bounds;
        if track.held
            || !(0.3..=0.75).contains(&((x1 + x2) / 2688.))
            || !(0.08..=0.55).contains(&((y1 + y2) / 1520.))
        {
            continue;
        }
        if !track.confirmed || !(0.0..=0.35).contains(&track.age) || track.state != expected {
            return 0;
        }
        found = true;
    }
    if found {
        color
    } else {
        0
    }
}

fn plan(s: &mut Signals, sm: &State, lights: &mut signal_display::Reader) -> Read {
    let plan = messages::longitudinal_plan(sm)?;
    s.fcw = plan.get_fcw();
    // The mode is a setting, so it stays true while the plan itself is marked invalid.
    if sm
        .topic("longitudinalPlan")
        .is_ok_and(|topic| topic.seen && topic.alive)
    {
        s.drive_mode = DriveMode::from_plan(plan.get_my_driving_mode());
    }
    if !fresh(sm, "longitudinalPlan") || !s.car_fresh {
        return Ok(());
    }
    if fresh(sm, "carrotMan")
        && fresh(sm, "carControl")
        && fresh(sm, "selfdriveState")
        && !plan.get_should_stop()
        && plan.get_longitudinal_plan_source() == Ok(LongitudinalPlanSource::Cruise)
    {
        s.binding_cruise = Some(plan.get_cruise_target());
    }
    let color = plan.get_signal_observation_color();
    if s.standstill
        && !plan.get_signal_detection_suspended()
        && matches!(color, 1 | 2)
        && fresh(sm, "roadCameraState")
    {
        if let event::Which::RoadCameraState(camera) =
            sm.topic("roadCameraState")?.event()?.which()?
        {
            let camera = camera?;
            let frame = (
                camera.get_frame_id(),
                camera.get_timestamp_eof() as f64 * 1e-9,
                1344,
                760,
                false,
            );
            let tracks = lights.read(
                signal_display::monotonic(),
                Some(frame),
                signal_display::display_requested,
            );
            s.traffic = confirmed_color(color, &tracks);
        }
    }
    Ok(())
}

fn model(s: &mut Signals, sm: &State) -> Read {
    let state = messages::model(sm)?.get_meta()?.get_lane_change_state();
    s.lane_change = matches!(
        state,
        Ok(LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing)
    );
    Ok(())
}

fn monitoring(s: &mut Signals, sm: &State) -> Read {
    let dm = messages::driver_monitoring_state(sm)?;
    s.dm_level = match dm.get_alert_level() {
        Ok(AlertLevel::One) => 1,
        Ok(AlertLevel::Two) => 2,
        Ok(AlertLevel::Three) => 3,
        _ => 0,
    };
    s.dm_vision = dm.get_active_policy() != Ok(MonitoringPolicy::Wheeltouch);
    s.lockout = dm.get_lockout();
    s.lockout_recovery = f32::from(dm.get_lockout_recovery_percent());
    let vision = dm.get_vision_policy_state()?;
    s.face_detected = vision.get_face_detected();
    s.awareness = f32::from(if s.dm_vision {
        vision.get_awareness_percent()
    } else {
        dm.get_wheeltouch_policy_state()?.get_awareness_percent()
    });
    let types = vision.get_distracted_types()?;
    s.dm_pose = types.get_pose() || types.get_eye();
    s.dm_phone = types.get_phone();
    let pose = vision.get_pose()?;
    s.pose_yaw = pose.get_yaw();
    s.pose_pitch = pose.get_pitch();
    Ok(())
}

fn read_seat_gaze(
    data: openpilot_cereal::log_capnp::driver_state_v2::driver_data::Reader<'_>,
) -> SeatGaze {
    let ori = data.get_face_orientation().ok();
    let std = data.get_face_orientation_std().ok();
    let (pitch, yaw) = match ori {
        Some(list) if list.len() >= 2 => (list.get(0), list.get(1)),
        _ => (9.9, 9.9),
    };
    let (pitch_std, yaw_std) = match std {
        Some(list) if list.len() >= 2 => (list.get(0), list.get(1)),
        _ => (9.9, 9.9),
    };
    SeatGaze {
        face_prob: data.get_face_prob(),
        pitch,
        yaw,
        pitch_std,
        yaw_std,
    }
}

fn driver_gaze(s: &mut Signals, sm: &State) -> Read {
    if !topic_fresh_against_car(sm, "driverStateV2", 500_000_000) {
        return Ok(());
    }
    let model = messages::driver_state(sm)?;
    let is_rhd = messages::driver_monitoring_state(sm)
        .map(|dm| dm.get_is_r_h_d())
        .unwrap_or(false);
    let left = read_seat_gaze(model.get_left_driver_data()?);
    let right = read_seat_gaze(model.get_right_driver_data()?);
    s.dm_gaze_fresh = true;
    if is_rhd {
        s.dm_driver_gaze = right;
        s.dm_passenger_gaze = left;
    } else {
        s.dm_driver_gaze = left;
        s.dm_passenger_gaze = right;
    }
    Ok(())
}

fn calibration(s: &mut Signals, sm: &State) -> Read {
    let topic = sm.topic("liveCalibration")?;
    if !topic.seen {
        return Ok(());
    }
    if let event::Which::LiveCalibration(value) = topic.event()?.which()? {
        let calibration = value?;
        s.calibration = match calibration.get_cal_status() {
            Ok(Status::Uncalibrated) => Calibration::Uncalibrated,
            Ok(Status::Recalibrating) => Calibration::Recalibrating,
            Ok(Status::Invalid) => Calibration::Invalid,
            _ => Calibration::Calibrated,
        };
        s.cal_perc = f32::from(calibration.get_cal_perc());
    }
    Ok(())
}

fn pose(s: &mut Signals, sm: &State) -> Read {
    if !topic_fresh_against_car(sm, "livePose", 500_000_000)
        || sm.topic("livePose")?.log_mono_time == 0
    {
        return Ok(());
    }
    let pose = messages::live_pose(sm)?;
    let acceleration = pose.get_acceleration_device()?;
    let angular_velocity = pose.get_angular_velocity_device()?;
    if acceleration.get_valid() && angular_velocity.get_valid() {
        s.live_pose = Some(PoseSample {
            mono_ns: sm.topic("livePose")?.log_mono_time,
            acc_z: acceleration.get_z(),
            gyro_y: angular_velocity.get_y(),
        });
    }
    Ok(())
}

fn carrot(s: &mut Signals, sm: &State) -> Read {
    let man = messages::carrot_man(sm)?;
    let source = man.get_desired_source()?.to_str()?;
    let stamp = sm.topic("carrotMan")?.log_mono_time;
    if source == "hda_bump" && stamp == 0 {
        return Ok(());
    }
    s.source = match source {
        "hda" | "hda_section" => Source::Hda,
        "atc" => Source::Atc,
        "vturn" => Source::Vturn,
        "hda_bump" => Source::Bump,
        "school" => Source::School,
        _ => Source::None,
    };
    let atc = man.get_atc_type()?.to_str()?;
    s.atc_active = matches!(atc, "atc left" | "atc right" | "turn left" | "turn right");
    s.desired_speed = man.get_desired_speed() as f32;
    s.road_limit = man.get_n_road_limit_speed();
    s.turn_dir = match man.get_x_turn_info() {
        1 => -1,
        2 => 1,
        _ if atc.ends_with("left") => -1,
        _ if atc.ends_with("right") => 1,
        _ => 0,
    };
    s.turn_dist = man.get_x_dist_to_turn();
    s.vturn_speed = man.get_v_turn_speed();
    let carrot_fresh = topic_fresh_against_car(sm, "carrotMan", 5_000_000_000);
    if carrot_fresh && s.source == Source::Bump {
        s.bump_guided_ns = Some(stamp);
    }
    let navi_owner = man
        .get_navi_owner()
        .ok()
        .and_then(|t| t.to_str().ok())
        .unwrap_or("");
    s.valid_road_limit_kph = resolve_valid_road_limit(
        carrot_fresh,
        man.get_active_carrot(),
        s.road_limit,
        man.get_x_spd_type(),
        man.get_x_spd_limit(),
        man.get_x_spd_dist(),
        man.get_vehicle_navi_active(),
        man.get_vehicle_navi_speed(),
        navi_owner,
        man.get_navi_owner_age_ms(),
    );
    Ok(())
}

fn device(s: &mut Signals, sm: &State) -> Read {
    let device = messages::device_state(sm)?;
    s.wifi = Wifi::read(
        device.get_network_type().ok(),
        device.get_network_strength().ok(),
    );
    Ok(())
}

fn events(s: &mut Signals, sm: &State) -> Read {
    let mut bits = 0;
    for event in messages::onroad_events(sm)? {
        let Ok(name) = event.get_name() else {
            continue;
        };
        let device = |reason: u8, s: &mut Signals| {
            s.device_reason = reason;
            Events::DEVICE
        };
        bits |= match name {
            EventName::Fcw | EventName::StockFcw => Events::FCW,
            EventName::Aeb | EventName::StockAeb => Events::AEB,
            EventName::ImpactDetected => Events::IMPACT,
            EventName::SteerSaturated => Events::STEER_SAT,
            EventName::CalibrationInvalid => Events::CALIB_INVALID,
            EventName::Overheat => device(0, s),
            EventName::OutOfSpace => device(1, s),
            EventName::LowMemory => device(2, s),
            EventName::ModeldLagging => device(3, s),
            EventName::JetlinkLost => device(4, s),
            EventName::CameraMalfunction => device(5, s),
            EventName::CommIssue
            | EventName::CommIssueAvgFreq
            | EventName::CanError
            | EventName::ControlsMismatch
            | EventName::ProcessNotRunning => Events::FAULT,
            EventName::GasPressedOverride => Events::GAS_OVERRIDE,
            EventName::SteerOverride => Events::STEER_OVERRIDE,
            EventName::RadarCutin => Events::CUTIN,
            EventName::LaneChangeBlocked => Events::LANE_BLOCKED,
            EventName::BrakeHold if event.get_no_entry() => {
                Events::BRAKE_HOLD | Events::BRAKE_HOLD_NO_ENTRY
            }
            EventName::BrakeHold => Events::BRAKE_HOLD,
            EventName::ResumeRequired => Events::RESUME,
            EventName::RadarStationaryLead => Events::STAT_LEAD,
            EventName::PersonalityChanged => Events::PERSONALITY,
            EventName::UserBookmark => Events::BOOKMARK,
            EventName::DriverUnresponsive1
            | EventName::DriverUnresponsive2
            | EventName::DriverUnresponsive3 => Events::UNRESP,
            EventName::Ldw => Events::LDW,
            EventName::UpdateRebootRequired => Events::REBOOT,
            _ if event.get_no_entry() => {
                s.no_entry_reason = match name {
                    EventName::DoorOpen => 0,
                    EventName::SeatbeltNotLatched => 1,
                    EventName::WrongGear => 2,
                    EventName::ParkBrake => 3,
                    EventName::EspDisabled => 4,
                    EventName::CruiseDisabled => 5,
                    EventName::BelowEngageSpeed => 6,
                    _ => 7,
                };
                Events::NO_ENTRY
            }
            _ => 0,
        };
    }
    s.events = Events(bits);
    Ok(())
}
