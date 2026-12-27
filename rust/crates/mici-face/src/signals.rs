//! One frame of inputs for the face. On the device they are copied out of the SubMaster and UI state;
//! elsewhere they come from 20 Hz log samples (`ROADVIEWER_INTEGRATION.md` lists the source fields).
use super::{
    bump::PoseSample,
    pass::{PassObs, PassObsList},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum DriveMode {
    Eco,
    /// Normal (3), unset or unknown.
    #[default]
    Normal,
    Safe,
    High,
}
impl DriveMode {
    pub const fn from_plan(value: i32) -> Self {
        match value {
            1 => Self::Eco,
            2 => Self::Safe,
            4 => Self::High,
            _ => Self::Normal,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Calibration {
    #[default]
    Calibrated,
    Uncalibrated,
    Recalibrating,
    Invalid,
}

/// Wi-Fi as the corner indicator shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
}

/// `onroadEvents` the face reacts to, one bit each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
pub const DEVICE_REASONS: [&str; 5] = [
    "과열",
    "저장공간 부족",
    "메모리 부족",
    "모델 지연",
    "카메라 오류",
];
/// Engage refusal reasons (mockup `noengage`), short enough for the caption and drawn only with
/// glyphs the face font has. `NO_ENTRY_GENERIC` is the fallback for an event without its own reason.
pub const NO_ENTRY_REASONS: [&str; 25] = [
    "문 열림",
    "안전벨트",
    "기어 확인",
    "주차 브레이크",
    "ESP 꺼짐",
    "크루즈 꺼짐",
    "속도 낮음",
    "켤 수 없음",
    "보정 중",
    "보정 실패",
    "모델 지연",
    "카메라 오류",
    "주행 정보 오류",
    "차량 연결 오류",
    "기기 점검",
    "레이다 오류",
    "차선 유지 오류",
    "크루즈 오류",
    "크루즈 확인",
    "감속 필요",
    "전방 주시",
    "기기 장착 확인",
    "준비 중",
    "과열",
    "저장공간 부족",
];
pub const NO_ENTRY_GENERIC: u8 = 7;

/// One seat's driver-monitoring face gaze sample from `driverStateV2`.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SeatGaze {
    pub face_prob: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub pitch_std: f32,
    pub yaw_std: f32,
}

/// Screen direction of a seat for the eyes (gaze match and seat glance alike): -1 left, +1 right.
/// The seat gazes arrive already mapped to driver / passenger; the driver sits on the left on the
/// left-hand-drive cars the signals describe (no right-hand-drive flag reaches the face), so the
/// driver is `-1` and the passenger `+1`.
pub const fn seat_dir(driver: bool) -> f32 {
    if driver {
        -1.0
    } else {
        1.0
    }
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default = "Signals::neutral"))]
pub struct Signals {
    /// carState has been received at least once (boot screen until then).
    pub car_seen: bool,
    pub started: bool,
    pub enabled: bool,
    pub engageable: bool,
    pub critical: bool,
    pub steer_required: bool,
    pub refuse_sound: bool,
    pub lat_active: bool,
    pub long_active: bool,
    pub drive_mode: DriveMode,
    pub gear: Gear,
    pub standstill: bool,
    pub v_ego: f32,
    /// Instrument-cluster speed (`carState.vEgoCluster`) in m/s; `0.0` when unavailable.
    pub v_ego_cluster: f32,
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
    /// The planner brakes or stands for a light (1 red) or read go within such a stop (2 green, also for
    /// a moment after the car left). Not trafficState alone: that guess is also red behind a stopped car.
    pub traffic: u8,
    pub set_kph: f32,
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
    /// Raw HDA limit, before the planner's safety factor and approach ramp.
    pub camera_limit: i32,
    /// Posted limit of the stock navigation (`carState.vehicleNaviSpeed`), 0 without one.
    pub navi_posted: i32,
    /// What carrot-man aims for under it (`carrotMan.vehicleNaviSpeed`): the posted limit times the
    /// safety factor, unless `navi_bare`.
    pub navi_target: i32,
    /// `navi_target` carries no safety factor: a section lists a camera ahead, or a school zone.
    pub navi_bare: bool,
    /// Inside a section with no camera ahead. `desiredSource` cannot tell: it alternates between
    /// `hda` and `hda_section` as the average is corrected.
    pub section_hold: bool,
    /// The navigation's own section flag (`carState.vehicleNaviSectionActive`, fresh), with or without
    /// a camera ahead in it: only its fall is the end of a section.
    pub section_active: bool,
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
    /// Percent of the eGPU start, `None` while unknown.
    pub egpu_progress: Option<u8>,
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
    /// `carState.parkingZones`: the same sensors one by one, 3 bits each (see `ultra::ZONE_DIR` for the
    /// order). 0 in logs from before it existed.
    pub parking_zones: u32,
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
    /// Destination arrival signal while parked (rising edge plays the arrival greeting once per drive).
    pub arrived: bool,
    /// Stock navigation 0x4B9 SEGMENT route state: 0 unknown/stale, 1 unguided, 2 guiding, 3 recalculating.
    pub navi_route: u8,
    /// OEM navigation tollgate flag (`carState.naviToll`, `0x4A3 HDA_INFO_4A3.TollExist == 1`).
    pub navi_toll: bool,
    /// Device-frame yaw rate from `livePose.angularVelocityDevice.z` (rad/s).
    pub pose_yaw_rate: Option<f32>,
}

impl Signals {
    /// Speed shown on the display (cluster speed when present, else `v_ego`), in km/h.
    /// Returns `None` when the signal is stale or non-finite.
    pub fn display_speed_kph(&self) -> Option<f32> {
        if !self.car_fresh {
            return None;
        }
        let mps = if self.v_ego_cluster.is_finite() && self.v_ego_cluster > 0.0 {
            self.v_ego_cluster
        } else if self.v_ego.is_finite() && self.v_ego >= 0.0 {
            self.v_ego
        } else {
            return None;
        };
        let kph = mps * 3.6;
        kph.is_finite().then_some(kph)
    }

    /// A missing or ambiguous blinker supplies no direction.
    pub(crate) fn blinker_side(&self) -> i8 {
        i8::from(self.right_blinker) - i8::from(self.left_blinker)
    }

    /// Curve scene: the curve must also say which way it bends.
    pub fn curve_braking(&self) -> bool {
        self.slowing_for(Source::Vturn) && (1..200).contains(&self.vturn_speed.unsigned_abs())
    }

    /// Slowing for a camera that is still ahead, not just keeping a section's speed.
    pub fn camera_braking(&self) -> bool {
        self.slowing_for(Source::Hda) && !self.section_hold
    }

    pub fn school_braking(&self) -> bool {
        self.slowing_for(Source::School)
    }

    pub fn bump_braking(&self) -> bool {
        self.slowing_for(Source::Bump)
    }

    pub fn atc_braking(&self) -> bool {
        self.slowing_for(Source::Atc)
    }

    fn slowing_for(&self, source: Source) -> bool {
        self.source == source && self.slowing_for_target()
    }

    /// Something ahead slows the moving car below the set speed.
    pub fn slowing_for_target(&self) -> bool {
        self.limited_by_target() && !self.standstill
    }

    /// Something ahead holds the target below the set speed, moving or stopped. Deliberately blind
    /// to the car's own speed and to the plan: a car at its target, or one held lower by a lead, is
    /// still under that limit.
    pub fn limited_by_target(&self) -> bool {
        self.started
            && self.enabled
            && self.long_active
            && self.car_fresh
            && self.source != Source::None
            && self.set_kph < 255.
            && (2.0..self.set_kph).contains(&self.desired_speed)
    }

    /// Everything off: what the face assumes before any message arrives.
    pub const NEUTRAL: Signals = Signals {
        car_seen: false,
        started: false,
        enabled: false,
        engageable: false,
        critical: false,
        steer_required: false,
        refuse_sound: false,
        lat_active: false,
        long_active: false,
        drive_mode: DriveMode::Normal,
        gear: Gear::Other,
        standstill: false,
        v_ego: 0.0,
        v_ego_cluster: 0.0,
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
        camera_limit: 0,
        navi_posted: 0,
        navi_target: 0,
        navi_bare: false,
        section_hold: false,
        section_active: false,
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
        egpu_progress: None,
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
        parking_zones: 0,
        local_hour: None,
        started_time: 0.0,
        dm_gaze_fresh: false,
        dm_driver_gaze: SeatGaze::INACTIVE,
        dm_passenger_gaze: SeatGaze::INACTIVE,
        arrived: false,
        navi_route: 0,
        navi_toll: false,
        pose_yaw_rate: None,
    };

    /// Fields missing from serialised signals.
    #[cfg(feature = "serde")]
    fn neutral() -> Self {
        Self::NEUTRAL
    }

    /// Keeps one lane neighbour; `radarState` wins over `liveTracks` for the same track and side.
    pub fn push_pass(&mut self, obs: PassObs) {
        if let Some(existing) = self
            .pass_obs
            .iter_mut()
            .find(|slot| slot.valid && slot.track_id == obs.track_id && slot.side == obs.side)
        {
            if obs.from_radar_state && !existing.from_radar_state {
                *existing = obs;
            }
            return;
        }
        if let Some(slot) = self.pass_obs.iter_mut().find(|slot| !slot.valid) {
            *slot = obs;
        }
    }

    /// Non-finite numbers become neutral so nothing downstream sees NaN.
    pub fn sanitize(&mut self) {
        let fix = |value: &mut f32, neutral: f32| {
            if !value.is_finite() {
                *value = neutral;
            }
        };
        fix(&mut self.v_ego, 0.0);
        fix(&mut self.v_ego_cluster, 0.0);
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
        self.pose_yaw_rate = self.pose_yaw_rate.filter(|v| v.is_finite());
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
