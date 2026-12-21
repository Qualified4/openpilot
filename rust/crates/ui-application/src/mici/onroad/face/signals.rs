//! One frame of inputs for the face, copied out of the SubMaster and UI state.
//! A topic that is missing or unreadable falls back to the neutral value: the face never fails a frame.
use super::{bump::PoseSample, pass::PassObs};
use crate::{
    signal_display,
    state::{messages, UiState},
};
use chrono::Timelike;
use openpilot_cereal::{
    car_capnp::{
        car_control::h_u_d_control::VisualAlert,
        car_state::{self, GearShifter},
    },
    log_capnp::{
        device_state::{NetworkStrength, NetworkType},
        driver_monitoring_state::{AlertLevel, MonitoringPolicy},
        event,
        live_calibration_data::Status,
        onroad_event::EventName,
        selfdrive_state::{AlertSize, AlertStatus},
        LaneChangeState,
    },
};
use openpilot_messaging::state::State;
pub use openpilot_mici_face::signals::*;

/// Reads one frame. Each source is read on its own so one bad topic only neutralises its own fields.
pub fn read(ui: &UiState, sm: &State, lights: &mut signal_display::Reader) -> Signals {
    let mut s = Signals::NEUTRAL;
    s.started = ui.started;
    s.started_time = ui.started_time;
    s.personality = ui.personality;
    s.egpu_present = ui.slow.usbgpu_present;
    s.egpu_loading = ui.slow.usbgpu_loading;
    s.egpu_active = ui.slow.usbgpu_active;
    s.egpu_failed = ui.slow.usbgpu_startup_failed;
    s.egpu_progress = ui.egpu_progress;
    s.light_sensor = ui.light_sensor as f32;
    s.local_hour = Some((chrono::Local::now().hour() % 24) as u8);
    s.car_seen = sm.topic("carState").is_ok_and(|topic| topic.seen);
    let school_zone = car(&mut s, sm).unwrap_or(false);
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
    let _ = carrot(&mut s, sm, school_zone);
    let _ = device(&mut s, sm);
    let _ = events(&mut s, sm);
    s.sanitize();
    s
}

// Match carrot-man's vehicle_camera input. The same speed field can be
// an ordinary road limit once the matching camera distance is gone.
pub(super) fn read_camera_limit(s: &mut Signals, cs: car_state::Reader<'_>) {
    let distance = cs.get_speed_limit_distance();
    let limit = cs.get_speed_limit();
    s.section_active = s.car_fresh && cs.get_vehicle_navi_section_active();
    s.section_hold = s.section_active && distance <= 1.0;
    s.navi_posted = cs.get_vehicle_navi_speed() as i32;
    // Do not infer a camera safety factor from a school-zone sign.
    s.navi_bare = cs.get_school_zone_active()
        || (cs.get_vehicle_navi_section_active()
            && cs
                .get_vehicle_navi_camera_points()
                .is_ok_and(|points| !points.is_empty()));
    s.camera_limit = if s.car_fresh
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

pub(super) fn read_wifi(kind: Option<NetworkType>, strength: Option<NetworkStrength>) -> Wifi {
    match (kind, strength) {
        (Some(NetworkType::Wifi), Some(NetworkStrength::Poor)) => Wifi::Weak,
        (Some(NetworkType::Wifi), _) => Wifi::Linked,
        (Some(NetworkType::None), _) => Wifi::Searching,
        _ => Wifi::Hidden,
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

type Read = Result<(), crate::Error>;

fn car(s: &mut Signals, sm: &State) -> Result<bool, crate::Error> {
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
    read_camera_limit(s, cs);
    s.yaw_rate = (s.car_fresh && cs.get_yaw_rate().is_finite()).then(|| cs.get_yaw_rate());
    s.left_blinker = cs.get_left_blinker();
    s.right_blinker = cs.get_right_blinker();
    s.left_blindspot = cs.get_left_blindspot();
    s.right_blindspot = cs.get_right_blindspot();
    s.steering_deg = cs.get_steering_angle_deg();
    s.v_cruise = cs.get_v_cruise_cluster();
    s.set_kph = cs.get_v_cruise();
    s.brake_hold = cs.get_brake_hold_active();
    s.navi_tunnel = cs.get_navi_tunnel();
    s.bump_distance = cs.get_speed_bump_distance();
    s.parking_proximity = cs.get_parking_proximity();
    Ok(s.car_fresh && cs.get_school_zone_active())
}

/// Keep live alert text out of the shared face animation state. Like the compact HUD,
/// use the current message across display frames, but never across ignition cycles.
pub(super) fn prompt<'a>(
    ui: &UiState,
    sm: &'a State,
    steer_sat_visible: bool,
) -> Option<(&'a str, &'a str)> {
    if !ui.started || sm.topic("selfdriveState").ok()?.receive_frame < ui.started_frame {
        return None;
    }
    let ss = messages::selfdrive_state(sm).ok()?;
    let status = ss.get_alert_status().ok()?;
    let size = ss.get_alert_size().ok()?;
    // A full-size Normal alert can be informational (e.g. Reverse).
    let takeover =
        size == AlertSize::Full && ss.get_alert_hud_visual() == Ok(VisualAlert::SteerRequired);
    if status == AlertStatus::Critical
        || size == AlertSize::None
        || (status != AlertStatus::UserPrompt && !takeover)
    {
        return None;
    }
    // The yoke can outlast the event or overlap a different selected alert.
    if steer_sat_visible
        && !takeover
        && ss
            .get_alert_type()
            .is_ok_and(|kind| kind.as_bytes() == b"steerSaturated/warning")
    {
        return None;
    }
    let title = ss
        .get_alert_text1()
        .ok()
        .and_then(|s| s.to_str().ok())
        .unwrap_or_default();
    let reason = ss
        .get_alert_text2()
        .ok()
        .and_then(|s| s.to_str().ok())
        .unwrap_or_default();
    match (title.trim(), reason.trim()) {
        ("", "") => None,
        ("", reason) => Some((reason, "")),
        lines => Some(lines),
    }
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
                    s.push_pass(PassObs {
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
                    });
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
            s.push_pass(PassObs {
                valid: true,
                track_id: p.get_track_id(),
                side,
                d_rel,
                y_rel,
                v_rel,
                v_lat,
                from_radar_state: false,
            });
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

fn carrot(s: &mut Signals, sm: &State, school_zone: bool) -> Read {
    let man = messages::carrot_man(sm)?;
    let source = man.get_desired_source()?.to_str()?;
    let stamp = sm.topic("carrotMan")?.log_mono_time;
    if source == "hda_bump" && stamp == 0 {
        return Ok(());
    }
    s.source = match source {
        // The HDA camera can own the target even with school control off.
        "hda" if school_zone && !s.section_hold => Source::School,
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
    s.navi_target = man.get_vehicle_navi_speed();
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
    s.wifi = read_wifi(
        device.get_network_type().ok(),
        device.get_network_strength().ok(),
    );
    Ok(())
}

/// The caption index in `NO_ENTRY_REASONS` for an event that can refuse engagement.
fn no_entry_reason(name: EventName) -> u8 {
    use EventName as E;
    match name {
        E::DoorOpen => 0,
        E::SeatbeltNotLatched => 1,
        E::WrongGear | E::ReverseGear => 2,
        E::ParkBrake => 3,
        E::EspDisabled | E::EspActive => 4,
        E::CruiseDisabled => 5,
        E::BelowEngageSpeed => 6,
        E::CalibrationIncomplete | E::CalibrationRecalibrating | E::VehicleSensorsInvalid => 8,
        E::CalibrationInvalid => 9,
        E::ModeldLagging => 10,
        E::CameraMalfunction | E::CameraFrameRate => 11,
        E::LocationdTemporaryError
        | E::LocationdPermanentError
        | E::ParamsdTemporaryError
        | E::ParamsdPermanentError
        | E::PosenetInvalid
        | E::SensorDataInvalid => 12,
        E::CanError | E::CanBusMissing | E::PandaCanFault | E::RelayMalfunction => 13,
        E::CommIssue
        | E::CommIssueAvgFreq
        | E::ProcessNotRunning
        | E::SelfdrivedLagging
        | E::ControlsMismatch
        | E::UsbError
        | E::LowMemory => 14,
        E::RadarFault | E::RadarTempUnavailable => 15,
        E::SteerTempUnavailable | E::SteerUnavailable | E::SteerTimeLimit => 16,
        E::AccFaulted => 17,
        E::WrongCruiseMode => 18,
        E::SpeedTooHigh => 19,
        E::TooDistracted => 20,
        E::DeviceFalling => 21,
        E::SelfdriveInitializing => 22,
        E::Overheat => 23,
        E::OutOfSpace => 24,
        _ => NO_ENTRY_GENERIC,
    }
}

/// The reason kept after `name` also refuses: the first one with a reason of its own.
fn prefer_reason(kept: Option<u8>, name: EventName) -> u8 {
    match kept {
        Some(reason) if reason != NO_ENTRY_GENERIC => reason,
        _ => no_entry_reason(name),
    }
}

fn events(s: &mut Signals, sm: &State) -> Read {
    let mut bits = 0;
    let mut refusal = None;
    for event in messages::onroad_events(sm)? {
        let Ok(name) = event.get_name() else {
            continue;
        };
        // Any event that can refuse engagement names its reason, also those shown as a device
        // state or fault below; the first one with a reason of its own wins over the generic one.
        if event.get_no_entry() && name != EventName::BrakeHold {
            refusal = Some(prefer_reason(refusal, name));
        }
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
            EventName::CameraMalfunction => device(4, s),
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
            _ if event.get_no_entry() => Events::NO_ENTRY,
            _ => 0,
        };
    }
    // With nothing that refuses in sight, a refusal says only that it cannot engage.
    s.no_entry_reason = refusal.unwrap_or(NO_ENTRY_GENERIC);
    s.events = Events(bits);
    Ok(())
}

#[cfg(test)]
mod no_entry_tests {
    use super::{
        no_entry_reason, prefer_reason, EventName as E, NO_ENTRY_GENERIC, NO_ENTRY_REASONS,
    };

    /// Every refusal the owner met on the road names its cause instead of only "켤 수 없음".
    #[test]
    fn common_refusals_name_their_cause() {
        for (event, caption) in [
            (E::LocationdTemporaryError, "주행 정보 오류"),
            (E::ParamsdTemporaryError, "주행 정보 오류"),
            (E::ModeldLagging, "모델 지연"),
            (E::CalibrationIncomplete, "보정 중"),
            (E::CalibrationInvalid, "보정 실패"),
            (E::CanError, "차량 연결 오류"),
            (E::CommIssue, "기기 점검"),
            (E::ControlsMismatch, "기기 점검"),
            (E::UsbError, "기기 점검"),
            (E::RadarFault, "레이다 오류"),
            (E::SteerTempUnavailable, "차선 유지 오류"),
            (E::DoorOpen, "문 열림"),
            (E::BelowEngageSpeed, "속도 낮음"),
        ] {
            assert_eq!(
                NO_ENTRY_REASONS[usize::from(no_entry_reason(event))],
                caption,
                "{event:?}"
            );
        }
        assert_eq!(
            NO_ENTRY_REASONS[usize::from(NO_ENTRY_GENERIC)],
            "켤 수 없음"
        );
        assert_eq!(no_entry_reason(E::ButtonCancel), NO_ENTRY_GENERIC);
    }

    /// Every caption in the table is reachable, so none is dead text.
    #[test]
    fn every_reason_is_used() {
        let used: std::collections::BTreeSet<u8> = (0..200u16)
            .filter_map(|n| E::try_from(n).ok())
            .map(no_entry_reason)
            .collect();
        assert_eq!(used.len(), NO_ENTRY_REASONS.len());
        assert!(used
            .iter()
            .all(|&r| usize::from(r) < NO_ENTRY_REASONS.len()));
    }

    /// A specific cause is not hidden by a generic one, whichever comes first.
    #[test]
    fn a_specific_cause_wins_over_the_generic_one() {
        let pick = |events: &[E]| events.iter().fold(None, |k, &e| Some(prefer_reason(k, e)));
        let modeld = no_entry_reason(E::ModeldLagging);
        assert_eq!(pick(&[E::ButtonCancel, E::ModeldLagging]), Some(modeld));
        assert_eq!(pick(&[E::ModeldLagging, E::ButtonCancel]), Some(modeld));
        assert_eq!(
            pick(&[E::ModeldLagging, E::DoorOpen]),
            Some(modeld),
            "the first cause stays"
        );
        assert_eq!(pick(&[E::ButtonCancel]), Some(NO_ENTRY_GENERIC));
    }
}
