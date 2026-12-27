//! Offroad-only robot face demo controller driven by `/tmp/mici_face_demo.json`.
//!
//! Safety invariant: when `blocked` (`started || IsOnroad == "1"` or param read failure),
//! demo commands are 100% ignored, any active demo is immediately terminated, and
//! `/tmp/mici_face_demo.json` is removed on every poll interval if present.
use super::{
    bump::JOLT_SECS,
    director::{
        shot_timing, Badge, Corner, Director, DriveBreakKind, GazeReactKind, GreetingKind, Output,
        Overlays, ParkMood, PassInfo, SeatGazeVariant, TapReactKind, PET_RELEASE_TAIL_SECS,
        REST_AFTER,
    },
    pass::{pass_duration, PassMode},
    scene::Scene,
    signals::{Gear, Signals, Source, Wifi, NO_ENTRY_GENERIC},
};
use openpilot_mici_face::{
    mood::DriveMood, targets::section_fed_up_age, tunnel::FADE_OUT_SECS, ultra::Levels,
    variation::Variation,
};
use std::{
    fs,
    io::Read,
    path::PathBuf,
    time::{SystemTime, UNIX_EPOCH},
};

pub const DEFAULT_STATE_PATH: &str = "/tmp/mici_face_demo.json";
/// Lightweight metadata poll interval (100 ms).
pub const POLL_INTERVAL_SECS: f64 = 0.1;
/// Auto-return to Home after the last demo expression finishes.
pub const IDLE_RETURN_SECS: f64 = 10.0;
/// Ignore stale command files older than 15 seconds to prevent replay after restart/re-entry.
pub const MAX_CMD_AGE_MS: u64 = 15_000;
/// Petting demo hold duration before smooth release tail.
pub const PET_HOLD_DEMO_SECS: f64 = 3.0;
/// Ultrasonic proximity demo hold duration.
pub const PDW_HOLD_SECS: f64 = 3.5;
/// Park sleep duration before triggering `Scene::ParkWake` head shake.
pub const PARK_SLEEP_PHASE_SECS: f64 = 2.0;
const PARK_WAKE_SECS: f64 = 2.6;
/// How long each side is shown on the tour around the car.
const PDW_SIDE_SECS: f64 = 0.8;
const TICKLE_SECS: f64 = 2.5;
const TUNNEL_DAY_SECS: f64 = 3.0;
const TUNNEL_NIGHT_IN_SECS: f64 = 2.4;
const TUNNEL_NIGHT_OUT_SECS: f64 = 2.1;
/// Drive on inside after the entry: the ceiling lamps take 1.8 s to fade in fully.
const TUNNEL_IN_SECS: f64 = 5.5;
/// Time inside the tunnel before the exit begins.
const TUNNEL_INSIDE_SECS: f64 = 2.5;
/// Driving scenes and HUD graphics: long enough for a full cycle of their motion.
const HUD_SECS: f64 = 5.0;
/// Set speed between demos as well, so the corner number never counts from or to 0.
const CRUISE_KPH: f32 = 80.0;
/// The bump comes after a moment of slowing down, and the calm face is seen again behind it.
const BUMP_JOLT_AT: f64 = 0.7;
const BUMP_JOLT_TAIL: f64 = 0.6;
/// Set speeds of the two speed buttons, each change shown before the next: the ones roll every time
/// and the tens roll with them once.
const SPEED_UP: [f32; 4] = [88.0, 89.0, 90.0, 91.0];
const SPEED_DOWN: [f32; 4] = [91.0, 90.0, 89.0, 88.0];
const SPEED_CHANGES: [f64; 3] = [0.55, 1.15, 1.75];
/// The number flies to its corner and rests there.
const SPEED_TAIL: f64 = 0.9;
/// The face before engaging or disengaging, then after it.
const SWITCH_AT: f64 = 0.6;
const SWITCH_TAIL: f64 = 1.0;
const LIMIT_STEP_SECS: f64 = 1.8;
const EGPU_LOADING_SECS: f64 = 1.8;
/// A whole calm script (`variation`) and the way back.
const CALM_SCRIPT_SECS: f64 = 7.0;
/// Long enough for a few of the looks that take turns beside a car.
const BSD_LONG_SECS: f64 = 22.0;
const EGPU_FAIL_SECS: f64 = 5.0;
const PASS_MODE: PassMode = PassMode::Normal { pct: 30.0 };
/// Maximum allowed regular file size for `/tmp/mici_face_demo.json`.
pub const MAX_CMD_BYTES: usize = 2048;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DemoTransition {
    None,
    /// Offroad demo became active (or received a new expression): scroll to Road (face).
    Activate,
    /// Offroad demo stopped, timed out, or was blocked while offroad: return to Home.
    ReturnHome,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DemoAction {
    GreetMorning,
    GreetDay,
    GreetEvening,
    GreetNight,
    Arrive(DriveMood),
    TapWink,
    TapSmile,
    TapSurprise,
    TapTilt,
    TapBlink2,
    TapShy,
    PetHold,
    Tickle,
    Drive30m,
    Drive90m,
    Pdw(PdwDemo),
    EyeDriver,
    EyePassenger,
    EyeBothAlt,
    EyeBothShy,
    EyeBothBlink2,
    TunnelDayIn,
    TunnelDayOut,
    TunnelNightIn,
    TunnelNightOut,
    ParkSleepWake,
    CamSlow,
    BumpSlow,
    BumpJolt,
    SchoolSlow,
    CurveSlow,
    LimitChange,
    SpeedUp,
    SpeedDown,
    Engage,
    Disengage,
    DriveCalm,
    FedUp,
    /// One calm script on a plain drive: a bored look or the open-eyed smile.
    Calm(Variation),
    LaneLeft,
    LaneRight,
    PassLook,
    BsdLeft,
    BsdRight,
    BsdLong,
    LeadClose,
    HandsWarn,
    EyesWarn,
    ReverseR,
    DriveYawn,
    DriveCheer,
    WifiOn,
    WifiSearch,
    EgpuOn,
    EgpuOff,
    Show(Scene),
    Sequence(Sequence),
}

// Counters are per button, so switching demos never skips an expression.
// The Ready preview shares the greeting buttons’ post-action hold.
const VARIED: [DemoAction; 12] = [
    DemoAction::DriveCalm,
    DemoAction::Show(Scene::Lead),
    DemoAction::Sequence(Sequence::Stop),
    DemoAction::Sequence(Sequence::Hold),
    DemoAction::Sequence(Sequence::Doze),
    DemoAction::Sequence(Sequence::Go),
    DemoAction::GreetMorning,
    DemoAction::GreetDay,
    DemoAction::GreetEvening,
    DemoAction::GreetNight,
    DemoAction::EyeDriver,
    DemoAction::EyePassenger,
];

impl DemoAction {
    pub fn parse(id: &str) -> Option<Self> {
        match id {
            "greet_morning" => Some(Self::GreetMorning),
            "greet_day" => Some(Self::GreetDay),
            "greet_evening" => Some(Self::GreetEvening),
            "greet_night" => Some(Self::GreetNight),
            "arrive_calm" => Some(Self::Arrive(DriveMood::Calm)),
            "arrive_normal" => Some(Self::Arrive(DriveMood::Normal)),
            "arrive_live" => Some(Self::Arrive(DriveMood::Live)),
            "arrive_rough" => Some(Self::Arrive(DriveMood::Rough)),
            "tap_wink" => Some(Self::TapWink),
            "tap_smile" => Some(Self::TapSmile),
            "tap_surprise" => Some(Self::TapSurprise),
            "tap_tilt" => Some(Self::TapTilt),
            "tap_blink2" => Some(Self::TapBlink2),
            "tap_shy" => Some(Self::TapShy),
            "pet_hold" => Some(Self::PetHold),
            "tickle" => Some(Self::Tickle),
            "drive_30m" => Some(Self::Drive30m),
            "drive_90m" => Some(Self::Drive90m),
            "pdw_1" => Some(Self::Pdw(PdwDemo::Level(1))),
            "pdw_2" => Some(Self::Pdw(PdwDemo::Level(2))),
            "pdw_3" => Some(Self::Pdw(PdwDemo::Level(3))),
            "pdw_relief" => Some(Self::Pdw(PdwDemo::Relief)),
            "pdw_around" => Some(Self::Pdw(PdwDemo::Around)),
            "pdw_boxed" => Some(Self::Pdw(PdwDemo::Boxed)),
            "pdw_park" => Some(Self::Pdw(PdwDemo::Park)),
            "eye_driver" => Some(Self::EyeDriver),
            "eye_passenger" => Some(Self::EyePassenger),
            "eye_both_alt" => Some(Self::EyeBothAlt),
            "eye_both_shy" => Some(Self::EyeBothShy),
            "eye_both_blink2" => Some(Self::EyeBothBlink2),
            "tunnel_day_in" => Some(Self::TunnelDayIn),
            "tunnel_day_out" => Some(Self::TunnelDayOut),
            "tunnel_night_in" => Some(Self::TunnelNightIn),
            "tunnel_night_out" => Some(Self::TunnelNightOut),
            "park_sleep_wake" => Some(Self::ParkSleepWake),
            "cam_slow" => Some(Self::CamSlow),
            "bump_slow" => Some(Self::BumpSlow),
            "bump_jolt" => Some(Self::BumpJolt),
            "school_slow" => Some(Self::SchoolSlow),
            "curve_slow" => Some(Self::CurveSlow),
            "limit_change" => Some(Self::LimitChange),
            "speed_up" => Some(Self::SpeedUp),
            "speed_down" => Some(Self::SpeedDown),
            "engage" => Some(Self::Engage),
            "disengage" => Some(Self::Disengage),
            "fed_up" => Some(Self::FedUp),
            "bored_sour" => Some(Self::Calm(Variation::Sour)),
            "bored_nod" => Some(Self::Calm(Variation::Nod)),
            "bored_blank" => Some(Self::Calm(Variation::Blank)),
            "soft_smile" => Some(Self::Calm(Variation::Content)),
            "drive_calm" => Some(Self::DriveCalm),
            "lane_left" => Some(Self::LaneLeft),
            "lane_right" => Some(Self::LaneRight),
            "pass_look" => Some(Self::PassLook),
            "bsd_left" => Some(Self::BsdLeft),
            "bsd_right" => Some(Self::BsdRight),
            "bsd_long" => Some(Self::BsdLong),
            "lead_close" => Some(Self::LeadClose),
            "hands_warn" => Some(Self::HandsWarn),
            "eyes_warn" => Some(Self::EyesWarn),
            "reverse_r" => Some(Self::ReverseR),
            "drive_yawn" => Some(Self::DriveYawn),
            "drive_cheer" => Some(Self::DriveCheer),
            "wifi_on" => Some(Self::WifiOn),
            "wifi_search" => Some(Self::WifiSearch),
            "egpu_on" => Some(Self::EgpuOn),
            "egpu_off" => Some(Self::EgpuOff),
            "drive_stop" => Some(Self::Sequence(Sequence::Stop)),
            "stop_engage" => Some(Self::Sequence(Sequence::EngageStopped)),
            "stop_doze" => Some(Self::Sequence(Sequence::Doze)),
            "touch_wake" => Some(Self::Sequence(Sequence::TouchWake)),
            "doze_go" => Some(Self::Sequence(Sequence::DozeGo)),
            "go" => Some(Self::Sequence(Sequence::Go)),
            "traffic_light" => Some(Self::Sequence(Sequence::TrafficLight)),
            "hold" => Some(Self::Sequence(Sequence::Hold)),
            "hold_refuse" => Some(Self::Show(Scene::HoldRefuse)),
            "resume" => Some(Self::Show(Scene::Resume)),
            "dm_gauge_drop" => Some(Self::Sequence(Sequence::GaugeDrop)),
            "dm_search" => Some(Self::Show(Scene::DmSearch)),
            "dm_found" => Some(Self::Show(Scene::DmFound)),
            "dm_look" => Some(Self::Show(Scene::DmLook)),
            "dm_lost" => Some(Self::Show(Scene::DmLost)),
            "phone" => Some(Self::Show(Scene::Phone)),
            "unresp" => Some(Self::Show(Scene::Unresp)),
            "lockout" => Some(Self::Show(Scene::Lockout)),
            "takeover" => Some(Self::Show(Scene::Takeover)),
            "fault" => Some(Self::Show(Scene::Fault)),
            "aeb" => Some(Self::Show(Scene::Aeb)),
            "fcw" => Some(Self::Show(Scene::Fcw)),
            "impact" => Some(Self::Show(Scene::Impact)),
            "steer_sat" => Some(Self::Show(Scene::SteerSat)),
            "ldw" => Some(Self::Show(Scene::Ldw)),
            "calib_fail" => Some(Self::Show(Scene::CalibFail)),
            "device" => Some(Self::Show(Scene::Device)),
            "lead" => Some(Self::Show(Scene::Lead)),
            "stat_lead" => Some(Self::Show(Scene::StatLead)),
            "cutin" => Some(Self::Show(Scene::Cutin)),
            "lane_blocked" => Some(Self::Show(Scene::LaneBlocked)),
            "blink_only" => Some(Self::Show(Scene::BlinkOnly)),
            "blink_turn" => Some(Self::Show(Scene::BlinkTurn)),
            "atc" => Some(Self::Show(Scene::Atc)),
            "setspeed_return" => Some(Self::Sequence(Sequence::SetSpeedReturn)),
            "hard_accel" => Some(Self::Show(Scene::HardAccel)),
            "hard_brake" => Some(Self::Sequence(Sequence::HardBrake)),
            "gas_override" => Some(Self::Show(Scene::GasOverride)),
            "steer_override" => Some(Self::Show(Scene::SteerOverride)),
            "personality" => Some(Self::Show(Scene::Personality)),
            "bookmark" => Some(Self::Show(Scene::Bookmark)),
            "no_engage" => Some(Self::Show(Scene::NoEngage)),
            "gear_p" => Some(Self::Show(Scene::GearP)),
            "gear_d" => Some(Self::Show(Scene::GearD)),
            "hazard" => Some(Self::Show(Scene::Hazard)),
            "p_egpu" => Some(Self::Show(Scene::PEgpu)),
            "boot" => Some(Self::Show(Scene::Boot)),
            "sleep" => Some(Self::Show(Scene::Sleep)),
            "wake" => Some(Self::Show(Scene::Wake)),
            "update" => Some(Self::Show(Scene::Update)),
            "reboot_req" => Some(Self::Show(Scene::RebootReq)),
            "calib" => Some(Self::Show(Scene::Calib)),
            "recalib" => Some(Self::Show(Scene::Recalib)),
            "egpu_loading" => Some(Self::Show(Scene::EgpuLoading)),
            "egpu_fail" => Some(Self::Show(Scene::EgpuFail)),
            _ => None,
        }
    }

    /// No automatic steering while parked or in a standalone system scene.
    const fn parked(self) -> bool {
        if let Self::Show(scene) = self {
            return !scene.engaged_scene();
        }
        matches!(
            self,
            Self::GreetMorning
                | Self::GreetDay
                | Self::GreetEvening
                | Self::GreetNight
                | Self::Arrive(_)
                | Self::Pdw(_)
                | Self::ParkSleepWake
                | Self::ReverseR
        )
    }

    /// The face is not steering yet when the demo begins.
    const fn starts_off(self) -> bool {
        self.parked() || matches!(self, Self::Engage | Self::Sequence(Sequence::EngageStopped))
    }

    /// The face no longer steers when the demo is over.
    const fn ends_off(self) -> bool {
        self.parked() || matches!(self, Self::Disengage)
    }

    const fn tunnel(self) -> bool {
        matches!(
            self,
            Self::TunnelDayIn | Self::TunnelDayOut | Self::TunnelNightIn | Self::TunnelNightOut
        )
    }

    const fn starts_at_kph(self) -> f32 {
        match self {
            Self::SpeedUp => SPEED_UP[0],
            Self::SpeedDown => SPEED_DOWN[0],
            _ => CRUISE_KPH,
        }
    }

    pub fn duration(self, gaze_variant: SeatGazeVariant) -> f64 {
        match self {
            Self::GreetMorning => GreetingKind::Morning.duration(),
            Self::GreetDay => GreetingKind::Noon.duration(),
            Self::GreetEvening => GreetingKind::Evening.duration(),
            Self::GreetNight => GreetingKind::Night.duration(),
            Self::Arrive(_) => GreetingKind::Arrival.duration(),
            Self::TapWink => TapReactKind::Wink.duration(),
            Self::TapSmile => TapReactKind::Smile.duration(),
            Self::TapSurprise => TapReactKind::Wow.duration(),
            Self::TapTilt => TapReactKind::Tilt.duration(),
            Self::TapBlink2 => TapReactKind::Blink.duration(),
            Self::TapShy => TapReactKind::Shy.duration(),
            Self::PetHold => PET_HOLD_DEMO_SECS + PET_RELEASE_TAIL_SECS,
            Self::Tickle => TICKLE_SECS,
            Self::Drive30m => DriveBreakKind::Yawn.duration(),
            Self::Drive90m => DriveBreakKind::Cheer.duration(),
            Self::Pdw(demo) => demo.duration(),
            Self::EyeDriver | Self::EyePassenger => gaze_variant.duration(),
            Self::EyeBothAlt => GazeReactKind::BothAlternate.duration(),
            Self::EyeBothShy => GazeReactKind::BothShy.duration(),
            Self::EyeBothBlink2 => GazeReactKind::BothBlink.duration(),
            Self::TunnelDayIn | Self::TunnelNightIn => TUNNEL_IN_SECS,
            Self::TunnelDayOut => TUNNEL_INSIDE_SECS + TUNNEL_DAY_SECS,
            Self::TunnelNightOut => TUNNEL_INSIDE_SECS + TUNNEL_NIGHT_OUT_SECS,
            Self::ParkSleepWake => PARK_SLEEP_PHASE_SECS + PARK_WAKE_SECS,
            Self::DriveYawn => DriveBreakKind::Yawn.duration(),
            Self::DriveCheer => DriveBreakKind::Cheer.duration(),
            Self::BumpJolt => BUMP_JOLT_AT + f64::from(JOLT_SECS) + BUMP_JOLT_TAIL,
            Self::SpeedUp | Self::SpeedDown => shot_timing(Scene::Speedup).1 + SPEED_TAIL,
            Self::Engage => SWITCH_AT + shot_timing(Scene::Engage).1 + SWITCH_TAIL,
            Self::Disengage => SWITCH_AT + shot_timing(Scene::Disengage).1 + SWITCH_TAIL,
            Self::LimitChange => 3.0 * LIMIT_STEP_SECS,
            Self::PassLook => 2.0 * pass_duration(PASS_MODE),
            Self::EgpuOn => EGPU_LOADING_SECS + 3.0,
            Self::EgpuOff => EGPU_FAIL_SECS,
            Self::Sequence(Sequence::Doze) => 16.0,
            Self::Calm(_) => CALM_SCRIPT_SECS,
            Self::BsdLong => BSD_LONG_SECS,
            Self::DriveCalm
            | Self::Show(Scene::Lead)
            | Self::Sequence(Sequence::Stop | Sequence::Hold) => 8.0,
            Self::Sequence(Sequence::GaugeDrop) | Self::Show(Scene::EgpuFail) => 5.8,
            Self::Show(Scene::Boot) => BOOT_SECS + shot_timing(Scene::Wake).1,
            Self::Show(scene @ (Scene::Aeb | Scene::Fcw)) => {
                // Play the alarm AND its release, not just the relief shot.
                let (alarm, release) = shot_timing(scene);
                alarm + release
            }
            Self::Show(
                scene @ (Scene::GearP
                | Scene::GearD
                | Scene::Wake
                | Scene::HoldRefuse
                | Scene::NoEngage
                | Scene::DmFound
                | Scene::LaneBlocked
                | Scene::Cutin
                | Scene::Ldw
                | Scene::Personality
                | Scene::Bookmark
                | Scene::Impact),
            ) => shot_timing(scene).1,
            Self::Show(_) | Self::Sequence(_) => HUD_SECS,
            Self::CamSlow
            | Self::BumpSlow
            | Self::SchoolSlow
            | Self::CurveSlow
            | Self::LaneLeft
            | Self::LaneRight
            | Self::FedUp
            | Self::BsdLeft
            | Self::BsdRight
            | Self::LeadClose
            | Self::HandsWarn
            | Self::EyesWarn
            | Self::ReverseR
            | Self::WifiOn
            | Self::WifiSearch => HUD_SECS,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ParsedCommand {
    Stop,
    Action(DemoAction),
}

struct ActiveDemo {
    action: DemoAction,
    start: f64,
    gaze_variant: SeatGazeVariant,
    variation: Variation,
    // Only multi-step drives need history. Never feed synthetic events to the live director.
    drive: Option<Box<DemoDrive>>,
}

const BOOT_SECS: f64 = 4.4;

/// The parking ultrasonics, zone by zone (`ultra::ZONE_DIR` has the order).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PdwDemo {
    /// A car straight behind, held at one step, with the hazard lights at the last one.
    Level(u8),
    /// Backing up to it and driving away again.
    Relief,
    /// The closest step on every side in turn, clockwise from the front.
    Around,
    /// Both sides at once, then everything.
    Boxed,
    /// 1 → 2 → 3 → 2 → 3 behind, clear, then P.
    Park,
}

impl PdwDemo {
    fn zones(self, elapsed: f64) -> (Levels, u8) {
        const REAR: &[usize] = &[4];
        const TOUR: [usize; 10] = [1, 2, 7, 9, 5, 4, 3, 8, 6, 0];
        let step = |secs: f64, levels: &[u8]| {
            levels.get((elapsed / secs) as usize).copied().unwrap_or(0)
        };
        let (at, level): (&[usize], u8) = match self {
            Self::Level(level) => (REAR, level),
            Self::Relief => (REAR, step(0.6, &[1, 2, 3, 2, 1])),
            Self::Around => {
                let i = ((elapsed / PDW_SIDE_SECS) as usize).min(TOUR.len() - 1);
                (&TOUR[i..=i], 3)
            }
            Self::Boxed if elapsed < 3.0 => (&[6, 7, 8, 9], step(0.75, &[1, 2, 3, 3])),
            Self::Boxed => (&TOUR, 3),
            Self::Park => (REAR, step(0.6, &[1, 2, 3, 2, 3])),
        };
        let mut zones = Levels::default();
        for i in at {
            zones[*i] = level;
        }
        (zones, level)
    }

    /// When P goes in.
    const fn park_at(self) -> f64 {
        match self {
            Self::Park => 3.4,
            _ => f64::INFINITY,
        }
    }

    const fn hazard(self) -> bool {
        matches!(self, Self::Level(3))
    }

    fn duration(self) -> f64 {
        match self {
            Self::Level(_) => PDW_HOLD_SECS,
            Self::Relief => 4.0,
            Self::Around => 10.0 * PDW_SIDE_SECS,
            Self::Boxed => 6.0,
            Self::Park => self.park_at() + shot_timing(Scene::GearP).1,
        }
    }
}

/// These buttons need real edges, timers and overlays, not just the named scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sequence {
    Stop,
    EngageStopped,
    Doze,
    TouchWake,
    DozeGo,
    Go,
    TrafficLight,
    Hold,
    GaugeDrop,
    SetSpeedReturn,
    HardBrake,
}

struct DemoDrive {
    director: Director,
    tapped: bool,
}

impl Sequence {
    fn signals(self, elapsed: f64) -> Signals {
        let enabled = self != Self::EngageStopped || elapsed >= SWITCH_AT;
        let stopped = match self {
            Self::Stop => elapsed >= SWITCH_AT,
            Self::Go | Self::DozeGo => elapsed < 2.0,
            Self::GaugeDrop | Self::SetSpeedReturn | Self::HardBrake => false,
            _ => true,
        };
        let mut s = Signals {
            started: true,
            car_seen: true,
            car_fresh: true,
            gear: Gear::Drive,
            standstill: stopped,
            enabled,
            engageable: true,
            lat_active: enabled,
            long_active: enabled,
            set_kph: CRUISE_KPH,
            v_cruise: CRUISE_KPH,
            v_ego: if stopped { 0.0 } else { CRUISE_KPH / 3.6 },
            ..Signals::NEUTRAL
        };
        match self {
            Self::Stop if !stopped => s.v_ego = 1.0,
            Self::Go | Self::DozeGo if !stopped => {
                s.v_ego = 0.2 + (elapsed - 2.0) as f32 * 1.5;
            }
            Self::TrafficLight => s.traffic = if elapsed < 2.5 { 1 } else { 2 },
            Self::Hold => s.brake_hold = true,
            Self::SetSpeedReturn if elapsed < 2.5 => {
                s.source = Source::Hda;
                s.camera_limit = 60;
                s.desired_speed = 60.0;
            }
            Self::HardBrake => {
                // Brake hard behind a car, then hold the lower speed: the director breathes out.
                const DECEL: f32 = 6.0;
                let braked = (elapsed as f32 - 0.3).clamp(0.0, 1.7);
                s.lead = true;
                s.lead_d = 32.0 - 4.0 * braked;
                s.v_ego -= DECEL * braked;
                if braked > 0.0 && braked < 1.7 {
                    s.a_ego = -DECEL;
                }
            }
            Self::GaugeDrop => {
                // Declining attention, amber, red, then full recovery. Let the director
                // choose the expression and the real vision gauge handle both directions.
                let t = elapsed.max(0.0) as f32;
                s.awareness = if t < 3.6 {
                    (100.0 - t * 25.0).max(25.0)
                } else {
                    (25.0 + (t - 3.6) * 45.0).min(100.0)
                };
                s.dm_level = if s.awareness <= 38.0 {
                    2
                } else if s.awareness <= 61.0 {
                    1
                } else {
                    0
                };
            }
            _ => {}
        }
        s
    }

    fn prepare(self) -> Box<DemoDrive> {
        let mut drive = Box::new(DemoDrive {
            director: Director::new(),
            tapped: false,
        });
        // Skip the uneventful wait, keeping samples close enough for the continuity checks.
        // Doze starts after 20 s. For either wake-up, start already asleep (with Zzz).
        let lead_in = match self {
            Self::Doze => f64::from(REST_AFTER) - 0.5,
            Self::TouchWake | Self::DozeGo => f64::from(REST_AFTER) + 15.0,
            _ => 6.0,
        };
        let mut t = -lead_in;
        while t <= 0.0 {
            drive.director.step(t, self.signals(t));
            t += 0.5;
        }
        drive
    }

    fn play(self, drive: &mut DemoDrive, elapsed: f64) -> Output {
        if self == Self::TouchWake && !drive.tapped && elapsed >= 2.0 {
            drive.director.on_tap(elapsed);
            drive.tapped = true;
        }
        drive.director.step(elapsed, self.signals(elapsed))
    }
}

fn current_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

/// `Scene::Limit` time past its number and arrow: the sign alone.
const LIMIT_SIGN_ONLY: f32 = 4.0;

/// `Scene::Bump` time past its number: the icon and the eyes.
const BUMP_EYES_ONLY: f32 = 3.0;

/// An engaged car holding `kph`, with the set speed in the corner.
fn cruise_at(signals: &mut Signals, overlays: &mut Overlays, kph: f32) {
    signals.long_active = true;
    signals.car_fresh = true;
    signals.v_cruise = kph;
    signals.set_kph = kph;
    signals.v_ego = kph / 3.6;
    overlays.corner = Corner::Speed { slowing: false };
}

/// Render single situations with the same inputs consumed by targets and the HUD.
fn preview(scene: Scene, t: &mut f32, s: &mut Signals, ov: &mut Overlays) -> Scene {
    if scene.engaged_scene() {
        cruise_at(s, ov, CRUISE_KPH);
    }
    match scene {
        Scene::Boot if *t >= BOOT_SECS as f32 => {
            *t -= BOOT_SECS as f32;
            return Scene::Wake;
        }
        Scene::Boot | Scene::Sleep => s.started = false,
        Scene::GearP => {
            s.gear = Gear::Park;
            s.standstill = true;
            ov.park_mood = ParkMood::Happy;
        }
        Scene::GearD | Scene::DmFound | Scene::HoldRefuse => *t += shot_timing(scene).0 as f32,
        Scene::Hazard => {
            s.left_blinker = true;
            s.right_blinker = true;
        }
        Scene::EgpuLoading | Scene::PEgpu | Scene::EgpuFail => {
            s.egpu_present = true;
            if scene == Scene::PEgpu {
                s.gear = Gear::Park;
            }
            // Unlike egpu_off, show loading actually turning into a failure.
            const FAIL_AT: f32 = 1.2;
            if scene == Scene::EgpuFail && *t >= FAIL_AT {
                s.egpu_failed = true;
                *t -= FAIL_AT;
            } else {
                s.egpu_loading = true;
                s.egpu_progress = Some((*t * 20.0) as u8);
                if scene == Scene::EgpuFail {
                    return Scene::EgpuLoading;
                }
            }
        }
        Scene::Calib | Scene::Recalib => s.cal_perc = (*t * 22.0).min(100.0),
        Scene::Atc => {
            s.atc_active = true;
            s.source = Source::Atc;
            s.desired_speed = 30.0;
            s.turn_dir = -1;
            s.turn_dist = (120.0 - *t * 18.0) as i32;
            ov.corner = Corner::Speed { slowing: true };
        }
        Scene::Lead | Scene::Cutin | Scene::StatLead => {
            s.lead = true;
            s.lead_d = 16.0;
            ov.focus = scene == Scene::Lead;
        }
        Scene::LaneBlocked | Scene::BlinkOnly => s.left_blinker = true,
        Scene::BlinkTurn => {
            s.right_blinker = true;
            s.steering_deg = -100.0;
        }
        Scene::GasOverride => {
            s.long_active = false;
            ov.corner = Corner::Dash;
        }
        Scene::SteerOverride => {
            s.lat_active = false;
            ov.eye_on = false;
            s.steering_deg = 110.0 * (*t * 1.5).sin();
        }
        Scene::SteerSat => {
            ov.corner = Corner::None;
            s.steering_deg = 95.0;
        }
        Scene::Personality => s.personality = 2,
        Scene::NoEngage => s.no_entry_reason = NO_ENTRY_GENERIC,
        Scene::DmLook => {
            s.dm_pose = true;
            s.pose_yaw = 0.4 * (*t * 1.5).sin();
            s.pose_pitch = -0.18;
        }
        Scene::DmSearch | Scene::DmLost => s.face_detected = false,
        Scene::Phone | Scene::Unresp => {
            s.dm_phone = scene == Scene::Phone;
            s.face_detected = s.dm_phone;
            s.dm_level = if *t < 2.0 { 1 } else { 2 };
            if !s.dm_phone {
                ov.corner = Corner::None;
            }
        }
        Scene::Lockout => {
            s.lockout = true;
            s.lockout_recovery = 60.0;
        }
        _ => {}
    }
    scene
}

pub struct FaceDemo {
    path: PathBuf,
    last_poll: f64,
    last_meta: Option<(Option<SystemTime>, u64)>,
    last_seen: Option<(u64, u64)>,
    active: bool,
    current: Option<ActiveDemo>,
    idle_since: Option<f64>,
    presses: [u8; VARIED.len()],
    read_buf: [u8; MAX_CMD_BYTES],
}

impl Default for FaceDemo {
    fn default() -> Self {
        Self::new()
    }
}

impl FaceDemo {
    pub fn new() -> Self {
        Self::with_path(PathBuf::from(DEFAULT_STATE_PATH))
    }

    pub fn with_path(path: PathBuf) -> Self {
        Self {
            path,
            last_poll: f64::NEG_INFINITY,
            last_meta: None,
            last_seen: None,
            active: false,
            current: None,
            idle_since: None,
            presses: [0; VARIED.len()],
            read_buf: [0; MAX_CMD_BYTES],
        }
    }

    fn next_variation(&mut self, action: DemoAction) -> (Variation, SeatGazeVariant) {
        if let DemoAction::Calm(pick) = action {
            return (pick, SeatGazeVariant::Smile);
        }
        let Some(index) = VARIED.iter().position(|a| *a == action) else {
            return (Variation::Current, SeatGazeVariant::Smile);
        };
        let count = usize::from(self.presses[index]);
        self.presses[index] = self.presses[index].wrapping_add(1);
        // Each visit to Current advances the original four seat-specific reactions.
        let gaze =
            SeatGazeVariant::ALL[(count / Variation::ALL.len()) % SeatGazeVariant::ALL.len()];
        (Variation::ALL[count % Variation::ALL.len()], gaze)
    }

    pub(super) fn variation(&self, now: f64, out: &Output) -> (Variation, f32) {
        let Some(cur) = &self.current else {
            return (Variation::Current, 0.0);
        };
        let elapsed = (now - cur.start).max(0.0);
        let duration = cur.action.duration(cur.gaze_variant);
        if elapsed >= duration {
            return if matches!(
                cur.action,
                DemoAction::GreetMorning
                    | DemoAction::GreetDay
                    | DemoAction::GreetEvening
                    | DemoAction::GreetNight
            ) {
                (cur.variation, (elapsed - duration) as f32)
            } else {
                (Variation::Current, 0.0)
            };
        }
        let age = match (cur.action, out.scene) {
            (DemoAction::DriveCalm | DemoAction::Calm(_), _)
            | (DemoAction::Show(Scene::Lead), _)
            | (DemoAction::Sequence(Sequence::Hold), _) => elapsed as f32,
            (DemoAction::Sequence(Sequence::Stop), Scene::Stop) => out.t,
            (_, Scene::Go | Scene::GazeMatch | Scene::Greeting) => out.t,
            (DemoAction::Sequence(Sequence::Doze), _) => elapsed as f32,
            _ => return (Variation::Current, 0.0),
        };
        (cur.variation, age)
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn stop(&mut self) {
        self.active = false;
        self.current = None;
        self.idle_since = None;
    }

    /// Polls `/tmp/mici_face_demo.json` when offroad (`!blocked`), or immediately tears down
    /// demo mode and removes any present file every poll cycle when blocked (`started || IsOnroad`).
    pub fn sync(&mut self, now: f64, started: bool, blocked: bool) -> DemoTransition {
        self.sync_at(now, current_unix_ms(), started, blocked)
    }

    pub(crate) fn sync_at(
        &mut self,
        now: f64,
        now_unix_ms: u64,
        started: bool,
        blocked: bool,
    ) -> DemoTransition {
        let poll_due =
            !now.is_finite() || now - self.last_poll >= POLL_INTERVAL_SECS || now < self.last_poll;

        if started || blocked {
            let was_active = self.active;
            self.active = false;
            self.current = None;
            self.idle_since = None;
            if was_active || poll_due {
                if now.is_finite() {
                    self.last_poll = now;
                }
                if fs::symlink_metadata(&self.path).is_ok() {
                    let _ = fs::remove_file(&self.path);
                }
                self.last_meta = None;
            }
            return if was_active && !started {
                DemoTransition::ReturnHome
            } else {
                DemoTransition::None
            };
        }

        if !now.is_finite() {
            return DemoTransition::None;
        }

        let mut transition = DemoTransition::None;

        if poll_due {
            self.last_poll = now;
            if let Ok(meta) = fs::symlink_metadata(&self.path) {
                if !meta.file_type().is_file() || meta.len() > MAX_CMD_BYTES as u64 {
                    self.last_meta = None;
                } else {
                    let key = (meta.modified().ok(), meta.len());
                    if self.last_meta != Some(key) {
                        self.last_meta = Some(key);
                        if let Some((cmd, seq, ts)) = self.read_command() {
                            if self.last_seen != Some((seq, ts)) {
                                self.last_seen = Some((seq, ts));
                                let stale =
                                    ts == 0 || now_unix_ms.saturating_sub(ts) >= MAX_CMD_AGE_MS;
                                if !stale {
                                    match cmd {
                                        ParsedCommand::Stop => {
                                            let was_active = self.active;
                                            self.stop();
                                            if was_active {
                                                return DemoTransition::ReturnHome;
                                            }
                                            return DemoTransition::None;
                                        }
                                        ParsedCommand::Action(action) => {
                                            let (variation, gaze_variant) =
                                                self.next_variation(action);
                                            self.active = true;
                                            self.current = Some(ActiveDemo {
                                                action,
                                                start: now,
                                                gaze_variant,
                                                variation,
                                                drive: match action {
                                                    DemoAction::Sequence(seq) => {
                                                        Some(seq.prepare())
                                                    }
                                                    _ => None,
                                                },
                                            });
                                            self.idle_since = None;
                                            transition = DemoTransition::Activate;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                self.last_meta = None;
            }
        }

        if self.active && transition == DemoTransition::None {
            if let Some(cur) = &self.current {
                let elapsed = (now - cur.start).max(0.0);
                let dur = cur.action.duration(cur.gaze_variant);
                if elapsed >= dur {
                    let idle_start = *self.idle_since.get_or_insert(now);
                    if now - idle_start >= IDLE_RETURN_SECS {
                        self.stop();
                        return DemoTransition::ReturnHome;
                    }
                }
            } else {
                self.stop();
                return DemoTransition::ReturnHome;
            }
        }

        transition
    }

    /// The quiet face before the first expression.
    pub fn calm(&self) -> Output {
        Output {
            scene: Scene::Ready,
            t: 0.0,
            overlays: Overlays {
                eye_on: self
                    .current
                    .as_ref()
                    .is_none_or(|cur| !cur.action.starts_off()),
                ..Overlays::default()
            },
            speed_dir: 0,
            variety: 0,
            pass: None,
            signals: Signals {
                started: true,
                v_cruise: self
                    .current
                    .as_ref()
                    .map_or(CRUISE_KPH, |cur| cur.action.starts_at_kph()),
                ..Signals::default()
            },
        }
    }

    /// Produces a director `Output` for the current offroad demo frame so it renders through
    /// the real `targets::targets` → `Rig` → `Painter` → supersample/bloom pipeline.
    pub fn step(&mut self, now: f64) -> Output {
        let mut signals = Signals {
            started: true,
            enabled: true,
            lat_active: true,
            gear: Gear::Drive,
            v_cruise: CRUISE_KPH,
            ..Signals::default()
        };
        let mut overlays = Overlays {
            eye_on: true,
            ..Overlays::default()
        };

        let Some(cur) = &mut self.current else {
            return self.calm();
        };

        let elapsed = if now.is_finite() {
            (now - cur.start).max(0.0)
        } else {
            0.0
        };
        let dur = cur.action.duration(cur.gaze_variant);
        if elapsed >= dur {
            // Calm idle face during the 10-second post-action hold before returning home.
            let idle_t = (elapsed - dur) as f32;
            overlays.eye_on = !cur.action.ends_off();
            signals.enabled = overlays.eye_on;
            signals.lat_active = overlays.eye_on;
            if cur.action.tunnel() && idle_t < FADE_OUT_SECS {
                // The lamps keep moving while they fade out behind an entry.
                signals.car_fresh = true;
                signals.v_ego = CRUISE_KPH / 3.6;
            }
            return Output {
                scene: if overlays.eye_on {
                    Scene::Cruise
                } else {
                    Scene::Ready
                },
                t: idle_t,
                overlays,
                speed_dir: 0,
                variety: 0,
                pass: None,
                signals,
            };
        }

        // The scene clock; scenes played in several parts restart it.
        let mut t = elapsed as f32;
        let mut pass = None;
        let mut speed_dir = 0;
        if cur.action.parked() {
            overlays.eye_on = false;
            signals.enabled = false;
            signals.lat_active = false;
        }
        // Slowing from `from` to `to` km/h for `source`, exactly as the planner reports it.
        let slow = |signals: &mut Signals, overlays: &mut Overlays, source, from: f32, to: f32| {
            cruise_at(signals, overlays, from);
            signals.source = source;
            signals.desired_speed = to;
            overlays.corner = Corner::Speed { slowing: true };
        };
        let scene = match cur.action {
            DemoAction::Sequence(seq) => {
                let Some(drive) = cur.drive.as_deref_mut() else {
                    return self.calm();
                };
                return seq.play(drive, elapsed);
            }
            DemoAction::Show(scene) => preview(scene, &mut t, &mut signals, &mut overlays),
            DemoAction::GreetMorning => {
                overlays.greeting = GreetingKind::Morning;
                Scene::Greeting
            }
            DemoAction::GreetDay => {
                overlays.greeting = GreetingKind::Noon;
                Scene::Greeting
            }
            DemoAction::GreetEvening => {
                overlays.greeting = GreetingKind::Evening;
                Scene::Greeting
            }
            DemoAction::GreetNight => {
                overlays.greeting = GreetingKind::Night;
                Scene::Greeting
            }
            DemoAction::Arrive(mood) => {
                signals.gear = Gear::Park;
                signals.standstill = true;
                overlays.greeting = GreetingKind::Arrival;
                overlays.arrival_mood = mood;
                Scene::Greeting
            }
            DemoAction::TapWink => {
                overlays.tap_react = TapReactKind::Wink;
                Scene::TapReact
            }
            DemoAction::TapSmile => {
                overlays.tap_react = TapReactKind::Smile;
                Scene::TapReact
            }
            DemoAction::TapSurprise => {
                overlays.tap_react = TapReactKind::Wow;
                Scene::TapReact
            }
            DemoAction::TapTilt => {
                overlays.tap_react = TapReactKind::Tilt;
                Scene::TapReact
            }
            DemoAction::TapBlink2 => {
                overlays.tap_react = TapReactKind::Blink;
                Scene::TapReact
            }
            DemoAction::TapShy => {
                overlays.tap_react = TapReactKind::Shy;
                Scene::TapReact
            }
            DemoAction::PetHold => {
                overlays.pet_active = elapsed < PET_HOLD_DEMO_SECS;
                Scene::Pet
            }
            DemoAction::Tickle => Scene::Tickle,
            DemoAction::Drive30m => {
                overlays.drive_break = DriveBreakKind::Yawn;
                overlays.drive_break_mins = 30;
                Scene::DriveBreak
            }
            DemoAction::Drive90m => {
                overlays.drive_break = DriveBreakKind::Cheer;
                overlays.drive_break_mins = 90;
                Scene::DriveBreak
            }
            DemoAction::Pdw(demo) => {
                let (zones, level) = demo.zones(elapsed);
                overlays.park_zones = zones;
                overlays.park_prox_level = level;
                signals.standstill = true;
                if elapsed >= demo.park_at() {
                    // straight from the last level into P
                    t = (elapsed - demo.park_at()) as f32;
                    signals.gear = Gear::Park;
                    overlays.park_mood = ParkMood::Happy;
                    Scene::GearP
                } else {
                    signals.gear = Gear::Reverse;
                    signals.left_blinker = demo.hazard();
                    signals.right_blinker = demo.hazard();
                    Scene::ParkProximity
                }
            }
            DemoAction::EyeDriver => {
                overlays.gaze_react = GazeReactKind::Driver(cur.gaze_variant);
                Scene::GazeMatch
            }
            DemoAction::EyePassenger => {
                overlays.gaze_react = GazeReactKind::Passenger(cur.gaze_variant);
                Scene::GazeMatch
            }
            DemoAction::EyeBothAlt => {
                overlays.gaze_react = GazeReactKind::BothAlternate;
                Scene::GazeMatch
            }
            DemoAction::EyeBothShy => {
                overlays.gaze_react = GazeReactKind::BothShy;
                Scene::GazeMatch
            }
            DemoAction::EyeBothBlink2 => {
                overlays.gaze_react = GazeReactKind::BothBlink;
                Scene::GazeMatch
            }
            DemoAction::TunnelDayIn | DemoAction::TunnelNightIn => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                overlays.in_tunnel = true;
                overlays.tunnel_day = cur.action == DemoAction::TunnelDayIn;
                let entry = if overlays.tunnel_day {
                    TUNNEL_DAY_SECS
                } else {
                    TUNNEL_NIGHT_IN_SECS
                };
                if elapsed < entry {
                    Scene::TunnelEntry
                } else {
                    t = (elapsed - entry) as f32;
                    Scene::Cruise
                }
            }
            DemoAction::TunnelDayOut | DemoAction::TunnelNightOut => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                overlays.in_tunnel = elapsed < TUNNEL_INSIDE_SECS;
                if overlays.in_tunnel {
                    Scene::Cruise
                } else {
                    overlays.tunnel_day = cur.action == DemoAction::TunnelDayOut;
                    t = (elapsed - TUNNEL_INSIDE_SECS) as f32;
                    Scene::TunnelExit
                }
            }
            DemoAction::ParkSleepWake => {
                signals.gear = Gear::Park;
                if elapsed < PARK_SLEEP_PHASE_SECS {
                    // Deep sleep phase (past 14.2 s Doze settle threshold) so Zzz floats before waking.
                    overlays.park_sleep_secs = Some(15.0 + t);
                    return Output {
                        scene: Scene::Ready,
                        t,
                        overlays,
                        speed_dir: 0,
                        variety: 0,
                        pass: None,
                        signals,
                    };
                }
                let wake_t = (elapsed - PARK_SLEEP_PHASE_SECS) as f32;
                return Output {
                    scene: Scene::ParkWake,
                    t: wake_t,
                    overlays,
                    speed_dir: 0,
                    variety: 0,
                    pass: None,
                    signals,
                };
            }
            DemoAction::DriveYawn | DemoAction::DriveCheer => {
                overlays.drive_break = if cur.action == DemoAction::DriveYawn {
                    DriveBreakKind::Yawn
                } else {
                    DriveBreakKind::Cheer
                };
                overlays.drive_break_mins = 60;
                Scene::DriveBreak
            }
            DemoAction::CamSlow => {
                slow(&mut signals, &mut overlays, Source::Hda, 100.0, 80.0);
                signals.camera_limit = 80;
                Scene::Cam
            }
            DemoAction::BumpSlow => {
                slow(&mut signals, &mut overlays, Source::Bump, 60.0, 30.0);
                Scene::Bump
            }
            DemoAction::BumpJolt => {
                slow(&mut signals, &mut overlays, Source::Bump, 60.0, 30.0);
                let age = (elapsed - BUMP_JOLT_AT) as f32;
                overlays.bump_jolt = (0.0..JOLT_SECS).contains(&age).then_some(age);
                // Past the number, so the eyes do the bouncing under the bump icon.
                t += BUMP_EYES_ONLY;
                Scene::Bump
            }
            DemoAction::SchoolSlow => {
                slow(&mut signals, &mut overlays, Source::School, 50.0, 30.0);
                Scene::School
            }
            DemoAction::CurveSlow => {
                slow(&mut signals, &mut overlays, Source::Vturn, 80.0, 60.0);
                signals.vturn_speed = -60;
                Scene::Curve
            }
            DemoAction::SpeedUp | DemoAction::SpeedDown => {
                let (speeds, dir) = if cur.action == DemoAction::SpeedUp {
                    (SPEED_UP, 1)
                } else {
                    (SPEED_DOWN, -1)
                };
                let change = SPEED_CHANGES.iter().filter(|&&at| elapsed >= at).count();
                cruise_at(&mut signals, &mut overlays, speeds[change]);
                speed_dir = dir;
                let (offset, secs) = shot_timing(Scene::Speedup);
                if elapsed < secs {
                    t += offset as f32;
                    Scene::Speedup
                } else {
                    t -= secs as f32;
                    Scene::Cruise
                }
            }
            DemoAction::Engage | DemoAction::Disengage => {
                let engaging = cur.action == DemoAction::Engage;
                let switch = if engaging {
                    Scene::Engage
                } else {
                    Scene::Disengage
                };
                let (offset, secs) = shot_timing(switch);
                let at = elapsed - SWITCH_AT;
                let engaged = engaging == (at >= 0.0);
                if engaged {
                    cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                }
                overlays.eye_on = engaged;
                signals.enabled = engaged;
                signals.lat_active = engaged;
                if (0.0..secs).contains(&at) {
                    t = (at + offset) as f32;
                    switch
                } else {
                    if at >= 0.0 {
                        t = (at - secs) as f32;
                    }
                    if engaged {
                        Scene::Cruise
                    } else {
                        Scene::Ready
                    }
                }
            }
            DemoAction::LimitChange => {
                let step = (elapsed / LIMIT_STEP_SECS) as usize;
                let limit = [60, 80, 50][step.min(2)];
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.road_limit = limit;
                if step < 2 {
                    // Only the sign changes while the new limit asks for no braking.
                    t += LIMIT_SIGN_ONLY;
                    signals.desired_speed = CRUISE_KPH;
                } else {
                    t = (elapsed - 2.0 * LIMIT_STEP_SECS) as f32;
                    signals.desired_speed = limit as f32;
                    overlays.corner = Corner::Speed { slowing: true };
                }
                Scene::Limit
            }
            DemoAction::DriveCalm | DemoAction::Calm(_) => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                Scene::Cruise
            }
            DemoAction::LaneLeft | DemoAction::LaneRight => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.left_blinker = cur.action == DemoAction::LaneLeft;
                signals.right_blinker = !signals.left_blinker;
                signals.lane_change = true;
                Scene::Lane
            }
            DemoAction::FedUp => {
                // The section's own droop, from just before it.
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.section_active = true;
                overlays.section_age = Some(section_fed_up_age() - 1.0 + t);
                Scene::Cruise
            }
            DemoAction::PassLook => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                // Left first, then right.
                let one = pass_duration(PASS_MODE);
                let dir = if elapsed < one { -1 } else { 1 };
                t = (elapsed % one) as f32;
                pass = Some(PassInfo {
                    dir,
                    mode: PASS_MODE,
                });
                Scene::PassLook
            }
            DemoAction::BsdLeft | DemoAction::BsdRight | DemoAction::BsdLong => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.left_blindspot = cur.action != DemoAction::BsdRight;
                signals.right_blindspot = !signals.left_blindspot;
                overlays.bsd_left = signals.left_blindspot;
                overlays.bsd_right = signals.right_blindspot;
                Scene::Bsd
            }
            DemoAction::LeadClose => {
                cruise_at(&mut signals, &mut overlays, 60.0);
                signals.lead = true;
                signals.lead_d = (28.0 - 8.0 * t).max(7.0);
                signals.lead_v = -6.0;
                Scene::LeadBrake
            }
            DemoAction::HandsWarn => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.dm_level = if t < 2.0 { 1 } else { 2 };
                Scene::Hands
            }
            DemoAction::EyesWarn => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.dm_vision = true;
                // The gauge fills, turns amber, then the eyes turn red with the caption.
                signals.awareness = (100.0 - 25.0 * t).max(0.0);
                signals.dm_level = match t {
                    t if t < 1.6 => 0,
                    t if t < 2.8 => 1,
                    _ => 2,
                };
                Scene::Distracted
            }
            DemoAction::ReverseR => {
                signals.gear = Gear::Reverse;
                signals.left_blinker = true;
                signals.right_blinker = true;
                Scene::GearR
            }
            DemoAction::WifiOn => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                // A moment of searching, so the link is seen coming up.
                signals.wifi = if elapsed < 1.2 {
                    Wifi::Searching
                } else {
                    Wifi::Linked
                };
                Scene::Cruise
            }
            DemoAction::WifiSearch => {
                cruise_at(&mut signals, &mut overlays, CRUISE_KPH);
                signals.wifi = Wifi::Searching;
                Scene::Cruise
            }
            DemoAction::EgpuOn => {
                signals.egpu_present = true;
                signals.egpu_active = elapsed >= EGPU_LOADING_SECS;
                signals.egpu_loading = !signals.egpu_active;
                signals.egpu_progress = signals
                    .egpu_loading
                    .then(|| (elapsed / EGPU_LOADING_SECS * 100.0) as u8);
                if signals.egpu_active {
                    t = 0.7 + (elapsed - EGPU_LOADING_SECS) as f32;
                    Scene::EgpuOn
                } else {
                    Scene::EgpuLoading
                }
            }
            DemoAction::EgpuOff => {
                signals.egpu_present = true;
                signals.egpu_failed = true;
                Scene::EgpuFail
            }
        };
        overlays.wifi = signals.wifi;
        overlays.badge = Badge::shown(&signals);

        Output {
            scene,
            t,
            overlays,
            speed_dir,
            pass,
            signals,
            // scripted demos play their loops in one fixed order
            variety: 0,
        }
    }

    fn read_command(&mut self) -> Option<(ParsedCommand, u64, u64)> {
        let meta = fs::symlink_metadata(&self.path).ok()?;
        if !meta.file_type().is_file() || meta.len() > MAX_CMD_BYTES as u64 {
            return None;
        }
        let mut file = fs::File::open(&self.path).ok()?;
        let n = file.read(&mut self.read_buf).ok()?;
        let text = std::str::from_utf8(&self.read_buf[..n]).ok()?;
        let (action, seq, ts) = parse_command_json(text)?;
        let cmd = if action == "stop" {
            ParsedCommand::Stop
        } else {
            ParsedCommand::Action(DemoAction::parse(action)?)
        };
        Some((cmd, seq, ts))
    }
}

/// Lightweight offroad wake watcher run before `should_render` gating in `Runtime::step`.
/// Detects a fresh non-stop demo command while the display is asleep so `Device` wakes
/// immediately and `Compact::tick` runs on the next frame.
pub struct WakeWatcher {
    path: PathBuf,
    last_poll: f64,
    last_meta: Option<(Option<SystemTime>, u64)>,
    last_seen: Option<(u64, u64)>,
    read_buf: [u8; MAX_CMD_BYTES],
}

impl Default for WakeWatcher {
    fn default() -> Self {
        Self::new()
    }
}

impl WakeWatcher {
    pub fn new() -> Self {
        Self::with_path(PathBuf::from(DEFAULT_STATE_PATH))
    }

    pub fn with_path(path: PathBuf) -> Self {
        Self {
            path,
            last_poll: f64::NEG_INFINITY,
            last_meta: None,
            last_seen: None,
            read_buf: [0; MAX_CMD_BYTES],
        }
    }

    pub fn should_wake(&mut self, now: f64, offroad_allowed: bool) -> bool {
        self.should_wake_at(now, current_unix_ms(), offroad_allowed)
    }

    pub(crate) fn should_wake_at(
        &mut self,
        now: f64,
        now_unix_ms: u64,
        offroad_allowed: bool,
    ) -> bool {
        if !offroad_allowed || !now.is_finite() {
            return false;
        }
        if now - self.last_poll < POLL_INTERVAL_SECS && now >= self.last_poll {
            return false;
        }
        self.last_poll = now;
        let Ok(meta) = fs::symlink_metadata(&self.path) else {
            self.last_meta = None;
            return false;
        };
        if !meta.file_type().is_file() || meta.len() > MAX_CMD_BYTES as u64 {
            self.last_meta = None;
            return false;
        }
        let key = (meta.modified().ok(), meta.len());
        if self.last_meta == Some(key) {
            return false;
        }
        self.last_meta = Some(key);
        let Ok(mut file) = fs::File::open(&self.path) else {
            return false;
        };
        let Ok(n) = file.read(&mut self.read_buf) else {
            return false;
        };
        let Ok(text) = std::str::from_utf8(&self.read_buf[..n]) else {
            return false;
        };
        let Some((action, seq, ts)) = parse_command_json(text) else {
            return false;
        };
        if self.last_seen == Some((seq, ts)) {
            return false;
        }
        self.last_seen = Some((seq, ts));
        if ts == 0 || now_unix_ms.saturating_sub(ts) >= MAX_CMD_AGE_MS {
            return false;
        }
        action != "stop" && DemoAction::parse(action).is_some()
    }
}

/// Zero-allocation parser for `{"action":"<id>","seq":<u64>,"ts":<u64>}`.
fn parse_command_json(text: &str) -> Option<(&str, u64, u64)> {
    let action = extract_json_str(text, "\"action\"")?;
    let seq = extract_json_u64(text, "\"seq\"")?;
    let ts = extract_json_u64(text, "\"ts\"").unwrap_or(0);
    Some((action, seq, ts))
}

fn extract_json_str<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    let start = text.find(key)? + key.len();
    let rest = text[start..].trim_start();
    let rest = rest.strip_prefix(':')?.trim_start();
    let rest = rest.strip_prefix('"')?;
    let end = rest.find('"')?;
    Some(&rest[..end])
}

fn extract_json_u64(text: &str, key: &str) -> Option<u64> {
    let start = text.find(key)? + key.len();
    let rest = text[start..].trim_start();
    let rest = rest.strip_prefix(':')?.trim_start();
    let digits_len = rest.bytes().take_while(|b| b.is_ascii_digit()).count();
    if digits_len == 0 {
        return None;
    }
    rest[..digits_len].parse::<u64>().ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mici::onroad::face::{
        rig::{Rig, F},
        targets::{targets, DAY},
    };
    use tempfile::tempdir;

    const NOW_MS: u64 = 1_765_600_000_000;

    fn write_cmd(path: &std::path::Path, action: &str, seq: u64, ts: u64) {
        let body = format!(r#"{{"action":"{action}","seq":{seq},"ts":{ts}}}"#);
        fs::write(path, body).expect("write demo cmd");
    }

    #[test]
    fn offroad_trigger_stop_and_idle_timeout_cleans_file() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut demo = FaceDemo::with_path(path.clone());

        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::None
        );
        assert!(!demo.is_active());

        // Trigger greeting in offroad
        write_cmd(&path, "greet_morning", 1, NOW_MS);
        assert_eq!(
            demo.sync_at(1.2, NOW_MS + 200, false, false),
            DemoTransition::Activate
        );
        assert!(demo.is_active());
        let out = demo.step(1.5);
        assert_eq!(out.scene, Scene::Greeting);
        assert_eq!(out.overlays.greeting, GreetingKind::Morning);

        // Stop command immediately deactivates and returns home without removing file (no delete race)
        write_cmd(&path, "stop", 2, NOW_MS + 500);
        assert_eq!(
            demo.sync_at(1.5, NOW_MS + 500, false, false),
            DemoTransition::ReturnHome
        );
        assert!(!demo.is_active());
        assert!(path.exists());

        // Re-trigger and verify 10s idle timeout after expression ends returns home without deleting file
        write_cmd(&path, "tap_wink", 3, NOW_MS + 1000);
        assert_eq!(
            demo.sync_at(2.0, NOW_MS + 1000, false, false),
            DemoTransition::Activate
        );
        assert!(demo.is_active());
        assert!(path.exists());
        // Still playing at t=2.5 (duration 1.6s)
        assert_eq!(
            demo.sync_at(2.5, NOW_MS + 1500, false, false),
            DemoTransition::None
        );
        // Finished at t=3.7 -> enters idle hold
        assert_eq!(
            demo.sync_at(3.7, NOW_MS + 2700, false, false),
            DemoTransition::None
        );
        assert!(demo.is_active());
        // Still in 10s idle hold at t=13.0
        assert_eq!(
            demo.sync_at(13.0, NOW_MS + 12_000, false, false),
            DemoTransition::None
        );
        assert!(demo.is_active());
        // After 10s idle hold (t=13.8) -> returns home, file left untouched, and never replays
        assert_eq!(
            demo.sync_at(13.8, NOW_MS + 12_800, false, false),
            DemoTransition::ReturnHome
        );
        assert!(!demo.is_active());
        assert!(path.exists());
        assert_eq!(
            demo.sync_at(14.0, NOW_MS + 13_000, false, false),
            DemoTransition::None
        );
        assert!(!demo.is_active());
    }

    #[test]
    fn onroad_blocks_clears_and_deletes_late_writes() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut demo = FaceDemo::with_path(path.clone());

        write_cmd(&path, "pdw_3", 1, NOW_MS);
        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::Activate
        );
        assert!(demo.is_active());
        assert!(path.exists());

        // Transitioning to onroad (started=true) immediately cancels demo and deletes file
        assert_eq!(
            demo.sync_at(1.2, NOW_MS + 200, true, true),
            DemoTransition::None
        );
        assert!(!demo.is_active());
        assert!(!path.exists());

        // Late write arriving while onroad is deleted on next poll cycle
        write_cmd(&path, "tickle", 2, NOW_MS + 400);
        assert!(path.exists());
        assert_eq!(
            demo.sync_at(1.5, NOW_MS + 500, true, true),
            DemoTransition::None
        );
        assert!(!demo.is_active());
        assert!(!path.exists());
    }

    #[test]
    fn is_onroad_param_block_while_not_started_returns_home_and_deletes_file() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut demo = FaceDemo::with_path(path.clone());

        write_cmd(&path, "tap_smile", 1, NOW_MS);
        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::Activate
        );
        assert!(demo.is_active());

        // IsOnroad==1 (blocked=true) even before started flips -> stops, deletes file, returns home
        assert_eq!(
            demo.sync_at(1.2, NOW_MS + 200, false, true),
            DemoTransition::ReturnHome
        );
        assert!(!demo.is_active());
        assert!(!path.exists());
    }

    #[test]
    fn stale_command_older_than_15s_is_ignored() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut demo = FaceDemo::with_path(path.clone());

        write_cmd(&path, "greet_day", 1, NOW_MS - MAX_CMD_AGE_MS);
        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::None
        );
        assert!(!demo.is_active());
    }

    #[test]
    fn wake_watcher_wakes_only_for_fresh_non_stop_offroad_command() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut watcher = WakeWatcher::with_path(path.clone());

        assert!(!watcher.should_wake_at(1.0, NOW_MS, true));

        // Fresh action while offroad_allowed=false -> does not wake
        write_cmd(&path, "tap_wink", 1, NOW_MS);
        assert!(!watcher.should_wake_at(1.2, NOW_MS, false));

        // Fresh action while offroad_allowed=true -> wakes once
        assert!(watcher.should_wake_at(1.4, NOW_MS + 200, true));
        assert!(!watcher.should_wake_at(1.6, NOW_MS + 400, true));

        // Stop command does not wake
        write_cmd(&path, "stop", 2, NOW_MS + 500);
        assert!(!watcher.should_wake_at(1.8, NOW_MS + 600, true));

        // Stale command (>= 15s) does not wake
        write_cmd(&path, "greet_night", 3, NOW_MS - MAX_CMD_AGE_MS);
        assert!(!watcher.should_wake_at(2.0, NOW_MS + 800, true));
    }

    /// The server passes on any well-formed id, so this parser alone decides what plays.
    #[test]
    fn unknown_actions_neither_wake_nor_play_nor_interrupt() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut watcher = WakeWatcher::with_path(path.clone());
        let mut demo = FaceDemo::with_path(path.clone());
        write_cmd(&path, "demo_from_the_future", 1, NOW_MS);
        assert!(!watcher.should_wake_at(1.0, NOW_MS, true));
        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::None
        );
        assert!(!demo.is_active());

        write_cmd(&path, "cam_slow", 2, NOW_MS + 200);
        assert_eq!(
            demo.sync_at(1.2, NOW_MS + 200, false, false),
            DemoTransition::Activate
        );
        write_cmd(&path, "another_unknown", 3, NOW_MS + 400);
        assert_eq!(
            demo.sync_at(1.4, NOW_MS + 400, false, false),
            DemoTransition::None
        );
        assert_eq!(demo.step(1.5).scene, Scene::Cam);
    }

    #[cfg(unix)]
    #[test]
    fn symlink_command_file_is_rejected() {
        use std::os::unix::fs::symlink;

        let dir = tempdir().expect("tempdir");
        let real_file = dir.path().join("real.json");
        let link_path = dir.path().join("mici_face_demo.json");
        write_cmd(&real_file, "tap_wink", 1, NOW_MS);
        symlink(&real_file, &link_path).expect("symlink");

        let mut demo = FaceDemo::with_path(link_path);
        assert_eq!(
            demo.sync_at(1.0, NOW_MS, false, false),
            DemoTransition::None
        );
        assert!(!demo.is_active());
    }

    #[test]
    fn key_demo_actions_drive_expected_scenes_and_rig_targets() {
        let dir = tempdir().expect("tempdir");
        let path = dir.path().join("mici_face_demo.json");
        let mut demo = FaceDemo::with_path(path.clone());
        let mut rig = Rig::new();

        // 1. DriveBreak 30m & 90m captions
        write_cmd(&path, "drive_30m", 1, NOW_MS);
        assert_eq!(
            demo.sync_at(10.0, NOW_MS, false, false),
            DemoTransition::Activate
        );
        let out = demo.step(10.8);
        assert_eq!(out.scene, Scene::DriveBreak);
        let tgt = targets(&out, &DAY);
        assert_eq!(tgt.caption.as_str(), "30분 주행 중");

        write_cmd(&path, "drive_90m", 2, NOW_MS + 200);
        assert_eq!(
            demo.sync_at(10.2, NOW_MS + 200, false, false),
            DemoTransition::Activate
        );
        let out = demo.step(10.8);
        assert_eq!(out.scene, Scene::DriveBreak);
        let tgt = targets(&out, &DAY);
        assert_eq!(tgt.caption.as_str(), "1시간 30분 주행 중");

        // 2. PDW 3 preserves Reverse R + hazard blinkers
        write_cmd(&path, "pdw_3", 3, NOW_MS + 400);
        assert_eq!(
            demo.sync_at(10.4, NOW_MS + 400, false, false),
            DemoTransition::Activate
        );
        let out = demo.step(11.0);
        assert_eq!(out.scene, Scene::ParkProximity);
        assert_eq!(out.overlays.park_prox_level, 3);
        assert_eq!(out.signals.gear, Gear::Reverse);
        assert!(out.signals.left_blinker && out.signals.right_blinker);
        let tgt = targets(&out, &DAY);
        assert_eq!(tgt.gear, b'R');
        assert_eq!(tgt.sweat_count, 0, "no decoration around the eyes");
        assert_eq!(tgt.ultra.zones[4], 3);

        // 3. Pet hold stays active for 3s then releases smoothly
        write_cmd(&path, "pet_hold", 4, NOW_MS + 1000);
        assert_eq!(
            demo.sync_at(11.0, NOW_MS + 1000, false, false),
            DemoTransition::Activate
        );
        let held = demo.step(12.5);
        assert_eq!(held.scene, Scene::Pet);
        assert!(held.overlays.pet_active);
        let tgt_held = targets(&held, &DAY);
        rig.update(0.1, held.t, tgt_held);
        assert!(rig.v(F::Ln) > 0.0);
        let release = demo.step(14.1);
        assert_eq!(release.scene, Scene::Pet);
        assert!(!release.overlays.pet_active);

        // 4. Park sleep -> ParkWake head shake
        write_cmd(&path, "park_sleep_wake", 5, NOW_MS + 2000);
        assert_eq!(
            demo.sync_at(20.0, NOW_MS + 2000, false, false),
            DemoTransition::Activate
        );
        let sleep_out = demo.step(20.5);
        assert_eq!(sleep_out.scene, Scene::Ready);
        let sleep_tgt = targets(&sleep_out, &DAY);
        assert!(sleep_tgt.sleep.is_some());
        assert!(sleep_tgt.zzz_age.is_some());

        let wake_out = demo.step(22.6);
        assert_eq!(wake_out.scene, Scene::ParkWake);
        let wake_tgt = targets(&wake_out, &DAY);
        assert!(wake_tgt.pass_pose.is_some());

        // 5. Tunnel day in/out & gaze match
        write_cmd(&path, "tunnel_day_out", 6, NOW_MS + 3000);
        assert_eq!(
            demo.sync_at(30.0, NOW_MS + 3000, false, false),
            DemoTransition::Activate
        );
        let inside = demo.step(30.8);
        assert_eq!(inside.scene, Scene::Cruise);
        assert!(inside.overlays.in_tunnel);
        let tun_out = demo.step(33.3);
        assert_eq!(tun_out.scene, Scene::TunnelExit);
        assert!(tun_out.overlays.tunnel_day && !tun_out.overlays.in_tunnel);

        write_cmd(&path, "eye_both_alt", 7, NOW_MS + 4000);
        assert_eq!(
            demo.sync_at(34.0, NOW_MS + 4000, false, false),
            DemoTransition::Activate
        );
        let gaze_out = demo.step(34.4);
        assert_eq!(gaze_out.scene, Scene::GazeMatch);
        assert_eq!(gaze_out.overlays.gaze_react, GazeReactKind::BothAlternate);
    }
}
