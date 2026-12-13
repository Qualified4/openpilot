//! Offroad-only robot face demo controller driven by `/tmp/mici_face_demo.json`.
//!
//! Safety invariant: when `blocked` (`started || IsOnroad == "1"` or param read failure),
//! demo commands are 100% ignored, any active demo is immediately terminated, and
//! `/tmp/mici_face_demo.json` is removed on every poll interval if present.
use super::{
    director::{
        DriveBreakKind, GazeReactKind, GreetingKind, Output, Overlays, SeatGazeVariant,
        TapReactKind, PET_RELEASE_TAIL_SECS,
    },
    scene::Scene,
    signals::{Gear, Signals},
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
const PARK_CLEAR_SECS: f64 = 2.4;
const TICKLE_SECS: f64 = 2.5;
const TUNNEL_DAY_SECS: f64 = 3.0;
const TUNNEL_NIGHT_IN_SECS: f64 = 2.4;
const TUNNEL_NIGHT_OUT_SECS: f64 = 2.1;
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
    Pdw1,
    Pdw2,
    Pdw3,
    PdwRelief,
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
}

impl DemoAction {
    pub fn parse(id: &str) -> Option<Self> {
        match id {
            "greet_morning" => Some(Self::GreetMorning),
            "greet_day" => Some(Self::GreetDay),
            "greet_evening" => Some(Self::GreetEvening),
            "greet_night" => Some(Self::GreetNight),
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
            "pdw_1" => Some(Self::Pdw1),
            "pdw_2" => Some(Self::Pdw2),
            "pdw_3" => Some(Self::Pdw3),
            "pdw_relief" => Some(Self::PdwRelief),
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
            _ => None,
        }
    }

    pub const fn duration(self, gaze_variant: SeatGazeVariant) -> f64 {
        match self {
            Self::GreetMorning => GreetingKind::Morning.duration(),
            Self::GreetDay => GreetingKind::Noon.duration(),
            Self::GreetEvening => GreetingKind::Evening.duration(),
            Self::GreetNight => GreetingKind::Night.duration(),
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
            Self::Pdw1 | Self::Pdw2 | Self::Pdw3 => PDW_HOLD_SECS,
            Self::PdwRelief => PARK_CLEAR_SECS,
            Self::EyeDriver | Self::EyePassenger => gaze_variant.duration(),
            Self::EyeBothAlt => GazeReactKind::BothAlternate.duration(),
            Self::EyeBothShy => GazeReactKind::BothShy.duration(),
            Self::EyeBothBlink2 => GazeReactKind::BothBlink.duration(),
            Self::TunnelDayIn | Self::TunnelDayOut => TUNNEL_DAY_SECS,
            Self::TunnelNightIn => TUNNEL_NIGHT_IN_SECS,
            Self::TunnelNightOut => TUNNEL_NIGHT_OUT_SECS,
            Self::ParkSleepWake => PARK_SLEEP_PHASE_SECS + PARK_WAKE_SECS,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ParsedCommand {
    Stop,
    Action(DemoAction),
}

#[derive(Clone, Copy, Debug)]
struct ActiveDemo {
    action: DemoAction,
    start: f64,
    gaze_variant: SeatGazeVariant,
}

fn current_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

pub struct FaceDemo {
    path: PathBuf,
    last_poll: f64,
    last_meta: Option<(Option<SystemTime>, u64)>,
    last_seen: Option<(u64, u64)>,
    active: bool,
    current: Option<ActiveDemo>,
    idle_since: Option<f64>,
    driver_variant_idx: usize,
    passenger_variant_idx: usize,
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
            driver_variant_idx: 0,
            passenger_variant_idx: 0,
            read_buf: [0; MAX_CMD_BYTES],
        }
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
                                            let gaze_variant = match action {
                                                DemoAction::EyeDriver => {
                                                    let v = SeatGazeVariant::ALL[self
                                                        .driver_variant_idx
                                                        % SeatGazeVariant::ALL.len()];
                                                    self.driver_variant_idx =
                                                        self.driver_variant_idx.wrapping_add(1);
                                                    v
                                                }
                                                DemoAction::EyePassenger => {
                                                    let v = SeatGazeVariant::ALL[self
                                                        .passenger_variant_idx
                                                        % SeatGazeVariant::ALL.len()];
                                                    self.passenger_variant_idx =
                                                        self.passenger_variant_idx.wrapping_add(1);
                                                    v
                                                }
                                                _ => SeatGazeVariant::Smile,
                                            };
                                            self.active = true;
                                            self.current = Some(ActiveDemo {
                                                action,
                                                start: now,
                                                gaze_variant,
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
            if let Some(cur) = self.current {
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

    /// Produces a director `Output` for the current offroad demo frame so it renders through
    /// the real `targets::targets` → `Rig` → `Painter` → supersample/bloom pipeline.
    pub fn step(&self, now: f64) -> Output {
        let mut signals = Signals {
            started: true,
            enabled: true,
            lat_active: true,
            gear: Gear::Drive,
            ..Signals::default()
        };
        let mut overlays = Overlays {
            eye_on: true,
            ..Overlays::default()
        };

        let Some(cur) = self.current else {
            return Output {
                scene: Scene::Ready,
                t: 0.0,
                overlays,
                speed_dir: 0,
                pass: None,
                signals,
            };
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
            overlays.eye_on = !matches!(
                cur.action,
                DemoAction::GreetMorning
                    | DemoAction::GreetDay
                    | DemoAction::GreetEvening
                    | DemoAction::GreetNight
                    | DemoAction::Pdw1
                    | DemoAction::Pdw2
                    | DemoAction::Pdw3
                    | DemoAction::PdwRelief
                    | DemoAction::ParkSleepWake
            );
            signals.enabled = overlays.eye_on;
            signals.lat_active = overlays.eye_on;
            return Output {
                scene: if overlays.eye_on {
                    Scene::Cruise
                } else {
                    Scene::Ready
                },
                t: idle_t,
                overlays,
                speed_dir: 0,
                pass: None,
                signals,
            };
        }

        let t = elapsed as f32;
        let scene = match cur.action {
            DemoAction::GreetMorning => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                overlays.greeting = GreetingKind::Morning;
                Scene::Greeting
            }
            DemoAction::GreetDay => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                overlays.greeting = GreetingKind::Noon;
                Scene::Greeting
            }
            DemoAction::GreetEvening => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                overlays.greeting = GreetingKind::Evening;
                Scene::Greeting
            }
            DemoAction::GreetNight => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                overlays.greeting = GreetingKind::Night;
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
            DemoAction::Pdw1 => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                signals.gear = Gear::Reverse;
                signals.left_blinker = true;
                signals.right_blinker = true;
                overlays.park_prox_level = 1;
                Scene::ParkProximity
            }
            DemoAction::Pdw2 => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                signals.gear = Gear::Reverse;
                signals.left_blinker = true;
                signals.right_blinker = true;
                overlays.park_prox_level = 2;
                Scene::ParkProximity
            }
            DemoAction::Pdw3 => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                signals.gear = Gear::Reverse;
                signals.left_blinker = true;
                signals.right_blinker = true;
                overlays.park_prox_level = 3;
                Scene::ParkProximity
            }
            DemoAction::PdwRelief => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                signals.gear = Gear::Reverse;
                signals.left_blinker = true;
                signals.right_blinker = true;
                Scene::ParkClear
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
            DemoAction::TunnelDayIn => {
                overlays.tunnel_day = true;
                Scene::TunnelEntry
            }
            DemoAction::TunnelDayOut => {
                overlays.tunnel_day = true;
                Scene::TunnelExit
            }
            DemoAction::TunnelNightIn => {
                overlays.tunnel_day = false;
                Scene::TunnelEntry
            }
            DemoAction::TunnelNightOut => {
                overlays.tunnel_day = false;
                Scene::TunnelExit
            }
            DemoAction::ParkSleepWake => {
                overlays.eye_on = false;
                signals.enabled = false;
                signals.lat_active = false;
                signals.gear = Gear::Park;
                if elapsed < PARK_SLEEP_PHASE_SECS {
                    // Deep sleep phase (past 14.2 s Doze settle threshold) so Zzz floats before waking.
                    overlays.park_sleep_secs = Some(15.0 + t);
                    return Output {
                        scene: Scene::Ready,
                        t,
                        overlays,
                        speed_dir: 0,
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
                    pass: None,
                    signals,
                };
            }
        };

        Output {
            scene,
            t,
            overlays,
            speed_dir: 0,
            pass: None,
            signals,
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
        assert_eq!(tgt.sweat_count, 2);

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
        let tun_out = demo.step(30.8);
        assert_eq!(tun_out.scene, Scene::TunnelExit);
        assert!(tun_out.overlays.tunnel_day);

        write_cmd(&path, "eye_both_alt", 7, NOW_MS + 4000);
        assert_eq!(
            demo.sync_at(31.0, NOW_MS + 4000, false, false),
            DemoTransition::Activate
        );
        let gaze_out = demo.step(31.4);
        assert_eq!(gaze_out.scene, Scene::GazeMatch);
        assert_eq!(gaze_out.overlays.gaze_react, GazeReactKind::BothAlternate);
    }
}
