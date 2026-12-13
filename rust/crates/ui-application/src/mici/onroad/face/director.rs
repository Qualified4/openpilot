//! Pure state machine: (Signals, now) → which scene the face plays, how far into it, and the
//! always-on overlays. No drawing and no messaging, so every rule here is unit tested on its own.
use super::{
    pass::{
        pass_duration, PassMode, PassTracker, CALM_STRAIGHT_SECS, DM_LOOK_GRACE_SECS,
        PASS_COOLDOWN_SECS, RESLEEP_GLYPHS,
    },
    scene::Scene,
    signals::{Calibration, Events, Gear, Signals, Source},
};

/// Gear debounce: P→R→N→D passes R for 0.08–0.09 s and N for 0.05–0.11 s on the real car.
pub const GEAR_D_HOLD: f64 = 0.3;
pub const GEAR_R_HOLD: f64 = 0.5;
pub const GEAR_P_HOLD: f64 = 0.3;
/// A one-shot reaction cannot fire again within this time (signal flicker).
pub const RETRIGGER: f64 = 2.0;
/// Driver not visible for this long while engaged → "운전자 안 보임".
pub const FACE_LOST: f64 = 1.0;
/// A frame gap longer than this (UI paused, face hidden) restarts the hold timers.
const MAX_GAP: f64 = 1.0;
pub const REST_AFTER: f32 = 20.0;
/// Cooldown for the `> <` happy park expression and window for `? ?` / mild-smile re-entry.
pub const PARK_COOLDOWN: f64 = 60.0;
/// Continuous Park duration before entering Park sleep (separate from D-stop 20 s doze / 34.2 s zzz).
pub const PARK_SLEEP_AFTER: f64 = 30.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ParkMood {
    #[default]
    Normal,
    /// Actual P entry: `> <` happy closed-eye expression (max once per 60 s).
    Happy,
    /// P -> D within 60 s of actual P entry: `? ?` curious expression (once per cycle).
    Question,
    /// Re-entering P within 60 s after P -> D: mild smile, softer than eGPU.
    MildSmile,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Corner {
    #[default]
    None,
    /// Lateral only: grey "--".
    Dash,
    /// Longitudinal on: mint set speed, amber while slowing for a target.
    Speed { slowing: bool },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Badge {
    #[default]
    Hidden,
    Loading,
    Active,
    Error,
    Internal,
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Overlays {
    pub bsd_left: bool,
    pub bsd_right: bool,
    /// Blinker arrows while an engaged scene plays: -1 left, 1 right.
    pub blinker: i8,
    pub wifi: bool,
    pub corner: Corner,
    /// Eye colour follows latActive (driving mode colour) / off (warm white).
    pub eye_on: bool,
    pub badge: Badge,
    /// A short reaction to lateral or longitudinal control alone switching on or off while engaged,
    /// with its age in seconds.
    pub react: Option<(React, f32)>,
    pub rolling_speed: Option<i32>,
    pub focus: bool,
    pub acquire: f32,
    pub depart: f32,
    pub settle: f32,
    pub stopped_secs: f32,
    /// Seconds spent in Park sleep beyond `PARK_SLEEP_AFTER` (`Some(0.0)` at the 30 s boundary).
    pub park_sleep_secs: Option<f32>,
    /// Expression variant for `Scene::GearP` / `Scene::GearD`.
    pub park_mood: ParkMood,
    /// Suppress the ordinary Go bounce for the entire launch after a doze.
    pub from_rest: bool,
    pub wake_age: Option<f32>,
    /// Seconds since the doze settled again after a passing car startled it (negative before that).
    pub resleep_age: Option<f32>,
    /// True when `Scene::TunnelEntry` / `Scene::TunnelExit` represents a bright daytime contrast.
    pub tunnel_day: bool,
}

/// One control axis switching while the other state (engaged) holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum React {
    LatOn,
    LatOff,
    LongOn,
    LongOff,
}
/// How long a per-axis reaction plays.
pub const REACT_SECS: f32 = 0.8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassInfo {
    /// -1 left, 1 right.
    pub dir: i8,
    pub mode: PassMode,
}

/// Passing-car look: the radar tracker plus the calm, cooldown and re-sleep clocks.
struct PassWatch {
    tracker: PassTracker,
    calm_since: Option<f64>,
    dm_look_since: Option<f64>,
    active: Option<(PassInfo, f64)>,
    last_trigger: f64,
    resleep_at: Option<f64>,
}

impl PassWatch {
    fn new() -> Self {
        Self {
            tracker: PassTracker::new(),
            calm_since: None,
            dm_look_since: None,
            active: None,
            last_trigger: f64::NEG_INFINITY,
            resleep_at: None,
        }
    }

    fn reset(&mut self, now: f64) {
        *self = Self {
            last_trigger: self.last_trigger.min(now),
            ..Self::new()
        };
    }

    /// `open`: only an ordinary driving or waiting face is showing, so the look may play.
    /// `dm_look`: `Scene::DmLook` alone (while fresh and camera-clear); brief glances under
    /// `DM_LOOK_GRACE_SECS` preserve existing calm accumulation without allowing a trigger.
    fn step(
        &mut self,
        now: f64,
        s: &Signals,
        open: bool,
        dm_look: bool,
        stopped_since: Option<f64>,
    ) -> Option<(PassInfo, f64)> {
        let ego_kph = (s.v_ego * 3.6).max(0.0);
        let calm_motion = s.gear == Gear::Drive
            && !s.standstill
            && ego_kph >= 50.0
            && s.steering_deg.abs() <= 15.0
            && s.a_ego.abs() < 1.2
            && s.face_detected;
        if open && calm_motion {
            if let Some(since) = self.dm_look_since.take() {
                if now - since >= DM_LOOK_GRACE_SECS - 1e-6 {
                    self.calm_since = None;
                }
            }
            self.calm_since.get_or_insert(now);
        } else if dm_look && calm_motion && self.calm_since.is_some() {
            let since = *self.dm_look_since.get_or_insert(now);
            if now - since >= DM_LOOK_GRACE_SECS - 1e-6 {
                self.calm_since = None;
                self.dm_look_since = None;
            }
        } else {
            self.calm_since = None;
            self.dm_look_since = None;
        }
        if !s.standstill {
            self.resleep_at = None;
        }
        self.active = self
            .active
            .filter(|(info, start)| open && now - start < pass_duration(info.mode));
        let trigger = self.tracker.step(
            now,
            &s.pass_obs,
            ego_kph,
            self.calm_since
                .is_some_and(|since| now - since >= CALM_STRAIGHT_SECS - 1e-6),
            (s.valid_road_limit_kph >= 20.0).then_some(s.valid_road_limit_kph),
            s.standstill && stopped_since.is_some_and(|at| (now - at) as f32 >= REST_AFTER),
            open && self.active.is_none() && now - self.last_trigger >= PASS_COOLDOWN_SECS - 1e-6,
        );
        if let Some(trigger) = trigger {
            self.last_trigger = now;
            if trigger.mode == PassMode::SleepStartle {
                self.resleep_at = Some(now + RESLEEP_GLYPHS);
            }
            let info = PassInfo {
                dir: trigger.dir,
                mode: trigger.mode,
            };
            self.active = Some((info, now));
        }
        self.active
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    pub scene: Scene,
    /// Seconds into the scene's mockup timeline (one-shots may start part-way in).
    pub t: f32,
    pub overlays: Overlays,
    /// Direction of the last set-speed change (+1 up, -1 down).
    pub speed_dir: i8,
    /// The passing car being followed while `scene == Scene::PassLook`.
    pub pass: Option<PassInfo>,
    pub signals: Signals,
}

#[derive(Clone, Copy, Debug)]
struct Shot {
    scene: Scene,
    start: f64,
    offset: f64,
    duration: f64,
}

/// Acceleration-only branch of Hyundai cluster_hud::drive_highlight.
/// Mode and lateral-control colours are not acceleration measurements.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum Highlight {
    #[default]
    None,
    Accel,
    Brake,
}

impl Highlight {
    pub(super) fn next(self, accel_kph_s: f64, speed_kph: f64) -> Self {
        if (self == Self::Brake && accel_kph_s < -1. && speed_kph > 1.)
            || (self == Self::Accel && accel_kph_s > 5.)
        {
            self
        } else if accel_kph_s < -10. {
            Self::Brake
        } else if accel_kph_s > 10. {
            Self::Accel
        } else {
            Self::None
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct GearFilter {
    raw: Gear,
    since: f64,
    stable: Gear,
}
impl GearFilter {
    /// The debounced gear. Neutral never becomes stable: P→R→N→D only passes through it.
    fn step(&mut self, now: f64, raw: Gear) -> Gear {
        if raw != self.raw {
            self.raw = raw;
            self.since = now;
        }
        let hold = match raw {
            Gear::Drive => GEAR_D_HOLD,
            Gear::Reverse => GEAR_R_HOLD,
            Gear::Park => GEAR_P_HOLD,
            Gear::Neutral | Gear::Other => f64::INFINITY,
        };
        if now - self.since >= hold - 1e-6 {
            self.stable = raw;
        }
        self.stable
    }
}

/// Timeline of each one-shot: (start offset into the mockup timeline, duration).
const fn shot_timing(scene: Scene) -> (f64, f64) {
    match scene {
        Scene::Wake => (0.0, 3.4),
        Scene::EgpuOn => (0.7, 1.9),
        Scene::EgpuFail => (0.0, 4.6),
        Scene::GearP => (0.0, 2.2),
        Scene::GearD => (1.0, 2.4),
        Scene::ParkWake => (0.0, 2.6),
        Scene::TouchWake => (0.0, 2.1),
        Scene::Engage => (1.1, 1.3),
        Scene::Disengage => (1.0, 1.9),
        Scene::Speedup => (0.5, 3.3),
        Scene::Go => (0.0, 1.2),
        Scene::Cutin | Scene::Ldw | Scene::Personality | Scene::Bookmark => (0.0, 2.0),
        Scene::LaneBlocked | Scene::NoEngage => (0.0, 2.4),
        Scene::DmFound => (1.0, 1.8),
        Scene::HoldRefuse => (1.5, 1.9),
        Scene::Impact => (0.0, 3.6),
        // "휴~" after FCW / AEB
        Scene::Fcw => (2.4, 1.6),
        Scene::Aeb => (2.8, 1.6),
        _ => (0.0, 1.5),
    }
}

/// While an alarm scene is held its timeline stops just before its own release phase.
const fn alarm_hold(scene: Scene) -> f64 {
    match scene {
        Scene::Fcw => 2.3,
        Scene::Aeb => 2.7,
        Scene::HardBrake | Scene::LeadBrake => 1.6,
        Scene::HardAccel => 1.7,
        _ => f64::INFINITY,
    }
}

/// One-shots replace each other only upward (lower rank wins).
const fn shot_rank(scene: Scene) -> u8 {
    match scene {
        Scene::Aeb | Scene::Fcw => 0,
        Scene::Impact => 1,
        Scene::HoldRefuse | Scene::NoEngage => 2,
        Scene::Cutin | Scene::Ldw | Scene::LaneBlocked => 3,
        Scene::Engage | Scene::Disengage => 5,
        Scene::ParkWake => 7,
        Scene::TouchWake => 8,
        _ => 6,
    }
}

const fn is_p0_shot(scene: Scene) -> bool {
    matches!(scene, Scene::Fcw | Scene::Aeb | Scene::Impact)
}

const fn family(scene: Scene) -> u8 {
    match scene {
        Scene::HardBrake | Scene::LeadBrake => 1,
        Scene::Fcw | Scene::Aeb => 2,
        Scene::HardAccel => 3,
        _ => 0,
    }
}

/// Lead close (PLAN §1-4): headway < 0.8 s or closing with TTC < 3 s; leaves past 1.0 s / 4.0 s.
pub fn lead_close(s: &Signals, was: bool) -> bool {
    if !s.lead || s.v_ego <= 3.0 || s.lead_d <= 0.0 {
        return false;
    }
    let (headway, ttc) = if was { (1.0, 4.0) } else { (0.8, 3.0) };
    s.lead_d / s.v_ego < headway || (s.lead_v < -0.5 && s.lead_d / -s.lead_v < ttc)
}

#[derive(Default)]
struct MotionEdges {
    lead_samples: u8,
    absent_samples: u8,
    focus: bool,
    known_absent: bool,
    acquire_at: Option<f64>,
    rising_samples: u8,
    departure_seen: bool,
    depart_at: Option<f64>,
    moving_since: Option<f64>,
    settle_at: Option<f64>,
    stopped_since: Option<f64>,
    wake_at: Option<f64>,
}

impl MotionEdges {
    fn update(&mut self, now: f64, scene: Scene, s: &Signals, prev: &Signals, ov: &mut Overlays) {
        let watching = matches!(scene, Scene::Lead | Scene::Cruise) && ov.react.is_none();
        if s.radar_frame.is_none() {
            self.focus = false;
            self.known_absent = false;
            self.lead_samples = 0;
            self.absent_samples = 0;
            self.acquire_at = None;
        } else if s.radar_frame != prev.radar_frame {
            if s.lead {
                self.absent_samples = 0;
                self.lead_samples = self.lead_samples.saturating_add(1);
                if self.lead_samples >= 2 && !self.focus {
                    self.focus = true;
                    if watching && self.known_absent {
                        self.acquire_at = Some(now);
                    }
                    self.known_absent = false;
                }
            } else {
                self.lead_samples = 0;
                self.absent_samples = self.absent_samples.saturating_add(1);
                if self.absent_samples >= 2 {
                    self.focus = false;
                    self.known_absent = true;
                    self.acquire_at = None;
                }
            }
        }
        if !watching {
            self.acquire_at = None;
        }
        ov.focus = self.focus && watching;
        let pulse = |at: Option<f64>, duration: f64| {
            at.map_or(0.0, |at| {
                let progress = (now - at) / duration;
                if (0.0..1.0).contains(&progress) {
                    (std::f64::consts::PI * progress).sin() as f32
                } else {
                    0.0
                }
            })
        };
        ov.acquire = pulse(self.acquire_at, 0.26);
        // Scene time restarts for Hold, traffic lights and warnings. Physical standstill does not.
        // Park uses its own 30 s sleep timer, completely separate from D-standstill doze.
        if s.started
            && s.car_fresh
            && s.standstill
            && s.gear != Gear::Park
            && scene != Scene::TouchWake
        {
            ov.stopped_secs = (now - *self.stopped_since.get_or_insert(now)) as f32;
            self.wake_at = None;
        } else {
            let stop = self.stopped_since.take();
            // Consume the edge even when a warning owns the face. Never replay it later.
            if !s.started
                || !s.car_fresh
                || s.gear != Gear::Drive
                || s.v_ego <= 0.0
                || !matches!(
                    scene,
                    Scene::Go | Scene::Cruise | Scene::Lead | Scene::Ready
                )
            {
                self.wake_at = None;
            } else {
                if stop.is_some_and(|at| (now - at) as f32 >= REST_AFTER) {
                    self.wake_at = Some(now);
                }
                ov.from_rest = self.wake_at.is_some();
                ov.wake_age = self
                    .wake_at
                    .map(|at| (now - at) as f32)
                    .filter(|&age| age < 0.6);
            }
        }
        let stopped = scene == Scene::Stop && s.standstill && s.car_fresh && ov.react.is_none();
        if !s.car_fresh || !s.started {
            self.moving_since = None;
        } else if !s.standstill && s.v_ego > 0.5 {
            self.moving_since.get_or_insert(now);
        } else if s.standstill {
            if stopped && !prev.standstill && self.moving_since.is_some_and(|at| now - at >= 0.4) {
                self.settle_at = Some(now);
            }
            self.moving_since = None;
        }
        if !stopped {
            self.settle_at = None;
        }
        ov.settle = pulse(self.settle_at, 0.35);
        let continuous = stopped
            && s.lead
            && prev.lead
            && s.lead_track >= 0
            && s.lead_track == prev.lead_track
            && s.radar_frame.is_some()
            && prev.radar_frame.is_some();
        if !continuous {
            self.rising_samples = 0;
            self.depart_at = None;
            self.departure_seen = false;
        } else if s.radar_frame != prev.radar_frame {
            let delta = s.lead_d - prev.lead_d;
            if delta > 0.0 && delta < 1.5 && s.lead_v > 0.0 {
                self.rising_samples = self.rising_samples.saturating_add(1);
                if self.rising_samples >= 3 && !self.departure_seen {
                    self.depart_at = Some(now);
                    self.departure_seen = true;
                }
            } else {
                self.rising_samples = 0;
            }
        }
        ov.depart = pulse(self.depart_at, 1.7);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CameraCue {
    Normal,
    Corner,
    PendingReturn,
    Returning,
}

const TUNNEL_DEBOUNCE: f64 = 0.25;
const TUNNEL_DAY_ENTRY_DUR: f64 = 3.0;
const TUNNEL_DAY_EXIT_DUR: f64 = 3.0;
const TUNNEL_NIGHT_ENTRY_DUR: f64 = 2.4;
const TUNNEL_NIGHT_EXIT_DUR: f64 = 2.05;
/// Real-car `UiState.light_sensor = 100 - wideRoadCameraState.exposureValPercent`:
/// daytime outdoor median ~99.5% (0.5% exp), nighttime outdoor median ~95.1–95.2% (4.8–4.9% exp).
const TUNNEL_DAY_LIGHT_MIN: f32 = 97.0;
/// Expire stale outdoor brightness baseline if `light_sensor` is missing/invalid for this long.
const TUNNEL_LIGHT_EXPIRE: f64 = 30.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TunnelKind {
    Entry,
    Exit,
}

#[derive(Clone, Copy, Debug)]
struct TunnelCue {
    kind: TunnelKind,
    is_day: bool,
    start: f64,
    duration: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct TunnelState {
    armed: bool,
    raw: bool,
    since: f64,
    in_tunnel: bool,
    entered_day: bool,
    outdoor_light: Option<f32>,
    last_light_t: Option<f64>,
    active: Option<TunnelCue>,
}

impl TunnelState {
    fn reset(&mut self, now: f64) {
        *self = Self {
            since: now,
            ..Self::default()
        };
    }

    fn step(
        &mut self,
        now: f64,
        s: &Signals,
        gear: Gear,
        eligible: bool,
    ) -> Option<(Scene, f64, bool)> {
        if !s.started || !s.car_fresh {
            self.reset(now);
            return None;
        }
        // Track slow outdoor ambient baseline while outside a tunnel so portal shadowing
        // right before `naviTunnel: 0->1` does not misclassify daytime entry as night.
        // Ignore NaN/non-finite samples and expire stale daytime baselines after sustained loss.
        let light_valid = s.light_sensor.is_finite() && s.light_sensor >= 0.0;
        if !self.in_tunnel && !s.navi_tunnel {
            if light_valid {
                let dt = self
                    .last_light_t
                    .map_or(0.0, |last| (now - last).clamp(0.0, 1.0))
                    as f32;
                self.last_light_t = Some(now);
                self.outdoor_light = Some(match self.outdoor_light {
                    Some(prev) if dt > 0.0 => {
                        let alpha = (dt / 5.0).clamp(0.0, 0.25);
                        prev + (s.light_sensor - prev) * alpha
                    }
                    Some(prev) => prev,
                    None => s.light_sensor,
                });
            } else if self
                .last_light_t
                .is_some_and(|last| now - last >= TUNNEL_LIGHT_EXPIRE)
            {
                self.outdoor_light = None;
                self.last_light_t = None;
            }
        }
        if !self.armed {
            self.armed = true;
            self.raw = s.navi_tunnel;
            self.since = now;
            self.in_tunnel = s.navi_tunnel;
            self.entered_day = false;
            return None;
        }
        if s.navi_tunnel != self.raw {
            self.raw = s.navi_tunnel;
            self.since = now;
        }
        let moving_drive = gear == Gear::Drive && !s.standstill && s.v_ego >= 1.0;
        if self.raw != self.in_tunnel && now - self.since >= TUNNEL_DEBOUNCE - 1e-6 {
            self.in_tunnel = self.raw;
            if moving_drive {
                if self.in_tunnel {
                    let fresh_outdoor = self
                        .last_light_t
                        .is_some_and(|last| now - last < TUNNEL_LIGHT_EXPIRE)
                        .then_some(self.outdoor_light)
                        .flatten();
                    let baseline = fresh_outdoor.or_else(|| light_valid.then_some(s.light_sensor));
                    let is_day = baseline.is_some_and(|l| l >= TUNNEL_DAY_LIGHT_MIN);
                    self.entered_day = is_day;
                    self.active = Some(TunnelCue {
                        kind: TunnelKind::Entry,
                        is_day,
                        start: now,
                        duration: if is_day {
                            TUNNEL_DAY_ENTRY_DUR
                        } else {
                            TUNNEL_NIGHT_ENTRY_DUR
                        },
                    });
                } else {
                    let is_day = if light_valid && s.light_sensor >= TUNNEL_DAY_LIGHT_MIN {
                        true
                    } else if self.entered_day {
                        if light_valid {
                            s.light_sensor >= 80.0
                        } else {
                            self.last_light_t
                                .is_some_and(|last| now - last < TUNNEL_LIGHT_EXPIRE)
                        }
                    } else {
                        false
                    };
                    self.entered_day = false;
                    self.active = Some(TunnelCue {
                        kind: TunnelKind::Exit,
                        is_day,
                        start: now,
                        duration: if is_day {
                            TUNNEL_DAY_EXIT_DUR
                        } else {
                            TUNNEL_NIGHT_EXIT_DUR
                        },
                    });
                }
            } else {
                self.entered_day = false;
                self.active = None;
            }
        }
        self.active = self
            .active
            .filter(|cue| now - cue.start < cue.duration && gear == Gear::Drive && !s.standstill);
        if !eligible {
            return None;
        }
        self.active.map(|cue| {
            let scene = match cue.kind {
                TunnelKind::Entry => Scene::TunnelEntry,
                TunnelKind::Exit => Scene::TunnelExit,
            };
            (scene, cue.start, cue.is_day)
        })
    }
}

pub struct Director {
    camera: CameraCue,
    motion: MotionEdges,
    pass: PassWatch,
    tunnel: TunnelState,
    last: Option<f64>,
    scene: Scene,
    scene_start: f64,
    dm_gaze: Option<(f32, f32, f32)>,
    shot: Option<Shot>,
    fired: [f64; Scene::ALL.len()],
    gear: GearFilter,
    highlight: Highlight,
    lead: bool,
    prev: Signals,
    prev_gear: Gear,
    face_lost_since: Option<f64>,
    face_found: bool,
    alarm: Option<Scene>,
    alarm_start: f64,
    egpu_failed_at: Option<f64>,
    speed_dir: i8,
    last_speed: i32,
    event_since: [f64; 32],
    react: Option<(React, f64)>,
    park_since: Option<f64>,
    park_happy_at: Option<f64>,
    park_cycle_at: Option<f64>,
    park_d_seen: bool,
    park_question_fired: bool,
    park_mood: ParkMood,
    park_signal_valid: bool,
}

impl Default for Director {
    fn default() -> Self {
        Self::new()
    }
}

impl Director {
    pub fn new() -> Self {
        Self {
            camera: CameraCue::Normal,
            motion: MotionEdges::default(),
            pass: PassWatch::new(),
            tunnel: TunnelState::default(),
            last: None,
            scene: Scene::Boot,
            scene_start: 0.0,
            dm_gaze: None,
            shot: None,
            fired: [f64::NEG_INFINITY; Scene::ALL.len()],
            gear: GearFilter::default(),
            highlight: Highlight::None,
            lead: false,
            prev: Signals::NEUTRAL,
            prev_gear: Gear::Other,
            face_lost_since: None,
            face_found: false,
            alarm: None,
            alarm_start: 0.0,
            egpu_failed_at: None,
            speed_dir: 1,
            last_speed: 0,
            event_since: [f64::NEG_INFINITY; 32],
            react: None,
            park_since: None,
            park_happy_at: None,
            park_cycle_at: None,
            park_d_seen: false,
            park_question_fired: false,
            park_mood: ParkMood::Normal,
            park_signal_valid: false,
        }
    }

    /// Handles an onroad tap on the mici face.
    /// Wakes only from D-stop doze/sleep or P-sleep, resets that state's sleep timer from 0,
    /// prevents duplicate triggers on rapid taps, and never modifies driver-monitoring state.
    pub fn on_tap(&mut self, now: f64) -> bool {
        if !now.is_finite() || !self.prev.started || !self.prev.car_fresh {
            return false;
        }
        if self.prev.dm_level > 0
            || self.prev_gear == Gear::Reverse
            || self.prev.gear == Gear::Reverse
        {
            return false;
        }
        if self
            .shot
            .is_some_and(|sh| sh.scene == Scene::TouchWake && now - sh.start < sh.duration)
        {
            return false;
        }
        if !matches!(
            self.scene,
            Scene::Stop | Scene::Hold | Scene::TrafficLight | Scene::PassLook | Scene::Ready
        ) {
            return false;
        }
        let in_park_sleep = self.prev_gear == Gear::Park
            && self
                .park_since
                .is_some_and(|at| now - at >= PARK_SLEEP_AFTER - 1e-6);
        let in_stop_doze = self.prev_gear != Gear::Park
            && self.prev.standstill
            && self
                .motion
                .stopped_since
                .is_some_and(|at| (now - at) as f32 >= REST_AFTER);
        if !in_park_sleep && !in_stop_doze {
            return false;
        }
        if in_park_sleep {
            self.park_since = None;
        } else {
            self.motion.stopped_since = None;
        }
        self.motion.wake_at = None;
        self.pass.resleep_at = None;
        self.fire(now, Scene::TouchWake, true);
        true
    }

    fn index(scene: Scene) -> usize {
        Scene::ALL.iter().position(|s| *s == scene).unwrap_or(0)
    }

    fn fire(&mut self, now: f64, scene: Scene, force: bool) {
        let i = Self::index(scene);
        let last = self.fired.get(i).copied().unwrap_or(f64::NEG_INFINITY);
        if !force && now - last < RETRIGGER {
            return;
        }
        if let Some(shot) = self.shot {
            if now - shot.start < shot.duration && shot_rank(shot.scene) < shot_rank(scene) {
                return;
            }
        }
        if let Some(slot) = self.fired.get_mut(i) {
            *slot = now;
        }
        let (offset, duration) = shot_timing(scene);
        self.shot = Some(Shot {
            scene,
            start: now,
            offset,
            duration,
        });
    }

    /// An event bit is live while set and for `min` seconds after its rising edge.
    fn event_live(&mut self, now: f64, s: &Signals, bit: u32, min: f64) -> bool {
        let i = bit.trailing_zeros() as usize;
        if s.events.has(bit) && !self.prev.events.has(bit) {
            if let Some(slot) = self.event_since.get_mut(i) {
                *slot = now;
            }
        }
        let since = self
            .event_since
            .get(i)
            .copied()
            .unwrap_or(f64::NEG_INFINITY);
        s.events.has(bit) || now - since < min
    }

    pub fn step(&mut self, now: f64, signals: Signals) -> Output {
        let mut s = signals;
        s.sanitize();
        let invalid_clock = !now.is_finite();
        let now = if !invalid_clock {
            now
        } else {
            self.last.unwrap_or(0.0)
        };
        let reset = invalid_clock
            || self
                .last
                .is_some_and(|last| now < last || now - last > MAX_GAP);
        if reset {
            self.motion = MotionEdges::default();
            self.pass.reset(now);
            self.tunnel.reset(now);
            self.highlight = Highlight::None;
            self.gear.since = now;
            self.face_lost_since = None;
            self.park_since = None;
            self.park_signal_valid = false;
        }
        self.last = Some(now);
        let p = self.prev;
        self.edges(now, &s, &p);
        if reset {
            self.camera = CameraCue::Normal;
            self.cancel_speed();
        }

        // ---- continuous physics ----
        self.highlight = if s.started && s.car_fresh {
            self.highlight
                .next(f64::from(s.a_ego) * 3.6, f64::from(s.v_ego) * 3.6)
        } else {
            Highlight::None
        };
        let brake = self.highlight == Highlight::Brake;
        self.lead = lead_close(&s, self.lead);
        let alarm = if !s.started {
            None
        } else if s.events.has(Events::AEB) {
            Some(Scene::Aeb)
        } else if s.fcw || s.events.has(Events::FCW) {
            Some(Scene::Fcw)
        } else if brake && self.lead {
            Some(Scene::LeadBrake)
        } else if brake {
            Some(Scene::HardBrake)
        } else if self.highlight == Highlight::Accel {
            Some(Scene::HardAccel)
        } else {
            None
        };
        if alarm != self.alarm {
            // Only collision alarms have a release scene. End motion cues on the HUD edge.
            if let Some(old @ (Scene::Fcw | Scene::Aeb)) = self.alarm {
                if alarm.is_none() && s.started {
                    self.fire(now, old, true);
                }
            }
            if alarm.is_some_and(|a| self.alarm.is_none_or(|old| family(old) != family(a))) {
                self.alarm_start = now;
            }
            self.alarm = alarm;
        }

        // ---- driver monitoring ----
        if s.started && s.enabled && !s.face_detected && self.face_found {
            self.face_lost_since.get_or_insert(now);
        } else {
            self.face_lost_since = None;
        }
        let face_lost = self
            .face_lost_since
            .is_some_and(|since| now - since >= FACE_LOST);

        let fault = self.event_live(now, &s, Events::FAULT, 1.5);
        let device = self.event_live(now, &s, Events::DEVICE, 2.6);
        let steer_sat = self.event_live(now, &s, Events::STEER_SAT, 1.5);
        let unresp = self.event_live(now, &s, Events::UNRESP, 1.0);
        let resume = self.event_live(now, &s, Events::RESUME, 2.0);
        let stat_lead = self.event_live(now, &s, Events::STAT_LEAD, 2.0);
        let gas = s.events.has(Events::GAS_OVERRIDE);
        let steer_override = s.events.has(Events::STEER_OVERRIDE);
        let shot = self.shot.filter(|shot| {
            if now - shot.start >= shot.duration {
                return false;
            }
            // Driving info, warnings, DM and actual movement take precedence over wake shots.
            // Reverse also preempts TouchWake, while ParkWake keeps playing in Reverse at standstill
            // with the Reverse R badge and arrows shown from the first frame.
            if (matches!(
                shot.scene,
                Scene::GearP | Scene::GearD | Scene::TouchWake | Scene::Go | Scene::Wake
            ) && self.prev_gear == Gear::Reverse)
                || (shot.scene == Scene::TouchWake && !s.standstill)
                || (shot.scene == Scene::ParkWake && !s.standstill)
            {
                return false;
            }
            true
        });
        let gear = self.prev_gear;

        let mut timeline: Option<(f64, f64)> = None;
        let mut ordinary = false;
        let mut dm_look = false;
        let mut scene = if !s.started && !s.car_seen {
            Scene::Boot
        } else if !s.started {
            Scene::Sleep
        } else if let Some(alarm @ (Scene::Aeb | Scene::Fcw)) = alarm {
            timeline = Some((self.alarm_start, 0.0));
            alarm
        } else if let Some(shot) = shot.filter(|shot| is_p0_shot(shot.scene)) {
            {
                timeline = Some((shot.start, shot.offset));
                shot.scene
            }
        } else if s.critical {
            Scene::Takeover
        } else if fault {
            Scene::Fault
        } else if device {
            Scene::Device
        } else if s.calibration == Calibration::Invalid || s.events.has(Events::CALIB_INVALID) {
            Scene::CalibFail
        } else if steer_sat {
            Scene::SteerSat
        } else if s.lockout {
            Scene::Lockout
        } else if unresp || (s.dm_level >= 1 && !s.face_detected) {
            Scene::Unresp
        } else if s.dm_vision && s.dm_phone && (s.enabled || s.dm_level >= 1) {
            Scene::Phone
        } else if s.dm_vision && s.dm_level >= 1 {
            Scene::Distracted
        } else if !s.dm_vision && s.dm_level >= 1 {
            Scene::Hands
        } else if face_lost {
            Scene::DmLost
        } else if let Some(alarm) = alarm {
            timeline = Some((self.alarm_start, 0.0));
            alarm
        } else if let Some(shot) = shot {
            {
                timeline = Some((shot.start, shot.offset));
                shot.scene
            }
        } else if resume {
            Scene::Resume
        } else if stat_lead {
            Scene::StatLead
        } else {
            let scene = self.state_scene(&s, gear, gas, steer_override);
            // Speed numbers, turn signals, driver monitoring and a close lead keep the face.
            let clear = s.car_fresh && self.camera == CameraCue::Normal;
            ordinary = clear
                && match scene {
                    Scene::Cruise | Scene::Ready | Scene::Bsd | Scene::Stop | Scene::Hold => true,
                    Scene::TrafficLight => s.traffic != 2,
                    _ => false,
                };
            dm_look = clear && scene == Scene::DmLook;
            scene
        };
        let tunnel_eligible = s.car_fresh
            && self.camera == CameraCue::Normal
            && !self.lead
            && !s.lane_change
            && !s.left_blinker
            && !s.right_blinker
            && matches!(scene, Scene::Cruise | Scene::Ready);
        let tunnel = self.tunnel.step(now, &s, gear, tunnel_eligible);
        if let Some((t_scene, start, _)) = tunnel {
            timeline = Some((start, 0.0));
            scene = t_scene;
            ordinary = false;
            dm_look = false;
        }
        let pass = self
            .pass
            .step(now, &s, ordinary, dm_look, self.motion.stopped_since)
            .map(|(info, start)| {
                timeline = Some((start, 0.0));
                scene = Scene::PassLook;
                info
            });

        // Consume a preempted number. The camera target stays live, but its
        // animation must not restart when the warning (including its tail) ends.
        if scene != Scene::Speedup {
            self.cancel_speed();
            if s.camera_braking() && scene != Scene::Cam {
                self.camera = CameraCue::Corner;
            } else if self.camera == CameraCue::PendingReturn
                && matches!(
                    scene,
                    Scene::Cruise
                        | Scene::DmLook
                        | Scene::Lead
                        | Scene::Bsd
                        | Scene::BlinkOnly
                        | Scene::BlinkTurn
                )
            {
                self.camera = CameraCue::Returning;
                self.last_speed = s.v_cruise.round() as i32;
                self.speed_dir = 1;
                self.fire(now, Scene::Speedup, true);
                timeline = Some((now, shot_timing(Scene::Speedup).0));
                scene = Scene::Speedup;
            } else if self.camera == CameraCue::Returning {
                self.camera = CameraCue::Normal;
            }
        }

        // Only extend a visible look into plain cruising. Never replay the remainder
        // after another scene or an axis reaction has taken over.
        let mut overlays = self.overlays(now, scene, &s);
        let mut display = s;
        display.gear = gear;
        if scene == Scene::DmLook {
            self.dm_gaze = Some((s.pose_yaw, s.pose_pitch, s.steering_deg));
        } else if scene == Scene::Cruise
            && !reset
            && overlays.react.is_none()
            && now - self.scene_start < 1.0
        {
            if let Some((yaw, pitch, steer)) = self.dm_gaze {
                scene = Scene::DmLook;
                display.pose_yaw = yaw;
                display.pose_pitch = pitch;
                display.steering_deg = steer;
                overlays = self.overlays(now, scene, &s);
            }
        } else {
            self.dm_gaze = None;
        }

        if scene != self.scene || (reset && scene == Scene::DmLook) {
            self.scene_start = if scene == Scene::Cam
                && ((self.scene == Scene::Speedup && p.camera_braking())
                    || self.camera == CameraCue::Corner)
            {
                now - 3.3
            } else {
                now
            };
            self.scene = scene;
        }
        let t = match timeline {
            Some((start, offset)) => {
                let raw = now - start;
                let held = if alarm == Some(scene) {
                    raw.min(alarm_hold(scene))
                } else {
                    raw
                };
                held + offset
            }
            None => now - self.scene_start,
        };
        self.motion.update(now, scene, &s, &p, &mut overlays);
        overlays.resleep_age = self.pass.resleep_at.map(|at| (now - at) as f32);
        overlays.park_sleep_secs = if s.started && s.car_fresh && gear == Gear::Park {
            self.park_since.and_then(|at| {
                let over = (now - at) - PARK_SLEEP_AFTER;
                (over >= -1e-6).then_some(over.max(0.0) as f32)
            })
        } else {
            None
        };
        overlays.park_mood = if matches!(scene, Scene::GearP | Scene::GearD) {
            self.park_mood
        } else {
            ParkMood::Normal
        };
        overlays.tunnel_day = tunnel.is_some_and(|(_, _, is_day)| is_day);
        self.prev = s;
        Output {
            scene,
            t: t.clamp(0.0, 1.0e6) as f32,
            overlays,
            speed_dir: self.speed_dir,
            pass,
            signals: display,
        }
    }

    fn cancel_speed(&mut self) {
        self.shot = self.shot.filter(|shot| shot.scene != Scene::Speedup);
    }

    fn speed_edges(&mut self, now: f64, s: &Signals, p: &Signals) {
        let camera = s.camera_braking();
        let was_camera = p.camera_braking();
        let set = s.v_cruise.round();
        let prev_set = p.v_cruise.round();
        let valid = |v: f32| v > 1.0 && v < 250.0;
        let can_return = s.started
            && s.enabled
            && s.long_active
            && s.car_fresh
            && !s.standstill
            && s.gear == Gear::Drive
            && valid(s.v_cruise)
            && (s.source == Source::None
                || (s.source == Source::Hda && s.desired_speed == s.set_kph));

        if camera && !was_camera {
            self.cancel_speed();
            self.camera = CameraCue::Normal;
        } else if !camera && was_camera {
            self.cancel_speed();
            self.camera = if can_return && set > p.desired_speed.round() {
                CameraCue::PendingReturn
            } else {
                CameraCue::Normal
            };
            return;
        } else if matches!(self.camera, CameraCue::PendingReturn | CameraCue::Returning)
            && (!can_return || set != prev_set)
        {
            self.cancel_speed();
            self.camera = CameraCue::Normal;
        }
        if s.bump_braking() || s.school_braking() || self.camera == CameraCue::Corner {
            self.cancel_speed();
            return;
        }
        if !s.enabled || !p.enabled || !valid(s.v_cruise) || !valid(p.v_cruise) {
            self.cancel_speed();
            return;
        }
        // A moving HDA candidate alone must not trigger a speed animation.
        let (a, b) = if camera {
            if was_camera {
                (s.desired_speed.round(), p.desired_speed.round())
            } else if p.source == Source::Hda && p.desired_speed == p.set_kph {
                (s.desired_speed.round(), prev_set)
            } else {
                return;
            }
        } else {
            (set, prev_set)
        };
        if a != b {
            self.last_speed = a as i32;
            self.speed_dir = if a > b { 1 } else { -1 };
            self.fire(now, Scene::Speedup, true);
        }
    }

    /// Rising and falling edges that start one-shot reactions.
    fn edges(&mut self, now: f64, s: &Signals, p: &Signals) {
        if s.started && !p.started {
            self.face_found = false;
            self.fire(now, Scene::Wake, false);
        }
        if !s.started {
            self.shot = None;
            self.alarm = None;
            self.park_since = None;
            self.park_signal_valid = false;
            self.park_cycle_at = None;
            self.park_d_seen = false;
            self.park_question_fired = false;
            self.park_mood = ParkMood::Normal;
        }
        if !s.car_fresh || s.gear == Gear::Other {
            self.park_since = None;
            self.park_signal_valid = false;
            self.park_cycle_at = None;
            self.park_d_seen = false;
            self.park_question_fired = false;
            self.park_mood = ParkMood::Normal;
            if self.shot.is_some_and(|shot| {
                matches!(
                    shot.scene,
                    Scene::GearP | Scene::GearD | Scene::ParkWake | Scene::TouchWake
                )
            }) {
                self.shot = None;
            }
        }
        let raw_gear = if s.car_fresh { s.gear } else { Gear::Other };
        let gear = self.gear.step(now, raw_gear);
        if gear != self.prev_gear {
            let was_park_asleep = self.prev_gear == Gear::Park
                && self
                    .park_since
                    .is_some_and(|at| now - at >= PARK_SLEEP_AFTER - 1e-6);
            let was_in_park = self.prev_gear == Gear::Park && self.park_since.is_some();
            match gear {
                Gear::Drive => {
                    self.park_since = None;
                    if was_park_asleep && s.started && s.car_fresh {
                        self.park_mood = ParkMood::Normal;
                        self.fire(now, Scene::ParkWake, true);
                    } else if was_in_park
                        && s.started
                        && s.car_fresh
                        && self
                            .park_cycle_at
                            .is_some_and(|at| now - at < PARK_COOLDOWN)
                        && !self.park_question_fired
                    {
                        self.park_question_fired = true;
                        self.park_d_seen = true;
                        self.park_mood = ParkMood::Question;
                        self.fire(now, Scene::GearD, true);
                    } else if s.started && s.car_fresh {
                        if was_in_park {
                            self.park_d_seen = true;
                        }
                        self.park_mood = ParkMood::Normal;
                        self.fire(now, Scene::GearD, false);
                    }
                }
                Gear::Reverse => {
                    self.park_since = None;
                    self.park_mood = ParkMood::Normal;
                    if was_park_asleep && s.started && s.car_fresh {
                        self.fire(now, Scene::ParkWake, true);
                    } else if self.shot.is_some_and(|shot| {
                        matches!(
                            shot.scene,
                            Scene::GearP
                                | Scene::GearD
                                | Scene::TouchWake
                                | Scene::Go
                                | Scene::Wake
                        )
                    }) {
                        self.shot = None;
                    }
                }
                Gear::Park
                    if matches!(self.prev_gear, Gear::Drive | Gear::Reverse)
                        && self.park_signal_valid =>
                {
                    if s.started && s.car_fresh {
                        self.park_since = Some(now);
                        if self
                            .park_happy_at
                            .is_none_or(|at| now - at >= PARK_COOLDOWN - 1e-6)
                        {
                            self.park_happy_at = Some(now);
                            self.park_cycle_at = Some(now);
                            self.park_d_seen = false;
                            self.park_question_fired = false;
                            self.park_mood = ParkMood::Happy;
                            self.fire(now, Scene::GearP, true);
                        } else if self
                            .park_cycle_at
                            .is_some_and(|at| now - at < PARK_COOLDOWN)
                            && self.park_d_seen
                        {
                            self.park_mood = ParkMood::MildSmile;
                            self.fire(now, Scene::GearP, true);
                        } else {
                            self.park_mood = ParkMood::Normal;
                            self.fire(now, Scene::GearP, false);
                        }
                    } else {
                        self.park_since = None;
                    }
                }
                Gear::Park => {
                    // Initial Park or post-dropout recovery: start continuous Park timer, no `> <`.
                    if s.started && s.car_fresh {
                        self.park_since = Some(now);
                    }
                }
                _ => {
                    self.park_since = None;
                }
            }
            self.prev_gear = gear;
        }
        // Sustained Neutral (>= GEAR_D_HOLD) while parked wakes from Park sleep and stops Park timer,
        // without making Neutral a stable gear (preserving GearFilter's R->N hold behaviour).
        if gear == Gear::Park
            && s.gear == Gear::Neutral
            && now - self.gear.since >= GEAR_D_HOLD - 1e-6
        {
            let was_park_asleep = self
                .park_since
                .is_some_and(|at| now - at >= PARK_SLEEP_AFTER - 1e-6);
            self.park_since = None;
            if was_park_asleep && s.started && s.car_fresh {
                self.park_mood = ParkMood::Normal;
                self.fire(now, Scene::ParkWake, true);
            }
        }
        if s.started
            && s.car_fresh
            && matches!(gear, Gear::Drive | Gear::Reverse)
            && matches!(s.gear, Gear::Drive | Gear::Reverse)
        {
            self.park_signal_valid = true;
        }
        // Maintain continuous Park timer; pause during TouchWake so it restarts at 0s on normal return.
        let touch_wake_active = self
            .shot
            .is_some_and(|sh| sh.scene == Scene::TouchWake && now - sh.start < sh.duration);
        if touch_wake_active {
            self.park_since = None;
        } else if s.started && s.car_fresh && gear == Gear::Park && s.gear == Gear::Park {
            self.park_since.get_or_insert(now);
        } else if !s.started || !s.car_fresh || gear != Gear::Park || s.gear == Gear::Other {
            self.park_since = None;
        }
        if s.enabled && !p.enabled {
            self.fire(now, Scene::Engage, false);
        }
        // one axis switching while engaged both before and after (enable/disable has its own scenes)
        if s.enabled && p.enabled {
            if s.lat_active != p.lat_active {
                let r = if s.lat_active {
                    React::LatOn
                } else {
                    React::LatOff
                };
                self.react = Some((r, now));
            } else if s.long_active != p.long_active {
                let r = if s.long_active {
                    React::LongOn
                } else {
                    React::LongOff
                };
                self.react = Some((r, now));
            }
        }
        if !s.enabled && p.enabled && !s.critical {
            self.fire(now, Scene::Disengage, false);
        }
        if s.started
            && !s.standstill
            && p.standstill
            && gear != Gear::Reverse
            && s.gear != Gear::Reverse
            && !(s.enabled && p.enabled && s.long_active && !p.long_active)
        {
            self.fire(now, Scene::Go, false);
        }
        self.speed_edges(now, s, p);
        if s.started && s.face_detected && !self.face_found {
            if !p.face_detected {
                self.fire(now, Scene::DmFound, false);
            }
            self.face_found = true;
        }
        if s.egpu_active && !p.egpu_active {
            self.fire(now, Scene::EgpuOn, false);
        }
        if s.egpu_failed && !p.egpu_failed {
            self.egpu_failed_at = Some(now);
            self.fire(now, Scene::EgpuFail, false);
        }
        if s.refuse_sound && !p.refuse_sound {
            let hold = s.brake_hold || s.events.has(Events::BRAKE_HOLD_NO_ENTRY);
            let scene = if hold {
                Scene::HoldRefuse
            } else {
                Scene::NoEngage
            };
            self.fire(now, scene, false);
        }
        for (bit, scene) in [
            (Events::IMPACT, Scene::Impact),
            (Events::CUTIN, Scene::Cutin),
            (Events::LANE_BLOCKED, Scene::LaneBlocked),
            (Events::LDW, Scene::Ldw),
            (Events::PERSONALITY, Scene::Personality),
            (Events::BOOKMARK, Scene::Bookmark),
        ] {
            if s.events.has(bit) && !p.events.has(bit) {
                self.fire(now, scene, false);
            }
        }
    }

    /// P3/P4: what the car is doing when nothing more urgent is up.
    fn state_scene(&self, s: &Signals, gear: Gear, gas: bool, steer_override: bool) -> Scene {
        let navigating = |source: Source| s.enabled && s.source == source;
        if gear == Gear::Reverse {
            Scene::GearR
        } else if s.left_blinker && s.right_blinker {
            Scene::Hazard
        } else if s.egpu_present && s.egpu_loading && gear == Gear::Park {
            Scene::PEgpu
        } else if s.egpu_present && s.egpu_loading {
            Scene::EgpuLoading
        } else if !self.face_found && !s.face_detected {
            Scene::DmSearch
        } else if navigating(Source::Atc) || (s.enabled && s.atc_active) {
            Scene::Atc
        } else if s.curve_braking() {
            Scene::Curve
        } else if s.camera_braking() {
            Scene::Cam
        } else if s.bump_braking() {
            Scene::Bump
        } else if s.school_braking() {
            Scene::School
        } else if self.lead && !s.standstill {
            Scene::Lead
        } else if s.standstill && (s.brake_hold || s.events.has(Events::BRAKE_HOLD)) {
            Scene::Hold
        } else if s.standstill && matches!(s.traffic, 1 | 2) {
            Scene::TrafficLight
        } else if s.standstill {
            Scene::Stop
        } else if s.lane_change {
            Scene::Lane
        } else if (s.left_blinker || s.right_blinker) && s.steering_deg.abs() >= 45.0 {
            Scene::BlinkTurn
        } else if s.left_blinker || s.right_blinker {
            Scene::BlinkOnly
        } else if s.enabled && gas {
            // The pedal event also fires while disengaged. Engagement, not longActive, is the gate:
            // the pedal itself drops longActive until it is released.
            Scene::GasOverride
        } else if steer_override {
            Scene::SteerOverride
        } else if s.enabled && s.dm_pose {
            Scene::DmLook
        } else if s.enabled && (s.left_blindspot || s.right_blindspot) {
            Scene::Bsd
        } else if s.enabled {
            Scene::Cruise
        } else if s.events.has(Events::REBOOT) {
            Scene::RebootReq
        } else if s.calibration == Calibration::Uncalibrated {
            Scene::Calib
        } else if s.calibration == Calibration::Recalibrating {
            Scene::Recalib
        } else {
            Scene::Ready
        }
    }

    fn overlays(&self, now: f64, scene: Scene, s: &Signals) -> Overlays {
        let corner_scene = scene.engaged_scene()
            && !matches!(
                scene,
                Scene::Takeover | Scene::Hands | Scene::SteerSat | Scene::Unresp
            );
        let corner = if s.camera_braking() || s.bump_braking() || s.school_braking() {
            Corner::Speed { slowing: true }
        } else if !corner_scene || !s.enabled {
            Corner::None
        } else if s.long_active
            && matches!(s.source, Source::Bump | Source::School)
            && !(2.0..250.0).contains(&s.v_cruise)
        {
            Corner::None
        } else if s.long_active {
            Corner::Speed {
                slowing: match s.source {
                    Source::Hda | Source::Bump | Source::School | Source::None => false,
                    _ => s.desired_speed > 0.0 && s.desired_speed < s.v_cruise - 0.5,
                },
            }
        } else if s.lat_active {
            Corner::Dash
        } else {
            Corner::None
        };
        let arrows = scene.engaged_scene()
            && !matches!(
                scene,
                Scene::Lane | Scene::BlinkOnly | Scene::BlinkTurn | Scene::Hazard
            );
        let blinker = match (arrows, s.left_blinker, s.right_blinker) {
            (true, true, false) => -1,
            (true, false, true) => 1,
            _ => 0,
        };
        let badge = if s.egpu_failed {
            if self.egpu_failed_at.is_some_and(|at| now - at < 2.6) {
                Badge::Error
            } else {
                Badge::Internal
            }
        } else if s.egpu_active {
            Badge::Active
        } else if s.egpu_present {
            Badge::Loading
        } else {
            Badge::Hidden
        };
        Overlays {
            bsd_left: s.started && s.left_blindspot,
            bsd_right: s.started && s.right_blindspot,
            blinker,
            wifi: s.wifi,
            corner,
            eye_on: s.lat_active,
            rolling_speed: (scene == Scene::Speedup).then_some(self.last_speed),
            badge,
            react: self
                .react
                .map(|(r, at)| (r, (now - at) as f32))
                .filter(|(_, age)| (0.0..REACT_SECS).contains(age)),
            ..Overlays::default()
        }
    }
}
