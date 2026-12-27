//! Pure state machine: (Signals, now) → which scene the face plays, how far into it, and the
//! always-on overlays. No drawing and no messaging, so every rule here is unit tested on its own.
use super::{
    bump::BumpWatch,
    mood::{DriveMood, DriveMoodTracker},
    pass::{
        pass_duration, PassMode, PassTracker, CALM_STRAIGHT_SECS, DM_LOOK_GRACE_SECS,
        PASS_COOLDOWN_SECS, RESLEEP_GLYPHS,
    },
    scene::{Layer, Scene},
    signals::{Calibration, Events, Gear, Signals, Source, Wifi},
    toll::TollWatch,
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
pub(crate) const MAX_GAP: f64 = 1.0;
pub const REST_AFTER: f32 = 20.0;
/// Cooldown for the `> <` happy park expression and window for `? ?` / mild-smile re-entry.
pub const PARK_COOLDOWN: f64 = 60.0;
/// Continuous Park duration before entering Park sleep (separate from D-stop 20 s doze / 34.2 s zzz).
pub const PARK_SLEEP_AFTER: f64 = 30.0;
/// 3+ taps within this window trigger the tickle (`> <`) reaction.
pub const TICKLE_WINDOW_SECS: f64 = 2.0;
/// Smooth return tail after releasing a petting long-press.
pub const PET_RELEASE_TAIL_SECS: f64 = 0.35;
/// Hold a falling ultrasonic level through a blink, including all-clear.
pub const PARK_PROX_HOLD_SECS: f64 = 0.65;
/// Continuous onroad driving interval (30 min = 1800 s) for the driving refresher.
pub const DRIVE_BREAK_INTERVAL_SECS: f64 = 1800.0;
/// Continuous gaze-at-device duration required to trigger eye-contact reaction.
pub const GAZE_HOLD_SECS: f64 = 0.8;
/// Continuous look-away duration required to re-arm a seat's edge trigger.
pub const GAZE_AWAY_SECS: f64 = 0.5;
/// Eye-contact cooldowns (s): driver 60 s, passenger/both 25 s.
pub const GAZE_DRIVER_COOLDOWN_SECS: f64 = 60.0;
pub const GAZE_PASSENGER_COOLDOWN_SECS: f64 = 25.0;
pub const GAZE_BOTH_COOLDOWN_SECS: f64 = 25.0;
/// A startup greeting that could not start this long after ignition (a warning, Reverse) is dropped.
pub const GREETING_WAIT_SECS: f64 = 10.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TapReactKind {
    #[default]
    Wink,
    Smile,
    Wow,
    Tilt,
    Blink,
    Shy,
}

impl TapReactKind {
    pub const ALL: [Self; 6] = [
        Self::Wink,
        Self::Smile,
        Self::Wow,
        Self::Tilt,
        Self::Blink,
        Self::Shy,
    ];

    pub const fn duration(self) -> f64 {
        match self {
            Self::Wink | Self::Wow => 1.6,
            Self::Smile => 1.9,
            Self::Tilt | Self::Shy => 2.0,
            Self::Blink => 1.5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum GreetingKind {
    Morning,
    #[default]
    Noon,
    Evening,
    Night,
    Arrival,
}

impl GreetingKind {
    /// 4 time-of-day periods: Morning 06~10, Noon 10~17, Evening 17~21, Night 21~06.
    pub const fn from_hour(hour: u8) -> Self {
        match hour % 24 {
            6..=9 => Self::Morning,
            10..=16 => Self::Noon,
            17..=20 => Self::Evening,
            _ => Self::Night,
        }
    }

    pub const fn duration(self) -> f64 {
        match self {
            Self::Morning | Self::Evening => 3.0,
            Self::Noon => 2.4,
            Self::Night => 3.5,
            Self::Arrival => 4.8,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SeatGazeVariant {
    #[default]
    Smile,
    Wink,
    Tilt,
    DoubleBlink,
}

impl SeatGazeVariant {
    pub const ALL: [Self; 4] = [Self::Smile, Self::Wink, Self::Tilt, Self::DoubleBlink];

    pub const fn duration(self) -> f64 {
        match self {
            Self::Smile | Self::Wink => 1.9,
            Self::Tilt | Self::DoubleBlink => 2.1,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GazeReactKind {
    Driver(SeatGazeVariant),
    Passenger(SeatGazeVariant),
    BothAlternate,
    BothShy,
    BothBlink,
}

impl Default for GazeReactKind {
    fn default() -> Self {
        Self::Driver(SeatGazeVariant::Smile)
    }
}

impl GazeReactKind {
    pub const BOTH: [Self; 3] = [Self::BothAlternate, Self::BothShy, Self::BothBlink];

    pub const fn duration(self) -> f64 {
        match self {
            Self::Driver(v) | Self::Passenger(v) => v.duration(),
            Self::BothBlink => 1.9,
            Self::BothAlternate => 3.2,
            Self::BothShy => 3.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DriveBreakKind {
    #[default]
    Yawn,
    Cheer,
}

impl DriveBreakKind {
    pub const fn duration(self) -> f64 {
        match self {
            Self::Yawn => 3.4,
            Self::Cheer => 2.8,
        }
    }
}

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
}

impl Badge {
    pub fn shown(s: &Signals) -> Self {
        Self::from_status(s.egpu_present, s.egpu_loading, s.egpu_active, s.egpu_failed)
    }

    pub fn from_status(present: bool, loading: bool, active: bool, failed: bool) -> Self {
        if !present {
            Self::Hidden
        } else if failed {
            Self::Error
        } else if active && !loading {
            Self::Active
        } else {
            Self::Loading
        }
    }
}

/// The look at a car in one blind spot. Each new car gets the next one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum BsdLook {
    /// The steady watch.
    #[default]
    Watch,
    /// Glances to the side with checks ahead between them.
    Glance,
    /// Level lids and a question mark.
    Doubt,
}

impl BsdLook {
    pub const fn next(self) -> Self {
        match self {
            Self::Watch => Self::Glance,
            Self::Glance => Self::Doubt,
            Self::Doubt => Self::Watch,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Overlays {
    pub bsd_left: bool,
    pub bsd_right: bool,
    /// Seconds the blind spots have been as they are: the one side taken, or both at once.
    pub bsd_age: f32,
    /// How the face looks at a car on one side only.
    pub bsd_look: BsdLook,
    /// Blinker arrows while an engaged scene plays: -1 left, 1 right.
    pub blinker: i8,
    /// Direction captured at the start of a lane manoeuvre or blocked warning.
    pub lane_side: i8,
    pub wifi: Wifi,
    pub corner: Corner,
    /// Eye colour follows latActive (driving mode colour) / off (warm white).
    pub eye_on: bool,
    pub badge: Badge,
    /// A short reaction to lateral or longitudinal control alone switching on or off while engaged,
    /// with its age in seconds.
    pub react: Option<(React, f32)>,
    pub rolling_speed: Option<i32>,
    /// Steadied set and target speeds; without a director the signals are rounded as they are.
    pub set_kph: Option<i32>,
    pub target_kph: Option<i32>,
    /// Current braking curve, independent of both the pass speed and the driver's hand.
    pub camera_countdown: Option<i32>,
    pub focus: bool,
    pub acquire: f32,
    pub depart: f32,
    /// Seconds since lead departure was detected while stopped (`0.0..1.7`).
    pub depart_age: Option<f32>,
    /// Normalized lateral offset (`-1.0..=1.0`) of the lead car inside the gap band.
    /// Populated once the gap-band publisher signal is wired.
    pub gap_band_lead_lat: f32,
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
    /// Debounced tunnel occupancy from `TunnelState` (`naviTunnel`, 0.25 s debounce).
    pub in_tunnel: bool,
    /// Seconds since a dim exit brightened. Immediate daytime exits use the normal envelope.
    pub tunnel_upgrade_age: Option<f32>,
    /// Active single-tap random reaction variant (`Scene::TapReact`).
    pub tap_react: TapReactKind,
    /// Active 24h startup greeting period (`Scene::Greeting`).
    pub greeting: GreetingKind,
    /// Drive mood captured when `GreetingKind::Arrival` starts.
    pub arrival_mood: DriveMood,
    /// One-shot top-centre tollgate icon (`0x4A3 TollExist == 1`, ~3 s).
    pub toll_icon: bool,
    /// Briefly retain the warning expression while the gauge follows live input.
    pub held_dm_level: u8,
    /// Active DM eye-contact reaction variant (`Scene::GazeMatch`).
    pub gaze_react: GazeReactKind,
    /// Active 30-minute driving refresher variant (`Scene::DriveBreak`).
    pub drive_break: DriveBreakKind,
    /// Cumulative onroad driving minutes shown in `Scene::DriveBreak` caption (30, 60, 90, ...).
    pub drive_break_mins: u16,
    /// Active parking ultrasonic proximity level `1..=3` (`Scene::ParkProximity`).
    pub park_prox_level: u8,
    /// True while the petting long-press is actively held (`Scene::Pet`).
    pub pet_active: bool,
    /// Seconds since the car went over a speed bump, while the face still bounces from it.
    pub bump_jolt: Option<f32>,
    /// Seconds into the one cheer after a section ends, once its number is back in the corner.
    pub section_cheer: Option<f32>,
    /// The frame a running cheer was cut short: its blush and sparkles go at once.
    pub section_cheer_cut: bool,
    /// Seconds inside the current section, on its own clock (other scenes do not restart it).
    pub section_age: Option<f32>,
}

impl Overlays {
    /// Whether the blind-spot look has the whole face, on a free road or behind a car.
    pub(crate) fn shows_bsd_look(&self, scene: Scene, enabled: bool) -> bool {
        scene == Scene::Bsd
            || (scene == Scene::Lead && enabled && self.blinker == 0 && self.acquire == 0.0)
    }
}

/// How long the cheer after a section plays.
pub const SECTION_CHEER_SECS: f32 = 1.6;
/// How long a section end waits for carrot-man to drop the section's HDA target.
const SECTION_END_GRACE: f64 = 0.5;
/// A section end that cannot cheer within this long (a warning, a new slowdown) is forgotten.
const SECTION_CHEER_WAIT: f64 = 10.0;
/// How long the number takes to glide from the centre back into the corner (`F::Nm` spring
/// 18 / 0.95 from 1 to under 0.05 takes about 1.1 s), so the cheer starts after it has landed.
pub const NUMBER_LAND_SECS: f64 = 1.4;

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
    /// Drawn on every scene entry from the log-seeded generator: the idle loops (glances, eye styles,
    /// section looks) start in a different order each time, yet replay identically from the same log.
    pub variety: u32,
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
pub enum Highlight {
    #[default]
    None,
    Accel,
    Brake,
}

impl Highlight {
    pub fn next(self, accel_kph_s: f64, speed_kph: f64) -> Self {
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

/// A raw flag that has to last before it counts, and has to be gone as long before it stops.
#[derive(Clone, Copy, Debug, Default)]
struct Debounce {
    on: bool,
    since: Option<f64>,
}

impl Debounce {
    fn step(&mut self, now: f64, raw: bool, rise: f64, fall: f64) -> bool {
        if raw == self.on {
            self.since = None;
        } else if now - *self.since.get_or_insert(now) >= if raw { rise } else { fall } - 1e-6 {
            self.set(raw);
        }
        self.on
    }

    fn set(&mut self, on: bool) {
        *self = Self { on, since: None };
    }
}

/// How long a driver-monitoring flag must last before it shows, and be gone before it leaves.
/// Warnings (`dm_level` 1 and up) never wait.
const DM_RISE: f64 = 0.3;
const DM_FALL: f64 = 0.7;
/// The brake hold lets go before the car rolls.
const HOLD_FALL: f64 = 0.3;
/// The radar jumps between two cars at the edge of "close".
const LEAD_FALL: f64 = 0.3;
/// A target missing for less than this is the same slowdown.
const RELEASE_HOLD: f64 = 0.3;
/// Braking hard enough behind a car to breathe out afterwards.
const RELIEF_ACCEL: f32 = -3.5;
const RELIEF_BRAKE_SECS: f64 = 0.5;
const RELIEF_SPEED_DROP: f32 = 15.0 / 3.6;
/// Slowing harder than this after the alarm ended is still the same braking.
const RELIEF_RESIDUAL_ACCEL: f32 = -1.0;
/// How long the braking must be over before the breath.
const RELIEF_SETTLE: f64 = 0.7;
/// How long another limit must stand before it counts in the middle of a slowdown.
const LIMIT_SETTLE: f64 = 0.1;
/// How long a camera that stays in sight after its slowdown ended still counts as announced.
const RETURN_WAIT: f64 = 2.0;

/// Timeline of each one-shot: (start offset into the mockup timeline, duration).
pub const fn shot_timing(scene: Scene) -> (f64, f64) {
    match scene {
        Scene::Wake => (0.0, 3.4),
        Scene::EgpuOn => (0.7, 1.9),
        Scene::EgpuFail => (0.0, 4.6),
        Scene::GearP => (0.0, 2.2),
        Scene::GearD => (1.0, 2.4),
        Scene::ParkWake => (0.0, 2.6),
        Scene::TouchWake => (0.0, 2.1),
        Scene::Tickle => (0.0, 2.5),
        Scene::ParkClear => (0.0, 2.4),
        Scene::Engage => (1.1, 1.3),
        Scene::Disengage => (1.0, 1.9),
        Scene::Speedup => (0.5, SPEED_LANDED),
        Scene::Go => (0.0, 1.2),
        Scene::Cutin | Scene::Ldw | Scene::Personality | Scene::Bookmark => (0.0, 2.0),
        Scene::LaneBlocked | Scene::NoEngage => (0.0, 2.4),
        Scene::DmFound => (1.0, 1.8),
        Scene::HoldRefuse => (1.5, 1.9),
        Scene::Impact => (0.0, 3.6),
        // "휴~": the breath at the end of the FCW / AEB timelines, and on its own
        Scene::BrakeRelief => (0.0, 1.6),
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
        Scene::Impact => 1,
        Scene::HoldRefuse | Scene::NoEngage => 2,
        Scene::Cutin | Scene::Ldw | Scene::LaneBlocked => 3,
        // A speed change gives way to warnings, refusals and control switching, not to notices.
        Scene::Engage | Scene::Disengage | Scene::EgpuFail | Scene::Speedup => 5,
        Scene::ParkWake => 7,
        Scene::TouchWake => 8,
        Scene::ParkClear | Scene::BrakeRelief => 4,
        Scene::Tickle => 8,
        Scene::TapReact => 9,
        Scene::GazeMatch => 10,
        Scene::DriveBreak => 11,
        _ => 6,
    }
}

/// One-shots that only tell something. A speed change on its way to the corner outranks them.
const fn is_notice(scene: Scene) -> bool {
    matches!(
        scene,
        Scene::Personality
            | Scene::Bookmark
            | Scene::Go
            | Scene::DmFound
            | Scene::EgpuOn
            | Scene::GearP
            | Scene::GearD
            | Scene::Wake
    )
}

/// How long a new speed stays in the centre before it leaves for the corner.
pub const SPEED_LANDED: f64 = 3.3;
/// How long a bump or school zone shows its number when its scene starts.
pub const SIGN_LANDED: f64 = 2.4;
/// Keep the number fully raised between steps without replaying its entrance.
const COUNTDOWN_HOLD: f64 = 2.0;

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

/// Running up to the lead: under 4 s to contact.
pub(crate) fn lead_closing(s: &Signals) -> bool {
    s.lead && s.lead_v < -0.5 && s.lead_d / -s.lead_v < 4.0
}

/// One braking from its first alarm until the car has settled, whatever alarms it went through.
#[derive(Clone, Copy, Debug)]
struct BrakeEpisode {
    start: f64,
    end: f64,
    v_start: f32,
    v_end: f32,
    a_min: f32,
    /// A car ahead was seen while braking.
    lead: bool,
    /// FCW or AEB was raised.
    collision: bool,
}

impl BrakeEpisode {
    fn new(now: f64, s: &Signals) -> Self {
        Self {
            start: now,
            end: now,
            v_start: s.v_ego,
            v_end: s.v_ego,
            a_min: s.a_ego,
            lead: false,
            collision: false,
        }
    }

    fn earns_relief(&self) -> bool {
        self.collision
            || (self.lead
                && self.a_min <= RELIEF_ACCEL
                && self.end - self.start >= RELIEF_BRAKE_SECS
                && self.v_start - self.v_end >= RELIEF_SPEED_DROP)
    }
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
            if scene != Scene::Go {
                self.depart_at = None;
                self.departure_seen = false;
            }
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
        ov.depart_age = self.depart_at.and_then(|at| {
            let age = (now - at) as f32;
            (0.0..1.7).contains(&age).then_some(age)
        });
    }
}

/// Debounce gate for `Scene::GapBand`: requires 1.0 s of continuous gap-band condition before
/// turning on (prevents eye-shape chatter on brief fluctuations) and turns off immediately.
#[derive(Clone, Copy, Debug, Default)]
pub struct GapBandGate {
    hold: Debounce,
    pub active: bool,
}

impl GapBandGate {
    /// Continuous active duration required before switching to the rounded gap-band eyes.
    pub const ON_DEBOUNCE_SECS: f64 = 1.0;
    /// Immediate release when the gap-band condition ends.
    pub const OFF_DEBOUNCE_SECS: f64 = 0.0;

    pub fn step(&mut self, now: f64, want: bool) -> bool {
        self.active =
            self.hold
                .step(now, want, Self::ON_DEBOUNCE_SECS, Self::OFF_DEBOUNCE_SECS);
        self.active
    }

    pub fn reset(&mut self) {
        self.hold.set(false);
        self.active = false;
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CameraCue {
    Normal,
    Corner,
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
    upgraded_at: Option<f64>,
    start: f64,
    duration: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct TunnelState {
    armed: bool,
    raw: bool,
    since: f64,
    in_tunnel: bool,
    // Time-stamped samples cover half a second even if the renderer runs faster than 20 Hz.
    light_history: [Option<(f64, f32)>; 16],
    next_light: usize,
    last_rise: Option<f64>,
    outdoor_light: Option<f32>,
    last_light_t: Option<f64>,
    active: Option<TunnelCue>,
}

impl TunnelState {
    fn bright_exit(&mut self, now: f64, light: f32) -> bool {
        if !(0.0..=100.0).contains(&light) {
            return false;
        }
        // Pick the most recent sample at least 0.5 s old. Never bridge a sensor outage.
        let len = self.light_history.len();
        let last = self.light_history[(self.next_light + len - 1) % len];
        if last.is_none_or(|(at, _)| now - at >= 0.04) {
            self.light_history[self.next_light] = Some((now, light));
            self.next_light = (self.next_light + 1) % len;
        }
        let baseline = (0..len)
            .filter_map(|i| self.light_history[(self.next_light + len - 1 - i) % len])
            .find(|(at, _)| now - at >= 0.5 - 1e-6);
        if baseline.is_some_and(|(at, old)| now - at <= 0.6 && light - old >= 2.0) {
            self.last_rise = Some(now);
        }
        light >= 96.0 && self.last_rise.is_some_and(|at| now - at <= 2.0 + 1e-6)
    }

    fn reset(&mut self, now: f64) {
        *self = Self {
            since: now,
            ..Self::default()
        };
    }

    fn step(&mut self, now: f64, s: &Signals, gear: Gear, eligible: bool) -> Option<TunnelCue> {
        if !s.started || !s.car_fresh {
            self.reset(now);
            return None;
        }
        let bright_exit = self.bright_exit(now, s.light_sensor);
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
                    self.active = Some(TunnelCue {
                        kind: TunnelKind::Entry,
                        is_day,
                        upgraded_at: None,
                        start: now,
                        duration: if is_day {
                            TUNNEL_DAY_ENTRY_DUR
                        } else {
                            TUNNEL_NIGHT_ENTRY_DUR
                        },
                    });
                } else {
                    let is_day = bright_exit;
                    self.active = Some(TunnelCue {
                        kind: TunnelKind::Exit,
                        is_day,
                        upgraded_at: None,
                        start: now,
                        duration: if is_day {
                            TUNNEL_DAY_EXIT_DUR
                        } else {
                            TUNNEL_NIGHT_EXIT_DUR
                        },
                    });
                }
            } else {
                self.active = None;
            }
        }
        // Upgrade in place so the exit animation keeps its original phase.
        if let Some(cue) = self.active.as_mut() {
            if cue.kind == TunnelKind::Exit
                && !cue.is_day
                && !self.raw
                && now - cue.start <= 0.8 + 1e-6
                && bright_exit
            {
                cue.is_day = true;
                cue.upgraded_at = Some(now);
                cue.duration = TUNNEL_DAY_EXIT_DUR;
            }
        }
        self.active = self
            .active
            .filter(|cue| now - cue.start < cue.duration && gear == Gear::Drive && !s.standstill);
        if !eligible {
            return None;
        }
        self.active
    }
}

/// Parking ultrasonic (`0x165`) proximity state with 0.65 s flicker hold on decreases.
#[derive(Clone, Copy, Debug, Default)]
struct ParkProxState {
    thresholds: [Debounce; 3],
}

impl ParkProxState {
    fn active(&self) -> bool {
        self.thresholds[0].on
    }

    fn reset(&mut self) {
        *self = Self::default();
    }

    /// Returns `(active_level, cleared_with_relief)`.
    fn step(&mut self, now: f64, s: &Signals) -> (u8, bool) {
        if !s.started || !s.car_fresh {
            self.reset();
            return (0, false);
        }
        let level = match s.parking_proximity {
            level @ 1..=3 => level,
            5 => 0,
            _ => {
                // Sensor off, timeout or unknown: no hold and no relief.
                self.reset();
                return (0, false);
            }
        };
        // SPAS1 blinks 580 ms on / 420 ms off. A second zone can keep the
        // maximum at 1 or 2 in the off phase. Hold each threshold separately
        // so a drop to 2 cannot count towards the all-clear timeout.
        let was_active = self.active();
        let mut shown = 0;
        for (i, threshold) in self.thresholds.iter_mut().enumerate() {
            if threshold.step(now, usize::from(level) > i, 0.0, PARK_PROX_HOLD_SECS) {
                shown += 1;
            }
        }
        (shown, was_active && shown == 0)
    }
}

/// Per-seat gaze hold, look-away re-arming (edge trigger), and cooldown.
#[derive(Clone, Copy, Debug)]
struct SeatGazeTracker {
    looking_since: Option<f64>,
    away_since: Option<f64>,
    armed: bool,
    last_fired: f64,
}

impl Default for SeatGazeTracker {
    fn default() -> Self {
        Self {
            looking_since: None,
            away_since: None,
            armed: true,
            last_fired: f64::NEG_INFINITY,
        }
    }
}

impl SeatGazeTracker {
    fn reset_hold(&mut self) {
        self.looking_since = None;
    }

    /// Updates continuous hold and look-away timers. Returns true if currently held >= 0.8 s.
    fn update(&mut self, now: f64, looking: bool) -> bool {
        if looking {
            self.away_since = None;
            let since = *self.looking_since.get_or_insert(now);
            now - since >= GAZE_HOLD_SECS - 1e-6
        } else {
            self.looking_since = None;
            if !self.armed {
                let since = *self.away_since.get_or_insert(now);
                if now - since >= GAZE_AWAY_SECS - 1e-6 {
                    self.armed = true;
                    self.away_since = None;
                }
            }
            false
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct GazeState {
    driver: SeatGazeTracker,
    passenger: SeatGazeTracker,
    last_both_fired: f64,
    last_both_kind: Option<GazeReactKind>,
    last_driver_variant: Option<SeatGazeVariant>,
    last_passenger_variant: Option<SeatGazeVariant>,
    /// The scene the reaction was laid over.
    over: Scene,
}

impl Default for GazeState {
    fn default() -> Self {
        Self {
            driver: SeatGazeTracker::default(),
            passenger: SeatGazeTracker::default(),
            last_both_fired: f64::NEG_INFINITY,
            last_both_kind: None,
            last_driver_variant: None,
            last_passenger_variant: None,
            over: Scene::Cruise,
        }
    }
}

impl GazeState {
    fn reset_holds(&mut self) {
        self.driver.reset_hold();
        self.passenger.reset_hold();
    }
}

#[derive(Clone, Copy, Debug)]
struct DriveBreakState {
    onroad_secs: f64,
    next_milestone: u16,
    pending_mins: Option<u16>,
    last_kind: Option<DriveBreakKind>,
    last_t: Option<f64>,
}

impl Default for DriveBreakState {
    fn default() -> Self {
        Self {
            onroad_secs: 0.0,
            next_milestone: 1,
            pending_mins: None,
            last_kind: None,
            last_t: None,
        }
    }
}

impl DriveBreakState {
    fn reset(&mut self) {
        self.onroad_secs = 0.0;
        self.next_milestone = 1;
        self.pending_mins = None;
        self.last_t = None;
    }

    fn accumulate(&mut self, now: f64, active: bool) {
        if !now.is_finite() {
            return;
        }
        let dt = match self.last_t {
            Some(prev) if now >= prev && now - prev <= MAX_GAP => now - prev,
            _ => 0.0,
        };
        self.last_t = Some(now);
        if !active || dt <= 0.0 {
            return;
        }
        self.onroad_secs += dt;
        while self.onroad_secs >= f64::from(self.next_milestone) * DRIVE_BREAK_INTERVAL_SECS - 1e-6
        {
            self.pending_mins = Some(self.next_milestone.saturating_mul(30));
            self.next_milestone = self.next_milestone.saturating_add(1);
        }
    }
}

/// A side free for at least this long has let its car go: the next one gets the next look.
const NEW_CAR_SECS: f64 = 1.0;

/// The car in one blind spot.
#[derive(Clone, Copy, Default)]
struct BsdSide {
    since: Option<f64>,
    seen: f64,
    look: Option<BsdLook>,
}

#[derive(Clone, Copy, Default)]
struct BsdWatch {
    sides: [BsdSide; 2],
    next: BsdLook,
}

impl BsdWatch {
    /// Age and choice of the look. Both sides count from the later one, and a side left over keeps its
    /// own time. A car draws its look when it is first `shown` alone, so no look is spent unseen.
    fn step(&mut self, now: f64, taken: [bool; 2], shown: bool) -> (f32, BsdLook) {
        for (side, taken) in self.sides.iter_mut().zip(taken) {
            side.since = taken.then(|| side.since.filter(|at| *at <= now).unwrap_or(now));
            if taken {
                if !(0.0..NEW_CAR_SECS).contains(&(now - side.seen)) {
                    side.look = None;
                }
                side.seen = now;
            }
        }
        let since = self.sides.iter().filter_map(|side| side.since);
        let age = since
            .reduce(f64::max)
            .map_or(0.0, |from| (now - from) as f32);
        let look = match taken {
            [true, false] => &mut self.sides[0].look,
            [false, true] => &mut self.sides[1].look,
            _ => return (age, BsdLook::default()),
        };
        if shown && look.is_none() {
            *look = Some(self.next);
            self.next = self.next.next();
        }
        (age, look.unwrap_or_default())
    }
}

/// A smaller move of the target is the same slowdown going on, so only the corner follows it.
const NEW_TARGET_KPH: i32 = 5;

/// A whole km/h that does not flip back and forth around a rounding edge.
#[derive(Clone, Copy, Default)]
struct Readout {
    kph: i32,
    dir: i32,
    back_since: Option<f64>,
}

impl Readout {
    const SLACK: f32 = 0.5 + 0.35;
    /// `desiredSpeed` wavers by a few whole km/h, so a small step back must also last to count.
    const BACK_HOLD: f64 = 1.0;

    fn restart(&mut self, kph: f32) {
        *self = Self {
            kph: kph.round() as i32,
            ..Self::default()
        };
    }

    fn follow(&mut self, kph: f32) {
        if (kph - self.kph as f32).abs() > Self::SLACK {
            self.kph = kph.round() as i32;
        }
    }

    fn follow_target(&mut self, now: f64, kph: f32) {
        let mut next = *self;
        next.follow(kph);
        let step = next.kph - self.kph;
        if step == 0 {
            self.back_since = None;
            return;
        }
        if step * self.dir < 0
            && step.abs() < NEW_TARGET_KPH
            && now - *self.back_since.get_or_insert(now) < Self::BACK_HOLD
        {
            return;
        }
        *self = Self {
            kph: next.kph,
            dir: step.signum(),
            back_since: None,
        };
    }
}

/// carrot-man's safety factor, a whole percentage, as the range that explains every target it made
/// of a posted limit so far. Targets are cut off to whole km/h, so 30 -> 31 leaves 104 to 106 % open
/// while 100 -> 105 leaves one. `low` is 0 before the first pair.
#[derive(Clone, Copy, Default)]
struct SafetyFactor {
    pair: (i32, i32),
    since: f64,
    low: i32,
    high: i32,
}

impl SafetyFactor {
    /// The two numbers come from different processes: a pair counts once it has outlived their lag.
    const SETTLE: f64 = 0.25;
    /// `AutoNaviSpeedSafetyFactor` unless the driver changed it.
    const DEFAULT: i32 = 105;
    /// What the setting accepts.
    const LIMITS: (i32, i32) = (80, 120);

    /// The percentages that turn `posted` into `target`.
    fn range(posted: i32, target: i32) -> Option<(i32, i32)> {
        if !(1..=250).contains(&posted) || !(1..=500).contains(&target) {
            return None;
        }
        let reach = |kph: i32| (kph * 100 + posted - 1) / posted;
        let low = reach(target).max(Self::LIMITS.0);
        let high = (reach(target + 1) - 1).min(Self::LIMITS.1);
        (low <= high).then_some((low, high))
    }

    fn learn(&mut self, now: f64, s: &Signals) {
        let pair = (s.navi_posted, s.navi_target);
        if s.navi_bare || self.pair != pair {
            (self.pair, self.since) = (pair, now);
        }
        if now - self.since < Self::SETTLE {
            return;
        }
        if let Some((low, high)) = Self::range(pair.0, pair.1) {
            let both = (low.max(self.low), high.min(self.high));
            // No common percentage: the setting has changed.
            (self.low, self.high) = if both.0 <= both.1 { both } else { (low, high) };
        }
    }

    /// The speed to pass a camera of this posted limit at.
    fn target(&self, posted: i32, s: &Signals) -> Option<i32> {
        if posted <= 0 {
            return None;
        }
        // carrot-man's own number for this limit, unless it is the bare limit or still belongs to
        // the previous one.
        if !s.navi_bare && posted == s.navi_posted {
            if let Some((low, high)) = Self::range(posted, s.navi_target) {
                if self.low == 0 || (low <= self.high && self.low <= high) {
                    return Some(s.navi_target);
                }
            }
        }
        let percent = if self.low == 0 {
            // Without the stock navigation nothing says that a factor applies at all.
            if s.navi_posted <= 0 {
                return None;
            }
            Self::DEFAULT
        } else if (self.low..=self.high).contains(&Self::DEFAULT) {
            Self::DEFAULT
        } else {
            (self.low + self.high) / 2
        };
        Some(posted * percent / 100)
    }
}

/// Maximum seconds after leaving guidance (route 2 -> 1 or 3) within which Park triggers arrival.
const ARRIVAL_WINDOW_SECS: f64 = 300.0;
/// Minimum distance driven in the current drive before Park can trigger arrival (excludes pre-departure P).
const ARRIVAL_MIN_DRIVEN_M: f64 = 200.0;

#[derive(Default)]
struct ArrivalTracker {
    guided_seen: bool,
    left_guidance_at: Option<f64>,
    driven_m: f64,
}

impl ArrivalTracker {
    fn reset(&mut self) {
        self.guided_seen = false;
        self.left_guidance_at = None;
        self.driven_m = 0.0;
    }

    /// Evaluates the `B2_300_latch` arrival rule purely from `Signals`.
    fn step(&mut self, now: f64, dt: f64, s: &Signals, p: &Signals, continuous: bool) -> bool {
        if !s.started {
            self.reset();
            return false;
        }
        if continuous && s.car_fresh && dt > 0.0 && dt < 1.0 && s.v_ego.is_finite() {
            self.driven_m += f64::from(s.v_ego.clamp(0.0, 100.0)) * dt;
        }
        if s.car_fresh {
            match s.navi_route {
                2 => {
                    self.guided_seen = true;
                    self.left_guidance_at = None;
                }
                1 | 3 => {
                    if self.guided_seen && self.left_guidance_at.is_none() {
                        self.left_guidance_at = Some(now);
                    }
                }
                // 0 (unknown/stale): never counts as leaving guidance; if already left, keep timing.
                _ => {}
            }
        }
        continuous
            && s.car_fresh
            && p.car_fresh
            && s.gear == Gear::Park
            && p.gear != Gear::Park
            && self.driven_m >= ARRIVAL_MIN_DRIVEN_M
            && self.guided_seen
            && self
                .left_guidance_at
                .is_some_and(|at| now >= at && now - at <= ARRIVAL_WINDOW_SECS + 1e-6)
    }
}

pub struct Director {
    camera: CameraCue,
    factor: SafetyFactor,
    /// Posted limit the big number has announced in this slowdown, 0 before that.
    announced: i32,
    slowing: bool,
    /// The driver set a speed at or under a limit that is still ahead: the corner keeps both
    /// numbers to itself until that limit is gone.
    absorbed: bool,
    /// Since when the limit has been back at the set speed by a rounding step.
    edge_since: Option<f64>,
    /// Since when nothing slows the car any more, while the last limit still stands in.
    release_since: Option<f64>,
    /// Another limit named in the middle of a slowdown, and since when.
    next_limit: Option<(i32, f64)>,
    /// When the last slowdown ended, or the driver's foot last held it off.
    released_at: f64,
    /// The big number is one the driver is turning: cancel it when the corner splits.
    turning: bool,
    /// The target the corner showed on the previous frame, 0 without one.
    shown_goal: i32,
    last_dm_warning: f64,
    dm_pose: Debounce,
    dm_phone: Debounce,
    hold: Debounce,
    set: Readout,
    target: Readout,
    countdown: Readout,
    bump: BumpWatch,
    bsd: BsdWatch,
    motion: MotionEdges,
    pass: PassWatch,
    tunnel: TunnelState,
    park_prox: ParkProxState,
    gaze: GazeState,
    drive_break: DriveBreakState,
    rng_state: u64,
    /// Seed of the current scene's idle loops, the scene it was drawn for, and its own generator
    /// (time-free, so the same samples give the same face whatever the log clock reads).
    variety: (Scene, u32, u64),
    /// The drive (`started_time`) the variety belongs to: a new one draws afresh, even after a stop.
    variety_drive: f64,
    tap_times: [f64; 3],
    tap_count: usize,
    last_tap_react: Option<TapReactKind>,
    tap_react: TapReactKind,
    greeting: GreetingKind,
    /// Ignition time of a greeting that has not started yet (once per drive).
    greeting_due: Option<f64>,
    /// When the running greeting started; it ends on its own clock, whatever covered it meanwhile.
    greeting_start: Option<f64>,
    /// True once the arrival greeting has been played during the current drive.
    arrival_played: bool,
    arrival: ArrivalTracker,
    mood: DriveMoodTracker,
    arrival_mood: DriveMood,
    toll: TollWatch,
    gaze_react: GazeReactKind,
    drive_break_kind: DriveBreakKind,
    drive_break_mins: u16,
    pet_held: bool,
    pet_start: Option<f64>,
    pet_release_at: Option<f64>,
    last_started_time: f64,
    last: Option<f64>,
    scene: Scene,
    scene_start: f64,
    dm_gaze: Option<(f32, f32, f32)>,
    /// When the driver was last seen looking away.
    looked_at: f64,
    shot: Option<Shot>,
    fired: [f64; Scene::ALL.len()],
    gear: GearFilter,
    highlight: Highlight,
    lead: bool,
    lead_hold: Debounce,
    stopped: Debounce,
    red: Debounce,
    lane_side: i8,
    blocked_side: i8,
    prev: Signals,
    prev_gear: Gear,
    face_lost_since: Option<f64>,
    face_found: bool,
    alarm: Option<Scene>,
    alarm_start: f64,
    braking: Option<BrakeEpisode>,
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
    /// When the last section ended, until its cheer can start.
    section_end_at: Option<f64>,
    /// Since when the number has been out of the centre while a cheer waits.
    section_number_down: Option<f64>,
    /// When the current valid section began.
    section_since: Option<f64>,
    /// The car was held in a section during the navigation's current section flag.
    section_seen: bool,
    /// The number spring was at rest after the last drawn frame (the player reports it); a director
    /// on its own assumes so.
    number_rest: bool,
    /// When the cheer after a section started.
    section_cheer_at: Option<f64>,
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
            factor: SafetyFactor::default(),
            announced: 0,
            slowing: false,
            absorbed: false,
            edge_since: None,
            release_since: None,
            next_limit: None,
            released_at: f64::NEG_INFINITY,
            turning: false,
            shown_goal: 0,
            last_dm_warning: f64::NEG_INFINITY,
            dm_pose: Debounce::default(),
            dm_phone: Debounce::default(),
            hold: Debounce::default(),
            set: Readout::default(),
            target: Readout::default(),
            countdown: Readout::default(),
            bump: BumpWatch::new(),
            bsd: BsdWatch::default(),
            motion: MotionEdges::default(),
            pass: PassWatch::new(),
            tunnel: TunnelState::default(),
            park_prox: ParkProxState::default(),
            gaze: GazeState::default(),
            drive_break: DriveBreakState::default(),
            rng_state: 0x9E37_79B9_7F4A_7C15,
            variety: (Scene::Boot, 0, 0),
            variety_drive: 0.0,
            tap_times: [f64::NEG_INFINITY; 3],
            tap_count: 0,
            last_tap_react: None,
            tap_react: TapReactKind::Wink,
            greeting: GreetingKind::Noon,
            greeting_due: None,
            greeting_start: None,
            arrival_played: false,
            arrival: ArrivalTracker::default(),
            mood: DriveMoodTracker::new(),
            arrival_mood: DriveMood::Normal,
            toll: TollWatch::new(),
            gaze_react: GazeReactKind::Driver(SeatGazeVariant::Smile),
            drive_break_kind: DriveBreakKind::Yawn,
            drive_break_mins: 30,
            pet_held: false,
            pet_start: None,
            pet_release_at: None,
            last_started_time: 0.0,
            last: None,
            scene: Scene::Boot,
            scene_start: 0.0,
            dm_gaze: None,
            looked_at: f64::NEG_INFINITY,
            shot: None,
            fired: [f64::NEG_INFINITY; Scene::ALL.len()],
            gear: GearFilter::default(),
            highlight: Highlight::None,
            lead: false,
            lead_hold: Debounce::default(),
            stopped: Debounce::default(),
            red: Debounce::default(),
            lane_side: 0,
            blocked_side: 0,
            prev: Signals::NEUTRAL,
            prev_gear: Gear::Other,
            face_lost_since: None,
            face_found: false,
            alarm: None,
            alarm_start: 0.0,
            braking: None,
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
            section_end_at: None,
            section_number_down: None,
            section_since: None,
            section_seen: false,
            number_rest: true,
            section_cheer_at: None,
        }
    }

    fn next_rand(&mut self, now: f64) -> usize {
        let mut x = self.rng_state ^ now.to_bits().rotate_left(13);
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        if x == 0 {
            x = 0x9E37_79B9_7F4A_7C15;
        }
        self.rng_state = x;
        x as usize
    }

    fn pick_tap_react(&mut self, now: f64) -> TapReactKind {
        let idx = self.next_rand(now) % TapReactKind::ALL.len();
        let mut kind = TapReactKind::ALL[idx];
        if Some(kind) == self.last_tap_react {
            kind = TapReactKind::ALL[(idx + 1) % TapReactKind::ALL.len()];
        }
        self.last_tap_react = Some(kind);
        kind
    }

    fn pick_seat_gaze_variant(&mut self, now: f64, driver: bool) -> SeatGazeVariant {
        let idx = self.next_rand(now) % SeatGazeVariant::ALL.len();
        let mut variant = SeatGazeVariant::ALL[idx];
        let prev = if driver {
            self.gaze.last_driver_variant
        } else {
            self.gaze.last_passenger_variant
        };
        if Some(variant) == prev {
            variant = SeatGazeVariant::ALL[(idx + 1) % SeatGazeVariant::ALL.len()];
        }
        if driver {
            self.gaze.last_driver_variant = Some(variant);
        } else {
            self.gaze.last_passenger_variant = Some(variant);
        }
        variant
    }

    fn pick_both_gaze(&mut self, now: f64) -> GazeReactKind {
        let idx = self.next_rand(now) % GazeReactKind::BOTH.len();
        let mut kind = GazeReactKind::BOTH[idx];
        if Some(kind) == self.gaze.last_both_kind {
            kind = GazeReactKind::BOTH[(idx + 1) % GazeReactKind::BOTH.len()];
        }
        self.gaze.last_both_kind = Some(kind);
        kind
    }

    fn pick_drive_break(&mut self, now: f64) -> DriveBreakKind {
        let kind = if self.next_rand(now).is_multiple_of(2) {
            DriveBreakKind::Yawn
        } else {
            DriveBreakKind::Cheer
        };
        self.drive_break.last_kind = Some(kind);
        kind
    }

    fn in_park_sleep(&self, now: f64) -> bool {
        self.prev_gear == Gear::Park
            && self
                .park_since
                .is_some_and(|at| now - at >= PARK_SLEEP_AFTER - 1e-6)
    }

    fn in_stop_doze(&self, now: f64) -> bool {
        self.prev_gear != Gear::Park
            && self.prev.standstill
            && self
                .motion
                .stopped_since
                .is_some_and(|at| (now - at) as f32 >= REST_AFTER)
    }

    fn touch_interactive_allowed(&self, now: f64) -> bool {
        if !self.prev.started
            || !self.prev.car_fresh
            || self.prev.dm_level > 0
            || self.prev_gear == Gear::Reverse
            || self.prev.gear == Gear::Reverse
            || self.park_prox.active()
            || self.prev.lane_change
            || self.prev.camera_braking()
            || self.prev.bump_braking()
            || self.prev.school_braking()
            || self.prev.curve_braking()
            || self.in_park_sleep(now)
            || self.in_stop_doze(now)
        {
            return false;
        }
        let scene = if self.scene == Scene::GazeMatch {
            self.gaze.over
        } else {
            self.scene
        };
        matches!(
            scene,
            Scene::Cruise | Scene::Ready | Scene::TapReact | Scene::Pet | Scene::DriveBreak
        )
    }

    /// The look the next car in a blind spot gets.
    pub fn set_next_bsd_look(&mut self, look: BsdLook) {
        self.bsd.next = look;
    }

    /// Handles an onroad tap on the mici face.
    /// - In D-stop doze or P-sleep: wakes via `TouchWake` (highest touch priority).
    /// - In calm driving (`Cruise`) or awake standby (`Ready`): single tap triggers one of
    ///   6 random reactions (`TapReact`); 3+ taps within 2.0 s trigger `Tickle` (`> <`).
    ///
    /// Blocked during warnings, auto-deceleration, lane change, reverse, ultrasonic, or `Tickle`.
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
        // 1. Sleep wake always takes precedence in P-sleep or D-stop doze.
        let in_park_sleep = self.in_park_sleep(now);
        let in_stop_doze = self.in_stop_doze(now);
        if (in_park_sleep || in_stop_doze)
            && matches!(
                self.scene,
                Scene::Stop | Scene::Hold | Scene::TrafficLight | Scene::PassLook | Scene::Ready
            )
        {
            if in_park_sleep {
                self.park_since = None;
            } else {
                self.motion.stopped_since = None;
            }
            self.motion.wake_at = None;
            self.pass.resleep_at = None;
            self.tap_count = 0;
            self.fire(now, Scene::TouchWake, true);
            return true;
        }
        // 2. Ignore taps while Tickle or Pet is active.
        if self.pet_held
            || self
                .shot
                .is_some_and(|sh| sh.scene == Scene::Tickle && now - sh.start < sh.duration)
        {
            return false;
        }
        if !self.touch_interactive_allowed(now) {
            return false;
        }
        // Track taps within 2.0 s for Tickle (3+ taps).
        let mut kept = [f64::NEG_INFINITY; 3];
        let mut n = 0usize;
        for &ts in &self.tap_times[..self.tap_count] {
            if now - ts < TICKLE_WINDOW_SECS && now >= ts {
                kept[n] = ts;
                n += 1;
            }
        }
        if n < 3 {
            kept[n] = now;
            n += 1;
        }
        self.tap_times = kept;
        self.tap_count = n;
        if self.tap_count >= 3 {
            self.tap_count = 0;
            self.fire_timed(now, Scene::Tickle, 0.0, 2.5, true);
        } else {
            let kind = self.pick_tap_react(now);
            self.tap_react = kind;
            self.fire_timed(now, Scene::TapReact, 0.0, kind.duration(), true);
        }
        true
    }

    /// Begins or sustains a 0.5 s long-press petting interaction (higher priority than single tap).
    pub fn hold_pet(&mut self, now: f64) -> bool {
        if !now.is_finite() || !self.touch_interactive_allowed(now) {
            return false;
        }
        if self
            .shot
            .is_some_and(|sh| sh.scene == Scene::Tickle && now - sh.start < sh.duration)
        {
            return false;
        }
        self.tap_count = 0;
        self.pet_held = true;
        self.pet_start.get_or_insert(now);
        self.pet_release_at = None;
        // Clear lower-priority tap/gaze/break shots immediately so petting owns the face.
        if self.shot.is_some_and(|sh| {
            matches!(
                sh.scene,
                Scene::TapReact | Scene::GazeMatch | Scene::DriveBreak
            )
        }) {
            self.shot = None;
        }
        true
    }

    /// Releases or cancels the petting long-press (e.g. finger lifted, pointer lost, or swipe began).
    pub fn end_pet(&mut self, now: f64, immediate: bool) {
        let was_active = self.pet_held || self.pet_release_at.is_some();
        self.pet_held = false;
        if immediate || !now.is_finite() || !was_active {
            self.pet_start = None;
            self.pet_release_at = None;
        } else {
            self.pet_release_at = Some(now);
        }
    }

    /// Background sync called when the face may be hidden (e.g. clock / home screen).
    /// Resets session timers on ignition OFF or `started_time` change, and keeps non-Park driving
    /// time accurate for the 30-minute refresher without double-counting with `step()`.
    pub fn sync_background(
        &mut self,
        now: f64,
        started: bool,
        started_time: f64,
        non_park_fresh: bool,
    ) {
        if !now.is_finite() {
            return;
        }
        let session_changed = started
            && started_time.is_finite()
            && started_time > 0.0
            && self.last_started_time > 0.0
            && (started_time - self.last_started_time).abs() > 1e-3;
        if !started || session_changed {
            self.drive_break.reset();
            self.park_prox.reset();
            self.gaze.reset_holds();
            self.cancel_pet();
            self.tap_count = 0;
            self.shot = None;
            self.alarm = None;
            self.greeting_due = None;
            self.greeting_start = None;
            self.arrival_played = false;
            self.arrival.reset();
            self.prev.started = false;
            if !started {
                self.last_started_time = 0.0;
                return;
            }
        }
        if started_time.is_finite() && started_time > 0.0 {
            self.last_started_time = started_time;
        }
        self.drive_break.accumulate(now, non_park_fresh);
    }

    fn cancel_pet(&mut self) {
        self.pet_held = false;
        self.pet_start = None;
        self.pet_release_at = None;
    }

    fn fire_timed(
        &mut self,
        now: f64,
        scene: Scene,
        offset: f64,
        duration: f64,
        force: bool,
    ) -> bool {
        let i = Self::index(scene);
        let last = self.fired.get(i).copied().unwrap_or(f64::NEG_INFINITY);
        if !force && now - last < RETRIGGER {
            return false;
        }
        if let Some(shot) = self.shot {
            if now - shot.start < shot.duration && shot_rank(shot.scene) < shot_rank(scene) {
                return false;
            }
        }
        if let Some(slot) = self.fired.get_mut(i) {
            *slot = now;
        }
        self.shot = Some(Shot {
            scene,
            start: now,
            offset,
            duration,
        });
        true
    }

    fn index(scene: Scene) -> usize {
        Scene::ALL.iter().position(|s| *s == scene).unwrap_or(0)
    }

    fn fire(&mut self, now: f64, scene: Scene, force: bool) -> bool {
        let (offset, duration) = shot_timing(scene);
        self.fire_timed(now, scene, offset, duration, force)
    }

    /// Follows one braking and breathes out once, after it is really over: a short FCW must not
    /// lose its breath to the braking that goes on after it.
    fn brake_relief(&mut self, now: f64, s: &Signals, brake: bool, collision: bool) {
        if !s.started || !s.car_fresh {
            self.braking = None;
            return;
        }
        let residual = s.a_ego < RELIEF_RESIDUAL_ACCEL && s.v_ego * 3.6 > 1.0;
        if brake || collision || (self.braking.is_some() && (residual || s.critical)) {
            let ep = self
                .braking
                .get_or_insert_with(|| BrakeEpisode::new(now, s));
            ep.end = now;
            ep.v_end = s.v_ego;
            ep.a_min = ep.a_min.min(s.a_ego);
            ep.lead |= s.lead;
            ep.collision |= collision;
        } else if let Some(ep) = self
            .braking
            .take_if(|ep| now - ep.end >= RELIEF_SETTLE - 1e-6)
        {
            if ep.earns_relief() {
                self.fire(now, Scene::BrakeRelief, false);
            }
        }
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
        let session_changed = s.started
            && s.started_time > 0.0
            && self.last_started_time > 0.0
            && (s.started_time - self.last_started_time).abs() > 1e-3;
        if reset || session_changed {
            // a restarted drive draws its idle loops afresh, from the same log-seeded state
            self.variety = (Scene::Boot, 0, 0);
            self.reset_section();
            self.motion = MotionEdges::default();
            self.pass.reset(now);
            self.bump.reset(now);
            self.bsd = BsdWatch {
                next: self.bsd.next,
                ..BsdWatch::default()
            };
            self.tunnel.reset(now);
            self.park_prox.reset();
            self.gaze.reset_holds();
            self.cancel_pet();
            self.tap_count = 0;
            self.shot = None;
            self.alarm = None;
            self.braking = None;
            self.highlight = Highlight::None;
            self.gear.since = now;
            self.dm_pose.set(false);
            self.dm_phone.set(false);
            self.hold.set(false);
            self.lead_hold.set(false);
            self.release_since = None;
            self.next_limit = None;
            self.face_lost_since = None;
            self.park_since = None;
            self.park_signal_valid = false;
            if self.greeting == GreetingKind::Arrival {
                self.greeting_start = None;
            }
            if session_changed {
                self.drive_break.reset();
                self.greeting_due = None;
                self.greeting_start = None;
                self.arrival_played = false;
                self.arrival.reset();
                self.mood.reset();
                self.arrival_mood = DriveMood::Normal;
                self.toll.reset();
                self.prev.started = false;
            }
        }
        if !s.started {
            self.last_started_time = 0.0;
        } else if s.started_time > 0.0 {
            self.last_started_time = s.started_time;
        }
        let prev_last = self.last;
        self.last = Some(now);
        let dt = prev_last.map_or(0.0, |last| (now - last).max(0.0));
        let p = self.prev;
        let continuous =
            !reset && !session_changed && s.started && p.started && s.car_fresh && p.car_fresh;
        let arrival_rule = self.arrival.step(now, dt, &s, &p, continuous);
        self.mood.step(dt, &s, continuous);
        // A lone wheel-flag dropout near zero must not restart the stop clock.
        // Definite motion and gear changes still release immediately.
        let pending = self.stopped.since.is_some();
        if continuous && s.gear == Gear::Drive && p.gear == Gear::Drive && s.v_ego < 0.5 {
            s.standstill = self.stopped.step(now, s.standstill, 0.0, HOLD_FALL);
        } else {
            self.stopped.set(s.standstill);
        }
        // Zero speed at brake release can precede the first moving sample.
        // A jump above 3 m/s from zero within the 0.3 s hold would require
        // over 1 g. Treat that discontinuity as a missed departure.
        if pending && !s.standstill && p.v_ego <= 0.0 && s.v_ego > 3.0 {
            self.motion.stopped_since = None;
        }
        // Bridge missing observations only. Never carry green or delay a colour change.
        if continuous && signals.standstill && s.traffic == 0 && p.traffic == 1 {
            if self.red.step(now, false, 0.0, LEAD_FALL) {
                s.traffic = 1;
            }
        } else {
            self.red.set(s.standstill && s.traffic == 1);
        }
        if !s.lane_change {
            self.lane_side = 0;
        } else if !continuous || s.blinker_side() != 0 {
            self.lane_side = s.blinker_side();
        }
        if !reset {
            self.hold_limit_edge(now, &mut s, &p);
            self.settle_limit(now, &mut s, &p);
            self.hold_release(now, &mut s, &p);
        }
        if s.dm_level > 0 {
            self.last_dm_warning = now;
        } else if !continuous {
            self.last_dm_warning = f64::NEG_INFINITY;
        }
        if s.dm_level > 0 || !s.started {
            self.dm_pose.set(s.dm_pose);
            self.dm_phone.set(s.dm_phone);
        } else {
            // The look itself lingers as a scene, so that whatever interrupts it also ends it.
            s.dm_pose = self.dm_pose.step(now, s.dm_pose, DM_RISE, 0.0);
            s.dm_phone &= self.dm_phone.step(now, s.dm_phone, DM_RISE, DM_FALL);
        }
        // Between two sightings the phone only outlasts calm scenes.
        let phone_lingers = s.dm_vision && s.enabled && self.dm_phone.on && !s.dm_phone;
        if s.standstill {
            let held = s.brake_hold || s.events.has(Events::BRAKE_HOLD);
            self.hold.step(now, held, 0.0, HOLD_FALL);
        } else {
            self.hold.set(false);
        }
        let was_slowing = std::mem::replace(&mut self.slowing, s.slowing_for_target());
        let shown = (self.set.kph, self.target.kph);
        self.set.follow(s.v_cruise);
        self.factor.learn(now, &s);
        // Keep the pass speed for announcement edges only. Both readouts follow countdown.
        let goal = self
            .approach(&s)
            .map_or(s.desired_speed, |(_, kph)| s.desired_speed.min(kph as f32));
        if was_slowing && self.slowing {
            self.target.follow_target(now, goal);
        } else {
            self.target.restart(goal);
        }
        self.edges(now, &s, &p, shown);
        if reset {
            self.camera = CameraCue::Normal;
            self.absorbed = false;
            self.cancel_speed();
        }
        if !s.started {
            self.drive_break.reset();
        } else {
            let non_park_fresh =
                s.car_fresh && self.prev_gear != Gear::Park && s.gear != Gear::Park;
            self.drive_break.accumulate(now, non_park_fresh);
        }
        let (prox_level, prox_cleared) = self.park_prox.step(now, &s);
        if prox_cleared {
            self.fire(now, Scene::ParkClear, true);
        } else if prox_level > 0 {
            self.cancel_pet();
            if self.shot.is_some_and(|sh| {
                matches!(
                    sh.scene,
                    Scene::Tickle
                        | Scene::TapReact
                        | Scene::GazeMatch
                        | Scene::DriveBreak
                        | Scene::ParkClear
                )
            }) {
                self.shot = None;
            }
        }

        // ---- continuous physics ----
        self.highlight = if s.started && s.car_fresh {
            self.highlight
                .next(f64::from(s.a_ego) * 3.6, f64::from(s.v_ego) * 3.6)
        } else {
            Highlight::None
        };
        let brake = self.highlight == Highlight::Brake;
        let close = lead_close(&s, self.lead);
        self.lead = self.lead_hold.step(now, close, 0.0, LEAD_FALL);
        let alarm = if !s.started {
            None
        } else if s.events.has(Events::AEB) {
            Some(Scene::Aeb)
        } else if s.fcw || s.events.has(Events::FCW) {
            Some(Scene::Fcw)
        } else if brake && close {
            Some(Scene::LeadBrake)
        } else if brake {
            Some(Scene::HardBrake)
        } else if self.highlight == Highlight::Accel {
            Some(Scene::HardAccel)
        } else {
            None
        };
        if alarm != self.alarm {
            if alarm.is_some_and(|a| self.alarm.is_none_or(|old| family(old) != family(a))) {
                self.alarm_start = now;
            }
            self.alarm = alarm;
        }
        let collision = matches!(alarm, Some(Scene::Fcw | Scene::Aeb));
        self.brake_relief(now, &s, brake, collision);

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
        // The big number is up or due: no notice may cut it short or use it up.
        let slowing_ahead = s.camera_braking() || s.bump_braking() || s.school_braking();
        let speed_new = self
            .shot
            .is_some_and(|sh| sh.scene == Scene::Speedup && now - sh.start < sh.duration)
            || (slowing_ahead
                && self.camera != CameraCue::Corner
                && (!matches!(self.scene, Scene::Cam | Scene::Bump | Scene::School)
                    || now - self.scene_start < SPEED_LANDED));
        if speed_new {
            self.shot = self.shot.filter(|shot| !is_notice(shot.scene));
        }
        // A hidden reaction can resume only while the original observation still holds.
        let gaze_valid = s.started && s.car_fresh && s.dm_gaze_fresh && s.dm_level == 0;
        let driver_looking = gaze_valid && s.dm_driver_gaze.looking_at_device();
        let passenger_looking = gaze_valid && s.dm_passenger_gaze.looking_at_device();
        self.shot = self.shot.filter(|shot| {
            self.scene == shot.scene
                || match shot.scene {
                    Scene::LaneBlocked => {
                        s.events.has(Events::LANE_BLOCKED) && s.blinker_side() == self.blocked_side
                    }
                    Scene::GazeMatch => match self.gaze_react {
                        GazeReactKind::Driver(_) => driver_looking,
                        GazeReactKind::Passenger(_) => passenger_looking,
                        _ => driver_looking && passenger_looking,
                    },
                    _ => true,
                }
        });
        let shot = self.shot.filter(|shot| {
            if now - shot.start >= shot.duration {
                return false;
            }
            // Driving info, warnings, DM and actual movement take precedence over wake shots.
            // Reverse also preempts TouchWake, while ParkWake keeps playing in Reverse at standstill
            // with the Reverse R badge and arrows shown from the first frame.
            if (matches!(
                shot.scene,
                Scene::GearP
                    | Scene::GearD
                    | Scene::TouchWake
                    | Scene::Go
                    | Scene::Wake
                    | Scene::TapReact
                    | Scene::Tickle
                    | Scene::GazeMatch
                    | Scene::DriveBreak
            ) && self.prev_gear == Gear::Reverse)
                || (shot.scene == Scene::TouchWake && !s.standstill)
                || (shot.scene == Scene::ParkWake && !s.standstill)
            {
                return false;
            }
            if matches!(
                shot.scene,
                Scene::TapReact | Scene::Tickle | Scene::GazeMatch | Scene::DriveBreak
            ) && (s.dm_level > 0
                || prox_level > 0
                || s.camera_braking()
                || s.bump_braking()
                || s.school_braking()
                || s.curve_braking()
                || s.lane_change
                || (self.lead && (shot.scene != Scene::GazeMatch || lead_closing(&s))))
            {
                return false;
            }
            if matches!(shot.scene, Scene::GazeMatch | Scene::DriveBreak)
                && (s.left_blinker || s.right_blinker)
            {
                return false;
            }
            if shot.scene == Scene::GazeMatch && s.steering_deg.abs() > 25.0 {
                return false;
            }
            // Backing up and the hazard lights take the face even from a running number.
            if shot.scene == Scene::Speedup
                && (self.prev_gear == Gear::Reverse || (s.left_blinker && s.right_blinker))
            {
                return false;
            }
            if shot.scene == Scene::DriveBreak && (s.standstill || !s.enabled) {
                return false;
            }
            true
        });
        let high_shot = shot.filter(|sh| {
            !matches!(
                sh.scene,
                Scene::ParkClear
                    | Scene::Tickle
                    | Scene::TapReact
                    | Scene::GazeMatch
                    | Scene::DriveBreak
            )
        });
        let soft_shot = shot.filter(|sh| {
            matches!(
                sh.scene,
                Scene::ParkClear
                    | Scene::Tickle
                    | Scene::TapReact
                    | Scene::GazeMatch
                    | Scene::DriveBreak
            )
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
        } else if let Some(shot) = shot.filter(|shot| shot.scene == Scene::Impact) {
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
        } else if (!s.dm_vision && s.dm_level >= 1) || s.steer_required {
            Scene::Hands
        } else if face_lost {
            Scene::DmLost
        } else if let Some(alarm) = alarm.filter(|a| !speed_new || *a != Scene::HardAccel) {
            timeline = Some((self.alarm_start, 0.0));
            alarm
        } else if let Some(shot) = high_shot {
            {
                timeline = Some((shot.start, shot.offset));
                shot.scene
            }
        } else if resume {
            Scene::Resume
        } else if stat_lead {
            Scene::StatLead
        } else {
            let mut scene = self.state_scene(&s, gear, gas, steer_override);
            if phone_lingers
                && matches!(
                    scene,
                    Scene::Cruise | Scene::Bsd | Scene::DmLook | Scene::Lead | Scene::SteerOverride
                )
            {
                scene = Scene::Phone;
            }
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
        // Bridge a missing alert only on the way back to an ordinary face.
        // Live driving cues, escalation and confirmed recovery never wait. Measure
        // from the last real alert so held frames cannot renew themselves.
        if (ordinary || dm_look || (scene == Scene::Phone && self.scene == Scene::Phone))
            && s.dm_level == 0
            && p.dm_level > 0
            && matches!(
                self.scene,
                Scene::Distracted | Scene::Hands | Scene::Phone | Scene::Unresp
            )
            && s.enabled == p.enabled
            && s.dm_vision == p.dm_vision
            && s.face_detected == p.face_detected
            && s.awareness <= p.awareness
            && now - self.last_dm_warning < 0.1 - 1e-6
        {
            s.dm_level = p.dm_level;
            scene = self.scene;
            ordinary = false;
            dm_look = false;
        }
        // Whatever interrupts the lingering phone also ends it.
        if phone_lingers && scene != Scene::Phone {
            self.dm_phone.set(false);
        }
        let tunnel_eligible = s.car_fresh
            && self.camera == CameraCue::Normal
            && !self.lead
            && !s.lane_change
            && !s.left_blinker
            && !s.right_blinker
            && matches!(scene, Scene::Cruise | Scene::Ready);
        let tunnel = self.tunnel.step(now, &s, gear, tunnel_eligible);
        if let Some(cue) = tunnel {
            timeline = Some((cue.start, 0.0));
            scene = match cue.kind {
                TunnelKind::Entry => Scene::TunnelEntry,
                TunnelKind::Exit => Scene::TunnelExit,
            };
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

        let sleeping_now = self.in_park_sleep(now) || self.in_stop_doze(now);
        // Priority 3: Parking ultrasonic (1..=3) & clear relief — NEVER preempts warnings, DM,
        // auto-deceleration, curves, ATC, or lane changes. Preserves Reverse R/hazard overlays.
        let prox_eligible = s.started
            && s.car_fresh
            && s.dm_level == 0
            && !s.camera_braking()
            && !s.bump_braking()
            && !s.school_braking()
            && !s.curve_braking()
            && !(s.enabled && (s.atc_active || s.source == Source::Atc))
            && !s.lane_change
            && !(s.enabled && (s.left_blinker != s.right_blinker))
            && matches!(
                scene,
                Scene::GearR
                    | Scene::Hazard
                    | Scene::Stop
                    | Scene::Hold
                    | Scene::Ready
                    | Scene::Cruise
                    | Scene::TrafficLight
            );
        if prox_eligible {
            if prox_level > 0 {
                timeline = None;
                scene = Scene::ParkProximity;
            } else if let Some(sh) = soft_shot.filter(|sh| sh.scene == Scene::ParkClear) {
                timeline = Some((sh.start, sh.offset));
                scene = Scene::ParkClear;
            }
        }
        if !matches!(scene, Scene::Cruise | Scene::Ready) || sleeping_now || s.dm_level > 0 {
            self.cancel_pet();
        }
        // Priority 4: 24h startup greeting, once per drive. It covers driver search, parking
        // ultrasonic, gear and other notices and the plain waiting faces, never a warning, a
        // braking or driving cue, a passing car, Reverse or the hazard lights.
        let greeting_cover = !(sleeping_now || signals.left_blinker && signals.right_blinker)
            && signals.gear != Gear::Reverse
            && gear != Gear::Reverse
            && match scene {
                Scene::Ready
                | Scene::Cruise
                | Scene::Stop
                | Scene::Hold
                | Scene::DmSearch
                | Scene::PEgpu
                | Scene::EgpuLoading
                | Scene::ParkClear
                | Scene::ParkProximity => true,
                _ => high_shot.is_some_and(|sh| sh.scene == scene && is_notice(scene)),
            };
        if let Some(due) = self.greeting_due {
            if now - due >= GREETING_WAIT_SECS {
                self.greeting_due = None;
            } else if greeting_cover && self.greeting_start.is_none() {
                if let Some(hour) = s.local_hour {
                    self.greeting = GreetingKind::from_hour(hour);
                    self.greeting_start = Some(now);
                    self.greeting_due = None;
                }
            }
        }
        // When shifting R -> P, GearFilter still reports `gear == Gear::Reverse` (Scene::GearR)
        // for one debounce window even though `signals.gear` is already Park. Checking
        // `signals.gear == Gear::Park` starts arrival at 0 s delay on R -> P while still
        // cancelling immediately on any P -> D/R/N shift.
        let arrival_cover = !(self.in_park_sleep(now)
            || signals.left_blinker && signals.right_blinker)
            && signals.gear == Gear::Park
            && match scene {
                Scene::Ready
                | Scene::Cruise
                | Scene::Stop
                | Scene::Hold
                | Scene::GearR
                | Scene::DmSearch
                | Scene::PEgpu
                | Scene::EgpuLoading
                | Scene::ParkClear
                | Scene::ParkProximity => true,
                _ => high_shot.is_some_and(|sh| sh.scene == scene && is_notice(scene)),
            };
        if s.started
            && ((s.arrived && !p.arrived) || arrival_rule)
            && !self.arrival_played
            && self.greeting_start.is_none()
            && self.greeting_due.is_none()
            && arrival_cover
        {
            self.greeting = GreetingKind::Arrival;
            self.arrival_mood = self.mood.classify();
            self.greeting_start = Some(now);
            self.arrival_played = true;
        }
        if let Some(start) = self.greeting_start {
            let is_arrival = self.greeting == GreetingKind::Arrival;
            let cover = if is_arrival {
                arrival_cover
            } else {
                greeting_cover
            };
            // A one-frame dropout at entry can still show the opening
            // (two 20 Hz ticks) for startup greetings. Arrival stops immediately on any cut.
            let age = now - start;
            let interrupted = !cover || (age > 0.0 && self.scene != Scene::Greeting);
            if scene.layer() <= Layer::P1
                || (is_arrival && interrupted)
                || (!is_arrival && interrupted && age > 0.1 + 1e-6)
                || age >= self.greeting.duration()
            {
                self.greeting_start = None;
            } else if cover {
                timeline = Some((start, 0.0));
                scene = Scene::Greeting;
            }
        }
        // Priority 5: Touch interactions (Tickle > Pet > TapReact) in calm Cruise / awake Ready.
        if matches!(scene, Scene::Cruise | Scene::Ready) && !sleeping_now && s.dm_level == 0 {
            if let Some(sh) = soft_shot.filter(|sh| sh.scene == Scene::Tickle) {
                timeline = Some((sh.start, sh.offset));
                scene = Scene::Tickle;
            } else if self.pet_held
                || self
                    .pet_release_at
                    .is_some_and(|at| now - at < PET_RELEASE_TAIL_SECS)
            {
                timeline = Some((self.pet_start.unwrap_or(now), 0.0));
                scene = Scene::Pet;
            } else {
                if self.pet_release_at.is_some() {
                    self.cancel_pet();
                }
                if let Some(sh) = soft_shot.filter(|sh| sh.scene == Scene::TapReact) {
                    timeline = Some((sh.start, sh.offset));
                    scene = Scene::TapReact;
                }
            }
        }
        // Priority 6: DM eye-contact gaze matching (driver / passenger / both).
        let driver_held = self.gaze.driver.update(now, driver_looking);
        let passenger_held = self.gaze.passenger.update(now, passenger_looking);
        // Waiting in a stop is as calm as cruising until the face dozes off, and so is following
        // closely at a steady gap.
        let gaze_eligible = matches!(
            scene,
            Scene::Cruise | Scene::Ready | Scene::Lead | Scene::Stop | Scene::Hold
        ) && !(scene == Scene::Lead && lead_closing(&s))
            && gaze_valid
            && gear != Gear::Reverse
            && !s.lane_change
            && !s.left_blinker
            && !s.right_blinker
            && s.steering_deg.abs() <= 25.0
            && !s.curve_braking()
            && !s.camera_braking()
            && !s.bump_braking()
            && !s.school_braking()
            && !sleeping_now
            && prox_level == 0
            && !self.pet_held;
        let under_gaze = scene;
        if gaze_eligible && !soft_shot.is_some_and(|sh| sh.scene == Scene::GazeMatch) {
            let triggered = if driver_held
                && passenger_held
                && (self.gaze.driver.armed || self.gaze.passenger.armed)
                && now - self.gaze.last_both_fired >= GAZE_BOTH_COOLDOWN_SECS - 1e-6
            {
                let kind = self.pick_both_gaze(now);
                self.gaze.driver.armed = false;
                self.gaze.passenger.armed = false;
                self.gaze.last_both_fired = now;
                self.gaze.driver.last_fired = now;
                self.gaze.passenger.last_fired = now;
                Some(kind)
            } else if driver_held
                && self.gaze.driver.armed
                && now - self.gaze.driver.last_fired >= GAZE_DRIVER_COOLDOWN_SECS - 1e-6
            {
                let variant = self.pick_seat_gaze_variant(now, true);
                self.gaze.driver.armed = false;
                self.gaze.driver.last_fired = now;
                Some(GazeReactKind::Driver(variant))
            } else if passenger_held
                && self.gaze.passenger.armed
                && now - self.gaze.passenger.last_fired >= GAZE_PASSENGER_COOLDOWN_SECS - 1e-6
            {
                let variant = self.pick_seat_gaze_variant(now, false);
                self.gaze.passenger.armed = false;
                self.gaze.passenger.last_fired = now;
                Some(GazeReactKind::Passenger(variant))
            } else {
                None
            };
            if let Some(kind) = triggered {
                self.gaze_react = kind;
                self.fire_timed(now, Scene::GazeMatch, 0.0, kind.duration(), true);
                timeline = Some((now, 0.0));
                scene = Scene::GazeMatch;
            }
        } else if gaze_eligible {
            if let Some(sh) = soft_shot.filter(|sh| sh.scene == Scene::GazeMatch) {
                timeline = Some((sh.start, sh.offset));
                scene = Scene::GazeMatch;
            }
        }
        if scene == Scene::GazeMatch {
            self.gaze.over = under_gaze;
        }
        // Priority 7 (lowest): 30-minute continuous driving refresher with "<NN>분 주행 중" caption.
        let break_eligible = scene == Scene::Cruise
            && s.started
            && s.car_fresh
            && s.enabled
            && !s.standstill
            && s.dm_level == 0
            && !s.lane_change
            && !s.left_blinker
            && !s.right_blinker
            && !self.lead
            && self.camera == CameraCue::Normal
            && prox_level == 0
            && !self.pet_held;
        if break_eligible {
            if let Some(sh) = soft_shot.filter(|sh| sh.scene == Scene::DriveBreak) {
                timeline = Some((sh.start, sh.offset));
                scene = Scene::DriveBreak;
            } else if let Some(mins) = self.drive_break.pending_mins.take() {
                let kind = self.pick_drive_break(now);
                self.drive_break_kind = kind;
                self.drive_break_mins = mins;
                self.fire_timed(now, Scene::DriveBreak, 0.0, kind.duration(), true);
                timeline = Some((now, 0.0));
                scene = Scene::DriveBreak;
            }
        }

        // Consume a preempted number. The camera target stays live, but its
        // animation must not restart when the warning (including its tail) ends.
        if scene != Scene::Speedup {
            self.cancel_speed();
            if s.camera_braking() && scene != Scene::Cam {
                self.camera = CameraCue::Corner;
            }
        }

        // Only extend a visible look into plain cruising. Never replay the remainder
        // after another scene or an axis reaction has taken over.
        let (section_cheer, section_cheer_cut) = self.section_cheer(now, scene, &s);
        let section_age = self.section_age(now, &s);
        let mut overlays = self.overlays(now, scene, &s);
        let mut display = s;
        display.gear = gear;
        if scene == Scene::DmLook {
            self.dm_gaze = Some((s.pose_yaw, s.pose_pitch, s.steering_deg));
            self.looked_at = now;
        } else if matches!(scene, Scene::Cruise | Scene::Bsd)
            && !reset
            && overlays.react.is_none()
            && (now - self.scene_start < 1.0 || now - self.looked_at < DM_FALL - 1e-6)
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
            self.scene_start = if (self.scene == Scene::Speedup
                && Self::sign_scene(&p) == Some(scene))
                || (matches!(scene, Scene::Cam | Scene::Bump | Scene::School)
                    && self.camera == CameraCue::Corner)
            {
                now - SPEED_LANDED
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
        if let Some(cue) = tunnel {
            overlays.tunnel_day = cue.is_day;
            overlays.tunnel_upgrade_age = cue.upgraded_at.map(|at| (now - at) as f32);
        }
        overlays.tap_react = self.tap_react;
        overlays.greeting = self.greeting;
        overlays.arrival_mood = self.arrival_mood;
        let toll_slot_free = scene.layer() > Layer::P1
            && !matches!(
                scene,
                Scene::Cam
                    | Scene::Bump
                    | Scene::School
                    | Scene::Curve
                    | Scene::Atc
                    | Scene::Speedup
                    | Scene::Limit
                    | Scene::Sleep
                    | Scene::Boot
                    | Scene::Update
                    | Scene::Calib
                    | Scene::Recalib
                    | Scene::RebootReq
                    | Scene::Greeting
                    | Scene::GearP
                    | Scene::GearR
                    | Scene::PEgpu
                    | Scene::EgpuLoading
                    | Scene::ParkWake
                    | Scene::TouchWake
                    | Scene::ParkProximity
                    | Scene::ParkClear
                    | Scene::Hazard
                    | Scene::Wake
            );
        overlays.toll_icon = self.toll.step(now, &s, toll_slot_free);
        if signals.dm_level == 0 {
            overlays.held_dm_level = s.dm_level;
            display.dm_level = 0;
        }
        overlays.gaze_react = self.gaze_react;
        overlays.drive_break = self.drive_break_kind;
        overlays.drive_break_mins = self.drive_break_mins;
        overlays.park_prox_level = if scene == Scene::ParkProximity {
            prox_level
        } else {
            0
        };
        overlays.bump_jolt = self.bump.step(now, &s, scene.layer() <= Layer::P1);
        overlays.pet_active = scene == Scene::Pet && self.pet_held;
        overlays.section_cheer = section_cheer;
        overlays.section_cheer_cut = section_cheer_cut;
        overlays.section_age = section_age;
        (overlays.bsd_age, overlays.bsd_look) = self.bsd.step(
            now,
            [overlays.bsd_left, overlays.bsd_right],
            overlays.shows_bsd_look(scene, s.enabled),
        );
        self.prev = s;
        if s.started_time > 0.0 && s.started_time != self.variety_drive {
            self.variety_drive = s.started_time;
            self.variety = (Scene::Boot, 0, 0);
        }
        if self.variety.0 != scene {
            let mut x = self.variety.2
                ^ s.started_time.to_bits()
                ^ (scene as u64).wrapping_mul(0x9E37_79B9);
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x = x.wrapping_add(0x2545_F491_4F6C_DD1D);
            self.variety = (scene, (x >> 32) as u32, x);
        }
        Output {
            scene,
            variety: self.variety.1,
            t: t.clamp(0.0, 1.0e6) as f32,
            overlays,
            speed_dir: self.speed_dir,
            pass,
            signals: display,
        }
    }

    /// A section the car is actually being held in: the navigation says so and the limit holds.
    fn in_section(s: &Signals) -> bool {
        s.section_hold && s.slowing_for_target()
    }

    /// Seconds into the current section, counted from its own start.
    fn section_age(&mut self, now: f64, s: &Signals) -> Option<f32> {
        if !(s.started && s.section_active) {
            self.section_since = None;
            return None;
        }
        Some((now - *self.section_since.get_or_insert(now)) as f32)
    }

    /// Forgets every section timer and the last section edge (a clock jump or a new drive).
    fn reset_section(&mut self) {
        self.section_end_at = None;
        self.section_number_down = None;
        self.section_since = None;
        self.section_cheer_at = None;
        self.section_seen = false;
        self.prev.section_hold = false;
        self.prev.section_active = false;
    }

    /// Whether the number spring was at rest after the last drawn frame.
    pub fn set_number_rest(&mut self, rest: bool) {
        self.number_rest = rest;
    }

    /// The cheer after a section: only the fall of the navigation's own section flag ends a section
    /// the car was held in (a camera ahead in it, or a target that lets go, does not), with signals
    /// fresh, engaged and nothing new holding the speed. It waits until the number has landed in the
    /// corner and the face is plain cruising, plays once, and gives way at once to anything else.
    /// Returns the cheer age and whether a running cheer was cut short this frame.
    fn section_cheer(&mut self, now: f64, scene: Scene, s: &Signals) -> (Option<f32>, bool) {
        let healthy = s.started && s.enabled && s.long_active && s.car_fresh;
        let running = self
            .section_cheer_at
            .is_some_and(|at| ((now - at) as f32) < SECTION_CHEER_SECS);
        let ended = self.prev.section_active && !s.section_active && self.section_seen;
        if !s.section_active {
            self.section_seen = false;
        } else if Self::in_section(s) {
            self.section_seen = true;
        }
        // Still in the section, or lost signals: not an end, and no cheer.
        if !healthy || s.section_active {
            self.section_end_at = None;
            self.section_number_down = None;
            self.section_cheer_at = None;
            return (None, running);
        }
        if ended {
            self.section_end_at = Some(now);
            self.section_number_down = None;
            self.section_cheer_at = None;
        }
        if s.slowing_for_target() {
            // carrot-man lets go of the section's HDA target a frame or two after the car's flag:
            // keep a fresh end through that. Anything else, or a target that stays, is a new slowdown.
            let lingering = s.source == Source::Hda
                && self
                    .section_end_at
                    .is_some_and(|end| now - end < SECTION_END_GRACE);
            if !lingering {
                self.section_end_at = None;
                self.section_cheer_at = None;
            }
            self.section_number_down = None;
            return (None, running && !lingering);
        }
        if let Some(end) = self.section_end_at {
            if self.number_up(now) || scene != Scene::Cruise {
                self.section_number_down = None;
            } else {
                self.section_number_down.get_or_insert(now);
            }
            if now - end > SECTION_CHEER_WAIT {
                self.section_end_at = None;
                self.section_number_down = None;
            } else if self.number_rest
                && self
                    .section_number_down
                    .is_some_and(|down| now - down >= NUMBER_LAND_SECS - 1e-6)
            {
                self.section_end_at = None;
                self.section_number_down = None;
                self.section_cheer_at = Some(now);
            }
        }
        let Some(age) = self.section_cheer_at.map(|at| (now - at) as f32) else {
            return (None, false);
        };
        if scene != Scene::Cruise || age >= SECTION_CHEER_SECS {
            self.section_cheer_at = None;
            return (None, scene != Scene::Cruise && age < SECTION_CHEER_SECS);
        }
        (Some(age), false)
    }

    fn cancel_speed(&mut self) {
        self.turning = false;
        self.shot = self.shot.filter(|shot| shot.scene != Scene::Speedup);
    }

    /// A limit that dithers by 1 km/h across the set speed is still the same slowdown.
    fn hold_limit_edge(&mut self, now: f64, s: &mut Signals, p: &Signals) {
        let dithering = self.slowing
            && s.source == p.source
            && s.set_kph == p.set_kph
            && p.desired_speed >= s.set_kph - 1.0
            && (s.set_kph..=s.set_kph + 1.0).contains(&s.desired_speed);
        if !dithering {
            self.edge_since = None;
        } else if now - *self.edge_since.get_or_insert(now) < Readout::BACK_HOLD {
            s.desired_speed = p.desired_speed;
        }
    }

    /// The next camera's limit comes a frame before the target leaves the one just passed, and may
    /// flip back. Another limit counts once it has stood unchanged.
    fn settle_limit(&mut self, now: f64, s: &mut Signals, p: &Signals) {
        let changed = self.slowing
            && s.slowing_for_target()
            && s.camera_limit > 0
            && p.camera_limit > 0
            && s.camera_limit != p.camera_limit;
        if !changed {
            self.next_limit = None;
            return;
        }
        let since = match self.next_limit {
            Some((limit, since)) if limit == s.camera_limit => since,
            _ => now,
        };
        self.next_limit = Some((s.camera_limit, since));
        if now - since < LIMIT_SETTLE - 1e-6 {
            s.camera_limit = p.camera_limit;
        }
    }

    /// A limit that drops out for a moment goes on: at the end of a section the source is gone for a
    /// few frames before the same camera is back.
    fn hold_release(&mut self, now: f64, s: &mut Signals, p: &Signals) {
        let mut held = *s;
        held.source = p.source;
        held.desired_speed = p.desired_speed;
        held.camera_limit = p.camera_limit;
        held.section_hold = p.section_hold;
        held.section_active = p.section_active;
        held.vturn_speed = p.vturn_speed;
        held.navi_posted = p.navi_posted;
        held.navi_target = p.navi_target;
        held.navi_bare = p.navi_bare;
        // A limit at the rounding edge has already been waited for.
        let dropped = self.slowing
            && self.edge_since.is_none()
            && !s.slowing_for_target()
            && s.set_kph == p.set_kph
            && held.slowing_for_target();
        if !dropped {
            self.release_since = None;
        } else if now - *self.release_since.get_or_insert(now) < RELEASE_HOLD - 1e-6 {
            *s = held;
        }
    }

    /// The camera being approached: its posted limit and the speed to pass it at.
    fn approach(&self, s: &Signals) -> Option<(i32, i32)> {
        if !s.camera_braking() {
            return None;
        }
        let posted = if s.camera_limit > 0 {
            s.camera_limit
        } else {
            self.announced
        };
        Some((posted, self.factor.target(posted, s)?))
    }

    /// `shown` is the set and target speed of the previous frame.
    ///
    /// While the corner shows a target, only that target can take the centre.
    fn speed_edges(&mut self, now: f64, s: &Signals, p: &Signals, shown: (i32, i32)) {
        // Match overlays even at standstill, where slowing_for_target is false.
        let limited = s.limited_by_target();
        if limited && self.turning {
            self.cancel_speed();
        }
        self.limit_edges(now, s, p, shown);
        let camera = s.camera_braking();
        if camera && p.camera_braking() {
            self.countdown.follow_target(now, s.desired_speed);
        } else if camera {
            self.countdown.restart(s.desired_speed);
            self.countdown.dir = -1;
        }
        let goal = match (s.slowing_for_target(), camera) {
            (false, _) => 0,
            (true, true) => self.countdown.kph,
            (true, false) => self.target.kph,
        };
        let prev_goal = std::mem::replace(&mut self.shown_goal, goal);
        let (set, prev_set) = (self.set.kph, shown.0);
        let valid = |kph: i32| (2..250).contains(&kph);
        let set_moved = set != prev_set && s.enabled && p.enabled && valid(set) && valid(prev_set);
        // A target that is there and moves is shown. One that appears has its slowdown's own cue,
        // and one that appears at a new speed together with a turn of the set speed is the target
        // moving. Raising the set speed over a target that was already there moves only the set.
        let arrived = goal > 0
            && prev_goal == 0
            && (s.source != p.source || goal != p.desired_speed.round() as i32);
        let goal_moved =
            goal > 0 && ((prev_goal > 0 && goal != prev_goal) || (arrived && set_moved));
        let up = self.number_up(now);
        if goal_moved {
            self.turning = false;
            self.last_speed = goal;
            self.speed_dir = if goal > prev_goal { 1 } else { -1 };
            self.show_target(now, s, p, up);
        } else if set_moved && !limited {
            self.turning = true;
            self.last_speed = set;
            self.speed_dir = if set > prev_set { 1 } else { -1 };
            self.fire(now, Scene::Speedup, true);
        }
    }

    /// The scene of a sign that shows its own number: a camera, bump or school zone.
    fn sign_scene(s: &Signals) -> Option<Scene> {
        if s.camera_braking() {
            Some(Scene::Cam)
        } else if s.bump_braking() {
            Some(Scene::Bump)
        } else if s.school_braking() {
            Some(Scene::School)
        } else {
            None
        }
    }

    /// How long `scene` keeps a number it starts with in the centre.
    const fn number_window(scene: Scene) -> Option<f64> {
        match scene {
            Scene::Cam => Some(SPEED_LANDED),
            Scene::Bump | Scene::School => Some(SIGN_LANDED),
            _ => None,
        }
    }

    /// A rolled-in number counts from the frame it is fired, before its scene is drawn.
    fn number_up(&self, now: f64) -> bool {
        let rolled = self
            .shot
            .is_some_and(|sh| sh.scene == Scene::Speedup && now - sh.start < sh.duration);
        rolled
            || Self::number_window(self.scene).is_some_and(|window| now - self.scene_start < window)
    }

    /// Puts a moved target in the centre. A camera, bump or school zone shows it in its own scene;
    /// anything else rolls it in. A number that is already up keeps going for a while instead of
    /// starting over, so a target counting down rolls in one piece.
    fn show_target(&mut self, now: f64, s: &Signals, p: &Signals, up: bool) {
        // Both entry paths share the same hold. Never revive an expired or cut cue.
        let hold = now + COUNTDOWN_HOLD;
        if let Some(own) = Self::sign_scene(s) {
            if self.camera == CameraCue::Corner {
                self.camera = CameraCue::Normal;
            }
            if self.scene == own {
                let window = Self::number_window(own).unwrap_or(SPEED_LANDED);
                self.scene_start = if up {
                    self.scene_start.max(hold - window)
                } else {
                    now
                };
                return;
            }
            // The sign scene about to start opens with its number, unless it takes over a rolling
            // number over the same sign that has just landed.
            let landed = self.scene == Scene::Speedup && Self::sign_scene(p) == Some(own);
            if Self::number_window(self.scene).is_some() || (!up && !landed) {
                return;
            }
        }
        match self.shot.as_mut().filter(|sh| sh.scene == Scene::Speedup) {
            Some(sh) if up => sh.start = sh.start.max(hold - SPEED_LANDED),
            _ => {
                self.fire(now, Scene::Speedup, true);
            }
        }
    }

    fn limit_edges(&mut self, now: f64, s: &Signals, p: &Signals, shown: (i32, i32)) {
        let camera = s.camera_braking();
        let was_camera = p.camera_braking();
        let slowing = s.slowing_for_target();
        let was_slowing = p.slowing_for_target();
        let (set, target) = (self.set.kph, self.target.kph);
        let (prev_set, prev_target) = shown;
        let valid = |v: f32| v > 1.0 && v < 250.0;
        // The limit stays announced after the car has passed it, only no longer below the set speed.
        let unlimited = s.source == Source::None || s.desired_speed >= s.set_kph;
        let can_return = s.started
            && s.enabled
            && s.long_active
            && s.car_fresh
            && !s.standstill
            && s.gear == Gear::Drive
            && valid(s.v_cruise)
            && unlimited;
        let same_limit = s.source == p.source && s.source != Source::None;
        let announced = self.announced;
        let posted = self.approach(s).map(|(posted, _)| posted);
        // Each camera is announced once: only a lower one brings the big number back.
        let lower = posted.is_some_and(|limit| announced == 0 || limit < announced);
        // It stays announced while the driver's foot overrides it and while its end is uncertain.
        // The target may drop out under the pedal and come back late: the posted limit tells.
        let same_camera = s.camera_limit > 0 && s.camera_limit == p.camera_limit;
        let overridden = s.enabled && !s.long_active && (same_limit || same_camera);
        if overridden && announced > 0 {
            self.released_at = now;
        }
        let uncertain = s.enabled && same_camera && now - self.released_at < RETURN_WAIT;
        self.announced = if slowing {
            // A higher limit in the same slowdown does not make the lowest one new again.
            match posted {
                Some(limit) if lower => limit,
                _ => announced,
            }
        } else if was_slowing || overridden || uncertain {
            announced
        } else {
            0
        };

        if slowing && !was_slowing {
            // Raised past a limit that was there already: the corner splits again by itself.
            let split = self.absorbed || (same_limit && set > prev_set);
            self.absorbed = false;
            self.cancel_speed();
            self.camera = if split || (posted.is_some() && !lower) {
                CameraCue::Corner
            } else {
                CameraCue::Normal
            };
        } else if slowing && (s.source != p.source || camera != was_camera) {
            self.cancel_speed();
            // carState can clear a school zone before carrotMan retires the HDA
            // target. Without a new camera, leave the same landed speed in its corner.
            let school_tail = camera
                && p.school_braking()
                && s.camera_limit == 0
                && target == prev_target
                && !self.number_up(now);
            self.camera = if school_tail || (posted.is_some() && !lower) {
                CameraCue::Corner
            } else {
                CameraCue::Normal
            };
        } else if camera && lower {
            self.camera = CameraCue::Normal;
        } else if !slowing && was_slowing {
            self.cancel_speed();
            self.released_at = now;
            self.absorbed = same_limit && can_return && set < prev_set;
            // The set speed comes back in the corner (`rig::CornerPair`), never through the centre.
            self.camera = CameraCue::Normal;
            return;
        }
        self.absorbed &= same_limit && can_return && target - prev_target < NEW_TARGET_KPH;
        // Only a camera announces itself here; speed_edges handles changes to the displayed target.
        if self.absorbed || (slowing && !camera) || self.camera == CameraCue::Corner {
            return;
        }
        if !s.enabled || !p.enabled || !valid(s.v_cruise) || !valid(p.v_cruise) {
            self.cancel_speed();
            return;
        }
        if !camera {
            return;
        }
        // A moving HDA candidate alone must not trigger a speed animation.
        let (a, b) = if was_camera {
            let new = match posted {
                Some(_) => lower,
                None => (target - prev_target).abs() >= NEW_TARGET_KPH,
            };
            if !new {
                return;
            }
            (target, prev_target)
        } else if (p.source == Source::Hda && p.desired_speed == p.set_kph)
            || (!was_slowing && lower && p.enabled && p.long_active)
        {
            (target, prev_set)
        } else {
            return;
        };
        if a != b || lower {
            self.last_speed = a;
            self.speed_dir = if a > b { 1 } else { -1 };
            self.fire(now, Scene::Speedup, true);
        }
    }

    /// Rising and falling edges that start one-shot reactions.
    fn edges(&mut self, now: f64, s: &Signals, p: &Signals, shown: (i32, i32)) {
        if s.started && !p.started {
            self.face_found = false;
            self.greeting_start = None;
            if s.local_hour.is_some() {
                self.greeting_due = Some(now);
            } else {
                self.greeting_due = None;
                self.fire(now, Scene::Wake, false);
            }
        }
        if !s.started {
            self.shot = None;
            self.alarm = None;
            self.greeting_due = None;
            self.greeting_start = None;
            self.arrival_played = false;
            self.arrival.reset();
            self.park_since = None;
            self.park_signal_valid = false;
            self.park_cycle_at = None;
            self.park_d_seen = false;
            self.park_question_fired = false;
            self.park_mood = ParkMood::Normal;
            self.park_prox.reset();
            self.gaze.reset_holds();
            self.drive_break.reset();
            self.cancel_pet();
            self.tap_count = 0;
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
        // A real state change supersedes the opposite shot, even inside RETRIGGER.
        if s.enabled != p.enabled {
            self.shot = self
                .shot
                .filter(|shot| !matches!(shot.scene, Scene::Engage | Scene::Disengage));
            if s.enabled {
                self.fire(now, Scene::Engage, true);
            } else if !s.critical {
                self.fire(now, Scene::Disengage, true);
            }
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
        if s.started
            && !s.standstill
            && p.standstill
            && gear != Gear::Reverse
            && s.gear != Gear::Reverse
            && !(s.enabled && p.enabled && s.long_active && !p.long_active)
        {
            self.fire(now, Scene::Go, false);
        }
        self.speed_edges(now, s, p, shown);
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
                let fired = self.fire(now, scene, false);
                if fired && scene == Scene::LaneBlocked {
                    self.blocked_side = s.blinker_side();
                }
            }
        }
    }

    /// P3/P4: what the car is doing when nothing more urgent is up.
    fn state_scene(&self, s: &Signals, gear: Gear, gas: bool, steer_override: bool) -> Scene {
        if gear == Gear::Reverse {
            Scene::GearR
        } else if s.left_blinker && s.right_blinker {
            Scene::Hazard
        } else if s.camera_braking() {
            // What holds the speed right now outranks every state that is not a warning.
            Scene::Cam
        } else if s.bump_braking() {
            Scene::Bump
        } else if s.school_braking() {
            Scene::School
        } else if s.egpu_present && s.egpu_loading && gear == Gear::Park {
            Scene::PEgpu
        } else if s.egpu_present && s.egpu_loading {
            Scene::EgpuLoading
        } else if !self.face_found && !s.face_detected {
            Scene::DmSearch
        } else if s.atc_braking() || (s.enabled && s.atc_active && !s.standstill) {
            // Stopped, the turn ahead waits for the light, the hold or the stop.
            Scene::Atc
        } else if s.curve_braking() {
            Scene::Curve
        } else if self.lead && !s.standstill {
            Scene::Lead
        } else if s.standstill && (s.brake_hold || s.events.has(Events::BRAKE_HOLD)) {
            Scene::Hold
        } else if s.standstill && matches!(s.traffic, 1 | 2) {
            Scene::TrafficLight
        } else if s.standstill && self.hold.on {
            Scene::Hold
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
        } else if s.enabled && steer_override {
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
        let corner = if s.limited_by_target() {
            // Stopped under a target, the target and the set speed both stay.
            Corner::Speed { slowing: true }
        } else if !corner_scene
            || !s.enabled
            || (s.long_active
                && matches!(s.source, Source::Bump | Source::School)
                && !(2.0..250.0).contains(&s.v_cruise))
        {
            Corner::None
        } else if s.long_active {
            Corner::Speed { slowing: false }
        } else if s.lat_active {
            Corner::Dash
        } else {
            Corner::None
        };
        let arrows = scene.engaged_scene()
            && !matches!(
                scene,
                Scene::Lane
                    | Scene::LaneBlocked
                    | Scene::BlinkOnly
                    | Scene::BlinkTurn
                    | Scene::Hazard
            );
        let blinker = if arrows { s.blinker_side() } else { 0 };
        let badge = Badge::shown(s);
        Overlays {
            bsd_left: s.started && s.left_blindspot,
            bsd_right: s.started && s.right_blindspot,
            blinker,
            lane_side: if scene == Scene::LaneBlocked {
                self.blocked_side
            } else {
                self.lane_side
            },
            wifi: s.wifi,
            corner,
            eye_on: s.lat_active,
            rolling_speed: if s.camera_braking()
                && !self.turning
                && matches!(scene, Scene::Speedup | Scene::Cam)
            {
                Some(self.countdown.kph)
            } else {
                (scene == Scene::Speedup).then_some(self.last_speed)
            },
            set_kph: Some(self.set.kph),
            target_kph: Some(self.target.kph),
            camera_countdown: s.camera_braking().then_some(self.countdown.kph),
            badge,
            react: self
                .react
                .map(|(r, at)| (r, (now - at) as f32))
                .filter(|(_, age)| (0.0..REACT_SECS).contains(age)),
            in_tunnel: self.tunnel.in_tunnel,
            ..Overlays::default()
        }
    }
}
