//! Pure state machine: (Signals, now) → which scene the face plays, how far into it, and the
//! always-on overlays. No drawing and no messaging, so every rule here is unit tested on its own.
use super::{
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
    /// Eye colour follows latActive (mint) / off (warm white).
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
pub struct Output {
    pub scene: Scene,
    /// Seconds into the scene's mockup timeline (one-shots may start part-way in).
    pub t: f32,
    pub overlays: Overlays,
    /// Direction of the last set-speed change (+1 up, -1 down).
    pub speed_dir: i8,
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

pub struct Director {
    motion: MotionEdges,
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
}

impl Default for Director {
    fn default() -> Self {
        Self::new()
    }
}

impl Director {
    pub fn new() -> Self {
        Self {
            motion: MotionEdges::default(),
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
        }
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
            self.highlight = Highlight::None;
            self.gear.since = now;
            self.face_lost_since = None;
        }
        self.last = Some(now);
        let p = self.prev;
        self.edges(now, &s, &p);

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
        let shot = self.shot.filter(|shot| now - shot.start < shot.duration);
        let gear = self.prev_gear;

        let mut timeline: Option<(f64, f64)> = None;
        let scene = if !s.started && !s.car_seen {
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
            self.state_scene(&s, gear, gas, steer_override)
        };

        // Only extend a visible look into plain cruising. Never replay the remainder
        // after another scene or an axis reaction has taken over.
        let mut overlays = self.overlays(now, scene, &s);
        let mut display = s;
        let mut scene = scene;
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
            self.scene_start = if self.scene == Scene::Speedup && scene == Scene::Limit {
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
        self.prev = s;
        Output {
            scene,
            t: t.clamp(0.0, 1.0e6) as f32,
            overlays,
            speed_dir: self.speed_dir,
            signals: display,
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
        }
        let gear = self.gear.step(now, s.gear);
        if gear != self.prev_gear {
            match gear {
                Gear::Drive => self.fire(now, Scene::GearD, false),
                Gear::Park if matches!(self.prev_gear, Gear::Drive | Gear::Reverse) => {
                    self.fire(now, Scene::GearP, false);
                }
                _ => {}
            }
            self.prev_gear = gear;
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
            && !(s.enabled && p.enabled && s.long_active && !p.long_active)
        {
            self.fire(now, Scene::Go, false);
        }
        let valid = |v: f32| v > 1.0 && v < 250.0;
        if s.enabled && p.enabled && valid(s.v_cruise) && valid(p.v_cruise) {
            let (a, b) = if s.v_cruise.round() == p.v_cruise.round() {
                match (s.camera_target(), p.camera_target()) {
                    (Some(next), Some(prev)) => (next.round(), prev.round()),
                    // a released camera drops its source with it: the number climbs back to the set speed
                    (None, Some(prev)) => (s.v_cruise.round(), prev.round()),
                    _ => (s.v_cruise.round(), p.v_cruise.round()),
                }
            } else {
                (s.v_cruise.round(), p.v_cruise.round())
            };
            if a != b {
                self.last_speed = a as i32;
                self.speed_dir = if a > b { 1 } else { -1 };
                self.fire(now, Scene::Speedup, true);
            }
        }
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
        } else if navigating(Source::Hda) && s.desired_speed < s.v_cruise {
            Scene::Limit
        } else if navigating(Source::Bump) {
            Scene::Bump
        } else if navigating(Source::School) {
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
        } else if gas {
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
        let corner = if !corner_scene || !s.enabled {
            Corner::None
        } else if s.long_active {
            Corner::Speed {
                slowing: s.source != Source::None
                    && s.desired_speed > 0.0
                    && s.desired_speed < s.v_cruise - 0.5,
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
