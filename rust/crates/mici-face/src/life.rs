//! The face's own life on top of the scene scripts: an aperiodic blink, a breath that follows the
//! drive, a mood that lingers after an event, a restrained squash & stretch, rare idle gestures and a
//! short follow-through of lids behind the gaze.
//!
//! Everything is a fixed-size `Copy` value stepped once per frame: no allocation, no clock, no OS
//! randomness. The generator is seeded from the log (`Signals::started_time`), so Road Viewer replays
//! the same face the device drew. Safety scenes (P0–P2, a big number, sleep) get no offset at all and
//! clear every transient at once.
use super::{
    math::{clamp, ease, exhale, exp, inhale, sin},
    scene::Scene,
};
use core::f32::consts::{LN_2, PI};

/// What the scene allows life to do this frame (built in `targets`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LifeCue {
    pub scene: Scene,
    /// A calm P3/P4 scene the face may decorate.
    pub calm: bool,
    /// Rare idle gestures may start (plain cruising, a far lead, standing still).
    pub idle: bool,
    /// Section control: never a smile.
    pub section: bool,
    pub stopped: bool,
    /// Preserve a fully open driving pose in low light.
    pub upper_lid_open: bool,
    pub focused: bool,
    pub slow: bool,
    pub started: bool,
    /// Blinks are held (asleep, tunnel transition, acquiring).
    pub blink_hold: bool,
    /// A P0/P1 warning owns the face: the mood is dropped, not carried past it.
    pub urgent: bool,
    /// Seats whose face the driver camera sees now, when a seat glance is allowed this frame:
    /// (driver, passenger). Both false otherwise.
    pub seats: (bool, bool),
    pub a_ego: f32,
    /// `v · yaw_rate` (m/s², + left).
    pub lateral: f32,
    pub lead: bool,
    pub lead_v: f32,
    pub hour: Option<u8>,
    pub light: f32,
    pub seed: u64,
    pub cheer: bool,
    pub jolt: bool,
}

impl Default for LifeCue {
    fn default() -> Self {
        Self {
            scene: Scene::Boot,
            calm: false,
            idle: false,
            section: false,
            stopped: false,
            upper_lid_open: false,
            focused: false,
            slow: false,
            started: false,
            blink_hold: false,
            urgent: false,
            seats: (false, false),
            a_ego: 0.0,
            lateral: 0.0,
            lead: false,
            lead_v: 0.0,
            hour: None,
            light: -1.0,
            seed: 0,
            cheer: false,
            jolt: false,
        }
    }
}

/// Additive face offsets for one frame (already faded by the calm gate).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Offsets {
    pub gx: f32,
    pub gy: f32,
    pub ew: f32,
    /// Eye height as a factor (0.0 = unchanged).
    pub eh: f32,
    pub lid_t: f32,
    pub lid_b: f32,
    pub rot: f32,
    /// The thin drooping line (`F::Droop`).
    pub droop: f32,
    /// How far that line has levelled out (`F::Level`).
    pub level: f32,
    /// The faint smile's strength: the eyes ease to the compact smiling shape.
    pub smile: f32,
    /// A seat glance: (gaze x, gaze y, strength). It replaces the gaze rather than adding to it.
    pub seat: Option<(f32, f32, f32)>,
}

/// The compact faint-smile shape (`Ew`, `Eh`, `Er`, `LidT`): a little lower than the calm eyes, never
/// the tall idle style, only the lower lids rising softly.
pub const SMILE_SHAPE: [f32; 4] = [64.0, 70.0, 31.0, 0.12];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gesture {
    None,
    /// A small head tilt to one side.
    Tilt,
    /// A short, small yawn (lids only, never the lower lid).
    Yawn,
    /// "에휴": lids sink with one deep breath out.
    Sigh,
    /// The eyes follow something across: three quick fixations.
    Chase,
    /// Shut tight once, then open.
    Squeeze,
    /// A short look up at the lead car.
    Peek,
    /// The faint calm smile (never in a section).
    Smile,
}

impl Gesture {
    pub(crate) const ALL: [Gesture; 7] = [
        Gesture::Tilt,
        Gesture::Yawn,
        Gesture::Sigh,
        Gesture::Chase,
        Gesture::Squeeze,
        Gesture::Peek,
        Gesture::Smile,
    ];
    /// The longest gesture (the smile).
    const LONGEST: f32 = 2.7;

    /// A stop keeps the short yawn and sigh of its own; driving gives them a whole breath.
    const fn secs(self, stopped: bool) -> f32 {
        match self {
            Gesture::Yawn if !stopped => 2.7,
            Gesture::Sigh if !stopped => 2.5,
            Gesture::None => 0.0,
            Gesture::Tilt => 1.6,
            Gesture::Yawn => 1.8,
            Gesture::Sigh => 1.6,
            Gesture::Chase => 1.5,
            Gesture::Squeeze => 0.6,
            Gesture::Peek => 1.2,
            Gesture::Smile => 2.6,
        }
    }
}

/// Seconds between seat glances: at least this, plus up to `SEAT_LOOK_SPREAD` (owner 2026-12-15).
pub const SEAT_LOOK_MIN: f32 = 70.0;
pub const SEAT_LOOK_SPREAD: f32 = 60.0;
/// How far the eyes slide toward a seat: a sneak peek, well short of the gaze match's 26 px.
const SEAT_LOOK_GX: f32 = 16.0;

/// A short sideways look at a seat whose face is in view: (direction, age, length).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeatLook {
    /// -1 driver side, +1 passenger side (the gaze match's convention).
    pub dir: f32,
    pub age: f32,
    pub secs: f32,
}

/// Seconds between gestures: at least this, plus up to `GESTURE_SPREAD`.
pub const GESTURE_MIN: f32 = 25.0;
pub const GESTURE_SPREAD: f32 = 40.0;
/// Restrained squash & stretch (owner 2026-12-15: no jelly): peak scale change and damping.
pub const SQUASH_MAX: f32 = 0.07;
const SQUASH_K: f32 = 180.0;
const SQUASH_ZETA: f32 = 0.78;
/// Impulse velocity for a unit peak at `SQUASH_K`/`SQUASH_ZETA` (peak ≈ 0.44 · v / ω).
const SQUASH_GAIN: f32 = 30.5;
/// Follow-through: the size group trails the gaze by this much, the lids by `LID_LAG`.
pub const SIZE_LAG: f32 = 0.06;
pub const LID_LAG: f32 = 0.10;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Blink {
    age: f32,
    close: f32,
    open: f32,
    depth: f32,
    /// Start of a second dip (double blink), seconds after the first.
    second: Option<f32>,
}

impl Blink {
    /// Shut for one 20 Hz frame at the bottom, so the device always draws the lids closed.
    const HOLD: f32 = 0.05;

    fn len(&self) -> f32 {
        self.second.unwrap_or(0.0) + self.close + Self::HOLD + self.open
    }
    fn openness(&self) -> f32 {
        let dip = |u: f32, depth: f32| -> f32 {
            if u <= 0.0 || u >= self.close + Self::HOLD + self.open {
                0.0
            } else if u < self.close {
                // closing accelerates into the shut lid
                let k = u / self.close;
                depth * k * k
            } else if u < self.close + Self::HOLD {
                depth
            } else {
                // opening decelerates out of it
                let k = 1.0 - (u - self.close - Self::HOLD) / self.open;
                depth * k * k * k
            }
        };
        let mut shut = dip(self.age, self.depth);
        if let Some(at) = self.second {
            shut = shut.max(dip(self.age - at, self.depth * 0.92));
        }
        1.0 - shut
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Life {
    pub(crate) schedule: crate::variation::Schedule,
    rng: u64,
    seed: u64,
    seeded: bool,
    next_blink: f32,
    blink: Option<Blink>,
    /// 1 open … 0 shut.
    pub openness: f32,
    phase: f32,
    period: f32,
    amp: f32,
    deep: f32,
    /// Breath on screen, about ±1 (scaled by the state's depth).
    pub breath: f32,
    /// Mood: pleasant (+) / unpleasant (-), decays with an 8 s half-life.
    pub valence: f32,
    /// Mood: tension, decays with a 3 s half-life.
    pub arousal: f32,
    bump_streak: f32,
    sq_x: f32,
    sq_v: f32,
    gesture: Gesture,
    gesture_age: f32,
    gesture_side: f32,
    last_gesture: Gesture,
    gesture_wait: f32,
    drift: (f32, f32),
    drift_to: (f32, f32),
    drift_wait: f32,
    peek: f32,
    peek_wait: f32,
    seat_look: Option<SeatLook>,
    seat_wait: f32,
    /// Set by the rig each frame: no smile or blush on the springs (a seat glance may start).
    pub neutral: bool,
    lead_v: Option<f32>,
    lead_rate: f32,
    accel: f32,
    lateral: f32,
    /// Seconds of fast saccade tuning left for the gaze springs.
    pub saccade: f32,
    cut: bool,
    cut_wait: f32,
    snap: bool,
    gate: f32,
    prev_scene: Scene,
    prev_stopped: Option<bool>,
    prev_cheer: bool,
    prev_jolt: bool,
    drive_secs: f32,
}

impl Default for Life {
    fn default() -> Self {
        Self::new()
    }
}

impl Life {
    pub fn new() -> Self {
        Self {
            schedule: Default::default(),
            rng: 0x9E37_79B9_7F4A_7C15,
            seed: 0,
            seeded: false,
            next_blink: 2.4,
            blink: None,
            openness: 1.0,
            // mid-inhale: the first frame draws the neutral breath
            phase: 0.2,
            period: 3.6,
            amp: 1.0,
            deep: 0.0,
            breath: 0.0,
            valence: 0.0,
            arousal: 0.0,
            bump_streak: 0.0,
            sq_x: 0.0,
            sq_v: 0.0,
            gesture: Gesture::None,
            gesture_age: 0.0,
            gesture_side: 1.0,
            last_gesture: Gesture::None,
            gesture_wait: GESTURE_MIN,
            drift: (0.0, 0.0),
            drift_to: (0.0, 0.0),
            drift_wait: 0.5,
            peek: 0.0,
            peek_wait: 0.0,
            seat_look: None,
            seat_wait: SEAT_LOOK_MIN,
            neutral: true,
            lead_v: None,
            lead_rate: 0.0,
            accel: 0.0,
            lateral: 0.0,
            saccade: 0.0,
            cut: false,
            cut_wait: 0.0,
            snap: false,
            gate: 0.0,
            prev_scene: Scene::Boot,
            prev_stopped: None,
            prev_cheer: false,
            prev_jolt: false,
            drive_secs: 0.0,
        }
    }

    /// xorshift64, in [0, 1).
    pub fn unit(&mut self) -> f32 {
        Self::next_unit(&mut self.rng)
    }

    pub(crate) fn next_unit(state: &mut u64) -> f32 {
        let mut x = *state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        if x == 0 {
            x = 0x9E37_79B9_7F4A_7C15;
        }
        *state = x;
        (x >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Roughly normal, mean 0, deviation 1 (three uniforms).
    fn normal(&mut self) -> f32 {
        (self.unit() + self.unit() + self.unit() - 1.5) * 2.0
    }

    fn night(cue: &LifeCue) -> bool {
        matches!(cue.hour, Some(h) if !(6..21).contains(&h))
            || (cue.light >= 0.0 && cue.light < 12.0)
    }

    fn morning(cue: &LifeCue) -> bool {
        matches!(cue.hour, Some(6..=9))
    }

    fn evening(cue: &LifeCue) -> bool {
        matches!(cue.hour, Some(17..=20))
    }

    fn blink_interval(&mut self, cue: &LifeCue) -> f32 {
        let base = clamp(3.2 * exp(0.42 * self.normal()), 1.2, 8.0);
        let mut k = 1.0;
        if cue.stopped {
            k *= 1.3;
        }
        if cue.focused {
            k *= 1.6;
        }
        if cue.slow {
            k *= 1.15;
        }
        if Self::night(cue) {
            k *= 0.85;
        }
        k *= 1.0 + 0.4 * self.arousal.max(0.0);
        base * k
    }

    fn start_blink(&mut self, cue: &LifeCue, forced: bool) {
        let mut len = 0.14 + 0.10 * self.unit();
        if Self::night(cue) {
            len *= 1.4;
        } else if Self::evening(cue) {
            len *= 1.1;
        }
        if self.drive_secs > 3600.0 {
            len *= 1.1;
        }
        let roll = self.unit();
        let (depth, second) = if forced || roll < 0.78 {
            (1.0, None)
        } else if roll < 0.93 {
            (1.0, Some(len + Blink::HOLD + 0.09))
        } else if roll < 0.98 {
            (0.5, None)
        } else {
            len = 0.35;
            (1.0, None)
        };
        if forced {
            len = 0.16;
        }
        self.blink = Some(Blink {
            age: 0.0,
            close: len * 0.4,
            open: len * 0.6,
            depth,
            second,
        });
    }

    /// A big change of eye shape: hide it behind one quick blink (blink-cut).
    pub fn request_cut(&mut self) {
        if self.cut_wait <= 0.0 && self.gate > 0.5 {
            self.cut = true;
            self.cut_wait = 1.2;
        }
    }

    /// The eyes narrow: they change shape in the open, without the blink that would have hidden it.
    pub fn drop_cut(&mut self) {
        self.cut = false;
    }

    /// A large gaze jump: fast saccade tuning, sometimes with a blink.
    pub fn gaze_jump(&mut self) {
        if self.gate < 0.5 {
            return;
        }
        self.saccade = 0.32;
        if self.blink.is_none() && self.next_blink > 0.4 && self.unit() < 0.4 {
            self.next_blink = 0.0;
        }
    }

    /// True once while the lids are shut for a pending blink-cut.
    pub fn take_snap(&mut self) -> bool {
        core::mem::take(&mut self.snap)
    }

    fn kick(&mut self, peak: f32) {
        self.sq_v += peak * SQUASH_GAIN;
    }

    /// Squash (+, wider and lower) or stretch (−, taller), within ±`SQUASH_MAX`.
    pub fn squash(&self) -> f32 {
        clamp(self.sq_x, -SQUASH_MAX, SQUASH_MAX) * self.gate
    }

    pub fn gate(&self) -> f32 {
        self.gate
    }

    pub fn gesture(&self) -> Gesture {
        self.gesture
    }

    pub fn seat_look(&self) -> Option<SeatLook> {
        self.seat_look
    }

    /// `None` before the first step; else whether life runs on `seed`'s drive.
    pub fn seeded_for(&self, seed: u64) -> Option<bool> {
        self.seeded.then_some(self.seed == seed)
    }

    /// Holds a gesture, squash and blink still for a preview frame (tests only).
    #[cfg(test)]
    pub(crate) fn pose(&mut self, gesture: Gesture, age: f32, squash: f32) {
        self.gesture = gesture;
        self.gesture_age = age;
        self.gesture_side = 1.0;
        self.gesture_wait = 1.0e6;
        self.next_blink = 1.0e6;
        self.blink = None;
        self.sq_x = squash;
        self.sq_v = 0.0;
    }

    fn clear_transients(&mut self) {
        self.gate = 0.0;
        self.gesture = Gesture::None;
        self.gesture_age = 0.0;
        self.sq_x = 0.0;
        self.sq_v = 0.0;
        self.cut = false;
        self.snap = false;
        self.deep = 0.0;
        self.saccade = 0.0;
        self.peek = 0.0;
        self.seat_look = None;
        self.drift = (0.0, 0.0);
        self.drift_to = (0.0, 0.0);
    }

    fn pick_gesture(&mut self, cue: &LifeCue) -> Gesture {
        let night = Self::night(cue);
        let mut weights = [0.0_f32; Gesture::ALL.len()];
        for (w, g) in weights.iter_mut().zip(Gesture::ALL) {
            *w = match g {
                Gesture::None => 0.0,
                Gesture::Tilt => 3.0,
                Gesture::Yawn => {
                    let mut w = 1.0;
                    if night {
                        w *= 2.0;
                    }
                    if self.drive_secs > 3600.0 {
                        w *= 1.5;
                    }
                    w
                }
                Gesture::Sigh => {
                    1.2 + 2.0 * self.bump_streak.min(2.0) + 2.0 * (-self.valence).max(0.0)
                }
                Gesture::Chase => 2.0,
                Gesture::Squeeze => 1.4,
                Gesture::Peek => {
                    if cue.lead {
                        2.0
                    } else {
                        0.0
                    }
                }
                Gesture::Smile => {
                    if cue.section {
                        0.0
                    } else {
                        3.0 + 4.0 * self.valence.max(0.0)
                    }
                }
            };
            if g == self.last_gesture {
                *w = 0.0;
            }
        }
        let total: f32 = weights.iter().sum();
        if total <= 0.0 {
            return Gesture::None;
        }
        let mut r = self.unit() * total;
        for (w, g) in weights.into_iter().zip(Gesture::ALL) {
            if r < w {
                return g;
            }
            r -= w;
        }
        Gesture::Tilt
    }

    pub(crate) fn ensure_seed(&mut self, seed: u64) {
        if self.seeded && seed != self.seed {
            // another drive: start over from its own seed
            *self = Life::new();
        }
        if !self.seeded {
            self.seed = seed;
            self.rng = seed.wrapping_mul(0x2545_F491_4F6C_DD1D) ^ 0x9E37_79B9_7F4A_7C15;
            self.seeded = true;
            for _ in 0..4 {
                self.unit();
            }
            // Independent stream: scene choices must not change with the frame rate
            // or with how many natural blinks a scripted blink suppressed.
            self.schedule.seed(self.rng);
            self.next_blink = 1.0 + 2.5 * self.unit();
            self.gesture_wait = GESTURE_MIN + GESTURE_SPREAD * self.unit();
            self.seat_wait = SEAT_LOOK_MIN + SEAT_LOOK_SPREAD * self.unit();
        }
    }

    // Reserve one frame for rounding at the maximum animation step.
    fn gesture_due(&mut self, dt: f32, cue: &LifeCue) -> bool {
        // Morning accelerates only the random wait, preserving the 25 s minimum.
        if Self::morning(cue) {
            self.gesture_wait -= (dt * 0.2).min((self.gesture_wait - GESTURE_MIN).max(0.0));
        }
        self.gesture_wait -= dt;
        if self.gesture_wait > 0.0 {
            return false;
        }
        let minimum = GESTURE_MIN + Gesture::LONGEST;
        let maximum = GESTURE_MIN + GESTURE_SPREAD - 0.25;
        let wait = GESTURE_MIN + GESTURE_SPREAD * self.unit() + Gesture::LONGEST;
        // Keep in-range draws on their original timeline. Redistribute the
        // overflow uniformly instead of piling it up at the maximum.
        self.gesture_wait = if wait > maximum {
            minimum + (maximum - minimum) * self.unit()
        } else {
            wait
        };
        true
    }

    fn start_gesture(&mut self, cue: &LifeCue) {
        if self.schedule.idle() && self.schedule.start_idle() {
            return;
        }
        self.gesture = self.pick_gesture(cue);
        self.gesture_age = 0.0;
        self.gesture_side = if self.unit() < 0.5 { -1.0 } else { 1.0 };
        if matches!(self.gesture, Gesture::Sigh | Gesture::Yawn) {
            self.deep = 1.0;
        }
        if self.gesture == Gesture::Chase {
            self.saccade = 0.32;
        }
    }

    /// Advances by `dt`. `on`: the scene lets life decorate the face this frame.
    pub fn step(&mut self, dt: f32, cue: &LifeCue, on: bool) {
        let dt = if dt.is_finite() {
            clamp(dt, 0.0, 0.25)
        } else {
            0.0
        };
        // non-finite sensor values are neutral, never a clamp bound
        let fin = |x: f32| if x.is_finite() { x } else { 0.0 };
        let cue = &LifeCue {
            a_ego: fin(cue.a_ego),
            lateral: fin(cue.lateral),
            lead_v: fin(cue.lead_v),
            light: if cue.light.is_finite() {
                cue.light
            } else {
                -1.0
            },
            ..*cue
        };
        self.ensure_seed(cue.seed);
        if cue.started && !cue.stopped {
            self.drive_secs = (self.drive_secs + dt).min(1.0e6);
        }
        // ---- mood: events add, time takes away ----
        let scene_changed = cue.scene != self.prev_scene;
        if scene_changed {
            match cue.scene {
                Scene::Cutin | Scene::HardBrake | Scene::LeadBrake | Scene::LaneBlocked => {
                    self.arousal += 0.7;
                    self.valence -= 0.3;
                }
                Scene::Fcw | Scene::Aeb | Scene::Impact | Scene::Takeover => {
                    self.arousal += 1.0;
                    self.valence -= 0.5;
                }
                Scene::Pet | Scene::Tickle => self.valence += 0.6,
                Scene::TapReact | Scene::DmFound => self.valence += 0.3,
                _ => {}
            }
            self.prev_scene = cue.scene;
        }
        if cue.cheer && !self.prev_cheer {
            self.valence += 0.6;
            self.kick(0.05);
        }
        self.prev_cheer = cue.cheer;
        if cue.jolt && !self.prev_jolt {
            self.valence -= 0.15;
            self.bump_streak += 1.0;
            self.kick(0.06);
        }
        self.prev_jolt = cue.jolt;
        if cue.urgent {
            // a warning resets the mood outright; only P2 reactions leave an afterglow
            self.valence = 0.0;
            self.arousal = 0.0;
            self.bump_streak = 0.0;
        }
        if let Some(was) = self.prev_stopped {
            if cue.started && was && !cue.stopped {
                self.kick(-0.05);
            } else if cue.started && !was && cue.stopped {
                self.kick(0.05);
            }
        }
        self.prev_stopped = Some(cue.stopped);
        self.arousal = clamp(self.arousal * exp(-dt * LN_2 / 3.0), 0.0, 1.0);
        self.valence = clamp(self.valence * exp(-dt * LN_2 / 8.0), -1.0, 1.0);
        self.bump_streak *= exp(-dt * LN_2 / 60.0);

        // ---- breath: phase accumulates so a new period never jumps ----
        let night = Self::night(cue);
        let (period, amp) = if self.arousal > 0.4 {
            (2.6, 0.6)
        } else if night {
            (4.8, 1.2)
        } else if cue.stopped {
            (4.2, 1.0)
        } else {
            (3.6, 0.8)
        };
        if !on && scene_changed && self.gate <= 0.0 {
            // life already off and another scene takes over (reverse gear → device, blind spot):
            // a natural blink of the old scene must not close the new one's first frame
            self.blink = None;
            self.openness = 1.0;
            self.next_blink = self.next_blink.max(0.8);
        }
        if !on && self.gate > 0.0 {
            // the frame life is switched off (warning, blind spot, number): a cut blink or a
            // yawn's deep breath must not carry on under the scene that took over
            self.blink = None;
            self.openness = 1.0;
            self.cut = false;
            self.snap = false;
            self.deep = 0.0;
            self.amp = self.amp.min(amp);
            self.next_blink = self.next_blink.max(0.8);
        }
        let k = 1.0 - exp(-dt / 1.5);
        self.amp += (amp + 0.6 * self.deep - self.amp) * k;
        self.phase += dt / self.period.max(0.5);
        if self.phase >= 1.0 {
            self.phase -= self.phase.floor();
            self.period = period * (1.0 + 0.08 * (2.0 * self.unit() - 1.0));
        }
        let p = self.phase;
        let wave = if p < 0.4 {
            -crate::math::cos(PI * p / 0.4)
        } else {
            crate::math::cos(PI * (p - 0.4) / 0.6)
        };
        self.breath = wave * self.amp;

        // ---- blink: a fresh gap after each one ----
        if cue.blink_hold {
            self.blink = None;
            self.next_blink = self.next_blink.max(1.5 + 1.5 * self.unit());
            self.cut = false;
        } else {
            if self.cut && self.blink.is_none() {
                self.start_blink(cue, true);
            }
            self.next_blink -= dt;
            if self.blink.is_none() && self.next_blink <= 0.0 {
                self.start_blink(cue, false);
            }
        }
        self.openness = 1.0;
        if let Some(mut b) = self.blink {
            b.age += dt;
            self.openness = b.openness();
            if self.cut && self.openness < 0.08 {
                self.cut = false;
                self.snap = on;
            }
            if b.age >= b.len() {
                // a frame too long to land inside the shut hold: give the cut up, do not retry
                self.cut = false;
                self.blink = None;
                self.next_blink = self.blink_interval(cue);
                self.openness = 1.0;
            } else {
                self.blink = Some(b);
            }
        }
        self.cut_wait = (self.cut_wait - dt).max(0.0);
        self.saccade = (self.saccade - dt).max(0.0);

        // ---- squash & stretch: one damped spring, kicked by events ----
        let n = ((dt * 240.0).ceil() as usize).clamp(1, 60);
        let h = dt / n as f32;
        let c = 2.0 * SQUASH_K.sqrt() * SQUASH_ZETA;
        for _ in 0..n {
            let a = -SQUASH_K * self.sq_x - c * self.sq_v;
            self.sq_v += a * h;
            self.sq_x += self.sq_v * h;
        }
        if !(self.sq_x.is_finite() && self.sq_v.is_finite()) {
            self.sq_x = 0.0;
            self.sq_v = 0.0;
        }

        // ---- physics, low-passed so sensor noise never shakes the eyes ----
        let k = 1.0 - exp(-dt / 0.4);
        let decel = if cue.stopped { 0.0 } else { -cue.a_ego };
        self.accel += (clamp(decel, -2.0, 2.0) - self.accel) * k;
        self.lateral += (clamp(cue.lateral, -3.0, 3.0) - self.lateral) * k;
        if cue.lead {
            if let Some(prev) = self.lead_v {
                let rate = if dt > 0.0 {
                    (cue.lead_v - prev) / dt
                } else {
                    0.0
                };
                self.lead_rate += (clamp(rate, -6.0, 6.0) - self.lead_rate) * k;
            }
            self.lead_v = Some(cue.lead_v);
        } else {
            self.lead_v = None;
            self.lead_rate = 0.0;
        }

        if !on {
            if self.schedule.idle_without_offsets() && self.gesture_due(dt, cue) {
                self.schedule.start_idle();
            }
            self.clear_transients();
            return;
        }
        self.gate = (self.gate + dt / 0.5).min(1.0);

        // lead car moves: a short look at it
        self.peek_wait = (self.peek_wait - dt).max(0.0);
        if self.peek <= 0.0 && self.peek_wait <= 0.0 && self.lead_rate.abs() > 1.5 {
            self.peek = 0.8;
            self.peek_wait = 6.0;
            self.saccade = 0.32;
        }
        self.peek = (self.peek - dt).max(0.0);

        // fixation micro-drift
        self.drift_wait -= dt;
        if self.drift_wait <= 0.0 {
            self.drift_to = (1.2 * self.unit() - 0.6, 1.0 * self.unit() - 0.5);
            self.drift_wait = 0.3 + 0.5 * self.unit();
        }
        let k = 1.0 - exp(-dt / 0.12);
        self.drift.0 += (self.drift_to.0 - self.drift.0) * k;
        self.drift.1 += (self.drift_to.1 - self.drift.1) * k;

        // rare idle gestures
        if self.gesture != Gesture::None {
            self.gesture_age += dt;
            if self.gesture_age >= self.gesture.secs(cue.stopped) {
                self.last_gesture = self.gesture;
                self.gesture = Gesture::None;
                self.deep = 0.0;
            }
        }
        if !cue.idle && self.gesture != Gesture::None {
            // the calm ended (a curve, a lane change): its gesture gives way at once
            self.gesture = Gesture::None;
            self.gesture_age = 0.0;
            self.deep = 0.0;
        }
        // a sneak peek at a seat whose face is in view
        self.seat_wait = (self.seat_wait - dt).max(0.0);
        if let Some(mut look) = self.seat_look {
            look.age += dt;
            let seen = if look.dir < 0.0 {
                cue.seats.0
            } else {
                cue.seats.1
            };
            self.seat_look = (look.age < look.secs && seen).then_some(look);
        } else if self.seat_wait <= 0.0
            && self.gesture == Gesture::None
            && !self.schedule.scripted()
            && self.neutral
            && self.valence.abs() < 0.15
            && self.arousal < 0.2
            && (cue.seats.0 || cue.seats.1)
        {
            let driver = match cue.seats {
                (true, true) => self.unit() < 0.7,
                (driver, _) => driver,
            };
            self.seat_look = Some(SeatLook {
                dir: crate::signals::seat_dir(driver),
                age: 0.0,
                secs: 1.2 + 0.6 * self.unit(),
            });
            self.seat_wait = SEAT_LOOK_MIN + SEAT_LOOK_SPREAD * self.unit();
        }
        // a seat glance falling due keeps the gestures back, so none can push it past its window
        let reserved = if self.schedule.idle() {
            crate::variation::IDLE_SECS
        } else {
            Gesture::LONGEST
        };
        let seat_due = (cue.seats.0 || cue.seats.1) && self.seat_wait < reserved;
        if (cue.idle || self.schedule.idle())
            && self.seat_look.is_none()
            && !seat_due
            && self.gesture_due(dt, cue)
        {
            self.start_gesture(cue);
        }
        if cue.section && self.gesture == Gesture::Smile {
            self.gesture = Gesture::None;
        }
    }

    /// The offsets for this frame. `bump`: the speed-bump scene (its sigh deepens with each bump).
    pub fn offsets(&self, cue: &LifeCue) -> Offsets {
        let g = self.gate;
        if g <= 0.0 {
            return Offsets::default();
        }
        let mut o = Offsets {
            gx: self.drift.0 - 1.0 * self.lateral,
            gy: self.drift.1 + clamp(1.0 * self.accel, -2.0, 2.0) - 2.0 * self.arousal,
            eh: 0.05 * self.arousal,
            ..Offsets::default()
        };
        if !cue.section {
            o.lid_b += 0.08 * self.valence.max(0.0);
        }
        o.lid_t += 0.05 * (-self.valence).max(0.0);
        if cue.scene == Scene::Bump {
            o.lid_t += (0.04 * self.bump_streak).min(0.1);
        }
        if Self::morning(cue) {
            o.lid_t -= 0.03;
        } else if Self::night(cue) && (cue.stopped || !cue.upper_lid_open) {
            o.lid_t += 0.06;
        }
        if let Some(look) = self.seat_look {
            // glide over (0.4 s), hold, glide back (0.5 s): eased both ways, gaze only
            let k = ease(look.age / 0.4) * ease((look.secs - look.age) / 0.5);
            o.seat = Some((look.dir * SEAT_LOOK_GX, 1.5, k));
        } else if self.peek > 0.0 {
            let q = 1.0 - self.peek / 0.8;
            o.gy -= 4.0 * sin(PI * q);
        }
        let d = self.gesture.secs(cue.stopped);
        let a = self.gesture_age;
        // in over 30 %, out over 40 %: a held, eased bell
        let bell = ease(a / (0.3 * d)) * ease((d - a) / (0.4 * d));
        let side = self.gesture_side;
        // back with the head, then down again on the breath, and the eyes open from there
        let up = inhale(a / (0.36 * d));
        let down = exhale((a - 0.46 * d) / (0.32 * d));
        let line = up * (1.0 - ease((a - 0.82 * d) / (0.18 * d)));
        match self.gesture {
            Gesture::None => {}
            Gesture::Tilt => {
                o.rot += 0.06 * side * bell;
                o.gx += 4.0 * side * bell;
            }
            Gesture::Yawn => {
                let y = sin(PI * clamp(a / d, 0.0, 1.0));
                o.lid_t += 0.42 * y;
                o.eh += 0.04 * y;
                // the head goes back and the eyes sag on the way up; a stop keeps its own face
                if cue.stopped {
                    o.gy -= 3.0 * y;
                } else {
                    o.gy -= 13.0 * (up - down);
                    o.droop += line;
                    o.level += down;
                }
            }
            Gesture::Sigh => {
                o.lid_t += 0.22 * bell;
                o.eh -= 0.06 * bell;
                if cue.stopped {
                    o.gy += 3.0 * bell;
                } else {
                    o.gy -= 13.0 * (up - down);
                    o.droop += line;
                    o.level += down;
                }
            }
            Gesture::Chase => {
                // three fixations, each landed with a saccade
                let step = clamp((a / d * 3.0).floor(), 0.0, 2.0);
                let to = [-9.0, 2.0, 10.0][step as usize] * side;
                o.gx += to * ease(a / 0.2) * ease((d - a) / 0.3);
            }
            Gesture::Squeeze => {
                let y = sin(PI * clamp(a / d, 0.0, 1.0));
                o.lid_t += 0.9 * y * y;
            }
            Gesture::Peek => {
                o.gy -= 6.0 * bell;
            }
            Gesture::Smile => {
                if !cue.section {
                    o.lid_b += 0.3 * bell;
                    o.gy += 3.0 * bell;
                    o.smile = bell;
                }
            }
        }
        Offsets {
            gx: o.gx * g,
            gy: o.gy * g,
            ew: o.ew * g,
            eh: o.eh * g,
            lid_t: o.lid_t * g,
            lid_b: if cue.section { 0.0 } else { o.lid_b * g },
            rot: o.rot * g,
            droop: o.droop * g,
            level: o.level * g,
            smile: if cue.section { 0.0 } else { o.smile * g },
            seat: o.seat.map(|(x, y, k)| (x, y, k * g)),
        }
    }
}

/// Axes that trail the gaze: the size group, then the lids.
pub const LAG_AXES: usize = 7;
const LAG_SLOTS: usize = 16;

/// A short delay line for the shape and lid targets (follow-through).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lag {
    times: [f32; LAG_SLOTS],
    values: [[f32; LAG_AXES]; LAG_SLOTS],
    head: usize,
    clock: f32,
    filled: bool,
}

impl Default for Lag {
    fn default() -> Self {
        Self {
            times: [0.0; LAG_SLOTS],
            values: [[0.0; LAG_AXES]; LAG_SLOTS],
            head: 0,
            clock: 0.0,
            filled: false,
        }
    }
}

impl Lag {
    /// Forgets the past: the next frame passes straight through.
    pub fn reset(&mut self) {
        self.filled = false;
    }

    /// Records `now` and returns each axis as it was `delays[i]` seconds ago.
    pub fn push(
        &mut self,
        dt: f32,
        now: [f32; LAG_AXES],
        delays: [f32; LAG_AXES],
    ) -> [f32; LAG_AXES] {
        self.clock += dt.max(0.0);
        if self.clock > 1.0e5 {
            let shift = self.clock;
            for t in &mut self.times {
                *t -= shift;
            }
            self.clock = 0.0;
        }
        if !self.filled {
            self.times = [self.clock; LAG_SLOTS];
            self.values = [now; LAG_SLOTS];
            self.filled = true;
        }
        self.head = (self.head + 1) % LAG_SLOTS;
        self.times[self.head] = self.clock;
        self.values[self.head] = now;
        let mut out = now;
        for (axis, (slot, delay)) in out.iter_mut().zip(delays).enumerate() {
            // newest sample at or before `want`, rounded to the nearest frame (so a clock that reads
            // 0.0499999 instead of 0.05 picks the same sample), else the oldest kept
            let want = self.clock - delay + 0.5 * dt.max(0.0);
            let mut pick = None;
            for back in 0..LAG_SLOTS {
                let i = (self.head + LAG_SLOTS - back) % LAG_SLOTS;
                if self.times[i] <= want {
                    pick = Some(i);
                    break;
                }
            }
            let i = pick.unwrap_or((self.head + 1) % LAG_SLOTS);
            *slot = self.values[i][axis];
        }
        out
    }
}

/// Mixes the size factor into a width/height pair (volume kept).
pub fn squash_scale(s: f32) -> (f32, f32) {
    (1.0 + s, 1.0 - 0.6 * s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        player::FacePlayer,
        rig::F,
        signals::{Gear, Signals},
        targets::{p, targets, DAY},
    };

    const DT: f32 = 0.05;

    fn calm() -> LifeCue {
        LifeCue {
            scene: Scene::Cruise,
            calm: true,
            idle: true,
            started: true,
            seed: 42,
            ..LifeCue::default()
        }
    }

    fn driving() -> Signals {
        Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            enabled: true,
            engageable: true,
            lat_active: true,
            long_active: true,
            gear: Gear::Drive,
            v_ego: 20.0,
            v_cruise: 80.0,
            set_kph: 80.0,
            face_detected: true,
            started_time: 1234.5,
            ..Signals::NEUTRAL
        }
    }

    /// Blink starts over `secs` of calm life.
    fn blinks(life: &mut Life, cue: &LifeCue, secs: f32) -> Vec<(f32, f32)> {
        let mut out = Vec::new();
        let (mut shut, mut was_open, mut t) = (1.0_f32, true, 0.0);
        let mut start = 0.0;
        for _ in 0..(secs / DT) as usize {
            life.step(DT, cue, true);
            t += DT;
            let open = life.openness > 0.999;
            if was_open && !open {
                start = t;
                shut = 1.0;
            }
            shut = shut.min(life.openness);
            if !was_open && open {
                out.push((start, shut));
            }
            was_open = open;
        }
        out
    }

    #[test]
    fn blinks_are_aperiodic_with_doubles_and_half_blinks() {
        let mut life = Life::new();
        let seen = blinks(&mut life, &calm(), 600.0);
        assert!(seen.len() > 100, "{} blinks in 10 min", seen.len());
        let gaps: Vec<f32> = seen.windows(2).map(|w| w[1].0 - w[0].0).collect();
        let (lo, hi) = gaps
            .iter()
            .fold((f32::MAX, 0.0_f32), |(lo, hi), g| (lo.min(*g), hi.max(*g)));
        // nothing like the old 3.7 s metronome
        assert!(lo < 2.0 && hi > 5.5, "gaps {lo}..{hi}");
        assert!(seen.iter().any(|b| b.1 > 0.3 && b.1 < 0.7), "a half blink");
        assert!(
            seen.iter().all(|b| b.1 < 0.7),
            "every blink closes at least halfway"
        );
    }

    #[test]
    fn the_same_seed_replays_the_same_life_and_another_seed_does_not() {
        let run = |seed: u64| {
            let mut life = Life::new();
            let cue = LifeCue { seed, ..calm() };
            blinks(&mut life, &cue, 120.0)
                .into_iter()
                .map(|b| (b.0 * 100.0).round() as i32)
                .collect::<Vec<_>>()
        };
        assert_eq!(run(7), run(7));
        assert_ne!(run(7), run(8));
    }

    #[test]
    fn breath_follows_the_state_without_jumps() {
        let mut life = Life::new();
        let mut cue = calm();
        let mut last = 0.0_f32;
        let (mut lo, mut hi) = (0.0_f32, 0.0_f32);
        for i in 0..2400 {
            cue.stopped = i > 800;
            cue.hour = (i > 1600).then_some(23);
            life.step(DT, &cue, true);
            if i > 0 {
                assert!((life.breath - last).abs() < 0.2, "a jump at {i}");
            }
            last = life.breath;
            lo = lo.min(life.breath);
            hi = hi.max(life.breath);
        }
        assert!(lo < -0.7 && hi > 0.7);
    }

    #[test]
    fn squash_is_restrained_and_settles_quickly() {
        let mut life = Life::new();
        let mut cue = calm();
        life.step(DT, &cue, true);
        for _ in 0..20 {
            life.step(DT, &cue, true);
        }
        // an event: the car stops
        cue.stopped = true;
        let mut peak = 0.0_f32;
        let mut crossings = 0;
        let mut prev = 0.0_f32;
        for i in 0..40 {
            life.step(DT, &cue, true);
            let s = life.squash();
            peak = peak.max(s.abs());
            if i > 0 && (s > 0.004) != (prev > 0.004) {
                crossings += 1;
            }
            prev = s;
        }
        // owner 2026-12-15: 5–8 % at most, one soft overshoot, no jelly
        assert!(peak > 0.02 && peak <= SQUASH_MAX + 1e-6, "peak {peak}");
        assert!(crossings <= 2, "{crossings} crossings");
        assert!(life.squash().abs() < 0.002, "settled: {}", life.squash());
    }

    #[test]
    fn a_warning_takes_everything_back_at_once() {
        let mut life = Life::new();
        let mut cue = calm();
        for _ in 0..(120.0 / DT) as usize {
            life.step(DT, &cue, true);
        }
        cue.stopped = true;
        life.step(DT, &cue, true);
        cue.scene = Scene::Fcw;
        cue.calm = false;
        cue.urgent = true;
        life.step(DT, &cue, false);
        assert_eq!(life.offsets(&cue), Offsets::default());
        assert_eq!(life.squash(), 0.0);
        assert_eq!(life.gesture(), Gesture::None);
        // audit R2 Major 2: a P0/P1 warning drops the mood outright, no afterglow past it
        assert_eq!((life.valence, life.arousal), (0.0, 0.0));
        cue = calm();
        for _ in 0..20 {
            life.step(DT, &cue, true);
        }
        assert!(
            life.offsets(&cue).eh.abs() < 1e-6,
            "no fright carried past a warning"
        );
    }

    /// A P2 reaction (a cut-in) is not a warning: its fright lingers in the calm that follows.
    #[test]
    fn a_cut_in_leaves_a_short_afterglow() {
        let mut life = Life::new();
        let mut cue = calm();
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        cue.scene = Scene::Cutin;
        cue.calm = false;
        life.step(DT, &cue, false);
        assert!(life.arousal > 0.6);
        cue = calm();
        for _ in 0..20 {
            life.step(DT, &cue, true);
        }
        assert!(life.offsets(&cue).eh > 0.02, "wider eyes after the cut-in");
        for _ in 0..(30.0 / DT) as usize {
            life.step(DT, &cue, true);
        }
        assert!(life.arousal < 0.01);
    }

    /// Audit R2 Major 1: an amber warning or a blind spot during a blink-cut opens the eyes at once.
    #[test]
    fn switching_life_off_opens_a_cut_blink_at_once() {
        let mut life = Life::new();
        let cue = calm();
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.next_blink = 100.0;
        life.request_cut();
        life.step(DT, &cue, true);
        assert!(
            life.openness < 0.9,
            "the cut blink is closing: {}",
            life.openness
        );
        let off = LifeCue { calm: false, ..cue };
        life.step(DT, &off, false);
        assert_eq!(life.openness, 1.0);
        assert!(life.blink.is_none() && !life.cut && !life.take_snap());
        for _ in 0..10 {
            life.step(DT, &off, false);
            assert_eq!(life.openness, 1.0);
        }
    }

    /// Audit R2 Major 2: a yawn cut short by a warning leaves no deep breath behind.
    #[test]
    fn a_warning_cuts_a_yawn_and_its_deep_breath() {
        let mut life = Life::new();
        let cue = calm();
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.pose(Gesture::Yawn, 0.0, 0.0);
        life.deep = 1.0;
        for _ in 0..20 {
            life.step(DT, &cue, true);
        }
        assert!(life.amp > 0.9, "deep breath: {}", life.amp);
        let warn = LifeCue {
            scene: Scene::Fcw,
            calm: false,
            urgent: true,
            ..cue
        };
        life.step(DT, &warn, false);
        assert_eq!(life.deep, 0.0);
        assert!(
            life.amp <= 0.8 + 1e-6,
            "breath back to the plain depth: {}",
            life.amp
        );
        assert_eq!(life.gesture(), Gesture::None);
    }

    /// Audit R2 Minor 1: at 0.15 s frames a cut blink may never be sampled shut; it gives up
    /// instead of restarting forever.
    #[test]
    fn a_cut_missed_at_a_low_frame_rate_is_given_up() {
        let mut life = Life::new();
        let cue = calm();
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.next_blink = 100.0;
        life.request_cut();
        let mut blinking = 0;
        for _ in 0..20 {
            life.step(0.15, &cue, true);
            blinking += usize::from(life.blink.is_some());
        }
        assert!(!life.cut);
        assert!(blinking <= 2, "{blinking} blinking frames");
    }

    #[test]
    fn gestures_are_rare_varied_and_never_a_smile_in_a_section() {
        for section in [false, true] {
            let mut life = Life::new();
            let cue = LifeCue {
                section,
                lead: true,
                ..calm()
            };
            let mut starts = Vec::new();
            let mut last = Gesture::None;
            for i in 0..(1800.0 / DT) as usize {
                life.step(DT, &cue, true);
                let g = life.gesture();
                if g != Gesture::None && g != last {
                    starts.push((i as f32 * DT, g));
                }
                last = g;
                let o = life.offsets(&cue);
                if section {
                    assert_eq!(o.lid_b, 0.0);
                    assert_eq!(o.smile, 0.0);
                }
            }
            assert!(
                (20..=75).contains(&starts.len()),
                "{} gestures in 30 min",
                starts.len()
            );
            assert!(starts
                .windows(2)
                .all(|w| w[1].0 - w[0].0 >= GESTURE_MIN && w[0].1 != w[1].1));
            let kinds = Gesture::ALL
                .iter()
                .filter(|g| starts.iter().any(|s| s.1 == **g))
                .count();
            assert!(kinds >= 5, "{kinds} kinds");
            assert_eq!(
                starts.iter().any(|s| s.1 == Gesture::Smile),
                !section,
                "section {section}"
            );
        }
    }

    #[test]
    fn the_lag_trails_by_whole_frames() {
        let mut lag = Lag::default();
        let delays = [
            SIZE_LAG, SIZE_LAG, SIZE_LAG, LID_LAG, LID_LAG, LID_LAG, LID_LAG,
        ];
        let mut out = [0.0; LAG_AXES];
        for i in 0..10 {
            out = lag.push(DT, [i as f32; LAG_AXES], delays);
        }
        assert_eq!(out[0], 8.0);
        assert_eq!(out[3], 7.0);
        lag.reset();
        assert_eq!(lag.push(DT, [42.0; LAG_AXES], delays), [42.0; LAG_AXES]);
    }

    /// The lids trail the gaze: on a style change the gaze starts first, the size and lids follow.
    #[test]
    fn the_gaze_leads_and_the_lids_follow() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..200 {
            face.step(0.05, &driving());
        }
        assert!(face.rig.life.gate() > 0.99);
        // drive the rig directly: a new look with a new gaze and new lids in the same frame
        let mut tg = face.rig.targets;
        tg.face[F::Gx as usize] += 20.0;
        tg.face[F::LidT as usize] = 0.5;
        let before = face.rig.face[F::LidT as usize].t;
        face.rig.update(0.05, 10.0, tg);
        assert!(face.rig.face[F::Gx as usize].t > tg.face[F::Gx as usize] - 2.0);
        assert!(
            (face.rig.face[F::LidT as usize].t - before).abs() < 0.1,
            "lids wait"
        );
        face.rig.update(0.05, 10.05, tg);
        face.rig.update(0.05, 10.1, tg);
        assert!(face.rig.face[F::LidT as usize].t > 0.45, "then follow");
    }

    /// Audit R2 Major 3: a smile on the springs when section control starts is gone that frame,
    /// with nothing left in the follow-through delay line to bring it back.
    #[test]
    fn section_control_clears_a_smile_on_entry() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..200 {
            face.step(0.05, &driving());
        }
        face.rig.life.pose(Gesture::Smile, 1.0, 0.0);
        for _ in 0..4 {
            face.step(0.05, &driving());
        }
        assert!(face.rig.face[F::LidB as usize].x > 0.1, "smiling first");
        let section = Signals {
            section_active: true,
            ..driving()
        };
        for frame in 0..10 {
            let out = face.step(0.05, &section);
            assert_eq!(out.scene, Scene::Cruise);
            let lid_b = face.rig.face[F::LidB as usize];
            assert_eq!(
                (lid_b.x, lid_b.v, lid_b.t),
                (0.0, 0.0, 0.0),
                "frame {frame}"
            );
        }
    }

    /// Audit R2 Minor 3: life stays off until the returning number is below the painter's 0.02.
    #[test]
    fn life_waits_for_the_number_to_be_gone() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..200 {
            face.step(0.05, &driving());
        }
        let tg = face.rig.targets;
        let nm = &mut face.rig.face[F::Nm as usize];
        (nm.x, nm.v, nm.t) = (0.03, 0.0, 0.03);
        face.rig.update(0.05, 10.0, tg);
        assert_eq!(face.rig.life.gate(), 0.0, "off at Nm 0.03");
        let nm = &mut face.rig.face[F::Nm as usize];
        (nm.x, nm.v, nm.t) = (0.01, 0.0, 0.0);
        face.rig.update(0.05, 10.05, tg);
        assert!(face.rig.life.gate() > 0.0, "on again below 0.02");
    }

    /// Stop and Hold are calm too: the stop's squash, breath and gestures play there (the resting
    /// timeline snaps the lid springs, and life's offsets ride on those targets).
    #[test]
    fn a_stop_squashes_once_and_stays_alive() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..200 {
            face.step(0.05, &driving());
        }
        let stopped = Signals {
            standstill: true,
            v_ego: 0.0,
            ..driving()
        };
        let mut peak = 0.0_f32;
        let mut scene = Scene::Cruise;
        for _ in 0..60 {
            scene = face.step(0.05, &stopped).scene;
            peak = peak.max(face.rig.life.squash());
        }
        assert!(matches!(scene, Scene::Stop | Scene::Hold), "{scene:?}");
        assert!(face.rig.life.gate() > 0.9, "life runs in a stop");
        assert!(peak > 0.02 && peak <= SQUASH_MAX, "stop squash {peak}");
    }

    /// Audit R3 Major 1: a wink's lower lids and blush on the springs vanish when section control
    /// starts, not only the smile's LidB.
    #[test]
    fn section_control_clears_a_wink_and_its_blush_on_entry() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..100 {
            face.step(0.05, &driving());
        }
        for key in [F::LbL, F::LbR] {
            let spring = &mut face.rig.face[key as usize];
            (spring.x, spring.v) = (0.2, 0.5);
        }
        let blush = &mut face.rig.props[p::BLUSH];
        (blush.x, blush.v) = (0.5, 1.0);
        let section = Signals {
            section_active: true,
            ..driving()
        };
        face.step(0.05, &section);
        for key in [F::LbL, F::LbR, F::LidB] {
            let spring = face.rig.face[key as usize];
            assert_eq!((spring.x, spring.v, spring.t), (0.0, 0.0, 0.0), "{key:?}");
        }
        let blush = face.rig.props[p::BLUSH];
        assert_eq!((blush.x, blush.v, blush.t), (0.0, 0.0, 0.0));
    }

    /// Audit R3 Major 2: a squeeze at its peak in a stop, then FCW: the warning's lids from frame one.
    #[test]
    fn a_warning_after_a_squeeze_shows_its_eyes_at_once() {
        let stopped = Signals {
            standstill: true,
            v_ego: 0.0,
            ..driving()
        };
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..100 {
            face.step(0.05, &driving());
        }
        for _ in 0..60 {
            face.step(0.05, &stopped);
        }
        face.rig.life.pose(Gesture::Squeeze, 0.0, 0.0);
        for _ in 0..6 {
            face.step(0.05, &stopped);
        }
        assert!(
            face.rig.v(F::LidT) > 0.6,
            "squeezed: {}",
            face.rig.v(F::LidT)
        );
        let fcw = Signals {
            fcw: true,
            ..stopped
        };
        let out = face.step(0.05, &fcw);
        assert!(
            out.scene.layer() <= crate::scene::Layer::P1,
            "{:?}",
            out.scene
        );
        let want = targets(&out, &DAY).face[F::LidT as usize];
        assert!(
            (face.rig.v(F::LidT) - want).abs() < 1e-3,
            "{} vs {want}",
            face.rig.v(F::LidT)
        );
    }

    /// Audit R3 Minor 1: a seek back (or another drive) restarts life with the scenes.
    #[test]
    fn a_seek_or_a_new_drive_restarts_life() {
        let mut face = FacePlayer::new();
        face.step_at(100.0, &driving());
        for i in 1..200 {
            face.step_at(100.0 + f64::from(i) * 0.05, &driving());
        }
        face.rig.life.pose(Gesture::Tilt, 0.5, 0.0);
        face.step_at(50.0, &driving());
        assert_eq!(face.rig.life.gesture(), Gesture::None, "seek back");
        face.rig.life.pose(Gesture::Tilt, 0.5, 0.0);
        let other = Signals {
            started_time: 9999.0,
            ..driving()
        };
        face.step_at(50.05, &other);
        assert_eq!(face.rig.life.gesture(), Gesture::None, "new drive");
        assert_eq!(face.rig.life.seed, 9999.0_f64.to_bits());
    }

    /// Audit R3 Minor 2: with life already off, a change of scene opens a natural blink at once.
    #[test]
    fn a_new_blocking_scene_opens_a_blink_at_once() {
        let mut life = Life::new();
        let off = LifeCue {
            scene: Scene::GearR,
            calm: false,
            ..calm()
        };
        for _ in 0..10 {
            life.step(DT, &off, false);
        }
        life.next_blink = 0.0;
        life.step(DT, &off, false);
        assert!(life.openness < 1.0, "a natural blink in reverse");
        let device = LifeCue {
            scene: Scene::Device,
            ..off
        };
        life.step(DT, &device, false);
        assert_eq!(life.openness, 1.0);
        assert!(life.blink.is_none());
    }

    /// Audit R3 Minor 3: a gesture of plain cruising stops when a curve or a lane change takes over.
    #[test]
    fn leaving_the_idle_calm_cancels_the_gesture() {
        let mut life = Life::new();
        let cue = calm();
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.pose(Gesture::Squeeze, 0.1, 0.0);
        let curve = LifeCue {
            scene: Scene::Curve,
            idle: false,
            ..cue
        };
        life.step(DT, &curve, true);
        assert_eq!(life.gesture(), Gesture::None);
        assert_eq!(life.offsets(&curve).lid_t, 0.0);
    }

    /// Audit R3 Minor 4: a NaN yaw rate (or a_ego) is neutral, not a full lean to one side.
    #[test]
    fn non_finite_motion_is_neutral() {
        let s = Signals {
            yaw_rate: Some(f32::NAN),
            a_ego: f32::NAN,
            ..driving()
        };
        let mut face = FacePlayer::new();
        let out = face.step(0.0, &s);
        let cue = targets(&out, &DAY).life;
        assert_eq!((cue.lateral, cue.a_ego), (0.0, 0.0));
        let mut life = Life::new();
        let raw = LifeCue {
            lateral: f32::NAN,
            a_ego: f32::INFINITY,
            ..calm()
        };
        for _ in 0..40 {
            life.step(DT, &raw, true);
        }
        let o = life.offsets(&raw);
        assert!(o.gx.abs() < 1.0 && o.gy.abs() < 1.0, "{o:?}");
    }

    /// Seat-glance starts over `secs` of calm with `seats` in view: (time, direction).
    fn seat_looks(seed: u64, seats: (bool, bool), secs: f32) -> (Vec<(f32, f32)>, Life) {
        let mut life = Life::new();
        let cue = LifeCue {
            seats,
            seed,
            ..calm()
        };
        let mut starts = Vec::new();
        let mut was = false;
        for i in 0..(secs / DT) as usize {
            life.step(DT, &cue, true);
            let now = life.seat_look();
            if let (Some(look), false) = (now, was) {
                starts.push((i as f32 * DT, look.dir));
                // a glance moves the gaze only: no smile, lids or blush
                let o = life.offsets(&cue);
                assert_eq!((o.lid_b, o.smile), (0.0, 0.0));
            }
            was = now.is_some();
        }
        (starts, life)
    }

    /// Owner 2026-12-15 sneak peek: only at seats whose face is seen, 70–130 s apart, about
    /// 70 / 30 driver / passenger when both are there.
    #[test]
    fn seat_glances_pick_seen_seats_and_keep_their_spacing() {
        assert!(
            seat_looks(1, (false, false), 900.0).0.is_empty(),
            "no face, no glance"
        );
        let (driver, _) = seat_looks(2, (true, false), 900.0);
        let (passenger, _) = seat_looks(3, (false, true), 900.0);
        assert!(
            driver.len() >= 6 && driver.iter().all(|l| l.1 < 0.0),
            "{driver:?}"
        );
        assert!(passenger.len() >= 6 && passenger.iter().all(|l| l.1 > 0.0));
        let mut both = Vec::new();
        for seed in 10..30 {
            both.extend(seat_looks(seed, (true, true), 900.0).0);
        }
        let share = both.iter().filter(|l| l.1 < 0.0).count() as f32 / both.len() as f32;
        assert!((0.6..0.8).contains(&share), "driver share {share}");
        for (starts, _) in [seat_looks(4, (true, true), 1800.0)] {
            for w in starts.windows(2) {
                let gap = w[1].0 - w[0].0;
                // audit R4 Minor 2: gestures never push a glance past its window
                assert!(
                    (SEAT_LOOK_MIN..=SEAT_LOOK_MIN + SEAT_LOOK_SPREAD + 2.0 * DT).contains(&gap),
                    "{gap}"
                );
            }
        }
    }

    /// The glance slides over and back with eased ends, about 16 px, and yields at once to a
    /// warning, a big number, a blind spot (life off) or the face looking back (gaze match: off).
    #[test]
    fn a_seat_glance_is_gentle_and_yields_at_once() {
        let (_, mut life) = seat_looks(5, (true, false), 0.0);
        let cue = LifeCue {
            seats: (true, false),
            ..calm()
        };
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.seat_wait = 0.0;
        let mut peak = 0.0_f32;
        let mut last = 0.0_f32;
        let mut started = false;
        for _ in 0..50 {
            life.step(DT, &cue, true);
            let gx = life.offsets(&cue).seat.map_or(0.0, |(x, _, k)| x * k);
            assert!((gx - last).abs() < 3.5, "smooth: {last} -> {gx}");
            last = gx;
            peak = peak.min(gx);
            started |= life.seat_look().is_some();
        }
        assert!(started && (-17.0..-12.0).contains(&peak), "peak {peak}");
        assert!(life.seat_look().is_none(), "back to the front");
        // yields: life switched off (gaze match, warning, number, blind spot)
        life.seat_wait = 0.0;
        life.step(DT, &cue, true);
        assert!(life.seat_look().is_some());
        let gaze = LifeCue {
            scene: Scene::GazeMatch,
            calm: false,
            ..cue
        };
        life.step(DT, &gaze, false);
        assert!(life.seat_look().is_none());
        assert_eq!(life.offsets(&gaze), Offsets::default());
        // and the face leaving the view ends it too
        life.seat_wait = 0.0;
        for _ in 0..20 {
            life.step(DT, &cue, true);
        }
        life.seat_wait = 0.0;
        life.seat_look = Some(SeatLook {
            dir: -1.0,
            age: 0.3,
            secs: 1.5,
        });
        let gone = LifeCue {
            seats: (false, false),
            ..cue
        };
        life.step(DT, &gone, true);
        assert!(life.seat_look().is_none());
    }

    /// The seats reach life only with fresh driver-camera data in a calm drive or stop.
    #[test]
    fn seat_glances_need_fresh_faces_and_a_calm_drive() {
        let face = crate::signals::SeatGaze {
            face_prob: 0.95,
            ..crate::signals::SeatGaze::INACTIVE
        };
        let base = Signals {
            dm_gaze_fresh: true,
            dm_driver_gaze: face,
            ..driving()
        };
        let seats = |s: Signals| {
            let mut player = FacePlayer::new();
            let mut out = player.step(0.0, &s);
            for _ in 0..80 {
                out = player.step(0.05, &s);
            }
            (out.scene, targets(&out, &DAY).life.seats)
        };
        let (scene, seen) = seats(base);
        assert_eq!(scene, Scene::Cruise);
        assert_eq!(seen, (true, false));
        let both = Signals {
            dm_passenger_gaze: face,
            ..base
        };
        assert_eq!(seats(both).1, (true, true));
        for s in [
            Signals {
                dm_gaze_fresh: false,
                ..base
            },
            Signals {
                dm_driver_gaze: crate::signals::SeatGaze::INACTIVE,
                ..base
            },
            Signals {
                left_blinker: true,
                ..base
            },
        ] {
            assert_eq!(seats(s).1, (false, false), "{s:?}");
        }
    }

    fn stopped() -> Signals {
        Signals {
            standstill: true,
            v_ego: 0.0,
            ..driving()
        }
    }

    /// Audit R4 Major 1: a squeeze in a stop, then a seek back that lands on FCW: the warning's
    /// lids show on that very (dt = 0) frame.
    #[test]
    fn a_seek_onto_a_warning_shows_its_lids_at_once() {
        let mut face = FacePlayer::new();
        face.step_at(100.0, &driving());
        for i in 1..100 {
            face.step_at(100.0 + f64::from(i) * 0.05, &driving());
        }
        for i in 0..60 {
            face.step_at(105.0 + f64::from(i) * 0.05, &stopped());
        }
        face.rig.life.pose(Gesture::Squeeze, 0.0, 0.0);
        for i in 0..6 {
            face.step_at(108.0 + f64::from(i) * 0.05, &stopped());
        }
        assert!(face.rig.v(F::LidT) > 0.6, "squeezed");
        let fcw = Signals {
            fcw: true,
            ..stopped()
        };
        let out = face.step_at(50.0, &fcw);
        assert!(
            out.scene.layer() <= crate::scene::Layer::P1,
            "{:?}",
            out.scene
        );
        let want = targets(&out, &DAY).face[F::LidT as usize];
        assert!(
            (face.rig.v(F::LidT) - want).abs() < 1e-3,
            "{} vs {want}",
            face.rig.v(F::LidT)
        );
    }

    fn seen_face() -> crate::signals::SeatGaze {
        crate::signals::SeatGaze {
            face_prob: 0.95,
            ..crate::signals::SeatGaze::INACTIVE
        }
    }

    fn seats_after(s: Signals) -> (Scene, (bool, bool)) {
        let mut player = FacePlayer::new();
        let mut out = player.step(0.0, &s);
        for _ in 0..80 {
            out = player.step(0.05, &s);
        }
        (out.scene, targets(&out, &DAY).life.seats)
    }

    /// Audit R4 Major 2: no seat glance while really slowing or running up to the lead.
    #[test]
    fn no_seat_glance_while_slowing_or_closing_in() {
        let base = Signals {
            dm_gaze_fresh: true,
            dm_driver_gaze: seen_face(),
            ..driving()
        };
        assert_eq!(seats_after(base).1, (true, false));
        let braking = Signals {
            a_ego: -1.0,
            ..base
        };
        assert_eq!(seats_after(braking).1, (false, false));
        let closing = Signals {
            lead: true,
            lead_d: 40.0,
            lead_v: -12.0,
            ..base
        };
        assert!(crate::director::lead_closing(&closing));
        assert_eq!(seats_after(closing).1, (false, false));
    }

    /// Audit R4 Major 3: a glance replaces the cruise scan: the gaze goes exactly to the seat side,
    /// with the same seat directions as the gaze match.
    #[test]
    fn a_seat_glance_overrides_the_scan() {
        assert_eq!(crate::signals::seat_dir(true), -1.0);
        assert_eq!(crate::signals::seat_dir(false), 1.0);
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        for _ in 0..200 {
            face.step(0.05, &driving());
        }
        let mut tg = face.rig.targets;
        tg.face[F::Gx as usize] = 20.0;
        tg.life.seats = (true, true);
        for dir in [-1.0, 1.0] {
            face.rig.life.seat_look = Some(SeatLook {
                dir,
                age: 0.4,
                secs: 9.0,
            });
            face.rig.update(0.0, 10.0, tg);
            let gx = face.rig.face[F::Gx as usize].t;
            assert!((gx - 16.0 * dir).abs() < 0.01, "dir {dir}: {gx}");
        }
        // the gaze match looks the same way for the driver
        let out = crate::director::Output {
            scene: Scene::GazeMatch,
            t: 0.5,
            overlays: crate::director::Overlays {
                gaze_react: crate::director::GazeReactKind::Driver(
                    crate::director::SeatGazeVariant::Smile,
                ),
                ..Default::default()
            },
            speed_dir: 1,
            pass: None,
            signals: driving(),
            variety: 0,
        };
        assert!(targets(&out, &DAY).face[F::Gx as usize] < 0.0);
    }

    /// Audit R4 Minor 1: a new drive after a stop (started off, then a new started time) draws a
    /// new variety, and the rig restarts life with its delay line on the new seed.
    #[test]
    fn a_new_drive_after_a_stop_starts_fresh() {
        let mut face = FacePlayer::new();
        let a = driving();
        let mut first = face.step(0.0, &a);
        for _ in 0..100 {
            first = face.step(0.05, &a);
        }
        let parked = Signals {
            started: false,
            ..a
        };
        for _ in 0..20 {
            face.step(0.05, &parked);
        }
        let b = Signals {
            started_time: 4321.0,
            ..a
        };
        let mut second = face.step(0.05, &b);
        assert_eq!(
            face.rig.life.seeded_for(b.started_time.to_bits()),
            Some(true)
        );
        for _ in 0..100 {
            second = face.step(0.05, &b);
        }
        assert_eq!((first.scene, second.scene), (Scene::Cruise, Scene::Cruise));
        assert_ne!(first.variety, second.variety);
    }

    /// Audit R4 Minor 3: right after a pet (smile afterglow, blush) no seat glance starts.
    #[test]
    fn a_seat_glance_waits_for_a_neutral_face() {
        let mut life = Life::new();
        let cue = LifeCue {
            seats: (true, false),
            ..calm()
        };
        for _ in 0..40 {
            life.step(DT, &cue, true);
        }
        life.valence = 0.6;
        life.seat_wait = 0.0;
        life.step(DT, &cue, true);
        assert!(life.seat_look().is_none(), "mood smile still showing");
        life.valence = 0.0;
        life.neutral = false;
        life.step(DT, &cue, true);
        assert!(life.seat_look().is_none(), "blush still on the springs");
        life.neutral = true;
        life.step(DT, &cue, true);
        assert!(life.seat_look().is_some());
    }

    /// Re-entering plain cruising does not replay the same opening glances (old scene-time seed).
    #[test]
    fn re_entering_cruise_plays_a_new_order() {
        let mut face = FacePlayer::new();
        face.step(0.0, &driving());
        let mut takes = Vec::new();
        for take in 0..3 {
            let mut gaze = Vec::new();
            for _ in 0..(40.0 / 0.05) as usize {
                let out = face.step(0.05, &driving());
                gaze.push(targets(&out, &DAY).face[F::Gx as usize].round() as i32);
            }
            takes.push(gaze);
            // a short stop ends the cruise scene
            for _ in 0..(3.0 / 0.05) as usize {
                face.step(
                    0.05,
                    &Signals {
                        standstill: true,
                        v_ego: 0.0,
                        ..driving()
                    },
                );
            }
            let _ = take;
        }
        assert!(takes[0] != takes[1] || takes[1] != takes[2]);
    }

    /// Section control keeps its lower lid and blush at zero on the springs themselves, with life on.
    #[test]
    fn a_section_never_smiles_on_the_springs() {
        let section = Signals {
            section_hold: true,
            section_active: true,
            source: crate::signals::Source::Hda,
            desired_speed: 60.0,
            camera_limit: 60,
            ..driving()
        };
        let mut face = FacePlayer::new();
        face.step(0.0, &section);
        for _ in 0..(400.0 / 0.05) as usize {
            let out = face.step(0.05, &section);
            if out.scene == Scene::Cruise {
                assert_eq!(face.rig.face[F::LidB as usize].t, 0.0);
                assert_eq!(face.rig.props[p::BLUSH].t, 0.0);
            }
        }
    }
}

/// Preview sheet of the reworked looks and life gestures (item #823). Writes a PNG only when
/// `MICI_PREVIEW_PNG` names a path: `cargo test -p openpilot-mici-face preview_sheet -- --ignored`.
#[cfg(test)]
mod preview {
    use super::Gesture;
    use crate::{
        director::{Output, Overlays},
        paint::{Painter, Pen, H, W},
        raster::Raster,
        rig::Rig,
        scene::Scene,
        signals::{Gear, Signals, Source},
        targets::{targets, DAY},
    };

    const DT: f32 = 0.05;

    fn driving() -> Signals {
        Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            enabled: true,
            engageable: true,
            lat_active: true,
            long_active: true,
            gear: Gear::Drive,
            v_ego: 20.0,
            v_cruise: 80.0,
            set_kph: 80.0,
            face_detected: true,
            ..Signals::NEUTRAL
        }
    }

    fn sign(source: Source) -> Signals {
        Signals {
            source,
            desired_speed: 30.0,
            camera_limit: 60,
            ..driving()
        }
    }

    struct Tile {
        scene: Scene,
        signals: Signals,
        overlays: Overlays,
        at: f32,
        gesture: Option<(Gesture, f32)>,
        squash: f32,
        openness: f32,
    }

    fn tile(scene: Scene, signals: Signals, at: f32) -> Tile {
        Tile {
            scene,
            signals,
            overlays: Overlays::default(),
            at,
            gesture: None,
            squash: 0.0,
            openness: 1.0,
        }
    }

    fn rig_for(t: &Tile) -> Rig {
        let mut rig = Rig::new();
        let out = |time: f32| Output {
            scene: t.scene,
            t: time,
            overlays: t.overlays,
            speed_dir: 1,
            pass: None,
            signals: t.signals,
            variety: 0,
        };
        let frames = (t.at / DT).round() as usize;
        rig.update(0.0, 0.0, targets(&out(0.0), &DAY));
        for i in 1..=frames {
            let time = i as f32 * DT;
            if let Some((g, lead)) = t.gesture {
                // start the gesture so it peaks on the last frame
                if (frames - i) as f32 * DT <= lead && rig.life.gesture() == Gesture::None {
                    rig.life.pose(g, 0.0, 0.0);
                }
            }
            if i + 1 >= frames && t.squash != 0.0 {
                rig.life.pose(Gesture::None, 0.0, t.squash);
            }
            rig.update(DT, time, targets(&out(time), &DAY));
        }
        rig.life.openness = t.openness;
        rig
    }

    #[test]
    #[ignore = "writes the preview sheet"]
    fn preview_sheet() {
        let Ok(path) = std::env::var("MICI_PREVIEW_PNG") else {
            return;
        };
        let section = Signals {
            section_hold: true,
            section_active: true,
            ..sign(Source::Hda)
        };
        let cheer = Overlays {
            section_cheer: Some(0.6),
            ..Overlays::default()
        };
        let stopped = Signals {
            standstill: true,
            v_ego: 0.0,
            ..driving()
        };
        let mut tiles = vec![
            tile(Scene::Cruise, driving(), 3.0),
            Tile {
                gesture: Some((Gesture::Smile, 1.3)),
                ..tile(Scene::Cruise, driving(), 6.0)
            },
            tile(Scene::Bump, sign(Source::Bump), 2.4 + 0.65),
            tile(Scene::Bump, sign(Source::Bump), 2.4 + 1.3),
            tile(Scene::Cam, sign(Source::Hda), 3.3 + 1.5),
            tile(Scene::Cam, sign(Source::Hda), 3.3 + 5.6),
        ];
        for at in [3.0, 7.2, 11.5, 15.8, 20.1, 24.4, 28.7] {
            tiles.push(tile(Scene::Cruise, section, at));
        }
        tiles.extend([
            Tile {
                overlays: cheer,
                ..tile(Scene::Cruise, driving(), 1.0)
            },
            tile(Scene::HoldRefuse, stopped, 1.0),
            tile(Scene::Tickle, stopped, 0.8),
            Tile {
                gesture: Some((Gesture::Tilt, 0.8)),
                ..tile(Scene::Cruise, driving(), 6.0)
            },
            Tile {
                gesture: Some((Gesture::Yawn, 0.9)),
                ..tile(Scene::Cruise, driving(), 6.0)
            },
            Tile {
                gesture: Some((Gesture::Sigh, 0.8)),
                ..tile(Scene::Stop, stopped, 6.0)
            },
            Tile {
                gesture: Some((Gesture::Squeeze, 0.3)),
                ..tile(Scene::Cruise, driving(), 6.0)
            },
            Tile {
                openness: 0.3,
                ..tile(Scene::Cruise, driving(), 3.0)
            },
            Tile {
                squash: 0.06,
                ..tile(Scene::Stop, stopped, 3.0)
            },
            Tile {
                squash: -0.05,
                ..tile(Scene::Cruise, driving(), 3.0)
            },
        ]);
        let cols = 5;
        let rows = tiles.len().div_ceil(cols);
        let (w, h) = (W as usize, H as usize);
        let mut raster = Raster::new(w * cols, h * rows);
        for (i, t) in tiles.iter().enumerate() {
            let rig = rig_for(t);
            let mut painter = Painter::new();
            let mut pen = Pen {
                draw: &mut raster,
                ox: ((i % cols) * w) as f32,
                oy: ((i / cols) * h) as f32,
                s: 1.0,
                calls: 0,
            };
            painter
                .paint(&mut pen, &rig, &DAY, t.at, None)
                .expect("tile");
        }
        std::fs::write(path, raster.png()).expect("png");
    }
}

#[cfg(test)]
mod variations;
