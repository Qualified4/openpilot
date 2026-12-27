//! Scene → rig targets (port of mockup.html `targets()`). Where the mockup cycles demo values (DM level,
//! curve direction, refusal reason, calibration %, …) the real signal is used instead.
use super::{
    bored::Bored,
    bump::JoltPose,
    director::{
        Badge, Corner, DriveBreakKind, GazeReactKind, GreetingKind, Output, ParkMood, React,
        SeatGazeVariant, TapReactKind, REACT_SECS, REST_AFTER, SIGN_LANDED, SPEED_LANDED,
    },
    life::LifeCue,
    math::{clamp, ease, exhale, exp, inhale, lerp, rnd, rnd_abs, sin, wrap},
    pass::{sample_pass_pose, PassMode, PassPose, Turn},
    rig::{Rgb, F, FACE_COUNT},
    scene::{Layer, Scene},
    signals::{DriveMode, Events, Gear, Wifi, DEVICE_REASONS, NO_ENTRY_REASONS},
};
use std::f32::consts::PI;
use std::fmt::Write;

/// Prop springs (mockup `PROPS`), each a 0..1 visibility.
pub mod p {
    pub const GPU: usize = 0;
    pub const ZZ: usize = 1;
    pub const SWEAT: usize = 2;
    pub const SPARK: usize = 3;
    pub const EXCL: usize = 4;
    pub const MARK: usize = 5;
    pub const PROG: usize = 6;
    pub const LIMIT: usize = 7;
    pub const CHEV: usize = 8;
    pub const BSD: usize = 9;
    pub const BORDER: usize = 10;
    pub const TXT: usize = 11;
    pub const SPD: usize = 12;
    pub const I_UP: usize = 13;
    pub const I_DOWN: usize = 14;
    pub const I_CURVE: usize = 15;
    pub const I_LEAD: usize = 16;
    pub const I_CAM: usize = 17;
    pub const I_BUMP: usize = 18;
    pub const I_SCHOOL: usize = 19;
    pub const I_PHONE: usize = 20;
    pub const I_LIGHT: usize = 21;
    pub const I_GEAR: usize = 22;
    pub const HZ: usize = 23;
    pub const FCWCAR: usize = 24;
    pub const PUFF: usize = 25;
    pub const HORIZON: usize = 26;
    pub const I_FACE: usize = 27;
    pub const WIFI: usize = 28;
    pub const DMG: usize = 29;
    pub const LOCK: usize = 30;
    pub const WIND: usize = 31;
    pub const I_TURN: usize = 32;
    /// Corner shows the lateral-only dash instead of the set speed (cross-fades between the two).
    pub const DASH: usize = 33;
    /// Soft rounded cheek blush under both eyes.
    pub const BLUSH: usize = 34;
    /// Top-centre one-shot tollgate icon.
    pub const I_TOLL: usize = 35;
}
pub const PROPS: usize = 36;

/// Colour slots in `Targets::colors` / `Rig::colors`.
pub const EYE: usize = 0;
pub const NUM: usize = 1;
pub const WHEEL: usize = 2;
pub const GPU_COLOR: usize = 3;
pub const SPD: usize = 4;

pub struct Palette {
    pub eye: Rgb,
    /// Automatic steering, by openpilot driving mode: `eye_on` is Normal and the fallback.
    pub eye_on: Rgb,
    pub eye_eco: Rgb,
    pub eye_safe: Rgb,
    pub eye_high: Rgb,
    pub fg: Rgb,
    pub ok: Rgb,
    pub warn: Rgb,
    pub bad: Rgb,
    pub dim: Rgb,
    pub amber: Rgb,
    /// Falling numbers (set speed down, slowing for a target): orange, not the warning yellow.
    pub down: Rgb,
    pub mint: Rgb,
    pub sweat: Rgb,
    pub blush: Rgb,
}
const fn hex(v: u32) -> Rgb {
    [
        ((v >> 16) & 255) as f32,
        ((v >> 8) & 255) as f32,
        (v & 255) as f32,
    ]
}
/// mockup `PAL.day` (the device has no night palette rule yet).
pub const DAY: Palette = Palette {
    eye: hex(0xFFD4A4),
    eye_on: hex(0x86F2D6),
    eye_eco: hex(0x78CBFF),
    eye_safe: hex(0x80ED72),
    eye_high: hex(0xFFEA45),
    fg: hex(0xFFFFFF),
    ok: hex(0x7CF5B8),
    warn: hex(0xFFD23F),
    bad: hex(0xFF5A4A),
    dim: hex(0xAEB6C0),
    amber: hex(0xFFB648),
    down: hex(0xFFA632),
    mint: hex(0xA6F7D8),
    sweat: hex(0x8FD3FF),
    blush: hex(0xFF8FA3),
};

/// Short fixed-capacity caption: no allocation per frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Caption {
    buf: [u8; 64],
    len: usize,
}
impl Default for Caption {
    fn default() -> Self {
        Self {
            buf: [0; 64],
            len: 0,
        }
    }
}
impl Caption {
    pub fn as_str(&self) -> &str {
        self.buf
            .get(..self.len)
            .and_then(|bytes| std::str::from_utf8(bytes).ok())
            .unwrap_or("")
    }
    pub fn set(&mut self, text: &str) {
        self.len = 0;
        let _ = self.write_str(text);
    }
}
impl Write for Caption {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        for ch in s.chars() {
            let mut tmp = [0; 4];
            let bytes = ch.encode_utf8(&mut tmp).as_bytes();
            let end = self.len + bytes.len();
            let Some(slot) = self.buf.get_mut(self.len..end) else {
                return Err(std::fmt::Error);
            };
            slot.copy_from_slice(bytes);
            self.len = end;
        }
        Ok(())
    }
}

/// How the bottom caption moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CaptionMotion {
    /// Warnings and notices: quick in, then perfectly steady.
    Notice(Scene),
    /// The driving-time message: seconds shown, seconds left.
    DriveTime { age: f32, left: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum FaceIcon {
    #[default]
    Search,
    Found,
    Lost,
}

/// Physical standstill time continues across Stop, Hold and signal changes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Doze {
    pub closure: f32,
    pub entering: bool,
    pub pitch: f32,
    pub roll: f32,
    pub breath: f32,
}

impl Doze {
    const CLOSED: f32 = 4.5;
    const NOD_INTERVAL: f32 = 3.6;
    const THIRD: f32 = 2.0 * Self::NOD_INTERVAL;
    const SETTLE: f32 = 2.5;
    pub const BREATH: f32 = 4.0;

    fn at(t: f32) -> Self {
        // Heavy blink, slower blink with a smaller reopening, then drift shut.
        let closure = if t < 0.4 {
            ease(t / 0.4)
        } else if t < 1.0 {
            1.0 - 0.76 * ease((t - 0.5) / 0.5)
        } else if t < 1.65 {
            0.24 + 0.76 * ease((t - 1.0) / 0.65)
        } else if t < 2.5 {
            1.0 - 0.44 * ease((t - 1.8) / 0.7)
        } else {
            0.56 + 0.44 * ease((t - 2.5) / 2.0)
        };
        // Recover twice, then ease into the sleeping lean over one uninterrupted arc.
        let elapsed = (t - Self::CLOSED).max(0.0);
        let nod =
            |s: f32| 0.32 * ease(s / 1.1) + 0.68 * ease((s - 1.1) / 0.25) - ease((s - 1.7) / 1.05);
        let upright_nods = nod(elapsed) + nod(elapsed - Self::NOD_INTERVAL);
        let lean = ease((elapsed - Self::THIRD) / Self::SETTLE);
        // A shorter inhale and longer exhale, starting at rest.
        let phase = elapsed % Self::BREATH;
        let inhale = ease(phase / 1.7) - ease((phase - 1.7) / 2.3);
        Self {
            closure,
            entering: t < 0.4,
            pitch: upright_nods + lean,
            roll: (1.7 * upright_nods + 3.5 * lean).to_radians(),
            breath: (1.8 - 3.6 * inhale) * ease(elapsed / 1.7),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum ParkExpr {
    #[default]
    None,
    /// `? ?` curious eyes on P -> D within 60 s (0..1 strength).
    Question(f32),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Targets {
    pub face: [f32; FACE_COUNT],
    pub props: [f32; PROPS],
    pub colors: [Rgb; 5],
    pub rate: f32,
    pub steer: f32,
    pub body_active: bool,
    pub acquiring: bool,
    pub resting: bool,
    pub sleep: Option<Doze>,
    pub interrupt_doze: bool,
    pub zzz_age: Option<f32>,
    pub wake_age: Option<f32>,
    pub park_expr: ParkExpr,
    /// Clock of the P motion (`paint::park`): the eyes merge into a `P`, drop it and spring back as `> <`.
    pub park_in: Option<f32>,
    /// What the parking ultrasonics ask of the eyes, on top of the scene.
    pub ultra: crate::ultra::Input,
    /// `(age, is_touch_burst)`: `false` = 뽁뽁뽁 bubble pops on P-sleep wake, `true` = radial 팡 burst on touch wake.
    pub wake_pops: Option<(f32, bool)>,
    pub pass_pose: Option<PassPose>,
    /// The bounce over a speed bump, on top of every other motion.
    pub jolt: JoltPose,
    /// Direct vertical bounce offset in logical px (e.g. one-shot lead-departure hop).
    pub eye_bounce_y: f32,
    /// Share of the sleeping pose still showing while waking up.
    pub doze_left: Option<f32>,
    pub slow: bool,
    pub slow_gaze: bool,
    pub scan_gaze: bool,
    pub pulse_eye: bool,
    pub psc: Option<f32>,
    pub pst: f32,
    pub gear: u8,
    pub d_t: Option<f32>,
    pub r_t: Option<f32>,
    pub r_out: Option<f32>,
    pub p_t: Option<f32>,
    pub light_green: bool,
    pub chev_side: i8,
    pub allow_arrow_exit: bool,
    pub bsd: (bool, bool),
    pub wind_dir: f32,
    pub dm_n: f32,
    pub dm_m: f32,
    pub dm_col: Rgb,
    pub dm_orange: Option<f32>,
    pub lock_p: f32,
    pub lock_ref: bool,
    pub hz_pct: f32,
    pub hz_tilt: f32,
    pub hz_col: Rgb,
    pub face_icon: FaceIcon,
    pub cdir: f32,
    pub atc_dist: i32,
    pub lead_x: f32,
    pub puff_t: f32,
    pub phone_shake: bool,
    pub yoke_level: u8,
    pub cut_speed: bool,
    pub camera_braking: bool,
    pub section_hold: bool,
    pub val: i32,
    /// Corner numbers: the limit that slows the car, and the set speed (beside the limit while there
    /// is one, alone in the corner otherwise).
    pub corner_target: Option<i32>,
    pub corner_set: Option<i32>,
    /// A curve sets `corner_target`: its number bursts when it lets go (`rig::LimitExit::Burst`).
    pub corner_curve: bool,
    pub limit: i32,
    pub spd_dash: bool,
    pub badge: Badge,
    pub gpu_progress: f32,
    pub caption: Caption,
    pub caption_motion: Option<CaptionMotion>,
    /// Time-of-day picture of the startup greeting: seconds shown, seconds left.
    pub greeting: Option<(GreetingKind, f32, f32)>,
    pub wifi: Wifi,
    /// A safety or driver-monitoring warning owns the face.
    pub urgent: bool,
    /// Gentle lower-lid glare squint for daytime tunnel exit (distinct from smile crescent `F::LidB`).
    pub squint_b: f32,
    /// Refusal 도리도리 head yaw (rad) for this frame only; 0 when the scene is not shaking.
    pub head_shake: f32,
    /// The section-end cheer was cut short this frame: drop its blush and sparkles at once.
    pub cheer_cut: bool,
    /// Eye horizontal separation delta in logical pixels (e.g. +2.6 on day tunnel entry, -4.0 on day exit).
    pub sep_delta: f32,
    /// Suppress natural idle blink during active tunnel transitions.
    pub suppress_blink: bool,
    /// Explicit blink openness multiplier (`1.0` open, `0.0` closed) for scripted double-blinks.
    pub blink_scale: f32,
    /// Ultrasonic sweat drop count (`0` = default single drop, `1..=2` = multi-drop).
    pub sweat_count: u8,
    /// Optional subtle ambient halo colour.
    pub halo_col: Option<Rgb>,
    /// What the face's own life (`life.rs`) may add this frame.
    pub life: LifeCue,
    /// Which script owns the eyes this frame, if any.
    pub variation: Option<crate::variation::Variation>,
    /// High-speed cabin wind inputs.
    pub wind: crate::wind::WindInput,
    /// Cabin tunnel lighting inputs.
    pub tunnel: crate::tunnel::TunnelInput,
    /// Drive mood for `GreetingKind::Arrival`.
    pub arrival_mood: crate::mood::DriveMood,
}

impl Targets {
    /// During any slowdown the driver can temporarily take over the big digits with the set speed.
    pub(crate) fn setting_up(&self) -> bool {
        self.corner_target.is_some() && self.corner_set == Some(self.val)
    }
}

impl Default for Targets {
    fn default() -> Self {
        let mut face = [0.0; FACE_COUNT];
        for (key, value) in [
            (F::Ew, 66.0),
            (F::Eh, 78.0),
            (F::Er, 31.0),
            (F::Nlen, 2.0),
            (F::Square, 1.0),
        ] {
            if let Some(slot) = face.get_mut(key as usize) {
                *slot = value;
            }
        }
        Self {
            face,
            props: [0.0; PROPS],
            colors: [DAY.eye, DAY.fg, DAY.fg, DAY.dim, DAY.fg],
            rate: 0.0,
            steer: 0.0,
            body_active: false,
            acquiring: false,
            resting: false,
            sleep: None,
            interrupt_doze: false,
            zzz_age: None,
            wake_age: None,
            park_expr: ParkExpr::None,
            park_in: None,
            ultra: Default::default(),
            wake_pops: None,
            pass_pose: None,
            jolt: JoltPose::default(),
            eye_bounce_y: 0.0,
            doze_left: None,
            slow: false,
            slow_gaze: false,
            scan_gaze: false,
            pulse_eye: false,
            psc: None,
            pst: 0.0,
            gear: 0,
            d_t: None,
            r_t: None,
            r_out: None,
            p_t: None,
            light_green: false,
            chev_side: 0,
            allow_arrow_exit: false,
            bsd: (false, false),
            wind_dir: 0.0,
            dm_n: 0.0,
            dm_m: 0.0,
            dm_col: DAY.amber,
            dm_orange: None,
            lock_p: 0.0,
            lock_ref: false,
            hz_pct: 0.0,
            hz_tilt: 0.0,
            hz_col: DAY.fg,
            face_icon: FaceIcon::Search,
            cdir: 0.0,
            atc_dist: 0,
            lead_x: 0.0,
            puff_t: 0.0,
            phone_shake: false,
            yoke_level: 0,
            cut_speed: false,
            camera_braking: false,
            section_hold: false,
            val: 0,
            corner_target: None,
            corner_set: None,
            corner_curve: false,
            limit: 0,
            spd_dash: false,
            badge: Badge::Hidden,
            gpu_progress: 0.0,
            caption: Caption::default(),
            caption_motion: None,
            greeting: None,
            wifi: Wifi::Hidden,
            urgent: false,
            squint_b: 0.0,
            head_shake: 0.0,
            cheer_cut: false,
            sep_delta: 0.0,
            suppress_blink: false,
            blink_scale: 1.0,
            sweat_count: 0,
            halo_col: None,
            life: LifeCue::default(),
            variation: None,
            wind: crate::wind::WindInput::default(),
            tunnel: crate::tunnel::TunnelInput::default(),
            arrival_mood: crate::mood::DriveMood::Normal,
        }
    }
}

/// Eye width of the open-eyed smile.
pub(crate) const SOFT_SMILE_WIDTH: f32 = 72.0;

struct T {
    o: Targets,
    /// Seeded per scene entry (`Output::variety`): the idle loops never replay the same order.
    salt: f32,
}
impl T {
    fn set(&mut self, key: F, value: f32) {
        if let Some(slot) = self.o.face.get_mut(key as usize) {
            *slot = value;
        }
    }
    fn get(&self, key: F) -> f32 {
        self.o.face.get(key as usize).copied().unwrap_or(0.0)
    }
    fn on(&mut self, prop: usize, value: f32) {
        if let Some(slot) = self.o.props.get_mut(prop) {
            *slot = value;
        }
    }
    fn text(&mut self, text: &str) {
        self.on(p::TXT, 1.0);
        self.o.caption.set(text);
    }
    fn eye(&mut self, color: Rgb) {
        if let Some(slot) = self.o.colors.get_mut(EYE) {
            *slot = color;
        }
    }
    fn num(&mut self, color: Rgb) {
        if let Some(slot) = self.o.colors.get_mut(NUM) {
            *slot = color;
        }
    }
    fn wheel(&mut self, color: Rgb) {
        if let Some(slot) = self.o.colors.get_mut(WHEEL) {
            *slot = color;
        }
    }
    fn wander(&mut self, t: f32, a: f32) {
        // fixations about 2.2 s apart, each boundary moved by up to ±0.7 s, seeded per entry
        let k = jittered_slot(t, 2.2, 0.7, self.salt);
        let f = rnd_abs(k + self.salt, 12.9898, 3.1);
        self.set(F::Gx, (f - 0.5) * a);
        self.set(F::Gy, sin((k + self.salt) * 7.31) * a * 0.18);
    }
    fn yawn(&mut self, p: f32, a: f32, d: f32) {
        if p > a && p < a + d {
            let o = sin(PI * clamp((p - a) / d * 1.1, 0.0, 1.0));
            let lid = self.get(F::LidT).max(0.35 + 0.5 * o);
            self.set(F::LidT, lid);
            self.set(F::LidB, 0.25 * o);
            let r = (p - a) / d;
            self.head_back(inhale(r / 0.4), 12.0);
            self.breathe_out(exhale((r - 0.5) / 0.38), 12.0);
        }
    }
    /// The head goes back (a yawn, a stretch, a sigh) and the eyes sag into the thin line on the way
    /// up, both by `k`: `lift` is how far the gaze rises from where it is.
    fn head_back(&mut self, k: f32, lift: f32) {
        self.set(F::Droop, k);
        self.set(F::Gy, self.get(F::Gy) - lift * k);
    }
    /// The breath leaves: the head comes down by `lift` and the line levels out, never bending over.
    fn breathe_out(&mut self, k: f32, lift: f32) {
        self.set(F::Level, k);
        self.set(F::Gy, self.get(F::Gy) + lift * k);
    }
    /// A smile with the eyes open (`F::Merry`), a little wider than the everyday eye.
    fn soft_smile(&mut self, k: f32) {
        self.set(F::Merry, k);
        self.set(F::Ew, lerp(self.get(F::Ew), SOFT_SMILE_WIDTH, k));
    }
    fn show_num(&mut self) {
        self.set(F::Nm, 1.0);
    }
    /// mockup `hands`/`unresp`/`steer_sat`: the 01F yoke rises; level 1 white, 2 amber, 3 red.
    fn yoke(&mut self, level: u8, pal: &Palette) {
        self.set(F::Wh, 1.0);
        self.set(F::Gy, -14.0);
        self.set(F::Eh, 68.0);
        self.set(F::Ew, 60.0);
        self.o.yoke_level = level;
        match level {
            0 | 1 => self.wheel(pal.fg),
            2 => {
                self.wheel(pal.warn);
                self.o.rate = 1.1;
                self.on(p::SWEAT, 1.0);
            }
            _ => {
                self.wheel(pal.bad);
                self.o.rate = 2.6;
                self.on(p::BORDER, 1.0);
                self.on(p::EXCL, 1.0);
            }
        }
    }
    /// The "휴~" breath after hard braking, FCW or AEB (one-shot, 1.6 s).
    fn phew(&mut self, q: f32) {
        self.on(p::PUFF, 1.0);
        self.o.puff_t = q;
        if q < 0.3 {
            self.set(F::LidT, 0.95);
            self.set(F::Bend, 0.6);
            self.set(F::Gy, 2.0);
        } else if q < 0.75 {
            self.set(F::LidT, 0.9);
            self.set(F::Bend, 0.6);
            self.set(F::Gy, 9.0);
            self.set(F::Rot, 0.03);
        } else {
            self.set(F::LidT, 0.3);
            self.set(F::Gy, 4.0);
        }
    }
    fn thrown(&mut self, p: f32, end: f32, dir: f32) {
        self.on(p::WIND, 1.0);
        self.o.wind_dir = dir;
        if dir > 0.0 {
            let k = (p / 0.18).min(1.0);
            self.set(F::Gy, lerp(0.0, 22.0, k));
            self.set(F::Ew, lerp(66.0, 96.0, k));
            self.set(F::Eh, lerp(78.0, 56.0, k));
            self.set(F::Er, 26.0);
            self.set(F::LidT, 0.1);
            self.set(F::Rot, sin(p * 18.0) * 0.02 * (1.0 - p / end));
        } else {
            let k = (p / 0.2).min(1.0);
            self.set(F::Gy, lerp(0.0, -26.0, k));
            self.set(F::Ew, lerp(66.0, 44.0, k));
            self.set(F::Eh, lerp(78.0, 70.0, k));
            self.set(F::Er, 20.0);
            self.set(F::LidT, 0.16);
            self.set(F::Rot, sin(p * 20.0) * 0.015);
        }
    }
    /// Hold an open gaze on the lead; its distance only changes gaze elevation.
    fn lead_look(&mut self, t: f32) {
        let near = clamp(self.get(F::Lead), 0.0, 1.0);
        self.set(F::Tilt, 0.0);
        self.set(F::Ew, 66.0 * 0.96);
        self.o.scan_gaze = true;
        let (glance, _) = cruise_glance(t, 1.5, self.salt);
        self.set(F::Gx, glance * lerp(0.5, 0.3, near));
        self.set(F::Gy, -10.0 - 5.0 * near);
        self.set(F::Eh, 76.0);
    }
    fn pop(&mut self, q: f32, depth: f32) {
        self.o.psc = Some(
            (1.0 - super::math::exp(-4.5 * q) * super::math::cos(q * PI * 3.0) * depth)
                .max(1.0 - depth),
        );
        self.o.pst = sin(PI * q);
    }
    /// Surprised / startled reaction: rounded eyes, widened to 76×90 with corner radius 38.
    fn surprise(&mut self) {
        self.set(F::Square, 0.0);
        self.set(F::Ew, 76.0);
        self.set(F::Eh, 90.0);
        self.set(F::Er, 38.0);
    }
    /// Lead-departure reaction: rounded eyes 71×83 (radius 35) with one 10 px upward bounce over 0.4 s.
    fn lead_depart(&mut self, age: f32) {
        self.set(F::Square, 0.0);
        self.set(F::Ew, 71.0);
        self.set(F::Eh, 83.0);
        self.set(F::Er, 35.0);
        if age > 0.0 && age < 0.4 {
            self.o.eye_bounce_y = -sin(age / 0.4 * PI) * 10.0;
        }
    }
}

// Offroad demos supply the blinker directly without running the director.
fn lane_side(out: &Output) -> i8 {
    if out.overlays.lane_side == 0 {
        out.signals.blinker_side()
    } else {
        out.overlays.lane_side
    }
}

/// Builds the rig targets for one frame.
pub fn targets(out: &Output, pal: &Palette) -> Targets {
    let s = &out.signals;
    let ov = &out.overlays;
    let t = out.t;
    let dm_level = s.dm_level.max(ov.held_dm_level);
    let mut x = T {
        o: Targets::default(),
        salt: (out.variety % 7919) as f32 * 0.618_034,
    };
    // While the driver steers, no scene may show the automatic-steering colour. Warnings keep theirs.
    let eye_on = if s.events.has(Events::STEER_OVERRIDE) {
        pal.eye
    } else {
        match s.drive_mode {
            DriveMode::Normal => pal.eye_on,
            DriveMode::Eco => pal.eye_eco,
            DriveMode::Safe => pal.eye_safe,
            DriveMode::High => pal.eye_high,
        }
    };
    x.eye(if ov.eye_on { eye_on } else { pal.eye });
    let target = ov
        .camera_countdown
        .or(ov.target_kph)
        .unwrap_or_else(|| s.desired_speed.round() as i32)
        .clamp(0, 999);
    // Default to the corner speed. A live camera countdown can override the centre below.
    x.o.val = if ov.corner == (Corner::Speed { slowing: true }) && target > 0 {
        target
    } else {
        ov.set_kph
            .unwrap_or_else(|| s.v_cruise.round() as i32)
            .clamp(0, 999)
    };
    x.o.limit = s.road_limit;
    // Warnings and one-shot reactions own the eyes immediately, even mid-glide.
    x.o.camera_braking = s.camera_braking();
    x.o.section_hold = s.section_hold && s.slowing_for_target();
    x.o.cheer_cut = ov.section_cheer_cut;
    x.o.cut_speed = out.scene != Scene::Speedup
        && (out.scene.layer() <= Layer::P2
            || !s.started
            || !s.enabled
            || !s.long_active
            || matches!(out.scene, Scene::GearR | Scene::Hazard)
            || (x.o.camera_braking && out.scene != Scene::Cam)
            || (s.bump_braking() && out.scene != Scene::Bump)
            || (s.school_braking() && out.scene != Scene::School));
    x.o.bsd = (ov.bsd_left, ov.bsd_right);
    x.o.badge = ov.badge;
    // lead car drawing follows the real gap: far (≥ 40 m) small at the top, near (≤ 6 m) big and low
    if s.lead && s.lead_d > 0.0 {
        x.set(F::Lead, ease(clamp((40.0 - s.lead_d) / 34.0, 0.0, 1.0)));
    }
    match out.scene {
        Scene::Sleep => {
            x.set(F::LidT, 1.0);
            x.set(F::Bend, 1.0);
            x.set(F::Gy, 12.0);
            x.on(p::ZZ, 1.0);
        }
        Scene::Update => {
            x.set(F::LidT, 0.42);
            x.set(F::Gy, 6.0);
            x.set(F::Gx, sin(t * 1.9) * 14.0);
            x.on(p::PROG, 1.0);
            x.text("업데이트");
        }
        Scene::Wake => {
            let p = t;
            if p < 0.9 {
                x.set(F::LidT, 1.0);
                x.set(F::Bend, 1.0);
                x.set(F::Gy, 10.0);
            } else if p < 2.7 {
                x.set(F::LidT, 0.6);
                x.set(F::Bend, 0.4);
                x.yawn(p, 0.9, 1.8);
            } else if p < 3.2 {
                x.set(F::Eh, 92.0);
                x.set(F::Ew, 56.0);
                x.set(F::Gy, -4.0);
            } else {
                x.wander(t, 20.0);
            }
        }
        Scene::EgpuLoading | Scene::PEgpu => {
            if out.scene == Scene::PEgpu {
                x.o.gear = b'P';
                x.on(p::I_GEAR, 1.0);
            }
            let k = (t / 1.4).floor() as i32 % 3;
            x.set(F::Gx, [-30.0, -22.0, -34.0][k.clamp(0, 2) as usize]);
            x.set(F::Gy, [-13.0, -11.0, -14.0][k.clamp(0, 2) as usize]);
            x.set(F::Eh, 82.0);
            x.set(F::Tilt, -0.12);
            x.o.slow_gaze = true;
        }
        Scene::EgpuOn => {
            if t < 0.7 {
                x.set(F::Gx, -30.0);
                x.set(F::Gy, -13.0);
                x.set(F::Eh, 82.0);
                x.set(F::Tilt, -0.12);
            } else {
                x.set(F::LidB, 1.0);
                x.set(F::Hop, 0.6);
                x.on(p::SPARK, 1.0);
                x.set(F::Gy, 2.0);
            }
        }
        Scene::EgpuFail => {
            let p = t;
            if p < 2.6 {
                // The lid must cover the whole top edge: a tilt on an open eye cuts only one corner.
                x.set(F::Gx, -14.0);
                x.set(F::Gy, -8.0);
                x.set(F::Eh, 76.0);
                x.set(F::LidT, 0.28);
                x.set(F::Tilt, -0.24);
                x.on(p::SWEAT, 1.0);
            } else if p < 3.3 {
                x.set(F::Gx, -14.0);
                x.set(F::Gy, -8.0);
                x.set(F::Eh, 76.0);
                x.set(F::LidT, 0.22);
                x.set(F::Tilt, -0.15);
            } else if p < 3.55 {
                x.set(F::Gx, -6.0);
                x.set(F::Gy, 12.0);
                x.set(F::LidT, 0.25);
            } else if p < 3.8 {
                x.set(F::Gx, -4.0);
                x.set(F::Gy, -4.0);
            } else {
                x.set(F::LidT, 0.12);
                x.o.slow = true;
            }
        }
        Scene::GearD => {
            let p = t;
            x.o.gear = b'D';
            if ov.park_mood == ParkMood::Question {
                let q = (p - 1.0).max(0.0);
                x.on(p::I_GEAR, if q < 2.2 { 1.0 } else { 0.0 });
                x.o.d_t = Some(q);
                let strength = ease(q / 0.22) * (1.0 - ease((q - 1.8) / 0.45));
                x.o.park_expr = ParkExpr::Question(strength);
                x.set(F::Rot, 0.09 * sin(PI * clamp(q / 1.8, 0.0, 1.0)));
                x.set(F::Gy, -2.0);
                x.set(F::Eh, 80.0);
            } else if p < 1.0 {
                x.set(F::LidT, 0.4);
                x.set(F::Gy, 4.0);
                x.o.slow = true;
                x.o.gear = b'P';
                x.on(p::I_GEAR, 1.0);
            } else {
                x.on(p::I_GEAR, if p < 3.4 { 1.0 } else { 0.0 });
                x.o.d_t = Some(p - 1.0);
                if p < 1.12 {
                    x.o.psc = Some(lerp(1.0, 0.35, (p - 1.0) / 0.12));
                } else {
                    x.pop(clamp((p - 1.12) / 0.4, 0.0, 1.0), 0.65);
                }
                x.set(F::Gy, -3.0);
                x.set(F::Eh, 84.0);
                if p > 1.15 && p < 1.7 {
                    x.set(F::Hop, 0.6);
                }
            }
        }
        Scene::Boot => {
            let p = t;
            if p > 0.8 {
                x.text("준비 중");
            }
            if p < 2.2 {
                x.set(F::LidT, 1.0);
                x.o.psc = Some(
                    lerp(0.12, 1.0, ease(clamp((p - 0.4) / 1.8, 0.0, 1.0)))
                        * (1.0 + 0.06 * sin(p * 5.0)),
                );
            } else if p < 3.4 {
                x.set(F::LidT, 1.0 - ease((p - 2.2) / 1.2) * 0.7);
                x.o.slow = true;
            } else {
                x.set(F::LidT, 0.3 - 0.3 * ease(clamp((p - 3.4) / 1.0, 0.0, 1.0)));
                x.o.slow = true;
            }
        }
        Scene::GearP => {
            x.o.gear = b'P';
            // the eyes turn into the letter themselves: no second `P`
            if ov.park_mood != ParkMood::Happy {
                x.on(p::I_GEAR, 1.0);
                x.o.p_t = Some(t);
            }
            let p = t;
            match ov.park_mood {
                ParkMood::Happy => x.o.park_in = Some(t),
                ParkMood::MildSmile => {
                    // Distinctly gentler than EgpuOn (shut eyes, Hop=0.6, SPARK=1.0).
                    let env = ease(p / 0.3) * (1.0 - ease((p - 1.5) / 0.65));
                    x.soft_smile(env);
                    x.set(F::Eh, 74.0);
                    x.set(F::Gy, 2.0 * env);
                    x.o.slow = true;
                }
                _ => {
                    let lid = if p > 0.4 && p < 0.75 {
                        sin(PI * (p - 0.4) / 0.35)
                    } else if p < 0.4 {
                        0.1
                    } else {
                        0.1 + 0.32 * ease(clamp((p - 0.75) / 1.4, 0.0, 1.0))
                    };
                    x.set(F::LidT, lid);
                    x.o.slow = true;
                    x.set(F::Gy, 3.0);
                }
            }
        }
        Scene::Hazard => {
            x.on(p::HZ, 1.0);
            let k = (t / 1.6).floor() as i32 % 2;
            x.set(F::Gx, if k == 1 { 16.0 } else { -16.0 });
            x.set(F::Gy, 2.0);
            x.set(F::LidT, 0.12);
            x.o.slow_gaze = true;
        }
        Scene::GearR => {
            x.o.gear = b'R';
            x.o.r_t = Some(t);
            x.on(p::I_GEAR, 1.0);
            if s.left_blinker && s.right_blinker {
                x.on(p::HZ, 1.0);
            }
            let beat = wrap(t, 1.1) / 1.1;
            x.set(F::Gy, 15.0);
            x.set(F::Gx, sin(t * PI * 2.0 / 4.4) * 16.0);
            x.set(F::LidT, 0.2);
            x.o.slow_gaze = true;
            if beat < 0.12 {
                x.o.psc = Some(1.0 - 0.07 * sin(PI * beat / 0.12));
            }
        }
        Scene::Ready => x.wander(t, 24.0),
        Scene::Engage => {
            let p = t;
            x.eye(if p < 1.4 { pal.eye } else { eye_on });
            if p > 1.15 && p < 1.45 {
                x.set(F::LidT, 0.92 * sin(PI * (p - 1.15) / 0.3));
            }
            if (1.4..2.3).contains(&p) {
                x.set(F::Star, 1.0);
                x.set(F::Ew, 72.0);
                x.set(F::Eh, 72.0);
                x.on(p::SPARK, 1.0);
            }
        }
        Scene::Disengage => {
            let p = t;
            x.eye(if p < 1.4 { eye_on } else { pal.eye });
            if p > 1.1 && p < 2.75 {
                x.set(F::LidT, 1.0);
                x.set(F::Bend, 0.0);
            }
            if p > 1.35 && p < 2.5 {
                x.set(F::Xx, 1.0);
            }
        }
        Scene::Cruise if ov.section_cheer.is_some() => {
            section_cheer(&mut x, ov.section_cheer.unwrap_or_default());
        }
        // The whole section, by the navigation's own flag: also while its target lets go for a while.
        Scene::Cruise if s.section_active => {
            section_bored(&mut x, ov.section_age.unwrap_or(t));
        }
        // The faint calm smile is one of life's rare gestures now (`life::Gesture::Smile`).
        Scene::Cruise if !ov.focus => cruise(&mut x, t),
        Scene::Cruise => {
            x.o.slow = true;
        }
        Scene::Bsd if !(ov.bsd_left || ov.bsd_right) => cruise(&mut x, t),
        Scene::Bsd => {
            x.on(p::BSD, 1.0);
            bsd_look(&mut x, t, f32::from(i8::from(ov.bsd_right) - i8::from(ov.bsd_left)));
        }
        Scene::Speedup => {
            if let Some(speed) = ov.rolling_speed {
                x.o.val = speed;
            }
            x.set(F::LidT, 0.12);
            if (0.5..3.8).contains(&t) {
                x.show_num();
                // A number rolled in over a sign keeps the sign's icon, so the sign scene that
                // follows continues it instead of starting a new target.
                let sign = if s.camera_braking() {
                    Some(p::I_CAM)
                } else if s.bump_braking() {
                    Some(p::I_BUMP)
                } else if s.school_braking() {
                    Some(p::I_SCHOOL)
                } else {
                    None
                };
                if let Some(icon) = sign {
                    x.num(pal.down);
                    x.on(icon, 1.0);
                } else {
                    let (ink, arrow) = if out.speed_dir > 0 {
                        (pal.ok, p::I_UP)
                    } else {
                        (pal.down, p::I_DOWN)
                    };
                    x.num(ink);
                    // Section control keeps its camera in the arrow's slot.
                    if !s.section_active {
                        x.on(arrow, 1.0);
                    }
                }
            }
        }
        Scene::Limit => {
            x.on(p::LIMIT, 1.0);
            x.set(F::Tilt, -0.2);
            x.o.val = target;
            if t < 3.3 {
                x.show_num();
                x.num(pal.down);
                x.on(p::I_DOWN, 1.0);
            }
        }
        Scene::Cam | Scene::Bump | Scene::School => {
            let icon = match out.scene {
                Scene::Cam => p::I_CAM,
                Scene::Bump => p::I_BUMP,
                _ => p::I_SCHOOL,
            };
            if target > 0 {
                x.o.val = target;
            }
            // A camera shows its number as long as the rolling Speedup scene does.
            let shown = if out.scene == Scene::Cam {
                SPEED_LANDED
            } else {
                SIGN_LANDED
            } as f32;
            if t < shown {
                x.show_num();
            }
            x.num(pal.down);
            x.on(icon, 1.0);
            let after = (t - shown).max(0.0);
            match out.scene {
                Scene::Cam => camera_mood(&mut x, after),
                // The real bump's jolt (`JoltPose`) is the only bounce: no hop on a fixed beat.
                Scene::Bump => bump_mood(&mut x, after),
                // A school zone keeps its worried look.
                _ => {
                    x.set(F::LidT, 0.22);
                    x.set(F::Tilt, -0.15);
                }
            }
        }
        Scene::Curve | Scene::Atc => {
            let d = if out.scene == Scene::Atc {
                f32::from(s.turn_dir)
            } else if s.vturn_speed.abs() < 200 && s.vturn_speed != 0 {
                if s.vturn_speed < 0 {
                    -1.0
                } else {
                    1.0
                }
            } else {
                0.0
            };
            x.o.cdir = d;
            x.o.atc_dist = s.turn_dist.max(0);
            // look into the turn (cdir: -1 left, +1 right)
            x.set(F::Gx, d * 16.0);
            x.set(F::Gy, -2.0);
            x.o.slow_gaze = true;
            x.on(
                if out.scene == Scene::Atc {
                    p::I_TURN
                } else {
                    p::I_CURVE
                },
                1.0,
            );
            x.set(F::Eh, 82.0);
            x.set(F::Er, 34.0);
        }
        Scene::LeadBrake => {
            x.on(p::I_LEAD, 1.0);
            let p = t;
            if p < 1.7 {
                x.thrown(p, 1.7, 1.0);
            } else if p < 2.1 {
                x.set(F::Gy, -6.0);
                x.set(F::Ew, 62.0);
                x.set(F::Eh, 82.0);
            } else {
                x.set(F::LidT, 0.10);
                x.set(F::Tilt, 0.0);
                x.set(F::Gy, 10.0);
            }
        }
        Scene::Lead => {}
        Scene::Stop | Scene::Hold => {
            x.text(if out.scene == Scene::Hold {
                "정지 유지"
            } else {
                "정차"
            });
            let depart_age = if ov.stopped_secs >= REST_AFTER {
                None
            } else {
                ov.depart_age.filter(|_| ov.depart > 0.0)
            };
            if let Some(age) = depart_age {
                x.lead_depart(age);
                // Smoothly ease back to resting Stop height (76) over 1.30..1.70s so enabling
                // `resting` at 1.70s produces no single-frame height jump.
                if age > 1.30 {
                    let u = ease((age - 1.30) / 0.40);
                    x.set(F::Eh, lerp(83.0, 76.0, u));
                    x.set(F::Ew, lerp(71.0, 66.0, u));
                    x.set(F::Er, lerp(35.0, 31.0, u));
                    x.set(F::Square, u);
                }
                x.set(F::Gy, -3.0 * ov.depart);
            } else {
                x.o.resting = true;
                x.set(F::Eh, 76.0);
                x.set(F::Gy, 2.0);
            }
            x.o.slow = true;
            x.o.slow_gaze = true;
        }
        Scene::TrafficLight => {
            x.on(p::I_LIGHT, 1.0);
            if s.traffic != 2 {
                x.set(F::Gy, -12.0);
                x.set(F::Gx, -2.0);
                x.set(F::LidT, 0.24);
                x.o.slow = true;
                x.o.slow_gaze = true;
            } else {
                x.o.light_green = true;
                // Only start a pop that can finish before the eyelids begin to close.
                const POP_SECS: f32 = 0.36;
                if ov.stopped_secs < REST_AFTER && ov.stopped_secs - t <= REST_AFTER - POP_SECS {
                    x.pop(clamp(t / POP_SECS, 0.0, 1.0), 0.88);
                }
                x.set(F::Gy, -2.0);
                x.set(F::Eh, 86.0);
            }
        }
        Scene::Go => {
            if !ov.from_rest {
                if let Some(age) = ov.depart_age {
                    x.lead_depart(age);
                }
            }
        }
        Scene::PassLook => {
            if let Some(info) = out.pass {
                let pose = sample_pass_pose(info.mode, t, f32::from(info.dir));
                if info.mode == PassMode::SleepStartle && pose.round_k > 0.0 {
                    let k = clamp(pose.round_k, 0.0, 1.0);
                    x.set(F::Square, 1.0 - k);
                    x.set(F::Ew, lerp(66.0, 76.0, k));
                    x.set(F::Eh, lerp(78.0 * pose.open_h, 90.0, k));
                    x.set(F::Er, lerp(31.0, 38.0, k));
                } else {
                    x.set(F::Eh, 78.0 * pose.open_h);
                    x.set(F::Er, lerp(31.0, 34.0, pose.round_k));
                }
                x.set(F::LidT, pose.lid_t);
                x.o.resting = info.mode == PassMode::SleepStartle;
                x.o.slow = s.standstill;
                x.o.pass_pose = Some(pose);
            }
        }
        Scene::BlinkOnly => {
            let d = if s.left_blinker { -1.0 } else { 1.0 };
            x.on(p::CHEV, 1.0);
            x.o.chev_side = d as i8;
            x.o.slow_gaze = true;
            let p = wrap(t, 5.0);
            if p > 1.2 && p < 2.6 {
                x.set(F::Gx, 18.0 * d);
                x.set(F::Gy, 1.0);
            }
        }
        Scene::BlinkTurn => {
            x.on(p::CHEV, 1.0);
            x.o.chev_side = if s.left_blinker { -1 } else { 1 };
            x.o.slow_gaze = true;
        }
        Scene::Lane => {
            x.set(F::Eh, 72.0);
            x.o.slow_gaze = true;
            if s.left_blinker != s.right_blinker {
                x.on(p::CHEV, 1.0);
                x.o.chev_side = s.blinker_side();
            }
            x.set(F::Gx, 20.0 * f32::from(lane_side(out)));
            x.set(F::Gy, 4.0);
        }
        Scene::DmLook => {
            x.set(
                F::Gx,
                clamp(s.pose_yaw.to_degrees() / 30.0, -1.0, 1.0) * -34.0,
            );
            x.set(
                F::Gy,
                clamp(s.pose_pitch.to_degrees() / 25.0, -1.0, 1.0) * -16.0,
            );
            x.set(F::LidT, 0.3);
            x.set(F::LidB, 0.12);
            x.set(F::Tilt, 0.28);
        }
        Scene::Phone | Scene::Distracted => {
            let phone = out.scene == Scene::Phone;
            if phone {
                x.on(p::I_PHONE, 1.0);
            }
            match dm_level {
                0 => {
                    x.set(F::Gx, if phone { -24.0 } else { -26.0 });
                    x.set(F::Gy, if phone { 6.0 } else { 4.0 });
                    x.set(F::LidT, if phone { 0.3 } else { 0.12 });
                    x.set(F::Tilt, if phone { 0.22 } else { 0.0 });
                    x.o.slow_gaze = true;
                }
                level => {
                    let color = if level == 1 { pal.amber } else { pal.bad };
                    x.eye(color);
                    if level >= 2 {
                        x.o.rate = 1.6;
                        x.o.pulse_eye = true;
                        x.text("전방 주시");
                    }
                    if phone {
                        // 도리도리: only once a warning is up
                        x.o.phone_shake = true;
                        x.set(F::Gx, sin(t * PI * 2.0 * 1.8) * 9.0);
                        x.set(F::Gy, -3.0);
                        x.set(F::LidT, 0.18);
                        x.set(F::Tilt, 0.3);
                    } else {
                        x.set(F::LidT, if level >= 2 { 0.36 } else { 0.26 });
                        x.set(F::Tilt, if level >= 2 { 0.42 } else { 0.3 });
                        x.set(F::Gy, 2.0);
                    }
                }
            }
        }
        Scene::Lockout => {
            let minutes = ((100.0 - clamp(s.lockout_recovery, 0.0, 100.0)) * 30.0 / 100.0)
                .ceil()
                .max(1.0) as i32;
            x.on(p::TXT, 1.0);
            let _ = write!(x.o.caption, "활성화 잠김 · {minutes}분");
            x.o.lock_p = clamp(s.lockout_recovery / 100.0, 0.0, 1.0);
            x.on(p::LOCK, 1.0);
            x.o.lock_ref = s.refuse_sound;
            x.set(F::Tilt, -0.25);
            x.set(F::LidT, 0.3);
            x.set(F::Gy, 2.0);
        }
        // A manual takeover request uses the amber yoke without changing DM awareness.
        Scene::Hands if s.steer_required && dm_level == 0 => x.yoke(2, pal),
        Scene::Hands => x.yoke(dm_level, pal),
        Scene::Unresp => {
            x.yoke(dm_level.max(1), pal);
            x.on(p::I_FACE, 1.0);
            x.o.face_icon = FaceIcon::Lost;
        }
        Scene::SteerSat => {
            x.yoke(if t < 3.0 { 1 } else { 2 }, pal);
            x.on(p::I_CURVE, 1.0);
            x.o.cdir = if s.steering_deg > 0.0 { -1.0 } else { 1.0 };
        }
        Scene::BrakeRelief => x.phew(clamp(t / 1.6, 0.0, 1.0)),
        Scene::Fcw | Scene::Aeb | Scene::HardBrake => {
            let (end, fcw) = match out.scene {
                Scene::Fcw => (2.4, 1),
                Scene::Aeb => (2.8, 2),
                _ => (1.7, 0),
            };
            if t < end {
                match fcw {
                    1 => {
                        x.eye(pal.bad);
                        x.surprise();
                        x.set(F::Gy, 12.0);
                        x.on(p::FCWCAR, 1.0);
                        x.on(p::BORDER, 1.0);
                        x.on(p::EXCL, 1.0);
                        x.o.rate = 3.2;
                        x.o.pulse_eye = true;
                    }
                    2 => {
                        x.eye(pal.bad);
                        x.on(p::FCWCAR, 1.0);
                        x.on(p::BORDER, 1.0);
                        x.on(p::MARK, 1.0);
                        x.o.rate = 4.0;
                        x.o.pulse_eye = true;
                        x.set(F::LidT, 0.42);
                        x.set(F::Tilt, 0.55);
                        x.set(F::Ew, 94.0);
                        x.set(F::Eh, 64.0);
                        x.set(F::Er, 26.0);
                        x.set(F::Gy, 22.0);
                        x.set(F::Rot, sin(t * 30.0) * 0.03);
                    }
                    _ => x.thrown(t, end, 1.0),
                }
            } else if fcw == 0 {
                x.set(F::Gy, -6.0);
                x.set(F::Ew, 62.0);
                x.set(F::Eh, 82.0);
            } else {
                x.phew(clamp((t - end) / 1.6, 0.0, 1.0));
            }
        }
        Scene::HardAccel => {
            if t < 1.8 {
                x.thrown(t, 1.8, -1.0);
            } else {
                x.set(F::Gy, 8.0);
                x.set(F::Ew, 72.0);
                x.set(F::Eh, 70.0);
            }
        }
        Scene::GasOverride => {
            x.set(F::Gy, -7.0);
            x.set(F::LidB, 0.35);
            x.set(F::Eh, 80.0);
            x.o.slow_gaze = true;
        }
        Scene::SteerOverride => {
            x.o.slow_gaze = true;
        }
        Scene::Cutin => {
            let k = ease(clamp(t / 1.6, 0.0, 1.0));
            x.o.lead_x = 210.0 * (1.0 - k);
            x.set(F::Gx, lerp(24.0, 0.0, k));
            x.set(F::Tilt, 0.0);
            if t < 0.6 {
                x.set(F::LidT, 0.0);
                x.surprise();
            } else {
                x.set(F::LidT, 0.10);
                x.set(F::Eh, 78.0);
            }
        }
        Scene::LaneBlocked => {
            let d = f32::from(lane_side(out));
            if d != 0.0 {
                x.on(p::CHEV, 1.0);
                x.o.chev_side = d as i8;
                x.on(p::BSD, 1.0);
                x.o.bsd = (d < 0.0, d > 0.0);
            }
            if t < 1.0 {
                x.set(F::Gx, 22.0 * d);
            } else if t < 2.2 {
                x.set(F::Gx, sin((t - 1.0) * 12.0) * 10.0);
                x.set(F::LidT, 0.2);
                x.set(F::Tilt, 0.3);
            } else {
                x.set(F::LidT, 0.12);
            }
        }
        Scene::Resume => {
            x.text("재출발 필요");
            x.lead_depart(t);
            x.set(F::Gy, -8.0);
            x.set(F::LidT, 0.10);
            x.o.slow_gaze = true;
        }
        Scene::StatLead => {
            x.text("정지 차량");
            x.surprise();
            x.set(F::LidT, 0.0);
            x.set(F::Tilt, 0.0);
            x.set(F::Gy, 8.0);
        }
        Scene::Personality => {
            let name = match s.personality {
                0 => "민첩",
                2 => "편안",
                _ => "표준",
            };
            x.on(p::TXT, 1.0);
            let _ = write!(x.o.caption, "주행 성향 · {name}");
            if t < 0.22 {
                x.set(F::LidT, 1.0);
            }
            x.set(F::Hop, if t > 0.22 && t < 0.6 { 0.45 } else { 0.0 });
        }
        Scene::Bookmark => {
            x.on(p::SPARK, if t < 1.2 { 1.0 } else { 0.0 });
            x.soft_smile(1.0);
            x.set(F::Gy, -4.0);
            x.text("북마크 저장");
        }
        Scene::Ldw => {
            let d = if s.steering_deg > 0.0 { -1.0 } else { 1.0 };
            x.eye(pal.amber);
            x.set(F::Gx, d * 20.0);
            x.set(F::Rot, d * 0.04);
            x.set(F::LidT, 0.2);
            x.set(F::Tilt, 0.3);
            x.text("차선 이탈");
        }
        Scene::Impact => {
            if t < 0.6 {
                x.set(F::Rot, sin(t * 55.0) * 0.14 * (1.0 - t / 0.6));
                x.set(F::Gx, sin(t * 41.0) * 14.0 * (1.0 - t / 0.6));
                x.surprise();
                x.on(p::EXCL, 1.0);
            } else {
                x.set(F::Swirl, 1.0);
                x.set(F::Square, 0.0);
                x.set(F::Ew, 66.0);
                x.set(F::Eh, 66.0);
                x.set(F::Er, 33.0);
                x.set(F::Rot, sin(t * 3.0) * 0.08);
                x.text("충격 감지");
            }
        }
        Scene::NoEngage | Scene::HoldRefuse => {
            let reason = if out.scene == Scene::HoldRefuse {
                "오토홀드 중 · 켤 수 없음"
            } else {
                NO_ENTRY_REASONS
                    .get(usize::from(s.no_entry_reason))
                    .copied()
                    .unwrap_or("켤 수 없음")
            };
            x.text(reason);
            if out.scene == Scene::HoldRefuse {
                // Owner mockup `hold_refuse`: warm round eyes, flat lids, one look down at the brake.
                // Cream even when lateral control is on, which would otherwise tint the eyes.
                x.eye(pal.eye);
                x.set(F::Tilt, 0.0);
                x.set(F::LidT, 0.15);
                x.set(F::Gy, 16.0);
            } else {
                x.set(F::Tilt, -0.28);
                x.set(F::LidT, 0.3);
                x.set(F::Gy, 6.0);
            }
            let q = t - if out.scene == Scene::HoldRefuse {
                1.5
            } else {
                0.0
            };
            // 도리도리: the whole head turns. A gaze wiggle this fast was smeared away by the springs.
            // It is drawn on top of the eased look and never cached, so it stops the frame the scene does.
            x.o.head_shake = if out.scene == Scene::HoldRefuse {
                hold_refuse_yaw(q)
            } else {
                refuse_yaw(q)
            };
            x.o.suppress_blink |= x.o.head_shake != 0.0;
        }
        Scene::RebootReq => {
            let p = wrap(t, 3.0);
            x.set(F::LidT, 0.18);
            x.set(
                F::Gy,
                -6.0 + if p < 0.45 {
                    sin(p / 0.45 * PI) * 8.0
                } else {
                    0.0
                },
            );
            x.text("재부팅 필요");
        }
        Scene::Device => {
            let reason = usize::from(s.device_reason);
            x.text(DEVICE_REASONS.get(reason).copied().unwrap_or("기기 점검"));
            x.eye(pal.amber);
            x.set(F::Tilt, -0.22);
            x.set(F::LidT, 0.25);
            x.set(F::Gy, 4.0);
            if reason == 0 {
                x.on(p::SWEAT, 1.0);
            }
        }
        Scene::Calib | Scene::Recalib => {
            let pct = clamp(s.cal_perc, 0.0, 100.0).round() as i32;
            x.on(p::HORIZON, 1.0);
            x.o.hz_pct = pct as f32;
            x.o.hz_tilt = 0.1 * (1.0 - pct as f32 / 100.0);
            x.o.hz_col = pal.fg;
            x.set(F::Gx, sin(t * 1.1) * 22.0);
            x.set(F::Gy, -4.0);
            x.set(F::LidT, 0.1);
            x.o.slow_gaze = true;
            x.on(p::TXT, 1.0);
            let what = if out.scene == Scene::Recalib {
                "다시 보정 중"
            } else {
                "보정 중"
            };
            let _ = write!(x.o.caption, "{what} {pct}%");
        }
        Scene::CalibFail => {
            x.on(p::HORIZON, 1.0);
            x.o.hz_tilt = 0.1;
            x.o.hz_col = pal.bad;
            x.o.hz_pct = -1.0;
            x.eye(pal.amber);
            x.set(F::Tilt, -0.22);
            x.set(F::LidT, 0.25);
            x.set(F::Gy, 4.0);
            x.text("보정 실패 · 장착 확인");
        }
        Scene::DmSearch => {
            x.on(p::I_FACE, 1.0);
            x.o.face_icon = FaceIcon::Search;
            x.set(F::Gy, -8.0);
            x.set(F::Gx, sin(t * 0.9) * 20.0);
            x.set(F::LidT, 0.1);
            x.o.slow_gaze = true;
            x.text("운전자 찾는 중");
        }
        Scene::DmFound => {
            if t < 2.6 {
                x.on(p::I_FACE, 1.0);
                x.o.face_icon = FaceIcon::Found;
                x.set(F::Gy, -10.0);
                if t < 1.2 {
                    x.set(F::LidT, 1.0);
                }
                x.set(F::Hop, if t > 1.2 && t < 1.6 { 0.5 } else { 0.0 });
                x.set(F::LidB, 0.3);
            } else {
                x.set(F::LidT, 0.12);
            }
        }
        Scene::DmLost => {
            x.on(p::I_FACE, 1.0);
            x.o.face_icon = FaceIcon::Lost;
            x.eye(pal.amber);
            let k = ((t / 1.3).floor() as i32 % 3).clamp(0, 2) as usize;
            x.set(F::Gx, [-22.0, 20.0, -8.0][k]);
            x.set(F::Gy, -6.0);
            x.set(F::LidT, 0.15);
            x.set(F::Tilt, -0.15);
            x.text("운전자 안 보임");
        }
        Scene::Takeover => {
            x.surprise();
            x.eye(pal.bad);
            x.on(p::MARK, 1.0);
            x.on(p::BORDER, 1.0);
            x.o.rate = 1.8;
        }
        Scene::Fault => {
            x.set(F::Swirl, 1.0);
            x.set(F::Square, 0.0);
            x.set(F::Ew, 66.0);
            x.set(F::Eh, 66.0);
            x.set(F::Er, 33.0);
            x.set(F::Rot, sin(t * 1.7) * 0.07);
        }
        Scene::ParkWake => {
            if s.gear == Gear::Reverse {
                x.o.gear = b'R';
                x.o.r_t = Some(t);
                x.on(p::I_GEAR, 1.0);
                if s.left_blinker && s.right_blinker {
                    x.on(p::HZ, 1.0);
                }
            }
            // Pops and bleary eyes, a short gather with the eyes squeezed shut, a quick
            // 3-cycle shiver head shake, then immediately face front and open clearly.
            if t < 0.7 {
                x.o.wake_pops = Some((t, false));
            }
            x.o.doze_left = Some(1.0 - ease(t / 0.4));
            let shut = if t < WAKE_GATHER {
                lerp(0.85, 0.5, ease(t / 0.4))
            } else if t < WAKE_OPEN {
                0.92
            } else {
                0.92 * (1.0 - ease((t - WAKE_OPEN) / 0.2))
            };
            x.set(F::LidT, shut);
            if t < WAKE_OPEN {
                // Dip the head while gathering strength and hold it there through the shake.
                x.set(F::Gy, 4.0 + 5.0 * ease((t - WAKE_GATHER) / 0.16));
                x.set(F::Eh, 74.0);
                x.o.slow = true;
            } else {
                let s = t - WAKE_OPEN;
                x.set(F::Eh, 84.0);
                x.set(F::Gy, -2.0 * (1.0 - ease(s / 0.7)));
                if s < 0.4 {
                    x.set(F::Hop, 0.45);
                }
            }
            // The turn bypasses the springs, which would smear a shake this fast.
            x.o.pass_pose = Some(PassPose {
                turn: Turn {
                    yaw: wake_yaw(t),
                    level: WAKE_LID_LINE,
                    ..Turn::default()
                },
                open_h: 1.0,
                round_k: 0.0,
                lid_t: shut,
                doze_lid: 1.0,
                doze_lean: 1.0,
                suppress_blink: true,
            });
        }
        Scene::TouchWake => {
            x.o.doze_left = Some(1.0 - ease(t / 0.4));
            // 0.0..0.45s: radial pop burst (팡) + startled wide-awake flash
            // 0.45..1.55s: sheepish mild smile (softer than EgpuOn)
            // 1.55..2.1s: return to alert normal
            if t < 0.55 {
                x.o.wake_pops = Some((t, true));
            }
            if t < 0.45 {
                x.surprise();
                x.set(F::Hop, 0.75 * (1.0 - ease(t / 0.45)));
                x.set(F::Gy, -4.0);
            } else if t < 1.55 {
                let s = t - 0.45;
                let env = ease(s / 0.22);
                x.soft_smile(env);
                x.set(F::Tilt, -0.08 * env);
                x.set(F::Gx, 6.0 * env);
                x.set(F::Gy, 2.0 * env);
                x.set(F::Eh, lerp(78.0, 74.0, env));
            } else {
                let k = 1.0 - ease((t - 1.55) / 0.55);
                x.soft_smile(k);
                x.set(F::Tilt, -0.08 * k);
                x.set(F::Gx, 6.0 * k);
                x.set(F::Gy, 2.0 * k);
                x.set(F::Eh, lerp(78.0, 74.0, k));
            }
        }
        Scene::TunnelEntry => {
            if ov.tunnel_day {
                let env = smootherstep(t / 0.65) * (1.0 - smootherstep((t - 0.70) / 2.30));
                x.set(F::Ew, 66.0 * (1.0 + 0.075 * env));
                x.set(F::Eh, 78.0 * (1.0 + 0.135 * env));
                x.set(F::Er, lerp(31.0, 35.0, env));
                x.set(F::LidT, 0.0);
                x.set(F::Gy, -4.0 * env);
                x.o.sep_delta = 2.6 * env;
                x.o.suppress_blink = env > 0.01;
            } else {
                let env = smootherstep(t / 0.60) * (1.0 - smootherstep((t - 0.80) / 1.60));
                x.set(F::Eh, 78.0 * (1.0 + 0.022 * env));
                x.set(F::Er, lerp(31.0, 35.0, 0.18 * env));
                x.set(F::LidT, lerp(0.12, 0.09, env));
                x.set(F::Gy, -env);
                x.o.suppress_blink = env > 0.01;
            }
        }
        Scene::TunnelExit => {
            if ov.tunnel_day {
                // The lower lid and eye spacing have no springs. Ease in late sunlight
                // without restarting the exit clock or extending its original fade.
                let ramp = ov
                    .tunnel_upgrade_age
                    .map_or(1.0, |age| smootherstep(age / 0.28));
                let env = ramp * smootherstep(t / 0.78) * (1.0 - smootherstep((t - 1.35) / 1.65));
                x.set(F::Ew, 66.0 * (1.0 + 0.04 * env));
                x.set(F::Eh, 78.0 * (1.0 - 0.11 * env));
                x.set(F::Er, 31.0);
                x.set(F::LidT, 0.35 * env);
                x.set(F::Tilt, 0.14 * env);
                x.set(F::Gy, 4.5 * env);
                x.set(F::Rot, 0.018 * env);
                x.o.squint_b = 0.21 * env;
                x.o.sep_delta = -4.0 * env;
                x.o.suppress_blink = env > 0.01;
            } else {
                let env = smootherstep(t / 0.65) * (1.0 - smootherstep((t - 0.80) / 1.25));
                x.set(F::LidT, 0.01 * env);
                x.o.suppress_blink = env > 0.01;
            }
        }
        Scene::ParkProximity => {
            // Preserve Reverse R chevrons and hazard arrows while showing understated ultrasonic eyes.
            if s.gear == Gear::Reverse {
                x.o.gear = b'R';
                x.o.r_t = Some(t);
                x.on(p::I_GEAR, 1.0);
            }
            if s.left_blinker && s.right_blinker {
                x.on(p::HZ, 1.0);
            }
            // The everyday eyes. Everything the sensors do to them (backing off, the glance, the lids
            // and the tint) comes from `ultra`, in one motion through every level.
            x.o.suppress_blink = true;
        }
        Scene::ParkClear => {
            if s.gear == Gear::Reverse {
                x.o.gear = b'R';
                x.o.r_t = Some(t);
                x.on(p::I_GEAR, 1.0);
            }
            if s.left_blinker && s.right_blinker {
                x.on(p::HZ, 1.0);
            }
            // Owner-refined understated relief (2026-12-13): smooth return to calm colour +
            // one short, soft eye-close and reopen (no final smile or blush).
            x.o.suppress_blink = true;
            if t < 0.75 {
                x.set(F::Ln, 1.0);
                x.set(F::Cv, 8.0);
                x.set(F::Ew, 70.0);
                x.set(F::Gy, 3.0);
            } else if t < 1.35 {
                x.set(F::Ew, 67.0);
                x.set(F::Eh, 76.0);
                x.set(F::Gy, 0.0);
            }
        }
        Scene::Greeting => {
            x.o.suppress_blink = true;
            x.o.greeting = Some((ov.greeting, t, ov.greeting.duration() as f32 - t));
            match ov.greeting {
                GreetingKind::Morning => {
                    if t < 0.45 {
                        x.set(F::Ln, 1.0);
                        x.set(F::Cv, 11.0);
                        x.set(F::Gy, 10.0);
                    } else if t < 1.5 {
                        let k = ease((t - 0.45) / 0.7);
                        x.set(F::Gy, 10.0);
                        x.head_back(k, 28.0);
                        // the sleeping stroke bends into the thin line, then hands over to it
                        x.set(F::Ln, if t < 0.95 { 1.0 } else { 0.0 });
                        x.set(F::Droop, 1.0);
                        x.set(F::Jx, sin(t * 34.0) * 1.6 * k);
                    } else if t < 1.8 {
                        x.set(F::Ew, 62.0);
                        x.set(F::Eh, 96.0);
                        x.set(F::Er, 30.0);
                        x.set(F::Gy, -6.0);
                    } else if t < 2.75 {
                        x.set(F::LidB, 1.0);
                        x.set(F::Hop, 0.7);
                        x.on(p::SPARK, 1.0);
                        x.on(p::BLUSH, 0.7);
                    }
                }
                GreetingKind::Noon => {
                    x.o.blink_scale =
                        1.0 - pulse_window(t, 0.3, 0.2).max(pulse_window(t, 0.6, 0.2));
                    if t < 1.0 {
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 88.0);
                        x.set(F::Er, 35.0);
                        x.set(F::Gy, -3.0);
                        if t > 0.75 {
                            x.on(p::SPARK, 1.0);
                        }
                    } else if t < 2.05 {
                        x.soft_smile(1.0);
                        x.set(F::Gy, -2.0);
                        if t < 1.6 {
                            x.on(p::SPARK, 1.0);
                        }
                        x.on(p::BLUSH, 0.35);
                    }
                }
                GreetingKind::Evening => {
                    // Gentle tired-relief eye close -> cozy rounded smile with blush and slow
                    // comforting nod, keeping the default eye colour.
                    if t < 0.75 {
                        x.set(F::Ln, 1.0);
                        x.set(F::Cv, 10.0);
                        x.set(F::Ew, 72.0);
                        x.set(F::Gy, 5.0);
                        x.on(p::BLUSH, 0.35 * ease(t / 0.75));
                    } else if t < 2.55 {
                        let nod = pulse_window(t, 1.05, 0.85);
                        x.set(F::LidB, 0.92);
                        x.set(F::Ew, 74.0);
                        x.set(F::Eh, 74.0);
                        x.on(p::BLUSH, 1.0);
                        x.set(F::Gy, 2.0 + 14.0 * nod);
                        x.set(F::Rot, 0.035 * nod);
                    }
                }
                GreetingKind::Night => {
                    if t < 0.55 || (1.05..1.25).contains(&t) || (1.6..1.76).contains(&t) {
                        x.set(F::Ln, 1.0);
                        x.set(F::Cv, 9.0);
                        x.set(F::Gy, if t < 0.55 { 13.0 } else { 10.0 });
                    } else if t < 1.05 {
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 28.0);
                        x.set(F::Er, 14.0);
                        x.set(F::Gy, 11.0);
                        x.set(F::Rot, -0.05);
                    } else if t < 1.6 {
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 42.0);
                        x.set(F::Er, 21.0);
                        x.set(F::Gy, 8.0);
                        x.set(F::Rot, 0.04);
                    } else if t < 1.95 {
                        x.set(F::Eh, 64.0);
                        x.set(F::Er, 31.0);
                        x.set(F::Gy, 2.0);
                    } else if t < 2.4 {
                        x.set(F::Eh, 82.0);
                        x.set(F::Er, 33.0);
                        x.set(F::Gy, -3.0);
                        x.set(
                            F::Jx,
                            sin((t - 1.95) * 28.0) * 13.0 * (1.0 - (t - 1.95) / 0.5),
                        );
                    } else if t < 3.25 {
                        x.soft_smile(1.0);
                        x.on(p::BLUSH, 0.6);
                    }
                }
                GreetingKind::Arrival => {
                    let mood = ov.arrival_mood;
                    // Lids press together with every heave under the pin.
                    let strain = crate::paint::hud::lift_strain(t);
                    x.set(F::LidT, crate::paint::hud::LIFT_LID * strain);
                    x.set(F::Tilt, 0.10 * strain);
                    let t = t - crate::paint::hud::ARRIVAL_LIFT_SECS;
                    match mood {
                        crate::mood::DriveMood::Calm => {
                            let sm = if t <= 2.65 {
                                0.0
                            } else if t <= 3.05 {
                                lerp(0.0, 1.0, arrival_io((t - 2.65) / 0.40))
                            } else if t <= 3.90 {
                                1.0
                            } else if t <= 4.14 {
                                lerp(1.0, 0.0, arrival_io((t - 3.90) / 0.24))
                            } else {
                                0.0
                            };
                            x.soft_smile(sm);
                        }
                        crate::mood::DriveMood::Normal => {
                            let sm = arrival_smile(t);
                            x.set(F::LidB, clamp(sm, 0.0, 1.0));
                        }
                        crate::mood::DriveMood::Live => {
                            let sm = if t <= 2.60 {
                                0.0
                            } else if t <= 2.78 {
                                lerp(0.0, 1.0, arrival_back((t - 2.60) / 0.18))
                            } else if t <= 3.90 {
                                1.0
                            } else if t <= 4.14 {
                                lerp(1.0, 0.0, arrival_io((t - 3.90) / 0.24))
                            } else {
                                0.0
                            };
                            x.set(F::LidB, clamp(sm, 0.0, 1.0));
                            let rot = if t <= 2.60 {
                                0.0
                            } else if t <= 2.78 {
                                lerp(0.0, -0.10, ease((t - 2.60) / 0.18))
                            } else if t <= 3.15 {
                                lerp(-0.10, 0.10, arrival_io((t - 2.78) / 0.37))
                            } else if t <= 3.50 {
                                lerp(0.10, -0.05, arrival_io((t - 3.15) / 0.35))
                            } else if t <= 3.70 {
                                lerp(-0.05, 0.0, arrival_io((t - 3.50) / 0.20))
                            } else {
                                0.0
                            };
                            x.set(F::Rot, rot);
                        }
                        crate::mood::DriveMood::Rough => {
                            if t < 3.55 {
                                let lid = if t <= 2.65 {
                                    0.0
                                } else if t <= 2.95 {
                                    lerp(0.0, 0.46, arrival_io((t - 2.65) / 0.30))
                                } else {
                                    0.46
                                };
                                let tilt = if t <= 2.55 {
                                    0.0
                                } else if t <= 2.95 {
                                    lerp(0.0, -0.30, arrival_io((t - 2.55) / 0.40))
                                } else {
                                    -0.30
                                };
                                if t > 2.55 {
                                    x.set(F::LidT, lid);
                                    x.set(F::Tilt, tilt);
                                }
                            } else {
                                let sm = if t <= 3.90 {
                                    1.0
                                } else if t <= 4.14 {
                                    lerp(1.0, 0.0, arrival_io((t - 3.90) / 0.24))
                                } else {
                                    0.0
                                };
                                x.soft_smile(sm);
                            }
                        }
                    }
                }
            }
        }
        Scene::TapReact => {
            x.o.suppress_blink = true;
            match ov.tap_react {
                TapReactKind::Wink => {
                    if (0.12..1.15).contains(&t) {
                        // Approved continuous wink: right eye closes via lnR (k=170, z=1.0) inside
                        // eye_shape without 80% line switch; open left eye eh=60, er=29, lbL=0.2, gy=3, rot=0.06.
                        x.set(F::LnR, 1.0);
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 60.0);
                        x.set(F::Er, 29.0);
                        x.set(F::LbL, 0.2);
                        x.set(F::LbR, 0.0);
                        x.set(F::LidB, 0.0);
                        x.set(F::Rot, 0.06);
                        x.set(F::Gy, 3.0);
                        x.on(p::BLUSH, 0.55);
                    }
                }
                TapReactKind::Smile => {
                    if (0.08..1.5).contains(&t) {
                        x.set(F::LidB, 1.0);
                        x.set(F::Gy, -2.0);
                        x.set(F::Hop, if (0.2..1.2).contains(&t) { 0.5 } else { 0.0 });
                        x.on(p::BLUSH, 0.8);
                    }
                }
                TapReactKind::Wow => {
                    if (0.05..1.05).contains(&t) {
                        x.surprise();
                        x.set(F::Gy, -5.0);
                    }
                }
                TapReactKind::Tilt => {
                    if (0.08..1.55).contains(&t) {
                        // Approved mockup: no asym, rot=0.184 (~10.5 deg), gx=0, gy=-3, eh=82, er=33.
                        x.set(F::Rot, 0.184);
                        x.set(F::Gx, 0.0);
                        x.set(F::Gy, -3.0);
                        x.set(F::Eh, 82.0);
                        x.set(F::Er, 33.0);
                    }
                }
                TapReactKind::Blink => {
                    x.o.blink_scale =
                        1.0 - pulse_window(t, 0.12, 0.22).max(pulse_window(t, 0.44, 0.22));
                    if (0.68..1.2).contains(&t) {
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 84.0);
                        x.set(F::Er, 34.0);
                        x.on(p::SPARK, 0.7);
                    }
                }
                TapReactKind::Shy => {
                    if t < 0.2 {
                        x.set(F::Eh, 86.0);
                        x.set(F::Er, 34.0);
                    } else if t < 1.6 {
                        let k = ease((t - 0.2) / 0.45);
                        x.set(F::LidB, 0.9);
                        x.set(F::Ew, 62.0);
                        x.set(F::Eh, 68.0);
                        x.set(F::Gy, 24.0 * k);
                        x.set(F::Rot, 0.07 * k);
                        x.set(F::Gx, if (1.0..1.3).contains(&t) { 7.0 } else { -5.0 });
                        x.on(p::BLUSH, 1.0);
                    }
                }
            }
        }
        Scene::Pet => {
            x.o.suppress_blink = true;
            if ov.pet_active {
                let k = sin(t * 2.4);
                x.set(F::Ln, 1.0);
                x.set(F::Cv, 17.0);
                x.set(F::Ew, 74.0);
                x.set(F::Gy, 4.0);
                x.set(F::Rot, k * 0.055);
                x.set(F::Sx, k * 8.0);
                x.on(p::BLUSH, 1.0);
            }
        }
        Scene::Tickle => {
            x.o.suppress_blink = true;
            if t < 1.95 {
                x.set(F::Ln, 1.0);
                x.on(p::BLUSH, 1.0);
                x.set(F::Gy, 2.0);
                if (0.13..1.7).contains(&t) {
                    x.set(F::Sq, 1.0);
                    x.set(F::Jx, sin(t * 27.0) * 5.0 * (1.0 - t / 1.8));
                }
                if t > 1.05 {
                    x.set(F::Rot, -0.08);
                }
            } else {
                x.set(F::Gx, -12.0);
            }
        }
        Scene::GazeMatch => {
            x.o.suppress_blink = true;
            match ov.gaze_react {
                GazeReactKind::Driver(variant) | GazeReactKind::Passenger(variant) => {
                    let dir =
                        crate::signals::seat_dir(matches!(ov.gaze_react, GazeReactKind::Driver(_)));
                    // Section control never smiles, not even back at the driver: tilt instead.
                    let variant = if s.section_active && variant == SeatGazeVariant::Smile {
                        SeatGazeVariant::Tilt
                    } else {
                        variant
                    };
                    match variant {
                        SeatGazeVariant::Smile => {
                            if t < 1.55 {
                                x.set(F::Gx, dir * 26.0);
                            }
                            if t < 0.42 {
                                x.set(F::Eh, 86.0);
                                x.set(F::Er, 34.0);
                            } else if t < 1.55 {
                                x.soft_smile(1.0);
                                x.on(p::BLUSH, 0.5);
                            }
                        }
                        SeatGazeVariant::Wink => {
                            if t < 1.55 {
                                x.set(F::Gx, dir * 26.0);
                            }
                            if (0.25..1.45).contains(&t) {
                                // Approved continuous wink: driver (-1) closes right eye (lnR), passenger (+1) closes left eye (lnL).
                                x.set(F::Ew, 70.0);
                                x.set(F::Eh, 60.0);
                                x.set(F::Er, 29.0);
                                if dir < 0.0 {
                                    x.set(F::LnR, 1.0);
                                    x.set(F::LbL, 0.2);
                                } else {
                                    x.set(F::LnL, 1.0);
                                    x.set(F::LbR, 0.2);
                                }
                                x.set(F::Rot, dir * 0.06);
                                x.set(F::Gy, 3.0);
                                x.on(p::BLUSH, 0.5);
                            }
                        }
                        SeatGazeVariant::Tilt => {
                            if (0.12..1.7).contains(&t) {
                                // Approved mockup: no asym, rot=dir*0.184, sx=dir*44 (parallel shift, gx=0), gy=-3, eh=82, er=33.
                                x.set(F::Sx, dir * 44.0);
                                x.set(F::Gx, 0.0);
                                x.set(F::Rot, dir * 0.184);
                                x.set(F::Gy, -3.0);
                                x.set(F::Eh, 82.0);
                                x.set(F::Er, 33.0);
                            }
                        }
                        SeatGazeVariant::DoubleBlink => {
                            if t < 1.7 {
                                x.set(F::Gx, dir * 26.0);
                            }
                            x.o.blink_scale =
                                1.0 - pulse_window(t, 0.25, 0.2).max(pulse_window(t, 0.55, 0.2));
                            if (0.8..1.7).contains(&t) {
                                x.soft_smile(1.0);
                                x.on(p::SPARK, 0.8);
                            }
                        }
                    }
                }
                GazeReactKind::BothAlternate => {
                    if t < 0.75 {
                        x.set(F::Gx, -26.0);
                    } else if t < 1.55 {
                        x.set(F::Gx, 26.0);
                    } else if (1.75..2.8).contains(&t) {
                        x.set(F::LidB, 1.0);
                        x.set(F::Hop, 0.6);
                        x.on(p::BLUSH, 0.8);
                    }
                    if t < 1.75 {
                        x.set(F::Eh, 84.0);
                        x.set(F::Er, 33.0);
                    }
                }
                GazeReactKind::BothShy => {
                    if t < 0.5 {
                        x.set(F::Eh, 88.0);
                        x.set(F::Er, 34.0);
                    } else if t < 2.5 {
                        let k = ease((t - 0.5) / 0.6);
                        x.set(F::LidB, 0.9);
                        x.set(F::Ew, 62.0);
                        x.set(F::Eh, 68.0);
                        x.set(F::Gy, 24.0 * k);
                        x.set(F::Rot, 0.07 * k);
                        x.set(F::Gx, if (1.5..1.9).contains(&t) { 7.0 } else { -5.0 });
                        x.on(p::BLUSH, 1.0);
                    }
                }
                GazeReactKind::BothBlink => {
                    if t < 1.6 {
                        x.set(F::Ew, 70.0);
                        x.set(F::Eh, 86.0);
                        x.set(F::Er, 34.0);
                    }
                    x.o.blink_scale =
                        1.0 - pulse_window(t, 0.4, 0.22).max(pulse_window(t, 0.72, 0.22));
                    if (0.95..1.6).contains(&t) {
                        x.on(p::SPARK, 1.0);
                    }
                }
            }
        }
        Scene::DriveBreak => {
            x.o.suppress_blink = true;
            x.on(p::TXT, 1.0);
            format_drive_break_caption(&mut x.o.caption, ov.drive_break_mins.max(30));
            match ov.drive_break {
                DriveBreakKind::Yawn => {
                    // sleepy, a slow breath in with the head back, a rest at the top, the breath out
                    // until the line lies level, and only then the eyes open, slowly
                    let up = inhale((t - 0.45) / 1.0);
                    let top = ease((t - 1.35) / 0.6);
                    let down = exhale((t - 2.05) / 1.0);
                    let open = ease((t - 3.25) / 0.75);
                    x.set(F::Eh, lerp(46.0, 82.0, open));
                    x.set(F::Er, lerp(23.0, 32.0, open));
                    // it sinks a little before it rises
                    x.set(F::Gy, 5.0 + 3.0 * ease(t / 0.45));
                    x.head_back(up, 23.0 + 3.0 * top);
                    x.set(F::Gy, lerp(x.get(F::Gy) + 25.0 * down, 0.0, open));
                    // the line follows the head down
                    x.set(F::Level, exhale((t - 2.13) / 1.0));
                    x.set(F::Droop, up * (1.0 - open));
                    x.set(F::Rot, -0.03 * (up - down));
                    if (1.4..2.05).contains(&t) {
                        x.on(p::SWEAT, 0.75);
                    }
                    if (2.1..2.8).contains(&t) {
                        x.on(p::PUFF, 1.0);
                        x.o.puff_t = clamp((t - 2.1) / 0.7, 0.0, 1.0);
                    }
                }
                DriveBreakKind::Cheer => {
                    if t < 0.6 {
                        x.set(F::Ew, 86.0);
                        x.set(F::Eh, 48.0);
                        x.set(F::Er, 24.0);
                        x.set(F::Gy, 15.0);
                    } else if t < 2.3 {
                        x.set(F::LidB, 1.0);
                        x.set(F::Hop, 1.0);
                        x.set(F::Gy, -3.0);
                        x.on(p::SPARK, 1.0);
                        x.on(p::BLUSH, 0.8);
                    }
                }
            }
        }
        Scene::GapBand => {
            // Rounded reaction eyes at normal size (66×78, rad 31), gently tracking lead lateral
            // sway inside the gap band (max ±13 px). Publisher signal wiring is deferred to feat/gap-band.
            x.set(F::Square, 0.0);
            x.set(F::Gx, clamp(ov.gap_band_lead_lat, -1.0, 1.0) * 13.0);
            x.o.slow_gaze = true;
        }
    }
    if let Some(pt) = ov.park_sleep_secs {
        if matches!(out.scene, Scene::Stop | Scene::Hold | Scene::Ready) {
            let doze = Doze::at(pt);
            x.o.sleep = Some(doze);
            let age = pt - (Doze::CLOSED + Doze::THIRD + Doze::SETTLE);
            if age >= 0.0 && ov.wake_age.is_none() && s.dm_level == 0 {
                x.o.zzz_age = Some(age);
            }
        }
    } else if ov.stopped_secs >= REST_AFTER
        && matches!(
            out.scene,
            Scene::Stop
                | Scene::Hold
                | Scene::TrafficLight
                | Scene::PassLook
                | Scene::Engage
                | Scene::Disengage
        )
    {
        x.o.interrupt_doze = matches!(out.scene, Scene::Engage | Scene::Disengage);
        let t = ov.stopped_secs - REST_AFTER;
        let mut doze = Doze::at(t);
        if let Some(pose) = x.o.pass_pose {
            doze.closure *= pose.doze_lid;
            doze.pitch *= pose.doze_lean;
            doze.roll *= pose.doze_lean;
            doze.breath *= pose.doze_lean;
        }
        x.o.sleep = Some(doze);
        // Keep the glyph clock out of the pose carried into the wake animation.
        let age = t - (Doze::CLOSED + Doze::THIRD + Doze::SETTLE);
        let age = ov.resleep_age.map_or(age, |resleep| age.min(resleep));
        if age >= 0.0 && ov.wake_age.is_none() && s.dm_level == 0 {
            x.o.zzz_age = Some(age);
        }
    }
    dm_gauge(&mut x, out, pal);
    finish(&mut x, out, pal, target);
    parking(&mut x, out);
    life_cue(&mut x, out);
    no_smile_in_section(&mut x, out);
    x.o
}

/// The two parking motions that live in the rig across scenes.
fn parking(x: &mut T, out: &Output) {
    if x.o.park_in.is_some() {
        x.o.suppress_blink = true;
        // the P speaks for itself; the caption returns with the everyday eyes
        x.o.caption = Default::default();
    }
    let near = out.scene == Scene::ParkProximity;
    use crate::ultra::Release;
    x.o.ultra = crate::ultra::Input {
        zones: if near { out.overlays.park_zones } else { Default::default() },
        level: if near { out.overlays.park_prox_level } else { 0 },
        release: if out.scene.layer() <= Layer::P1 {
            Release::Now
        } else if matches!(out.scene, Scene::GearP | Scene::Greeting) {
            Release::Quick
        } else {
            Release::Calm
        },
    };
}

/// Whether something already holds the top-centre icon slot.
fn top_icon(x: &T) -> bool {
    [
        p::I_CAM,
        p::I_SCHOOL,
        p::I_BUMP,
        p::I_TURN,
        p::I_CURVE,
        p::I_UP,
        p::I_DOWN,
        p::I_LIGHT,
    ]
    .into_iter()
    .any(|icon| x.o.props[icon] > 0.0)
}

/// Why the car slows: the light joins whatever plain driving scene is up, from the first braking frame,
/// and its green outlasts the departure. Standing still, `Scene::TrafficLight` owns it.
fn traffic_light(x: &mut T, out: &Output) {
    let s = &out.signals;
    let speed = out.scene == Scene::Speedup;
    // Without longitudinal control the planner's stop is only a guess and slows nothing. The pedal drops
    // that control too, so green after a real stop needs the engagement only.
    let ours = s.long_active || (s.enabled && s.traffic == 2);
    if !matches!(s.traffic, 1 | 2)
        || !ours
        || !(speed || out.scene == Scene::Go || (!s.standstill && out.scene.layer() == Layer::P3))
        || s.gear != Gear::Drive
        || out.scene == Scene::Hazard
    {
        return;
    }
    if speed {
        // The light takes the arrow's slot. The number keeps its colour for the direction.
        x.on(p::I_UP, 0.0);
        x.on(p::I_DOWN, 0.0);
    } else if !s.atc_braking() {
        // A turn that is only announced does not slow the car. The light does.
        x.on(p::I_TURN, 0.0);
    }
    if !top_icon(x) {
        x.on(p::I_LIGHT, 1.0);
        x.o.light_green = s.traffic == 2;
    }
}

/// Owner rule: section control never smiles. Whatever scene plays during it (a gaze match, a
/// reaction, a tap), the lower lids and the blush stay down; only the cheer after it may smile.
fn no_smile_in_section(x: &mut T, out: &Output) {
    if out.signals.section_active && out.overlays.section_cheer.is_none() {
        for key in [F::LidB, F::LbL, F::LbR, F::Merry] {
            x.set(key, 0.0);
        }
        x.on(p::BLUSH, 0.0);
    }
}

/// What life may add: only calm driving states, never a warning, a big number, sleep or a gaze match.
fn life_cue(x: &mut T, out: &Output) {
    let s = &out.signals;
    let ov = &out.overlays;
    let scene = out.scene;
    let section = s.section_active || ov.section_age.is_some();
    let calm = scene.layer() >= Layer::P3
        && !x.o.urgent
        && !x.o.cut_speed
        && x.o.face[F::Nm as usize] == 0.0
        && x.o.sleep.is_none()
        && x.o.wake_age.is_none()
        && x.o.pass_pose.is_none()
        && x.o.face[F::Wh as usize] == 0.0
        // a live blind spot owns the gaze
        && !(ov.bsd_left || ov.bsd_right)
        && matches!(
            scene,
            Scene::Cruise
                | Scene::Lead
                | Scene::Stop
                | Scene::Hold
                | Scene::Ready
                | Scene::TrafficLight
                | Scene::Bump
                | Scene::Cam
                | Scene::Curve
                | Scene::BlinkOnly
                | Scene::Lane
        );
    let idle =
        calm && matches!(
            scene,
            Scene::Cruise | Scene::Lead | Scene::Stop | Scene::Hold | Scene::TrafficLight
        ) && ov.section_cheer.is_none()
            && ov.acquire == 0.0
            && ov.react.is_none();
    x.o.life = LifeCue {
        scene,
        calm,
        idle,
        section,
        stopped: s.standstill,
        upper_lid_open: x.get(F::LidT) == 0.0,
        focused: ov.focus && x.get(F::Lead) > 0.5,
        slow: x.o.slow,
        started: s.started,
        blink_hold: x.o.sleep.is_some() || x.o.suppress_blink || x.o.acquiring,
        urgent: x.o.urgent,
        seats: if s.dm_gaze_fresh
            && idle
            // never while really slowing or running up to the lead
            && !(s.car_fresh && s.a_ego < -0.4)
            && !crate::director::lead_closing(s)
            && matches!(
                scene,
                Scene::Cruise | Scene::Lead | Scene::Stop | Scene::Hold
            )
            && !s.lane_change
            && !s.left_blinker
            && !s.right_blinker
            && !s.curve_braking()
            && !s.camera_braking()
            && !s.bump_braking()
            && !s.school_braking()
            && !s.slowing_for_target()
            && !s.atc_active
        {
            let seen = |g: crate::signals::SeatGaze| g.face_prob.is_finite() && g.face_prob > 0.8;
            (seen(s.dm_driver_gaze), seen(s.dm_passenger_gaze))
        } else {
            (false, false)
        },
        a_ego: if s.car_fresh && s.a_ego.is_finite() {
            s.a_ego
        } else {
            0.0
        },
        lateral: match s.yaw_rate {
            Some(yaw) if s.car_fresh && !s.standstill && (s.v_ego * yaw).is_finite() => {
                s.v_ego * yaw
            }
            _ => 0.0,
        },
        lead: s.lead && s.lead_d > 0.0,
        lead_v: s.lead_v,
        hour: s.local_hour,
        light: s.light_sensor,
        seed: s.started_time.to_bits(),
        cheer: ov.section_cheer.is_some(),
        jolt: ov.bump_jolt.is_some(),
    };
}

/// Park wake timeline (s): eyes squeeze shut, head shiver starts, eyes open immediately after.
const WAKE_GATHER: f32 = 0.58;
const WAKE_SHAKE: f32 = 0.84;
const WAKE_OPEN: f32 = 1.36;
/// Height of the shut lids below the head centre, so the shake shows no tilt.
const WAKE_LID_LINE: f32 = 38.0;

/// Head yaw (rad) of the Park wake shiver: three quick fading left-right cycles (6 Hz) in 0.50 s,
/// no roll.
pub fn wake_yaw(t: f32) -> f32 {
    const SECS: f32 = 0.50;
    let s = t - WAKE_SHAKE;
    if s <= 0.0 || s >= SECS {
        return 0.0;
    }
    -0.40 * exp(-2.6 * s) * ease((SECS - s) / 0.06) * sin(6.0 * PI * s / SECS)
}

/// A car that stays beside: the look changes every 4–8 s, in an order and at times seeded per entry
/// (`Output::variety`), and the eyes never leave its side. The uneven half eyes and the wary slant take
/// turns, so no change goes unseen, each with a second version of its own.
const BSD_LOOK_SECS: f32 = 6.0;
const BSD_LOOK_JITTER: f32 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BsdLook {
    /// "Hm, what is that?": a wedge on the car's side, a flat slit on the other.
    Doubt,
    /// The same eyes with one quick peek further over.
    DoubtPeek,
    /// Narrowed, slanted lids.
    Wary,
    /// Wide open for a moment, leaning over, then narrowed again.
    WaryPeek,
}

fn bsd_look_at(k: f32, salt: f32) -> BsdLook {
    let second = rnd(k + salt, 5.31, 2.17) < 0.5;
    match (k.rem_euclid(2.0) < 0.5, second) {
        (true, false) => BsdLook::Doubt,
        // the first one is the plain look
        (true, true) if k <= 0.0 => BsdLook::Doubt,
        (true, true) => BsdLook::DoubtPeek,
        (false, false) => BsdLook::Wary,
        (false, true) => BsdLook::WaryPeek,
    }
}

/// `side`: -1 a car on the left, 1 on the right, 0 on both.
fn bsd_look(x: &mut T, t: f32, side: f32) {
    let salt = x.salt;
    let k = jittered_slot(t, BSD_LOOK_SECS, BSD_LOOK_JITTER, salt);
    let (from, to) = slot_bounds(k, BSD_LOOK_SECS, BSD_LOOK_JITTER, salt);
    let (q, len) = (t - from, to - from);
    // a quick look somewhere in the middle of the slot
    let at = len * (0.35 + 0.25 * rnd(k + salt, 3.77, 0.9));
    let peek = ease((q - at) / 0.18) * ease((at + 1.1 - q) / 0.3);
    if side == 0.0 {
        x.set(F::LidT, 0.38);
        x.set(F::LidB, 0.16);
        x.set(F::Tilt, 0.38);
        x.set(F::Gy, -2.0);
        // one car, then the other
        if k > 0.0 {
            let first = if rnd(k + salt, 7.77, 1.3) < 0.5 { -1.0 } else { 1.0 };
            let back = ease((q - at - 1.1) / 0.18) * ease((at + 2.2 - q) / 0.3);
            x.set(F::Gx, 16.0 * first * (peek - back));
        }
        return;
    }
    let look = bsd_look_at(k, salt);
    x.set(F::Gy, -1.0);
    match look {
        BsdLook::Doubt | BsdLook::DoubtPeek => {
            x.set(F::Doubt, side);
            x.set(F::Ew, 72.0);
            // the two uneven eyes slide over side by side: a full turn of the head would crowd them
            x.set(F::Gx, 16.0 * side);
            x.set(F::Sx, 14.0 * side);
            if look == BsdLook::DoubtPeek {
                x.set(F::Sx, (14.0 + 12.0 * peek) * side);
                x.set(F::Gy, -1.0 - 4.0 * peek);
            }
        }
        BsdLook::Wary | BsdLook::WaryPeek => {
            x.set(F::LidT, 0.3);
            x.set(F::Tilt, 0.12);
            x.set(F::Gx, 30.0 * side);
            if look == BsdLook::WaryPeek {
                x.set(F::LidT, 0.3 * (1.0 - peek));
                x.set(F::Tilt, 0.12 * (1.0 - peek));
                x.set(F::Rot, 0.05 * side * peek);
                x.set(F::Sx, 8.0 * side * peek);
            }
        }
    }
}

/// Point camera: a focused stare at the road, then a fed-up glance aside. Lengths and the side vary
/// (seeded per entry) so it never plays as a fixed left-right-left beat.
pub const CAMERA_MOOD_CYCLE: f32 = 7.0;
pub const CAMERA_FOCUS_SECS: f32 = 4.0;

fn camera_mood(x: &mut T, t: f32) {
    x.o.slow_gaze = true;
    let salt = x.salt;
    // the first stare always runs its full length; later cycles stretch about ±15 %
    let k = jittered_slot(t, CAMERA_MOOD_CYCLE, 1.0, salt);
    let (from, to) = slot_bounds(k, CAMERA_MOOD_CYCLE, 1.0, salt);
    let focus = if k <= 0.0 {
        CAMERA_FOCUS_SECS
    } else {
        (to - from) * (0.5 + 0.15 * rnd(k + salt, 3.17, 0.41))
    };
    if t - from.max(0.0) < focus {
        // focused: narrowed, level eyes fixed a little up the road
        x.set(F::LidT, 0.3);
        x.set(F::LidB, 0.14);
        x.set(F::Tilt, 0.06);
        x.set(F::Eh, 74.0);
        x.set(F::Gy, -4.0);
    } else {
        // fed up: heavy flat lids, eyes rolled aside
        let side = if rnd(k + salt, 7.77, 1.3) < 0.5 {
            1.0
        } else {
            -1.0
        };
        x.set(F::LidT, 0.5);
        x.set(F::Tilt, 0.16);
        x.set(F::Eh, 70.0);
        x.set(F::Gx, side * 14.0);
        x.set(F::Gy, -6.0);
    }
}

/// Speed bump: "에휴, 또 턱이네". Not a frown (a `\ /` slant reads as anger, like the blind-spot
/// warning): heavy lids sagging at the outside, both eyes alike (owner: no uneven eyes), a look down
/// at the road, one sigh, and one sideways glance.
fn bump_mood(x: &mut T, t: f32) {
    x.o.slow_gaze = true;
    x.set(F::Tilt, -0.16);
    x.set(F::LidT, 0.46);
    x.set(F::LidB, 0.06);
    x.set(F::Asym, 0.0);
    // the sigh: the eyes sink a little for half a second, then settle back
    let sigh = ease((t - 0.3) / 0.2) * ease((1.15 - t) / 0.35);
    x.set(F::Eh, 78.0 * (1.0 - 0.08 * sigh));
    x.set(F::Gy, 7.0 + 3.0 * sigh);
    // one sideways look, 0.6 s after the sigh starts, for 0.8 s
    let glance = ease((t - 0.9) / 0.25) * ease((1.7 - t) / 0.3);
    x.set(F::Gx, 10.0 * glance);
}

/// Section: a long, plain wait. Ten looks, none of them a smile, take turns on the section's own
/// clock in a seeded order with varied lengths: bored flat half-lids, a hard glance one way, the calm
/// cruising square eyes, a narrowed stare, a hard glance the other way, a slow look up and down, a
/// fed-up droop, and the three of `Bored`. The same look never comes twice in a row.
pub const SECTION_BORED_CYCLE: f32 = 30.0;
const SECTION_LOOK_SECS: f32 = 4.3;
const SECTION_LOOKS: f32 = 10.0;

fn section_bored(x: &mut T, t: f32) {
    x.o.slow = true;
    x.o.slow_gaze = true;
    // bored: flat half-lids
    x.set(F::Ew, 68.0);
    x.set(F::Eh, 70.0);
    x.set(F::LidT, 0.5);
    x.set(F::Tilt, 0.0);
    x.set(F::Gy, 2.0);
    // the section opens on the bored look for its first five seconds
    if t < 5.0 {
        return;
    }
    let salt = x.salt;
    let u = t - 5.0;
    let k = jittered_slot(u, SECTION_LOOK_SECS, 1.3, salt);
    let (from, to) = slot_bounds(k, SECTION_LOOK_SECS, 1.3, salt);
    let from = from.max(0.0);
    let q = u - from;
    let len = (to - from).max(0.1);
    let look = section_look(k, salt);
    // A hard glance: the eyes themselves slide over.
    let glance = |x: &mut T, side: f32| {
        let g = ease(q / 0.6) * ease((len - q) / 0.6);
        x.set(F::Gx, side * 34.0 * g);
        x.set(F::Sx, side * 16.0 * g);
    };
    match look {
        1 => glance(x, -1.0),
        2 => {
            // the ordinary calm cruising square eyes (rig rest shape, cruise lid)
            x.set(F::Ew, 66.0);
            x.set(F::Eh, 78.0);
            x.set(F::Er, 31.0);
            x.set(F::LidT, 0.12);
            x.set(F::Gy, 0.0);
        }
        3 => {
            // a narrowed stare down the road
            x.set(F::Ew, 74.0);
            x.set(F::Eh, 54.0);
            x.set(F::LidT, 0.3);
            x.set(F::Gy, -4.0);
        }
        4 => glance(x, 1.0),
        5 => {
            // a slow look up, then down
            x.set(F::LidT, 0.36);
            x.set(F::Gy, -12.0 * sin(PI * 2.0 * q / len));
            x.set(F::Gx, 6.0 * sin(PI * q / len));
        }
        6 => {
            // fed up: a sigh with the head back
            x.head_back(inhale(q / 0.9), 16.0);
            x.breathe_out(exhale((q - len + 1.6) / 0.9), 16.0);
            x.set(F::Droop, x.get(F::Droop) * (1.0 - ease((q - len + 0.5) / 0.5)));
        }
        7..=9 => {
            let side = if rnd(k + salt, 7.77, 1.3) < 0.5 { -1.0 } else { 1.0 };
            let look = [Bored::Sour, Bored::Nod, Bored::Blank][look as usize - 7];
            look.pose(&mut x.o.face, q, len, side);
        }
        _ => {}
    }
}

/// Section clock at which the fed-up look first comes with `Output::variety` 0 (demos).
pub fn section_fed_up_age() -> f32 {
    let k = (0..20).map(|k| k as f32).find(|&k| section_look(k, 0.0) == 6);
    5.0 + slot_bounds(k.unwrap_or(0.0), SECTION_LOOK_SECS, 1.3, 0.0).0
}

/// Look of section slot `k`: every run of ten slots shows all ten looks once, in a seeded order
/// (a stride through them, sharing no factor with ten), and no look follows itself, not even across runs.
fn section_look(k: f32, salt: f32) -> i32 {
    let order = |c: f32| {
        let stride = [1.0, 3.0, 7.0, 9.0][(rnd(c + salt, 2.71, 0.33) * 4.0) as usize % 4];
        let offset = (rnd(c + salt, 9.13, 1.7) * SECTION_LOOKS).floor();
        (stride, offset)
    };
    let at = |k: f32| {
        let c = (k / SECTION_LOOKS).floor();
        let i = k - SECTION_LOOKS * c;
        let (stride, offset) = order(c);
        (i, (i * stride + offset).rem_euclid(SECTION_LOOKS))
    };
    let (i, look) = at(k);
    // When a run would open on the look the run before ended with, its first two slots trade
    // places: still all ten looks once, and never the same look twice in a row.
    let run = k - i;
    let look = if at(run).1 == at(run - 1.0).1 {
        match i as i32 {
            0 => at(run + 1.0).1,
            1 => at(run).1,
            _ => look,
        }
    } else {
        look
    };
    look as i32
}

/// Slot holding `t` when slot boundaries sit at `k·len` moved by up to ±`jitter` (seeded by `salt`;
/// the first boundary stays at 0). O(1): only the neighbouring boundaries are looked at.
fn jittered_slot(t: f32, len: f32, jitter: f32, salt: f32) -> f32 {
    let k = (t / len).floor();
    let (from, to) = slot_bounds(k, len, jitter, salt);
    if t < from {
        k - 1.0
    } else if t >= to {
        k + 1.0
    } else {
        k
    }
}

fn slot_bounds(k: f32, len: f32, jitter: f32, salt: f32) -> (f32, f32) {
    // under half a slot, so boundaries never cross
    let j = jitter.min(len * 0.45);
    let edge = |k: f32| {
        if k <= 0.0 {
            k * len
        } else {
            k * len + (2.0 * rnd(k + salt, 17.13, 5.71) - 1.0) * j
        }
    };
    (edge(k), edge(k + 1.0))
}

/// One cheer when a section ends: a pop, a smile and two little hops.
fn section_cheer(x: &mut T, q: f32) {
    x.o.suppress_blink = true;
    if q < 0.25 {
        x.pop(q / 0.25, 0.85);
    } else {
        x.set(F::LidB, 0.85);
        x.set(F::Ew, 72.0);
        x.on(p::BLUSH, 1.0);
        x.set(F::Rot, sin((q - 0.25) * 14.0) * 0.06);
    }
    if (0.3..0.7).contains(&q) || (0.85..1.2).contains(&q) {
        x.set(F::Hop, 0.7);
    }
    if (0.2..1.3).contains(&q) {
        x.on(p::SPARK, 1.0);
    }
}

/// Length of the refusal head shake (s).
pub const REFUSE_SHAKE: f32 = 0.9;

/// Owner mockup `hold_refuse`: the shake runs 1.9..2.9 s of its 5 s loop, 1.5 s after the refusal
/// look starts, at 14 rad/s.
pub const HOLD_SHAKE_START: f32 = 0.4;
pub const HOLD_SHAKE_SECS: f32 = 1.0;

/// Head yaw (rad) of the auto-hold refusal 도리도리, timed as the owner mockup's (`sin(14 s)`), turning
/// the head rather than the gaze so the springs cannot smear it away.
pub fn hold_refuse_yaw(q: f32) -> f32 {
    let s = q - HOLD_SHAKE_START;
    if !(0.0..HOLD_SHAKE_SECS).contains(&s) {
        return 0.0;
    }
    0.22 * ease(s / 0.06) * ease((HOLD_SHAKE_SECS - s) / 0.1) * sin(14.0 * s)
}

/// Head yaw (rad) of the refusal 도리도리: three left-right cycles that fade out over `REFUSE_SHAKE`.
pub fn refuse_yaw(q: f32) -> f32 {
    if !(0.0..REFUSE_SHAKE).contains(&q) {
        return 0.0;
    }
    let fade = ease(q / 0.08) * (1.0 - 0.55 * q / REFUSE_SHAKE) * ease((REFUSE_SHAKE - q) / 0.12);
    0.34 * fade * sin(6.0 * PI * q / REFUSE_SHAKE)
}

fn cruise_glance(t: f32, rest_scale: f32, salt: f32) -> (f32, f32) {
    // long rests at the front, then one glance to a random side, sometimes a glance back. O(1): each
    // slot holds one glance at a seeded offset, so rests run about 3–13 s and never repeat in order.
    let slot = 8.5 * rest_scale + 3.0;
    let k = (t / slot).floor();
    let q = t - k * slot;
    let r = |n: f32| rnd(k + salt + n, 91.731, 12.17);
    let rest = (2.5 + 5.5 * r(0.0)) * rest_scale;
    let side = if r(50.0) < 0.5 { -1.0 } else { 1.0 };
    let amp = 14.0 + 8.0 * r(70.0);
    let two = r(90.0) < 0.4;
    // a fresh scene first settles on the road ahead
    let rest = if k == 0.0 {
        rest.max(5.0 * rest_scale)
    } else {
        rest
    };
    if q >= rest && q < rest + 1.5 {
        (side * amp, -1.0)
    } else if two && q >= rest + 1.5 && q < rest + 2.8 {
        (-side * amp * 0.8, -2.0)
    } else {
        (0.0, 0.0)
    }
}

fn cruise(x: &mut T, t: f32) {
    x.o.slow = true;
    let (gx, gy) = cruise_glance(t, 1.0, x.salt);
    x.set(F::Gx, gx);
    x.set(F::Gy, gy);
    x.o.scan_gaze = true;
    cruise_eyes(x, t, false);
}

fn cruise_eyes(x: &mut T, t: f32, focused: bool) {
    // idle eye styles change every 4–9 s (slots of 6.5 s ± 2.5 s), never twice the same in a row:
    // style = (2k + d + offset) mod 4 with d ∈ {0, 1} steps 1..3 between neighbours. O(1).
    let salt = x.salt;
    let k = jittered_slot(t, 6.5, 2.5, salt);
    let d = (rnd(k + salt + 100.0, 12.9898, 78.233) * 2.0).floor();
    let style = if k <= 0.0 {
        0
    } else {
        (2.0 * k + d + (salt * 4.0).floor()).rem_euclid(4.0) as i32
    };
    match style {
        1 => {
            x.set(F::Ew, 60.0);
            x.set(F::Eh, 94.0);
            x.set(F::Er, 27.0);
        }
        2 => {
            if !focused {
                x.set(F::LidT, 0.22);
            }
            x.set(F::LidB, 0.10);
        }
        3 => {
            x.set(F::Ew, 78.0);
            x.set(F::Eh, 64.0);
            x.set(F::Er, 24.0);
        }
        _ => {}
    }
}

/// Vision scales all three timeouts together (monitoring/dm2.rs). Packet percentages
/// truncate, so 61 and 38 each straddle an alert edge. Only the event selects the stage.
fn dm_gauge(x: &mut T, out: &Output, pal: &Palette) {
    let s = &out.signals;
    if !s.started || !s.dm_vision {
        return;
    }
    const FIRST: f32 = (100.0_f32 * 8.0 / 13.0).trunc();
    const SECOND: f32 = (100.0_f32 * 5.0 / 13.0).trunc();
    let warning = s.dm_level > 0;
    let valid = (0.0..=100.0).contains(&s.awareness);
    let filled = if warning {
        6.0
    } else if valid {
        6.0 * ((100.0 - s.awareness) / (100.0 - FIRST)).min(1.0)
    } else {
        0.0
    };
    // Continue displaying the remaining fill after the gaze scene has ended.
    if warning
        || matches!(out.scene, Scene::DmLook | Scene::Phone | Scene::Distracted)
        || (s.enabled && filled > 0.0)
    {
        x.on(p::DMG, 1.0);
        x.o.dm_n = filled;
        x.o.dm_m = if warning { 1.0 } else { 0.0 };
        if s.dm_level == 1 {
            x.o.dm_orange = Some(if valid {
                6.0 * clamp((FIRST - s.awareness) / (FIRST - SECOND), 0.0, 1.0)
            } else {
                0.0
            });
        }
        x.o.dm_col = if s.dm_level >= 2 { pal.bad } else { pal.amber };
    }
}

/// Shared tail of mockup `targets()`: eGPU badge, blinker arrows, steering lean, Wi-Fi and the corner speed.
fn finish(x: &mut T, out: &Output, pal: &Palette, target: i32) {
    let s = &out.signals;
    let ov = &out.overlays;
    let scene = out.scene;
    x.o.urgent = scene.layer() <= Layer::P1;
    if ov.badge != Badge::Hidden {
        x.on(p::GPU, 1.0);
    }
    x.o.gpu_progress = f32::from(s.egpu_progress.unwrap_or(0).min(100)) / 100.0;
    x.o.allow_arrow_exit = scene.layer() == Layer::P3 && !s.left_blinker && !s.right_blinker;
    if ov.blinker != 0 {
        x.on(p::CHEV, 1.0);
        x.o.chev_side = ov.blinker;
    }
    if ov.bsd_left || ov.bsd_right {
        x.on(p::BSD, 1.0);
        x.o.bsd = (ov.bsd_left || x.o.bsd.0, ov.bsd_right || x.o.bsd.1);
    }
    let calm = matches!(scene, Scene::Lead | Scene::Cruise);
    // The section moods keep their own gaze even with a far lead in focus.
    let section_mood =
        scene == Scene::Cruise && (out.signals.section_active || ov.section_cheer.is_some());
    if calm && ov.focus && !section_mood {
        x.lead_look(out.t);
        // Keep the upward gaze and shorter scans, but let ordinary cruise
        // vary the eye shape. Close lead and acquisition keep their own pose.
        if scene == Scene::Cruise && ov.acquire == 0.0 {
            cruise_eyes(x, out.t, true);
        }
        if ov.acquire > 0.0 {
            x.o.acquiring = true;
            x.set(F::LidT, x.get(F::LidT).max(0.78 * ov.acquire));
        }
    }
    let yoke = x.get(F::Wh) > 0.0;
    let ordinary = calm
        || matches!(
            scene,
            Scene::Ready
                | Scene::Stop
                | Scene::Go
                | Scene::BlinkOnly
                | Scene::BlinkTurn
                | Scene::Lane
                | Scene::Atc
                | Scene::Curve
                | Scene::TunnelEntry
                | Scene::TunnelExit
        );
    x.o.body_active = s.started && (ordinary || yoke);
    if x.o.body_active && s.car_fresh {
        let lateral = if s.standstill {
            0.0
        } else {
            s.v_ego * s.yaw_rate.unwrap_or(0.0)
        };
        x.set(F::BodyX, lateral.clamp(-2.5, 2.5));
        if ordinary {
            let landing = if !s.standstill && s.a_ego < -0.15 {
                (1.0 - s.v_ego / 2.0).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let launch = if scene == Scene::Go && !ov.from_rest {
                sin(PI * (out.t / 1.5).clamp(0.0, 1.0))
            } else {
                0.0
            };
            let decel = if s.standstill { 0.0 } else { -s.a_ego };
            x.set(
                F::BodyY,
                (decel + 0.35 * landing + 0.45 * ov.settle - 1.25 * launch).clamp(-1.6, 2.5),
            );
        }
    }
    // A live blind spot owns horizontal gaze over steering lean and ordinary
    // glances. Keep the scene itself (including DM and warning priority) intact.
    if (scene == Scene::Bsd
        || ((calm || matches!(scene, Scene::BlinkOnly | Scene::BlinkTurn)) && s.enabled))
        && (ov.bsd_left || ov.bsd_right)
    {
        let side = i8::from(ov.bsd_right) - i8::from(ov.bsd_left);
        // the scene of its own aims every look itself (`bsd_look`)
        if scene != Scene::Bsd {
            x.set(F::Gx, 30.0 * f32::from(side));
        }
    } else if s.started
        && !matches!(
            scene,
            Scene::Lane
                | Scene::Sleep
                | Scene::Boot
                | Scene::PassLook
                | Scene::TunnelEntry
                | Scene::TunnelExit
                | Scene::ParkProximity
                | Scene::ParkClear
                | Scene::Greeting
                | Scene::TapReact
                | Scene::Pet
                | Scene::Tickle
                | Scene::GazeMatch
                | Scene::DriveBreak
        )
        && !yoke
        && !ov.focus
        && x.o.sleep.is_none()
    {
        let lean = clamp(s.steering_deg / 180.0, -1.0, 1.0);
        x.set(
            F::Gx,
            x.get(F::Gx)
                - lean
                    * if s.left_blinker != s.right_blinker {
                        26.0
                    } else {
                        30.0
                    },
        );
    }
    // per-axis reaction on top of a calm scene (not over warnings): lateral on = one quick blink and a
    // small pop as the eyes turn mint, lateral off = a brief droop, longitudinal on = a small hop as the
    // set speed appears, longitudinal off = a short sink
    if let Some(age) = ov.wake_age {
        x.o.wake_age = Some(age);
        x.on(p::EXCL, ease(age / 0.2) * (1.0 - ease((age - 0.32) / 0.28)));
    }
    if let Some((r, age)) = ov.react {
        if scene.layer() >= Layer::P2 {
            let q = clamp(age / REACT_SECS, 0.0, 1.0);
            let bump = sin(PI * q);
            match r {
                React::LatOn => {
                    if age < 0.3 && !x.o.resting && x.o.wake_age.is_none() {
                        let lid = x.get(F::LidT).max(0.92 * sin(PI * age / 0.3));
                        x.set(F::LidT, lid);
                    }
                    x.pop(q, 0.08);
                }
                React::LatOff => {
                    let lid = x.get(F::LidT).max(0.34 * bump);
                    let gy = x.get(F::Gy) + 6.0 * bump;
                    x.set(F::LidT, lid);
                    x.set(F::Gy, gy);
                }
                React::LongOn => x.set(F::Hop, if age < 0.45 { 0.4 } else { 0.0 }),
                React::LongOff => {
                    let gy = x.get(F::Gy) + 8.0 * bump;
                    x.set(F::Gy, gy);
                }
            }
        }
    }
    if let Some(age) = ov.bump_jolt.filter(|_| !x.o.urgent) {
        x.o.jolt = JoltPose::at(age);
        // The slow-down scene's own hop would blur the two bounces.
        x.set(F::Hop, 0.0);
    }
    x.o.steer = s.steering_deg;
    x.o.wifi = ov.wifi;
    if ov.wifi != Wifi::Hidden {
        x.on(p::WIFI, 1.0);
    }
    if x.o.props[p::TXT] > 0.0 {
        x.o.caption_motion = Some(if scene == Scene::DriveBreak {
            CaptionMotion::DriveTime {
                age: out.t,
                left: ov.drive_break.duration() as f32 - out.t,
            }
        } else {
            CaptionMotion::Notice(scene)
        });
    }
    match ov.corner {
        Corner::None => {}
        Corner::Dash => {
            x.on(p::SPD, 1.0);
            x.o.spd_dash = true;
            x.on(p::DASH, 1.0);
        }
        Corner::Speed { slowing } => {
            x.on(p::SPD, 1.0);
            let set = ov
                .set_kph
                .unwrap_or_else(|| s.v_cruise.round() as i32)
                .clamp(0, 999);
            if slowing && target > 0 {
                x.o.corner_target = Some(target);
                x.o.corner_curve = s.source == crate::signals::Source::Vturn;
                x.o.corner_set = (target + 1..250).contains(&set).then_some(set);
            } else {
                x.o.corner_set = Some(set);
            }
            if let Some(slot) = x.o.colors.get_mut(SPD) {
                *slot = if slowing { pal.down } else { pal.mint };
            }
        }
    }
    if x.o.spd_dash {
        if let Some(slot) = x.o.colors.get_mut(SPD) {
            *slot = pal.dim;
        }
    }
    if scene == Scene::GasOverride && !x.o.spd_dash {
        if let Some(slot) = x.o.colors.get_mut(SPD) {
            *slot = if wrap(out.t, 1.2) < 0.6 {
                pal.dim
            } else {
                pal.mint
            };
        }
    }
    traffic_light(x, out);
    // Both Cam and the rolling Speedup scene own the same camera icon.
    // Keep the sign tied to the visible icon, never to a background target.
    if x.o.props[p::I_CAM] > 0. && s.camera_braking() {
        x.o.limit = s.camera_limit;
        if (10..=200).contains(&s.camera_limit) {
            x.on(p::LIMIT, 1.);
        }
    } else if x.o.props[p::I_SCHOOL] > 0. && s.school_braking() {
        // carrot-man serv/tick.rs sets the school limit independently of HDA distance.
        x.o.limit = 30;
        x.on(p::LIMIT, 1.);
    } else if s.section_active
        && !ov.toll_icon
        && !x.o.urgent
        && (scene.layer() >= Layer::P3 || scene == Scene::Speedup)
        && s.gear != Gear::Reverse
        && scene != Scene::Hazard
        && !top_icon(x)
    {
        // Between its cameras a section holds a speed without a camera scene of its own.
        x.on(p::I_CAM, 1.);
        x.o.limit = if s.camera_limit > 0 {
            s.camera_limit
        } else {
            s.navi_posted
        };
        if (10..=200).contains(&x.o.limit) {
            x.on(p::LIMIT, 1.);
        }
    }
    x.o.arrival_mood = ov.arrival_mood;
    if ov.toll_icon && !x.o.urgent && !top_icon(x) {
        x.on(p::I_TOLL, 1.0);
    }
    if s.camera_braking() || s.bump_braking() || s.school_braking() {
        x.o.val = target;
        // A number rolled in over the sign (the countdown or a turned set speed) keeps its value.
        if x.o.face[F::Nm as usize] > 0. {
            x.o.val = ov.rolling_speed.unwrap_or(x.o.val);
        }
        x.o.colors[SPD] = pal.down;
    }
    if s.gear == Gear::Reverse
        && !matches!(scene, Scene::GearR | Scene::GearP | Scene::GearD)
        && matches!(x.o.gear, 0 | b'P' | b'D')
    {
        x.o.gear = b'R';
    }
    let speed_kph = s.display_speed_kph();
    let wind_scene_ok = scene.layer() > Layer::P1
        && x.o.sleep.is_none()
        && !matches!(
            scene,
            Scene::Sleep
                | Scene::Boot
                | Scene::Update
                | Scene::Calib
                | Scene::Recalib
                | Scene::RebootReq
                | Scene::Stop
                | Scene::Hold
                | Scene::GearP
                | Scene::GearR
                | Scene::ParkProximity
                | Scene::ParkClear
                | Scene::ParkWake
                | Scene::TouchWake
        );
    let lateral = match s.yaw_rate {
        Some(yaw) if s.car_fresh && !s.standstill && (s.v_ego * yaw).is_finite() => s.v_ego * yaw,
        _ => 0.0,
    };
    x.o.wind = crate::wind::WindInput {
        allowed: s.started
            && s.car_fresh
            && !s.standstill
            && s.gear != Gear::Reverse
            && s.gear != Gear::Park
            && wind_scene_ok
            && speed_kph.is_some(),
        speed_kph: speed_kph.unwrap_or(0.0),
        accel_mps2: if s.car_fresh && s.a_ego.is_finite() {
            s.a_ego
        } else {
            0.0
        },
        lateral_mps2: lateral,
        hard_active: x.o.props[p::WIND] > 0.0,
    };
    let tunnel_scene_ok = scene.layer() > Layer::P1
        && x.o.sleep.is_none()
        && !matches!(
            scene,
            Scene::Sleep
                | Scene::Boot
                | Scene::Update
                | Scene::Calib
                | Scene::Recalib
                | Scene::RebootReq
                | Scene::GearP
                | Scene::GearR
                | Scene::ParkProximity
                | Scene::ParkClear
                | Scene::ParkWake
                | Scene::TouchWake
        );
    x.o.tunnel = crate::tunnel::TunnelInput {
        allowed: s.started
            && s.gear != Gear::Reverse
            && s.gear != Gear::Park
            && tunnel_scene_ok,
        in_tunnel: ov.in_tunnel,
        speed_kph: if s.standstill {
            0.0
        } else {
            speed_kph.unwrap_or(0.0)
        },
        lateral_mps2: lateral,
    };
}

fn smootherstep(x: f32) -> f32 {
    let t = clamp(x, 0.0, 1.0);
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

fn pulse_window(p: f32, a: f32, d: f32) -> f32 {
    if p > a && p < a + d {
        sin(PI * (p - a) / d)
    } else {
        0.0
    }
}

fn arrival_io(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    if x < 0.5 {
        4.0 * x * x * x
    } else {
        1.0 - (-2.0 * x + 2.0).powi(3) / 2.0
    }
}

fn arrival_back(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    1.0 + 2.6 * (x - 1.0).powi(3) + 1.6 * (x - 1.0).powi(2)
}

fn arrival_smile(t: f32) -> f32 {
    if t <= 2.86 {
        0.0
    } else if t <= 3.06 {
        lerp(0.0, 1.0, arrival_back((t - 2.86) / 0.20))
    } else if t <= 3.90 {
        1.0
    } else if t <= 4.14 {
        lerp(1.0, 0.0, arrival_io((t - 3.90) / 0.24))
    } else {
        0.0
    }
}

pub fn format_drive_break_caption(caption: &mut Caption, mins: u16) {
    let hours = mins / 60;
    let rem = mins % 60;
    if hours == 0 {
        let _ = write!(caption, "{mins}분 주행 중");
    } else if rem == 0 {
        let _ = write!(caption, "{hours}시간 주행 중");
    } else {
        let _ = write!(caption, "{hours}시간 {rem}분 주행 중");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        director::Overlays,
        signals::{Gear, Signals},
    };

    #[test]
    fn egpu_failure_lowers_lids_while_fault_spins() {
        let pose = |scene, t| {
            targets(
                &Output {
                    scene,
                    t,
                    overlays: Overlays::default(),
                    speed_dir: 1,
                    pass: None,
                    signals: Signals::NEUTRAL,
                    variety: 0,
                },
                &DAY,
            )
        };
        for (t, lid, tilt, sweat) in [
            (0.0, 0.28, -0.24, 1.0),
            (2.59, 0.28, -0.24, 1.0),
            (2.6, 0.22, -0.15, 0.0),
            (3.29, 0.22, -0.15, 0.0),
        ] {
            let tg = pose(Scene::EgpuFail, t);
            for (field, value) in [
                (F::LidT, lid),
                (F::Tilt, tilt),
                (F::Gx, -14.0),
                (F::Gy, -8.0),
                (F::Eh, 76.0),
                (F::Swirl, 0.0),
            ] {
                assert_eq!(tg.face[field as usize], value, "{field:?} at {t}");
            }
            assert_eq!(tg.props[p::SWEAT], sweat);
            assert_eq!(pose(Scene::Fault, t).face[F::Swirl as usize], 1.0);
        }
    }

    /// Audit R2 Minor 2: every run of ten section slots shows all ten looks once, and no look
    /// follows itself, across run boundaries too.
    #[test]
    fn section_runs_hold_all_ten_looks_and_never_repeat() {
        for seed in 0..40 {
            let salt = seed as f32 * 0.618_034 * 13.0;
            let looks: Vec<i32> = (0..700).map(|k| section_look(k as f32, salt)).collect();
            for run in looks.chunks(10) {
                let mut seen = [false; 10];
                for &l in run {
                    seen[l as usize] = true;
                }
                assert!(seen.iter().all(|s| *s), "salt {salt}: {run:?}");
            }
            assert!(looks.windows(2).all(|w| w[0] != w[1]), "salt {salt}");
        }
    }

    /// A car that stays: the eyes change every 4–8 s, differently from one entry to the next but the
    /// same for the same seed, and always look its way.
    #[test]
    fn a_car_that_stays_changes_the_look_every_four_to_eight_seconds() {
        let pose = |t: f32, side: f32, variety: u32| {
            let out = Output {
                scene: Scene::Bsd,
                t,
                overlays: Overlays {
                    bsd_left: side < 0.0,
                    bsd_right: side > 0.0,
                    ..Overlays::default()
                },
                speed_dir: 1,
                pass: None,
                signals: Signals { started: true, enabled: true, ..Signals::NEUTRAL },
                variety,
            };
            targets(&out, &DAY).face
        };
        let changes = |side: f32, seed: u32| -> Vec<f32> {
            let mut at = vec![];
            let mut last = side;
            for i in 0..6000 {
                let t = i as f32 * 0.02;
                let face = pose(t, side, seed);
                assert!(face[F::Gx as usize] * side >= 16.0, "{seed} {t}");
                if face[F::Doubt as usize] != last {
                    last = face[F::Doubt as usize];
                    at.push(t);
                }
            }
            at
        };
        let mut lengths = (f32::MAX, 0.0_f32);
        for seed in 1..40 {
            let side = if seed % 2 == 0 { -1.0 } else { 1.0 };
            let at = changes(side, seed * 977);
            assert_eq!(at, changes(side, seed * 977));
            assert_ne!(at, changes(side, seed * 977 + 1));
            for pair in at.windows(2) {
                lengths = (lengths.0.min(pair[1] - pair[0]), lengths.1.max(pair[1] - pair[0]));
            }
        }
        assert!(lengths.0 > 3.95 && lengths.1 < 8.05, "{lengths:?}");
        assert!(lengths.0 < 5.0 && lengths.1 > 7.0, "it does vary: {lengths:?}");
        let mut seen = std::collections::HashSet::new();
        for seed in 0..40 {
            assert_eq!(bsd_look_at(0.0, seed as f32 * 0.618_034), BsdLook::Doubt);
            seen.extend((0..20).map(|k| bsd_look_at(k as f32, seed as f32 * 0.618_034) as u8));
        }
        assert_eq!(seen.len(), 4);
    }

    /// Audit R2 Major 4: a gaze match during section control answers without a smile or blush.
    #[test]
    fn a_gaze_match_in_a_section_never_smiles() {
        let signals = Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            enabled: true,
            gear: Gear::Drive,
            v_ego: 20.0,
            section_active: true,
            ..Signals::NEUTRAL
        };
        for variant in SeatGazeVariant::ALL {
            for react in [
                GazeReactKind::Driver(variant),
                GazeReactKind::Passenger(variant),
            ] {
                for i in 0..40 {
                    let out = Output {
                        scene: Scene::GazeMatch,
                        t: i as f32 * 0.05,
                        overlays: Overlays {
                            gaze_react: react,
                            ..Overlays::default()
                        },
                        speed_dir: 1,
                        pass: None,
                        signals,
                        variety: 0,
                    };
                    let tg = targets(&out, &DAY);
                    for key in [F::LidB, F::LbL, F::LbR, F::Merry] {
                        assert_eq!(tg.face[key as usize], 0.0, "{react:?} {key:?}");
                    }
                    assert_eq!(tg.props[p::BLUSH], 0.0, "{react:?}");
                }
            }
        }
        // outside a section the smile is still there
        let out = Output {
            scene: Scene::GazeMatch,
            t: 1.0,
            overlays: Overlays::default(),
            speed_dir: 1,
            pass: None,
            signals: Signals {
                section_active: false,
                ..signals
            },
            variety: 0,
        };
        assert!(targets(&out, &DAY).face[F::Merry as usize] > 0.8);
    }
}
