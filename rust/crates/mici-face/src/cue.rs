//! Entrance, change and exit clocks of the HUD graphics around the eyes. A cue remembers what is on
//! screen, so a graphic that leaves keeps its own direction and number while it shrinks away.
use super::{
    director::Badge,
    math::{clamp, ease, lerp},
    scene::Scene,
    targets::{p, CaptionMotion, Targets},
};

/// Age of a graphic that was already there on the first frame. Every idle period in `paint::hud`
/// divides it, so a settled graphic is also at rest.
const SETTLED: f32 = 168.0;
/// The top icon pops in upright, rests, then squashes horizontally and tucks into its centre.
pub const ICON_IN: f32 = 0.24;
pub const ICON_SQUASH: f32 = 0.06;
pub const ICON_EXIT: f32 = 0.16;
/// The limit sign turns into place, rests, and is drawn into its own centre.
pub const SIGN_IN: f32 = 0.28;
pub const SIGN_EXIT: f32 = 0.22;
pub const CORNER_EXIT: f32 = 0.22;
/// A graphic back within this time was never really gone: one missed message must not blink it.
const DROPOUT: f32 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cue<K> {
    pub key: Option<K>,
    /// What `key` replaced without a gap.
    pub previous: Option<K>,
    /// Seconds since `key` appeared, or since it started to leave.
    pub age: f32,
    pub leaving: bool,
    /// How long it had been shown when it started to leave.
    shown: f32,
}

impl<K: Copy + PartialEq> Cue<K> {
    const fn new() -> Self {
        Self {
            key: None,
            previous: None,
            age: 0.0,
            leaving: false,
            shown: 0.0,
        }
    }

    fn step(&mut self, want: Option<K>, dt: f32, settled: bool, exit: f32) {
        if want.is_some() {
            if self.key == want && !self.leaving {
                self.age += dt;
                return;
            }
            if self.key == want && self.age < DROPOUT {
                self.leaving = false;
                self.age = self.shown + dt;
                self.shown = 0.0;
                return;
            }
            *self = Self {
                key: want,
                previous: self.key.filter(|_| !self.leaving),
                age: if settled { SETTLED } else { 0.0 },
                leaving: false,
                shown: 0.0,
            };
        } else if self.leaving {
            self.age += dt;
        } else if self.key.is_some() {
            self.leaving = true;
            self.shown = self.age;
            self.age = 0.0;
        }
        if self.leaving && (settled || self.age >= exit) {
            *self = Self::new();
        }
    }

    /// Clock of the idle motion, which keeps running while the graphic leaves.
    pub fn idle(&self) -> f32 {
        self.shown + self.age
    }

    /// (scale, opacity): a springy pop in, then a soft shrink and fade out over `exit`.
    pub fn pose(&self, exit: f32) -> (f32, f32) {
        if self.leaving {
            let q = ease(self.age / exit);
            (lerp(1.0, 0.78, q), 1.0 - q)
        } else {
            (pop(self.age, 0.7, 1.08, 0.28), ease(self.age / 0.12))
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SignPose {
    pub scale: f32,
    pub opacity: f32,
    /// Radians, clockwise.
    pub turn: f32,
}

impl SignPose {
    fn entering(age: f32, changed: bool) -> Self {
        let left = 1.0 - ease(age / SIGN_IN);
        if changed {
            // Only the number is new: a nudge, not a second entrance.
            return Self {
                scale: pop(age, 1.0, 1.08, SIGN_IN),
                opacity: 1.0,
                turn: -0.07 * left,
            };
        }
        Self {
            scale: pop(age, 0.0, 1.12, SIGN_IN),
            opacity: ease(age / 0.12),
            turn: -0.2 * left,
        }
    }
}

impl Cue<i32> {
    pub fn sign(&self) -> SignPose {
        let changed = self.previous.is_some();
        if !self.leaving {
            return SignPose::entering(self.age, changed);
        }
        // Leaves from wherever the entrance had got to.
        let from = SignPose::entering(self.shown, changed);
        let q = clamp(self.age / SIGN_EXIT, 0.0, 1.0);
        let pull = ((q - 0.25) / 0.75).max(0.0);
        SignPose {
            scale: from.scale * lerp(1.0, 1.06, ease(q / 0.25)) * (1.0 - pull * pull),
            opacity: from.opacity * (1.0 - ease((q - 0.4) / 0.6)),
            turn: from.turn + 0.22 * q * q,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IconPose {
    pub sx: f32,
    pub sy: f32,
    pub opacity: f32,
    /// Offset in pixels: a speed arrow comes in along its own direction.
    pub dy: f32,
}

impl Cue<Icon> {
    pub fn icon(&self) -> IconPose {
        let from = match self.key {
            Some(Icon::Up) => 10.0,
            Some(Icon::Down) => -10.0,
            _ => 0.0,
        };
        let entering = |age: f32| {
            let s = pop(age, 0.0, 1.12, ICON_IN);
            IconPose {
                sx: s,
                sy: s,
                opacity: ease(age / 0.1),
                dy: from * (1.0 - ease(age / ICON_IN)),
            }
        };
        if !self.leaving {
            return entering(self.age);
        }
        let shown = entering(self.shown);
        let seg_a = clamp(self.age / ICON_SQUASH, 0.0, 1.0);
        let a = 1.0 - (1.0 - seg_a).powi(3);
        let u = clamp(
            (self.age - ICON_SQUASH) / (ICON_EXIT - ICON_SQUASH),
            0.0,
            1.0,
        );
        let w = ease(u * 1.8);
        // Go through f64 `pow` (already imported by openpilot-ui) to avoid adding `powf` to dynsyms.
        let s = 1.0 - f64::from(u).powf(2.4) as f32;
        IconPose {
            sx: shown.sx * lerp(lerp(1.0, 1.2, a), 0.78, w) * s,
            sy: shown.sy * lerp(lerp(1.0, 0.82, a), 1.22, w) * s,
            opacity: shown.opacity,
            dy: shown.dy,
        }
    }
}

/// `from` → `over` → 1 within `secs`.
pub fn pop(age: f32, from: f32, over: f32, secs: f32) -> f32 {
    let q = age / secs;
    if q < 0.55 {
        let left = 1.0 - (q / 0.55).max(0.0);
        lerp(from, over, 1.0 - left * left)
    } else {
        lerp(over, 1.0, ease((q - 0.55) / 0.45))
    }
}

/// The icon in the top-centre slot, with the direction it was shown in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    Up,
    Down,
    Camera,
    Bump,
    School,
    Toll,
    Curve { left: bool },
    Turn { left: bool },
}

impl Icon {
    fn wanted(tg: &Targets) -> Option<Self> {
        let left = tg.cdir < 0.0;
        [
            (p::I_CAM, Self::Camera),
            (p::I_SCHOOL, Self::School),
            (p::I_BUMP, Self::Bump),
            (p::I_TURN, Self::Turn { left }),
            (p::I_CURVE, Self::Curve { left }),
            (p::I_UP, Self::Up),
            (p::I_DOWN, Self::Down),
            (p::I_TOLL, Self::Toll),
        ]
        .into_iter()
        .find_map(|(prop, icon)| (tg.props[prop] > 0.0).then_some(icon))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cues {
    pub icon: Cue<Icon>,
    /// Speed on the limit sign.
    pub sign: Cue<i32>,
    /// Scene that put up a warning or notice caption.
    pub notice: Cue<Scene>,
    pub hdp: Option<(u8, f32)>,
    pub(crate) drop: crate::paint::gpu::Droplet,
    pub badge: Cue<Badge>,
    /// A press replays just the active icon, independently of the automatic startup cue.
    pub(crate) badge_replay: bool,
    /// Radius and brightness of the dot the replay grows from.
    pub(crate) badge_from: (f32, f32),
    pub gpu_progress: f32,
    /// Wi-Fi: linked or searching.
    pub wifi: Cue<bool>,
}

impl Default for Cues {
    fn default() -> Self {
        Self::new()
    }
}

impl Cues {
    pub const fn new() -> Self {
        Self {
            icon: Cue::new(),
            sign: Cue::new(),
            notice: Cue::new(),
            hdp: None,
            drop: crate::paint::gpu::Droplet::CLOSED,
            badge: Cue::new(),
            badge_replay: false,
            badge_from: (0.0, 0.0),
            gpu_progress: 0.0,
            wifi: Cue::new(),
        }
    }

    pub fn step(&mut self, tg: &Targets, dt: f32, settled: bool) {
        // A warning owns the screen at once: nothing lingers under it.
        let exit = |secs: f32| if tg.urgent { 0.0 } else { secs };
        self.icon
            .step(Icon::wanted(tg), dt, settled, exit(ICON_EXIT));
        let sign = (tg.props[p::LIMIT] > 0.0).then_some(tg.limit.max(0));
        self.sign.step(sign, dt, settled, exit(SIGN_EXIT));
        let notice = match tg.caption_motion {
            Some(CaptionMotion::Notice(scene)) => Some(scene),
            _ => None,
        };
        self.notice.step(notice, dt, settled, 0.0);
        self.hdp = tg.hdp;
        let badge = (tg.props[p::GPU] > 0.0).then_some(tg.badge);
        // Smooth sparse progress reports without predicting beyond the last sample.
        // Retain the current arc while the disconnected badge shrinks away.
        if badge == Some(Badge::Loading) {
            self.gpu_progress = if self.badge.key == badge && !self.badge.leaving && !settled {
                lerp(
                    self.gpu_progress,
                    tg.gpu_progress,
                    (dt / 0.09).clamp(0.0, 1.0),
                )
            } else {
                tg.gpu_progress
            };
        }
        // An already active GPU still plays its entrance on the first frame.
        let reconnecting = self.badge.leaving && self.badge.age >= DROPOUT && badge.is_some();
        self.badge.step(
            badge,
            dt,
            settled && badge != Some(Badge::Active),
            CORNER_EXIT,
        );
        if self.badge.key != Some(Badge::Active) || reconnecting {
            self.badge_replay = false;
        }
        self.wifi.step(tg.wifi.linked(), dt, settled, CORNER_EXIT);
    }
}
