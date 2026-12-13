//! Entrance, change and exit clocks of the HUD graphics around the eyes. A cue remembers what is on
//! screen, so a graphic that leaves keeps its own direction and number while it shrinks away.
use super::{
    director::Badge,
    math::{ease, lerp},
    scene::Scene,
    targets::{p, CaptionMotion, Targets},
};

/// Age of a graphic that was already there on the first frame. Every idle period in `paint::hud`
/// divides it, so a settled graphic is also at rest.
const SETTLED: f32 = 168.0;
pub const ICON_EXIT: f32 = 0.16;
pub const CORNER_EXIT: f32 = 0.22;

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
    pub badge: Cue<Badge>,
    /// Wi-Fi: linked or searching.
    pub wifi: Cue<bool>,
}

impl Cues {
    pub const fn new() -> Self {
        Self {
            icon: Cue::new(),
            sign: Cue::new(),
            notice: Cue::new(),
            badge: Cue::new(),
            wifi: Cue::new(),
        }
    }

    pub fn step(&mut self, tg: &Targets, dt: f32, settled: bool) {
        // A warning owns the screen at once: nothing lingers under it. The sign never lingers either,
        // because a limit that no longer applies must not stay readable.
        let exit = |secs: f32| if tg.urgent { 0.0 } else { secs };
        self.icon
            .step(Icon::wanted(tg), dt, settled, exit(ICON_EXIT));
        let sign = (tg.props[p::LIMIT] > 0.0).then_some(tg.limit.max(0));
        self.sign.step(sign, dt, settled, 0.0);
        let notice = match tg.caption_motion {
            Some(CaptionMotion::Notice(scene)) => Some(scene),
            _ => None,
        };
        self.notice.step(notice, dt, settled, 0.0);
        let badge = (tg.props[p::GPU] > 0.0).then_some(tg.badge);
        self.badge.step(badge, dt, settled, exit(CORNER_EXIT));
        self.wifi.step(tg.wifi.linked(), dt, settled, CORNER_EXIT);
    }
}
