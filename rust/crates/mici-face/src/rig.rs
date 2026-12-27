//! Spring rig (mockup `Sp`/`stepSp`/`update`): every face parameter chases its target through a damped
//! spring. Semi-implicit Euler with sub-steps ≤ 1/240 s keeps the mockup's 60 fps stiffness stable at the
//! device's 20 fps. Fixed arrays only: no allocation per frame.
use super::{
    cue::Cues,
    life::{Lag, Life, LAG_AXES, LID_LAG, SIZE_LAG, SMILE_SHAPE},
    math::{clamp, ease, exp, lerp},
    paint::corner::return_pop,
    targets::{p, Doze, Targets, EYE, NUM, PROPS, SPD},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    pub x: f32,
    pub v: f32,
    pub t: f32,
    pub k: f32,
    pub c: f32,
}
impl Spring {
    pub fn new(x: f32, k: f32, zeta: f32) -> Self {
        Self {
            x,
            v: 0.0,
            t: x,
            k,
            c: 2.0 * k.sqrt() * zeta,
        }
    }
    pub fn tune(&mut self, k: f32, zeta: f32) {
        self.k = k;
        self.c = 2.0 * k.sqrt() * zeta;
    }
    fn step(&mut self, dt: f32) {
        let a = self.k * (self.t - self.x) - self.c * self.v;
        self.v += a * dt;
        self.x += self.v * dt;
        if !(self.x.is_finite() && self.v.is_finite()) {
            self.x = if self.t.is_finite() { self.t } else { 0.0 };
            self.v = 0.0;
        }
    }
}

/// Face parameters (mockup `FACE`, mouth dropped: the face speaks with its eyes only).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum F {
    Ew,
    Eh,
    Er,
    Asym,
    LidT,
    Tilt,
    LidB,
    Bend,
    Star,
    Swirl,
    Xx,
    Gx,
    Gy,
    Sx,
    Rot,
    Hop,
    Nm,
    Wh,
    Nlen,
    Wrot,
    /// Lead car closeness 0 (far / none) … 1 (at the bumper), smoothed so radar noise does not jitter it.
    Lead,
    BodyX,
    BodyY,
    /// Folded `> <` eye strength (tickle).
    Sq,
    /// Closed-eye line morph (0 open … 1 curved stroke).
    Ln,
    /// Closed-eye curve amplitude (+ happy arch, - stretch/yawn arch).
    Cv,
    /// Left eye independent lower-lid smile (wink).
    LbL,
    /// Right eye independent lower-lid smile (wink).
    LbR,
    /// Horizontal micro-tremble / shiver offset (logical px).
    Jx,
    /// Subtle ambient halo strength.
    Halo,
    /// Left eye independent closed-line morph (wink).
    LnL,
    /// Right eye independent closed-line morph (wink).
    LnR,
    /// Eye contour shape: `0.0` = rounded capsule (reaction), `1.0` = superellipse `n=3.3` (default).
    Square,
    /// The thin drooping line `/   \` (`paint::sketch`): fed up, or about to yawn.
    Droop,
    /// The uneven half eyes for a car beside: -1 it is on the left, 1 on the right.
    Doubt,
    /// The drooping line levels out to `-   -` (1) as the breath leaves.
    Level,
    /// The long unimpressed half eyes, narrower at the nose (bored).
    Sour,
    /// A smile with the eyes open: round above, the lower lid up softly.
    Merry,
}
pub const FACE_COUNT: usize = 38;

/// 0 for open eyes, 1 for narrowed ones, which do not blink: every drawn half eye, line and half moon,
/// and any eye the lids or its own height leave at four fifths of the everyday height or less.
fn squint(v: impl Fn(F) -> f32) -> f32 {
    let drawn = v(F::Droop).max(v(F::Doubt).abs()).max(v(F::Sour)).max(v(F::Merry));
    let height = v(F::Eh) / 78.0 * (1.0 - v(F::LidT) - v(F::LidB));
    ease(drawn / 0.3).max(ease((0.86 - height) / 0.06))
}
/// (rest value, stiffness, damping ratio) from mockup `FACE`.
const FACE: [(f32, f32, f32); FACE_COUNT] = [
    (66.0, 200.0, 0.5),
    (78.0, 200.0, 0.45),
    (31.0, 200.0, 0.7),
    (0.0, 150.0, 0.6),
    (0.0, 170.0, 0.7),
    (0.0, 150.0, 0.7),
    (0.0, 170.0, 0.7),
    (0.0, 120.0, 0.8),
    (0.0, 150.0, 0.55),
    (0.0, 90.0, 1.0),
    (0.0, 150.0, 0.55),
    (0.0, 90.0, 0.62),
    (0.0, 90.0, 0.62),
    (0.0, 40.0, 0.7),
    (0.0, 70.0, 0.55),
    (0.0, 90.0, 1.0),
    (0.0, 110.0, 0.58),
    (0.0, 120.0, 0.6),
    (2.0, 160.0, 0.8),
    (0.0, 140.0, 0.45),
    (0.0, 40.0, 1.0),
    (0.0, 52.0, 0.54),
    (0.0, 52.0, 0.54),
    (0.0, 190.0, 0.6),
    (0.0, 260.0, 0.85),
    (0.0, 150.0, 0.7),
    (0.0, 170.0, 0.7),
    (0.0, 170.0, 0.7),
    (0.0, 900.0, 1.0),
    (0.0, 140.0, 0.8),
    (0.0, 170.0, 1.0),
    (0.0, 170.0, 1.0),
    (1.0, 520.0, 0.95),
    (0.0, 110.0, 0.9),
    (0.0, 130.0, 0.85),
    (0.0, 110.0, 1.0),
    (0.0, 90.0, 1.0),
    (0.0, 130.0, 0.95),
];

pub type Rgb = [f32; 3];

#[derive(Clone, Copy, Default)]
pub struct Digit {
    pub previous: Option<u8>,
    pub current: Option<u8>,
    pub age: f32,
    pub direction: f32,
}

/// Rolls the cells to `value`, up when it rises over `from`. Higher places follow a beat later.
fn roll(cells: &mut [Digit; 3], from: i32, value: i32, dt: f32, settled: bool) {
    let direction = if value >= from { 1.0 } else { -1.0 };
    for (place, cell) in cells.iter_mut().enumerate() {
        let div = 10_i32.pow(place as u32);
        let next = (place == 0 || value >= div).then_some((value / div % 10) as u8);
        if cell.current != next {
            cell.previous = cell.current;
            cell.current = next;
            cell.age = if settled { 9.0 } else { -(place as f32) * 0.08 };
            cell.direction = direction;
        }
        cell.age = (cell.age + dt).min(9.0);
    }
}

/// Duration in seconds for a rolled-out digit to shrink away (shared with `paint::slot`).
pub const POP_OUT: f32 = 0.16;

fn places(value: i32) -> f32 {
    match value {
        100.. => 3.0,
        10.. => 2.0,
        _ => 1.0,
    }
}

/// Width in digit places required until any disappearing higher place finishes rolling out.
fn occupied_places(cells: &[Digit; 3], value: i32) -> f32 {
    let mut len = places(value);
    for (place, cell) in cells.iter().enumerate() {
        if cell.previous.is_some() && cell.age < POP_OUT {
            len = len.max((place + 1) as f32);
        }
    }
    len
}

/// A limit still in the centre, or between the centre and the corner, when its slowdown ends. It
/// fades in its own digits: the set speed never takes its place there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LimitExit {
    None,
    /// It leaves the centre and fades as it approaches the set speed.
    Fading,
    /// It was flying to the corner and fades on its way.
    Flying,
    /// The number of a curve bursts like a balloon where it is. The set speed stays as it was.
    Burst,
}

/// The two numbers of the bottom-left corner. One spring places both, so every change between
/// "set speed alone" and "limit with the set speed beside it" can turn round halfway.
#[derive(Clone, Copy)]
pub struct CornerPair {
    /// 0: the set speed alone at the edge. 1: the limit at the edge, the set speed beside it.
    pub split: Spring,
    /// 0 while the set speed itself is the big number.
    pub opacity: f32,
    pub limit: i32,
    pub has_set: bool,
    pub set: [Digit; 3],
    /// Places of the set speed, easing to a new count so the rest of it does not jump.
    pub set_len: f32,
    /// 0 at rest, easing to 1 while the driver turns the set speed beside a limit and back after.
    pub lift: f32,
    lift_hold: f32,
    set_kph: i32,
    /// Growth of the set speed as it returns from beside a limit: 0 at rest, 1 at twice its size.
    pub pop: f32,
    /// Seconds into that return, and what is left of a growth cut short.
    pop_age: f32,
    pop_rest: f32,
    /// Alpha of the limit: it fades out where it stands once it lets go.
    pub limit_fade: f32,
    /// A limit was in the corner on the last frame.
    limited: bool,
    /// The limit has left the corner: it let go, or its number is up in the centre.
    releasing: bool,
    /// The limit was still flying here on the last frame, so the corner did not show it yet.
    landing: bool,
}

impl CornerPair {
    const FADE: f32 = 0.16;
    const SPLIT_DAMPING: f32 = 0.62;
    const SPLIT_K: f32 = 80.0;
    /// How long the set speed stays lifted after its last change.
    const LIFT_HOLD: f32 = 1.1;
    /// Rate of the exponential ease into and out of the lift, per second.
    const LIFT_RATE: f32 = 6.0;
    /// Seconds a limit that let go takes to fade, quicker than the set speed reaches its place.
    const LIMIT_FADE: f32 = 0.18;
    const POP_DONE: f32 = 9.0;

    pub(crate) fn new() -> Self {
        Self {
            split: Spring::new(0.0, Self::SPLIT_K, Self::SPLIT_DAMPING),
            opacity: 0.0,
            limit: 0,
            has_set: false,
            set: [Digit::default(); 3],
            set_len: 1.0,
            lift: 0.0,
            lift_hold: 0.0,
            set_kph: 0,
            pop: 0.0,
            pop_age: Self::POP_DONE,
            pop_rest: 0.0,
            limit_fade: 1.0,
            limited: false,
            releasing: false,
            landing: false,
        }
    }

    /// Starts the growth at `age`. Whatever size is left of an earlier one eases out on top.
    fn pop_from(&mut self, age: f32) {
        self.pop_age = age;
        self.pop_rest = self.pop;
    }

    /// The limit leaves and the set speed takes its place. One still on its way aside turns round.
    fn turn_home(&mut self) {
        self.releasing = true;
        self.split.tune(160.0, 1.0);
        self.split.v = self.split.v.min(0.0);
    }

    /// The limit let go: it fades while the set speed slides home and grows on the way. A limit with
    /// its number in the centre (`big`) is not in the corner, whether the slowdown starts, comes back
    /// or only moves its target: the old one fades, the set speed slides home at its own size, and
    /// the pair forms again once that number takes off.
    ///
    /// A limit that bursts (`burst`) was never seen in the corner: nothing fades and nothing grows.
    fn track_release(&mut self, tg: &Targets, big: bool, flying: bool, burst: bool, dt: f32) {
        let centre_taken = big || flying;
        let limited = tg.corner_target.is_some();
        if limited && big && !tg.setting_up() {
            if !self.releasing {
                self.turn_home();
            }
            if self.landing {
                self.limit_fade = 0.0;
            }
        } else if limited {
            if self.releasing {
                self.split.tune(Self::SPLIT_K, Self::SPLIT_DAMPING);
            }
            self.releasing = false;
        } else if self.limited && tg.corner_set.is_some() && !centre_taken {
            // A central target already sent the setting home. Only grow it
            // when it actually returns from beside a limit.
            if burst {
                self.limit_fade = 0.0;
            } else if !self.releasing {
                self.pop_from(0.0);
            }
            self.turn_home();
        }
        if (limited || centre_taken) && self.pop_age < Self::POP_DONE {
            self.pop_from(Self::POP_DONE);
        }
        self.limited = limited;
        self.landing = limited && flying && !big && !tg.setting_up();
        self.pop_age = (self.pop_age + dt).min(Self::POP_DONE);
        self.pop_rest *= exp(-dt * 12.0);
        self.pop = (return_pop(self.pop_age) + self.pop_rest).min(1.0);
        self.limit_fade = if self.releasing {
            (self.limit_fade - dt / Self::LIMIT_FADE).max(0.0)
        } else if limited && self.split.x <= 0.02 {
            1.0
        } else {
            (self.limit_fade + dt / Self::FADE).min(1.0)
        };
    }

    fn settle_lift(&mut self, dt: f32, hidden: bool) {
        if !hidden {
            self.lift_hold = (self.lift_hold - dt).max(0.0);
        }
        let goal = if self.lift_hold > 0.0 { 1.0 } else { 0.0 };
        self.lift += (goal - self.lift) * (1.0 - exp(-dt * Self::LIFT_RATE));
    }

    fn rest(&mut self, at: f32) {
        (self.split.x, self.split.v, self.split.t) = (at, 0.0, at);
    }

    /// `centre`: reveal alpha while a number is requested in the centre. `flying`: it is still on its way to the corner.
    /// `setting_in_flight`: the set speed itself is visibly up in the centre or flying home.
    /// `burst`: the digits of a limit that let go are still bursting on the way here.
    /// `painted`: the corner shows numbers at all.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update(
        &mut self,
        tg: &Targets,
        centre: Option<f32>,
        flying: bool,
        burst: bool,
        setting_in_flight: bool,
        painted: bool,
        dt: f32,
    ) {
        let big = centre.is_some();
        if tg.corner_target.is_none() {
            self.lift_hold = 0.0;
        }
        self.track_release(tg, big, flying, burst, dt);
        if tg.corner_target.is_none() && (big || flying) {
            // The set speed has the centre: the pair clears out as it stood.
            self.opacity = if self.split.x > 0.02 {
                (self.opacity - dt / Self::FADE).max(0.0)
            } else if let (Some(alpha), Some(_)) = (centre, tg.corner_set) {
                // Keep the last value until the spring actually reveals the new digits.
                self.opacity.min(1.0 - alpha)
            } else {
                0.0
            };
            if self.opacity == 0.0 {
                self.rest(0.0);
            }
            self.settle_lift(dt, false);
            return;
        }
        if tg.corner_target.is_none() && tg.corner_set.is_none() {
            if !painted {
                self.opacity = 0.0;
                (self.pop, self.pop_age, self.pop_rest) = (0.0, Self::POP_DONE, 0.0);
                self.rest(0.0);
            }
            self.settle_lift(dt, false);
            return;
        }
        if tg.setting_up() && (big || flying) {
            // The setting occupies the centre, so the left slot is already free.
            self.rest(1.0);
            self.opacity = 1.0;
        }
        let fresh = self.opacity == 0.0;
        self.opacity = if tg.corner_target.is_none() || (fresh && !big) {
            1.0
        } else {
            (self.opacity + dt / Self::FADE).min(1.0)
        };
        self.has_set = tg.corner_set.is_some();
        if let Some(kph) = tg.corner_set {
            // Turned beside a limit: it grows until the driver lets go.
            if !fresh && kph != self.set_kph && tg.corner_target.is_some() {
                self.lift_hold = Self::LIFT_HOLD;
            }
            roll(&mut self.set, self.set_kph, kph, dt, fresh);
            self.set_kph = kph;
            let len = occupied_places(&self.set, kph);
            self.set_len = if fresh {
                len
            } else {
                len + (self.set_len - len) * exp(-dt * 12.0)
            };
        }
        match tg.corner_target {
            // The number that fades here is the old one.
            Some(_) if self.releasing => self.split.t = 0.0,
            Some(limit) => {
                self.limit = limit;
                // The set speed makes room when the big limit takes off, not while it is up.
                if !big {
                    self.split.t = 1.0;
                }
            }
            // The set speed waits beside a number that bursts next to it.
            None if burst => self.rest(self.split.x),
            None => self.split.t = 0.0,
        }
        self.settle_lift(dt, setting_in_flight);
    }
}

/// One timed impulse per change of state. Negative travel drives the joining rebound;
/// travel past one compresses the separated tips. Sample in seconds, not frames.
#[derive(Clone, Copy)]
pub struct GaugeGap {
    from: f32,
    open: bool,
    pub local_join: bool,
    elapsed: f32,
}

impl GaugeGap {
    fn settled(open: bool) -> Self {
        Self {
            from: u8::from(open) as f32,
            local_join: false,
            open,
            elapsed: 1.0,
        }
    }

    pub fn phase(self) -> f32 {
        let goal = u8::from(self.open) as f32;
        let t = (self.elapsed / (4.0 / 30.0)).min(1.0);
        // Cross the target after 39 ms, rebound once and stop with zero velocity.
        goal + (self.from - goal) * (1.0 - t).powi(2) * (1.0 - 3.4 * t)
    }

    fn advance(&mut self, open: bool, dt: f32, reset: bool, within_amber: bool) {
        if reset {
            *self = Self::settled(open);
        } else {
            if self.open != open {
                self.from = self.phase();
                self.open = open;
                self.local_join = !open && within_amber;
                self.elapsed = 0.0;
            }
            self.elapsed = (self.elapsed + dt).min(1.0);
        }
    }
}

/// Seconds from curve release. Keep the corner still until the digits have collapsed.
pub const BURST_SWELL: f32 = 0.112;
pub const BURST_COLLAPSE: f32 = 0.202;
pub const BURST: f32 = 0.60;

/// Axes that follow the gaze a beat late (`life::Lag`).
const LAGGED: [F; LAG_AXES] = [F::Ew, F::Eh, F::Er, F::LidT, F::LidB, F::Tilt, F::Bend];
const LAG_DELAYS: [f32; LAG_AXES] = [
    SIZE_LAG, SIZE_LAG, SIZE_LAG, LID_LAG, LID_LAG, LID_LAG, LID_LAG,
];

const WAKE_AXES: [F; 11] = [
    F::Eh,
    F::Ew,
    F::Er,
    F::LidT,
    F::LidB,
    F::Bend,
    F::Tilt,
    F::Gx,
    F::Gy,
    F::BodyX,
    F::BodyY,
];

pub struct Rig {
    /// The parking ultrasonics and the P motion outlive the scenes that start them.
    pub ultra: crate::ultra::Ultra,
    pub park_in: crate::paint::park::ParkIn,
    doze_pause: f32,
    wake_pose: Doze,
    wake_axes: [f32; WAKE_AXES.len()],
    pub face: [Spring; FACE_COUNT],
    pub props: [Spring; PROPS],
    /// eye, number, wheel, eGPU badge, corner speed
    pub colors: [Rgb; 5],
    pub t: f32,
    pub targets: Targets,
    /// Five gauge boundaries, from joined (0) to fully separated (1).
    pub dm_gaps: [GaugeGap; 5],
    pub wind_dir: f32,
    pub cabin_wind: crate::wind::WindState,
    pub cabin_tunnel: crate::tunnel::TunnelState,
    pub grip_time: f32,
    /// Seconds since the number started handing back to the eyes (drives the small confirm sparkle).
    pub confirm_time: f32,
    /// A warning took the scene while the camera number was up: the number still flies to the corner.
    pub warning_glide: bool,
    /// How the limit in the centre leaves when its slowdown has ended.
    pub limit_exit: LimitExit,
    /// Seconds since the big number started to show, 0 while it is hidden or leaves. Its spring alone
    /// crosses the visible part in about one frame.
    pub number_age: f32,
    /// Seconds into `LimitExit::Burst`.
    pub burst_age: f32,
    /// `F::Nm` when it began: the number bursts where it was on its way to the corner.
    pub burst_nm: f32,
    /// The colour it was flying into.
    pub burst_ink: Rgb,
    /// Three decimal places, each with independent glyph offsets measured in cell heights.
    pub digits: [Digit; 3],
    pub pair: CornerPair,
    pub cues: Cues,
    /// The face's own aperiodic life (blink, breath, mood, gestures, squash).
    pub life: Life,
    lag: Lag,
    in_section: bool,
    /// Seconds left in which life's offsets may still sit on the lid springs.
    life_recent: f32,
    /// Set by a restart: a warning on the next frame snaps its lids.
    snap_warning: bool,
    inited: bool,
}

impl Default for Rig {
    fn default() -> Self {
        Self::new()
    }
}

impl Rig {
    pub fn new() -> Self {
        let mut face = [Spring::new(0.0, 1.0, 1.0); FACE_COUNT];
        for (spring, (x, k, z)) in face.iter_mut().zip(FACE) {
            *spring = Spring::new(x, k, z);
        }
        Self {
            face,
            ultra: Default::default(),
            park_in: Default::default(),
            doze_pause: 0.0,
            wake_pose: Doze::default(),
            wake_axes: [0.0; WAKE_AXES.len()],
            // softer than the mockup's (150, 0.58): every icon and overlay visibly grows / slides in
            // and out over ~0.5 s instead of popping (owner 2026-12-11)
            props: [Spring::new(0.0, 70.0, 0.7); PROPS],
            colors: [[1.0; 3]; 5],
            t: 0.0,
            targets: Targets::default(),
            dm_gaps: [GaugeGap::settled(true); 5],
            wind_dir: 1.0,
            cabin_wind: crate::wind::WindState::new(),
            cabin_tunnel: crate::tunnel::TunnelState::new(),
            grip_time: 0.0,
            confirm_time: 9.0,
            warning_glide: false,
            limit_exit: LimitExit::None,
            number_age: 0.0,
            burst_age: 0.0,
            burst_nm: 0.0,
            burst_ink: [1.0; 3],
            digits: [Digit::default(); 3],
            pair: CornerPair::new(),
            cues: Cues::new(),
            life: Life::new(),
            lag: Lag::default(),
            in_section: false,
            life_recent: 0.0,
            snap_warning: false,
            inited: false,
        }
    }

    /// Starts life over (a seek or a new drive): no gesture, delay line or mood carries across.
    pub fn restart_life(&mut self) {
        self.ultra = Default::default();
        self.park_in = Default::default();
        self.doze_pause = 0.0;
        self.life = Life::new();
        self.lag.reset();
        self.life_recent = 0.0;
        self.cabin_wind.reset();
        self.cabin_tunnel.reset();
        // whatever life left on the lid springs, a warning on the next frame shows its own eyes
        self.snap_warning = true;
    }

    pub(crate) fn doze_weight(&self) -> f32 {
        1.0 - ease(self.doze_pause)
    }

    /// Plays the big number's entrance again, out of the eyes.
    pub fn restart_number(&mut self) {
        let nm = &mut self.face[F::Nm as usize];
        (nm.x, nm.v) = (0.0, 0.0);
        self.number_age = 0.0;
    }

    pub(crate) fn number_alpha(&self) -> f32 {
        ease(self.number_age / 0.1)
    }

    pub fn v(&self, key: F) -> f32 {
        self.face.get(key as usize).map_or(0.0, |s| s.x)
    }
    pub fn spring(&self, key: F) -> Spring {
        self.face
            .get(key as usize)
            .copied()
            .unwrap_or(Spring::new(0.0, 1.0, 1.0))
    }
    pub fn prop(&self, index: usize) -> f32 {
        self.props.get(index).map_or(0.0, |s| s.x)
    }

    /// How far the eyes on screen are narrowed (`squint`).
    pub(crate) fn squint(&self) -> f32 {
        squint(|key| self.v(key))
    }

    /// Life on top of the scene: offsets, blink-cut, saccades and the lids' follow-through. Safety
    /// scenes, numbers, sleep and wake get none of it and drop every transient this very frame.
    fn live(&mut self, dt: f32, targets: &Targets) {
        let cue = &targets.life;
        let on = self.inited
            && cue.calm
            && !targets.urgent
            && !targets.cut_speed
            && targets.wake_age.is_none()
            && targets.doze_left.is_none()
            // the painter hands the eyes back below 0.02 (`paint`: `nm > 0.02`)
            && self.v(F::Nm) < 0.02;
        if cue.section && !self.in_section {
            // Section control starts: no smile may linger, neither in the delay line nor on the
            // lower-lid spring itself.
            self.lag.reset();
            for key in [F::LidB, F::LbL, F::LbR, F::Merry] {
                let spring = &mut self.face[key as usize];
                (spring.x, spring.v, spring.t) = (0.0, 0.0, 0.0);
            }
            let blush = &mut self.props[p::BLUSH];
            (blush.x, blush.v, blush.t) = (0.0, 0.0, 0.0);
        }
        // A P0/P1 warning arriving while life still shapes the lids (a squeeze, a yawn) shows its
        // own eyes on its first frame: the lids snap to the warning's pose.
        if targets.urgent && (self.snap_warning || (!self.targets.urgent && self.life_recent > 0.0))
        {
            for key in [F::LidT, F::LidB, F::Tilt, F::Bend, F::Droop, F::Sour, F::Merry] {
                let spring = &mut self.face[key as usize];
                spring.x = spring.t;
                spring.v = 0.0;
            }
        }
        self.snap_warning = false;
        if self.life.seeded_for(cue.seed) == Some(false) {
            // another drive: life, its delay line and its seed start over together
            self.restart_life();
            self.snap_warning = false;
        }
        self.life_recent = if self.life.gate() > 0.0 {
            1.0
        } else {
            (self.life_recent - dt).max(0.0)
        };
        self.in_section = cue.section;
        if on && self.life.gate() > 0.5 {
            let old = &self.targets.face;
            let new = &targets.face;
            let d = |k: F| (new[k as usize] - old[k as usize]).abs();
            // a big change of shape hides behind one quick blink, but narrowed eyes never blink
            if squint(|k| new[k as usize]).max(squint(|k| old[k as usize])) > 0.0 {
                self.life.drop_cut();
            } else if (d(F::Ew) + d(F::Eh) + d(F::Er) > 16.0) || d(F::Tilt) > 0.2 {
                self.life.request_cut();
            }
            if d(F::Gx).max(d(F::Gy)) > 12.0 {
                self.life.gaze_jump();
            }
        }
        // a seat glance starts only from a neutral face: no smile or blush still showing
        self.life.neutral = self.face[F::LidB as usize].x < 0.05
            && self.face[F::LbL as usize].x < 0.05
            && self.face[F::LbR as usize].x < 0.05
            && self.face[F::Merry as usize].x < 0.05
            && self.props[p::BLUSH].x < 0.02;
        self.life.step(dt, cue, on);
        if !on {
            self.lag.reset();
            return;
        }
        let o = self.life.offsets(cue);
        let add = |face: &mut [Spring; FACE_COUNT], key: F, value: f32, lo: f32, hi: f32| {
            let spring = &mut face[key as usize];
            spring.t = clamp(spring.t + value, lo, hi);
        };
        if o.smile > 0.0 {
            for (key, to) in [F::Ew, F::Eh, F::Er, F::LidT].into_iter().zip(SMILE_SHAPE) {
                let spring = &mut self.face[key as usize];
                spring.t = lerp(spring.t, to, o.smile);
            }
        }
        add(&mut self.face, F::Gx, o.gx, -80.0, 80.0);
        add(&mut self.face, F::Gy, o.gy, -40.0, 40.0);
        add(&mut self.face, F::Ew, o.ew, 8.0, 140.0);
        let eh = self.face[F::Eh as usize].t * o.eh;
        add(&mut self.face, F::Eh, eh, 6.0, 140.0);
        add(&mut self.face, F::LidT, o.lid_t, 0.0, 1.0);
        if !cue.section {
            add(&mut self.face, F::LidB, o.lid_b, 0.0, 1.0);
        }
        add(&mut self.face, F::Rot, o.rot, -0.5, 0.5);
        add(&mut self.face, F::Droop, o.droop, 0.0, 1.0);
        add(&mut self.face, F::Level, o.level, 0.0, 1.0);
        if let Some((gx, gy, k)) = o.seat {
            // a seat glance replaces the scan and the lead look: exactly toward the seat
            for (key, to) in [(F::Gx, gx), (F::Gy, gy)] {
                let spring = &mut self.face[key as usize];
                spring.t = lerp(spring.t, to, k);
            }
        }
        // follow-through: the gaze leads, the eye size trails it, the lids trail a little more
        let now = LAGGED.map(|key| self.face[key as usize].t);
        let late = self.lag.push(dt, now, LAG_DELAYS);
        if self.life.take_snap() {
            // the lids are shut: the new shape is simply there when they open
            self.lag.reset();
            for key in LAGGED {
                let spring = &mut self.face[key as usize];
                spring.x = spring.t;
                spring.v = 0.0;
            }
        } else {
            for (key, value) in LAGGED.into_iter().zip(late) {
                self.face[key as usize].t = value;
            }
        }
    }

    /// Advances the rig by `dt` seconds towards `targets` (dt is clamped: NaN, negative or huge gaps are safe).
    pub fn update(&mut self, dt: f32, t: f32, mut targets: Targets) {
        let dt = if dt.is_finite() {
            clamp(dt, 0.0, 0.25)
        } else {
            0.0
        };
        self.ultra.step(dt, &targets.ultra);
        self.park_in.step(dt, targets.park_in);
        for (spring, target) in self.face.iter_mut().zip(targets.face) {
            spring.t = if target.is_finite() { target } else { spring.t };
        }
        // A lane change or warning owns the eyes immediately. Flush the delayed
        // smile too, otherwise it can reappear two frames after the wink is gone.
        let cut_variation = self.targets.variation.is_some()
            && targets.variation.is_none()
            && (!targets.life.calm || targets.life.scene == crate::scene::Scene::Lane);
        if cut_variation {
            self.lag.reset();
            for key in [
                F::Ln,
                F::LnL,
                F::LnR,
                F::Cv,
                F::LbL,
                F::LbR,
                F::LidB,
                F::Sour,
                F::Merry,
                F::Star,
                F::Xx,
                F::Rot,
            ] {
                let spring = &mut self.face[key as usize];
                spring.x = spring.t;
                spring.v = 0.0;
            }
        }
        self.live(dt, &targets);
        // The eyes open from the line as it lies: a level one never tilts again on the way.
        let droop = self.face[F::Droop as usize];
        if droop.t < droop.x && droop.x > 0.02 {
            let level = &mut self.face[F::Level as usize];
            level.t = level.t.max(level.x);
        }
        for (spring, target) in self.props.iter_mut().zip(targets.props) {
            spring.t = if target.is_finite() { target } else { 0.0 };
        }
        // The stop and launch timelines already define the pose on each frame.
        if targets.resting {
            for key in [F::Eh, F::Bend, F::LidT, F::LidB] {
                let spring = &mut self.face[key as usize];
                spring.x = spring.t;
                spring.v = 0.0;
            }
        }
        // Temporary reactions borrow the eyes without resetting physical stop time.
        // Reverse the same blend on return, including a reaction interrupted mid-blend.
        if let Some(pose) = &mut targets.sleep {
            let previous = self.doze_weight();
            let direction = if targets.interrupt_doze { 1.0 } else { -1.0 };
            self.doze_pause = clamp(self.doze_pause + direction * dt / 0.3, 0.0, 1.0);
            let mut weight = self.doze_weight();
            // Blend out the lean actually on screen, even mid-nod. The default
            // sleeping timeline can be facing the opposite direction.
            if targets.interrupt_doze && previous > 0.0 {
                if let Some(shown) = self.targets.sleep {
                    *pose = shown;
                    weight /= previous;
                }
            }
            pose.closure *= weight;
            pose.pitch *= weight;
            pose.roll *= weight;
            pose.breath *= weight;
            if weight == 0.0 {
                targets.sleep = None;
                targets.zzz_age = None;
            }
        } else {
            self.doze_pause = 0.0;
        }
        if let Some(age) = targets.wake_age {
            // Capture the displayed frame, including a partial blink or nod.
            if self.targets.wake_age.is_none() {
                self.wake_pose = self.targets.sleep.unwrap_or_default();
                self.wake_axes = WAKE_AXES.map(|key| self.v(key));
            }
            let open = ease(age / 0.2);
            let settle = ease((age - 0.2) / 0.4);
            let lift = ease((age - 0.05) / 0.27);
            let rebound = 0.12 * (lift - ease((age - 0.32) / 0.28));
            let pose = self.wake_pose;
            targets.sleep = Some(Doze {
                closure: pose.closure * (1.0 - open),
                pitch: pose.pitch * (1.0 - lift - rebound),
                roll: pose.roll * (1.0 - lift),
                breath: pose.breath * (1.0 - lift),
                entering: pose.entering,
            });
            for (key, from) in WAKE_AXES.into_iter().zip(self.wake_axes) {
                let spring = &mut self.face[key as usize];
                spring.t = match key {
                    F::Eh => lerp(lerp(from, 94.0, open), spring.t, settle),
                    F::LidT | F::LidB => lerp(from * (1.0 - open), spring.t, settle),
                    _ => lerp(from, spring.t, lift),
                };
                spring.x = spring.t;
                spring.v = 0.0;
            }
        }
        if let Some(left) = targets.doze_left {
            // Straighten up from the pose on screen, not from an assumed full lean.
            if self.targets.doze_left.is_none() {
                self.wake_pose = self.targets.sleep.unwrap_or_default();
                if matches!(targets.wake_pops, Some((_, true))) {
                    // The tap opens the eyes immediately, the head still has to rise.
                    self.wake_pose.closure = 0.0;
                }
            }
            let pose = self.wake_pose;
            targets.sleep = (left > 0.0).then_some(Doze {
                closure: pose.closure * left,
                pitch: pose.pitch * left,
                roll: pose.roll * left,
                breath: pose.breath * left,
                entering: false,
            });
        }
        if targets.wake_age.is_some() || self.targets.wake_age.is_some() {
            let mark = &mut self.props[p::EXCL];
            mark.x = mark.t;
            mark.v = 0.0;
        }
        // An outgoing icon keeps its own glyph and colour, even mid-entrance.
        let person = &mut self.props[p::I_FACE];
        if person.t == 0.0 {
            targets.face_icon = self.targets.face_icon;
            person.v = person.v.min(0.0);
            if person.x <= 0.0 {
                person.x = 0.0;
                person.v = 0.0;
            }
        }
        // Green has run its time, so it may leave softly in its own colour. Anything that needs the
        // slot or the driver cuts it on the spot, like every other observation below.
        let light = &mut self.props[p::I_LIGHT];
        let leaving = light.t == 0.0
            && light.x > 0.0
            && self.targets.light_green
            && !targets.urgent
            && [
                p::I_CAM,
                p::I_SCHOOL,
                p::I_BUMP,
                p::I_TURN,
                p::I_CURVE,
                p::I_UP,
                p::I_DOWN,
                p::I_TOLL,
                p::I_LEAD,
                p::I_GEAR,
                p::I_FACE,
                p::FCWCAR,
                p::HZ,
            ]
            .into_iter()
            .all(|icon| targets.props[icon] == 0.0);
        if leaving {
            targets.light_green = true;
            light.v = light.v.min(0.0);
        } else if light.t == 0.0 {
            light.x = 0.0;
            light.v = 0.0;
        }
        // These props encode a current observation/direction. A fading spring would
        // draw the next scene's default colour or direction after the evidence ends.
        for index in [
            p::I_CURVE,
            p::I_TURN,
            p::WIND,
            p::I_CAM,
            p::I_SCHOOL,
            p::LIMIT,
            p::I_BUMP,
            p::I_TOLL,
            p::CHEV,
            p::HZ,
        ] {
            let spring = &mut self.props[index];
            if spring.t == 0. {
                spring.x = 0.;
                spring.v = 0.;
            }
        }
        // A cheer cut short by a warning or a new slowdown leaves no blush or sparkles behind.
        if targets.urgent {
            let star = &mut self.face[F::Star as usize];
            star.x = 0.0;
            star.v = 0.0;
        }
        if targets.cheer_cut || targets.urgent || cut_variation {
            for index in [p::BLUSH, p::SPARK] {
                let spring = &mut self.props[index];
                spring.x = 0.;
                spring.v = 0.;
            }
        }
        let showing = targets.face[F::Nm as usize] >= 0.5;
        let released = self.inited
            && !targets.cut_speed
            && !showing
            && self.targets.corner_target.is_some()
            && targets.corner_target.is_none()
            && targets.corner_set.is_some();
        let was_exiting = self.limit_exit != LimitExit::None;
        if released {
            let was_showing = self.targets.face[F::Nm as usize] >= 0.5;
            let visible = if was_showing {
                self.number_age > 0.0
            } else {
                self.v(F::Nm) > 0.02 && !self.targets.setting_up()
            };
            self.limit_exit = match was_showing {
                _ if visible && self.targets.corner_curve => {
                    self.burst_age = 0.0;
                    self.burst_ink = self.colors.get(SPD).copied().unwrap_or([1.0; 3]);
                    self.burst_nm = if was_showing { 1.0 } else { self.v(F::Nm) };
                    LimitExit::Burst
                }
                true if self.number_age > 0.0 => LimitExit::Fading,
                false if self.v(F::Nm) > 0.02 && !self.targets.setting_up() => LimitExit::Flying,
                _ => LimitExit::None,
            };
        } else if targets.cut_speed
            || showing
            || targets.corner_target.is_some()
            || if self.limit_exit == LimitExit::Burst {
                self.burst_age >= BURST && self.v(F::Nm) <= 0.02 && self.pair.split.x <= 0.02
            } else {
                self.v(F::Nm) <= 0.02
            }
        {
            self.limit_exit = LimitExit::None;
        }
        let exiting = self.limit_exit != LimitExit::None;
        if self.limit_exit == LimitExit::Burst && !released {
            self.burst_age += dt;
        }
        // A cancelled cue has no destination for a glide (a real return
        // has its own number). Never roll an old set speed into a new target.
        // Entering a section ends the camera cue but keeps the limit in the corner to land on.
        // A newly split corner replaces even a set speed already flying home.
        let cut_speed = targets.cut_speed
            || (self.targets.corner_target.is_none()
                && targets.corner_target.is_some()
                && self.targets.corner_set.is_some()
                && self.v(F::Nm) > 0.02)
            || (released && !exiting)
            || (targets.face[F::Nm as usize] == 0.
                && !released
                && !targets.section_hold
                && [p::I_CAM, p::I_SCHOOL]
                    .into_iter()
                    .any(|i| self.targets.props[i] > 0. && targets.props[i] == 0.));
        // A sign can change on the same frame as a countdown step. Keep the
        // centre in place and let roll() animate the changed digits.
        let signs = [p::I_CAM, p::I_BUMP, p::I_SCHOOL];
        let continuing_number = showing
            && self.targets.face[F::Nm as usize] > 0.5
            && signs.into_iter().any(|i| self.targets.props[i] > 0.);
        let new_target = !continuing_number
            && signs
                .into_iter()
                .any(|i| targets.props[i] > 0. && self.targets.props[i] == 0.);
        // Speed arrows, the bump and the camera share the same top-centre slot.
        if cut_speed
            || targets.props[p::I_CAM] > 0.0
            || targets.props[p::I_SCHOOL] > 0.0
            || targets.props[p::I_BUMP] > 0.0
        {
            for index in [p::I_UP, p::I_DOWN] {
                self.props[index].x = 0.0;
                self.props[index].v = 0.0;
            }
        }
        // Only geometry has memory. A warning changes the palette on this very frame.
        // Move along the same curve in either direction, including mid-transition reversals.
        let orange = targets.dm_orange.unwrap_or(0.0);
        let reset =
            !self.inited || self.targets.props[p::DMG] == 0.0 || targets.props[p::DMG] == 0.0;
        let within_amber = self.targets.dm_orange.is_some() && targets.dm_orange.is_some();
        for (i, gap) in self.dm_gaps.iter_mut().enumerate() {
            // Snap once per cell. Hysteresis lies between adjacent integer awareness
            // samples, so rounding noise cannot keep restarting the same impulse.
            let threshold = if gap.open && !reset { 0.18 } else { 0.25 };
            let open = targets.dm_m == 0.0 || orange - i as f32 >= threshold;
            gap.advance(open, dt, reset, within_amber);
        }
        // The set speed is still visible on the way back, even with Nm commanded off.
        // Keep its digits until the painter hands over to the live corner pair.
        if targets.corner_target.is_some()
            && self.targets.setting_up()
            && targets.face[F::Nm as usize] < 0.5
            && self.v(F::Nm) > 0.02
            && targets.corner_set == self.targets.corner_set
        {
            targets.val = self.targets.val;
        }
        if exiting {
            targets.val = self.targets.val;
        }
        roll(
            &mut self.digits,
            self.targets.val,
            targets.val,
            dt,
            !self.inited,
        );
        self.cues.step(&targets, dt, !self.inited);
        if new_target || (was_exiting && !exiting) {
            for digit in &mut self.digits {
                digit.previous = None;
                digit.age = 9.;
            }
        }
        let leaving = self.inited
            && self.targets.face[F::Nm as usize] >= 0.5
            && targets.face[F::Nm as usize] < 0.5;
        // A number on its last stretch to the corner has landed once the corner regroups.
        let nm = &mut self.face[F::Nm as usize];
        if !exiting
            && nm.t < 0.5
            && self.targets.face[F::Nm as usize] < 0.5
            && self.targets.corner_target.is_some() != targets.corner_target.is_some()
        {
            (nm.x, nm.v) = (0.0, 0.0);
        }
        // A warning consumes the cue, but a visible camera number still has
        // a live corner destination. Don't launch digits that haven't appeared.
        self.warning_glide = targets.camera_braking
            && self.targets.camera_braking
            && nm.t < 0.5
            && nm.x > 0.02
            && (self.warning_glide || (cut_speed && (!leaving || nm.x > 0.38)));
        self.confirm_time = if cut_speed || new_target || self.warning_glide {
            if self.warning_glide {
                nm.v = nm.v.min(0.);
                let border = &mut self.props[p::BORDER];
                if border.t > 0. {
                    border.x = border.t;
                    border.v = 0.;
                }
            } else {
                nm.x = 0.;
                nm.v = 0.;
                self.number_age = 0.0;
            }
            9.
        } else if exiting {
            9.
        } else if leaving {
            0.0
        } else {
            (self.confirm_time + dt).min(9.0)
        };
        self.face[F::Nlen as usize].t = places(targets.val);
        if targets.face[F::Wh as usize] > 0.0 {
            self.grip_time = if self.targets.face[F::Wh as usize] > 0.0 {
                (self.grip_time + dt).min(0.9)
            } else {
                0.0
            };
        }
        if !targets.body_active {
            for axis in [F::BodyX, F::BodyY] {
                self.face[axis as usize].x = 0.0;
                self.face[axis as usize].v = 0.0;
            }
        }
        let wrot = if targets.face[F::Wh as usize] > 0.0 {
            -(targets.steer * 0.25).clamp(-40.0, 40.0).to_radians()
        } else {
            0.0
        };
        if let Some(s) = self.face.get_mut(F::Wrot as usize) {
            s.t = wrot;
        }
        let (gk, gz) = if self.life.saccade > 0.0 {
            // a saccade: a quick jump that lands with a few percent of overshoot
            (160.0, 0.74)
        } else if targets.slow_gaze {
            (22.0, 0.92)
        } else if targets.scan_gaze {
            (14.0, 0.88)
        } else {
            (90.0, 0.62)
        };
        for key in [F::Gx, F::Gy] {
            if let Some(s) = self.face.get_mut(key as usize) {
                s.tune(gk, gz);
            }
        }
        // eyes → number is snappy; number → corner is a slower, readable glide
        if let Some(s) = self.face.get_mut(F::Nm as usize) {
            if exiting {
                s.tune(60.0, 1.0);
            } else if targets.face[F::Nm as usize] < 0.5 {
                s.tune(18.0, 0.95);
            } else {
                s.tune(110.0, 0.58);
            }
        }
        if targets.wind_dir != 0.0 {
            self.wind_dir = targets.wind_dir;
        }
        self.cabin_tunnel.update(dt, targets.tunnel);
        self.cabin_wind
            .set_tunnel_suppress(self.cabin_tunnel.frame().k);
        self.cabin_wind.update(dt, targets.wind);
        let k = 1.0 - exp(-dt * 8.0);
        // a number shrinking back into the eyes keeps the colour it was shown in (the scene's colour
        // target falls back to white as soon as the number is released)
        let num_leaving = targets.face[F::Nm as usize] < 0.5;
        for (i, (color, target)) in self.colors.iter_mut().zip(targets.colors).enumerate() {
            // The set speed lands in its own colour, not in what is left of the limit's.
            if released && i == SPD {
                *color = target;
                continue;
            }
            if cut_speed
                && (i == SPD || (i == EYE && (targets.pulse_eye || targets.props[p::BORDER] > 0.)))
            {
                *color = target;
                continue;
            }
            if self.inited && num_leaving && i == NUM {
                continue;
            }
            for (c, t) in color.iter_mut().zip(target) {
                *c = if self.inited { *c + (t - *c) * k } else { t };
                if !c.is_finite() {
                    *c = t;
                }
            }
        }
        let first = !self.inited;
        if self.inited {
            let n = ((dt * 240.0).ceil() as usize).clamp(1, 60);
            let h = dt / n as f32;
            for _ in 0..n {
                for spring in self.face.iter_mut().chain(self.props.iter_mut()) {
                    spring.step(h);
                }
                self.pair.split.step(h);
            }
        } else {
            for spring in self.face.iter_mut().chain(self.props.iter_mut()) {
                spring.x = spring.t;
                spring.v = 0.0;
            }
            self.inited = true;
            self.number_age = 9.0;
        }
        let nm = self.spring(F::Nm);
        self.number_age = if nm.t < 0.5 {
            0.0
        } else if self.number_age > 0.0 {
            (self.number_age + dt).min(9.0)
        } else if nm.x >= 0.38 {
            // A long first frame must not swallow the entrance.
            dt.min(0.02)
        } else {
            0.0
        };
        let back = nm.t < 0.5;
        let setting_in_flight =
            ((!back && self.number_age > 0.0) || (back && nm.x > 0.02)) && targets.setting_up();
        self.pair.update(
            &targets,
            (!back).then(|| self.number_alpha()),
            nm.x > 0.02 && !exiting,
            self.limit_exit == LimitExit::Burst && self.burst_age < BURST_SWELL + BURST_COLLAPSE,
            setting_in_flight,
            self.prop(p::SPD) > 0.01 && self.prop(p::DASH) < 0.99,
            dt,
        );
        if first {
            let at = self.pair.split.t;
            self.pair.rest(at);
            self.pair.opacity = self.pair.opacity.ceil();
        }
        let wheel = &mut self.face[F::Wrot as usize];
        let bounded = wheel.x.clamp(-40_f32.to_radians(), 40_f32.to_radians());
        if wheel.x != bounded {
            wheel.x = bounded;
            wheel.v = 0.0;
        }
        self.t = t;
        self.targets = targets;
    }
}
