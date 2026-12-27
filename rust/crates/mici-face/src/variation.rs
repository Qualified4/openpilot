//! Calm-scene variations. Each one reshapes the targets of a scene that
//! already exists: gaze, blink timing, head tilt, order and pace. Warnings, numbers and HUD stay.
use super::{
    bored::Bored,
    director::{GazeReactKind, Output, REST_AFTER},
    life::{Gesture, Life},
    math::{ease, sin},
    rig::{F, FACE_COUNT},
    scene::Scene,
    targets::{p, Targets, SOFT_SMILE_WIDTH},
};
use core::f32::consts::PI;

/// Which way a calm scene plays. `Current` leaves the targets untouched.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Variation {
    #[default]
    Current,
    A,
    B,
    C,
    /// The bored looks (`Bored`), on a plain drive or a wait.
    Sour,
    Nod,
    Blank,
    /// Content: a smile with the eyes open.
    Content,
}

impl Variation {
    /// What every calm scene has.
    pub const ALL: [Self; 4] = [Self::Current, Self::A, Self::B, Self::C];
    const CALM: [Self; 8] = [
        Self::Current,
        Self::A,
        Self::B,
        Self::C,
        Self::Sour,
        Self::Nod,
        Self::Blank,
        Self::Content,
    ];
}

/// Lead focus and sleep share their director scene with other expressions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Cruise,
    Lead,
    Stop,
    Hold,
    Ready,
    Doze,
    Go,
    Greeting,
    Gaze,
}

const KIND_COUNT: usize = Kind::Gaze as usize + 1;
pub(crate) const IDLE_SECS: f32 = 6.8;
const ENTRY_SECS: f32 = 16.0;

impl Kind {
    pub(crate) fn classify(o: &Targets, out: &Output) -> Option<Self> {
        let ov = &out.overlays;
        if o.urgent
            || o.life.section
            || ov.bsd_left
            || ov.bsd_right
            || o.wake_age.is_some()
            || o.doze_left.is_some()
            || ov.park_sleep_secs.is_some()
        {
            return None;
        }
        Some(match out.scene {
            Scene::Stop | Scene::Hold if o.sleep.is_some() => Self::Doze,
            Scene::Cruise if o.life.idle && ov.focus => Self::Lead,
            Scene::Lead if o.life.idle => Self::Lead,
            Scene::Cruise if o.life.idle => Self::Cruise,
            Scene::Stop if o.life.idle => Self::Stop,
            Scene::Hold if o.life.idle => Self::Hold,
            // Manual driving cuts the speed display, so Ready never enables Life offsets.
            Scene::Ready
                if out.signals.started && out.signals.dm_level == 0 && ov.react.is_none() =>
            {
                Self::Ready
            }
            Scene::Go => Self::Go,
            Scene::Greeting if ov.greeting != crate::director::GreetingKind::Arrival => {
                Self::Greeting
            }
            Scene::GazeMatch
                if matches!(
                    ov.gaze_react,
                    GazeReactKind::Driver(_) | GazeReactKind::Passenger(_)
                ) =>
            {
                Self::Gaze
            }
            _ => return None,
        })
    }

    /// The scripts this scene draws from.
    pub(crate) fn picks(self) -> &'static [Variation] {
        match self {
            Self::Cruise | Self::Stop => &Variation::CALM,
            // its own B is the content one
            Self::Hold => &Variation::CALM[..7],
            _ => &Variation::ALL,
        }
    }

    fn age(self, out: &Output) -> f32 {
        if self == Self::Doze {
            out.overlays.stopped_secs - REST_AFTER
        } else {
            out.t
        }
    }

    fn idle(self, age: f32) -> bool {
        match self {
            Self::Cruise | Self::Lead | Self::Stop | Self::Hold | Self::Ready => true,
            Self::Doze => age >= ENTRY_SECS,
            _ => false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Schedule {
    rng: [u64; KIND_COUNT],
    previous: [Option<Variation>; KIND_COUNT],
    kind: Option<Kind>,
    age: f32,
    playing: Option<(Variation, f32)>,
}

impl Schedule {
    pub(crate) fn seed(&mut self, seed: u64) {
        // Separate streams keep, for example, a greeting from advancing Go.
        for (i, rng) in self.rng.iter_mut().enumerate() {
            *rng = seed ^ (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        }
    }

    fn choose(&mut self, kind: Kind) -> Variation {
        let unit = Life::next_unit(&mut self.rng[kind as usize]);
        let last = &mut self.previous[kind as usize];
        // On these four faces Current represents the whole weighted gesture
        // repertoire. Give each script one place beside it.
        let extra = if matches!(kind, Kind::Cruise | Kind::Lead | Kind::Stop | Kind::Hold)
            && *last != Some(Variation::Current)
        {
            Gesture::ALL.len() - 1
        } else {
            0
        };
        let picks = kind.picks();
        let n = picks.len() + extra - usize::from(last.is_some());
        let mut index = ((unit * n as f32) as usize).saturating_sub(extra);
        if last.is_some_and(|v| index >= v as usize) {
            index += 1;
        }
        let pick = picks[index];
        *last = Some(pick);
        pick
    }

    pub(crate) fn idle(&self) -> bool {
        self.kind.is_some_and(|k| k.idle(self.age))
    }

    pub(crate) fn idle_without_offsets(&self) -> bool {
        matches!(self.kind, Some(Kind::Doze | Kind::Ready)) && self.idle()
    }

    pub(crate) fn scripted(&self) -> bool {
        self.playing
            .is_some_and(|(pick, _)| pick != Variation::Current)
    }

    /// The existing gesture timer grants one slot. Current keeps the old weighted gesture.
    pub(crate) fn start_idle(&mut self) -> bool {
        let Some(kind) = self.kind else { return false };
        let pick = self.choose(kind);
        self.playing = Some((pick, 0.0));
        pick != Variation::Current || matches!(kind, Kind::Ready | Kind::Doze)
    }

    pub(crate) fn vary(&mut self, o: &mut Targets, out: &Output, elapsed: f32) {
        let kind = Kind::classify(o, out);
        let age = kind.map_or(0.0, |k| k.age(out));
        let new = kind != self.kind || age < self.age;
        let settled = kind == Some(Kind::Doze) && self.age < ENTRY_SECS && age >= ENTRY_SECS;
        self.kind = kind;
        self.age = age;
        if new || settled {
            self.playing = None;
            // If another scene briefly borrowed the face, do not reroll the
            // middle of the old greeting or sleeping timeline on its return.
            if let Some(k) = kind.filter(|k| !k.idle(age) && age <= elapsed + 1e-4) {
                self.playing = Some((self.choose(k), age));
            }
        }
        let Some(k) = kind else { return };
        let Some((pick, q)) = &mut self.playing else {
            return;
        };
        if k.idle(age) {
            if *q >= IDLE_SECS {
                self.playing = None;
                return;
            }
            apply(o, out, k, *pick, *q);
            // Idle scripts follow the rig's bounded animation clock.
            *q += elapsed.min(0.25);
        } else {
            apply(o, out, k, *pick, age);
        }
    }
}

/// Demos run on the button's clock, bypassing the road's random draws and long wait.
pub(crate) fn demo(o: &mut Targets, out: &Output, pick: Variation, elapsed: f32) {
    if let Some(k) = Kind::classify(o, out) {
        let age = k.age(out);
        if !k.idle(age) {
            apply(o, out, k, pick, age);
        } else if elapsed < IDLE_SECS {
            apply(o, out, k, pick, elapsed);
        }
    }
    o.life.idle = false;
}

fn apply(o: &mut Targets, out: &Output, k: Kind, pick: Variation, t: f32) {
    o.variation = Some(pick);
    if pick == Variation::Current {
        return;
    }
    if k != Kind::Doze {
        // a script brings its own eyes
        o.face[F::Droop as usize] = 0.0;
    }
    let mut x = Pose(o);
    let bored = match pick {
        Variation::Sour => Some(Bored::Sour),
        Variation::Nod => Some(Bored::Nod),
        Variation::Blank => Some(Bored::Blank),
        _ => None,
    };
    if let Some(look) = bored {
        // the side changes with the scene it interrupts, never within one script
        let side = if out.variety % 2 == 0 { -1.0 } else { 1.0 };
        look.pose(&mut x.0.face, t, IDLE_SECS - 0.4, side);
        x.0.scan_gaze = false;
        x.0.slow_gaze = look != Bored::Nod;
        match look {
            // one slow blink
            Bored::Blank => x.blink(dip(t, 3.4, 0.7)),
            Bored::Nod => x.blink(0.0),
            Bored::Sour => {}
        }
        o.life.blink_hold |= o.suppress_blink;
        return;
    }
    if pick == Variation::Content {
        x.content(t);
        o.life.blink_hold |= o.suppress_blink;
        return;
    }
    match k {
        Kind::Cruise => cruise(&mut x, t, pick),
        Kind::Lead => lead(&mut x, t, pick),
        Kind::Stop => stop(&mut x, t, pick),
        Kind::Hold => brake_hold(&mut x, t, pick),
        Kind::Ready => ready(&mut x, t, pick),
        Kind::Go => go(&mut x, t, pick),
        Kind::Greeting => {
            let duration = out.overlays.greeting.duration() as f32;
            let script = crate::director::GreetingKind::Noon.duration() as f32;
            greeting(&mut x, t * (script / duration), pick);
        }
        Kind::Gaze => {
            let driver = matches!(out.overlays.gaze_react, GazeReactKind::Driver(_));
            gaze_match(&mut x, t, crate::signals::seat_dir(driver), pick);
        }
        Kind::Doze => doze(o, t, pick, k.idle(k.age(out))),
    }
    o.life.blink_hold |= o.suppress_blink;
}

/// 1 between `a` and `b`, eased over `ramp` at both ends.
fn hold(t: f32, a: f32, b: f32, ramp: f32) -> f32 {
    ease((t - a) / ramp) * ease((b - t) / ramp)
}

/// Half-sine closure of a blink starting at `a`, `d` long.
fn dip(t: f32, a: f32, d: f32) -> f32 {
    if t > a && t < a + d {
        sin(PI * (t - a) / d)
    } else {
        0.0
    }
}

struct Pose<'a>(&'a mut Targets);
impl Pose<'_> {
    fn set(&mut self, key: F, value: f32) {
        self.0.face[key as usize] = value;
    }
    fn add(&mut self, key: F, value: f32) {
        self.0.face[key as usize] += value;
    }
    fn mix(&mut self, key: F, to: f32, k: f32) {
        let v = &mut self.0.face[key as usize];
        *v += (to - *v) * k;
    }
    fn gaze(&mut self, x: f32, y: f32) {
        self.set(F::Gx, x);
        self.set(F::Gy, y);
    }
    /// Scripted blinks replace the natural ones for this frame.
    fn blink(&mut self, closure: f32) {
        self.0.blink_scale = 1.0 - closure.clamp(0.0, 1.0);
        self.0.suppress_blink = true;
    }
    /// Back to the plain open face; motion of the car, the lead and the number stay.
    fn neutral(&mut self) {
        let rest = Targets::default().face;
        let keep = [F::Lead, F::BodyX, F::BodyY, F::Nm, F::Wh].map(|k| k as usize);
        for i in (0..FACE_COUNT).filter(|i| !keep.contains(i)) {
            self.0.face[i] = rest[i];
        }
        for i in [p::SPARK, p::BLUSH] {
            self.0.props[i] = 0.0;
        }
        self.0.psc = None;
        self.0.blink_scale = 1.0;
    }
    /// Sleepy eyes that stay round: lower and narrower corners instead of a lid cutting them flat.
    fn squint(&mut self, k: f32) {
        self.mix(F::Eh, 38.0, k);
        self.mix(F::Er, 19.0, k);
    }
    fn soft_smile(&mut self, k: f32) {
        self.set(F::Merry, k);
        self.mix(F::Ew, SOFT_SMILE_WIDTH, k);
    }
    /// The smile comes, stays a while and leaves, with one blink before and one after.
    fn content(&mut self, q: f32) {
        let k = hold(q, 0.8, 4.8, 0.7);
        self.soft_smile(k);
        self.add(F::Gy, 3.0 * k);
        self.set(F::Rot, 0.03 * k * sin((q - 0.8) * PI * 0.5));
        self.blink(dip(q, 0.4, 0.22).max(dip(q, 5.8, 0.22)));
    }
    fn wink_right(&mut self) {
        for (key, value) in [
            (F::LnR, 1.0),
            (F::Ew, 70.0),
            (F::Eh, 60.0),
            (F::Er, 29.0),
            (F::LbL, 0.2),
            (F::Rot, 0.06),
            (F::Gy, 3.0),
        ] {
            self.set(key, value);
        }
    }
}

fn cruise(x: &mut Pose<'_>, q: f32, pick: Variation) {
    match pick {
        Variation::A => {
            // two quiet looks along the horizon
            x.gaze(
                -18.0 * hold(q, 0.8, 3.0, 0.7) + 18.0 * hold(q, 3.0, 5.4, 0.7),
                -4.0 * hold(q, 0.8, 5.4, 0.7),
            );
            x.0.scan_gaze = false;
            x.0.slow_gaze = true;
        }
        Variation::B => {
            let (l, r) = (hold(q, 0.8, 2.8, 0.5), hold(q, 3.2, 5.2, 0.5));
            x.gaze(7.0 * (r - l), 0.0);
            x.set(F::Rot, 0.085 * (r - l));
            x.blink(dip(q, 5.8, 0.2).max(dip(q, 6.12, 0.2)));
        }
        _ => {
            // near road, then far ahead
            let (near, far) = (hold(q, 0.8, 2.8, 0.5), hold(q, 2.8, 5.2, 0.5));
            x.gaze(0.0, 12.0 * near - 12.0 * far);
            x.mix(F::Eh, 62.0, near);
            x.mix(F::Eh, 88.0, far);
            x.blink(dip(q, 2.7, 0.22).max(dip(q, 5.8, 0.6)));
        }
    }
}

fn lead(x: &mut Pose<'_>, q: f32, pick: Variation) {
    match pick {
        Variation::A => {
            // drifts with the car ahead
            let k = hold(q, 0.6, 6.6, 0.8);
            x.set(F::Gx, 14.0 * k * sin((q - 0.6) * PI * 2.0 / 3.0));
            x.0.scan_gaze = false;
            x.0.slow_gaze = true;
        }
        Variation::B => {
            let k = hold(q, 1.0, 4.0, 0.5);
            x.set(F::Gx, 8.0 * k);
            x.set(F::Rot, 0.1 * k);
            x.mix(F::Eh, 84.0, k);
            x.blink(dip(q, 2.3, 0.2).max(dip(q, 2.62, 0.2)));
        }
        _ => {
            // car ahead → own lane → car ahead
            let down = hold(q, 1.0, 2.6, 0.4) + hold(q, 4.2, 5.4, 0.4);
            x.set(F::Gx, 0.0);
            x.add(F::Gy, 20.0 * down);
            x.mix(F::Eh, 62.0, down);
            x.blink(dip(q, 0.95, 0.24).max(dip(q, 6.0, 0.5)));
        }
    }
}

fn stop(x: &mut Pose<'_>, q: f32, pick: Variation) {
    match pick {
        Variation::A => {
            x.gaze(
                -24.0 * hold(q, 0.8, 2.9, 0.5) + 24.0 * hold(q, 2.9, 5.2, 0.5),
                2.0,
            );
            x.0.slow_gaze = false;
        }
        Variation::B => {
            // one long breath out, then refreshed
            let (sink, fresh) = (hold(q, 0.8, 3.8, 1.0), hold(q, 3.8, 5.6, 0.4));
            x.squint(sink);
            x.set(F::Gy, 2.0 + 9.0 * sink - 5.0 * fresh);
            x.mix(F::Eh, 88.0, fresh);
            x.blink(dip(q, 5.7, 0.2));
        }
        _ => {
            let k = hold(q, 0.8, 5.0, 0.6);
            x.set(F::Rot, 0.12 * k);
            x.set(F::Gx, 9.0 * k);
            x.blink(
                dip(q, 2.2, 0.2)
                    .max(dip(q, 2.52, 0.2))
                    .max(dip(q, 5.6, 0.22)),
            );
        }
    }
}

fn brake_hold(x: &mut Pose<'_>, q: f32, pick: Variation) {
    match pick {
        Variation::A => x.blink(dip(q, 1.0, 0.9).max(dip(q, 3.2, 0.9))),
        Variation::B => {
            x.content(q);
        }
        _ => {
            // blink, look aside, blink, come back
            let k = if (1.1..3.6).contains(&q) { 1.0 } else { 0.0 };
            x.set(F::Gx, 24.0 * k);
            x.set(F::Rot, 0.05 * k);
            x.0.slow_gaze = false;
            x.blink(dip(q, 1.0, 0.24).max(dip(q, 3.5, 0.24)));
        }
    }
}

fn ready(x: &mut Pose<'_>, q: f32, pick: Variation) {
    match pick {
        Variation::A => {
            // one slow circle
            let k = hold(q, 0.6, 6.0, 0.8);
            let a = (q - 0.6) / 5.4 * 2.0 * PI;
            x.gaze(18.0 * k * sin(a), -10.0 * k * crate::math::cos(a));
            x.0.slow_gaze = true;
        }
        Variation::B => {
            let k = hold(q, 0.6, 4.6, 0.8);
            x.gaze(0.0, 8.0 * k);
            x.squint(0.85 * k);
            x.blink(dip(q, 2.0, 0.8).max(dip(q, 5.2, 0.2)).max(dip(q, 5.5, 0.2)));
        }
        _ => {
            let (l, r) = (hold(q, 0.8, 2.6, 0.4), hold(q, 2.9, 4.9, 0.4));
            x.gaze(6.0 * (r - l), -4.0 * (l + r));
            x.set(F::Rot, 0.12 * (r - l));
            x.mix(F::Eh, 86.0, l + r);
            x.blink(dip(q, 5.4, 0.22));
        }
    }
}

fn go(x: &mut Pose<'_>, t: f32, pick: Variation) {
    match pick {
        Variation::A => {
            x.set(
                F::Gy,
                26.0 * dip(t, 0.0, 0.6) - 5.0 * hold(t, 0.6, 1.2, 0.2),
            );
        }
        Variation::B => {
            x.blink(dip(t, 0.05, 0.28));
            if (0.2..1.0).contains(&t) {
                x.set(F::Eh, 92.0);
                x.set(F::Ew, 60.0);
                x.set(F::Gy, -5.0);
            }
        }
        _ => {
            x.set(
                F::Gx,
                if t < 0.42 {
                    -20.0
                } else if t < 0.84 {
                    20.0
                } else {
                    0.0
                },
            );
        }
    }
}

/// Keep the time-of-day icon while changing the eyes.
fn greeting(x: &mut Pose<'_>, t: f32, pick: Variation) {
    x.neutral();
    match pick {
        Variation::A => {
            if (0.3..2.05).contains(&t) {
                let nod = dip(t, 0.45, 0.5).max(dip(t, 1.05, 0.5));
                x.soft_smile(1.0);
                x.set(F::Gy, 16.0 * nod);
                x.0.props[p::BLUSH] = 0.5;
            }
        }
        Variation::B => {
            if t < 0.6 {
                x.set(F::Ew, 70.0);
                x.set(F::Eh, 88.0);
                x.set(F::Er, 35.0);
                x.set(F::Gy, -3.0);
            } else if t < 1.75 {
                x.wink_right();
                x.0.props[p::BLUSH] = 0.5;
                x.0.props[p::SPARK] = 0.8;
            }
        }
        _ => {
            if t < 2.0 {
                let dir = if t < 1.0 { -1.0 } else { 1.0 };
                x.set(F::Rot, 0.14 * dir);
                x.set(F::Gx, 8.0 * dir);
                x.soft_smile(1.0);
                x.0.props[p::BLUSH] = 0.5;
            }
        }
    }
}

fn gaze_match(x: &mut Pose<'_>, t: f32, dir: f32, pick: Variation) {
    x.neutral();
    match pick {
        Variation::A => {
            if t < 1.6 {
                x.gaze(26.0 * dir, 14.0 * dip(t, 0.4, 0.6));
                x.soft_smile(ease((t - 0.3) / 0.3));
            }
        }
        Variation::B => {
            // look, look away, look again and smile
            if t < 0.5 {
                x.set(F::Gx, 26.0 * dir);
            } else if (0.85..1.7).contains(&t) {
                x.set(F::Gx, 26.0 * dir);
                x.set(F::LidB, 0.8);
                x.set(F::Ew, 68.0);
                x.0.props[p::BLUSH] = 0.5;
            }
        }
        _ => {
            if t < 1.7 {
                x.gaze(26.0 * dir, -2.0);
                x.set(F::Eh, 86.0);
                x.set(F::Er, 34.0);
            }
            x.blink(dip(t, 0.5, 0.75));
        }
    }
}

/// Falls asleep another way; the bubbles still start at the same second.
fn doze(o: &mut Targets, t: f32, pick: Variation, asleep: bool) {
    let Some(d) = o.sleep.as_mut() else { return };
    // Once asleep only adjust the lean or breathing. Never reopen the eyes or restart Zzz.
    if asleep {
        let k = hold(t, 0.0, IDLE_SECS, 2.0);
        match pick {
            Variation::A => d.roll -= 8.0_f32.to_radians() * k,
            Variation::B => d.pitch += 0.25 * dip(t, 1.0, 3.0),
            _ => d.breath *= 1.0 + 0.7 * k,
        }
        return;
    }
    let base = *d;
    let breath = d.breath;
    match pick {
        Variation::A => {
            // the other side, without nods: one long lean
            let lean = ease((t - 4.5) / 6.0);
            d.closure = if t < 2.6 {
                0.6 * ease(t / 1.4)
            } else {
                0.6 + 0.4 * ease((t - 2.6) / 2.4)
            };
            d.pitch = lean;
            d.roll = -(4.5 * lean).to_radians();
        }
        Variation::B => {
            // one deep nod, startled half awake, then gone
            let nod = ease((t - 4.0) / 1.2) - ease((t - 5.4) / 0.35);
            let lean = ease((t - 9.2) / 2.6);
            d.closure = ease(t / 2.4) - 0.75 * ease((t - 5.4) / 0.25)
                + 0.45 * ease((t - 6.4) / 1.0)
                + 0.3 * ease((t - 8.0) / 1.2);
            d.pitch = 1.25 * nod + lean;
            d.roll = (3.5 * lean).to_radians();
        }
        _ => {
            // straight down, deep even breaths
            let lean = ease((t - 2.2) / 3.0);
            d.closure = ease(t / 2.2);
            d.pitch = 0.55 * lean;
            d.roll = 0.0;
            d.breath = 1.7 * breath;
        }
    }
    let settle = ease((t - 12.0) / (ENTRY_SECS - 12.0));
    d.pitch += (base.pitch - d.pitch) * settle;
    d.roll += (base.roll - d.roll) * settle;
    d.breath += (base.breath - d.breath) * settle;
    d.entering = t < 0.4 && pick != Variation::A;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_has_its_own_reproducible_non_repeating_draws() {
        let mut a = Schedule::default();
        a.seed(4321);
        for kind in [
            Kind::Cruise,
            Kind::Lead,
            Kind::Stop,
            Kind::Hold,
            Kind::Doze,
            Kind::Ready,
            Kind::Greeting,
            Kind::Gaze,
            Kind::Go,
        ] {
            let mut b = a;
            let mut last = None;
            let mut seen = vec![false; kind.picks().len()];
            for _ in 0..256 {
                let pick = a.choose(kind);
                b.choose(if kind == Kind::Greeting {
                    Kind::Go
                } else {
                    Kind::Greeting
                });
                assert_eq!(pick, b.choose(kind));
                assert_ne!(Some(pick), last, "{kind:?}");
                last = Some(pick);
                seen[pick as usize] = true;
            }
            assert!(seen.iter().all(|s| *s), "{kind:?} {seen:?}");
        }
    }
}
