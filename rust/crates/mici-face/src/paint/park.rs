//! Shifting into P, acted by the everyday 66×78 eyes: they click together, turn into one round `P`,
//! the `P` drops to its place below, the eyes spring apart as a glad `> <`, and one blink brings the
//! everyday eyes back.
use super::{ArrowPoint, STROKE};
use crate::math::{clamp, cos, ease, exp, lerp, sin};
use std::f32::consts::PI;

/// The eyes touch and the letter takes over.
const LOCK: f32 = 0.42;
/// The letter is finished.
const FORMED: f32 = LOCK + 0.24;
const DROP: f32 = 1.10;
const LAND: f32 = 1.42;
/// The eyes come back while the `P` lands.
const OPEN: f32 = 1.34;
/// `> <` closes into one line each, and the everyday eyes open from it.
const SHUT: f32 = 2.24;
const REOPEN: f32 = 2.46;
/// The `P` leaves.
const LEAVE: f32 = 2.62;
pub const SECS: f32 = 3.0;
/// A cancelled motion runs back this much faster while the `P` is still in the middle.
const REWIND: f32 = 2.6;
/// How long the eyes need to come back once the `P` has dropped.
const RECOVER: f32 = 0.28;

/// Where the `P` rests and how tall it is there.
const BADGE_Y: f32 = 204.0;
const BADGE: f32 = 42.0;
/// Its height in the middle, before it drops.
const TALL: f32 = 96.0;

/// Distance of each eye from the middle, and half its outline with the stroke, when they touch.
const TOUCH: f32 = 36.0;

/// The running motion. The rig owns it, so that a scene that ends early still ends cleanly.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParkIn {
    on: bool,
    t: f32,
    /// Share of the way back to the everyday eyes after a cancel.
    back: f32,
}

/// One eye, relative to its everyday place and size.
#[derive(Clone, Copy, Debug)]
pub struct EyePose {
    /// Outwards from the middle, px.
    pub out: f32,
    pub dy: f32,
    pub sx: f32,
    pub sy: f32,
    /// 0 at its own place, 1 beside the middle (`near` px away from it).
    pub pull: f32,
    pub near: f32,
    /// 0 the everyday outline, 1 a capsule: the shape both bands of the letter start from.
    round: f32,
    /// 0 an eye, 1 one half of `> <`.
    glad: f32,
    /// 1 closed, whatever the eye was before.
    shut: f32,
}

const REST: EyePose = EyePose {
    out: 0.0,
    dy: 0.0,
    sx: 1.0,
    sy: 1.0,
    pull: 0.0,
    near: TOUCH,
    round: 0.0,
    glad: 0.0,
    shut: 0.0,
};

fn at(t: f32, from: f32, secs: f32) -> f32 {
    clamp((t - from) / secs, 0.0, 1.0)
}

/// Fast start, long soft landing.
fn snap(q: f32) -> f32 {
    (1.0 - exp(-7.0 * q)) / (1.0 - exp(-7.0))
}

/// 0 → 1 with a damped overshoot; `t` in seconds.
fn spring(t: f32, damp: f32, freq: f32) -> f32 {
    if t <= 0.0 {
        0.0
    } else {
        1.0 - exp(-damp * t) * cos(freq * t)
    }
}

/// A ringing that starts and ends at 0.
fn ring(t: f32, damp: f32, freq: f32) -> f32 {
    if t <= 0.0 {
        0.0
    } else {
        exp(-damp * t) * sin(freq * t)
    }
}

impl ParkIn {
    pub fn on(&self) -> bool {
        self.on
    }

    /// `age` is the scene's own clock while it plays. Without it a motion that has begun finds its way
    /// back: the letter turns into the eyes again, or the eyes return once it has left the middle.
    pub fn step(&mut self, dt: f32, age: Option<f32>) {
        if let Some(t) = age.filter(|t| t.is_finite()) {
            *self = Self {
                on: (0.0..SECS).contains(&t),
                t,
                back: 0.0,
            };
        } else if self.on && self.t < DROP {
            self.t = self.t.min(FORMED) - REWIND * dt;
            self.on = self.t > 0.0;
        } else if self.on {
            self.back += dt / RECOVER;
            self.on = self.back < 1.0;
        }
    }

    /// How much of the eye outline is this module's.
    pub fn weight(&self) -> f32 {
        let own = ease(at(self.t, 0.0, 0.08)) * (1.0 - ease(at(self.t, SECS - 0.18, 0.18)));
        own * (1.0 - ease(at(self.back, 0.5, 0.5)))
    }

    /// Nothing while the letter is all there is.
    pub fn eye(&self) -> Option<EyePose> {
        let t = self.t;
        let mut e = if t < LOCK {
            // out a little, then two clicks inwards
            let wind = ease(at(t, 0.0, 0.10)) * (1.0 - ease(at(t, 0.10, 0.06)));
            let (first, second) = (snap(at(t, 0.10, 0.12)), snap(at(t, 0.27, 0.12)));
            let click = ring(t - 0.12, 22.0, 34.0) + 1.3 * ring(t - 0.28, 24.0, 38.0);
            let click = click * (1.0 - ease(at(t, LOCK - 0.06, 0.06)));
            EyePose {
                out: 7.0 * wind,
                pull: 0.6 * first + 0.4 * second,
                sx: 1.0 + 0.04 * wind - 0.13 * click,
                sy: 1.0 - 0.04 * wind + 0.10 * click,
                round: ease(at(t, 0.27, LOCK - 0.27)),
                ..REST
            }
        } else if t < OPEN {
            if self.back <= 0.0 {
                return None;
            }
            EyePose {
                pull: 1.0,
                near: 10.0,
                sx: 0.0,
                sy: 0.0,
                ..REST
            }
        } else {
            let q = t - OPEN;
            let hop = |from: f32, secs: f32| {
                let q = at(t, from, secs);
                4.0 * q * (1.0 - q)
            };
            let grow = spring(q, 11.0, 17.0);
            let give = 0.10 * ring(q, 9.0, 20.0) - 0.07 * ring(t - REOPEN - 0.14, 11.0, 19.0);
            let shut = ease(at(t, SHUT, 0.14)) * (1.0 - ease(at(t, REOPEN, 0.24)));
            EyePose {
                pull: 1.0 - spring(q, 10.0, 14.0),
                near: 10.0,
                dy: 5.0 * shut - 8.0 * hop(OPEN + 0.34, 0.26) - 5.0 * hop(OPEN + 0.60, 0.22),
                sx: grow * (1.0 + give),
                sy: grow * (1.0 - give),
                glad: if t < REOPEN { 1.0 } else { 0.0 },
                shut,
                ..REST
            }
        };
        let back = ease(self.back);
        for (v, to) in [
            (&mut e.dy, 0.0),
            (&mut e.sx, 1.0),
            (&mut e.sy, 1.0),
            (&mut e.pull, 0.0),
            (&mut e.glad, 0.0),
            (&mut e.shut, 0.0),
        ] {
            *v = lerp(*v, to, back);
        }
        Some(e)
    }

    /// The letter this frame, or nothing.
    pub fn letter(&self, x: f32, eye_y: f32) -> Option<Letter> {
        let t = self.t;
        if t < LOCK {
            return None;
        }
        let form = ease(at(t, LOCK, FORMED - LOCK));
        // falls, lands flat on its foot and settles
        let fall = at(t, DROP, LAND - DROP);
        let hit = t - LAND;
        let squash = if hit < 0.0 {
            0.12 * ring(t - FORMED + 0.06, 12.0, 24.0) - 0.14 * fall * fall
        } else {
            exp(-10.0 * hit) * (0.30 * sin(19.0 * hit) - 0.14 * cos(19.0 * hit))
        };
        // swells a touch and is drawn into a point: nothing fades
        let gone = 1.0 + 0.10 * sin(PI * at(t, LEAVE, 0.12)) - snap(at(t, LEAVE + 0.10, 0.22));
        let size = lerp(TALL, BADGE, ease(fall)) * gone * (1.0 - ease(self.back / 0.6));
        if size < 1.0 {
            return None;
        }
        // thins out ahead of the bend, so the inside of the bowl never folds
        let half = lerp(TOUCH, 0.115 * size, ease(at(form, 0.0, 0.62)))
            .min(0.88 * curl_radius(form, size));
        let grow = (0.45 * half).min(STROKE);
        Some(Letter {
            x,
            // a squashed letter keeps its foot on the ground
            y: lerp(eye_y, BADGE_Y, fall * fall) + 0.5 * size * squash,
            kx: size * (1.0 + squash),
            ky: size * (1.0 - squash),
            half: half - grow,
            grow,
            form,
        })
    }
}

/// Half the width, half the height and the stroke of one half of `> <`, before the eye's own stroke.
const GLAD: (f32, f32, f32) = (19.0, 26.0, 3.6);

/// Left and right edge of a `>` at height `y`: the furthest reach of a round pen along its two arms.
fn glad_edges(y: f32) -> (f32, f32) {
    const STEPS: usize = 24;
    let (hx, hy, r) = GLAD;
    // the tip is a small arc, not a corner
    let soft = |u: f32| ((u * u + 0.02).sqrt() - 0.02_f32.sqrt()) / (1.02_f32.sqrt() - 0.02_f32.sqrt());
    let (lo, hi) = ((y - r).max(-hy), (y + r).min(hy));
    (0..=STEPS).fold((f32::MAX, f32::MIN), |(left, right), i| {
        let py = lerp(lo, hi, i as f32 / STEPS as f32);
        let px = hx * (1.0 - 2.0 * soft((py / hy).abs()));
        let reach = (r * r - (y - py) * (y - py)).max(0.0).sqrt();
        (left.min(px - reach), right.max(px + reach))
    })
}

impl EyePose {
    #[cfg(test)]
    pub fn is_glad(&self) -> bool {
        self.glad > 0.0 || self.shut > 0.0
    }

    /// Sample `i` of `n` of the outline of the eye on side `d`, for a 66×78 eye around (0, 0). Every
    /// shape is a left and a right edge over the same heights, so any blend of them stays simple.
    pub fn outline(&self, i: usize, n: usize, d: f32) -> ArrowPoint {
        let th = -PI + 2.0 * PI * (i as f32 + 0.5) / n as f32;
        let (v, right) = (sin(th), cos(th) > 0.0);
        let power = |x: f32, n: f32| f64::from(x.max(0.0)).powf(f64::from(n)) as f32;
        let eye = 33.0 * power(1.0 - power(v.abs(), 3.3), 1.0 / 3.3);
        let over = (39.0 * v.abs() - 6.0).max(0.0);
        let capsule = (33.0 * 33.0 - over * over).max(0.0).sqrt();
        let x = lerp(eye, capsule, self.round) * if right { 1.0 } else { -1.0 };
        let y = 39.0 * v;
        // a closed lid sags a little in the middle
        let line = |(x, y): ArrowPoint| {
            let side = |v: f32| power(v.abs(), 0.6) * if v < 0.0 { -1.0 } else { 1.0 };
            let (lx, ly) = (side(cos(th)), side(v));
            let sag = 6.0 * (0.5 - lx * lx);
            (lerp(x, 33.0 * lx, self.shut), lerp(y, 4.5 * ly + sag, self.shut))
        };
        if self.glad <= 0.0 {
            return line((x, y));
        }
        let gy = (GLAD.1 + GLAD.2) * v;
        let (l, r) = glad_edges(gy);
        // the tips point at each other
        let gx = match (d < 0.0, right) {
            (true, true) => r,
            (true, false) => l,
            (false, true) => -l,
            (false, false) => -r,
        };
        line((lerp(x, gx, self.glad), lerp(y, gy, self.glad)))
    }
}

/// The `P` as one outline, drawn by the eyes' own mesh: same light, same glow.
#[derive(Clone, Copy, Debug)]
pub struct Letter {
    pub x: f32,
    pub y: f32,
    pub kx: f32,
    pub ky: f32,
    half: f32,
    pub grow: f32,
    form: f32,
}

const CAP: usize = 8;
const STEM_STEPS: usize = 12;
const BOWL_STEPS: usize = 30;
/// Points of the stem's band; the bowl's follow.
#[cfg(test)]
pub const STEM_POINTS: usize = 2 * (CAP + 1) + 2 * (STEM_STEPS - 1) + 3;

/// The bowl of a unit-high `P`: its radius, the straight run above and below it, where it starts.
const BOWL_R: f32 = 0.23;
const BOWL_FLAT: f32 = 0.27;
const BOWL_START: ArrowPoint = (-0.22, -0.395);
const BOWL_LEN: f32 = 2.0 * BOWL_FLAT + PI * BOWL_R;

/// Tightest radius of the bowl's middle line while it still curls up from an eye.
fn curl_radius(form: f32, size: f32) -> f32 {
    let len = lerp(12.0, BOWL_LEN * size, form);
    len * BOWL_R / BOWL_LEN / form.max(1e-3)
}

impl Letter {
    /// Each eye is a short thick stroke: the left one becomes the stem, the right one curls up into the
    /// bowl. Both run the same way round, so where they overlap they stay filled.
    pub fn outline(&self, out: &mut Vec<ArrowPoint>) {
        let size = (self.kx + self.ky) * 0.5;
        let (sx, sy) = (self.kx / size, self.ky / size);
        // from an eye beside the middle to its place in the letter
        let place = |eye: ArrowPoint, p: ArrowPoint| {
            (
                lerp(eye.0, p.0 * size, self.form),
                lerp(eye.1, p.1 * size, self.form),
            )
        };
        let put = |p: ArrowPoint, dir: ArrowPoint| {
            let (dx, dy) = (dir.0 * sx, dir.1 * sy);
            let len = (dx * dx + dy * dy).sqrt().max(1e-4);
            (
                (self.x + p.0 * sx, self.y + p.1 * sy),
                (dx / len, dy / len),
            )
        };
        let stem: [_; STEM_STEPS + 1] = std::array::from_fn(|i| {
            let u = i as f32 / STEM_STEPS as f32;
            let p = place((-TOUCH, lerp(-6.0, 6.0, u)), (-0.22, lerp(-0.385, 0.385, u)));
            put(p, (0.0, 1.0))
        });
        // Blending directions, not points: the line only ever bends one way, so it cannot fold.
        let step = lerp(12.0, BOWL_LEN * size, self.form) / BOWL_STEPS as f32;
        let dir = |u: f32| {
            let turned = clamp((u * BOWL_LEN - BOWL_FLAT) / (PI * BOWL_R), 0.0, 1.0);
            let th = lerp(PI * 0.5, PI * turned, self.form);
            (cos(th), sin(th))
        };
        let mut at = place((TOUCH, -6.0), BOWL_START);
        let bowl: [_; BOWL_STEPS + 1] = std::array::from_fn(|i| {
            let u = i as f32 / BOWL_STEPS as f32;
            let point = put(at, dir(u));
            let d = dir(u + 0.5 / BOWL_STEPS as f32);
            at = (at.0 + step * d.0, at.1 + step * d.1);
            point
        });
        self.band(out, &stem);
        self.band(out, &bowl);
    }

    fn band(&self, out: &mut Vec<ArrowPoint>, line: &[(ArrowPoint, ArrowPoint)]) {
        let (Some(&first), Some(&last)) = (line.first(), line.last()) else {
            return;
        };
        let mut put = |((x, y), (tx, ty)): (ArrowPoint, ArrowPoint), th: f32| {
            let (c, s) = (self.half * cos(th), self.half * sin(th));
            out.push((x - tx * c + ty * s, y - ty * c - tx * s));
        };
        let inner = line.get(1..line.len() - 1).unwrap_or_default();
        // the start cap, one edge, the end cap and the other edge back; the doubled first point keeps
        // the mesh's smoothing from cutting the corner where the two bands are joined
        put(first, -PI * 0.5);
        for i in 0..=CAP {
            put(first, PI * (i as f32 / CAP as f32 - 0.5));
        }
        for &at in inner {
            put(at, PI * 0.5);
        }
        for i in 0..=CAP {
            put(last, PI * (i as f32 / CAP as f32 + 0.5));
        }
        for &at in inner.iter().rev() {
            put(at, -PI * 0.5);
        }
        put(first, -PI * 0.5);
        put(first, -PI * 0.5);
    }
}
