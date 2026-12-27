//! Shifting into P, acted by the everyday 66×78 eyes as one throw of energy: they lean out, rush into
//! each other and melt into one round core, the core bursts into a `P`, the `P` drops, and its landing
//! knocks the eyes open as a glad `> <`. One quick blink brings the everyday eyes back while the `P`
//! falls out of the picture. Every part starts with the speed the one before it ends with.
use super::{ArrowPoint, STROKE};
use crate::math::{clamp, cos, ease, exp, lerp, sin};
use std::f32::consts::PI;

/// The eyes have leaned out and start to rush in.
const WIND: f32 = 0.08;
/// They are one round core; the letter bursts out of it.
const MEET: f32 = 0.21;
/// The `P` is at the top of its throw.
const DROP: f32 = 0.50;
/// It hits the ground and the eyes snap open.
const LAND: f32 = 0.72;
/// The blink: `> <` folds shut, then the everyday eyes spring open.
const CLOSE: f32 = 1.50;
const SHUT: f32 = CLOSE + 0.08;
const REOPEN: f32 = SHUT + 0.015;
pub const SECS: f32 = 2.2;
/// A cancelled motion runs back this much faster while the `P` is still in the middle.
const REWIND: f32 = 2.2;
/// How long the eyes need to come back once the `P` has dropped.
const RECOVER: f32 = 0.28;

/// Where the `P` rests and how tall it is there.
const BADGE_Y: f32 = 204.0;
const BADGE: f32 = 42.0;
/// Its height in the middle, before it drops.
const TALL: f32 = 96.0;
/// Its stroke, as half the width over the height.
const WEIGHT: f32 = 0.118;
/// Below the screen, glow included.
const GONE_Y: f32 = 280.0;

/// Distance of each everyday eye from the middle.
const HOME: f32 = 64.0;
/// Radius of the core, without the stroke.
const CORE: f32 = 36.0;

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
    pub dy: f32,
    pub sx: f32,
    pub sy: f32,
    /// 0 at its own place, 1 at `near` px from the middle.
    pub pull: f32,
    pub near: f32,
    /// Exponent of the outline: 3.3 the everyday eye, 2 an ellipse.
    power: f32,
    /// 0 a flat closed line, 1 the open eye.
    lid: f32,
    /// With the lid shut: 0 the same flat line, 1 one half of `> <`.
    glad: f32,
}

const REST: EyePose = EyePose {
    dy: 0.0,
    sx: 1.0,
    sy: 1.0,
    pull: 0.0,
    near: HOME,
    power: 3.3,
    lid: 1.0,
    glad: 0.0,
};

fn at(t: f32, from: f32, secs: f32) -> f32 {
    clamp((t - from) / secs, 0.0, 1.0)
}

/// The speed graph of an animation tool: a cubic Bézier from (0, 0) to (1, 1) with two handles.
fn bezier(q: f32, a: ArrowPoint, b: ArrowPoint) -> f32 {
    let curve = |u: f32, a: f32, b: f32| {
        let v = 1.0 - u;
        3.0 * v * v * u * a + 3.0 * v * u * u * b + u * u * u
    };
    if q <= 0.0 || q >= 1.0 {
        return clamp(q, 0.0, 1.0);
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..18 {
        let mid = 0.5 * (lo + hi);
        if curve(mid, a.0, b.0) < q {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    curve(0.5 * (lo + hi), a.1, b.1)
}

/// Leaves slowly and arrives at full speed.
fn rush(q: f32) -> f32 {
    bezier(q, (0.55, 0.0), (0.85, 0.45))
}

/// Leaves at full speed and lands softly.
fn settle(q: f32) -> f32 {
    bezier(q, (0.16, 0.8), (0.3, 1.0))
}

/// 0 → 1 with a damped overshoot; `t` in seconds.
fn spring(t: f32, damp: f32, freq: f32) -> f32 {
    if t <= 0.0 {
        0.0
    } else {
        1.0 - exp(-damp * t) * cos(freq * t)
    }
}

/// A ringing that starts at 0 with a kick and dies out.
fn ring(t: f32, damp: f32, freq: f32) -> f32 {
    if t <= 0.0 {
        0.0
    } else {
        exp(-damp * t) * sin(freq * t)
    }
}

/// The two eyes on their way into each other.
#[derive(Clone, Copy, Debug)]
struct Pair {
    /// Of each centre from the middle.
    apart: f32,
    /// Half width and half height, without the stroke.
    a: f32,
    b: f32,
    power: f32,
}

impl Pair {
    fn at(t: f32) -> Self {
        let lean = bezier(at(t, 0.0, WIND), (0.3, 0.0), (0.4, 1.0));
        let q = at(t, WIND, MEET - WIND);
        // stretched along the way, round when they meet
        let fast = sin(PI * q);
        Self {
            apart: (HOME + 10.0 * lean) * (1.0 - rush(q)),
            a: lerp(33.0 - 2.5 * lean, CORE, q) + 4.0 * fast,
            b: lerp(39.0 + 1.5 * lean, CORE, q) - 4.0 * fast,
            power: lerp(3.3, 2.0, ease(q)),
        }
    }

    /// They touch, so one outline runs around both.
    fn merged(&self) -> bool {
        self.apart <= self.a
    }

    /// Half the height of that outline at `x`: the notch between the two fills up as they close in.
    fn height(&self, x: f32) -> f32 {
        let soft = 0.2 * self.apart;
        let d = (x * x + soft * soft).sqrt() - self.apart;
        let h = superellipse(d / self.a, self.power);
        let fill = 1.0 - self.apart / self.a;
        self.b * if d < 0.0 { lerp(h, 1.0, ease(fill)) } else { h }
    }
}

/// The unit superellipse: half its height at `x`.
fn superellipse(x: f32, n: f32) -> f32 {
    let power = |x: f32, n: f32| f64::from(x.max(0.0)).powf(f64::from(n)) as f32;
    power(1.0 - power(x.abs(), n), 1.0 / n)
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
            self.t -= REWIND * dt;
            self.on = self.t > 0.0;
        } else if self.on {
            self.back += dt / RECOVER;
            self.on = self.back < 1.0;
        }
    }

    /// How much of the eye outline is this module's.
    pub fn weight(&self) -> f32 {
        let own = ease(at(self.t, 0.0, WIND)) * (1.0 - ease(at(self.t, SECS - 0.18, 0.18)));
        own * (1.0 - ease(at(self.back, 0.5, 0.5)))
    }

    /// Nothing while the letter is all there is.
    pub fn eye(&self) -> Option<EyePose> {
        let t = self.t;
        let pull = ease(at(t, 0.0, WIND)) * (1.0 - ease(at(t, SECS - 0.3, 0.3)));
        let pull = pull * (1.0 - ease(self.back));
        if t < MEET {
            let pair = Pair::at(t);
            return (!pair.merged()).then_some(EyePose {
                sx: pair.a / 33.0,
                sy: pair.b / 39.0,
                pull,
                near: pair.apart,
                power: pair.power,
                ..REST
            });
        }
        // two thin lines draw themselves just ahead of the impact that knocks them open
        let grow = settle(at(t, LAND - 0.025, 0.05)).max(settle(at(self.back, 0.0, 0.25)));
        if grow <= 0.0 {
            return None;
        }
        // a cancel shuts whatever is open of the `> <` before the eyes open
        let glad = spring(t - LAND, 14.0, 23.0) * (1.0 - rush(at(t, CLOSE, SHUT - CLOSE)));
        let glad = glad * (1.0 - ease(at(self.back, 0.0, 0.35)));
        let lid = spring(t - REOPEN, 9.5, 12.5);
        let lid = lerp(lid, 1.0, ease(at(self.back, 0.35, 0.5)));
        let knock = 1.0 - ease(at(t, CLOSE, SECS - 0.2 - CLOSE));
        let dy = -12.0 * ring(t - LAND, 3.2, 13.0) * knock + 5.0 * (1.0 - glad.max(lid));
        Some(EyePose {
            dy: dy * (1.0 - ease(self.back)),
            // what an opening lid overshoots in height it takes from the width
            sx: grow * (1.0 - 0.5 * (lid - 1.0).max(0.0)),
            sy: grow,
            pull,
            lid,
            glad,
            ..REST
        })
    }

    /// Small sparks the landing throws off beside the eyes: place next to the middle, and size.
    pub fn sparks(&self) -> [(f32, f32, f32); 4] {
        let spark = |from: f32, x: f32, y: f32, size: f32| {
            let q = at(self.t, LAND + from, 0.42);
            let out = settle(q);
            let size = size * sin(PI * q.sqrt()).max(0.0) * (1.0 - ease(self.back / 0.4));
            (x * (0.86 + 0.14 * out), y * (0.7 + 0.3 * out), size)
        };
        [
            spark(0.03, -116.0, -36.0, 11.0),
            spark(0.03, 116.0, -36.0, 11.0),
            spark(0.09, -128.0, -10.0, 6.0),
            spark(0.09, 128.0, -10.0, 6.0),
        ]
    }

    /// The letter this frame, or nothing.
    pub fn letter(&self, x: f32, eye_y: f32) -> Option<Letter> {
        let t = self.t;
        let pair = Pair::at(t);
        if !pair.merged() {
            return None;
        }
        // the lift of the burst carries it to the top of its throw, from where it falls freely
        let lift = 14.0 * bezier(at(t, MEET + 0.04, DROP - MEET - 0.04), (0.35, 0.0), (0.45, 1.0));
        let fall = at(t, DROP, LAND - DROP);
        // ducks up, then drops out of the picture at its full size: nothing shrinks to a dot
        let duck = 6.0 * sin(PI * at(t, CLOSE, 0.15));
        let leave = rush(at(t, CLOSE + 0.07, 0.20)).max(rush(self.back / 0.8));
        let y = lerp(eye_y - lift, BADGE_Y, fall * fall) - duck;
        let y = lerp(y, GONE_Y, leave);
        if leave >= 1.0 {
            return None;
        }
        let burst = t - MEET;
        let hit = t - LAND;
        // > 0 wide, < 0 tall
        let squash = if hit < 0.0 {
            -0.15 * ring(burst, 13.0, 24.0) - 0.16 * fall * fall
        } else {
            exp(-10.0 * hit) * (0.32 * sin(20.0 * hit) - 0.16 * cos(20.0 * hit)) - 0.12 * leave
        };
        let size = lerp(TALL, BADGE, bezier(at(t, DROP - 0.06, LAND - DROP + 0.06), (0.4, 0.0), (0.7, 1.0)));
        let bones = size * spring(burst, 14.8, 22.0);
        let slim = bezier(at(burst, 0.0, 0.13), (0.2, 0.3), (0.4, 1.0));
        let half = lerp(CORE + STROKE, WEIGHT * bones.max(1.0), slim);
        let grow = (0.45 * half).min(STROKE);
        Some(Letter {
            x,
            // a squashed letter keeps its foot on the ground
            y: y + 0.5 * size * squash * fall,
            stretch: (1.0 + squash, 1.0 - squash),
            bones,
            half: half - grow,
            grow,
            pair: (burst < 0.0).then_some(pair),
        })
    }
}

/// Half the width, half the height and the stroke of one half of `> <`, before the eye's own stroke.
const GLAD: (f32, f32, f32) = (19.0, 26.0, 3.6);

/// Left and right edge of a `>` of half size (`hx`, `hy`) at height `y`: the furthest reach of a round
/// pen along its two arms. Flat (`hy` = 0) it is a line with round ends.
fn glad_edges(y: f32, hx: f32, hy: f32) -> (f32, f32) {
    const STEPS: usize = 48;
    let r = GLAD.2;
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
    /// How far the arms of `> <` are open.
    pub fn arms(&self) -> f32 {
        if self.lid > 0.0 { 0.0 } else { self.glad }
    }

    /// Sample `i` of `n` of the outline of the eye on side `d`, for a 66×78 eye around (0, 0). Every
    /// shape is a left and a right edge over the same heights, so none of them can fold. `> <` and the
    /// everyday eye never blend: the arms fold into a flat line, and the lids part from that line.
    pub fn outline(&self, i: usize, n: usize, d: f32) -> ArrowPoint {
        let th = -PI + 2.0 * PI * (i as f32 + 0.5) / n as f32;
        let (v, right) = (sin(th), cos(th) > 0.0);
        let side = if right { 1.0 } else { -1.0 };
        let r = GLAD.2;
        let flat = 33.0 - r;
        if self.lid > 0.0 {
            let line = flat + r * (1.0 - v * v).max(0.0).sqrt();
            let eye = 33.0 * superellipse(v, self.power);
            return (
                side * lerp(line, eye, self.lid.min(1.0)),
                v * lerp(r, 39.0, self.lid),
            );
        }
        let hy = (GLAD.1 * self.glad).max(1e-3);
        let y = (hy + r) * v;
        let (left, tip) = glad_edges(y, lerp(flat, GLAD.0, self.glad), hy);
        // the tips point at each other
        let x = match (d < 0.0, right) {
            (true, true) => tip,
            (true, false) => left,
            (false, true) => -left,
            (false, false) => -tip,
        };
        (x, y)
    }
}

/// The `P` as one outline, drawn by the eyes' own mesh: same light, same glow.
#[derive(Clone, Copy, Debug)]
pub struct Letter {
    pub x: f32,
    pub y: f32,
    stretch: ArrowPoint,
    /// Height of the middle line of its strokes; 0 leaves one round dot of the stroke's own width.
    bones: f32,
    half: f32,
    pub grow: f32,
    /// The two eyes, as long as they are still melting together.
    pair: Option<Pair>,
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

/// Samples of each edge while the eyes melt together.
const PAIR_STEPS: usize = 40;
#[cfg(test)]
pub const PAIR_POINTS: usize = 2 * (PAIR_STEPS + 1);

impl Letter {
    /// Width and height, for the light on it.
    pub fn size(&self) -> ArrowPoint {
        let (w, h) = match self.pair {
            Some(pair) => (2.0 * (pair.apart + pair.a), 2.0 * pair.b),
            None => (0.5 * self.bones + 2.0 * self.half, 0.78 * self.bones + 2.0 * self.half),
        };
        (w * self.stretch.0, h * self.stretch.1)
    }

    /// One outline around both eyes until they are one round core. From there a thick `P` grows out of
    /// it: a stem and a bowl, both running the same way round, so where they overlap they stay filled.
    pub fn outline(&self, out: &mut Vec<ArrowPoint>) {
        if let Some(pair) = self.pair {
            let edge = |i: usize, side: f32| {
                let x = -(pair.apart + pair.a) * cos(PI * i as f32 / PAIR_STEPS as f32);
                (self.x + x, self.y + side * pair.height(x))
            };
            out.extend((0..=PAIR_STEPS).map(|i| edge(i, -1.0)));
            out.extend((0..=PAIR_STEPS).rev().map(|i| edge(i, 1.0)));
            return;
        }
        let stem: [_; STEM_STEPS + 1] = std::array::from_fn(|i| {
            let u = i as f32 / STEM_STEPS as f32;
            ((-0.22, lerp(-0.385, 0.385, u)), (0.0, 1.0))
        });
        let (x0, y0) = BOWL_START;
        let bowl: [_; BOWL_STEPS + 1] = std::array::from_fn(|i| {
            let along = i as f32 / BOWL_STEPS as f32 * BOWL_LEN;
            let th = PI * clamp((along - BOWL_FLAT) / (PI * BOWL_R), 0.0, 1.0);
            let flat = along.min(BOWL_FLAT) - (along - BOWL_LEN + BOWL_FLAT).max(0.0);
            let p = (x0 + flat + BOWL_R * sin(th), y0 + BOWL_R * (1.0 - cos(th)));
            (p, (cos(th), sin(th)))
        });
        self.band(out, &stem, self.half);
        // a stroke wider than the bowl closes its hole instead of folding through it
        self.band(out, &bowl, self.half.min(0.88 * BOWL_R * self.bones));
    }

    /// `inner` is the width of the stroke on the side the line bends to.
    fn band(&self, out: &mut Vec<ArrowPoint>, line: &[(ArrowPoint, ArrowPoint)], inner: f32) {
        let (Some(&first), Some(&last)) = (line.first(), line.last()) else {
            return;
        };
        let mut put = |((x, y), (tx, ty)): (ArrowPoint, ArrowPoint), th: f32| {
            let (c, s) = (cos(th), sin(th));
            let (c, s) = (self.half * c, if s > 0.0 { inner * s } else { self.half * s });
            let (x, y) = (self.bones * x - tx * c - ty * s, self.bones * y - ty * c + tx * s);
            out.push((self.x + x * self.stretch.0, self.y + y * self.stretch.1));
        };
        let inside = line.get(1..line.len() - 1).unwrap_or_default();
        // the start cap, one edge, the end cap and the other edge back; the doubled first point keeps
        // the mesh's smoothing from cutting the corner where the two bands are joined
        put(first, -PI * 0.5);
        for i in 0..=CAP {
            put(first, PI * (i as f32 / CAP as f32 - 0.5));
        }
        for &at in inside {
            put(at, PI * 0.5);
        }
        for i in 0..=CAP {
            put(last, PI * (i as f32 / CAP as f32 + 0.5));
        }
        for &at in inside.iter().rev() {
            put(at, -PI * 0.5);
        }
        put(first, -PI * 0.5);
        put(first, -PI * 0.5);
    }
}
