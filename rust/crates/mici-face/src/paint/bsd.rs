//! Blind-spot lines along the left and right screen edges: the same lines as before, but each side
//! grows out of the middle and shrinks back on its own clock, so one side never cuts the other.
//! Also the parts of the blind-spot looks that the eye springs do not carry: level lids, `?` and sweat.

use super::{Pen, H, W};
use crate::canvas::Error;
use crate::math::{clamp, cos, ease, lerp, sin};
use crate::rig::Rgb;
use std::f32::consts::PI;

const ENTER: f32 = 0.3;
const LEAVE: f32 = 0.24;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lines {
    /// Per side, 0 hidden → 1 full length, linear in time.
    pub level: [f32; 2],
    last_t: Option<f32>,
}

impl Lines {
    /// Advances both sides to time `t`. A time that is not finite, or goes back, counts as no time.
    pub fn update(&mut self, on: [bool; 2], t: f32) {
        let dt = match self.last_t {
            Some(last) if t.is_finite() => clamp(t - last, 0.0, 0.1),
            _ => 0.0,
        };
        if t.is_finite() {
            self.last_t = Some(t);
        }
        for (level, on) in self.level.iter_mut().zip(on) {
            *level = if on {
                (*level + dt / ENTER).min(1.0)
            } else {
                (*level - dt / LEAVE).max(0.0)
            };
        }
    }

    /// The drawn line of `side` (0 left): top, bottom and opacity.
    pub fn span(&self, side: usize) -> Option<(f32, f32, f32)> {
        let k = ease(*self.level.get(side)?);
        if k <= 0.004 {
            return None;
        }
        let half = (H / 2.0 - 24.0) * k;
        Some((H / 2.0 - half, H / 2.0 + half, k))
    }

    pub fn draw(&self, pen: &mut Pen<'_>, c: Rgb, t: f32) -> Result<(), Error> {
        let t = if t.is_finite() { t } else { 0.0 };
        let pul = 0.85 + 0.15 * sin(t * 2.0);
        for (side, bx) in [7.0, W - 7.0].into_iter().enumerate() {
            let Some((y0, y1, k)) = self.span(side) else {
                continue;
            };
            pen.line((bx, y0), (bx, y1), 16.0, c, pul * 0.25 * k)?;
            pen.line((bx, y0), (bx, y1), 10.0, c, pul * k)?;
        }
        Ok(())
    }
}

/// What a blind-spot look asks for on top of the pose.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mood {
    /// The watched side: -1 left, 1 right.
    pub side: f32,
    /// How far the level lids close, 0..1.
    pub lids: f32,
    pub question: bool,
    pub drop: bool,
}

/// The drawn mood: each part comes and goes on its own clock, so no look cuts another.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MoodClock {
    side: f32,
    lids: f32,
    question: f32,
    drop: f32,
    /// Seconds since the sweat formed, for its short slide.
    drop_age: f32,
    last_t: Option<f32>,
}

const LIDS_SECS: f32 = 0.5;
const SYMBOL_IN: f32 = 0.28;
const SYMBOL_OUT: f32 = 0.16;

/// A symbol's shape in its own pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Symbol {
    Hook,
    Dot,
    Drop,
}

/// A symbol beside an eye, relative to the eye's centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub symbol: Symbol,
    pub x: f32,
    pub y: f32,
    pub size: f32,
}

impl MoodClock {
    pub fn update(&mut self, want: Mood, t: f32) {
        let dt = match self.last_t {
            Some(last) if t.is_finite() => clamp(t - last, 0.0, 0.1),
            _ => 0.0,
        };
        if t.is_finite() {
            self.last_t = Some(t);
        }
        if self.lids == 0.0 && self.question == 0.0 {
            self.side = want.side;
        }
        // The other side waits until this one has let go.
        let same = want.side == self.side;
        let lids = if same { want.lids } else { 0.0 };
        let step = dt / LIDS_SECS;
        self.lids = if self.lids < lids {
            (self.lids + step).min(lids)
        } else {
            (self.lids - 2.0 * step).max(lids)
        };
        let toward = |level: f32, on: bool| {
            if on {
                (level + dt / SYMBOL_IN).min(1.0)
            } else {
                (level - dt / SYMBOL_OUT).max(0.0)
            }
        };
        self.question = toward(self.question, same && want.question);
        self.drop = toward(self.drop, want.drop);
        self.drop_age = if self.drop > 0.0 {
            self.drop_age + dt
        } else {
            0.0
        };
    }

    /// The level lids of the eye on side `eye` (-1 left, 1 right).
    pub(super) fn lids(&self, eye: f32) -> LevelLids {
        LevelLids {
            closed: self.lids,
            near: eye == self.side,
        }
    }

    /// The symbols beside the eye on side `eye`.
    pub(super) fn symbols(&self, eye: f32) -> [Option<Placed>; 2] {
        if self.question > 0.0 && eye == self.side {
            let (x, size) = (self.side * 78.0, 0.78 * pop(self.question));
            let at = |symbol, y| Some(Placed { symbol, x, y, size });
            return [
                at(Symbol::Hook, -30.0),
                at(Symbol::Dot, -30.0 + 46.0 * size),
            ];
        }
        if self.drop > 0.0 && eye > 0.0 {
            let y = lerp(-30.0, -10.0, ease((self.drop_age - 0.6) / 0.6));
            let size = 0.72 * pop(self.drop);
            return [
                Some(Placed {
                    symbol: Symbol::Drop,
                    x: 60.0,
                    y,
                    size,
                }),
                None,
            ];
        }
        [None; 2]
    }
}

/// 0 → 1 with a small overshoot.
fn pop(q: f32) -> f32 {
    let q = clamp(q, 0.0, 1.0) - 1.0;
    (1.0 + 2.4 * q * q * q + 1.4 * q * q).max(0.0)
}

/// Angle of sample `i` of `n`: the outline runs along the top edge left to right, then back below.
fn angle(i: usize, n: usize) -> f32 {
    -PI + 2.0 * PI * (i as f32 + 0.5) / n as f32
}

/// Straight lids that close on an eye of unchanged width, its corners staying round.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct LevelLids {
    pub closed: f32,
    /// The eye nearer the watched side stays a little wider open.
    pub near: bool,
}

impl LevelLids {
    /// How much this outline replaces the everyday one.
    pub fn weight(&self) -> f32 {
        ease(self.closed / 0.4)
    }

    /// Sample `i` of `n` around the centre of a 66×78 eye.
    pub fn point(&self, i: usize, n: usize) -> (f32, f32) {
        let th = angle(i, n);
        let (upper, lower) = if self.near {
            (0.36, 0.11)
        } else {
            (0.41, 0.14)
        };
        // a first look, then the stare
        let set = 0.5 * ease(2.0 * self.closed) + 0.5 * ease(2.0 * self.closed - 1.0);
        let (top, bottom) = (-39.0 + 78.0 * upper * set, 39.0 - 78.0 * lower * set);
        let (mid, half) = ((top + bottom) * 0.5, (bottom - top) * 0.5);
        let (c, s, r) = (cos(th), sin(th), 13.0);
        let root = |v: f32| v.signum() * v.abs().powf(2.0 / 3.3);
        let open = (33.0 * root(c), half * root(s));
        let lidded = (
            c.signum() * (33.0 - r) + r * c,
            s.signum() * (half - r) + r * s,
        );
        (
            lerp(open.0, lidded.0, set),
            mid + lerp(open.1, lidded.1, set),
        )
    }
}

impl Symbol {
    /// Sample `i` of `n` around the symbol's own centre.
    pub(super) fn point(self, i: usize, n: usize) -> (f32, f32) {
        let th = angle(i, n);
        let (c, s) = (cos(th), sin(th));
        match self {
            Self::Hook => hook_band(i, n),
            Self::Dot => (4.0 * c, 4.0 * s),
            // a round bead with a drawn-out tip
            Self::Drop if s > 0.0 => (11.0 * c, 11.0 * s),
            Self::Drop => (11.0 * c * (1.0 + 0.62 * s), 23.0 * s),
        }
    }
}

/// The `?` without its dot: a rounded band along an arc and its stem.
fn hook_band(i: usize, n: usize) -> (f32, f32) {
    const HALF: f32 = 3.4;
    const R: f32 = 17.0;
    const END: f32 = PI * 0.40;
    let spine = |s: f32| {
        let q = clamp((s + 1.0) * 0.5, -0.01, 1.01);
        if q < 0.72 {
            let an = lerp(-PI * 0.97, END, q / 0.72);
            return (R * cos(an), R * sin(an));
        }
        let s = (q - 0.72) / 0.28;
        let i = 1.0 - s;
        (
            i * i * R * cos(END),
            i * i * R * sin(END) + 2.0 * i * s * 19.0 + s * s * 30.0,
        )
    };
    let half = n / 2;
    let (u, edge) = if i < half {
        (i as f32 / (half - 1) as f32, 1.0)
    } else {
        ((n - 1 - i) as f32 / (half - 1) as f32, -1.0)
    };
    let s = -cos(u * PI);
    let (a, b) = (spine(s - 0.01), spine(s + 0.01));
    let (tx, ty) = (b.0 - a.0, b.1 - a.1);
    let len = (tx * tx + ty * ty).sqrt().max(1e-4);
    let w = edge * HALF * (1.0 - s.abs().powi(14)).max(0.0).sqrt();
    let p = spine(s);
    (p.0 + ty / len * w, p.1 - tx / len * w)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn run(lines: &mut Lines, t: &mut f32, on: [bool; 2], secs: f32) {
        let end = *t + secs;
        while *t < end {
            *t += DT;
            lines.update(on, *t);
        }
    }

    #[test]
    fn full_lines_are_equally_long_on_both_sides() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, true], 1.0);
        assert_eq!(lines.span(0), Some((24.0, 216.0, 1.0)));
        assert_eq!(lines.span(1), Some((24.0, 216.0, 1.0)));
    }

    #[test]
    fn one_side_opens_and_closes_while_the_other_holds() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, false], 1.0);
        let held = lines.span(0);
        let mut last = 0.0;
        let mut frames = 0;
        for on in [true, false] {
            for _ in 0..40 {
                run(&mut lines, &mut t, [true, on], DT);
                assert_eq!(lines.span(0), held, "left must not move");
                let len = lines.span(1).map_or(0.0, |(y0, y1, _)| y1 - y0);
                assert!((len - last).abs() < 22.0, "jump {last} → {len}");
                if len > 0.0 && last > 0.0 {
                    frames += 1;
                }
                last = len;
            }
        }
        assert!(frames > 20, "right should animate over several frames");
        assert!(lines.span(1).is_none());
        // Reversing midway continues from where it was.
        run(&mut lines, &mut t, [true, true], 0.12);
        let mid = lines.level[1];
        lines.update([true, false], t + DT);
        assert!((lines.level[1] - mid).abs() < 0.1);
    }

    #[test]
    fn times_that_are_not_finite_or_go_back_stay_still() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, false], 0.15);
        let before = lines.level;
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -50.0] {
            lines.update([false, true], bad);
            assert_eq!(lines.level, before, "{bad}");
        }
    }
}
