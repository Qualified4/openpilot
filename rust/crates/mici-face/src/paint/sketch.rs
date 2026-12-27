//! Eye shapes after hand drawings: the thin drooping line `/   \` (fed up, sleepy), the uneven half
//! eyes for a car beside (a wedge on its side, a flat slit on the other) and the long unimpressed half
//! eyes (bored). The half-moon smile that stays open belongs here too. All are given as an upper and a
//! lower edge per column, like the lids, so any mix with the everyday eye keeps its edges apart.
//!
//! `u` runs from -1 at the inner end of an eye to 1 at its outer end. Lengths are shares of the eye width.
use crate::math::{clamp, lerp};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Sketch {
    /// 0 the everyday eye, 1 the drooping line.
    droop: f32,
    /// 0 the line falls to the outside, 1 it lies level.
    level: f32,
    /// 0 the everyday eye, 1 the wedge (this eye is on the car's side), -1 the slit.
    doubt: f32,
    /// 0 the everyday eye, 1 the long half eye, narrower at the nose.
    sour: f32,
    /// 0 the everyday eye, 1 the open half moon.
    merry: f32,
    /// 1 open, 0 shut: a blink. The drooping line has nothing to close.
    open: f32,
}

/// Width of the drooping line: the everyday eye (66) shut, not stretched sideways.
pub(super) const DROOP_WIDTH: f32 = 56.0;
/// How far the ends of the drooping line lie from its middle and how far it bulges, with the head
/// back and once the breath is out. Measured on the drawings.
const DROOP_FALL: (f32, f32) = (0.255, 0.041);
const DROOP_ARCH: (f32, f32) = (0.065, 0.005);

impl Sketch {
    /// `doubt` is negative for a car on the left, positive on the right. `side` is the eye: -1 or 1.
    pub fn new(droop: f32, level: f32, doubt: f32, side: f32) -> Self {
        Self {
            droop: clamp(droop, 0.0, 1.0),
            level: clamp(level, 0.0, 1.0),
            doubt: clamp(doubt * side, -1.0, 1.0),
            open: 1.0,
            ..Default::default()
        }
    }

    pub fn calm(self, sour: f32, merry: f32, open: f32) -> Self {
        Self {
            sour: clamp(sour, 0.0, 1.0),
            merry: clamp(merry, 0.0, 1.0),
            open: clamp(open, 0.0, 1.0),
            ..self
        }
    }

    pub fn weight(self) -> f32 {
        1.0 - (1.0 - self.droop)
            * (1.0 - self.doubt.abs())
            * (1.0 - self.sour)
            * (1.0 - self.merry)
    }

    /// How far the outer end falls and the middle rises, for the closed-eye stroke a yawn goes on with.
    pub fn droop_line(self) -> (f32, f32) {
        let (fall, arch) = droop_bend(self.level);
        (self.droop * fall, self.droop * arch)
    }

    /// The edges of an eye `w` wide around `cy`, moved towards the drawn ones.
    pub fn blend(self, u: f32, (top, bottom): (f32, f32), cy: f32, w: f32) -> (f32, f32) {
        let mix = |(t, b): (f32, f32), k: f32, (to, bo): (f32, f32)| {
            (lerp(t, cy + to * w, k), lerp(b, cy + bo * w, k))
        };
        let mut edges = (top, bottom);
        if self.droop > 0.0 {
            edges = mix(edges, self.droop, droop(u, self.level));
        }
        if self.doubt > 0.0 {
            edges = mix(edges, self.doubt, self.blink(u, wedge(u)));
        } else if self.doubt < 0.0 {
            edges = mix(edges, -self.doubt, self.blink(u, slit(u)));
        }
        if self.sour > 0.0 {
            edges = mix(edges, self.sour, self.blink(u, sour(u)));
        }
        if self.merry > 0.0 {
            edges = mix(edges, self.merry, self.blink(u, merry(u)));
        }
        edges
    }

    /// Both lids meet a little below the middle and leave a thin line.
    fn blink(self, u: f32, (top, bottom): (f32, f32)) -> (f32, f32) {
        let shut = lerp(top, bottom, 0.62);
        let half = (0.04 - corner(u, 0.032)).min(0.5 * (bottom - top));
        (
            lerp(shut - half, top, self.open),
            lerp(shut + half, bottom, self.open),
        )
    }
}

fn droop_bend(level: f32) -> (f32, f32) {
    let at = |(back, out): (f32, f32)| lerp(back, out, level);
    (at(DROOP_FALL), at(DROOP_ARCH))
}

fn droop(u: f32, level: f32) -> (f32, f32) {
    let (fall, arch) = droop_bend(level);
    let middle = fall * u - arch * (1.0 - u * u);
    // as thick across the line however steep it runs
    let slope = 2.0 * (fall + 2.0 * arch * u);
    let half = (0.067 - 0.015 * u * u) * (1.0 + slope * slope).sqrt();
    (
        middle - half + corner(u, 0.044),
        middle + half - corner(u, 0.044),
    )
}

/// High at the outer end, sloping down towards the nose, on a flat lower edge.
fn wedge(u: f32) -> (f32, f32) {
    let out = (u + 1.0) * 0.5;
    let top = lerp(-0.07, -0.36, out) - 0.03 * (1.0 - u * u);
    let bottom = lerp(0.06, 0.02, out);
    let r = lerp(0.055, 0.09, out);
    (top + corner(u, r), bottom - corner(u, r))
}

/// Lower than the wedge: a flat upper lid, the lower edge falling towards the outer end.
fn slit(u: f32) -> (f32, f32) {
    let out = (u + 1.0) * 0.5;
    let top = lerp(0.04, 0.07, out);
    let bottom = lerp(0.15, 0.32, out);
    let r = lerp(0.05, 0.08, out);
    // the outer end leans in at the bottom
    (
        top + corner(u, r),
        bottom - corner(u, lerp(0.05, 0.16, out)),
    )
}

/// Long and unimpressed: a nearly flat upper lid, the lower edge climbing towards the nose. Measured on
/// the drawing, the mean of its two eyes: 0.49 high outside, 0.26 at the nose.
fn sour(u: f32) -> (f32, f32) {
    let out = (u + 1.0) * 0.5;
    let top = lerp(-0.185, -0.235, out) - 0.02 * (1.0 - u * u);
    let bottom = lerp(0.075, 0.255, out) - 0.01 * (1.0 - u * u);
    let r = lerp(0.09, 0.12, out);
    (top + corner(u, r), bottom - corner(u, r))
}

/// A smile with the eyes open: a round upper lid over a lower one that has come up softly.
fn merry(u: f32) -> (f32, f32) {
    let top = 0.08 - 0.48 * (1.0 - u * u).max(0.0).sqrt();
    let bottom = 0.23 - 0.09 * (1.0 - u * u);
    (top, bottom - corner(u, 0.07))
}

/// What a round corner of radius `r` takes off an edge.
fn corner(u: f32, r: f32) -> f32 {
    let d = 1.0 - (1.0 - u.abs()) * 0.5 / r;
    if d <= 0.0 {
        0.0
    } else {
        r * (1.0 - (1.0 - d * d).max(0.0).sqrt())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every mix with an everyday eye keeps the upper edge above the lower one.
    #[test]
    fn edges_never_meet() {
        for k in 0..=20 {
            for l in -20..=20 {
                for i in 0..=80 {
                    let u = i as f32 / 40.0 - 1.0;
                    let s = Sketch::new(k as f32 / 20.0, (i % 5) as f32 / 4.0, l as f32 / 20.0, 1.0);
                    let calm = Sketch::new(0.0, 0.0, 0.0, 1.0).calm(
                        k as f32 / 20.0,
                        (l + 20) as f32 / 40.0,
                        (i % 7) as f32 / 6.0,
                    );
                    for s in [s, calm] {
                        let (top, bottom) = s.blend(u, (-1.0, 1.0), 0.0, 66.0);
                        assert!(bottom - top > 0.5, "{k} {l} {u}: {top} {bottom}");
                    }
                }
            }
        }
    }

    /// Both eyes droop alike, a car on the other side mirrors the pair.
    #[test]
    fn sides_mirror() {
        let at = |side, eye, u| Sketch::new(0.0, 0.0, side, eye).blend(u, (-39.0, 39.0), 0.0, 66.0);
        for u in [-1.0, -0.4, 0.3, 1.0] {
            assert_eq!(at(-1.0, -1.0, u), at(1.0, 1.0, u));
            assert_eq!(at(-1.0, 1.0, u), at(1.0, -1.0, u));
        }
        let height = |(top, bottom): (f32, f32)| bottom - top;
        assert!(height(at(-1.0, -1.0, 0.7)) > 1.3 * height(at(-1.0, 1.0, 0.7)));
    }
}
