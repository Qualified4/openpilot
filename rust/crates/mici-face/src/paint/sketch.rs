//! Two eye shapes after hand drawings: the thin drooping line `/   \` (fed up, sleepy) and the uneven
//! half eyes for a car beside (a wedge on its side, a flat slit on the other). Both are given as an upper
//! and a lower edge per column, like the lids, so any mix with the everyday eye keeps its edges apart.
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
        }
    }

    pub fn weight(self) -> f32 {
        1.0 - (1.0 - self.droop) * (1.0 - self.doubt.abs())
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
            edges = mix(edges, self.doubt, wedge(u));
        } else if self.doubt < 0.0 {
            edges = mix(edges, -self.doubt, slit(u));
        }
        edges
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
                    let (top, bottom) = s.blend(u, (-1.0, 1.0), 0.0, 66.0);
                    assert!(bottom - top > 0.5, "{k} {l} {u}: {top} {bottom}");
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
