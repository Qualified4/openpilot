//! Vector renderer (port of mockup.html `draw()`), drawn in the mockup's 536×240 space and mapped onto
//! the widget rect. Eyes only (no mouth), one continuous eye outline morphing between all expressions.
//! No blur pass (too costly on the device): the mockup's bloom/`shadowBlur` glow is drawn as
//! vertex-coloured falloff bands (eyes: one mesh each with glow, body and gradient), plus a 1.22× gain.
pub mod bsd;
mod sketch;
pub mod corner;
pub mod gpu;
pub mod hud;
pub mod park;

use super::cue;
use super::glyphs::{self, Face};
use super::{
    director::GreetingKind,
    life::squash_scale,
    math::{atan2, back_out, clamp, cos, ease, ease_in, exp, lerp, sin, wrap},
    pass::Turn,
    rig::{Digit, LimitExit, Rgb, Rig, BURST, BURST_COLLAPSE, BURST_SWELL, F, POP_OUT},
    targets::{p, Doze, FaceIcon, Palette, ParkExpr, EYE, NUM, SPD, WHEEL},
};
use crate::canvas::{
    color, Draw, Error, Font, ImageDraw, Point, Rect, Ring, RoundedOutline, TextDraw,
};
use std::f32::consts::PI;

pub fn gauge_kick(gaps: impl Iterator<Item = f32>) -> f32 {
    // Never add simultaneous impacts: a five-way join has the same 4 px limit.
    let impulse = gaps.fold(0.0_f32, |kick, phase| {
        (-phase).max(kick * (1.0 - ease(phase)))
    });
    4.0 * clamp(impulse / 0.175, 0.0, 1.0)
}

pub fn gauge_end_kicks(rig: &Rig, mut gaps: [f32; 5]) -> (f32, f32) {
    for (phase, gap) in gaps.iter_mut().zip(rig.dm_gaps) {
        if gap.local_join {
            *phase = phase.max(0.0);
        }
    }
    (
        gauge_kick(gaps.into_iter().rev()),
        gauge_kick(gaps.into_iter()),
    )
}

pub const W: f32 = 536.0;
/// Half the mockup's 6 px eye stroke (`lineWidth = 6`, `lineJoin = round`).
const STROKE: f32 = 3.0;
pub const H: f32 = 240.0;
const DSIZE: f32 = 124.0;
/// Offset of the digit halo ring, logical px.
const HALO: f32 = 1.1;
const CAP: f32 = DSIZE * 0.72;
/// Digit cell width (mockup `CW = measure('0') * 1.04`, Nunito Black "0" = 0.600 em).
const CW: f32 = DSIZE * 0.600 * 1.04;
/// Mockup corner number scale and baseline (`SC`, `cy0`).
const SC: f32 = 0.3;
const CY0: f32 = 228.0;
const CORNER_BOTTOM: f32 = H - 1.0;
/// Left edge of the corner numbers.
const CX0: f32 = 20.0;
/// The set speed beside a limit: smaller, fainter, and this far from it.
const SIDE: f32 = 0.2;
const SIDE_ALPHA: f32 = 0.62;
const SIDE_GAP: f32 = 11.0;
/// Canvas `textBaseline = 'middle'`: the middle of the em box normalised to ascent + descent = 1 em,
/// above the alphabetic baseline (Nunito 1.011 / 0.353 → 0.241, Jua 0.8 / 0.2 → 0.3; checked against
/// Chromium renders of the mockup).
fn middle(face: Face) -> f32 {
    match face {
        Face::Num | Face::Label => 0.241,
        Face::Ko => 0.3,
    }
}

impl Face {
    fn fallback(self) -> Font {
        match self {
            Face::Num | Face::Label => Font::Bold,
            Face::Ko => Font::Pretendard,
        }
    }
}

/// Uploaded Nunito atlases (`glyphs.rs`): white coverage mask and digit gradient overlay.
#[derive(Clone, Copy)]
pub struct Glyphs {
    pub mask: u32,
    pub over: u32,
}

/// Text anchor like canvas `textAlign` (0 left, 0.5 centre, 1 right).
#[derive(Clone, Copy)]
enum Align {
    Left,
    Center,
    Right,
}

/// The mockup adds a blurred copy of every frame on top (`bloom`, additive, 22 %), so every lit
/// colour ends up about 1.22× brighter than its palette token (#86F2D6 → #A6FFFF on screen). The painter
/// has no blur pass (too costly on the device), so this gain stands in.
pub const BLOOM: f32 = 1.22;
/// A changed digit: the old one shrinks away in `POP_OUT` s, the new one grows in by `POP_IN` s.
const POP_IN: f32 = 0.34;
/// Slot travel of a changed digit, in cap heights (the mockup rolls 1.5; the owner found that too far).
const SLOT: f32 = 0.6;
/// Entrance of the big number.
const NUMBER_IN: f32 = 0.24;
/// Length of the confirm sparkle when the number hands back to the eyes.
const CONFIRM: f32 = 0.5;

pub fn rgba(c: Rgb, a: f32) -> u32 {
    rgba_gain(c, a, 1.0)
}
fn rgba_gain(c: Rgb, a: f32, gain: f32) -> u32 {
    let byte = |v: f32| clamp(v * gain, 0.0, 255.0).round() as u8;
    color(
        byte(c[0]),
        byte(c[1]),
        byte(c[2]),
        byte(clamp(a, 0.0, 1.0) * 255.0),
    )
}
fn mix(a: Rgb, b: Rgb, k: f32) -> Rgb {
    [
        lerp(a[0], b[0], k),
        lerp(a[1], b[1], k),
        lerp(a[2], b[2], k),
    ]
}
const BLACK: Rgb = [0.0; 3];
const WHITE: Rgb = [255.0; 3];

/// Eye outline parameters (mockup `eyeShape` `o`).
#[derive(Clone, Copy)]
struct Lids {
    lid_t: f32,
    tilt: f32,
    lid_b: f32,
    squint_b: f32,
    bend: f32,
    star: f32,
    swirl: f32,
    /// Outward offset of the outline: the mockup strokes the eye (6 px wide → 3 px out), and the
    /// painter's own glow grows it further. Applied after the shape (lids, closed-eye line) is built.
    grow: f32,
    openness: f32,
    closure: f32,
    pitch: f32,
    /// Continuous single-eye wink morph (`0..1`, no 80% stroke discontinuity).
    wink: f32,
    /// Eye contour shape: `0.0` = rounded capsule (reaction), `1.0` = superellipse `n=3.3` (default).
    square: f32,
    /// The P motion: its share of the outline, the pose and the side of the eye.
    park: Option<(f32, park::EyePose, f32)>,
    /// Draws the `P` instead of an eye.
    letter: Option<park::Letter>,
    /// 0 the everyday light, 1 the plain light of a coloured eye.
    heat: f32,
    sketch: sketch::Sketch,
}

/// Mockup-space pen: maps 536×240 onto the target rect and multiplies a global alpha.
pub struct Pen<'a> {
    pub draw: &'a mut dyn Draw,
    pub ox: f32,
    pub oy: f32,
    pub s: f32,
    pub calls: usize,
}
// Canvas-style calls (geometry, stroke, colour, alpha) mirror the mockup's drawing code one to one.
#[allow(clippy::too_many_arguments)]
impl Pen<'_> {
    fn rgba(&self, c: Rgb, a: f32) -> u32 {
        rgba_gain(c, a, BLOOM)
    }
    /// Draws with everything scaled by `f` about mockup point (`cx`, `cy`): grow-in / shrink-out for
    /// overlays whose own geometry does not move with their visibility.
    fn zoom(
        &mut self,
        (cx, cy): (f32, f32),
        f: f32,
        draw: impl FnOnce(&mut Self) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let (ox, oy, s) = (self.ox, self.oy, self.s);
        self.ox = ox + s * cx * (1.0 - f);
        self.oy = oy + s * cy * (1.0 - f);
        self.s = s * f;
        let drawn = draw(self);
        (self.ox, self.oy, self.s) = (ox, oy, s);
        drawn
    }
    /// Draws with everything, text included, turned by `angle` radians about mockup point (`x`, `y`).
    /// Upright where the renderer cannot turn (tests).
    fn turned(
        &mut self,
        (x, y): (f32, f32),
        angle: f32,
        draw: impl FnOnce(&mut Self) -> Result<(), Error>,
    ) -> Result<(), Error> {
        if angle.abs() < 1e-3 {
            return draw(self);
        }
        let at = self.pt(x, y);
        self.draw.turn(at, angle.to_degrees());
        let drawn = draw(self);
        self.draw.unturn();
        drawn
    }
    fn pt(&self, x: f32, y: f32) -> Point {
        Point {
            x: self.ox + x * self.s,
            y: self.oy + y * self.s,
        }
    }
    fn circle(&mut self, x: f32, y: f32, r: f32, c: Rgb, a: f32) -> Result<(), Error> {
        if a <= 0.004 || r <= 0.05 {
            return Ok(());
        }
        self.calls += 1;
        if r >= 2.5 {
            // 1 px feather: raylib fills circles without anti-aliasing (no MSAA on the device)
            self.draw
                .circle(self.pt(x, y), (r + 0.9) * self.s, self.rgba(c, a * 0.22))?;
            self.draw
                .circle(self.pt(x, y), (r + 0.4) * self.s, self.rgba(c, a * 0.45))?;
        }
        self.draw.circle(self.pt(x, y), r * self.s, self.rgba(c, a))
    }
    /// Axis-aligned filled ellipse as one triangle strip (columns of top/bottom pairs).
    fn ellipse(&mut self, x: f32, y: f32, rx: f32, ry: f32, c: Rgb, a: f32) -> Result<(), Error> {
        if (rx - ry).abs() < 0.05 {
            return self.circle(x, y, rx, c, a);
        }
        let mut pts = [Point::default(); 50];
        for (i, pair) in pts.chunks_exact_mut(2).enumerate() {
            let u = -1.0 + 2.0 * i as f32 / 24.0;
            let h = ry * (1.0 - u * u).max(0.0).sqrt();
            if let [top, bottom] = pair {
                *top = self.pt(x + u * rx, y - h);
                *bottom = self.pt(x + u * rx, y + h);
            }
        }
        self.strip(&pts, c, a)
    }
    // One strip, including both semicircles. Positive offset follows the
    // clockwise normal. Clip the caps at the gap bisector as a ring closes.
    fn round_stroke(
        &mut self,
        steps: usize,
        half: f32,
        gap: Option<(f32, f32)>,
        sample: impl Fn(f32) -> (ArrowPoint, ArrowPoint),
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        const CAP: usize = 5;
        let mut strip = [Point::default(); 2 * (25 + 2 * CAP)];
        for i in 0..=steps + 2 * CAP {
            let j = i.saturating_sub(CAP).min(steps);
            let ((x, y), (dx, dy)) = sample(j as f32 / steps as f32);
            let th = (i as f32 - (j + CAP) as f32) * (0.5 * PI / CAP as f32);
            let (width, offset) = if i == j + CAP {
                (half, 0.)
            } else {
                (half * cos(th).max(0.), half * sin(th))
            };
            for (k, across) in [-width, width].into_iter().enumerate() {
                let mut along = offset;
                if let Some((r, slope)) = gap {
                    let limit = (r - across) * slope;
                    along = along.clamp(-limit, limit);
                }
                strip[2 * i + k] =
                    self.pt(x + dx * along - dy * across, y + dy * along + dx * across);
            }
        }
        self.strip(&strip[..2 * (steps + 2 * CAP + 1)], c, a)
    }

    /// Two straight arms `a`→`tip`→`b`, `half` wide on each side, meeting in a round join (a point
    /// rounded by the stroke itself, between a needle tip and a soft arc). With `ends`, round open
    /// ends and the joint dot too. Fixed-size strips: no allocation.
    fn chevron(
        &mut self,
        a: ArrowPoint,
        tip: ArrowPoint,
        b: ArrowPoint,
        half: f32,
        ends: bool,
        c: Rgb,
        al: f32,
    ) -> Result<(), Error> {
        for (from, to) in [(a, tip), (tip, b)] {
            let (dx, dy) = (to.0 - from.0, to.1 - from.1);
            let len = (dx * dx + dy * dy).sqrt().max(1e-4);
            let n = (-dy / len * half, dx / len * half);
            // The device culls back faces: the strip starts on the right of the path (screen y down).
            let pts = [
                self.pt(from.0 - n.0, from.1 - n.1),
                self.pt(from.0 + n.0, from.1 + n.1),
                self.pt(to.0 - n.0, to.1 - n.1),
                self.pt(to.0 + n.0, to.1 + n.1),
            ];
            self.strip(&pts, c, al)?;
        }
        if ends {
            for (x, y) in [a, tip, b] {
                self.circle(x, y, half, c, al)?;
            }
        }
        Ok(())
    }

    fn line(&mut self, a: ArrowPoint, b: ArrowPoint, w: f32, c: Rgb, al: f32) -> Result<(), Error> {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len = (dx * dx + dy * dy).sqrt();
        let dir = if len > 0. {
            (dx / len, dy / len)
        } else {
            (1., 0.)
        };
        self.round_stroke(
            1,
            w * 0.5,
            None,
            |t| ((a.0 + t * dx, a.1 + t * dy), dir),
            c,
            al,
        )
    }
    // Preserve the existing phone and vehicle details.
    fn detail_line(
        &mut self,
        a: (f32, f32),
        b: (f32, f32),
        w: f32,
        c: Rgb,
        al: f32,
    ) -> Result<(), Error> {
        if al <= 0.004 {
            return Ok(());
        }
        self.calls += 1;
        self.draw.line(
            self.pt(a.0, a.1),
            self.pt(b.0, b.1),
            w * self.s,
            self.rgba(c, al),
        )?;
        // round caps
        self.draw
            .circle(self.pt(a.0, a.1), w * self.s / 2.0, self.rgba(c, al))?;
        self.draw
            .circle(self.pt(b.0, b.1), w * self.s / 2.0, self.rgba(c, al))
    }
    /// Round caps and 135° bends share one strip. The glow occupies only the
    /// band outside it, so even a nearly transparent Z has no brighter joints.
    fn sleep_letter(
        &mut self,
        x: f32,
        y: f32,
        r: f32,
        c: Rgb,
        alpha: f32,
        glow: f32,
    ) -> Result<(), Error> {
        let shape = |h: f32| {
            let mut strip = [Point::default(); 48];
            let inset = h * (1.0 + std::f32::consts::SQRT_2);
            // Sample every 22.5°. Rotate the first half by 180° for the other end.
            for i in 0..12 {
                let (a, b) = if i <= 4 {
                    let (sin, cos) = (i as f32 * PI / 8.0).sin_cos();
                    ((-r - h * cos, -r - h * sin), (-r - h * cos, -r + h * sin))
                } else {
                    let (sin, cos) = ((i - 5) as f32 * PI / 8.0).sin_cos();
                    ((r + h * sin, -r - h * cos), (r - inset, -r + h))
                };
                strip[2 * i] = self.pt(x + a.0, y + a.1);
                strip[2 * i + 1] = self.pt(x + b.0, y + b.1);
                strip[46 - 2 * i] = self.pt(x - b.0, y - b.1);
                strip[47 - 2 * i] = self.pt(x - a.0, y - a.1);
            }
            strip
        };
        let h = r * 0.26;
        let body = shape(h);
        if glow > 0.004 {
            let outer = shape(h + 2.0);
            let mut rim = [Point::default(); 98];
            // Follow the two edges in opposite directions and close at the tip.
            let edges = (0..48)
                .step_by(2)
                .chain((1..48).step_by(2).rev())
                .chain([0]);
            for (pair, i) in rim.chunks_exact_mut(2).zip(edges) {
                pair.copy_from_slice(&[outer[i], body[i]]);
            }
            self.strip(&rim, c, glow)?;
        }
        self.strip(&body, c, alpha)
    }
    /// Horizontal spans, top to bottom. Right first for raylib winding.
    fn spans<const N: usize>(
        &mut self,
        span: impl Fn(usize) -> (f32, f32, f32),
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        let mut pts = [[Point::default(); 2]; N];
        for (i, pair) in pts.iter_mut().enumerate() {
            let (y, left, right) = span(i);
            *pair = [self.pt(right, y), self.pt(left, y)];
        }
        self.strip(pts.as_flattened(), c, a)
    }

    /// Split the X along its symmetry axes. Each half ends at the other
    /// diagonal's bisector, even while the two strokes are nearly parallel.
    fn cross(&mut self, x: f32, y: f32, len: f32, angle: f32, c: Rgb, a: f32) -> Result<(), Error> {
        let (u, v) = (cos(angle), sin(angle));
        let (cx, cy) = (len * u, len * v);
        let r = 5.;
        for side in [-1., 1.] {
            let mut pts = [Point::default(); 38];
            for (i, pair) in pts.chunks_exact_mut(2).enumerate() {
                let j = i.abs_diff(9);
                let dx = match j {
                    0 => 0.,
                    1 => (r / v).min((cx - v * r).max(0.)),
                    _ => (cx + r * sin(lerp(-angle, PI * 0.5, (j - 2) as f32 / 7.))).max(0.),
                };
                let h = (r * r - (dx - cx).powi(2)).max(0.).sqrt();
                let hi = if dx < cx - v * r {
                    (v * dx + r) / u
                } else {
                    cy + h
                };
                let lo = if dx < cx + v * r {
                    (v * dx - r) / u
                } else {
                    cy - h
                };
                let px = x + if i < 9 { -dx } else { dx };
                pair[0] = self.pt(px, y + side * lo.max(0.));
                pair[1] = self.pt(px, y + side * hi);
                if side < 0. {
                    pair.swap(0, 1);
                }
            }
            self.strip(&pts, c, a)?;
        }
        Ok(())
    }
    fn rect(&self, x: f32, y: f32, w: f32, h: f32) -> Rect {
        Rect {
            x: self.ox + x * self.s,
            y: self.oy + y * self.s,
            width: w * self.s,
            height: h * self.s,
        }
    }
    /// Keep both horizontal edges fixed. Only the tips slide along the x axis.
    /// The body and its halo follow the same contour, without overdraw at the join.
    fn gauge_span(
        &mut self,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        gap: f32,
        left: f32,
        right: f32,
        col: Rgb,
        glow: f32,
        alpha: f32,
    ) -> Result<(), Error> {
        for (pad, opacity) in [(2.0, glow), (0.0, alpha)] {
            if opacity <= 0.004 {
                continue;
            }
            let half = h * 0.5 + pad;
            let radius = if w < h { 4.5 + pad } else { half };
            if left == 1.0 && right == 1.0 {
                self.rrect(
                    x - pad,
                    y - half,
                    w + 2.0 * pad,
                    half * 2.0,
                    radius,
                    col,
                    opacity,
                )?;
                continue;
            }
            // Sample each end from its tip to the flat top (right end in reverse).
            let mut pts = [Point::default(); 36];
            for (j, phase) in [left, right].into_iter().enumerate() {
                let pull = clamp(phase, 0.0, 1.0);
                let retreat = 1.5 * clamp((phase - 1.0) / 0.175, 0.0, 1.0);
                let extra = lerp(gap * 0.5, pad, pull) - retreat;
                let opposite = if j == 0 { right } else { left };
                let cap = lerp(half, radius, ease(opposite));
                // Flatten the facing corners as they meet. Reserve the centre of
                // even the narrowest cell for its full-height straight shoulder.
                let depth = cap * pull;
                let r = depth.min(w * 0.5 + extra - 0.5);
                for i in 0..=8 {
                    let u = i as f32 / 8.0;
                    let dx = r * u * u - extra;
                    let arc = 1.0 - (1.0 - (1.0 - u * u).powi(2)).sqrt();
                    let dy = half - depth * arc;
                    let (n, px) = if j == 0 {
                        (i, x + dx)
                    } else {
                        (17 - i, x + w - dx)
                    };
                    pts[2 * n] = self.pt(px, y - dy);
                    pts[2 * n + 1] = self.pt(px, y + dy);
                }
            }
            self.strip(&pts, col, opacity)?;
        }
        Ok(())
    }
    fn rrect(
        &mut self,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        r: f32,
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        if a <= 0.004 || w <= 0.0 || h <= 0.0 {
            return Ok(());
        }
        self.calls += 1;
        let round = clamp(2.0 * r / w.min(h), 0.0, 1.0);
        self.draw
            .rounded(self.rect(x, y, w, h), round, self.rgba(c, a))
    }
    fn rrect_line(
        &mut self,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        r: f32,
        thick: f32,
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        if a <= 0.004 || w <= 0.0 || h <= 0.0 {
            return Ok(());
        }
        self.calls += 1;
        // canvas strokes are centred on the path; raylib grows the outline outwards from the rect,
        // so inset the rect (and its radius) by half the width
        let i = thick / 2.0;
        let (x, y, w, h, r) = (
            x + i,
            y + i,
            (w - thick).max(0.5),
            (h - thick).max(0.5),
            (r - i).max(0.0),
        );
        let round = clamp(2.0 * r / w.min(h), 0.0, 1.0);
        self.draw.rounded_outline(
            self.rect(x, y, w, h),
            RoundedOutline {
                roundness: round,
                segments: 8,
                thickness: thick * self.s,
                color: self.rgba(c, a),
            },
        )
    }
    /// Arc from `a0` to `a1` radians (canvas convention: 0 = +x, clockwise with y down).
    fn arc(
        &mut self,
        x: f32,
        y: f32,
        r: f32,
        thick: f32,
        a0: f32,
        a1: f32,
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        if a <= 0.004 || r <= 0.0 {
            return Ok(());
        }
        let sweep = a1 - a0;
        if sweep <= 0. {
            return Ok(());
        }
        if sweep < 2. * PI - 1e-5 {
            let gap = PI - 0.5 * sweep;
            let clip = (gap < PI * 0.5).then(|| (r, sin(gap) / cos(gap)));
            let steps = ((sweep * 4.).ceil() as usize).clamp(2, 24);
            return self.round_stroke(
                steps,
                (thick * 0.5).min(r),
                clip,
                |t| {
                    let th = a0 + t * sweep;
                    let (u, v) = (cos(th), sin(th));
                    ((x + r * u, y + r * v), (-v, u))
                },
                c,
                a,
            );
        }
        self.calls += 1;
        self.draw.ring(Ring {
            center: self.pt(x, y),
            inner: (r - thick / 2.0).max(0.0) * self.s,
            outer: (r + thick / 2.0) * self.s,
            start: a0.to_degrees(),
            end: a1.to_degrees(),
            segments: 24,
            color: self.rgba(c, a),
        })
    }
    /// Vertex-coloured triangle list (colours already packed).
    fn mesh(&mut self, pts: &[Point], colors: &[u32]) -> Result<(), Error> {
        if pts.is_empty() {
            return Ok(());
        }
        self.calls += 1;
        self.draw.colored_triangles(pts, colors)
    }
    fn strip(&mut self, pts: &[Point], c: Rgb, a: f32) -> Result<(), Error> {
        if a <= 0.004 || pts.len() < 3 {
            return Ok(());
        }
        self.calls += 1;
        self.draw.triangle_strip(pts, self.rgba(c, a))
    }
    /// Text centred on `x` with its box's vertical middle on `y`.
    fn text(
        &mut self,
        text: &str,
        font: Font,
        size: f32,
        x: f32,
        y: f32,
        c: Rgb,
        a: f32,
    ) -> Result<(), Error> {
        if a <= 0.004 || text.is_empty() {
            return Ok(());
        }
        self.calls += 1;
        let size = size * self.s;
        let w = self.draw.measure(font, text, size, 0.0).x;
        let at = self.pt(x, y);
        self.draw.text(TextDraw {
            font,
            text,
            position: Point {
                x: at.x - w / 2.0,
                y: at.y - size / 2.0,
            },
            size,
            spacing: 0.0,
            color: self.rgba(c, a),
        })
    }
    /// Screen-edge warning frame (7 px rounded stroke) with the mockup's soft own-colour glow.
    /// `shadow`: the mockup's lead frame also has a full-colour `shadowBlur` that roughly doubles it.
    fn frame(&mut self, c: Rgb, a: f32, shadow: bool) -> Result<(), Error> {
        for (inset, thick, alpha) in [(-2.0, 19.0, 0.07), (0.0, 13.0, 0.14)] {
            self.rrect_line(
                4.0 + inset,
                4.0 + inset,
                W - 8.0 - 2.0 * inset,
                H - 8.0 - 2.0 * inset,
                12.0,
                thick,
                c,
                a * alpha,
            )?;
        }
        let a = if shadow {
            1.0 - (1.0 - a) * (1.0 - a)
        } else {
            a
        };
        self.rrect_line(4.0, 4.0, W - 8.0, H - 8.0, 12.0, 7.0, c, a)
    }
}

fn star_radius(th: f32, r: f32) -> f32 {
    let step = PI * 2.0 / 5.0;
    let a = wrap(th + PI / 2.0, step);
    let half = PI / 5.0;
    let ri = r * 0.5;
    let f = if a < half {
        a / half
    } else {
        (step - a) / half
    };
    let p1 = (ri * cos(half), ri * sin(half));
    // Ease the radial slope to zero at each tip and valley. The intervening
    // straight flanks retain the original five-point silhouette.
    let soften = |u: f32, width: f32| 0.5 * (width + u * u / width);
    let f = if f < 0.22 {
        soften(f, 0.22)
    } else if f > 0.78 {
        1. - soften(1. - f, 0.22)
    } else {
        f
    };
    let ang = f * half;
    let (dx, dy) = (p1.0 - r, p1.1);
    let den = cos(ang) * dy - sin(ang) * dx;
    if den.abs() < 1e-6 {
        r
    } else {
        (r * dy) / den
    }
}

/// Coverage outside the stroke edge in logical pixels. The mockup blurs the
/// unboosted eye colour into the dark background, while its bright interior saturates.
const GLOW: [(f32, f32); 6] = [
    (13.0, 0.0),
    (8.0, 0.075),
    (6.0, 0.163),
    (4.0, 0.308),
    (2.0, 0.48),
    (0.0, 0.635),
];
/// Columns across one eye, as the mockup's `eyeShape` (N = 40).
const COLS: usize = 40;

/// Mockup eye gradient: (white overlay alpha, black overlay alpha) at box fraction `f`.
fn shade(f: f32) -> (f32, f32) {
    let white = if f < 0.38 {
        lerp(0.3, 0.07, clamp(f / 0.38, 0.0, 1.0))
    } else {
        lerp(0.07, 0.0, clamp((f - 0.38) / 0.24, 0.0, 1.0))
    };
    let black = if f < 0.7 {
        0.0
    } else {
        0.09 * (f.min(1.0) - 0.62) / 0.38
    };
    (white, black)
}

/// Top and bottom edge of the eye at `xn` ∈ [−1, 1] (mockup `eyeShape`: rounded box, upper lid and
/// tilt, lower-lid smile, minimum thickness), before the outline's outward `grow`.
fn eye_edges(xn: f32, cy: f32, w: f32, h: f32, rad: f32, o: &Lids, mir: f32) -> (f32, f32) {
    let (tp, bt) = eye_raw(xn, cy, w, h, rad, o, mir);
    let min_t = (MIN_T - 8.0 * o.wink).max(1.0);
    let (tp, bt) = eye_floor(xn, tp, bt, o, min_t);
    let (tp, bt) = o.sketch.blend(-xn * mir, (tp, bt), cy, w);
    if o.wink > 0.001 {
        let arch = -11.0 * o.wink * (0.5 - xn * xn);
        (tp + arch, bt + arch)
    } else {
        (tp, bt)
    }
}

/// Vertical corner cut of the eye box at `xn` ∈ [−1, 1], blending between the rounded capsule
/// (`square = 0.0`) and the superellipse `|2x/w|^3.3 + |2y/h|^3.3 = 1` (`square = 1.0`).
fn box_cut(xn: f32, w: f32, h: f32, rad: f32, square: f32) -> f32 {
    let ax = xn.abs() * w / 2.0;
    let edge = w / 2.0 - rad;
    let mut cut = 0.0;
    if ax > edge {
        let d = (ax - edge) / rad.max(1.0);
        cut = rad * (1.0 - (1.0 - d * d).max(0.0).sqrt());
    }
    if square > 0.001 {
        // Use f64::powf (already imported by openpilot-ui) to avoid adding powf to dynsyms.
        let q = (h / 2.0)
            * (1.0
                - (1.0 - f64::from(xn.abs()).powf(3.3))
                    .max(0.0)
                    .powf(1.0 / 3.3) as f32);
        cut = lerp(cut, q, square);
    }
    cut
}

/// Effective squareness after fading smoothly out when an eye is closing, smiling into a crescent,
/// or squeezed very flat (e.g. mid-blink), so shut-eye tips, smiles, and blinks stay kink-free.
fn effective_square(o: &Lids, w: f32, h: f32) -> f32 {
    let lid_keep = 1.0 - ease((o.lid_t - 0.50) / 0.30);
    let smile_keep = 1.0 - ease((o.lid_b - 0.15) / 0.25);
    let height_keep = ease((h / w.max(1.0) - 0.35) / 0.35);
    o.square * lid_keep * smile_keep * height_keep
}

/// Columns before the minimum-thickness floor (`bt − tp` goes negative where a lid covers the eye).
fn eye_raw(xn: f32, cy: f32, w: f32, h: f32, rad: f32, o: &Lids, mir: f32) -> (f32, f32) {
    let cut = box_cut(xn, w, h, rad, effective_square(o, w, h));
    let mut tp = cy - h / 2.0 + cut;
    let mut bt = cy + h / 2.0 - cut;
    let top_arch = if o.squint_b > 0.001 && o.lid_t > 0.14 {
        (o.lid_t - 0.14) * h * 0.12 * (1.0 - xn * xn)
    } else {
        0.0
    };
    let lid = cy - h / 2.0 + h * o.lid_t + o.tilt * xn * mir * h * 0.32 + top_arch;
    tp = tp.max(lid);
    if o.squint_b > 0.001 {
        let lift = h * o.squint_b * (0.68 + 0.32 * (1.0 - xn * xn));
        bt = bt.min(cy + h / 2.0 - lift);
    }
    if o.lid_b > 0.001 {
        let sx = (1.0 - xn * xn).max(0.0).sqrt();
        let at = cy + h * 0.16 - h * 0.46 * sx;
        let th = h * 0.27 * (0.6 + 0.4 * sx);
        // Ease-out the lower edge so mild smiles (~0.45..0.55) curve upward into a soft
        // smiling arch instead of cancelling the rounded-box bottom into a flat horizontal line,
        // while keeping lid_b=0.0 (neutral) and lid_b=1.0 (full crescent) identical.
        let kb = 1.0 - (1.0 - o.lid_b) * (1.0 - o.lid_b);
        tp = lerp(tp, at, o.lid_b);
        bt = lerp(bt, at + th, kb);
    }
    (tp, bt)
}

const MIN_T: f32 = 9.0;

/// Thinnest column that still counts as open when a lid covers the ends of an eye.
const OPEN_T: f32 = MIN_T * 1.5;

/// Thickness left by the lids. Where the rounded box is itself thinner than `OPEN_T`, the difference is
/// credited, so only a lid closes a column and the answer changes gradually with the height of the eye.
fn lid_thickness(xn: f32, cy: f32, w: f32, h: f32, rad: f32, o: &Lids, mir: f32) -> f32 {
    let own = h - 2.0 * box_cut(xn, w, h, rad, 0.0);
    let (tp, bt) = eye_raw(xn, cy, w, h, rad, o, mir);
    bt - tp + (OPEN_T - own).max(0.0)
}

fn eye_floor(xn: f32, tp: f32, bt: f32, o: &Lids, min_t: f32) -> (f32, f32) {
    // minimum thickness as a smooth max: the mockup's hard clamp switches column by column while a lid
    // closes or opens, which kinks the outline (canvas blur hid it; the mesh showed it as edge noise)
    let t = bt - tp;
    let soft = 4.0;
    let ts = 0.5 * (t + min_t + ((t - min_t) * (t - min_t) + soft * soft).sqrt());
    let closed = clamp((ts - t) / min_t, 0.0, 1.0);
    let mid = (tp + bt) / 2.0 + o.bend * 7.0 * (1.0 - xn * xn) * closed;
    (mid - ts / 2.0, mid + ts / 2.0)
}

/// Panel calibration selected on the mici display. Other eye colours keep their own palette.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum EyeTone {
    Mint,
    /// Eco and Safe keep their own hue under the top light.
    Mode,
    High,
    Warm,
    Other,
}

pub(super) fn eye_tone_for(pal: &Palette, eye: Rgb) -> EyeTone {
    if eye == pal.eye_on {
        EyeTone::Mint
    } else if eye == pal.eye_high {
        EyeTone::High
    } else if [pal.eye_eco, pal.eye_safe].contains(&eye) {
        EyeTone::Mode
    } else if eye == pal.eye {
        EyeTone::Warm
    } else {
        EyeTone::Other
    }
}

fn emerald_edge(c: Rgb) -> Rgb {
    let chroma = c[1] - c[0];
    if chroma <= 0.0 {
        return c;
    }
    let light = (c[1] + c[0]) * 0.5;
    let span = (chroma * 1.35).min(2.0 * light.min(255.0 - light));
    let low = light - span * 0.5;
    let blue = ((c[2] - c[0]) / chroma - 24.0 / 60.0).clamp(0.0, 1.0);
    [low, light + span * 0.5, low + span * blue]
}

const LOWER_ORANGE: Rgb = [255.0, 128.0, 0.0];

fn panel_body(c: Rgb, tone: EyeTone, lower: f32, height: f32) -> Rgb {
    match tone {
        EyeTone::Mint => {
            let mint = [c[0], c[1], c[0] + (c[1] - c[0]) * (44.6 / 60.0)];
            let lit = mix(mint, WHITE, 0.30 * (1.0 - 0.5 * lower));
            let edge = clamp((height - 0.75) / 0.25, 0.0, 1.0);
            mix(lit, emerald_edge(lit), edge)
        }
        EyeTone::Mode => mix(c, WHITE, 0.12 * (1.0 - 0.5 * lower)),
        EyeTone::Warm => {
            let base = mix(c, LOWER_ORANGE, 0.25 * lower);
            let hi = c[0].max(c[1]).max(c[2]);
            let lo = c[0].min(c[1]).min(c[2]);
            let light = ((hi + lo) * 0.5 - 2.55).clamp(0.0, 255.0);
            let span = ((hi - lo + 255.0 * 0.12) * 1.08).min(2.0 * light.min(255.0 - light));
            let low = light - span * 0.5;
            let beige = [low + span, low + span * (43.3 / 60.0), low];
            mix(base, beige, 1.0 - lower)
        }
        EyeTone::High | EyeTone::Other => c,
    }
}

/// The `xn` range where the eye is open (raw thickness ≥ 0), when a lid covers its ends but its middle
/// is still clearly open; otherwise the full width (open eyes, and fully closed eyes drawn as a line).
fn visible_span(thick: impl Fn(f32) -> f32) -> (f32, f32) {
    let peak = (0..=8)
        .map(|i| -0.8 + 0.2 * i as f32)
        .map(|x| (x, thick(x)))
        .fold((0.0, f32::MIN), |a, b| if b.1 > a.1 { b } else { a });
    // blend from the full width (a closing eye becomes the floor line, as in the mockup) to the visible
    // span as the middle opens, so blinks never switch the width abruptly
    let open = clamp((peak.1 - OPEN_T) / MIN_T, 0.0, 1.0);
    if open <= 0.0 {
        return (-1.0, 1.0);
    }
    // stop where the lid still leaves a comfortable band: at the very edge the floor would lift the top
    // by a few px into a spike at the corner
    let bound = |end: f32| {
        if thick(end) >= OPEN_T - 1e-3 {
            return end;
        }
        let (mut open, mut shut) = (peak.0, end);
        for _ in 0..14 {
            let m = (open + shut) / 2.0;
            if thick(m) >= OPEN_T - 1e-3 {
                open = m;
            } else {
                shut = m;
            }
        }
        open
    };
    (lerp(-1.0, bound(-1.0), open), lerp(1.0, bound(1.0), open))
}

/// Radius of a smiling eye's rounded outer ends, as a share of the eye height (the outline's stroke
/// adds `STROKE` on top): gently rounded for mild smiles, tapering to a small round cap on the
/// slender crescent tips of a full smile.
const SMILE_TIP_MILD: f32 = 0.035;
const SMILE_TIP_FULL: f32 = 0.005;
/// Gentle corner radius while the upper lid is half-down, tapering to `SHUT_TIP` on a shut eye
/// so sleeping/closed eyes keep their original slender silhouette with only the sharp tips softened.
const SHUT_TIP_OPEN: f32 = 2.5;
const SHUT_TIP: f32 = 1.05;
const EYE_POLY: usize = 2 * (COLS + 1);

/// Where a disc rolled up from a lower outer corner first fits between the eye's outer side and its
/// lower edge.
struct SmileTip {
    centre: (f32, f32),
    /// Outer-path segment (0 = the vertical end, then the top edge) and the contact on it.
    outer: (usize, (f32, f32)),
    /// Lower-edge segment, counted from the same corner, and the contact on it.
    inner: (usize, (f32, f32)),
}

fn smile_tip(src: &[(f32, f32); EYE_POLY], left: bool, r: f32) -> Option<SmileTip> {
    const LAST: usize = EYE_POLY - 1;
    let outer = |j: usize| match (left, j) {
        (true, 0) => src[LAST],
        (true, _) => src[j - 1],
        (false, _) => src[COLS + 1 - j],
    };
    let inner = |j: usize| src[if left { LAST - j } else { COLS + 1 + j }];
    let inward = if left { 1.0 } else { -1.0 };
    let sample_at = |j: usize, a: (f32, f32), dx: f32, dy: f32, len: f32, q: f32| {
        let p = (a.0 + dx * q, a.1 + dy * q);
        let centre = (p.0 - dy / len * r * inward, p.1 + dx / len * r * inward);
        let (mut gap, mut seg, mut foot) = (f32::MAX, 0, inner(0));
        for k in 0..COLS / 2 {
            let (c, d) = (inner(k), inner(k + 1));
            let (ex, ey) = (d.0 - c.0, d.1 - c.1);
            let along =
                ((centre.0 - c.0) * ex + (centre.1 - c.1) * ey) / (ex * ex + ey * ey).max(1e-6);
            let along = clamp(along, 0.0, 1.0);
            let f = (c.0 + ex * along, c.1 + ey * along);
            let far = ((centre.0 - f.0).powi(2) + (centre.1 - f.1).powi(2)).sqrt();
            if far < gap {
                (gap, seg, foot) = (far, k, f);
            }
        }
        (
            gap,
            SmileTip {
                centre,
                outer: (j, p),
                inner: (seg, foot),
            },
        )
    };
    const SUB: usize = 8;
    let mut before: Option<(usize, f32, f32, SmileTip)> = None;
    for j in 0..COLS / 2 {
        let (a, b) = (outer(j), outer(j + 1));
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-3 {
            continue;
        }
        for i in 0..SUB {
            let q = i as f32 / SUB as f32;
            let (gap, mut tip) = sample_at(j, a, dx, dy, len, q);
            if gap < r {
                before = Some((j, q, gap, tip));
                continue;
            }
            // Settle between the two samples so the tip glides while the smile/lid moves.
            // If even the very first sample already clears `r`, the corner is gentler than `r`.
            let (bj, bq, gap0, old) = before?;
            if bj == j {
                // Refine on the same segment so small `r` on a long vertical end has no cap/body step.
                let (mut lo, mut hi) = (bq, q);
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    let (g, t) = sample_at(j, a, dx, dy, len, mid);
                    if g < r {
                        lo = mid;
                    } else {
                        hi = mid;
                        tip = t;
                    }
                }
                return Some(tip);
            }
            let (a0, b0) = (outer(bj), outer(bj + 1));
            let (dx0, dy0) = (b0.0 - a0.0, b0.1 - a0.1);
            let len0 = (dx0 * dx0 + dy0 * dy0).sqrt();
            if len0 >= 1e-3 {
                let (mut lo, mut hi) = (bq, 1.0);
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    let (g, t) = sample_at(bj, a0, dx0, dy0, len0, mid);
                    if g < r {
                        lo = mid;
                    } else {
                        hi = mid;
                        tip = t;
                    }
                }
                return Some(tip);
            }
            let m = clamp((r - gap0) / (gap - gap0).max(1e-4), 0.0, 1.0);
            let between = |a: (f32, f32), b: (f32, f32)| (lerp(a.0, b.0, m), lerp(a.1, b.1, m));
            return Some(SmileTip {
                centre: between(old.centre, tip.centre),
                outer: (tip.outer.0, between(old.outer.1, tip.outer.1)),
                inner: (tip.inner.0, between(old.inner.1, tip.inner.1)),
            });
        }
    }
    None
}

/// Spreads `out.len()` points evenly along `path`, both ends included.
fn resample(path: &[(f32, f32)], out: &mut [(f32, f32)]) {
    let dist = |a: (f32, f32), b: (f32, f32)| ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
    let total: f32 = path.windows(2).map(|w| dist(w[0], w[1])).sum();
    let step = total / (out.len() - 1) as f32;
    let (mut seg, mut start) = (0, 0.0);
    for (i, slot) in out.iter_mut().enumerate() {
        let want = step * i as f32;
        while seg + 2 < path.len() && start + dist(path[seg], path[seg + 1]) < want {
            start += dist(path[seg], path[seg + 1]);
            seg += 1;
        }
        let (a, b) = (path[seg], path[seg + 1]);
        let q = clamp((want - start) / dist(a, b).max(1e-4), 0.0, 1.0);
        *slot = (lerp(a.0, b.0, q), lerp(a.1, b.1, q));
    }
}

/// Replaces only the two pointed outer ends of a smiling eye with round caps of radius `r`, like a
/// round-capped brush. Between the caps the outline still runs along the original arch.
fn round_smile_ends(poly: &mut [(f32, f32)], r: f32) {
    const CAP: usize = 6;
    const BODY: usize = COLS + 1 - 2 * CAP;
    if r <= 0.1 {
        return;
    }
    let Ok(src) = <[(f32, f32); EYE_POLY]>::try_from(&*poly) else {
        return;
    };
    let (Some(l), Some(rt)) = (smile_tip(&src, true, r), smile_tip(&src, false, r)) else {
        return;
    };
    for (c, from, to) in [
        (rt.centre, rt.outer.1, rt.inner.1),
        (l.centre, l.inner.1, l.outer.1),
    ] {
        let a0 = atan2(from.1 - c.1, from.0 - c.0);
        let span = wrap(atan2(to.1 - c.1, to.0 - c.0) - a0, PI * 2.0);
        if !(0.05..=PI * 1.15).contains(&span) {
            return;
        }
    }
    let mut out = src;
    let mut path = [(0.0, 0.0); COLS + 3];
    let mut body =
        |from: (f32, f32), mid: &[(f32, f32)], to: (f32, f32), out: &mut [(f32, f32)]| {
            let n = mid.len();
            path[0] = from;
            path[1..=n].copy_from_slice(mid);
            path[n + 1] = to;
            resample(&path[..n + 2], out);
        };
    body(
        l.outer.1,
        &src[l.outer.0..=COLS - rt.outer.0],
        rt.outer.1,
        &mut out[CAP..CAP + BODY],
    );
    body(
        rt.inner.1,
        &src[COLS + 2 + rt.inner.0..EYE_POLY - 1 - l.inner.0],
        l.inner.1,
        &mut out[COLS + 1 + CAP..COLS + 1 + CAP + BODY],
    );
    // Both caps run clockwise: right top → right bottom, then left bottom → left top.
    for (c, from, to, first) in [
        (rt.centre, rt.outer.1, rt.inner.1, COLS + 1 - CAP),
        (l.centre, l.inner.1, l.outer.1, EYE_POLY - CAP),
    ] {
        let a0 = atan2(from.1 - c.1, from.0 - c.0);
        let span = wrap(atan2(to.1 - c.1, to.0 - c.0) - a0, PI * 2.0);
        for i in 0..2 * CAP {
            let an = a0 + span * (i + 1) as f32 / (2 * CAP + 1) as f32;
            out[(first + i) % EYE_POLY] = (c.0 + r * cos(an), c.1 + r * sin(an));
        }
    }
    poly.copy_from_slice(&out);
}

/// The same for ends that point up, as a lid leaves them: the outline is turned upside down for the
/// rounding and back.
fn round_raised_ends(poly: &mut [(f32, f32)], r: f32) {
    let flip = |poly: &mut [(f32, f32)]| {
        poly.reverse();
        for p in poly {
            p.1 = -p.1;
        }
    };
    flip(poly);
    round_smile_ends(poly, r);
    flip(poly);
}

/// One eye (glow, body and gradient) as a single vertex-coloured triangle list, following the
/// mockup `eyeShape`: `COLS + 1` columns give a polygon whose corners are rounded by quadratic curves
/// through the edge midpoints. The 6 px stroke, the glow and the shaded body are painted from the
/// distance to that curve (`EyeMesh::fill`). Reuses `mesh`'s buffers.
#[allow(clippy::too_many_arguments)]
fn eye_mesh(
    mesh: &mut EyeMesh,
    pen: &Pen<'_>,
    (cx, cy, w, h, rad): (f32, f32, f32, f32, f32),
    o: &Lids,
    mir: f32,
    t: f32,
    rot: (f32, f32, f32),
    eye: Rgb,
    alpha: f32,
    tone: EyeTone,
) {
    // Upper and lower corner arcs taller than half the eye cross before its ends. The minimum
    // thickness then draws the crossed part as a band that sticks out at mid height like an ear.
    let rad = rad.min(h / 2.0);
    let (rc, rs, pivot) = (cos(rot.0), sin(rot.0), (rot.1, rot.2));
    let rotate = |(x, y): (f32, f32)| {
        let (dx, dy) = (x - pivot.0, y - pivot.1);
        pen.pt(pivot.0 + dx * rc - dy * rs, pivot.1 + dx * rs + dy * rc)
    };
    // polygon (mockup space): top edge left → right, then bottom edge right → left
    mesh.poly.clear();
    // while a lid half covers the eye, the covered end columns would keep a thin floor band that climbs
    // the rounded corner (a spike above each corner); sample only the visible span instead
    let (xl, xr) = visible_span(|xn| lid_thickness(xn, cy, w, h, rad, o, mir));
    let drawn = o.sketch.weight();
    let (xl, xr) = (lerp(xl, -1.0, drawn), lerp(xr, 1.0, drawn));
    // A smile's arch and the superellipse's steep sides turn vertical at both ends: crowd the
    // columns near ±1 (`-cos(pi*i/COLS)`) so the curve stays smooth with zero flat chamfer.
    let round = ease(o.lid_b / 0.4) * (1.0 - o.wink) * (1.0 - o.closure);
    let crowd = round
        .max(effective_square(o, w, h) * (1.0 - o.wink) * (1.0 - o.closure))
        .max(drawn);
    let col_x = |i: usize| {
        let u = -1.0 + 2.0 * i as f32 / COLS as f32;
        let u = lerp(u, sin(u * PI * 0.5), crowd);
        lerp(xl, xr, (u + 1.0) * 0.5)
    };
    for i in 0..=COLS {
        let xn = col_x(i);
        let (tp, _) = eye_edges(xn, cy, w, h, rad, o, mir);
        mesh.poly.push((cx + xn * w / 2.0, tp));
    }
    for i in (0..=COLS).rev() {
        let xn = col_x(i);
        let (_, bt) = eye_edges(xn, cy, w, h, rad, o, mir);
        mesh.poly.push((cx + xn * w / 2.0, bt));
    }
    // Only round the lower-outer crescent tips once `lid_b` enters a smile (> 0.35), scaling the
    // cap radius smoothly instead of blending mismatched polygon indices (which pulled top-edge
    // vertices toward the lower cap and created a top step on normal/squint eyes).
    let cap_k = ease((o.lid_b - 0.35) / 0.10) * (1.0 - o.wink) * (1.0 - o.closure) * (1.0 - drawn);
    if cap_k > 0.001 {
        let tip_r = lerp(SMILE_TIP_MILD, SMILE_TIP_FULL, ease((o.lid_b - 0.4) / 0.35)) * h * cap_k;
        round_smile_ends(&mut mesh.poly, tip_r);
    }
    // The upper lid leaves sharp end corners on closing/shut eyes. Soften only those tips inside
    // the eye's own outline, tapering down to `SHUT_TIP` on shut eyes so the slender crescent
    // silhouette stays intact, ramping from 0 without a threshold jump, and fading smoothly across
    // `raised == 0` so upper/lower rounding never flips.
    let covered = clamp((o.lid_t - 0.45) / 0.10, 0.0, 1.0)
        * (1.0 - ease((o.lid_b - 0.35) / 0.10))
        * (1.0 - o.wink)
        * (1.0 - o.closure)
        * (1.0 - drawn);
    if covered > 0.001 {
        let column = |xn: f32| eye_edges(xn, cy, w, h, rad, o, mir);
        let mid = |(top, bottom): (f32, f32)| (top + bottom) * 0.5;
        let (top, bottom) = column(0.0);
        let raised = mid((top, bottom)) - (mid(column(-0.8)) + mid(column(0.8))) * 0.5;
        let dir_k = ease(raised.abs() / 1.5);
        let base_r = lerp(SHUT_TIP_OPEN, SHUT_TIP, ease((o.lid_t - 0.65) / 0.25));
        let tip_r = (base_r * covered * dir_k).min(0.25 * (bottom - top));
        if tip_r > 0.1 {
            if raised >= 0.0 {
                round_raised_ends(&mut mesh.poly, tip_r);
            } else {
                round_smile_ends(&mut mesh.poly, tip_r);
            }
        }
    }
    // Morph corresponding columns into a curved capsule before building the stroke
    // and glow. Three samples per quarter circle keep both tips round at full closure.
    let mut lid_mid = cy;
    if o.closure > 0.0 {
        let (top, bottom) = eye_edges(0.0, cy, w, h, rad, o, mir);
        lid_mid = (top + bottom) * 0.5;
        let half = w * 0.46 - 1.2;
        for (i, p) in mesh.poly.iter_mut().enumerate() {
            let col = i.min(2 * COLS + 1 - i) as f32;
            let u = (col - 20.0) / 17.0;
            let x = u.clamp(-1.0, 1.0);
            let cap = (u - x) * (17.0 * PI / 6.0);
            let arc = (5.6 - 1.2 * o.pitch) * (0.5 - x * x) + mir * x * 1.5 * o.pitch;
            let edge = if i <= COLS { -1.2 } else { 1.2 };
            p.0 = lerp(p.0, cx + half * x + 1.2 * sin(cap), o.closure);
            p.1 = lerp(p.1, lid_mid + arc + edge * cos(cap), o.closure);
        }
    }
    if o.star > 0.01 {
        let spin = sin(t * 2.4) * 0.15 * mir;
        let star_r = w.max(h) * 0.62;
        // each sample keeps a fixed angle in the star's own frame (polygon order: top edge left → right,
        // bottom edge right → left = −π → π), so samples do not slide across the tips while the star wobbles
        let n = mesh.poly.len().max(1);
        for (i, p) in mesh.poly.iter_mut().enumerate() {
            let th = -PI + 2.0 * PI * (i as f32 + 0.5) / n as f32;
            let sr = star_radius(th, star_r);
            *p = (
                lerp(p.0, cx + cos(th + spin) * sr, o.star),
                lerp(p.1, cy + sin(th + spin) * sr, o.star),
            );
        }
    }
    let n = mesh.poly.len();
    if let Some(letter) = o.letter {
        mesh.poly.clear();
        letter.outline(&mut mesh.poly);
    } else if let Some((k, pose, side)) = o.park {
        for (i, p) in mesh.poly.iter_mut().enumerate() {
            let q = pose.outline(i, n, side);
            p.0 = lerp(p.0, cx + q.0 * w / 66.0, k);
            p.1 = lerp(p.1, cy + q.1 * h / 78.0, k);
        }
    }
    // mockup path: quadraticCurveTo(P[i], mid(i, i+1)) from mid(i−1, i), sampled at t = ½ of each
    // vertex's curve ((P[i−1] + 6 P[i] + P[i+1]) / 8): top sample a faces bottom sample len − 1 − a
    let n = mesh.poly.len();
    let at = |k: usize| mesh.poly.get(k % n).copied().unwrap_or_default();
    mesh.outline.clear();
    for k in 0..n {
        let (p0, p1, p2) = (at(k + n - 1), at(k), at(k + 1));
        let m0 = ((p0.0 + p1.0) / 2.0, (p0.1 + p1.1) / 2.0);
        let m1 = ((p1.0 + p2.0) / 2.0, (p1.1 + p2.1) / 2.0);
        mesh.outline.push((
            0.25 * m0.0 + 0.5 * p1.0 + 0.25 * m1.0,
            0.25 * m0.1 + 0.5 * p1.1 + 0.25 * m1.1,
        ));
    }
    // The top and bottom extrema move to different columns as the curve forms.
    // Keep their midpoint fixed on this eye, including when the gaze is off-centre.
    if o.closure > 0.0 {
        let (top, bottom) = mesh
            .outline
            .iter()
            .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), &(_, y)| {
                (lo.min(y), hi.max(y))
            });
        for p in &mut mesh.outline {
            p.1 += lid_mid - (top + bottom) * 0.5;
        }
    }
    // Measure each opaque stroke edge after gaze, lids and rotation. Collapse
    // the glow with the body without letting it influence the visible midpoint.
    let blink_transform = if o.openness < 1.0 {
        let (top, bottom) = mesh
            .outline
            .iter()
            .map(|&p| rotate(p).y)
            .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), y| {
                (lo.min(y), hi.max(y))
            });
        let (top, bottom) = (top - o.grow * pen.s, bottom + o.grow * pen.s);
        let min_height = (MIN_T + 2.0 * o.grow) * pen.s;
        let scale = lerp((min_height / (bottom - top)).min(1.0), 1.0, o.openness);
        Some(((top + bottom) * 0.5, scale))
    } else {
        None
    };
    let rotate = |p| {
        let mut point = rotate(p);
        if let Some((mid, scale)) = blink_transform {
            point.y = mid + (point.y - mid) * scale;
        }
        point
    };
    let lower = |y: f32| clamp((y - cy) / (h * 0.40), 0.0, 1.0);
    // Fade the white core and lemon halo in with the rig colour (R - B = 186 at #FFEA45).
    let strength = clamp((eye[0] - eye[2]) / 186.0, 0.0, 1.0);
    let rim = match tone {
        EyeTone::Mint => emerald_edge(eye),
        EyeTone::High => [eye[0], eye[1] + 12.0 * strength, eye[2] - 10.0 * strength],
        _ => eye,
    };
    let glow = |y: f32, outside: f32| {
        let hue = if tone == EyeTone::Warm {
            mix(eye, LOWER_ORANGE, 0.25 * lower(y) * (1.0 - o.heat))
        } else {
            rim
        };
        rgba(hue, alpha * glow_coverage(outside))
    };
    // body: shaded by height
    let (g0, gh) = (cy - h / 2.0 - 4.0, h + 8.0);
    let body = |(x, y): (f32, f32)| {
        let (white, black) = shade((y - g0) / gh);
        let c = mix(mix(eye, [255.0 / BLOOM; 3], white), BLACK, black);
        let lit = c.map(|channel| (channel * BLOOM).min(255.0));
        if tone == EyeTone::High {
            let dx = (x - cx) / (w * 0.5 + 4.0);
            let dy = (y - cy) / (h * 0.5 + 4.0);
            let core = (1.0 - dx * dx - dy * dy).max(0.0);
            return rgba(mix(lit, WHITE, 0.65 * strength * core), alpha);
        }
        let own = panel_body(lit, tone, lower(y), (y - g0) / gh);
        if o.heat <= 0.0 {
            return rgba(own, alpha);
        }
        let plain = panel_body(lit, EyeTone::Other, lower(y), (y - g0) / gh);
        rgba(mix(own, plain, o.heat), alpha)
    };
    #[cfg(test)]
    lid_b_curve_tests::DRAWN.with_borrow_mut(|log| {
        if let Some(log) = log {
            log.push((o.letter.is_some(), mesh.outline.clone()));
        }
    });
    mesh.fill((cx, cy), o.grow, rotate, glow, body);
}

/// Glow coverage at a distance outside the stroke edge.
fn glow_coverage(outside: f32) -> f32 {
    GLOW.windows(2)
        .find(|w| outside >= w[1].0)
        .map_or(GLOW[GLOW.len() - 1].1, |w| {
            let k = (outside - w[1].0) / (w[0].0 - w[1].0);
            lerp(w[1].1, w[0].1, k.min(1.0))
        })
}

/// Squared distance to the segment `a`–`b`.
fn segment_distance2(a: (f32, f32), b: (f32, f32)) -> impl Fn((f32, f32)) -> f32 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let scale = 1.0 / (dx * dx + dy * dy).max(1e-12);
    move |p| {
        let (px, py) = (p.0 - a.0, p.1 - a.1);
        let t = ((px * dx + py * dy) * scale).max(0.0).min(1.0);
        let (ex, ey) = (px - dx * t, py - dy * t);
        ex * ex + ey * ey
    }
}

#[derive(Default)]
struct EyeMesh {
    poly: Vec<(f32, f32)>,
    outline: Vec<(f32, f32)>,
    nodes: Vec<Node>,
    points: Vec<Point>,
    colors: Vec<u32>,
}

/// Spacing of the grid that carries the distance to the eye's outline (logical px).
const CELL: f32 = 3.0;

#[derive(Clone, Copy)]
struct Node {
    /// Distance outside the stroke edge, negative inside it.
    outside: f32,
    /// Nearest outline segment.
    near: usize,
    /// Change of the winding number on the way to this node from its left neighbour.
    winding: i32,
    at: Point,
    color: u32,
}

impl EyeMesh {
    /// Fills the body and its glow from the distance to `outline`, cut along the line `stroke` px outside
    /// it. Distance is single-valued and continuous for any outline, however its samples bunch up, turn
    /// or cross, so the glow has no direction that could flip and no band that could fold.
    fn fill(
        &mut self,
        (cx, cy): (f32, f32),
        stroke: f32,
        place: impl Fn((f32, f32)) -> Point,
        glow: impl Fn(f32, f32) -> u32,
        body: impl Fn((f32, f32)) -> u32,
    ) {
        let Self {
            outline,
            nodes,
            points,
            colors,
            ..
        } = self;
        points.clear();
        colors.clear();
        // Room for the largest eye from the start, so no later frame allocates.
        nodes.reserve(4096);
        points.reserve(24576);
        colors.reserve(24576);
        let m = outline.len();
        let reach = stroke + GLOW[0].0;
        let far = reach + 1.5 * CELL;
        // The grid is anchored to the eye's centre, so it travels with the eye and never crawls over it.
        let (mut left, mut up, mut right, mut down) = (1.0_f32, 1.0_f32, 1.0_f32, 1.0_f32);
        for &(x, y) in outline.iter() {
            (left, right) = (left.max(cx - x), right.max(x - cx));
            (up, down) = (up.max(cy - y), down.max(y - cy));
        }
        let count = |side: f32| ((side + reach) / CELL).ceil() as usize;
        let (left, up) = (count(left), count(up));
        let (cols, rows) = (left + count(right) + 1, up + count(down) + 1);
        let (x0, y0) = (cx - left as f32 * CELL, cy - up as f32 * CELL);
        let xy = |c: usize, r: usize| (x0 + c as f32 * CELL, y0 + r as f32 * CELL);
        nodes.clear();
        nodes.resize(
            cols * rows,
            Node {
                outside: far * far,
                near: 0,
                winding: 0,
                at: Point { x: 0.0, y: 0.0 },
                color: 0,
            },
        );
        let ends = |k: usize| (outline[k % m], outline[(k + 1) % m]);
        for k in 0..m {
            let (a, b) = ends(k);
            let span = |lo: f32, hi: f32, origin: f32, len: usize| {
                let first = ((lo - far - origin) / CELL).ceil().max(0.0) as usize;
                let last = ((hi + far - origin) / CELL).floor().max(0.0) as usize;
                first..(last + 1).min(len)
            };
            let distance2 = segment_distance2(a, b);
            let near = span(a.0.min(b.0), a.0.max(b.0), x0, cols);
            for r in span(a.1.min(b.1), a.1.max(b.1), y0, rows) {
                let (_, y) = xy(0, r);
                let row = &mut nodes[r * cols..(r + 1) * cols];
                for (node, c) in row[near.clone()].iter_mut().zip(near.clone()) {
                    let d2 = distance2(xy(c, r));
                    if d2 < node.outside {
                        (node.outside, node.near) = (d2, k);
                    }
                }
                if (a.1 <= y) != (b.1 <= y) {
                    let x = lerp(a.0, b.0, (y - a.1) / (b.1 - a.1));
                    let c = ((x - x0) / CELL).floor().max(-1.0) as isize + 1;
                    if (c as usize) < cols {
                        nodes[r * cols + c as usize].winding += if a.1 <= y { 1 } else { -1 };
                    }
                }
            }
        }
        for r in 0..rows {
            let mut winding = 0;
            for c in 0..cols {
                let p = xy(c, r);
                let node = &mut nodes[r * cols + c];
                winding += node.winding;
                let distance = node.outside.sqrt();
                node.outside = if winding == 0 { distance } else { -distance } - stroke;
                // Out of reach of every cell that is painted.
                if node.outside > GLOW[0].0 + 1.5 * CELL {
                    continue;
                }
                node.at = place(p);
                node.color = if node.outside < 0.0 {
                    body(p)
                } else {
                    glow(p.1, node.outside)
                };
            }
        }
        let nodes = &*nodes;
        // Where a grid line between nodes on either side meets the stroke edge. The straight guess is
        // corrected with the true distance, always from the same end, so neighbouring triangles agree.
        let cross = |a: usize, b: usize| {
            let (a, b) = (a.min(b), a.max(b));
            let (p, q) = (xy(a % cols, a / cols), xy(b % cols, b / cols));
            let (na, nb) = (&nodes[a], &nodes[b]);
            let (mut lo, mut hi) = ((0.0, na.outside), (1.0, nb.outside));
            let at = |t: f32| (lerp(p.0, q.0, t), lerp(p.1, q.1, t));
            let guess = |lo: (f32, f32), hi: (f32, f32)| lerp(lo.0, hi.0, lo.1 / (lo.1 - hi.1));
            for _ in 0..if stroke > 1.0 { 2 } else { 0 } {
                let t = guess(lo, hi);
                let d2 = [na.near, nb.near]
                    .into_iter()
                    .flat_map(|near| [near + m - 1, near, near + 1])
                    .map(|k| {
                        let (a, b) = ends(k);
                        segment_distance2(a, b)(at(t))
                    })
                    .fold(f32::MAX, f32::min);
                let mid = (t, d2.sqrt() - stroke);
                if (mid.1 < 0.0) == (lo.1 < 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let p = at(guess(lo, hi));
            (place(p), glow(p.1, 0.0), body(p))
        };
        let mut triangle = |corners: [(Point, u32); 3]| {
            for (point, color) in corners {
                points.push(point);
                colors.push(color);
            }
        };
        for r in 0..rows - 1 {
            for c in 0..cols - 1 {
                let k = r * cols + c;
                let cell = [k, k + 1, k + cols + 1, k + cols];
                if cell.iter().all(|&k| nodes[k].outside >= GLOW[0].0) {
                    continue;
                }
                // Diagonals mirror about the centre, so both halves of an eye are cut alike.
                let [a, b, c, d] = if (c < left) == (r < up) {
                    cell
                } else {
                    [k + 1, k + cols + 1, k + cols, k]
                };
                for tri in [[a, b, c], [a, c, d]] {
                    let inside = tri.map(|k| nodes[k].outside < 0.0);
                    let whole = |k: usize| (nodes[k].at, nodes[k].color);
                    let Some(odd) = (0..3).find(|&i| {
                        inside[i] != inside[(i + 1) % 3] && inside[i] != inside[(i + 2) % 3]
                    }) else {
                        triangle(tri.map(whole));
                        continue;
                    };
                    let (tip, u, v) = (tri[odd], tri[(odd + 1) % 3], tri[(odd + 2) % 3]);
                    let (pu, pv) = (cross(tip, u), cross(tip, v));
                    let side =
                        |p: (Point, u32, u32), body: bool| (p.0, if body { p.2 } else { p.1 });
                    let (near, rest) = (inside[odd], !inside[odd]);
                    triangle([whole(tip), side(pu, near), side(pv, near)]);
                    triangle([side(pu, rest), whole(u), whole(v)]);
                    triangle([side(pu, rest), whole(v), side(pv, rest)]);
                }
            }
        }
    }
}

/// Distance is measured inward from either edge, so the two hazards share one pose.
#[derive(Clone, Copy)]
struct ArrowPose {
    inset: f32,
    scale: f32,
    alpha: [f32; 3],
}

#[derive(Clone, Copy)]
struct Arrows {
    side: i8, // 0 = both hazards
    clock: f32,
    phase: f32,
    age: f32,
    exiting: bool,
    from: ArrowPose,
}

/// Travel of the lane-change chevrons per sweep.
const GLIDE: f32 = 4.0;

impl Arrows {
    fn update(previous: Option<Self>, rig: &Rig, clock: f32) -> Option<Self> {
        let tg = &rig.targets;
        let active = if tg.props[p::HZ] > 0.0 {
            Some(0)
        } else if tg.props[p::CHEV] > 0.0 {
            Some(tg.chev_side)
        } else {
            None
        };
        if let Some(side) = active {
            if previous.is_none_or(|a| a.side != side) {
                return Some(Self {
                    side,
                    clock,
                    phase: wrap(clock, 1.2),
                    age: 0.0,
                    exiting: false,
                    from: ArrowPose {
                        inset: 10.0,
                        scale: 0.38,
                        alpha: [0.08; 3],
                    },
                });
            }
        } else if !tg.allow_arrow_exit {
            return None;
        }
        let mut a = previous?;
        // Snapshot the last *painted* phase on release or reversal, never the next blink.
        if a.exiting != active.is_none() {
            a.from = a.pose();
            a.exiting = active.is_none();
            a.age = 0.0;
        }
        let dt = wrap(clock - a.clock, super::player::CLOCK_WRAP as f32);
        // The face clock wraps at 7400 s, partway through a 1.2 s sweep.
        a.phase = wrap(a.phase + dt, 1.2);
        a.age = (a.age + dt).min(1.0);
        a.clock = clock;
        // Allow one f32 clock tick (up to 0.49 ms) at the 200 ms boundary.
        (!a.exiting || a.age < 0.1995).then_some(a)
    }

    fn pose(self) -> ArrowPose {
        if self.exiting {
            let t = self.age / 0.2;
            let travel = if self.side == 0 {
                56.0 * t * (0.4 + 0.6 * t)
            } else {
                // Leave rest with zero initial velocity.
                100.0 * t * t * (2.0 - t)
            };
            let fade = 1.0 - ease((t - 0.55) / 0.45);
            return ArrowPose {
                inset: self.from.inset - travel,
                scale: self.from.scale,
                alpha: self.from.alpha.map(|a| a * fade),
            };
        }
        let t = self.age / 0.32;
        let q = self.phase / 1.2;
        let alpha = std::array::from_fn(|i| {
            let blink = if self.side == 0 {
                if wrap(self.clock, 0.8) < 0.42 {
                    1.0
                } else {
                    0.12
                }
            } else {
                let on = ease((q - (2 - i) as f32 * 0.12) / 0.18);
                let off = 1.0 - ease((q - 0.7) / 0.24);
                0.18 + 0.82 * on.min(off)
            };
            lerp(self.from.alpha[i], blink, ease(self.age / 0.15))
        });
        // A lane change also glides a few pixels outwards with each sweep of light.
        let glide = if self.side == 0 {
            0.0
        } else {
            GLIDE * (ease(q / 0.5) - ease((q - 0.7) / 0.3)) * ease(t)
        };
        ArrowPose {
            inset: self.from.inset * (1.0 - ease(t * 1.4)) - glide,
            scale: lerp(self.from.scale, 1.0, back_out(t)),
            alpha,
        }
    }

    fn draw(self, pen: &mut Pen<'_>, mesh: &mut EyeMesh, amber: Rgb) -> Result<(), Error> {
        let pose = self.pose();
        let hazard = self.side == 0;
        for side in [-1, 1] {
            if !hazard && side != self.side {
                continue;
            }
            let d = f32::from(side);
            let x_at = |inset| if side < 0 { inset } else { W - inset };
            let (tail, tip, h) = if hazard {
                (12.0, 8.0, 24.0)
            } else {
                (9.0, 9.0, 26.0)
            };
            let count = if hazard { 1 } else { 3 };
            let mut paths = [([(0., 0.); 3], 0.); 3];
            for (i, slot) in paths[..count].iter_mut().enumerate() {
                let base = if hazard { 30.0 } else { 34.0 + i as f32 * 20.0 };
                let x = x_at(base + pose.inset);
                let k = pose.scale;
                *slot = (
                    [
                        (x - d * tail * k, 120.0 - h * k),
                        (x + d * tip * k, 120.0),
                        (x - d * tail * k, 120.0 + h * k),
                    ],
                    pose.alpha[i],
                );
            }
            chevrons(pen, mesh, &paths[..count], 9.0 * pose.scale, amber)?;
            // A fixed burst on entry only. No particle list survives a signal change.
            if !self.exiting && self.age < 0.32 {
                let t = self.age / 0.32;
                let k = 1.0 - (1.0 - t).powi(2);
                let a = ease(t * 5.0) * (1.0 - ease((t - 0.3) / 0.7));
                let center = if hazard { 30.0 } else { 54.0 };
                let span = if hazard { 1.0 } else { 1.4 };
                for (dx, dy, r) in [
                    (-20., -21., 1.6),
                    (-5., -36., 2.3),
                    (21., -27., 1.8),
                    (-18., 25., 2.2),
                    (7., 39., 1.5),
                    (24., 17., 2.0),
                ] {
                    let x = x_at(center + pose.inset + dx * span * k);
                    pen.circle(x, 120.0 + dy * span * k, r * (1.0 - 0.6 * t), amber, a)?;
                }
            }
        }
        Ok(())
    }
}

#[test]
fn sweep_across_clock_wrap_and_release() {
    let mut rig = Rig::new();
    rig.targets.props[p::CHEV] = 1.0;
    rig.targets.chev_side = -1;
    let mut arrows = None;
    for t in [7399.5, 7399.75, 7399.999, 0.001] {
        arrows = Arrows::update(arrows, &rig, t);
    }
    let lit = arrows.unwrap().pose();
    assert_eq!(lit.alpha, [1.0; 3]);
    rig.targets.props[p::CHEV] = 0.0;
    rig.targets.allow_arrow_exit = true;
    let release = Arrows::update(arrows, &rig, 0.002).unwrap().pose();
    assert_eq!(release.alpha, lit.alpha);
    assert!((release.inset - lit.inset).abs() < 0.01);
}

pub struct Painter {
    gpu: gpu::Icons,
    arrows: Option<Arrows>,
    /// Blind-spot lines, one clock per side.
    bsd: bsd::Lines,
    mesh: EyeMesh,
    last_blink: f32,
    eye_breath: f32,
    /// Passing-car head turn on screen and its clock, so a warning can release it without a jump.
    turn: (Turn, f32),
    /// The head turn drawn in the last frame, refusal shake included.
    shown_turn: Turn,
    /// Nunito atlases once uploaded; without them text falls back to the renderer's Inter.
    pub glyphs: Option<Glyphs>,
    /// Leaves out the black background, to lay the face over a picture. Off on the device.
    pub transparent_bg: bool,
}

impl Default for Painter {
    fn default() -> Self {
        Self::new()
    }
}

impl Painter {
    pub fn new() -> Self {
        let mut mesh = EyeMesh::default();
        mesh.points.reserve(12288);
        mesh.colors.reserve(12288);
        Self {
            gpu: gpu::Icons::default(),
            arrows: None,
            bsd: bsd::Lines::default(),
            mesh,
            last_blink: 1.0,
            eye_breath: 0.0,
            turn: (Turn::default(), 0.0),
            shown_turn: Turn::default(),
            glyphs: None,
            transparent_bg: false,
        }
    }

    /// Forgets the blind-spot lines' motion (a reset or a seek), so nothing carries over.
    pub fn forget_motion(&mut self) {
        self.bsd = bsd::Lines::default();
    }
    pub fn bsd_lines(&self) -> &bsd::Lines {
        &self.bsd
    }

    fn text_width(&self, pen: &Pen<'_>, face: Face, text: &str, size: f32) -> f32 {
        let measure = |font, text: &str| pen.draw.measure(font, text, size * pen.s, 0.0).x / pen.s;
        if self.glyphs.is_none() {
            return measure(face.fallback(), text);
        }
        text.chars()
            .map(|ch| match glyphs::find(ch) {
                Some((_, cell)) => cell.advance * size,
                None => measure(Font::Pretendard, ch.encode_utf8(&mut [0; 4])),
            })
            .sum()
    }

    /// Keep both lines at one size and preserve the line breaks from the road view.
    /// The head turn drawn in the last frame.
    pub fn shown_turn(&self) -> Turn {
        self.shown_turn
    }

    pub fn offroad_label(&self, draw: &mut dyn Draw, rect: Rect, text: &str) -> Result<(), Error> {
        let scale = (rect.width / W).min(rect.height / H);
        if !scale.is_finite() || scale <= 0.0 {
            return Ok(());
        }
        let mut pen = Pen {
            draw,
            ox: rect.x + rect.width * 0.5,
            oy: rect.y + rect.height * 0.5,
            s: scale,
            calls: 0,
        };
        let width = text
            .lines()
            .map(|line| self.text_width(&pen, Face::Num, line, 54.0))
            .fold(0.0, f32::max);
        let size = 54.0 * ((W - 40.0) / width.max(1.0)).min(1.0);
        let center = (text.lines().count() as f32 - 1.0) * 0.5;
        for (i, line) in text.lines().enumerate() {
            let y = (i as f32 - center) * 1.12 * size;
            self.font_text(
                &mut pen,
                Face::Num,
                line,
                size,
                0.0,
                y,
                Align::Center,
                true,
                false,
                WHITE,
                229.0 / 255.0,
            )?;
        }
        Ok(())
    }

    /// Mockup NUMF / KOF text from the glyph atlas. `y` is the alphabetic baseline, or the em middle
    /// when `middle`; `shaded` adds the digit gradient. Returns the advance width. Falls back to the
    /// renderer's fonts when the atlas is missing or lacks a character.
    #[allow(clippy::too_many_arguments)]
    fn font_text(
        &self,
        pen: &mut Pen<'_>,
        face: Face,
        text: &str,
        size: f32,
        x: f32,
        y: f32,
        align: Align,
        is_middle: bool,
        shaded: bool,
        c: Rgb,
        a: f32,
    ) -> Result<f32, Error> {
        let base = if is_middle {
            y + middle(face) * size
        } else {
            y
        };
        let width = self.text_width(pen, face, text, size);
        if a <= 0.004 || size <= 0.1 {
            return Ok(width);
        }
        let Some(g) = self.glyphs else {
            let cx = match align {
                Align::Left => x + width / 2.0,
                Align::Center => x,
                Align::Right => x - width / 2.0,
            };
            pen.text(text, face.fallback(), size, cx, base - 0.3 * size, c, a)?;
            return Ok(width);
        };
        let x0 = match align {
            Align::Left => x,
            Align::Center => x - width / 2.0,
            Align::Right => x - width,
        };
        let mut pos = x0;
        for ch in text.chars() {
            let Some((face, cell)) = glyphs::find(ch) else {
                // A future character must not switch the entire caption to the fallback font.
                let mut bytes = [0; 4];
                let single = ch.encode_utf8(&mut bytes);
                let w = self.text_width(pen, Face::Ko, single, size);
                pen.text(
                    single,
                    Font::Pretendard,
                    size,
                    pos + w * 0.5,
                    base - 0.3 * size,
                    c,
                    a,
                )?;
                pos += w;
                continue;
            };
            let k = size / face.px_per_em();
            let dest = pen.rect(
                pos - cell.pad * k,
                base - face.baseline() * k,
                cell.width * k,
                face.cell_height() * k,
            );
            let source = Rect {
                x: cell.x,
                y: cell.y,
                width: cell.width,
                height: face.cell_height(),
            };
            let tint = pen.rgba(c, a);
            if shaded {
                // the mockup's own-colour shadowBlur (DSIZE*.05 device px, about sigma 1 logical px):
                // a ring of faint offset copies under the fill
                let halo = pen.rgba(c, a * 0.12);
                for q in 0..8 {
                    let ang = q as f32 * PI / 4.0;
                    let mut d = dest;
                    d.x += ang.cos() * HALO * pen.s;
                    d.y += ang.sin() * HALO * pen.s;
                    pen.calls += 1;
                    pen.draw.image(ImageDraw {
                        id: g.mask,
                        source,
                        destination: d,
                        origin: Point { x: 0.0, y: 0.0 },
                        rotation: 0.0,
                        tint: halo,
                    })?;
                }
            }
            let layers: &[(u32, u32)] = if shaded {
                &[(g.mask, tint), (g.over, rgba(WHITE, a))]
            } else {
                &[(g.mask, tint)]
            };
            for &(id, tint) in layers {
                pen.calls += 1;
                pen.draw.image(ImageDraw {
                    id,
                    source,
                    destination: dest,
                    origin: Point { x: 0.0, y: 0.0 },
                    rotation: 0.0,
                    tint,
                })?;
            }
            pos += cell.advance * size;
        }
        Ok(width)
    }

    /// The set speed at rest in the corner, or the limit that slows the car with the set speed beside
    /// it. A limit still in `landing_flight` from the centre (0 to 1) is drawn there.
    #[allow(clippy::too_many_arguments)]
    fn corner_speeds(
        &self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        pal: &Palette,
        landing_flight: Option<f32>,
        setting_in_flight: bool,
        y: f32,
        k: f32,
    ) -> Result<(), Error> {
        let pair = &rig.pair;
        let k = k * pair.opacity;
        if k <= 0.01 {
            return Ok(());
        }
        let q = pair.split.x;
        let qc = clamp(q, 0.0, 1.0);
        let mut buf = [0u8; 4];
        let limit = format_num(pair.limit, &mut buf);
        let limit_width = limit.len() as f32 * CW * SC;
        let landing_flight = landing_flight
            .filter(|_| rig.targets.corner_target.is_some() || rig.limit_exit == LimitExit::Flying);
        if q > 0.02
            && rig.limit_exit != LimitExit::Burst
            && (landing_flight.is_none() || setting_in_flight)
        {
            // The set speed coming home pushes it off the edge while it folds up.
            let sc = SC * lerp(0.2, 1.0, q);
            let left = CX0 - 14.0 * (1.0 - q.min(1.0));
            for j in 0..limit.len() {
                self.font_text(
                    pen,
                    Face::Num,
                    limit.get(j..j + 1).unwrap_or(""),
                    DSIZE * sc,
                    left + (j as f32 + 0.5) * CW * sc,
                    y.min(CORNER_BOTTOM),
                    Align::Center,
                    false,
                    true,
                    pal.down,
                    k * clamp(q * 1.6, 0.0, 1.0) * pair.limit_fade,
                )?;
            }
        }
        if !pair.has_set || setting_in_flight {
            return Ok(());
        }
        // Growing from the left edge and the baseline keeps the digits on the screen at any size.
        let sc = lerp(
            lerp(SC, corner::side_scale(pair.lift), qc),
            SC * corner::RETURN_PEAK,
            pair.pop,
        );
        // A limit coming in is still larger than its place: leave it more room.
        let room = |at: f32| 22.0 * sin(PI * clamp(at, 0.0, 1.0));
        let room = if rig.limit_exit == LimitExit::Burst {
            room(flown(rig.burst_nm))
        } else {
            landing_flight.map_or(0.0, room) * pair.limit_fade
        };
        let left = CX0 + (limit_width + SIDE_GAP + room) * q.min(1.0);
        let alone = rig.targets.corner_target.is_none() && q <= 0.02;
        let color = if alone {
            rig.colors.get(SPD).copied().unwrap_or(pal.mint)
        } else {
            pal.mint
        };
        let alpha = k * lerp(1.0, corner::side_alpha(pair.lift), qc);
        for (place, digit) in pair.set.iter().enumerate() {
            for (ch, size, shown, dy) in corner_slot(digit, place) {
                let Some(n) = ch.map(usize::from).filter(|_| size > 0.01) else {
                    continue;
                };
                self.font_text(
                    pen,
                    Face::Num,
                    "0123456789".get(n..n + 1).unwrap_or(""),
                    DSIZE * sc * size,
                    left + (pair.set_len - place as f32 - 0.5) * CW * sc,
                    corner_baseline(y, sc, size, dy),
                    Align::Center,
                    false,
                    true,
                    color,
                    alpha * shown,
                )?;
            }
        }
        Ok(())
    }

    /// Batches all high-speed cabin wind streaks into one vertex-coloured mesh (zero per-frame alloc).
    fn paint_cabin_wind(
        &mut self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        frame: crate::wind::WindFrame,
        eye_x: f32,
        eye_y: f32,
        dim_corner: bool,
    ) -> Result<(), Error> {
        use crate::wind::{curve_seeds, main_seeds, num_dim, StreakParams, StreakSeed, WIND_RGB};
        const N: usize = 10;
        const CAP_SEGS: usize = 4;

        self.mesh.points.clear();
        self.mesh.colors.clear();

        let mut push_streak = |angle: f32, side: f32, seed: StreakSeed, p: f32, a0: f32| {
            let Some(st) = StreakParams::eval(frame, angle, side, seed, p, a0, eye_x, eye_y) else {
                return;
            };
            let mut center = [(0.0_f32, 0.0_f32); N + 1];
            for (j, slot) in center.iter_mut().enumerate() {
                let v = st.r + st.len * (j as f32 / N as f32);
                *slot = st.point_at(frame, v);
            }
            let mut tangents = [(1.0_f32, 0.0_f32); N + 1];
            for j in 0..=N {
                let (ax, ay) = center[j.saturating_sub(1)];
                let (bx, by) = center[(j + 1).min(N)];
                let dx = bx - ax;
                let dy = by - ay;
                let len = (dx * dx + dy * dy).sqrt().max(1e-4);
                tangents[j] = (dx / len, dy / len);
            }
            let mut prev_a = Point::default();
            let mut prev_b = Point::default();
            let mut prev_col = 0_u32;
            let mut head_col = 0_u32;
            for j in 0..=N {
                let (px, py) = center[j];
                let (tx, ty) = tangents[j];
                let nx = -ty * st.half_w;
                let ny = tx * st.half_w;
                let pa = pen.pt(px + nx, py + ny);
                let pb = pen.pt(px - nx, py - ny);
                let u = j as f32 / N as f32;
                let dim = if dim_corner { num_dim(px, py) } else { 1.0 };
                let col = rgba(WIND_RGB, st.alpha * u * dim);
                if j > 0 {
                    for (pt, c) in [
                        (prev_a, prev_col),
                        (pa, col),
                        (prev_b, prev_col),
                        (prev_b, prev_col),
                        (pa, col),
                        (pb, col),
                    ] {
                        self.mesh.points.push(pt);
                        self.mesh.colors.push(c);
                    }
                }
                prev_a = pa;
                prev_b = pb;
                prev_col = col;
                head_col = col;
            }
            // Rounded head cap (4-segment semicircle fan, matching front-facing winding).
            let (hx, hy) = center[N];
            let (tx, ty) = tangents[N];
            let (nx, ny) = (-ty, tx);
            let hpt = pen.pt(hx, hy);
            let cap_pt = |k: usize| {
                let th = PI * (k as f32 / CAP_SEGS as f32);
                let (c, s) = (cos(th), sin(th));
                pen.pt(
                    hx + (nx * c + tx * s) * st.half_w,
                    hy + (ny * c + ty * s) * st.half_w,
                )
            };
            let mut q0 = cap_pt(0);
            for k in 1..=CAP_SEGS {
                let q1 = cap_pt(k);
                for pt in [hpt, q0, q1] {
                    self.mesh.points.push(pt);
                    self.mesh.colors.push(head_col);
                }
                q0 = q1;
            }
        };

        let main = main_seeds();
        for seed in main {
            let side = if seed.index % 2 == 1 { 1.0 } else { -1.0 };
            let q = ((seed.index >> 1) as f32 + 0.5) / 6.0;
            let an = (q - 0.5) * 2.1 + (seed.a - 0.5) * 0.2;
            push_streak(an, side, seed, rig.cabin_wind.phase_main[seed.index], 1.0);
        }
        let m = frame.perspective.m;
        if m > 0.02 {
            let curve = curve_seeds();
            for seed in curve {
                let up = if seed.index % 2 == 1 { 1.0 } else { -1.0 };
                let an = up
                    * (PI * 0.5 + ((seed.index >> 1) as f32 - 3.0) * 0.2 + (seed.a - 0.5) * 0.15);
                push_streak(an, 1.0, seed, rig.cabin_wind.phase_curve[seed.index], m);
            }
        }
        pen.mesh(&self.mesh.points, &self.mesh.colors)
    }

    /// Batches the entire tunnel lighting scene into one vertex-coloured mesh (zero per-frame alloc).
    #[allow(clippy::too_many_lines)]
    fn paint_cabin_tunnel(
        &mut self,
        pen: &mut Pen<'_>,
        frame: crate::tunnel::TunnelFrame,
        dim_corner: bool,
    ) -> Result<(), Error> {
        use crate::math::pow;
        use crate::tunnel::{
            ceil_sx, far_alpha, sx, sy, AMB_RGB, DOT_VY, LAMP, LAMP_DZ, LANE_RGB, S0, STRIPE_RGB,
            TILE_RGB, WALL, WARM_RGB,
        };
        use crate::wind::num_dim;

        let k = frame.k;
        let d = frame.perspective.vanish_dx;
        let dim_verts = dim_corner && self.transparent_bg;

        self.mesh.points.clear();
        self.mesh.colors.clear();

        let push_tri = |pts: &mut Vec<Point>,
                        cols: &mut Vec<u32>,
                        a: (Point, u32),
                        b: (Point, u32),
                        c: (Point, u32)| {
            let cross = (b.0.x - a.0.x) * (c.0.y - a.0.y) - (b.0.y - a.0.y) * (c.0.x - a.0.x);
            if cross > 0.0 {
                pts.push(a.0);
                pts.push(c.0);
                pts.push(b.0);
                cols.push(a.1);
                cols.push(c.1);
                cols.push(b.1);
            } else {
                pts.push(a.0);
                pts.push(b.0);
                pts.push(c.0);
                cols.push(a.1);
                cols.push(b.1);
                cols.push(c.1);
            }
        };

        let make_col = |rgb: Rgb, alpha: f32, px: f32, py: f32| -> u32 {
            let a = if dim_verts {
                alpha * num_dim(px, py)
            } else {
                alpha
            };
            rgba(rgb, a)
        };

        // 1. Vault, pale tile bands, yellow stripe, and lane lines with 0.9 px AA feather on edges.
        let mut push_quad = |x0: f32,
                             y0: f32,
                             x1: f32,
                             y1: f32,
                             sa: f32,
                             sb: f32,
                             rgb: Rgb,
                             a: f32,
                             radius: f32,
                             aa: bool| {
            const N: usize = 14;
            let ratio = sb / sa;
            let mut prev = [((Point::default(), 0_u32)); 4];
            for q in 0..=N {
                let s = sa * pow(ratio, q as f32 / N as f32);
                let (p0x, p0y) = (sx(x0, s, d), sy(y0, s, x0));
                let (p1x, p1y) = (sx(x1, s, d), sy(y1, s, x1));
                let dx = p1x - p0x;
                let dy = p1y - p0y;
                let len = (dx * dx + dy * dy).sqrt().max(1e-4);
                let (ux, uy) = (dx / len, dy / len);
                let f = if aa { 0.9 } else { 0.0 };
                let c0 = make_col(rgb, far_alpha(p0x, p0y, d, a, radius), p0x, p0y);
                let c1 = make_col(rgb, far_alpha(p1x, p1y, d, a, radius), p1x, p1y);
                let c_zero = rgba(rgb, 0.0);
                let cur = [
                    (pen.pt(p0x - ux * f, p0y - uy * f), c_zero),
                    (pen.pt(p0x, p0y), c0),
                    (pen.pt(p1x, p1y), c1),
                    (pen.pt(p1x + ux * f, p1y + uy * f), c_zero),
                ];
                if q > 0 {
                    let bands: &[usize] = if aa { &[0, 1, 2] } else { &[1] };
                    for &b in bands {
                        push_tri(
                            &mut self.mesh.points,
                            &mut self.mesh.colors,
                            prev[b],
                            cur[b],
                            prev[b + 1],
                        );
                        push_tri(
                            &mut self.mesh.points,
                            &mut self.mesh.colors,
                            prev[b + 1],
                            cur[b],
                            cur[b + 1],
                        );
                    }
                }
                prev = cur;
            }
        };

        for m in [-1.0_f32, 1.0] {
            push_quad(
                m * 250.0,
                4.0,
                m * 70.0,
                -190.0,
                S0,
                2.6,
                AMB_RGB,
                0.17 * WALL * k,
                400.0,
                false,
            );
            push_quad(
                m * 250.0,
                -30.0,
                m * 250.0,
                -6.0,
                S0,
                2.6,
                TILE_RGB,
                0.15 * WALL * k,
                300.0,
                true,
            );
            push_quad(
                m * 250.0,
                -4.0,
                m * 250.0,
                9.0,
                S0,
                2.6,
                STRIPE_RGB,
                0.62 * WALL * k,
                300.0,
                true,
            );
            push_quad(
                m * 250.0,
                11.0,
                m * 250.0,
                96.0,
                S0,
                2.6,
                TILE_RGB,
                0.11 * WALL * k,
                300.0,
                true,
            );
            push_quad(
                m * 62.0,
                96.0,
                m * 68.0,
                96.0,
                S0,
                2.2,
                LANE_RGB,
                0.34 * WALL * k,
                300.0,
                true,
            );
        }

        // Helper for 2-ring radial glow ellipse (zero texture, smooth radial falloff).
        let mut push_glow_ellipse =
            |cx: f32, cy: f32, rx: f32, ry: f32, rot: f32, a: f32, mid_k: f32| {
                if a <= 0.003 || rx <= 0.2 || ry <= 0.2 {
                    return;
                }
                const SPOKES: usize = 16;
                let (rc, rs) = (cos(rot), sin(rot));
                let center = (pen.pt(cx, cy), make_col(WARM_RGB, a, cx, cy));
                let c_zero = rgba(WARM_RGB, 0.0);
                let ring_pt = |i: usize, scale: f32, alpha: f32| {
                    let th = 2.0 * PI * (i as f32 / SPOKES as f32);
                    let lx = rx * scale * cos(th);
                    let ly = ry * scale * sin(th);
                    let px = cx + lx * rc - ly * rs;
                    let py = cy + lx * rs + ly * rc;
                    let col = if alpha <= 0.0 {
                        c_zero
                    } else {
                        make_col(WARM_RGB, alpha, px, py)
                    };
                    (pen.pt(px, py), col)
                };
                let mut m0 = ring_pt(0, 0.5, a * mid_k);
                let mut o0 = ring_pt(0, 1.0, 0.0);
                for i in 1..=SPOKES {
                    let idx = i % SPOKES;
                    let m1 = ring_pt(idx, 0.5, a * mid_k);
                    let o1 = ring_pt(idx, 1.0, 0.0);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, center, m0, m1);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, m0, o0, m1);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, m1, o0, o1);
                    m0 = m1;
                    o0 = o1;
                }
            };

        // 2. Pools of warm light sliding along the vault.
        for n in 0..11 {
            let z = 0.45 + (n as f32 + 1.0 - frame.lamp_frac) * LAMP_DZ;
            let s = 1.0 / z;
            if !(0.08..=2.0).contains(&s) {
                continue;
            }
            let a = k
                * WALL
                * 0.34
                * clamp((s - 0.08) / 0.25, 0.0, 1.0)
                * clamp((2.0 - s) / 0.6, 0.0, 1.0);
            for m in [-1.0_f32, 1.0] {
                let x = sx(m * 222.0, s, d);
                let y = sy(-78.0, s, 222.0);
                push_glow_ellipse(x, y, 30.0 * s, 74.0 * s, m * 0.32, a, 0.45);
            }
        }

        // 3. Center road floor light pools.
        for n in 0..11 {
            let z = 0.45 + (n as f32 + 1.0 - frame.lamp_frac) * LAMP_DZ;
            let s = 1.0 / z;
            if !(0.1..=1.9).contains(&s) {
                continue;
            }
            let a = k
                * WALL
                * 0.30
                * clamp((s - 0.1) / 0.2, 0.0, 1.0)
                * clamp((1.9 - s) / 0.6, 0.0, 1.0);
            let x = sx(0.0, s, d);
            let y = sy(96.0, s, 0.0);
            push_glow_ellipse(x, y, 120.0 * s, 15.0 * s, 0.0, a, 0.40);
        }

        // 4. Upper ceiling corner dotted guide lines (MODE = 1, upper only, AA circles).
        for n in 0..14 {
            let p = wrap(n as f32 / 14.0 + frame.dot_frac, 1.0);
            let s = 1.0 / (2.5 - 1.7 * p);
            let al = k * pow(sin(PI * clamp(p, 0.001, 0.999)).max(0.0), 0.7);
            let a = 0.42 * al;
            if a <= 0.003 {
                continue;
            }
            let r = 3.3 * s;
            let r_out = r + 0.9;
            let y = DOT_VY - 82.0 * s;
            const SPOKES: usize = 10;
            for m in [-1.0_f32, 1.0] {
                let cx = ceil_sx(m * 238.0, s, d);
                let c_in = make_col(WARM_RGB, a, cx, y);
                let c_zero = rgba(WARM_RGB, 0.0);
                let center = (pen.pt(cx, y), c_in);
                let pt_at = |i: usize, rad: f32, col: u32| {
                    let th = 2.0 * PI * (i as f32 / SPOKES as f32);
                    (pen.pt(cx + rad * cos(th), y + rad * sin(th)), col)
                };
                let mut i0 = pt_at(0, r, c_in);
                let mut o0 = pt_at(0, r_out, c_zero);
                for i in 1..=SPOKES {
                    let idx = i % SPOKES;
                    let i1 = pt_at(idx, r, c_in);
                    let o1 = pt_at(idx, r_out, c_zero);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, center, i0, i1);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, i0, o0, i1);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, i1, o0, o1);
                    i0 = i1;
                    o0 = o1;
                }
            }
        }

        // 5. Center ceiling lamp bars with soft glow and anti-aliased rounded caps.
        let mut push_capsule = |cx: f32,
                                cy: f32,
                                half_len: f32,
                                r_in: f32,
                                r_out: f32,
                                a_in: f32,
                                a_out: f32| {
            let c_in = make_col(WARM_RGB, a_in, cx, cy);
            let c_out = if a_out <= 0.0 {
                rgba(WARM_RGB, 0.0)
            } else {
                make_col(WARM_RGB, a_out, cx, cy)
            };
            // Core rect if r_in == 0 -> fill inner bar; otherwise ring from r_in to r_out.
            const CAP: usize = 6;
            let ring_pt = |side: f32, k: usize, rad: f32, col: u32| {
                // side = -1: left cap (PI/2 .. 3*PI/2), side = +1: right cap (-PI/2 .. PI/2)
                let start = if side < 0.0 { PI * 0.5 } else { -PI * 0.5 };
                let th = start + PI * (k as f32 / CAP as f32);
                (
                    pen.pt(cx + side * half_len + rad * cos(th), cy + rad * sin(th)),
                    col,
                )
            };
            // Top & bottom straight flanks
            let tl_i = (pen.pt(cx - half_len, cy - r_in), c_in);
            let tr_i = (pen.pt(cx + half_len, cy - r_in), c_in);
            let bl_i = (pen.pt(cx - half_len, cy + r_in), c_in);
            let br_i = (pen.pt(cx + half_len, cy + r_in), c_in);
            if r_in <= 0.0 {
                let tl_o = (pen.pt(cx - half_len, cy - r_out), c_out);
                let tr_o = (pen.pt(cx + half_len, cy - r_out), c_out);
                let bl_o = (pen.pt(cx - half_len, cy + r_out), c_out);
                let br_o = (pen.pt(cx + half_len, cy + r_out), c_out);
                push_tri(
                    &mut self.mesh.points,
                    &mut self.mesh.colors,
                    tl_o,
                    bl_o,
                    tr_o,
                );
                push_tri(
                    &mut self.mesh.points,
                    &mut self.mesh.colors,
                    tr_o,
                    bl_o,
                    br_o,
                );
                for side in [-1.0_f32, 1.0] {
                    let ctr = (pen.pt(cx + side * half_len, cy), c_in);
                    let mut p0 = ring_pt(side, 0, r_out, c_out);
                    for j in 1..=CAP {
                        let p1 = ring_pt(side, j, r_out, c_out);
                        push_tri(&mut self.mesh.points, &mut self.mesh.colors, ctr, p0, p1);
                        p0 = p1;
                    }
                }
            } else {
                let tl_o = (pen.pt(cx - half_len, cy - r_out), c_out);
                let tr_o = (pen.pt(cx + half_len, cy - r_out), c_out);
                let bl_o = (pen.pt(cx - half_len, cy + r_out), c_out);
                let br_o = (pen.pt(cx + half_len, cy + r_out), c_out);
                for (a0, a1, b0, b1) in [(tl_i, tr_i, tl_o, tr_o), (bl_i, br_i, bl_o, br_o)] {
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, a0, b0, a1);
                    push_tri(&mut self.mesh.points, &mut self.mesh.colors, a1, b0, b1);
                }
                for side in [-1.0_f32, 1.0] {
                    let mut i0 = ring_pt(side, 0, r_in, c_in);
                    let mut o0 = ring_pt(side, 0, r_out, c_out);
                    for j in 1..=CAP {
                        let i1 = ring_pt(side, j, r_in, c_in);
                        let o1 = ring_pt(side, j, r_out, c_out);
                        push_tri(&mut self.mesh.points, &mut self.mesh.colors, i0, o0, i1);
                        push_tri(&mut self.mesh.points, &mut self.mesh.colors, i1, o0, o1);
                        i0 = i1;
                        o0 = o1;
                    }
                }
            }
        };

        for n in (-1..=11).rev() {
            let z = 0.45 + (n as f32 + 1.0 - frame.lamp_frac) * LAMP_DZ;
            if z < 0.3 {
                continue;
            }
            let s = 1.0 / z;
            if !(0.36..=2.0).contains(&s) {
                continue;
            }
            let a = k
                * LAMP
                * 0.85
                * clamp((s - 0.36) / 0.2, 0.0, 1.0)
                * clamp((2.0 - s) / 0.7, 0.0, 1.0);
            if a <= 0.003 {
                continue;
            }
            let x = ceil_sx(0.0, s, d);
            let y = DOT_VY - 88.0 * s;
            let half_len = 31.0 * s;
            let half_w = 3.25 * s;
            // Soft outer glow (shadowBlur = 11*s, shadowColor = warm(0.8*a))
            push_capsule(x, y, half_len, half_w, half_w + 4.5 * s, a * 0.42, a * 0.16);
            push_capsule(
                x,
                y,
                half_len,
                half_w + 4.5 * s,
                half_w + 11.0 * s,
                a * 0.16,
                0.0,
            );
            // Core rounded bar + 0.85 px AA feather
            push_capsule(x, y, half_len, 0.0, half_w, a, a);
            push_capsule(x, y, half_len, half_w, half_w + 0.85, a, 0.0);
        }

        // 6. Bottom-left corner speed dimming (`num`) on solid background (transparent uses vertex dim).
        if dim_corner && !self.transparent_bg {
            const SPOKES: usize = 16;
            let (cx, cy) = (60.0_f32, 205.0_f32);
            let c_in = rgba(BLACK, 0.9);
            let c_out = rgba(BLACK, 0.0);
            let center = (pen.pt(cx, cy), c_in);
            let pt_at = |i: usize, rad: f32, col: u32| {
                let th = 2.0 * PI * (i as f32 / SPOKES as f32);
                (pen.pt(cx + rad * cos(th), cy + rad * sin(th)), col)
            };
            let mut i0 = pt_at(0, 20.0, c_in);
            let mut o0 = pt_at(0, 90.0, c_out);
            for i in 1..=SPOKES {
                let idx = i % SPOKES;
                let i1 = pt_at(idx, 20.0, c_in);
                let o1 = pt_at(idx, 90.0, c_out);
                push_tri(&mut self.mesh.points, &mut self.mesh.colors, center, i0, i1);
                push_tri(&mut self.mesh.points, &mut self.mesh.colors, i0, o0, i1);
                push_tri(&mut self.mesh.points, &mut self.mesh.colors, i1, o0, o1);
                i0 = i1;
                o0 = o1;
            }
        }

        pen.mesh(&self.mesh.points, &self.mesh.colors)
    }

    /// Draws the whole face. `clock` is a free-running time for idle motion (breathing, blinking,
    /// pulses); scene timing comes from the rig's targets. `yoke` is the uploaded 01F texture, if any.
    #[allow(clippy::too_many_lines)]
    pub fn paint(
        &mut self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        pal: &Palette,
        clock: f32,
        yoke: Option<(u32, f32, f32)>,
    ) -> Result<(), Error> {
        let tg = &rig.targets;
        let t = clock;
        // shadow pass: only the elements the mockup draws with `shadowBlur`
        let v = |k: F| rig.v(k);
        let a = |i: usize| clamp(rig.prop(i), 0.0, 1.0);
        let col = |i: usize| rig.colors.get(i).copied().unwrap_or(WHITE);
        if !self.transparent_bg {
            pen.rrect(0.0, 0.0, W, H, 0.0, BLACK, 1.0)?;
        }
        // Draw beneath the face so urgent graphics always have priority.
        self.gpu.paint(pen, &rig.cues)?;
        // breath from life: its period and depth follow the drive, inhale shorter than exhale
        let br = rig.life.breath;
        let nm = clamp(v(F::Nm), 0.0, 1.2);
        let hop = clamp(v(F::Hop), 0.0, 1.0);
        let jolt = tg.jolt;
        let hop_y = -(sin(t * 6.5)).abs() * 9.0 * hop + jolt.y + tg.eye_bounce_y;
        let fx = 268.0;
        let fy = 112.0 + hop_y + br * 1.2;
        let sep = 128.0 + tg.sep_delta;
        let (gx, gy) = (v(F::Gx), v(F::Gy));
        let gv = rig.spring(F::Gx).v.abs() + rig.spring(F::Gy).v.abs();
        // no squash & stretch during the 도리도리 head shake: at its speed the eyes pulse ±15 %
        // every beat, which reads as wobble (owner 2026-12-11)
        let stretch = if tg.scan_gaze || tg.phone_shake {
            0.0
        } else {
            // restrained (owner 2026-12-15: refined, never jelly)
            clamp(gv / 700.0, 0.0, 0.08)
        };
        let land = hop * (1.0 - sin(t * 6.5).abs()).powi(6) * 0.14;
        let rot = v(F::Rot) + jolt.tilt;
        let bx = v(F::BodyX);
        let by = v(F::BodyY);
        let scale = 1.0 + 0.026 * by;
        let pivot = (fx + 14.0 * bx, fy + 40.0 + 12.0 * by);
        let fy_n = fy - 20.0 * clamp(v(F::Wh), 0.0, 1.0);
        let len = v(F::Nlen).max(1.0);
        let cell_x = |i: f32| fx + (len / 2.0 - i - 0.5) * CW;
        let back = tg.face[F::Nm as usize] < 0.5;
        let glide = flown(nm);
        let pop_p = clamp((0.42 - nm) / 0.3, 0.0, 1.0);
        let pop_g = if pop_p <= 0.0 {
            0.0
        } else {
            1.0 - exp(-4.5 * pop_p) * cos(pop_p * PI * 3.0)
        };
        // Take over only while the eyes are still hidden. A late release during
        // flight must never close eyes that have already started to open.
        let snap = rig.limit_exit == LimitExit::Burst && rig.burst_nm >= 0.42;
        let split = if snap {
            burst_split(rig.burst_age)
        } else {
            1.0
        };
        let e1 = if snap { 0.0 } else { ease(nm / 0.55) };
        let e_a = if snap {
            // Reveal the capsule as the digits close around it.
            let remaining = (CORE - rig.burst_age) / BURST_COLLAPSE;
            ease((24.0 - 71.0 * remaining) / 18.0)
        } else if back {
            if rig.warning_glide || pop_p > 0.0 {
                1.0
            } else {
                0.0
            }
        } else {
            1.0 - ease((nm - 0.36) / 0.24)
        };

        let arrival_eye = tg.greeting.and_then(|(kind, age, _)| {
            (kind == GreetingKind::Arrival).then(|| hud::arrival_eye_pose(age, tg.arrival_mood))
        });
        let e_a = match arrival_eye {
            Some(ap) => e_a * ap.alpha,
            None => e_a,
        };
        let sep = match arrival_eye {
            Some(ap) => ap.sep,
            None => sep,
        };

        // ---- cabin tunnel lighting (behind wind, eyes, digits, and HUD) ----
        {
            let tunnel_frame = rig.cabin_tunnel.frame();
            if tunnel_frame.k > 0.003 {
                self.paint_cabin_tunnel(pen, tunnel_frame, a(p::SPD) > 0.01)?;
            }
        }

        // ---- high-speed cabin wind streaks (behind eyes, digits, and HUD) ----
        {
            let wind_frame = rig.cabin_wind.frame();
            if wind_frame.k > 0.003 {
                let ea = 0.56_f32;
                let hr = (sep * 0.5) / sin(ea);
                let yaw = clamp(gx / 58.0, -0.78, 0.78);
                let pitch = clamp(gy / 60.0, -0.45, 0.45);
                let eye_cx = pivot.0 + (v(F::Sx) + v(F::Jx) + hr * sin(yaw) * cos(ea)) * scale;
                let eye_cy = pivot.1 + (84.0 * sin(pitch) - 40.0) * scale;
                self.paint_cabin_wind(pen, rig, wind_frame, eye_cx, eye_cy, a(p::SPD) > 0.01)?;
            }
        }

        // ---- speed streaks (hard acceleration up, hard braking down) ----
        if a(p::WIND) > 0.01 {
            let k = a(p::WIND);
            let dir = rig.wind_dir;
            // Reuse the eye buffers before eye_mesh clears them. Batch all
            // streaks together: each coloured mesh flushes raylib twice.
            self.mesh.points.clear();
            self.mesh.colors.clear();
            for i in 0..11 {
                let i = i as f32;
                // f64 hash like the browser, so the streak layout matches the mockup
                let h = |a: f64, b: f64, m: f64| {
                    let x = ((f64::from(i) * a + b).sin() * m).abs();
                    (x - x.floor()) as f32
                };
                let (sd, sd2) = (h(91.7, 3.3, 43758.5), h(17.1, 0.7, 9631.3));
                let x = 24.0 + sd * (W - 48.0);
                let l = 44.0 + sd2 * 70.0;
                let sp = 420.0 + sd2 * 300.0;
                let span = H + l + 40.0;
                let ph = wrap(t * sp + sd * span, span);
                let y = if dir > 0.0 {
                    ph - l - 20.0
                } else {
                    H + 20.0 - ph
                };
                let fade = sin(PI * clamp(ph / span, 0.0, 1.0));
                // mockup: a linear gradient along the streak, clear at its tail → .9 at its head
                let half = (3.2 + sd2 * 2.4) / 2.0;
                // One continuous gradient with rounded caps, including the faint tail.
                let row = |j: usize| {
                    let step = j.clamp(3, 8);
                    let th = (j as f32 - step as f32) * PI / 6.;
                    let mid = lerp(half, l - half, (step - 3) as f32 / 5.);
                    let dy = mid + half * sin(th);
                    let dx = half * cos(th).max(0.);
                    let head = if dir > 0. { dy / l } else { 1. - dy / l };
                    let col = pen.rgba([220., 245., 255.], k * 0.55 * fade * 0.9 * head);
                    [(pen.pt(x - dx, y + dy), col), (pen.pt(x + dx, y + dy), col)]
                };
                let mut prev = row(0);
                for j in 1..=11 {
                    let next = row(j);
                    for (pt, col) in [prev[0], next[0], prev[1], prev[1], next[0], next[1]] {
                        self.mesh.points.push(pt);
                        self.mesh.colors.push(col);
                    }
                    prev = next;
                }
            }
            pen.mesh(&self.mesh.points, &self.mesh.colors)?;
        }

        // Suppress idle blinks while asleep or during active tunnel transitions (life restarts its gap).
        let suppress_blink = tg.sleep.is_some() || tg.suppress_blink;
        // The look drives the turn directly. When something else takes the face, ease it out.
        let turn = match tg.pass_pose {
            Some(pose) => pose.turn,
            None if self.turn.0.is_zero() => Turn::default(),
            None => {
                let left = self.turn.0.scaled(exp(-(t - self.turn.1).max(0.0) * 16.0));
                if left.shift.abs() < 0.1 && left.yaw.abs() < 0.002 && t >= self.turn.1 {
                    Turn::default()
                } else {
                    left
                }
            }
        };
        self.turn = (turn, t);
        // The refusal shake rides on top and is never cached: it ends the frame its scene does.
        let turn = Turn {
            yaw: turn.yaw + tg.head_shake,
            ..turn
        };
        self.shown_turn = turn;
        // ---- arrival pin (behind the eyes it falls on and is thrown by) ----
        hud::arrival_pin_behind(pen, rig)?;

        // ---- cheek blush (soft rounded ellipses under both eyes) ----
        let blush = a(p::BLUSH);
        if blush > 0.01 && e_a > 0.01 {
            let ba = blush * e_a;
            let (rc, rs) = (cos(rot), sin(rot));
            for d in [-1.0_f32, 1.0] {
                let lx = fx + d * (sep / 2.0 + 30.0) + gx * 1.1 - pivot.0;
                let ly = fy + 52.0 + gy - pivot.1;
                let bx_p = pivot.0 + (lx * rc - ly * rs) * scale;
                let by_p = pivot.1 + (lx * rs + ly * rc) * scale;
                let rx = 17.0 * blush * scale;
                let ry = 7.0 * blush * scale;
                pen.ellipse(
                    bx_p,
                    by_p,
                    rx + 5.0 * scale,
                    ry + 3.5 * scale,
                    pal.blush,
                    ba * 0.16,
                )?;
                pen.ellipse(bx_p, by_p, rx, ry, pal.blush, ba * 0.56)?;
            }
        }
        // ---- eyes ----
        if e_a > 0.01 {
            // no blinking while the eyes are warning red (owner 2026-12-11); amber warnings still blink
            let red = tg.colors.get(EYE) == Some(&pal.bad);
            // Keep blinks off until the fading spiral is below one alpha step.
            let swirl = v(F::Swirl) * (1.0 - e1);
            let show_swirl = swirl > 0.001;
            let quiet = v(F::LidT) < 0.6 && !show_swirl && v(F::Star) < 0.5 && nm < 0.2 && !red;
            // Freeze both the blink and breathing pose at the last visible frame.
            let doze = tg.sleep.unwrap_or_default();
            let openness = if doze.entering {
                lerp(self.last_blink, 1.0, ease(tg.wake_age.unwrap_or(0.0) / 0.2))
            } else if quiet
                && !tg.acquiring
                && !suppress_blink
                && !tg.pass_pose.is_some_and(|pose| pose.suppress_blink)
            {
                // aperiodic blinks: varied gaps, doubles, half blinks (life.rs); narrowed eyes
                // never blink (owner 2026-12-27)
                lerp(rig.life.openness, 1.0, rig.squint())
            } else {
                1.0
            } * clamp(tg.blink_scale, 0.0, 1.0);
            if tg.sleep.is_none() {
                self.last_blink = openness;
                self.eye_breath = br;
            }
            let breath = lerp(self.eye_breath, br, ease(tg.wake_age.unwrap_or(0.0) / 0.6));
            let eye_y = match arrival_eye {
                Some(ap) => ap.eye_y,
                None => 112.0 + hop_y + breath * 1.2 + doze.breath,
            };
            let (sq_w, sq_h) = squash_scale(rig.life.squash());
            let mut w = match arrival_eye {
                Some(ap) => ap.w,
                None => {
                    v(F::Ew).max(8.0)
                        * sq_w
                        * (1.0 + 0.012 * breath)
                        * (1.0 + stretch)
                        * (1.0 + rot.abs() * 0.35)
                        * (1.0 + land)
                        * (1.0 + 0.4 * jolt.open.abs())
                }
            };
            let mut h = match arrival_eye {
                Some(ap) => ap.h,
                None => {
                    v(F::Eh).max(6.0)
                        * sq_h
                        * (1.0 + 0.015 * breath)
                        * (1.0 - stretch * 0.55)
                        * (1.0 - land)
                        * (1.0 + jolt.open)
                }
            };
            if let Some(psc) = tg.psc {
                w *= psc * (1.0 - 0.12 * tg.pst);
                h *= psc * (1.0 + 0.2 * tg.pst);
            }
            w = lerp(w, sketch::DROOP_WIDTH, clamp(v(F::Droop), 0.0, 1.0));
            let (dw, dh) = (CW * 0.62, CAP * 0.62);
            let sq = sin(PI * e1);
            // Open below the flying digits from the first warning frame.
            // Rise into the normal pose once the last digit clears the left eye.
            let rise = if rig.warning_glide {
                ease((glide - 0.68) / 0.32)
            } else {
                1.0
            };
            if snap {
                // The core is the two eye meshes occupying the same small capsule.
                w = lerp(28.0, w, split);
                h = lerp(16.0, h, split);
            } else if rig.warning_glide {
                w *= lerp(0.5, 1.0, ease(glide / 0.7));
                h = lerp(18.0 + 14.0 * glide, h, rise);
            } else if back {
                let sp = sin(PI * pop_p);
                w *= pop_g * (1.0 - 0.12 * sp);
                h *= pop_g * (1.0 + 0.2 * sp);
            } else {
                w = lerp(w, dw, e1) * (1.0 + 0.22 * sq);
                h = lerp(h, dh, e1) * (1.0 - 0.4 * sq);
            }
            let er = v(F::Er);
            let rad = if back {
                er.min(w / 2.0)
            } else {
                lerp(er.min(w / 2.0), w / 2.0, e1)
            };
            let square = match arrival_eye {
                Some(ap) => ap.square,
                None => clamp(v(F::Square), 0.0, 1.0) * (1.0 - e1),
            };
            let lids = Lids {
                lid_t: clamp(v(F::LidT), 0.0, 1.0) * (1.0 - e1) * (1.0 - 4.0 * jolt.open.max(0.0)),
                tilt: v(F::Tilt) * (1.0 - e1),
                lid_b: clamp(v(F::LidB), 0.0, 1.0) * (1.0 - e1),
                squint_b: clamp(tg.squint_b, 0.0, 0.5) * (1.0 - e1),
                bend: v(F::Bend),
                star: clamp(v(F::Star), 0.0, 1.0) * (1.0 - e1),
                swirl,
                grow: STROKE,
                openness,
                closure: doze.closure,
                pitch: doze.pitch,
                wink: 0.0,
                square,
                park: None,
                letter: None,
                heat: rig.ultra.heat(),
                sketch: Default::default(),
            };
            let mut eye = rig.ultra.tint(col(EYE));
            if tg.pulse_eye {
                let rate = if tg.rate > 0.0 { tg.rate } else { 1.6 };
                eye = mix(
                    eye,
                    [60.0, 8.0, 6.0],
                    0.5 * (0.5 - 0.5 * cos(t * PI * 2.0 * rate)),
                );
            }
            let ea = 0.56;
            let hr = (sep / 2.0) / sin(ea);
            let yaw = clamp(gx / 58.0, -0.78, 0.78);
            let pitch = clamp(gy / 60.0, -0.45, 0.45) + 0.26 * doze.pitch;
            let depth = 1.0 - 0.045 * doze.pitch;
            // When the two arrival eyes flatten and meet into one line, draw one merged eye mesh
            // so their outer glows never double-brighten at the centre.
            if arrival_eye.is_some_and(|ap| ap.sep < ap.w + 2.0 * STROKE) && nm < 0.05 {
                let merged_w = (sep + w) * scale;
                let merged_h = h * scale;
                if merged_w >= 0.5 && merged_h >= 0.5 {
                    let r = rad.min(merged_w / 2.0);
                    let eye_rot = (
                        rot + 0.046 * bx + doze.roll,
                        pivot.0,
                        pivot.1 + (eye_y - fy),
                    );
                    eye_mesh(
                        &mut self.mesh,
                        pen,
                        (fx, eye_y, merged_w, merged_h, r),
                        &lids,
                        1.0,
                        t,
                        eye_rot,
                        eye,
                        e_a,
                        eye_tone_for(pal, tg.colors[EYE]),
                    );
                    pen.mesh(&self.mesh.points, &self.mesh.colors)?;
                }
            } else {
                for (d, mir, cell) in [
                    (-1.0_f32, 1.0_f32, len.round().max(1.0) - 1.0),
                    (1.0, -1.0, 0.0),
                ] {
                let ang = yaw + d * ea;
                let f = cos(ang).max(0.18) / cos(ea);
                let wsc = lerp(1.0, f, 0.36);
                let hsc = cos(pitch * 1.1);
                let asym = 1.0 + v(F::Asym) * (if d < 0.0 { 0.28 } else { -0.22 }) * (1.0 - e1);
                let px = fx + v(F::Sx) + v(F::Jx) + 88.0 * doze.roll + hr * depth * sin(ang);
                let py = eye_y + 84.0 * sin(pitch) + d * yaw * pitch * 10.0;
                let ex = if back { px } else { lerp(px, cell_x(cell), e1) };
                let ey = if back { py } else { lerp(py, fy_n, e1) };
                let ww = w * depth * asym * if back { wsc } else { lerp(wsc, 1.0, e1) };
                let hh = h * asym * if back { hsc } else { lerp(hsc, 1.0, e1) };
                let ex = pivot.0 + (ex - fx) * scale;
                let ey = pivot.1 + (ey - fy - 40.0) * scale;
                let ey = if rise < 1.0 {
                    lerp(198.0, ey, rise)
                } else {
                    ey
                };
                let (ex, ey) = if snap {
                    (lerp(fx, ex, split), lerp(fy_n + 4.0, ey, split))
                } else {
                    (ex, ey)
                };
                let (ww, hh) = (ww * scale, hh * scale);
                let xx = clamp(v(F::Xx), 0.0, 1.15);
                let sq = clamp(v(F::Sq), 0.0, 1.12);
                let ln = clamp(v(F::Ln), 0.0, 1.0);
                let sketch = sketch::Sketch::new(
                    v(F::Droop) * (1.0 - e1),
                    v(F::Level),
                    v(F::Doubt) * (1.0 - e1),
                    d,
                )
                .calm(
                    v(F::Sour) * (1.0 - e1),
                    v(F::Merry) * (1.0 - e1),
                    openness,
                );
                let wk = clamp(v(if d < 0.0 { F::LnL } else { F::LnR }), 0.0, 1.0);
                // Closed-eye curved stroke (petting, morning stretch, night sleep, yawn) or
                // wide `> <` chevrons with a round join (tickle). Fixed-size strips and stack-allocated round_stroke (0 alloc).
                if ln > 0.8 && nm < 0.05 {
                    let z = clamp((ln - 0.8) / 0.2, 0.0, 1.0);
                    let u = (ww * 0.5 - (7.0 - 3.0 * sketch.weight()) * scale).max(4.0);
                    let half = 7.0 * scale;
                    let glow_half = 11.5 * scale;
                    let (rc, rs) = (cos(rot), sin(rot));
                    let xform = |lx: f32, ly: f32| {
                        let px = ex + d * lx;
                        let py = ey + ly;
                        let dx = px - pivot.0;
                        let dy = py - pivot.1;
                        (pivot.0 + dx * rc - dy * rs, pivot.1 + dx * rs + dy * rc)
                    };
                    if sq > 0.02 {
                        // Two straight arms meeting in a round join: a wide `>` / `<`, pointed but not a needle.
                        // Grows with the squeeze at a fixed angle, so it never folds into a hairpin.
                        let grow = lerp(0.5, 1.0, clamp(sq, 0.0, 1.0));
                        let hy = 23.0 * scale * grow;
                        let hx = u * grow;
                        let p0 = xform(hx, -hy);
                        let pc = xform(-hx, 0.0);
                        let p2 = xform(hx, hy);
                        pen.chevron(p0, pc, p2, glow_half, false, eye, e_a * 0.16)?;
                        pen.chevron(p0, pc, p2, half, true, eye, e_a)?;
                    } else {
                        let cq = v(F::Cv) * z * scale;
                        // a sagging eye keeps its curve and light while the stroke takes over
                        let (fall, arch) = sketch.droop_line();
                        let sag = fall * ww;
                        let from = sketch.weight();
                        let tone = eye_tone_for(pal, tg.colors[EYE]);
                        let ink = mix(eye, panel_body(eye, tone, 0.0, 0.5), from);
                        let rim = if tone == EyeTone::Mint { emerald_edge(eye) } else { eye };
                        let rim = mix(eye, rim, from);
                        let p0 = xform(-u, -cq * 0.5 - sag);
                        let pc = xform(0.0, cq * 1.5 - 2.0 * arch * ww);
                        let p2 = xform(u, -cq * 0.5 + sag);
                        let sample = |q: f32| {
                            let inv = 1.0 - q;
                            let px = inv * inv * p0.0 + 2.0 * inv * q * pc.0 + q * q * p2.0;
                            let py = inv * inv * p0.1 + 2.0 * inv * q * pc.1 + q * q * p2.1;
                            let tx = 2.0 * inv * (pc.0 - p0.0) + 2.0 * q * (p2.0 - pc.0);
                            let ty = 2.0 * inv * (pc.1 - p0.1) + 2.0 * q * (p2.1 - pc.1);
                            let len = (tx * tx + ty * ty).sqrt().max(1e-4);
                            ((px, py), (tx / len, ty / len))
                        };
                        let glow_a = e_a * lerp(0.16, 0.3, from);
                        pen.round_stroke(16, glow_half, None, sample, rim, glow_a)?;
                        pen.round_stroke(16, half, None, sample, ink, e_a)?;
                    }
                    continue;
                }
                if xx > 0.02 && nm < 0.05 {
                    let l = lerp(ww, ww * 0.78, xx.min(1.0));
                    let an = xx * PI / 4.0;
                    pen.cross(ex, ey + 3., l * 0.5, an, eye, e_a)?;
                    continue;
                }
                match tg.park_expr {
                    ParkExpr::Question(strength) if strength > 0.05 && nm < 0.05 => {
                        let sc = scale * lerp(0.72, 1.0, strength);
                        let r = 16.5 * sc;
                        let cx = ex;
                        let cy = ey - 14.0 * sc;
                        let sw = 9.0 * sc;
                        let al = e_a * strength;
                        // Hook arc from ~195 deg to ~35 deg (clockwise top loop of '?')
                        let hook = |u: f32| {
                            let a0 = -PI * 0.92;
                            let a1 = PI * 0.38;
                            let a = lerp(a0, a1, u);
                            let px = cx + cos(a) * r;
                            let py = cy + sin(a) * r;
                            let tx = -sin(a);
                            let ty = cos(a);
                            ((px, py), (tx, ty))
                        };
                        pen.round_stroke(18, (sw + 7.0 * sc) * 0.5, None, hook, eye, al * 0.15)?;
                        pen.round_stroke(18, sw * 0.5, None, hook, eye, al)?;
                        // Curved drop to stem
                        let stem_top = (cx + cos(PI * 0.38) * r, cy + sin(PI * 0.38) * r);
                        let stem_mid = (cx, ey + 6.0 * sc);
                        let stem_bot = (cx, ey + 15.0 * sc);
                        pen.line(stem_top, stem_mid, sw + 7.0 * sc, eye, al * 0.15)?;
                        pen.line(stem_mid, stem_bot, sw + 7.0 * sc, eye, al * 0.15)?;
                        pen.line(stem_top, stem_mid, sw, eye, al)?;
                        pen.line(stem_mid, stem_bot, sw, eye, al)?;
                        // Dot
                        pen.circle(cx, ey + 31.0 * sc, 6.2 * sc, eye, al * 0.16)?;
                        pen.circle(cx, ey + 31.0 * sc, 5.2 * sc, eye, al)?;
                        continue;
                    }
                    _ => {}
                }
                let lean = rig.ultra.eye(d);
                let (mut ex, mut ey) = (ex + lean.dx * scale, ey + lean.dy * scale);
                let (mut ww, mut hh) = (ww * lean.sx, hh * lean.sy);
                // The whole outline comes down from the top, so its corners stay round.
                ey += 0.5 * hh * lean.lid;
                hh *= 1.0 - lean.lid;
                let mut park = None;
                if rig.park_in.on() && nm < 0.05 {
                    if d < 0.0 {
                        if let Some(letter) = rig.park_in.letter(fx, eye_y) {
                            let light = letter.size();
                            eye_mesh(
                                &mut self.mesh,
                                pen,
                                (letter.x, letter.y, light.0, light.1, 20.0),
                                &Lids {
                                    letter: Some(letter),
                                    grow: letter.grow,
                                    openness: 1.0,
                                    closure: 0.0,
                                    star: 0.0,
                                    ..lids
                                },
                                1.0,
                                t,
                                (0.0, letter.x, letter.y),
                                eye,
                                e_a,
                                eye_tone_for(pal, tg.colors[EYE]),
                            );
                            pen.mesh(&self.mesh.points, &self.mesh.colors)?;
                        }
                        for (x, y, size) in rig.park_in.sparks() {
                            // gone before it is only a dot
                            if size > 2.5 {
                                twinkle(pen, fx + x, eye_y + y, size, eye, e_a)?;
                            }
                        }
                    }
                    let Some(q) = rig.park_in.eye() else {
                        continue;
                    };
                    ex = lerp(ex, fx + d * q.near, q.pull);
                    ey += q.dy;
                    // the eyes meet at one size, whatever the head was doing
                    let k = rig.park_in.weight();
                    ww = lerp(ww, 66.0, k) * q.sx;
                    hh = lerp(hh, 78.0, k) * q.sy;
                    ey = lerp(ey, eye_y + q.dy, q.pull);
                    park = Some((k, q, d));
                }
                if ww < 2.0 || hh < 2.0 {
                    continue;
                }
                let (ey, hh) = if wk > 0.001 && nm < 0.05 {
                    (ey + 5.0 * wk * scale, lerp(hh, 8.0 * scale, wk))
                } else if ln > 0.01 && nm < 0.05 {
                    (ey, (hh * (1.0 - ln)).max(14.0 * scale))
                } else {
                    (ey, hh)
                };
                let r = (rad * asym).min(ww / 2.0);
                let eye_lids = Lids {
                    park,
                    lid_b: clamp(
                        lids.lid_b + v(if d < 0.0 { F::LbL } else { F::LbR }) * (1.0 - e1),
                        0.0,
                        1.0,
                    ),
                    wink: if nm < 0.05 { wk } else { 0.0 },
                    // a deep lid under a half-formed line would leave sharp corners
                    lid_t: lids.lid_t.min(lerp(1.0, 0.4, sketch.weight())),
                    sketch,
                    ..lids
                };
                // mockup `eyeShape`: own-colour shadow glow + a 6 px stroke, then a top-light /
                // bottom-shade gradient clipped to the eye — one vertex-coloured mesh per eye.
                let eye_rot = (
                    rot + 0.046 * bx + doze.roll,
                    pivot.0,
                    pivot.1 + (eye_y - fy),
                );
                eye_mesh(
                    &mut self.mesh,
                    pen,
                    (ex, ey, ww, hh, r),
                    &eye_lids,
                    mir,
                    t,
                    // Both lids rotate around one centre. Keep breathing vertical.
                    eye_rot,
                    eye,
                    e_a,
                    if tg.colors[EYE] == pal.eye_on {
                        EyeTone::Mint
                    } else if tg.colors[EYE] == pal.eye_high {
                        EyeTone::High
                    } else if [pal.eye_eco, pal.eye_safe].contains(&tg.colors[EYE]) {
                        EyeTone::Mode
                    } else if tg.colors[EYE] == pal.eye {
                        EyeTone::Warm
                    } else {
                        EyeTone::Other
                    },
                );
                if !turn.is_zero() {
                    for point in &mut self.mesh.points {
                        let (x, y) =
                            turn.apply((point.x - pen.ox) / pen.s, (point.y - pen.oy) / pen.s);
                        *point = pen.pt(x, y);
                    }
                }
                let mesh = &self.mesh;
                pen.mesh(&mesh.points, &mesh.colors)?;
                if show_swirl {
                    // Follow the same rotating pivot as the eye, including while the spring settles.
                    let (angle, px, py) = eye_rot;
                    let (c, s) = (cos(angle), sin(angle));
                    let cx = px + (ex - px) * c - (ey - py) * s;
                    let cy = py + (ex - px) * s + (ey - py) * c;
                    let phase = swirl_phase(t, mir);
                    // mockup: one 60-step round-capped stroke; separate segments overlapped at each
                    // joint and the coarse steps showed as a broken, beaded spiral
                    let pts: [(f32, f32); 61] = std::array::from_fn(|i| {
                        let q = i as f32 / 60.0;
                        let (dx, dy) = swirl_dir(q, phase);
                        let r2 = q * ww.min(hh) * 0.46;
                        let point = (cx + dx * r2, cy + dy * r2);
                        if turn.is_zero() {
                            point
                        } else {
                            turn.apply(point.0, point.1)
                        }
                    });
                    // Keep the strip continuous at small widths and fade the last quarter in alpha.
                    let width = 5.0 * lids.swirl.clamp(0.25, 1.0);
                    let alpha = e_a * (lids.swirl / 0.25).min(1.0);
                    stroke_strip(pen, &pts, width, BLACK, alpha, true)?;
                }
                }
            }
        }

        if let Some(age) = tg.zzz_age {
            // Three evenly spaced births per breath. Stay between the light and right HUD.
            for i in 0..3 {
                let elapsed = age - i as f32 * Doze::BREATH / 3.0;
                if elapsed < 0.0 {
                    continue;
                }
                let u = (elapsed % Doze::BREATH) / Doze::BREATH;
                let alpha = rig.doze_weight() * ease(u / 0.14) * ease((1.0 - u) / 0.24);
                let x = 339.0 + 53.0 * u;
                let y = 101.0 - 68.0 * u;
                let r = 3.6 + 4.6 * u;
                pen.sleep_letter(x, y, r, col(EYE), alpha * 0.68, alpha * 0.07)?;
            }
        }
        if let Some((age, is_touch_burst)) = tg.wake_pops {
            let eye = col(EYE);
            if is_touch_burst {
                // Touch wake: radial "팡" pop burst outward around the face.
                let u = clamp(age / 0.52, 0.0, 1.0);
                if u < 1.0 {
                    let fade = (1.0 - ease(u)).max(0.0);
                    for i in 0..8 {
                        let ang = i as f32 * (PI * 2.0 / 8.0) + 0.22;
                        let dist = lerp(58.0, 128.0, ease(u));
                        let px = fx + cos(ang) * dist;
                        let py = fy + sin(ang) * (dist * 0.62);
                        let r = lerp(5.4, 1.8, u);
                        pen.circle(px, py, r + 3.0, eye, fade * 0.16)?;
                        pen.circle(px, py, r, eye, fade * 0.88)?;
                    }
                }
            } else {
                // Park sleep wake: 3 sequential "뽁뽁뽁" bubble pops where zzz floated.
                const POPS: [(f32, f32, f32); 3] = [
                    (346.0, 92.0, 0.00),
                    (368.0, 70.0, 0.16),
                    (392.0, 48.0, 0.32),
                ];
                for &(bx, by, start) in &POPS {
                    let u = (age - start) / 0.38;
                    if !(0.0..1.0).contains(&u) {
                        continue;
                    }
                    let fade = (1.0 - ease(u)).max(0.0);
                    let spread = lerp(3.0, 16.0, ease(u));
                    for j in 0..4 {
                        let a = j as f32 * (PI * 0.5) + 0.4;
                        let r = lerp(3.8, 1.4, u);
                        pen.circle(
                            bx + cos(a) * spread,
                            by + sin(a) * spread,
                            r,
                            eye,
                            fade * 0.85,
                        )?;
                    }
                }
            }
        }

        // ---- digits grow out of the eye blobs ----
        let mut num = [0u8; 4];
        let digits = format_num(tg.val, &mut num);
        let base = fy_n + CAP / 2.0 + 4.0;
        let n_dig = digits.len();
        if rig.number_age > 0.0 && !back {
            // The whole number pops about its middle while it rises into place.
            let sc = cue::pop(rig.number_age, 0.78, 1.05, NUMBER_IN);
            let rise = 7.0 * (1.0 - ease(rig.number_age / NUMBER_IN));
            let rev = rig.number_alpha();
            for (place, digit) in rig.digits.iter().enumerate() {
                if digit.current.is_none() && digit.previous.is_none() {
                    continue;
                }
                let x = fx + (cell_x(place as f32) - fx) * sc;
                let glyph_mid = base - CAP / 2.0;
                let mut draw_digit =
                    |ch: Option<u8>, size: f32, alpha: f32, dy: f32| -> Result<(), Error> {
                        if let (Some(n), true) = (ch, size > 0.01 && alpha > 0.01) {
                            let n = usize::from(n);
                            self.font_text(
                                pen,
                                Face::Num,
                                "0123456789".get(n..n + 1).unwrap_or(""),
                                DSIZE * sc * size,
                                x,
                                fy_n + rise + (glyph_mid + dy - fy_n) * sc + CAP / 2.0 * sc * size,
                                Align::Center,
                                false,
                                true,
                                col(NUM),
                                rev * alpha,
                            )?;
                        }
                        Ok(())
                    };
                for (ch, size, alpha, dy) in slot(digit, place) {
                    draw_digit(ch, size, alpha, CAP * dy)?;
                }
            }
        }
        // owner: when the number settles and starts shrinking back, a small sparkle pops around it ("confirmed")
        if rig.confirm_time < CONFIRM && n_dig > 0 {
            let k = rig.confirm_time / CONFIRM;
            let mid = (0..n_dig).map(|i| cell_x(i as f32)).sum::<f32>() / n_dig as f32;
            let (my, span) = (base - CAP / 2.0, CW * n_dig as f32 / 2.0 + CAP * 0.35);
            let tint = mix(col(NUM), [255.0; 3], 0.55);
            for i in 0..6 {
                let an = -PI / 2.0 + i as f32 * PI / 3.0 + 0.35;
                let r = lerp(0.55, 1.0, ease(k * 1.4)) * span;
                let size =
                    7.5 * sin(PI * clamp(k * 1.15, 0.0, 1.0)) * if i % 2 == 0 { 1.0 } else { 0.7 };
                let alpha = 1.0 - ease_in(k);
                twinkle(
                    pen,
                    mid + cos(an) * r,
                    my + sin(an) * r * 0.62,
                    size,
                    tint,
                    alpha,
                )?;
            }
        }

        // ---- 01F yoke rises from the bottom edge, two mint hands grab its sides ----
        let wh = clamp(v(F::Wh), 0.0, 1.1);
        if wh > 0.01 {
            let pulse = if tg.rate > 0.0 {
                0.5 + 0.5 * cos(t * PI * 2.0 * tg.rate)
            } else {
                1.0
            };
            let r = 64.0;
            let yc = lerp(H + 100.0, 190.0, wh);
            let tint = mix(col(WHEEL), BLACK, 1.0 - (0.45 + 0.55 * pulse));
            if let Some((id, tw, th)) = yoke {
                let (w, h) = (
                    tw / super::yoke::PX_PER_UNIT * r,
                    th / super::yoke::PX_PER_UNIT * r,
                );
                let center = pen.pt(fx, yc);
                pen.calls += 1;
                pen.draw.image(ImageDraw {
                    id,
                    source: Rect {
                        x: 0.0,
                        y: 0.0,
                        width: tw,
                        height: th,
                    },
                    destination: Rect {
                        x: center.x,
                        y: center.y,
                        width: w * pen.s,
                        height: h * pen.s,
                    },
                    origin: Point {
                        x: w * pen.s / 2.0,
                        y: h * pen.s * super::yoke::CENTER_Y,
                    },
                    rotation: v(F::Wrot).to_degrees(),
                    tint: pen.rgba(tint, clamp(wh, 0.0, 1.0)),
                })?;
            }
            let drop = ease(clamp((rig.grip_time - 0.12) / 0.55, 0.0, 1.0));
            let bob = sin(t * PI * 2.0 / 1.1) * 3.0 * (1.0 - drop);
            let land = sin(PI * clamp((rig.grip_time - 0.55) / 0.35, 0.0, 1.0));
            let (rc, rs) = (cos(v(F::Wrot)), sin(v(F::Wrot)));
            for d in [-1.0, 1.0] {
                let hx = d * (lerp(r + 38.0, r + 8.0, drop) + bob + r * 0.04);
                let hy = -r * 0.14;
                let (x, y) = (fx + hx * rc - hy * rs, yc + hx * rs + hy * rc);
                pen.ellipse(
                    x,
                    y,
                    15.0 * (1.0 - 0.28 * land),
                    15.0 * (1.0 + 0.28 * land),
                    pal.mint,
                    clamp(wh, 0.0, 1.0),
                )?;
            }
        }

        // ---- face accessories ----
        let (ew, eh) = (v(F::Ew), v(F::Eh));
        if a(p::SWEAT) > 0.01 {
            let k = a(p::SWEAT);
            // Tangent hull of the two original rounded droplets (zero heap alloc).
            let join = atan2(3.5, (36_f32 - 3.5 * 3.5).sqrt());
            let count = tg.sweat_count.min(2);
            if count > 0 {
                const DROPS: [(f32, f32, f32, f32); 2] =
                    [(1.0, 14.0, -0.38, 1.15), (-1.0, 14.0, -0.26, 0.92)];
                for (i, &(side, dx, dy, sz)) in DROPS.iter().take(usize::from(count)).enumerate() {
                    let q = wrap(t * 0.65 + i as f32 * 0.42, 1.0);
                    let x = fx + side * (sep / 2.0 + ew / 2.0 + dx) + gx * 1.4;
                    let y = fy + gy + dy * 90.0 + q * 22.0;
                    let sc = k * sz;
                    pen.spans::<19>(
                        |j| {
                            let small = j < 7;
                            let (r, o_y, th) = if small {
                                (4.5, -6., lerp(-PI * 0.5, -join, j as f32 / 6.))
                            } else {
                                (8., 0., lerp(-join, PI * 0.5, (j - 7) as f32 / 11.))
                            };
                            let h = r * sc * cos(th).max(0.);
                            (y + sc * (o_y + r * sin(th)), x - h, x + h)
                        },
                        pal.sweat,
                        k * (1.0 - q * q),
                    )?;
                }
            } else {
                let q = wrap(t * 0.55, 1.0);
                let (x, y) = (
                    fx + sep / 2.0 + ew / 2.0 + 14.0 + gx * 1.6,
                    fy - eh / 2.0 - 12.0 + gy * 1.2 - (1.0 - k) * 30.0 + q * 18.0,
                );
                pen.spans::<19>(
                    |i| {
                        let small = i < 7;
                        let (r, dy, th) = if small {
                            (4.5, -6., lerp(-PI * 0.5, -join, i as f32 / 6.))
                        } else {
                            (8., 0., lerp(-join, PI * 0.5, (i - 7) as f32 / 11.))
                        };
                        let h = r * k * cos(th).max(0.);
                        (y + k * (dy + r * sin(th)), x - h, x + h)
                    },
                    pal.sweat,
                    k * (1. - q * 0.6),
                )?;
            }
        }
        if a(p::EXCL) > 0.01 {
            let k = a(p::EXCL);
            let x = if nm > 0.5 {
                fx + len / 2.0 * CW + 16.0
            } else {
                fx + sep / 2.0 + ew / 2.0 + 20.0
            };
            let y = fy - eh / 2.0 - 4.0;
            let c = if tg.rate > 2.0 { pal.bad } else { col(EYE) };
            pen.rrect(x - 6.0 * k, y - 28.0 * k, 12.0 * k, 32.0 * k, 6.0 * k, c, k)?;
            pen.circle(x, y + 15.0 * k, 6.5 * k, c, k)?;
        }
        if a(p::SPARK) > 0.01 {
            let k = a(p::SPARK);
            for (dx, dy, ph) in [
                (-1.3, -0.8, 0.0),
                (1.35, -0.95, 1.4),
                (1.5, 0.45, 2.3),
                (-1.45, 0.5, 0.8),
            ] {
                let tw = 0.5 + 0.5 * sin(t * 4.0 + ph);
                twinkle(
                    pen,
                    fx + dx * sep * k,
                    fy + dy * 62.0 * k,
                    (3.0 + 8.0 * tw) * k,
                    pal.fg,
                    k,
                )?;
            }
        }

        // ---- the set speed in the bottom-left corner ----
        let beside = back && nm > 0.02 && tg.setting_up();
        let (left, scale) = if beside {
            let width = format_num(rig.pair.limit, &mut [0; 4]).len() as f32 * CW * SC;
            (CX0 + width + SIDE_GAP, corner::side_scale(rig.pair.lift))
        } else {
            (CX0, SC)
        };
        let corner = |i: f32| left + (len.round() - i - 0.5) * CW * scale;
        // Slide the target left before it descends into the set speed's row. Advance
        // the whole number, keeping the digit spacing and scale on the original clock.
        // A release mid-flight must continue from the same position.
        let lead = |at: f32| {
            let distance = fx - (CX0 + len.round() * 0.5 * CW * SC);
            distance * at * at * (1.0 - at)
        };
        let digit_at = |j: usize| digits.get(j..j + 1).unwrap_or("");
        if rig.limit_exit == LimitExit::Burst {
            // Where the number was: in the centre, or on its way to the corner.
            let ek = flown(rig.burst_nm);
            let ink = mix(col(NUM), rig.burst_ink, ek);
            let size = lerp(1.0, SC, ek);
            let at = (
                lerp(fx, CX0 + len.round() * 0.5 * CW * SC, ek) - lead(ek),
                lerp(base, CY0, ek) - sin(PI * ek) * 28.0 - CAP * 0.5 * size,
            );
            // Close to the corner only the digits go, clear of the set speed.
            let room = 1.0 - ease(ek / 0.4);
            let swell = 1.0 - ease_in(1.0 - rig.burst_age / BURST_SWELL);
            let collapse = clamp((rig.burst_age - BURST_SWELL) / BURST_COLLAPSE, 0.0, 1.0);
            let pull = collapse * collapse;
            let sc = (1.0 + 0.12 * swell * room) * (1.0 - pull);
            // Close the gap slightly ahead of the outlines so they fuse into the core.
            let spread = sc * (1.0 - 0.36 * pull);
            for j in 0..n_dig {
                let i = (n_dig - 1 - j) as f32;
                self.font_text(
                    pen,
                    Face::Num,
                    digit_at(j),
                    DSIZE * size * sc,
                    at.0 + (cell_x(i) - fx) * size * spread,
                    at.1 + CAP * 0.5 * size * sc,
                    Align::Center,
                    false,
                    true,
                    ink,
                    1.0 - ease((collapse - 0.75) / 0.25),
                )?;
            }
        } else if back && nm > 0.02 {
            // With no speed waiting in the corner there is nowhere to fly to: it fades where it is.
            let lands = rig.warning_glide || tg.props[p::SPD] > 0.0;
            let (ek, gone) = if lands { (glide, 0.0) } else { (0.0, glide) };
            let sc = lerp(1.0, 0.82, gone);
            // Beside a limit it lands as the corner pair draws it there, so nothing flips on landing.
            let (ink, fade) =
                corner::landing(beside, col(NUM), col(SPD), pal.mint, ek, rig.pair.lift);
            // While the centre was occupied the corner limit already faded out.
            // A fresh return owns its alpha until absorbed by the set speed.
            let (ink, fade) = match rig.limit_exit {
                LimitExit::None | LimitExit::Burst => (ink, fade),
                // Finish before the returning glyphs overlap the growing set speed.
                LimitExit::Fading => (col(NUM), 1.0 - ease(ek / 0.8)),
                LimitExit::Flying => (col(NUM), rig.pair.limit_fade),
            };
            let landing_limit = tg.corner_target.is_some() || rig.limit_exit == LimitExit::Flying;
            let advance = if !beside && landing_limit && rig.pair.has_set {
                lead(ek)
            } else {
                0.0
            };
            for j in 0..n_dig {
                let i = (n_dig - 1 - j) as f32;
                self.font_text(
                    pen,
                    Face::Num,
                    digit_at(j),
                    DSIZE * lerp(1.0, scale, ek) * sc,
                    lerp(fx + (cell_x(i) - fx) * sc, corner(i), ek) - advance,
                    lerp(base - CAP * 0.5 * (1.0 - sc), CY0, ek) - sin(PI * ek) * 28.0,
                    Align::Center,
                    false,
                    true,
                    ink,
                    fade * (1.0 - gone),
                )?;
            }
        }
        if a(p::SPD) > 0.01 {
            let k = a(p::SPD);
            let y = lerp(CORNER_BOTTOM, CY0, k);
            let num_active = nm > 0.02;
            let landing_flight = (back && nm > 0.02).then_some(glide);
            let setting_in_flight =
                ((!back && rig.number_age > 0.0) || (back && nm > 0.02)) && tg.setting_up();
            // set speed ⇄ lateral-only dash cross-fade, each sliding a little as it goes
            let dash = a(p::DASH);
            if dash > 0.01 && !num_active {
                for i in 0..2 {
                    let x = CX0 + (1.5 - i as f32) * CW * SC;
                    self.font_text(
                        pen,
                        Face::Num,
                        "-",
                        DSIZE * SC,
                        x,
                        y + (1.0 - dash) * 10.0,
                        Align::Center,
                        false,
                        true,
                        col(SPD),
                        k * dash,
                    )?;
                }
            }
            if dash < 0.99 {
                self.corner_speeds(
                    pen,
                    rig,
                    pal,
                    landing_flight,
                    setting_in_flight,
                    y + dash * 10.0,
                    k * (1.0 - dash),
                )?;
            }
        }
        if a(p::ZZ) > 0.01 {
            for i in 0..3 {
                let ph = wrap(t * 0.38 - i as f32 / 3.0, 1.0);
                let z = 18.0 + ph * 26.0;
                let k = back_out(clamp(ph * 4.0, 0.0, 1.0));
                let al = a(p::ZZ)
                    * (ph * 5.0).min(1.0)
                    * (1.0 - ease_in(clamp((ph - 0.6) / 0.4, 0.0, 1.0)));
                let x = fx + sep / 2.0 + 56.0 + ph * 70.0 + sin(ph * 7.0 + i as f32) * 7.0;
                // With round caps the height is 2.52r, matching the old 0.73em cap height.
                let y = fy - 18.0 - ph * 92.0;
                pen.sleep_letter(x, y, z * k * 0.29, pal.fg, al, 0.0)?;
            }
        }
        if a(p::PROG) > 0.01 {
            let k = v_prop(rig, p::PROG);
            for i in 0..3 {
                let ph = sin(t * 5.0 - i as f32 * 0.7).max(0.0);
                pen.circle(
                    fx + (i as f32 - 1.0) * 30.0,
                    174.0 - ph * 10.0,
                    7.0 * k,
                    pal.fg,
                    1.0,
                )?;
            }
        }
        self.caption(pen, rig, pal, fx, t)?;

        // ---- top-row and edge props ----
        if a(p::HORIZON) > 0.01 {
            let k = a(p::HORIZON);
            let (hw, y) = (230.0, 184.0);
            let (c, s) = (cos(tg.hz_tilt), sin(tg.hz_tilt));
            let at = |u: f32, w: f32| (fx + u * c - w * s, y + u * s + w * c);
            let pc = if tg.hz_pct < 0. {
                1.
            } else {
                clamp(tg.hz_pct / 100., 0., 1.)
            };
            // The tick bars own the end pixels. Both track colours meet
            // along the same round progress cap, with no bright overlap.
            let edge = hw * 0.5 - 1.5;
            for active in [false, true] {
                let mut track = [Point::default(); 22];
                for (i, pair) in track.chunks_exact_mut(2).enumerate() {
                    let th = i as f32 * PI / 10.;
                    let split = clamp(lerp(-edge - 2., edge, pc) + 2. * sin(th), -edge, edge);
                    let (l, r) = if active {
                        (-edge, split)
                    } else {
                        (split, edge)
                    };
                    for (pt, u) in pair.iter_mut().zip([r, l]) {
                        let (x, y) = at(u, -2. * cos(th));
                        *pt = pen.pt(x, y);
                    }
                }
                pen.strip(&track, tg.hz_col, k * if active { 0.95 } else { 0.28 })?;
            }
            for d in [-1.0, 1.0] {
                pen.line(
                    at(d * hw / 2.0, -7.0),
                    at(d * hw / 2.0, 7.0),
                    3.0,
                    tg.hz_col,
                    k * 0.6,
                )?;
            }
        }
        // A warning must be visible even on the first frame of the gauge's entrance.
        if tg.dm_m > 0.0 || a(p::DMG) > 0.01 {
            let k = a(p::DMG).max(tg.dm_m);
            let (pw, gap, y, h) = (10.0, 5.0, 72.0, 16.0);
            let x0 = 18.0;
            let gaps = rig.dm_gaps.map(|gap| gap.phase());
            if tg.dm_m > 0.0 || gaps != [1.0; 5] {
                // Only warning transitions move both ends. During amber recovery
                // the newly attached cell springs left into the preceding gap.
                let (left_kick, right_kick) = gauge_end_kicks(rig, gaps);
                // Draw a single span across every uninterrupted run of yellow.
                let mut first = 0;
                for (i, right) in gaps.into_iter().chain([1.0]).enumerate() {
                    if right <= 0.0 && tg.dm_orange.unwrap_or(0.0) <= i as f32 {
                        continue;
                    }
                    let left = if first == 0 { 1.0 } else { gaps[first - 1] };
                    let l = if first < 5 && rig.dm_gaps[first].local_join && gaps[first] < 0.0 {
                        1.5 * clamp(-gaps[first] / 0.175, 0.0, 1.0) * ease(left)
                    } else if first == 0 {
                        left_kick
                    } else {
                        0.0
                    };
                    let r = if i == 5 { right_kick } else { 0.0 };
                    let x = x0 + first as f32 * (pw + gap) - l;
                    let width = pw + (i - first) as f32 * (pw + gap) + l + r;
                    let t = ease(tg.dm_orange.unwrap_or(0.0) - first as f32);
                    let col = if tg.dm_m > 0.0 {
                        mix(tg.dm_col, [255.0, 132.0, 28.0], t)
                    } else {
                        pal.fg
                    };
                    let glow = 0.25 + 0.4 * t * (1.0 - t) * ease(right);
                    let fill = clamp(tg.dm_n - first as f32, 0.0, 1.0);
                    pen.gauge_span(
                        x,
                        y,
                        width,
                        h,
                        gap,
                        left,
                        right,
                        col,
                        k * glow * tg.dm_m,
                        k * (0.14 + 0.86 * fill),
                    )?;
                    first = i + 1;
                }
            } else {
                for i in 0..6 {
                    let x = x0 + i as f32 * (pw + gap);
                    let fill = clamp(tg.dm_n - i as f32, 0.0, 1.0);
                    pen.rrect(x, y - h / 2.0, pw, h, 4.5, WHITE, k * 0.14)?;
                    if fill > 0.0 {
                        pen.rrect(x, y - h / 2.0, pw, h, 4.5, pal.fg, k * fill)?;
                    }
                }
            }
        }
        if a(p::LOCK) > 0.01 {
            let (k, y, x) = (a(p::LOCK), 74.0, 32.0);
            pen.zoom((x, y), grow(rig, p::LOCK), |pen| {
                if tg.lock_ref {
                    for d in [-1.0, 1.0] {
                        pen.circle(x + d * 12.0, y, 6.5, pal.bad, k)?;
                    }
                } else {
                    pen.arc(x, y, 11.0, 4.0, 0.0, PI * 2.0, WHITE, k * 0.16)?;
                    // Keep the round caps inside the progress interval. Reserve
                    // one visible pixel of track until the completed ring takes over.
                    let progress = clamp(tg.lock_p, 0.0, 1.0);
                    let mut sweep = 2.0 * PI * progress;
                    let inset = if progress < 1.0 {
                        sweep = sweep.min(2.0 * PI - 1.0 / 11.0);
                        (2.0_f32 / 11.0).asin().min(sweep * 0.25)
                    } else {
                        0.0
                    };
                    pen.arc(
                        x,
                        y,
                        11.0,
                        4.0,
                        -PI / 2.0 + inset,
                        -PI / 2.0 + sweep - inset,
                        pal.dim,
                        k,
                    )?;
                }
                Ok(())
            })?;
        }
        hud::wifi(pen, rig, pal)?;
        let icon_k = |i: usize| v_prop(rig, i);
        if a(p::I_FACE) > 0.01 {
            let k = icon_k(p::I_FACE) * 1.35;
            let c = match tg.face_icon {
                FaceIcon::Found => pal.mint,
                FaceIcon::Lost => pal.amber,
                FaceIcon::Search => pal.fg,
            };
            let al = a(p::I_FACE)
                * if tg.face_icon == FaceIcon::Search {
                    0.55 + 0.45 * sin(t * 3.0).powi(2)
                } else {
                    1.0
                };
            let (x, y) = (fx, 30.0 + 4.0 * k);
            // Leave one stroke-space pixel between the head and shoulders
            // so the pulsing search icon never double-blends at the neck.
            pen.arc(x, y - 8.5 * k, 8.0 * k, 3.5 * k, 0.0, PI * 2.0, c, al)?;
            pen.arc(
                x,
                y + 18.5 * k,
                14.5 * k,
                3.5 * k,
                PI * 1.12,
                PI * 1.88,
                c,
                al,
            )?;
            if tg.face_icon == FaceIcon::Lost {
                self.font_text(
                    pen,
                    Face::Num,
                    "?",
                    20.0 * k,
                    x + 22.0 * k,
                    y - 2.0 * k,
                    Align::Center,
                    false,
                    false,
                    c,
                    al,
                )?;
            }
        }
        self.top_icon(pen, rig, pal, fx)?;
        if a(p::FCWCAR) > 0.01 {
            let k = a(p::FCWCAR);
            let sh = sin(t * 40.0) * 2.2;
            let sc = lerp(0.6, 1.12, k);
            let y0 = lerp(-40.0, 36.0, k);
            car_rear(pen, fx + sh, y0, sc, (pal.bad, pal.bad), k, 0.2, 1.0, None)?;
        }
        if a(p::PUFF) > 0.01 {
            let pk = a(p::PUFF);
            for i in 0..3 {
                let i = i as f32;
                let u = clamp((tg.puff_t - 0.18 - i * 0.08) / 0.6, 0.0, 1.0);
                if u <= 0.0 || u >= 1.0 {
                    continue;
                }
                pen.circle(
                    fx + sep / 2.0 + 40.0 + u * 60.0 + i * 10.0,
                    fy + 30.0 - u * 34.0 + i * 6.0,
                    9.0 + u * 10.0 - i * 2.0,
                    col(EYE),
                    pk * 0.75 * sin(PI * u),
                )?;
            }
        }
        if a(p::I_LEAD) > 0.01 {
            // the car ahead sits where the real gap puts it: far = small and high, near = big and low;
            // the screen edge glows orange as it closes in
            let k = a(p::I_LEAD);
            let app = clamp(v(F::Lead), 0.0, 1.0);
            let g = 0.35 + 0.65 * app;
            let pulse = 0.85 + 0.15 * sin(t * PI * 2.0 / 1.6);
            pen.frame(pal.amber, k * g * pulse, true)?;
            let sc = lerp(0.5, 1.18, app);
            let y0 = lerp(-40.0, lerp(20.0, 58.0, app), k);
            car_rear(
                pen,
                fx + tg.lead_x,
                y0,
                sc,
                (pal.amber, pal.bad),
                k,
                0.16,
                0.35 + 0.65 * app,
                Some((6.6, 5.5)),
            )?;
        }
        if a(p::I_PHONE) > 0.01 {
            // mockup: tilted phone (−0.18 rad, shaking ±0.16 rad), scaled 1.2
            let k = a(p::I_PHONE);
            let wig = if tg.phone_shake {
                sin(t * PI * 2.0 * 3.2) * 0.16
            } else {
                0.0
            };
            let (x, y) = (fx - 176.0, lerp(H + 40.0, 138.0, k) + sin(t * 2.2) * 3.0);
            let (c, s) = (cos(-0.18 + wig), sin(-0.18 + wig));
            let at = |u: f32, w: f32| (x + 1.2 * (u * c - w * s), y + 1.2 * (u * s + w * c));
            // mockup `rr(-17,-29,34,58,9)`: corner centres (±8, ±20), radius 9, 5 px stroke. The outline is
            // one closed band between two offset rounded rects (no overlapping segment caps), with thin
            // feather bands on both sides because the device rasterises triangles without anti-aliasing.
            const N: usize = 10;
            let corner = |i: usize| match i {
                0 => (8.0, -20.0, -PI / 2.0),
                1 => (8.0, 20.0, 0.0),
                2 => (-8.0, 20.0, PI / 2.0),
                _ => (-8.0, -20.0, PI),
            };
            let rim = |i: usize, r: f32| {
                let (cx, cy, a0) = corner((i / (N + 1)) % 4);
                let an = a0 + ((i % (N + 1)) as f32 / N as f32) * PI / 2.0;
                at(cx + r * cos(an), cy + r * sin(an))
            };
            let band = |pen: &Pen, r0: f32, r1: f32| {
                let mut pts = [Point::default(); 2 * (4 * (N + 1) + 1)];
                for (i, pair) in pts.chunks_exact_mut(2).enumerate() {
                    let (o, n) = (rim(i, r1), rim(i, r0));
                    if let [outer, inner] = pair {
                        *outer = pen.pt(o.0, o.1);
                        *inner = pen.pt(n.0, n.1);
                    }
                }
                pts
            };
            let mut fill = [Point::default(); 4 * (N + 1)];
            for (i, slot) in fill.iter_mut().enumerate() {
                let j = if i % 2 == 0 {
                    i / 2
                } else {
                    4 * (N + 1) - 1 - i / 2
                };
                let q = rim(j, 9.0);
                *slot = pen.pt(q.0, q.1);
            }
            pen.strip(&fill, pal.amber, k * 0.18)?;
            let feather = 0.42;
            for (r0, r1, al) in [
                (6.5, 11.5, 1.0),
                (11.5, 12.1, feather),
                (5.9, 6.5, feather),
                (12.1, 14.5, 0.1),
            ] {
                let pts = band(pen, r0, r1);
                pen.strip(&pts, pal.amber, k * al)?;
            }
            pen.detail_line(at(-6.0, -21.0), at(6.0, -21.0), 4.8, pal.amber, k)?;
            let dot = at(0.0, 21.0);
            pen.circle(dot.0, dot.1, 3.1, pal.amber, k)?;
        }
        if a(p::I_LIGHT) > 0.01 {
            let k = a(p::I_LIGHT);
            let y = lerp(-34.0, 32.0, k);
            pen.rrect(
                fx - 58.0,
                y - 20.0,
                116.0,
                40.0,
                20.0,
                [28.0, 31.0, 36.0],
                k,
            )?;
            pen.rrect_line(
                fx - 58.0,
                y - 20.0,
                116.0,
                40.0,
                20.0,
                3.0,
                [58.0, 63.0, 71.0],
                k,
            )?;
            let lit = if tg.light_green { 2 } else { 0 };
            for (i, c) in [pal.bad, pal.amber, pal.ok].into_iter().enumerate() {
                let x = fx + (i as f32 - 1.0) * 35.0;
                if i == lit {
                    let glow = 0.5 + 0.5 * sin(t * 2.6);
                    pen.circle(x, y, 16.5 + 1.5 * glow, c, k * (0.2 + 0.1 * glow))?;
                    pen.circle(x, y, 12.5, c, k)?;
                } else {
                    pen.circle(x, y, 12.5, [44.0, 48.0, 56.0], k)?;
                }
            }
        }
        self.arrows = Arrows::update(self.arrows, rig, t);
        if let Some(arrows) = self.arrows.filter(|a| a.side == 0) {
            arrows.draw(pen, &mut self.mesh, pal.amber)?;
        }
        if a(p::I_GEAR) > 0.01 {
            gear(pen, &mut self.mesh, rig, fx, pal, a(p::I_GEAR))?;
        }
        hud::limit_sign(pen, rig)?;
        hud::greeting(pen, rig, t)?;
        self.arrival_mood_overlay(pen, rig, fx)?;
        if a(p::MARK) > 0.01 {
            let k = v_prop(rig, p::MARK).max(0.0);
            let pul = 0.6 + 0.4 * cos(t * PI * 2.0 * 1.8);
            let (x, y) = (fx + sep / 2.0 + 82.0, 62.0 + sin(t * 6.0) * 2.5);
            for dx in [-9.0, 9.0] {
                pen.rrect(
                    x + (dx - 6.0) * k,
                    y - 26.0 * k,
                    12.0 * k,
                    38.0 * k,
                    6.0 * k,
                    pal.bad,
                    a(p::MARK) * pul,
                )?;
                pen.circle(x + dx * k, y + 24.0 * k, 6.5 * k, pal.bad, a(p::MARK) * pul)?;
            }
        }
        if a(p::BORDER) > 0.01 {
            let rate = if tg.rate > 0.0 { tg.rate } else { 2.0 };
            let pul = 0.5 + 0.5 * cos(t * PI * 2.0 * rate);
            pen.frame(pal.bad, a(p::BORDER) * (0.35 + 0.65 * pul), false)?;
        }
        if let Some(arrows) = self.arrows.filter(|a| a.side != 0) {
            arrows.draw(pen, &mut self.mesh, pal.amber)?;
        }
        let shown = a(p::BSD) > 0.01;
        self.bsd.update([shown && tg.bsd.0, shown && tg.bsd.1], t);
        self.bsd.draw(pen, pal.bad, t)?;
        Ok(())
    }
}

/// The old and the new glyph of a rolling digit as (digit, size, opacity, offset in cap heights).
/// owner: keep the slot roll (up when rising, down when falling) but short; only the old digit
/// shrinks, the new one arrives at full size with a small overshoot.
fn slot(digit: &Digit, place: usize) -> [(Option<u8>, f32, f32, f32); 2] {
    if digit.age >= POP_IN || (digit.previous.is_none() && place == 0) {
        return [(None, 0.0, 0.0, 0.0), (digit.current, 1.0, 1.0, 0.0)];
    }
    let out = clamp(digit.age / POP_OUT, 0.0, 1.0);
    let grow = clamp(
        (digit.age - POP_OUT * 0.5) / (POP_IN - POP_OUT * 0.5),
        0.0,
        1.0,
    );
    let travel = SLOT * digit.direction;
    [
        (
            digit.previous,
            1.0 - ease_in(out),
            1.0 - out,
            -travel * ease(out),
        ),
        (
            digit.current,
            1.0,
            clamp(grow * 3.0, 0.0, 1.0),
            travel * (1.0 - back_out(grow)),
        ),
    ]
}

// Shrink about the old digit centre and budget for slide and roll together. Round digits reach 0.02 em
// under the baseline.
fn corner_baseline(y: f32, sc: f32, size: f32, dy: f32) -> f32 {
    (y + CAP * sc * (dy - (1.0 - size) / 2.0)).min(CORNER_BOTTOM.min(H - 0.02 * DSIZE * sc))
}

/// Corner set-speed digit roll without the 0.08 s transparent gap of `slot()`, so rapid taps
/// cross-fade smoothly without blanking.
fn corner_slot(digit: &Digit, place: usize) -> [(Option<u8>, f32, f32, f32); 2] {
    if digit.age >= POP_IN || (digit.previous.is_none() && place == 0) {
        return [(None, 0.0, 0.0, 0.0), (digit.current, 1.0, 1.0, 0.0)];
    }
    let out = clamp(digit.age / POP_OUT, 0.0, 1.0);
    let grow = clamp(digit.age / POP_IN, 0.0, 1.0);
    let travel = SLOT * digit.direction;
    [
        (
            digit.previous,
            1.0 - ease_in(out),
            1.0 - out,
            -travel * ease(out),
        ),
        (
            digit.current,
            1.0,
            clamp(grow * 3.0, 0.0, 1.0),
            travel * (1.0 - back_out(grow)),
        ),
    ]
}

/// Grow-in scale for an overlay from its visibility spring (0.4 → 1, overshooting slightly).
fn grow(rig: &Rig, i: usize) -> f32 {
    0.4 + 0.6 * clamp(rig.prop(i), 0.0, 1.15)
}
fn v_prop(rig: &Rig, i: usize) -> f32 {
    clamp(rig.prop(i), 0.0, 1.3)
}

/// Formats 0..=9999 into `buf` without allocating.
pub fn format_num(value: i32, buf: &mut [u8; 4]) -> &str {
    let mut v = value.clamp(0, 9999) as u32;
    let mut n = 0;
    let mut tmp = [b'0'; 4];
    loop {
        if let Some(slot) = tmp.get_mut(n) {
            *slot = b'0' + (v % 10) as u8;
        }
        n += 1;
        v /= 10;
        if v == 0 || n >= 4 {
            break;
        }
    }
    for i in 0..n {
        if let (Some(slot), Some(digit)) = (buf.get_mut(i), tmp.get(n - 1 - i)) {
            *slot = *digit;
        }
    }
    std::str::from_utf8(buf.get(..n).unwrap_or(&[])).unwrap_or("")
}

fn format_dist(meters: i32, buf: &mut [u8; 8]) -> &str {
    let mut digits = [0u8; 4];
    let text = format_num(meters, &mut digits);
    let n = text.len();
    if let Some(slot) = buf.get_mut(..n) {
        slot.copy_from_slice(text.as_bytes());
    }
    if let Some(slot) = buf.get_mut(n) {
        *slot = b'm';
    }
    std::str::from_utf8(buf.get(..n + 1).unwrap_or(&[])).unwrap_or("")
}

/// The shaft and the two lobes of the arrowhead share a vertical seam.
/// Coordinates are relative to the centre of the arrowhead, facing right.
#[allow(clippy::too_many_arguments)]
fn bent_arrow(
    pen: &mut Pen<'_>,
    x: f32,
    y: f32,
    m: f32,
    k: f32,
    curve: bool,
    c: Rgb,
    a: f32,
) -> Result<(), Error> {
    let (r, stem, base, join, wing, reach) = if curve {
        (4., -9., 22.5, -2.5, 2.25, 6.75)
    } else {
        (3., -6., 18., 0., 3., 6.)
    };
    let pt = |u, v| pen.pt(x + m * u * k, y + v * k);
    let mut shaft = [Point::default(); 30];
    for (i, pair) in shaft.chunks_exact_mut(2).enumerate() {
        for (j, side) in [-m, m].into_iter().enumerate() {
            let h = side * r;
            pair[j] = if i < 6 {
                let t = i as f32 * PI / 10.;
                pt(stem + h * sin(t), base + r * cos(t))
            } else {
                let t = (i - 6) as f32 * PI / 16.;
                // Quarter ellipse. The longer vertical radius opens up the curve.
                let height = if curve { 15. } else { 6. };
                pt(
                    join - (join - stem - h) * cos(t),
                    (height - h) * (1. - sin(t)) + h,
                )
            };
        }
    }
    pen.strip(&shaft, c, a)?;
    pen.spans::<25>(
        |i| {
            let j = i.abs_diff(12);
            let (v, left, right) = if j <= 4 {
                let v = r * j as f32 / 4.;
                let d = r * std::f32::consts::FRAC_1_SQRT_2;
                let edge = if v < d {
                    (r * r - v * v).sqrt()
                } else {
                    2. * d - v
                };
                (v, join, wing + reach + edge)
            } else {
                let th = lerp(-0.68, PI * 0.5, (j - 5) as f32 / 7.);
                let v = reach + r * sin(th);
                let edge = if th < PI * 0.25 {
                    reach - v + r * std::f32::consts::SQRT_2
                } else {
                    r * cos(th)
                };
                (v, wing - r * cos(th), wing + edge)
            };
            let y = y + if i < 12 { -v * k } else { v * k };
            let (l, h) = (x + m * k * left, x + m * k * right);
            (y, l.min(h), l.max(h))
        },
        c,
        a,
    )
}

/// How far the big number is on its way to the corner (0 to 1), from `F::Nm`.
fn flown(nm: f32) -> f32 {
    ease((1.0 - clamp(nm, 0.0, 1.0)) / 0.8)
}

const CORE: f32 = BURST_SWELL + BURST_COLLAPSE;

/// The two halves leave the core together, overshoot, then settle into the live gaze.
fn burst_split(age: f32) -> f32 {
    let t = (age - CORE) / (BURST - CORE);
    // Keep the 54:40:30 timing of the outward motion, rebound and settling.
    const PEAK: f32 = 54.0 / 124.0;
    const REBOUND: f32 = 94.0 / 124.0;
    let open = 1.0 - ease_in(1.0 - t / PEAK);
    1.16 * open - 0.20 * ease((t - PEAK) / (REBOUND - PEAK))
        + 0.04 * ease((t - REBOUND) / (1.0 - REBOUND))
}

#[test]
fn curve_core_splits_once_and_settles() {
    for (age, expected) in [(0.314, 0.0), (0.43855, 1.16), (0.53081, 0.96), (0.60, 1.0)] {
        assert!((burst_split(age) - expected).abs() < 0.001);
    }
}

fn twinkle(pen: &mut Pen<'_>, x: f32, y: f32, s: f32, c: Rgb, a: f32) -> Result<(), Error> {
    if s < 0.5 {
        return Ok(());
    }
    // A single four-lobed sparkle, with rounded tips and concave flanks.
    const EDGE: [(f32, f32); 10] = [
        (0., 1.),
        (0.06, 0.98),
        (0.11, 0.91),
        (0.15, 0.67),
        (0.21, 0.46),
        (0.30, 0.30),
        (0.46, 0.21),
        (0.67, 0.15),
        (0.91, 0.11),
        (0.98, 0.06),
    ];
    pen.spans::<21>(
        |i| {
            let (dy, dx) = EDGE.get(i.abs_diff(10)).copied().unwrap_or((1., 0.));
            (
                y + if i < 10 { -dy * s } else { dy * s },
                x - dx * s,
                x + dx * s,
            )
        },
        c,
        a,
    )
}

/// Rear view of a car (mockup lead / FCW car): body, roof, tail lights.
#[allow(clippy::too_many_arguments)]
fn car_rear(
    pen: &mut Pen<'_>,
    x: f32,
    y0: f32,
    sc: f32,
    (c, light): (Rgb, Rgb),
    a: f32,
    fill: f32,
    lights: f32,
    // lead car: fixed screen line widths (mockup `6 / sc · 1.1`, `5 / sc · 1.1`) and a bumper bar;
    // FCW car (None): widths scale with the car (6, 5)
    lead: Option<(f32, f32)>,
) -> Result<(), Error> {
    let r = |u: f32, w: f32| (x + u * sc, y0 + w * sc);
    let (body_w, roof_w) = lead.unwrap_or((6.0 * sc, 5.0 * sc));
    let (bx, by) = r(-80.0, -70.0);
    pen.rrect(bx, by, 160.0 * sc, 70.0 * sc, 20.0 * sc, c, a * fill)?;
    pen.rrect_line(bx, by, 160.0 * sc, 70.0 * sc, 20.0 * sc, body_w, c, a)?;
    let (rx, ry) = r(-52.0, -82.0);
    pen.rrect_line(rx, ry, 104.0 * sc, 40.0 * sc, 14.0 * sc, roof_w, c, a)?;
    if lead.is_some() {
        pen.detail_line(r(-30.0, -9.0), r(30.0, -9.0), roof_w, c, a)?;
    }
    for d in [-1.0, 1.0] {
        let (lx, ly) = r(d * 52.0 - 16.0, -30.0);
        pen.rrect(lx, ly, 32.0 * sc, 12.0 * sc, 6.0 * sc, light, a * lights)?;
    }
    Ok(())
}

// Bound the clock angle before adding the half-turn so long drives retain the phase offset.
fn swirl_phase(t: f32, mir: f32) -> f32 {
    let phase = -wrap(t * 5.0, 2.0 * PI);
    if mir > 0.0 {
        phase + PI
    } else {
        phase
    }
}

fn swirl_dir(q: f32, phase: f32) -> (f32, f32) {
    let an = q * PI * 5.0 + phase;
    (cos(an), sin(an))
}

/// Open stroke as one mitred triangle strip (no self-overlap, so it fades evenly), with round end caps
/// when `caps` is set.
fn stroke_strip<const N: usize>(
    pen: &mut Pen<'_>,
    pts: &[(f32, f32); N],
    w: f32,
    c: Rgb,
    a: f32,
    caps: bool,
) -> Result<(), Error> {
    const { assert!(N >= 2) };
    let normal = |a: (f32, f32), b: (f32, f32)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = (dx * dx + dy * dy).sqrt().max(1e-3);
        (-dy / l, dx / l)
    };
    let h = w / 2.0;
    let strip: [[Point; 2]; N] = std::array::from_fn(|i| {
        let n_in = normal(pts[i.saturating_sub(1)], pts[i.max(1)]);
        let n_out = normal(pts[i.min(N - 2)], pts[(i + 1).min(N - 1)]);
        let (mx, my) = (n_in.0 + n_out.0, n_in.1 + n_out.1);
        let ml = (mx * mx + my * my).sqrt().max(1e-3);
        let cosh = (mx / ml * n_in.0 + my / ml * n_in.1).max(0.2);
        let m = (mx / ml * h / cosh, my / ml * h / cosh);
        // same winding as the eye strips (the side opposite the normal first), or raylib culls it
        [
            pen.pt(pts[i].0 - m.0, pts[i].1 - m.1),
            pen.pt(pts[i].0 + m.0, pts[i].1 + m.1),
        ]
    });
    pen.strip(strip.as_flattened(), c, a)?;
    if caps {
        for p in [pts[0], pts[N - 1]] {
            pen.circle(p.0, p.1, h, c, a)?;
        }
    }
    Ok(())
}

type ArrowPoint = (f32, f32);

/// Sample a compact, smooth falloff around the centre lines. Take the maximum
/// rather than adding light at elbows, arrowheads or between neighbouring strokes.
/// One local mesh per group; reuse the eye buffers after their draw has completed.
fn arrow_glow(
    pen: &mut Pen<'_>,
    mesh: &mut EyeMesh,
    paths: &[(&[ArrowPoint], f32)],
    width: f32,
    color: Rgb,
) -> Result<(), Error> {
    let radius = 2.0 * width;
    let (mut left, mut top) = (f32::INFINITY, f32::INFINITY);
    let (mut right, mut bottom) = (f32::NEG_INFINITY, f32::NEG_INFINITY);
    for &(path, alpha) in paths {
        if alpha <= 0.004 {
            continue;
        }
        for &(x, y) in path {
            left = left.min(x - radius);
            top = top.min(y - radius);
            right = right.max(x + radius);
            bottom = bottom.max(y + radius);
        }
    }
    if left >= right || top >= bottom || radius < 0.5 {
        return Ok(());
    }
    // At most 24 × 28 cells even during a spring overshoot.
    let nx = (((right - left) / 4.0).ceil() as usize).clamp(2, 24);
    let ny = (((bottom - top) / 4.0).ceil() as usize).clamp(2, 28);
    let mut row = [(Point::default(), 0u32); 25];
    mesh.points.clear();
    mesh.colors.clear();
    for j in 0..=ny {
        let y = lerp(top, bottom, j as f32 / ny as f32);
        let mut prev = row[0];
        for i in 0..=nx {
            let x = lerp(left, right, i as f32 / nx as f32);
            let mut light = 0.0_f32;
            for &(path, alpha) in paths {
                if alpha <= 0.004 {
                    continue;
                }
                let mut d2 = radius * radius;
                for pair in path.windows(2) {
                    let (u, v) = pair[0];
                    let (dx, dy) = (pair[1].0 - u, pair[1].1 - v);
                    let t = clamp(
                        ((x - u) * dx + (y - v) * dy) / (dx * dx + dy * dy).max(1e-6),
                        0.,
                        1.,
                    );
                    d2 = d2.min((x - u - dx * t).powi(2) + (y - v - dy * t).powi(2));
                }
                light = light.max(alpha * (1.0 - d2 / (radius * radius)).powi(3));
            }
            let next = (pen.pt(x, y), pen.rgba(color, 0.28 * light));
            let above = row[i];
            if i > 0 && j > 0 {
                let side = row[i - 1];
                if (prev.1 | above.1 | side.1 | next.1) >> 24 != 0 {
                    for (point, col) in [prev, side, above, above, side, next] {
                        mesh.points.push(point);
                        mesh.colors.push(col);
                    }
                }
            }
            prev = above;
            row[i] = next;
        }
    }
    pen.mesh(&mesh.points, &mesh.colors)
}

fn chevrons(
    pen: &mut Pen<'_>,
    mesh: &mut EyeMesh,
    arrows: &[([ArrowPoint; 3], f32)],
    width: f32,
    color: Rgb,
) -> Result<(), Error> {
    let mut paths: [(&[ArrowPoint], f32); 4] = [(&[], 0.); 4];
    for (slot, (path, alpha)) in paths.iter_mut().zip(arrows) {
        *slot = (path, *alpha);
    }
    arrow_glow(pen, mesh, &paths[..arrows.len()], width, color)?;
    for &(path, alpha) in arrows {
        chevron_strip(pen, path, width, color, alpha)?;
    }
    Ok(())
}

fn chevron_strip(
    pen: &mut Pen<'_>,
    pts: [(f32, f32); 3],
    w: f32,
    c: Rgb,
    a: f32,
) -> Result<(), Error> {
    // One strip, including both semicircles. A separate disk would blend twice during fades.
    // Each pair runs from -normal to +normal, matching the winding of stroke_strip.
    const STEPS: usize = 6;
    let [start, tip, end] = pts;
    let normal = |(x, y): (f32, f32), (u, v): (f32, f32)| {
        let (dx, dy) = (u - x, v - y);
        let len = (dx * dx + dy * dy).sqrt();
        (-dy / len, dx / len)
    };
    let (nx, ny) = normal(start, tip);
    let (mx, my) = normal(tip, end);
    let r = w * 0.5;
    let dot = nx * mx + ny * my;
    let turn = atan2(nx * my - ny * mx, dot);
    // Pin the inside of the bend to the intersection of the two offset edges.
    let d = turn.signum() * r / (1.0 + dot);
    let inner = pen.pt(tip.0 + (nx + mx) * d, tip.1 + (ny + my) * d);
    let outer = -turn.signum() * r;
    let outer_side = usize::from(turn < 0.0);
    let mut strip = [inner; 6 * (STEPS + 1)];
    for i in 0..=STEPS {
        let t = i as f32 / STEPS as f32;
        let (along, across) = (r * cos(t * PI * 0.5), r * sin(t * PI * 0.5));
        for (side, j) in [(-1.0, 0), (1.0, 1)] {
            strip[2 * i + j] = pen.pt(
                start.0 - ny * along + side * nx * across,
                start.1 + nx * along + side * ny * across,
            );
            let last = strip.len() - 2 * (i + 1);
            strip[last + j] = pen.pt(
                end.0 + my * along + side * mx * across,
                end.1 - mx * along + side * my * across,
            );
        }
        let (s, c) = (sin(turn * t), cos(turn * t));
        strip[2 * (STEPS + 1 + i) + outer_side] = pen.pt(
            tip.0 + outer * (nx * c - ny * s),
            tip.1 + outer * (ny * c + nx * s),
        );
    }
    pen.strip(&strip, c, a)
}

/// Gear badge: D chevrons sweep up once, R chevrons keep flowing down, P a ring closes with a dot.
fn gear(
    pen: &mut Pen<'_>,
    mesh: &mut EyeMesh,
    rig: &Rig,
    fx: f32,
    pal: &Palette,
    k: f32,
) -> Result<(), Error> {
    let tg = &rig.targets;
    let mut paths = [([(0., 0.); 3], 0.); 4];
    let mut count = 0;
    match tg.gear {
        b'D' => {
            let d = tg.d_t.unwrap_or(0.0);
            for i in 0..3 {
                let q = d - i as f32 * 0.22;
                if q <= 0.0 || q >= 1.0 {
                    continue;
                }
                let al = clamp(sin(PI * q) * 1.2, 0.0, 1.0) * clamp(k, 0.0, 1.0);
                let y = lerp(240.0, 146.0, ease(q));
                let pts = [(fx - 18.0, y + 8.0), (fx, y - 7.0), (fx + 18.0, y + 8.0)];
                paths[count] = (pts, al);
                count += 1;
            }
            chevrons(pen, mesh, &paths[..count], 8., pal.ok)?;
        }
        b'R' => {
            if let Some(t) = tg.r_t {
                let e = t.max(0.08);
                let (per, gap) = (1.3, 1.3 / 3.0);
                let mut n = (e / gap).floor();
                let mut shown = 0;
                while n >= 0.0 && shown < 4 {
                    let q = (e - n * gap) / per;
                    if q > 0.0 && q < 1.0 {
                        let al = clamp(sin(PI * q) * 1.6, 0.0, 1.0) * clamp(k, 0.0, 1.0);
                        let y = lerp(176.0, 246.0, q);
                        let pts = [(fx - 18.0, y - 8.0), (fx, y + 7.0), (fx + 18.0, y - 8.0)];
                        paths[count] = (pts, al);
                        count += 1;
                    }
                    n -= 1.0;
                    shown += 1;
                }
                chevrons(pen, mesh, &paths[..count], 8., pal.amber)?;
            }
        }
        b'P' => {
            if let Some(e) = tg.p_t.filter(|e| *e > 0.0 && *e < 1.8) {
                let q = ease(clamp(e / 0.6, 0.0, 1.0));
                let dot = if e < 0.6 {
                    0.0
                } else {
                    (1.0 - exp(-6.0 * (e - 0.6)) * cos((e - 0.6) * 14.0)).min(1.25)
                };
                let fade = 1.0 - ease(clamp((e - 1.2) / 0.6, 0.0, 1.0));
                pen.arc(
                    fx,
                    204.0,
                    20.0,
                    6.0,
                    -PI / 2.0,
                    -PI / 2.0 + PI * 2.0 * q,
                    pal.dim,
                    fade * k,
                )?;
                pen.circle(fx, 204.0, 8.0 * dot, pal.dim, fade * k)?;
            }
        }
        _ => {}
    }
    Ok(())
}

#[cfg(test)]
mod lid_b_curve_tests {
    use super::{eye_edges, Lids};

    fn lids_with_lid_b(lid_b: f32, lid_t: f32) -> Lids {
        Lids {
            lid_t,
            tilt: 0.0,
            lid_b,
            squint_b: 0.0,
            bend: 0.0,
            star: 0.0,
            swirl: 0.0,
            grow: 0.0,
            openness: 1.0,
            closure: 0.0,
            pitch: 0.0,
            wink: 0.0,
            square: 1.0,
            park: None,
            letter: None,
            heat: 0.0,
            sketch: Default::default(),
        }
    }

    #[test]
    fn mild_smile_lower_edge_curves_upward_instead_of_flat() {
        let (cy, w, h, rad) = (0.0, 66.0, 74.0, 31.0);
        for (lid_b, lid_t) in [(0.48, 0.06), (0.52, 0.08)] {
            let o = lids_with_lid_b(lid_b, lid_t);
            let (tp0, bt0) = eye_edges(0.0, cy, w, h, rad, &o, 1.0);
            let (_, bt50) = eye_edges(0.5, cy, w, h, rad, &o, 1.0);
            let (_, bt75) = eye_edges(0.75, cy, w, h, rad, &o, 1.0);
            let (_, bt90) = eye_edges(0.90, cy, w, h, rad, &o, 1.0);
            assert!(
                bt0 < bt50 && bt50 < bt75 && bt75 < bt90,
                "lid_b={lid_b}: bottom edge must arch smoothly upward toward center: \
                 bt0={bt0:.2}, bt50={bt50:.2}, bt75={bt75:.2}, bt90={bt90:.2}"
            );
            assert!(
                bt90 - bt0 >= 6.0,
                "lid_b={lid_b}: arch rise must be clearly curved (got {:.2} px)",
                bt90 - bt0
            );
            let (full_tp0, full_bt0) =
                eye_edges(0.0, cy, w, h, rad, &lids_with_lid_b(1.0, 0.0), 1.0);
            assert!(
                (bt0 - tp0) > (full_bt0 - full_tp0) + 8.0,
                "lid_b={lid_b}: mild smile must stay distinctly more open than full smile"
            );
        }
    }

    const POSES: [(&str, f32, f32, f32, f32); 5] = [
        ("mild_0.40", 66.0, 78.0, 0.40, 0.0),
        ("mild_0.50", 66.0, 74.0, 0.50, 0.08),
        ("gaze_0.88", 68.0, 78.0, 0.88, 0.0),
        ("shy_0.90", 62.0, 68.0, 0.90, 0.0),
        ("full_1.00", 66.0, 78.0, 1.00, 0.0),
    ];

    /// The outline of one eye centred on (0, 0), before its stroke: top left → right, bottom right → left.
    fn outline(w: f32, h: f32, o: &Lids) -> Vec<(f32, f32)> {
        outline_with(w, h, 31.0, o)
    }

    fn outline_with(w: f32, h: f32, rad: f32, o: &Lids) -> Vec<(f32, f32)> {
        let mut raster = crate::raster::Raster::new(1, 1);
        draw(&mut raster, 0.0, w, h, rad, o)
    }

    /// Paints one white eye at (`at`, `at`) and returns its outline around (0, 0).
    fn draw(
        raster: &mut crate::raster::Raster,
        at: f32,
        w: f32,
        h: f32,
        rad: f32,
        o: &Lids,
    ) -> Vec<(f32, f32)> {
        use super::{eye_mesh, EyeMesh, EyeTone, Pen};
        let mut pen = Pen {
            draw: raster,
            ox: at,
            oy: at,
            s: 1.0,
            calls: 0,
        };
        let mut mesh = EyeMesh::default();
        eye_mesh(
            &mut mesh,
            &pen,
            (0.0, 0.0, w, h, rad),
            o,
            1.0,
            0.0,
            (0.0, 0.0, 0.0),
            [255.0; 3],
            1.0,
            EyeTone::Other,
        );
        pen.mesh(&mesh.points, &mesh.colors).expect("raster");
        mesh.outline
    }

    const HALF: usize = 74;

    /// The largest difference between the painted glow of an eye at the centre of a `2 * HALF` square
    /// and what its distance to `outline` asks for, and where. `case` shifts the sampled pixels.
    fn glow_fault(
        raster: &crate::raster::Raster,
        outline: &[(f32, f32)],
        case: usize,
    ) -> (f32, (f32, f32)) {
        let coverage = |outside: f32| {
            let g = super::GLOW;
            let i = (0..g.len() - 1)
                .find(|&i| outside >= g[i + 1].0)
                .unwrap_or(0);
            let k = (outside - g[i + 1].0) / (g[i].0 - g[i + 1].0);
            (g[i + 1].1 + (g[i].1 - g[i + 1].1) * k).max(0.0)
        };
        let n = outline.len();
        let mut fault = (0.0_f32, (0.0, 0.0));
        // Every fourth pixel each way, shifted from shape to shape.
        for i in 0..(HALF / 2).pow(2) {
            let x = i % (HALF / 2) * 4 + case % 4;
            let y = i / (HALF / 2) * 4 + case / 13 % 4;
            let p = (
                x as f32 + 0.5 - HALF as f32,
                y as f32 + 0.5 - HALF as f32,
            );
            let away = (0..n)
                .map(|k| seg_dist(p, outline[k], outline[(k + 1) % n]))
                .fold(f32::MAX, f32::min);
            let shown = raster.px[y * 2 * HALF + x][0] / 255.0;
            // The body has its own shading: it only has to be bright right along the outline.
            let error = if away < super::STROKE - 1.0 {
                0.8 - shown
            } else if away > super::STROKE + 1.0 && !within(p, outline) {
                (shown - coverage(away - super::STROKE)).abs()
            } else {
                0.0
            };
            if error > fault.0 {
                fault = (error, p);
            }
        }
        fault
    }

    /// The largest turn of an outline within 3 px, in degrees, and whether it crosses itself or turns
    /// back on its direction.
    fn outline_shape(outline: &[(f32, f32)]) -> (f32, bool) {
        // Samples can bunch up: compare directions over a visible length.
        let mut path: Vec<(f32, f32)> = vec![];
        for &p in outline {
            if path.last().is_none_or(|q| (p.0 - q.0).hypot(p.1 - q.1) > 1.5) {
                path.push(p);
            }
        }
        let n = path.len();
        if n < 8 {
            return (0.0, false);
        }
        let side = |i: usize| {
            let (a, b) = (path[i % n], path[(i + 1) % n]);
            (b.0 - a.0, b.1 - a.1)
        };
        let turn = (0..n)
            .map(|i| {
                let (u, v) = (side(i), side(i + 1));
                super::atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1)
                    .abs()
                    .to_degrees()
            })
            .fold(0.0, f32::max);
        let cross = |o: (f32, f32), a: (f32, f32), b: (f32, f32)| {
            (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
        };
        let crossed = (0..n).any(|i| {
            (i + 2..n).any(|j| {
                if i == 0 && j == n - 1 {
                    return false;
                }
                let (a, b, c, d) = (path[i], path[i + 1], path[j], path[(j + 1) % n]);
                cross(a, b, c) * cross(a, b, d) < 0.0 && cross(c, d, a) * cross(c, d, b) < 0.0
            })
        });
        (turn, crossed)
    }

    /// Whether it is the letter `P`, two bands that overlap on purpose, and the outline.
    type Drawn = (bool, Vec<(f32, f32)>);
    thread_local! {
        /// Outlines of everything `eye_mesh` draws while a test listens.
        pub(super) static DRAWN: std::cell::RefCell<Option<Vec<Drawn>>> =
            const { std::cell::RefCell::new(None) };
    }

    /// A renderer that draws nothing, for tests that look at the outlines only.
    mod null {
        use crate::canvas::{
            Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Rect, Ring, RoundedOutline,
            TextDraw, TextureResource,
        };
        struct NullTex(u32, (i32, i32));
        impl TextureResource for NullTex {
            fn id(&self) -> u32 {
                self.0
            }
            fn dimensions(&self) -> (i32, i32) {
                self.1
            }
        }
        pub struct NullDraw(pub u32);
        impl Measure for NullDraw {
            fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
                Point {
                    x: text.chars().count() as f32 * size * 0.6,
                    y: size,
                }
            }
        }
        impl Draw for NullDraw {
            fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
                Ok(())
            }
            fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn rounded_outline(&mut self, _: Rect, _: RoundedOutline) -> Result<(), Error> {
                Ok(())
            }
            fn circle(&mut self, _: Point, _: f32, _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn line(&mut self, _: Point, _: Point, _: f32, _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn ring(&mut self, _: Ring) -> Result<(), Error> {
                Ok(())
            }
            fn triangle_strip(&mut self, _: &[Point], _: u32) -> Result<(), Error> {
                Ok(())
            }
            fn colored_triangles(&mut self, _: &[Point], _: &[u32]) -> Result<(), Error> {
                Ok(())
            }
            fn upload_pixels(&mut self, p: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
                self.0 += 1;
                Ok(Box::new(NullTex(self.0, p.dimensions)))
            }
            fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
                Ok(())
            }
        }
    }

    /// Plays the arrival of one mood from a settled Park, handing every frame to `each`.
    fn play_arrival(
        mood: crate::mood::DriveMood,
        dt: f64,
        mut each: impl FnMut(f32, &mut super::Painter, &crate::rig::Rig),
    ) {
        use crate::signals::{Gear, Signals};
        let parked = Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            started_time: 10.0,
            gear: Gear::Park,
            standstill: true,
            face_detected: true,
            ..Signals::NEUTRAL
        };
        let (mut director, mut rig) = (crate::director::Director::new(), crate::rig::Rig::new());
        let mut painter = super::Painter::new();
        for i in 0..(6.0 / dt) as usize {
            let now = 10.0 + i as f64 * dt;
            let arrived = i as f64 * dt >= 1.0;
            let mut out = director.step(now, Signals { arrived, ..parked });
            out.overlays.arrival_mood = mood;
            let tg = crate::targets::targets(&out, &crate::targets::DAY);
            rig.update(if i == 0 { 0.0 } else { dt as f32 }, now as f32, tg);
            if tg.greeting.is_some() {
                each(out.t, &mut painter, &rig);
            }
        }
    }

    const ARRIVAL_MOODS: [crate::mood::DriveMood; 4] = [
        crate::mood::DriveMood::Calm,
        crate::mood::DriveMood::Normal,
        crate::mood::DriveMood::Live,
        crate::mood::DriveMood::Rough,
    ];

    /// The eyes lift, throw and spring up as two clean outlines in every frame of all four arrivals.
    #[test]
    fn arrival_lift_never_draws_a_wedge() {
        for mood in ARRIVAL_MOODS {
            let (mut outlines, mut sharpest) = (0, (0.0_f32, 0.0_f32));
            // An odd rate as well, so frames also land between the 60 Hz ones.
            for dt in [1.0 / 60.0, 1.0 / 143.0] {
                play_arrival(mood, dt, |age, painter, rig| {
                    DRAWN.set(Some(vec![]));
                    let mut draw = null::NullDraw(0);
                    let mut pen = super::Pen { draw: &mut draw, ox: 0.0, oy: 0.0, s: 1.0, calls: 0 };
                    painter
                        .paint(&mut pen, rig, &crate::targets::DAY, 10.0 + age, None)
                        .expect("draw");
                    let drawn = DRAWN.take().unwrap_or_default();
                    if (1.32..4.7).contains(&age) {
                        assert_eq!(drawn.len(), 2, "{mood:?} at {age:.2}");
                    }
                    for (_, outline) in drawn {
                        let (turn, crossed) = outline_shape(&outline);
                        assert!(!crossed, "{mood:?} at {age:.2}");
                        outlines += 1;
                        // The mood's expression after it shares its lids with other scenes.
                        if (1.24..3.2).contains(&age) && turn > sharpest.0 {
                            sharpest = (turn, age);
                        }
                    }
                });
            }
            println!("{mood:?}: {outlines} outlines, sharpest {sharpest:?}");
            assert!(outlines > 1000 && sharpest.0 < 90.0, "{mood:?} {sharpest:?}");
        }
    }

    fn reversing() -> crate::signals::Signals {
        crate::signals::Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            started_time: 10.0,
            gear: crate::signals::Gear::Reverse,
            standstill: true,
            face_detected: true,
            ..crate::signals::Signals::NEUTRAL
        }
    }

    const FACE: crate::canvas::Rect = crate::canvas::Rect {
        x: 0.0,
        y: 0.0,
        width: super::W,
        height: super::H,
    };

    /// What a sweep saw: outlines, and the sharpest turn of an eye.
    #[derive(Debug, Default)]
    struct Sweep {
        eyes: usize,
        letters: usize,
        sharpest: (f32, String),
        /// The same for `> <`, whose arms turn by about 110 degrees on purpose.
        glad: f32,
        crossed: Vec<String>,
    }

    impl Sweep {
        fn look(&mut self, player: &mut crate::FacePlayer, at: impl Fn() -> String) {
            DRAWN.set(Some(vec![]));
            player.render(&mut null::NullDraw(0), FACE, false).expect("draw");
            for (letter, outline) in DRAWN.take().unwrap_or_default() {
                if letter {
                    self.letters += 1;
                    if outline.len() == crate::paint::park::PAIR_POINTS {
                        if outline_shape(&outline).1 {
                            self.crossed.push(format!("pair {}", at()));
                        }
                        continue;
                    }
                    let (stem, bowl) = outline.split_at(crate::paint::park::STEM_POINTS);
                    for band in [&stem[1..stem.len() - 1], &bowl[1..bowl.len() - 1]] {
                        if outline_shape(band).1 {
                            self.crossed.push(format!("letter {}", at()));
                        }
                    }
                    continue;
                }
                self.eyes += 1;
                let (turn, crossed) = outline_shape(&outline);
                if crossed {
                    self.crossed.push(at());
                }
                // On an eye that is only just growing the 1.5 px steps say nothing about its corners.
                let wide = outline.iter().map(|p| p.0).fold(f32::MIN, f32::max)
                    - outline.iter().map(|p| p.0).fold(f32::MAX, f32::min);
                let parking = player.rig.park_in;
                let arms = parking.eye().filter(|_| parking.on()).map_or(0.0, |e| e.arms());
                if arms > 0.02 {
                    // the notch between arms that fold into a line has no width of its own to keep
                    if wide > 20.0 && arms > 0.9 {
                        self.glad = self.glad.max(turn);
                    }
                } else if wide > 20.0 && turn > self.sharpest.0 {
                    self.sharpest = (turn, at());
                }
            }
        }
    }

    /// R -> P with a car close behind, then left alone or cut off in every frame by R, D, N, a warning
    /// or lost signals: no eye and no stroke of the letter ever folds or crosses, and the everyday eyes
    /// are back soon after.
    #[test]
    fn parking_motion_never_draws_a_wedge() {
        use crate::{paint::park, scene::Scene, signals::Gear, signals::Signals};
        const DT: f64 = 1.0 / 60.0;
        let parked = Signals { gear: Gear::Park, ..reversing() };
        let close = Signals { parking_zones: 0b011 << 12, ..reversing() };
        let cuts = [
            ("none", parked),
            ("R", reversing()),
            ("D", Signals { gear: Gear::Drive, ..parked }),
            ("N", Signals { gear: Gear::Neutral, ..parked }),
            ("critical", Signals { critical: true, ..parked }),
            ("lost", Signals { car_fresh: false, ..parked }),
        ];
        std::thread::scope(|scope| {
            for (name, cut) in cuts {
                scope.spawn(move || {
                    let mut seen = Sweep::default();
                    let begin = |player: &mut crate::FacePlayer| {
                        for _ in 0..40 {
                            player.step(2.0 * DT, &close);
                        }
                        for _ in 0..60 {
                            if player.step(DT, &parked).scene == Scene::GearP {
                                return;
                            }
                        }
                        panic!("P never came");
                    };
                    let frames = (f64::from(park::SECS) / DT) as usize;
                    // a cut at every frame, shown until well after it
                    let stops = if name == "none" { 1 } else { frames };
                    for stop in 0..stops {
                        let mut player = crate::FacePlayer::new();
                        begin(&mut player);
                        for _ in 0..stop {
                            player.step(DT, &parked);
                        }
                        let tail = if name == "none" { frames + 30 } else { 54 };
                        for frame in 0..tail {
                            seen.look(&mut player, || format!("{name} {stop}+{frame}"));
                            player.step(DT, &cut);
                        }
                        // N keeps the last gear, so the motion simply plays on
                        assert!(name == "N" || !player.rig.park_in.on(), "{name} {stop}");
                    }
                    println!("{name}: {seen:?}");
                    assert!(seen.crossed.is_empty(), "{name} {:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                    assert!(seen.letters > 80 && seen.sharpest.0 < 90.0 && seen.glad < 130.0, "{name} {:?}", seen.sharpest);
                });
            }
        });
    }

    /// Every set of zones at every step, entered from the one before it, and straight into P.
    #[test]
    fn ultrasonic_eyes_never_draw_a_wedge() {
        use crate::signals::{Gear, Signals};
        std::thread::scope(|scope| {
            for part in 0..4_u32 {
                scope.spawn(move || {
                    let mut seen = Sweep::default();
                    let mut player = crate::FacePlayer::new();
                    for _ in 0..60 {
                        player.step(0.05, &reversing());
                    }
                    for set in (1..1024_u32).filter(|set| set % 4 == part) {
                        for level in 1..=3_u32 {
                            let parking_zones = (0..10)
                                .map(|i| if set >> i & 1 == 1 { level } else { 5 } << (3 * i))
                                .sum();
                            let s = Signals { parking_zones, ..reversing() };
                            for frame in 0..12 {
                                player.step(0.05, &s);
                                if frame % 2 == 0 {
                                    seen.look(&mut player, || format!("{set:010b} {level} {frame}"));
                                }
                            }
                        }
                        if set % 64 == part {
                            let s = Signals { gear: Gear::Park, ..reversing() };
                            for frame in 0..90 {
                                player.step(0.04, &s);
                                seen.look(&mut player, || format!("{set:010b} P {frame}"));
                            }
                        }
                    }
                    println!("{part}: {seen:?}");
                    assert!(seen.crossed.is_empty(), "{:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                    assert!(seen.eyes > 8000 && seen.sharpest.0 < 90.0 && seen.glad < 130.0, "{:?}", seen.sharpest);
                });
            }
        });
    }

    fn cruising() -> crate::signals::Signals {
        crate::signals::Signals {
            gear: crate::signals::Gear::Drive,
            standstill: false,
            enabled: true,
            engageable: true,
            lat_active: true,
            long_active: true,
            set_kph: 80.0,
            v_cruise: 80.0,
            v_ego: 80.0 / 3.6,
            ..reversing()
        }
    }

    /// A yawn, the morning stretch or any other scene as the director plays it.
    fn yawning(t: f32, scene: crate::scene::Scene) -> crate::director::Output {
        crate::director::Output {
            scene,
            t,
            overlays: crate::director::Overlays {
                eye_on: true,
                drive_break_mins: 60,
                greeting: crate::director::GreetingKind::Morning,
                ..Default::default()
            },
            speed_dir: 0,
            pass: None,
            variety: 0,
            signals: cruising(),
        }
    }

    /// The hand-drawn eyes come, stay and leave without a fold: a car on either side, one side after
    /// the other, a long stop up to the doze or a drive off at any moment, and the yawn, each also cut
    /// off by a warning at many moments.
    #[test]
    fn drawn_eyes_never_draw_a_wedge() {
        use crate::{rig::F, scene::Scene, signals::Signals};
        let left = Signals { left_blindspot: true, ..cruising() };
        let right = Signals { right_blindspot: true, ..cruising() };
        let both = Signals { right_blindspot: true, ..left };
        let critical = Signals { critical: true, ..cruising() };
        let lead = Signals { lead: true, lead_d: 30.0, ..left };
        // (name, calm seconds before, held, seconds held, then, the shape it must reach)
        let cases = [
            ("left", 4.0, left, 1.5, cruising(), F::Doubt),
            ("right", 4.0, right, 1.5, cruising(), F::Doubt),
            ("left-right", 4.0, left, 1.5, right, F::Doubt),
            ("right-left", 4.0, right, 1.5, left, F::Doubt),
            ("left-both", 4.0, left, 1.5, both, F::Doubt),
            ("left-lead", 4.0, left, 1.5, lead, F::Doubt),
            ("left-critical", 4.0, left, 1.5, critical, F::Doubt),
        ];
        std::thread::scope(|scope| {
            for (name, calm, held, secs, then, shape) in cases {
                scope.spawn(move || {
                    for dt in [1.0 / 60.0, 1.0 / 47.0] {
                        let mut seen = Sweep::default();
                        let mut peak = 0.0_f32;
                        // up to where nothing changes, in larger steps
                        let quiet = if secs > 5.0 { 13.5 } else { 0.0 };
                        let frames = ((secs - quiet) / dt) as usize;
                        let step = if secs > 5.0 { 24 } else { 2 };
                        for stop in (0..=frames).step_by(step) {
                            let mut player = crate::FacePlayer::new();
                            for _ in 0..(calm / 0.05) as usize {
                                player.step(0.05, &cruising());
                            }
                            for _ in 0..(quiet / 0.05) as usize {
                                player.step(0.05, &held);
                            }
                            for frame in 0..stop {
                                player.step(dt, &held);
                                peak = peak.max(player.rig.v(shape).abs());
                                if stop + step > frames {
                                    seen.look(&mut player, || format!("{name} held {frame}"));
                                }
                            }
                            for frame in 0..75 {
                                player.step(dt, &then);
                                seen.look(&mut player, || format!("{name} {stop}+{frame}"));
                            }
                        }
                        println!("{name}: peak {peak} {seen:?}");
                        assert!(peak > 0.98, "{name} {peak}");
                        assert!(seen.crossed.is_empty(), "{:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                        assert!(seen.eyes > 1500 && seen.sharpest.0 < 90.0, "{name} {:?}", seen.sharpest);
                    }
                });
            }
            for (scene, secs, next) in [
                (Scene::DriveBreak, 4.3, Scene::Cruise),
                (Scene::DriveBreak, 4.3, Scene::Fcw),
                (Scene::DriveBreak, 4.3, Scene::Lane),
                (Scene::Greeting, 3.0, Scene::Cruise),
                (Scene::Greeting, 3.0, Scene::Fcw),
                (Scene::Wake, 4.0, Scene::Ready),
            ] {
                scope.spawn(move || {
                let dt = 1.0 / 60.0;
                let (mut seen, mut peak) = (Sweep::default(), 0.0_f32);
                let frames = (secs / dt) as usize;
                    for stop in (0..=frames).rev().step_by(6) {
                        let mut player = crate::FacePlayer::new();
                        let mut now = 0.0;
                        let mut play = |out: &crate::director::Output, look: bool| {
                            player.show_demo(now, out, Default::default(), out.t);
                            now += dt;
                            peak = peak.max(player.rig.v(F::Droop));
                            if look {
                                seen.look(&mut player, || format!("{scene:?} {next:?} {stop} {now:.3}"));
                            }
                        };
                        for i in 0..20 {
                            play(&yawning(i as f32 * dt as f32, Scene::Cruise), false);
                        }
                        for i in 0..stop {
                            play(&yawning(i as f32 * dt as f32, scene), stop == frames);
                        }
                        for i in 0..60 {
                            play(&yawning(i as f32 * dt as f32, next), true);
                        }
                    }
                println!("{scene:?} {next:?}: peak {peak} {seen:?}");
                assert!(peak > 0.9 && seen.crossed.is_empty(), "{peak} {:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                assert!(seen.eyes > 2000, "{:?}", seen.sharpest);
                });
            }
        });
    }

    /// A stop keeps its own face all the way to the doze, also at a light.
    #[test]
    fn a_stop_never_droops() {
        use crate::{life::Gesture, rig::F, signals::Signals};
        for traffic in [0, 1] {
            let stop = Signals { standstill: true, v_ego: 0.0, traffic, ..cruising() };
            let mut player = crate::FacePlayer::new();
            for frame in 0..25 * 20 {
                if frame == 200 {
                    player.rig.life.pose(Gesture::Sigh, 0.0, 0.0);
                }
                player.step(0.05, &stop);
                assert_eq!(player.rig.v(F::Droop), 0.0, "{frame}");
            }
        }
    }

    /// The same thin line in a sigh, in the small yawn of calm driving and among the looks of a section.
    #[test]
    fn drawn_eyes_of_calm_driving_never_draw_a_wedge() {
        use crate::{life::Gesture, rig::F, signals::Signals};
        const DT: f64 = 1.0 / 60.0;
        for gesture in [Gesture::Sigh, Gesture::Yawn] {
            let (mut seen, mut peak) = (Sweep::default(), 0.0_f32);
            let mut player = crate::FacePlayer::new();
            for _ in 0..80 {
                player.step(0.05, &cruising());
            }
            player.rig.life.pose(gesture, 0.0, 0.0);
            for frame in 0..240 {
                player.step(DT, &cruising());
                peak = peak.max(player.rig.v(F::Droop));
                seen.look(&mut player, || format!("{gesture:?} {frame}"));
            }
            println!("{gesture:?}: peak {peak} {seen:?}");
            assert!(peak > 0.8 && player.rig.v(F::Droop).abs() < 0.01, "{gesture:?} {peak}");
            assert!(seen.crossed.is_empty() && seen.sharpest.0 < 90.0, "{seen:?}");
        }
        let section = Signals { section_active: true, ..cruising() };
        let (mut seen, mut peak, mut closing) = (Sweep::default(), 0.0_f32, 0);
        let mut player = crate::FacePlayer::new();
        for frame in 0..(240.0 / DT) as usize {
            player.step(DT, &section);
            let droop = player.rig.v(F::Droop);
            peak = peak.max(droop);
            if droop.abs() > 1e-4 {
                seen.look(&mut player, || format!("section {frame}"));
                closing += usize::from(player.rig.life.openness < 0.9 && droop > 0.3);
                assert!(droop < 0.3 || player.painter.last_blink > 0.999, "a blink at {frame}");
            }
        }
        println!("section: peak {peak} closing {closing} {seen:?}");
        assert!(closing > 0, "life did want to blink during the line");
        assert!(peak > 0.98 && seen.eyes > 500, "{peak} {}", seen.eyes);
        // the half lids before and after it have corners of 92 degrees by themselves
        assert!(seen.crossed.is_empty() && seen.sharpest.0 < 100.0, "{seen:?}");
    }

    /// The calm scripts from the first frame to the last, each also cut off at many moments by a
    /// warning, a lane change or the plain drive: no eye folds, and every drawn shape is reached.
    #[test]
    fn calm_scripts_never_draw_a_wedge() {
        use crate::{rig::F, scene::Scene, variation::{Variation, IDLE_SECS}};
        const DT: f64 = 1.0 / 60.0;
        let scripts = [
            (Variation::Sour, Some(F::Sour)),
            (Variation::Nod, None),
            (Variation::Blank, None),
            (Variation::Content, Some(F::Merry)),
        ];
        std::thread::scope(|scope| {
            for (pick, shape) in scripts {
                for scene in [Scene::Cruise, Scene::Stop] {
                    scope.spawn(move || {
                        let (mut seen, mut peak) = (Sweep::default(), 0.0_f32);
                        let frames = (f64::from(IDLE_SECS) / DT) as usize;
                        for (n, stop) in (0..=frames).rev().step_by(9).enumerate() {
                            let next = [Scene::Cruise, Scene::Fcw, Scene::Lane][n % 3];
                            let mut player = crate::FacePlayer::new();
                            let mut now = 0.0;
                            let mut play = |scene, pick, age: f64, look: bool| {
                                let out = yawning(4.0 + age as f32, scene);
                                player.show_demo(now, &out, pick, age as f32);
                                now += DT;
                                peak = peak.max(shape.map_or(1.0, |shape| player.rig.v(shape)));
                                if look {
                                    seen.look(&mut player, || format!("{pick:?} {next:?} {stop} {age:.3}"));
                                    if shape.is_some_and(|shape| player.rig.v(shape) > 0.3) {
                                        assert!(player.painter.last_blink > 0.99, "{pick:?} blinks at {age:.3}");
                                    }
                                }
                            };
                            for _ in 0..60 {
                                play(scene, Variation::Current, 0.0, false);
                            }
                            for i in 0..stop {
                                play(scene, pick, i as f64 * DT, stop == frames);
                            }
                            for i in 0..45 {
                                play(next, Variation::Current, i as f64 * DT, true);
                            }
                        }
                        println!("{pick:?} {scene:?}: peak {peak} {seen:?}");
                        assert!(peak > 0.98, "{pick:?} {peak}");
                        assert!(seen.crossed.is_empty(), "{:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                        assert!(seen.eyes > 3000 && seen.sharpest.0 < 95.0, "{pick:?} {:?}", seen.sharpest);
                    });
                }
            }
        });
    }

    /// A car beside for a minute and a half, on one side, the other and both, on several drives, then
    /// gone or cut off by a warning; and a long section with all its looks.
    #[test]
    fn long_looks_never_draw_a_wedge() {
        use crate::signals::Signals;
        const DT: f64 = 1.0 / 30.0;
        let left = Signals { left_blindspot: true, ..cruising() };
        let right = Signals { right_blindspot: true, ..cruising() };
        let both = Signals { right_blindspot: true, ..left };
        let section = Signals { section_active: true, ..cruising() };
        let critical = Signals { critical: true, ..cruising() };
        std::thread::scope(|scope| {
            for (name, held) in [("left", left), ("right", right), ("both", both), ("section", section)] {
                scope.spawn(move || {
                    let (mut seen, mut closing) = (Sweep::default(), 0);
                    for drive in 1..=3_u32 {
                        let of = |s: Signals| Signals { started_time: f64::from(drive) * 37.0, ..s };
                        let mut player = crate::FacePlayer::new();
                        for _ in 0..80 {
                            player.step(0.05, &of(cruising()));
                        }
                        for frame in 0..(90.0 / DT) as usize {
                            player.step(DT, &of(held));
                            seen.look(&mut player, || format!("{name} {drive} {frame}"));
                            if player.rig.squint() > 0.999 {
                                closing += usize::from(player.rig.life.openness < 0.9);
                                assert!(player.painter.last_blink > 0.99, "a blink at {name} {drive} {frame}");
                            }
                        }
                        for cut in 0..16 {
                            let then = if cut % 2 == 0 { cruising() } else { critical };
                            let mut player = crate::FacePlayer::new();
                            for _ in 0..80 {
                                player.step(0.05, &of(cruising()));
                            }
                            for _ in 0..20 + cut * 53 {
                                player.step(0.05, &of(held));
                            }
                            for i in 0..24 {
                                player.step(DT, &of(then));
                                seen.look(&mut player, || format!("{name} {drive} cut {cut}+{i}"));
                            }
                        }
                    }
                    println!("{name}: closing {closing} {seen:?}");
                    assert!(closing > 0, "{name}: life did want to blink behind narrowed eyes");
                    assert!(seen.crossed.is_empty(), "{:?}", &seen.crossed[..seen.crossed.len().min(8)]);
                    // eyes squeezed shut over the section's flat half lids have tips of 102 degrees
                    let sharp = if name == "section" { 104.0 } else { 95.0 };
                    assert!(seen.eyes > 10_000 && seen.sharpest.0 < sharp, "{name} {:?}", seen.sharpest);
                });
            }
        });
    }

    /// Only narrowed eyes stop blinking: the open ones of a plain drive still shut now and then.
    #[test]
    fn open_eyes_of_a_plain_drive_still_blink() {
        let mut player = crate::FacePlayer::new();
        let (mut seen, mut blinks, mut shut) = (Sweep::default(), 0, false);
        for frame in 0..180 * 30 {
            player.step(1.0 / 30.0, &cruising());
            seen.look(&mut player, || format!("{frame}"));
            let now = player.painter.last_blink < 0.3;
            blinks += usize::from(now && !shut);
            shut = now;
        }
        println!("{blinks} blinks in 180 s");
        assert!(blinks >= 15, "{blinks}");
    }

    /// Every scene that smiles with its eyes open, from the everyday eyes and back to them.
    #[test]
    fn open_smiles_never_draw_a_wedge() {
        use crate::{
            director::{GazeReactKind, GreetingKind, SeatGazeVariant},
            mood::DriveMood,
            rig::F,
            scene::Scene,
        };
        const DT: f64 = 1.0 / 60.0;
        let mut smiles = vec![(Scene::Bookmark, 1.8, yawning(0.0, Scene::Bookmark))];
        for greeting in [GreetingKind::Noon, GreetingKind::Night, GreetingKind::Arrival] {
            let mut out = yawning(0.0, Scene::Greeting);
            out.overlays.greeting = greeting;
            out.overlays.arrival_mood = DriveMood::Calm;
            smiles.push((Scene::Greeting, greeting.duration(), out));
        }
        for variant in [SeatGazeVariant::Smile, SeatGazeVariant::DoubleBlink] {
            let mut out = yawning(0.0, Scene::GazeMatch);
            out.overlays.gaze_react = GazeReactKind::Driver(variant);
            smiles.push((Scene::GazeMatch, variant.duration(), out));
        }
        for (scene, secs, mut out) in smiles {
            let (mut seen, mut peak) = (Sweep::default(), 0.0_f32);
            let mut player = crate::FacePlayer::new();
            for frame in 0..((secs + 2.0) / DT) as usize {
                let now = frame as f64 * DT;
                let t = now - 1.0;
                let own = (0.0..secs).contains(&t);
                out.scene = if own { scene } else { Scene::Cruise };
                out.t = if own { t } else { 4.0 + now } as f32;
                player.show_demo(now, &out, Default::default(), out.t);
                peak = peak.max(player.rig.v(F::Merry));
                assert!(player.rig.v(F::LidB) < 0.3, "never the shut `^^`");
                seen.look(&mut player, || format!("{scene:?} {t:.3}"));
                if player.rig.v(F::Merry) > 0.3 {
                    assert!(player.painter.last_blink > 0.99, "a blink in the smile: {scene:?} {t:.3}");
                }
            }
            println!("{scene:?}: peak {peak} {seen:?}");
            assert!(peak > 0.9, "{scene:?} {:?} {peak}", out.overlays.greeting);
            assert!(seen.crossed.is_empty(), "{:?}", &seen.crossed[..seen.crossed.len().min(8)]);
            assert!(player.rig.v(F::Merry) < 0.05);
        }
    }

    /// Draws `frames` pictures `dt` apart after four seconds of the same clock running up to 0.
    #[cfg(feature = "raster")]
    fn export_frames(
        dir: &str,
        dt: f64,
        name: &str,
        frames: usize,
        frame: &dyn Fn(&mut crate::FacePlayer, f64),
    ) {
        let mut player = crate::FacePlayer::new();
        let mut raster = crate::raster::Raster::new(super::W as usize, super::H as usize);
        let before = (4.0 / dt) as i32;
        for i in -before..0 {
            frame(&mut player, f64::from(i) * dt);
        }
        for i in 0..frames {
            frame(&mut player, i as f64 * dt);
            raster.px.fill([0.0, 0.0, 0.0, 1.0]);
            player.render(&mut raster, FACE, false).expect("draw");
            std::fs::write(format!("{dir}/{name}-{i:03}.png"), raster.png()).expect("write");
        }
    }

    /// Calm driving with the scripts of `picks` one after the other, as the demo buttons play them.
    fn script(player: &mut crate::FacePlayer, now: f64, picks: &[crate::variation::Variation]) {
        use crate::{scene::Scene, variation::{Variation, IDLE_SECS}};
        let slot = (now / f64::from(IDLE_SECS)).floor();
        let (pick, age) = match picks.get(slot.max(0.0) as usize) {
            Some(pick) if now >= 0.0 => (*pick, now - slot * f64::from(IDLE_SECS)),
            _ => (Variation::Current, 0.0),
        };
        player.show_demo(now, &yawning(4.0, Scene::Cruise), pick, age as f32);
    }

    #[cfg(feature = "raster")]
    #[test]
    #[ignore = "writes the bored looks, the open-eyed smile and a long blind spot to SKETCH_EXPORT_DIR"]
    fn export_variety_frames() {
        use crate::{signals::Signals, variation::Variation};
        let dir = std::env::var("SKETCH_EXPORT_DIR").expect("SKETCH_EXPORT_DIR");
        const DT: f64 = 0.03;
        std::thread::scope(|scope| {
            scope.spawn(|| {
                export_frames(&dir, DT, "bored", 690, &|player, now| {
                    script(player, now, &[Variation::Sour, Variation::Nod, Variation::Blank]);
                });
            });
            scope.spawn(|| {
                export_frames(&dir, DT, "soft", 215, &|player, now| {
                    script(player, now, &[Variation::Content]);
                });
            });
            scope.spawn(|| {
                let left = Signals { left_blindspot: true, ..cruising() };
                export_frames(&dir, DT, "bsd", 860, &|player, now| {
                    let beside = (0.6..24.4).contains(&now);
                    player.step(DT, &if beside { left } else { cruising() });
                });
            });
        });
    }

    #[cfg(feature = "raster")]
    #[test]
    #[ignore = "writes the drooping and the blind-spot eyes frame by frame to SKETCH_EXPORT_DIR"]
    fn export_drawn_frames() {
        use crate::{scene::Scene, signals::Signals};
        let dir = std::env::var("SKETCH_EXPORT_DIR").expect("SKETCH_EXPORT_DIR");
        const DT: f64 = 0.02;
        let play = |name: &str, frames: usize, frame: &dyn Fn(&mut crate::FacePlayer, f64)| {
            export_frames(&dir, DT, name, frames, frame);
        };
        for (name, s) in [
            ("left", Signals { left_blindspot: true, ..cruising() }),
            ("right", Signals { right_blindspot: true, ..cruising() }),
        ] {
            play(name, 130, &|player, t| {
                player.step(DT, &if (0.0..1.6).contains(&t) { s } else { cruising() });
            });
        }
        let from = f64::from(crate::targets::section_fed_up_age());
        play("fedup", 400, &|player, now| {
            let mut out = yawning((now + 4.0) as f32, Scene::Cruise);
            out.signals.section_active = true;
            out.overlays.section_age = Some((from - 0.6 + now) as f32);
            player.show_demo(now, &out, Default::default(), out.t);
        });
        play("yawn", 240, &|player, now| {
            let (scene, t) = match now {
                t if t < 0.0 => (Scene::Cruise, t + 4.0),
                t if t < 4.3 => (Scene::DriveBreak, t),
                t => (Scene::Cruise, t - 4.3),
            };
            player.show_demo(now, &yawning(t as f32, scene), Default::default(), t as f32);
        });
        play("stretch", 190, &|player, now| {
            let (scene, t) = match now {
                t if t < 0.0 => (Scene::Ready, t + 4.0),
                t if t < 3.0 => (Scene::Greeting, t),
                t => (Scene::Ready, t - 3.0),
            };
            player.show_demo(now, &yawning(t as f32, scene), Default::default(), t as f32);
        });
    }

    #[cfg(feature = "raster")]
    #[test]
    #[ignore = "writes R -> P with a close car, its cancels and the ultrasonic poses to PARK_EXPORT_DIR"]
    fn export_parking_frames() {
        use crate::signals::{Gear, Signals};
        let dir = std::env::var("PARK_EXPORT_DIR").expect("PARK_EXPORT_DIR");
        // textures belong to the renderer that made them
        let new = || {
            let raster = crate::raster::Raster::new(super::W as usize, super::H as usize);
            (crate::FacePlayer::new(), raster)
        };
        let shot = |(player, raster): (&mut crate::FacePlayer, &mut crate::raster::Raster), name: String| {
            raster.px.fill([0.0, 0.0, 0.0, 1.0]);
            player.render(raster, FACE, false).expect("draw");
            std::fs::write(format!("{dir}/{name}.png"), raster.png()).expect("write");
        };
        let parked = Signals { gear: Gear::Park, ..reversing() };
        for (name, cut) in [("full", 9.0), ("cut-forming", 0.70), ("cut-fall", 0.95), ("cut-glad", 1.5)] {
            let (mut player, mut raster) = new();
            for _ in 0..60 {
                player.step(0.05, &Signals { parking_zones: 3 << 12, ..reversing() });
            }
            for i in 0..180 {
                let t = f64::from(i) * 0.02;
                let s = Signals { critical: t > cut, ..parked };
                player.step(0.02, &s);
                shot((&mut player, &mut raster), format!("{name}-{i:03}"));
            }
        }
        for (name, at) in [
            ("front", &[1][..]), ("front-right", &[2]), ("right", &[7, 9]), ("rear-right", &[5]),
            ("rear", &[4]), ("rear-left", &[3]), ("left", &[6, 8]), ("front-left", &[0]),
            ("both", &[6, 7]), ("all", &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]),
        ] {
            for level in 1..=3_u32 {
                let (mut player, mut raster) = new();
                let parking_zones = at.iter().map(|i| level << (3 * i)).sum();
                for _ in 0..60 {
                    player.step(0.05, &Signals { parking_zones, ..reversing() });
                }
                shot((&mut player, &mut raster), format!("ultra-{name}-{level}"));
            }
        }
    }

    #[cfg(feature = "raster")]
    #[test]
    #[ignore = "writes the frames of all four arrivals to ARRIVAL_EXPORT_DIR"]
    fn export_arrival_frames() {
        let dir = std::env::var("ARRIVAL_EXPORT_DIR").expect("ARRIVAL_EXPORT_DIR");
        for mood in ARRIVAL_MOODS {
            play_arrival(mood, 0.02, |age, painter, rig| {
                let mut raster = crate::raster::Raster::new(super::W as usize, super::H as usize);
                let mut pen = super::Pen { draw: &mut raster, ox: 0.0, oy: 0.0, s: 1.0, calls: 0 };
                painter
                    .paint(&mut pen, rig, &crate::targets::DAY, 10.0 + age, None)
                    .expect("draw");
                let name = format!("{dir}/{mood:?}-{:03.0}.png", age * 100.0);
                std::fs::write(name, raster.png()).expect("write");
            });
        }
    }

    /// Sweeps the values that shape an eye instead of a list of scenes, so a new expression is covered
    /// before it exists. In the painted picture, brightness around the eye may depend on nothing but the
    /// distance to its outline: a spike, wedge, step or gap in the glow breaks that.
    #[test]
    fn glow_depends_only_on_the_distance_to_the_eye() {
        let (mut shapes, mut broken) = (0, 0);
        let mut worst = (0.0_f32, String::new());
        for (w, h, rad) in [(66.0, 78.0, 31.0), (96.0, 56.0, 28.0), (68.0, 40.0, 31.0)] {
            for case in 0..13 * 3 * 4 * 2 * 4 {
                let of = |step: usize, len: usize| case / step % len;
                let mut o =
                    lids_with_lid_b([0.0, 0.3, 0.6, 1.0][of(39, 4)], of(1, 13) as f32 / 12.0);
                o.tilt = [-0.3, 0.0, 0.3][of(13, 3)];
                o.square = [0.0, 1.0][of(156, 2)];
                (o.closure, o.squint_b, o.wink, o.star) = [
                    (0.0, 0.0, 0.0, 0.0),
                    (0.5, 0.0, 0.0, 0.0),
                    (0.0, 0.2, 0.5, 0.0),
                    (0.0, 0.0, 0.0, 0.6),
                ][of(312, 4)];
                o.grow = super::STROKE;
                let mut raster = crate::raster::Raster::new(2 * HALF, 2 * HALF);
                let outline = draw(&mut raster, HALF as f32, w, h, rad, &o);
                shapes += 1;
                let fault = glow_fault(&raster, &outline, case);
                if fault.0 > 0.1 {
                    broken += 1;
                }
                if fault.0 > worst.0 {
                    let lids = (
                        o.lid_t, o.tilt, o.lid_b, o.square, o.closure, o.squint_b, o.wink, o.star,
                    );
                    worst = (fault.0, format!("{w}x{h} {lids:?} at {:?}", fault.1));
                }
            }
        }
        assert!(broken == 0, "{broken} of {shapes} shapes, worst {worst:?}");
    }

    /// Points on the stroke's outer line, enough to measure how far it reaches.
    fn stroked(outline: &[(f32, f32)]) -> Vec<(f32, f32)> {
        let around = |i: i32| (i as f32 * std::f32::consts::PI / 32.0).sin_cos();
        outline
            .iter()
            .flat_map(|p| (0..64).map(move |i| (p, around(i))))
            .map(|(p, (s, c))| (p.0 + c * super::STROKE, p.1 + s * super::STROKE))
            .collect()
    }

    fn within(p: (f32, f32), outline: &[(f32, f32)]) -> bool {
        let n = outline.len();
        let mut winding = 0;
        for k in 0..n {
            let (a, b) = (outline[k], outline[(k + 1) % n]);
            if (a.1 <= p.1) != (b.1 <= p.1) && a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) < p.0 {
                winding += if a.1 <= p.1 { 1 } else { -1 };
            }
        }
        winding != 0
    }

    #[test]
    fn smile_keeps_the_mockup_arch_and_only_rounds_its_tips() {
        use super::{atan2, COLS, PI};
        for (name, w, h, lid_b, lid_t) in POSES {
            let o = lids_with_lid_b(lid_b, lid_t);
            let edge = outline(w, h, &o);
            // Body: the painted outline (no stroke here) still lies on the arch of the mockup.
            for (i, &(x, y)) in edge.iter().enumerate() {
                let xn = x / (w * 0.5);
                if xn.abs() > 0.72 {
                    continue;
                }
                let (tp, bt) = eye_edges(xn, 0.0, w, h, 31.0, &o, 1.0);
                let want = if i <= COLS { tp } else { bt };
                assert!(
                    (y - want).abs() < 0.5,
                    "{name}: x={x:.1} y={y:.2} {want:.2}"
                );
            }
            // Tips and crown: the direction turns a little at each sample, never a corner or an
            // arrow-like apex.
            let n = edge.len();
            for k in 0..n {
                let (a, b, c) = (edge[(k + n - 1) % n], edge[k], edge[(k + 1) % n]);
                let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                let turn = atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1) * 180.0 / PI;
                // The upper lid meets the rounded box at a shallow angle in the mockup as well.
                let limit = match (b.0.abs() < w * 0.3, lid_t > 0.0) {
                    (true, false) => 9.0,
                    (true, true) => 18.0,
                    (false, _) => 34.0,
                };
                assert!(turn.abs() < limit, "{name}: {turn:.1} deg at {b:?}");
            }
            // A round arch still climbs steadily half way out; a bent arrow is already straight.
            let top = |xn: f32| eye_edges(xn, 0.0, w, h, 31.0, &o, 1.0).0;
            assert!(top(0.4) - top(0.0) < 0.6 * (top(0.8) - top(0.4)), "{name}");
        }
    }

    fn seg_dist(p: (f32, f32), a: (f32, f32), b: (f32, f32)) -> f32 {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-9);
        let t = t.clamp(0.0, 1.0);
        (p.0 - (a.0 + dx * t)).hypot(p.1 - (a.1 + dy * t))
    }

    /// Sleep, waking up and disengaging shut the eyes with the upper lid: both ends are half discs.
    #[test]
    fn shut_eyes_end_in_half_discs() {
        use super::{atan2, PI, STROKE};
        for (name, w, h, lid_t, bend, lid_b) in [
            ("sleep", 66.0, 78.0, 1.0, 1.0, 0.0),
            ("disengage", 66.0, 78.0, 1.0, 0.0, 0.0),
            ("park_wake", 66.0, 74.0, 0.92, 0.0, 0.0),
            ("turned_away", 54.0, 74.0, 0.92, 0.0, 0.0),
            ("relief", 66.0, 78.0, 0.95, 0.6, 0.0),
            ("found", 66.0, 78.0, 1.0, 0.0, 0.3),
        ] {
            let mut o = lids_with_lid_b(lid_b, lid_t);
            o.bend = bend;
            // The body between the ends is the lid line as it was.
            for (i, &(x, y)) in outline(w, h, &o).iter().enumerate() {
                let xn = x / (w * 0.5);
                if xn.abs() > 0.6 {
                    continue;
                }
                let (tp, bt) = eye_edges(xn, 0.0, w, h, 31.0, &o, 1.0);
                let want = if i <= super::COLS { tp } else { bt };
                assert!((y - want).abs() < 0.6, "{name}: {x:.1} {y:.2} {want:.2}");
            }
            o.grow = STROKE;
            let edge = outline(w, h, &o);
            let n = edge.len();
            for k in 0..n {
                let (a, b, c) = (edge[(k + n - 1) % n], edge[k], edge[(k + 1) % n]);
                let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                let turn = atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1) * 180.0 / PI;
                assert!(turn.abs() < 40.0, "{name}: {turn:.1} deg at {b:?}");
            }
            let edge = stroked(&edge);
            for side in [-1.0, 1.0] {
                let end = edge.iter().map(|p| p.0 * side).fold(f32::MIN, f32::max);
                // A disc of radius 7.5 is 12.7 px high 3.5 px before its end; a horn is thinner.
                let near = edge.iter().filter(|p| p.0 * side > end - 3.5);
                let (lo, hi) = near.fold((f32::MAX, f32::MIN), |(lo, hi), p| {
                    (lo.min(p.1), hi.max(p.1))
                });
                assert!((8.0..18.0).contains(&(hi - lo)), "{name}: {:.1}", hi - lo);
            }
        }
    }

    /// The lid comes down over the whole eye without a horn rising at either end or a jump in shape.
    #[test]
    fn closing_lid_never_raises_the_ends() {
        for (w, h) in [(66.0, 78.0), (66.0, 74.0), (72.0, 74.0), (56.0, 92.0)] {
            let mut last: Option<Vec<(f32, f32)>> = None;
            for i in 45..=100 {
                let edge = outline(w, h, &lids_with_lid_b(0.0, i as f32 / 100.0));
                let top = |range: std::ops::Range<f32>| {
                    edge[..=super::COLS]
                        .iter()
                        .filter(|p| range.contains(&(p.0.abs() / (w * 0.5))))
                        .map(|p| p.1)
                        .fold(f32::MAX, f32::min)
                };
                let horn = top(0.0..0.3) - top(0.7..1.1);
                let bow = if i <= 70 { 2.5 } else { 15.0 };
                assert!(horn < bow, "{w}x{h} lid {i}%: {horn:.1} px");
                let n = edge.len();
                for k in 0..n {
                    let (a, b, c) = (edge[(k + n - 1) % n], edge[k], edge[(k + 1) % n]);
                    let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                    let turn = super::atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1);
                    // The lid may bow a little but leaves no crease.
                    assert!(
                        i == 45 || i > 85 || turn.to_degrees() > -15.0,
                        "{w}x{h} lid {i}%: {:.1} deg at {b:?}",
                        turn.to_degrees()
                    );
                }
                if let Some(last) = last.replace(edge.clone()) {
                    for &b in &edge {
                        let step = (0..n)
                            .map(|k| seg_dist(b, last[k], last[(k + 1) % n]))
                            .fold(f32::MAX, f32::min);
                        assert!(step < 3.0, "{w}x{h} lid {i}%: {step:.1} px");
                    }
                }
            }
        }
    }

    /// Regression test: Disengage (closing → held → opening) and `raised` crossing 0 must never
    /// flip upper/lower corner rounding or jump vertices between adjacent frames, and Sleep must
    /// preserve its original slender crescent width and tip reach instead of stubby thick ends.
    #[test]
    fn disengage_transition_has_no_flip_or_vertex_jump() {
        use super::STROKE;
        // 1. Continuous sweep across `raised == 0` (lid_t = 1.0, lid_b = 0.0..0.35):
        //    previously `if raised >= 0.0 { round_raised_ends } else { round_smile_ends }`
        //    flipped instantaneously at the zero crossing.
        let mut prev: Option<Vec<(f32, f32)>> = None;
        for i in 0..=70 {
            let mut o = lids_with_lid_b(i as f32 * 0.005, 1.0);
            o.grow = STROKE;
            let edge = outline(66.0, 78.0, &o);
            if let Some(last) = prev.replace(edge.clone()) {
                let n = last.len();
                for &b in &edge {
                    let d = (0..n)
                        .map(|k| seg_dist(b, last[k], last[(k + 1) % n]))
                        .fold(f32::MAX, f32::min);
                    assert!(
                        d < 1.2,
                        "raised zero-crossing jump at lid_b={:.3}: {d:.2} px",
                        i as f32 * 0.005
                    );
                }
            }
        }

        // 2. Disengage lid closing (0 -> 1) and opening (1 -> 0) at fine steps: no threshold jump
        //    at lid_t = 0.45 and no flip between adjacent frames.
        let mut prev: Option<Vec<(f32, f32)>> = None;
        for i in (0..=100).chain((0..100).rev()) {
            let mut o = lids_with_lid_b(0.0, i as f32 / 100.0);
            o.grow = STROKE;
            let edge = outline(66.0, 78.0, &o);
            if let Some(last) = prev.replace(edge.clone()) {
                let n = last.len();
                for &b in &edge {
                    let d = (0..n)
                        .map(|k| seg_dist(b, last[k], last[(k + 1) % n]))
                        .fold(f32::MAX, f32::min);
                    let limit = if (75..=86).contains(&i) { 3.0 } else { 1.6 };
                    assert!(d < limit, "disengage lid_t={i}% jump: {d:.2} px");
                }
            }
        }

        // 3. Sleep preserves its original slender crescent reach (not chopped into stubby ends).
        let mut sleep = lids_with_lid_b(0.0, 1.0);
        sleep.bend = 1.0;
        sleep.grow = STROKE;
        let edge = stroked(&outline(66.0, 78.0, &sleep));
        let end_x = edge.iter().map(|p| p.0.abs()).fold(0.0_f32, f32::max);
        let tip_y = edge
            .iter()
            .filter(|p| p.0.abs() > 28.0)
            .map(|p| p.1)
            .fold(f32::MAX, f32::min);
        assert!(end_x >= 35.5, "sleep width shrunk to {end_x:.2}");
        assert!(tip_y <= 22.5, "sleep tips chopped down to y={tip_y:.2}");
    }

    #[test]
    fn smile_tips_grow_without_a_jump() {
        let shape = |k: f32| outline(66.0, 78.0, &lids_with_lid_b(k, 0.0));
        let mut last = shape(0.0);
        for i in 1..=100 {
            let next = shape(i as f32 / 100.0);
            let n = last.len();
            for &b in &next {
                let d = (0..n)
                    .map(|k| seg_dist(b, last[k], last[(k + 1) % n]))
                    .fold(f32::MAX, f32::min);
                assert!(d < 1.2, "lid_b={i}%: {d:.2} px");
            }
            last = next;
        }
    }

    /// An eye squeezed by a blink, a squash or its flight into a digit is lower than twice its corner
    /// radius. Its sides stay one round bulge: no ear sticks out at mid height.
    #[test]
    fn squeezed_eyes_grow_no_ears() {
        for (w, rad) in [(66.0, 31.0), (72.0, 36.0), (84.0, 42.0)] {
            // A lid over an almost shut eye leaves a soft bow of its own.
            for (lid_t, bow) in [(0.0, 1.0), (0.12, 3.0), (0.3, 8.0)] {
                let mut last: Option<Vec<(f32, f32)>> = None;
                for pct in (15..=100).rev() {
                    let h = 78.0 * pct as f32 / 100.0;
                    let mut o = lids_with_lid_b(0.0, lid_t);
                    o.grow = super::STROKE;
                    let edge = outline_with(w, h, rad, &o);
                    let n = edge.len();
                    for k in 0..n {
                        let (a, b, c) = (edge[(k + n - 1) % n], edge[k], edge[(k + 1) % n]);
                        let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                        let turn = super::atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1);
                        assert!(
                            turn.to_degrees() > -bow,
                            "w={w} lid={lid_t} height {pct}%: dent of {:.1} deg at {b:?}",
                            turn.to_degrees()
                        );
                    }
                    if let Some(last) = last.replace(edge.clone()) {
                        for &b in &edge {
                            let step = (0..n)
                                .map(|k| seg_dist(b, last[k], last[(k + 1) % n]))
                                .fold(f32::MAX, f32::min);
                            assert!(step < 1.2, "w={w} lid={lid_t} {pct}%: jump {step:.2} px");
                        }
                    }
                }
            }
        }
    }

    /// `SMILE_SVG=<file>` writes every pose as painted, for a look by eye.
    #[test]
    fn smile_svg() {
        let Ok(file) = std::env::var("SMILE_SVG") else {
            return;
        };
        let mut svg = String::from("<svg xmlns='http://www.w3.org/2000/svg' width='1000' height='260' viewBox='0 0 500 130'><rect width='500' height='130'/>");
        for (i, (name, w, h, lid_b, lid_t)) in POSES.into_iter().enumerate() {
            let mut o = lids_with_lid_b(lid_b, lid_t);
            o.grow = super::STROKE;
            let x = 50.0 + 100.0 * i as f32;
            svg += "<polygon fill='#86F2D6' points='";
            for p in outline(w, h, &o) {
                svg += &format!("{:.2},{:.2} ", x + p.0, 60.0 + p.1);
            }
            svg += &format!("'/><text x='{x}' y='122' fill='#fff' font-size='9' text-anchor='middle'>{name}</text>");
        }
        std::fs::write(file, svg + "</svg>").expect("svg");
    }
}

#[cfg(test)]
mod swirl_tests {
    use super::{swirl_dir, swirl_phase};
    use crate::math::{atan2, cos, sin};
    use std::f32::consts::PI;

    const LEFT: f32 = 1.0;
    const RIGHT: f32 = -1.0;

    fn sample(q: f32, t: f32, mir: f32) -> (f32, f32) {
        swirl_dir(q, swirl_phase(t, mir))
    }

    // Signed on-screen angle change (y down: positive = clockwise) between two samples.
    fn turn(a: (f32, f32), b: (f32, f32)) -> f32 {
        let d = atan2(b.1, b.0) - atan2(a.1, a.0);
        (d + 3.0 * PI).rem_euclid(2.0 * PI) - PI
    }

    #[test]
    fn fault_eyes_stay_half_a_turn_apart() {
        for q in [0.0, 0.13, 0.5, 0.87, 1.0] {
            for t in [0.0, 0.4, 1.5, 36000.0] {
                let (l, r) = (sample(q, t, LEFT), sample(q, t, RIGHT));
                assert!((l.0 + r.0).abs() < 1e-5 && (l.1 + r.1).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn both_arms_wind_clockwise() {
        let (q, t, dq) = (0.4, 1.5, 0.01);
        let wind = |mir| turn(sample(q, t, mir), sample(q + dq, t, mir));
        assert!(wind(RIGHT) > 0.0);
        assert!(wind(LEFT) > 0.0);
    }

    #[test]
    fn both_eyes_spin_counter_clockwise() {
        let (q, t, dt) = (0.4, 1.5, 0.01);
        let spin = |mir| turn(sample(q, t, mir), sample(q, t + dt, mir));
        assert!(spin(LEFT) < 0.0);
        assert!(spin(RIGHT) < 0.0);
        // Keep the original right eye path.
        let an = q * PI * 5.0 + t * 5.0 * RIGHT;
        let r = sample(q, t, RIGHT);
        assert!((r.0 - cos(an)).abs() < 1e-6 && (r.1 - sin(an)).abs() < 1e-6);
    }
}
