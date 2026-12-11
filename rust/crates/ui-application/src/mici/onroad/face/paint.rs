//! Vector renderer (port of mockup.html `draw()`), drawn in the mockup's 536×240 space and mapped onto
//! the widget rect. Eyes only (no mouth), one continuous eye outline morphing between all expressions.
//! Known differences to the mockup: no canvas bloom/blur (glow = 2 soft enlarged layers), no vertical
//! top-light gradient, Inter-Bold digits and Pretendard captions instead of Nunito/Jua.
use super::{
    director::Badge,
    math::{atan2, back_out, clamp, cos, ease, ease_in, exp, lerp, sin, wrap},
    rig::{Rgb, Rig, F},
    targets::{p, FaceIcon, Palette, EYE, GPU_COLOR, NUM, SPD, WHEEL},
};
use crate::paint::color;
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, Ring, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    Error,
};
use std::f32::consts::PI;

pub const W: f32 = 536.0;
pub const H: f32 = 240.0;
const N: usize = 40;
const DSIZE: f32 = 124.0;
const CAP: f32 = DSIZE * 0.72;
/// Digit cell width (Inter Bold "0" ≈ 0.62 em, mockup `CW = measure('0') * 1.04`).
const CW: f32 = DSIZE * 0.62 * 1.04;

pub fn rgba(c: Rgb, a: f32) -> u32 {
    let byte = |v: f32| clamp(v, 0.0, 255.0).round() as u8;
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
    bend: f32,
    star: f32,
    swirl: f32,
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
        self.draw.circle(self.pt(x, y), r * self.s, rgba(c, a))
    }
    fn line(&mut self, a: (f32, f32), b: (f32, f32), w: f32, c: Rgb, al: f32) -> Result<(), Error> {
        if al <= 0.004 {
            return Ok(());
        }
        self.calls += 1;
        self.draw.line(
            self.pt(a.0, a.1),
            self.pt(b.0, b.1),
            w * self.s,
            rgba(c, al),
        )?;
        // round caps
        self.draw
            .circle(self.pt(a.0, a.1), w * self.s / 2.0, rgba(c, al))?;
        self.draw
            .circle(self.pt(b.0, b.1), w * self.s / 2.0, rgba(c, al))
    }
    fn polyline(&mut self, pts: &[(f32, f32)], w: f32, c: Rgb, a: f32) -> Result<(), Error> {
        for pair in pts.windows(2) {
            if let [p0, p1] = pair {
                self.line(*p0, *p1, w, c, a)?;
            }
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
        self.draw.rounded(self.rect(x, y, w, h), round, rgba(c, a))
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
        let round = clamp(2.0 * r / w.min(h), 0.0, 1.0);
        self.draw.rounded_outline(
            self.rect(x, y, w, h),
            RoundedOutline {
                roundness: round,
                segments: 8,
                thickness: thick * self.s,
                color: rgba(c, a),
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
        self.calls += 1;
        self.draw.ring(Ring {
            center: self.pt(x, y),
            inner: (r - thick / 2.0).max(0.0) * self.s,
            outer: (r + thick / 2.0) * self.s,
            start: a0.to_degrees(),
            end: a1.to_degrees(),
            segments: 24,
            color: rgba(c, a),
        })
    }
    fn strip(&mut self, pts: &[Point], c: Rgb, a: f32) -> Result<(), Error> {
        if a <= 0.004 || pts.len() < 3 {
            return Ok(());
        }
        self.calls += 1;
        self.draw.triangle_strip(pts, rgba(c, a))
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
        self.draw.text(openpilot_ui_framework::draw::TextDraw {
            font,
            text,
            position: Point {
                x: at.x - w / 2.0,
                y: at.y - size / 2.0,
            },
            size,
            spacing: 0.0,
            color: rgba(c, a),
        })
    }
    fn text_left(
        &mut self,
        text: &str,
        font: Font,
        size: f32,
        x: f32,
        y: f32,
        c: Rgb,
        a: f32,
    ) -> Result<f32, Error> {
        let px = size * self.s;
        let w = self.draw.measure(font, text, px, 0.0).x / self.s;
        if a > 0.004 && !text.is_empty() {
            self.calls += 1;
            let at = self.pt(x, y);
            self.draw.text(openpilot_ui_framework::draw::TextDraw {
                font,
                text,
                position: Point {
                    x: at.x,
                    y: at.y - px / 2.0,
                },
                size: px,
                spacing: 0.0,
                color: rgba(c, a),
            })?;
        }
        Ok(w)
    }
}

/// Eye blink envelope (mockup `blinkF`): a blink every 3.7 s, a double blink every third cycle.
pub fn blink(t: f32) -> f32 {
    let k = (t / 3.7).floor();
    let p = t - k * 3.7;
    let mut f: f32 = 1.0;
    let mut dip = |a: f32, d: f32| {
        if p > a && p < a + d {
            f = f.min(1.0 - sin((p - a) / d * PI));
        }
    };
    dip(3.38, 0.2);
    if (k as i64).rem_euclid(3) == 1 {
        dip(3.08, 0.18);
    }
    f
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
    let ang = f * half;
    let (dx, dy) = (p1.0 - r, p1.1);
    let den = cos(ang) * dy - sin(ang) * dx;
    if den.abs() < 1e-6 {
        r
    } else {
        (r * dy) / den
    }
}

/// Builds one eye outline as a triangle strip (top[i], bottom[i] pairs) into `out`; returns the point count.
#[allow(clippy::too_many_arguments)]
fn eye_strip(
    out: &mut [Point; 2 * (N + 1)],
    pen: &Pen<'_>,
    cx: f32,
    cy: f32,
    w: f32,
    h: f32,
    rad: f32,
    o: Lids,
    mir: f32,
    t: f32,
    rot: (f32, f32, f32),
) -> usize {
    const MIN_T: f32 = 9.0;
    let (rc, rs, pivot) = (cos(rot.0), sin(rot.0), (rot.1, rot.2));
    let spin = sin(t * 2.4) * 0.15 * mir;
    let star_r = w.max(h) * 0.62;
    let place = |x: f32, y: f32| {
        let (mut x, mut y) = (x, y);
        if o.star > 0.01 {
            let th = atan2(y - cy, x - cx) - spin;
            let sr = star_radius(th, star_r);
            x = lerp(x, cx + cos(th + spin) * sr, o.star);
            y = lerp(y, cy + sin(th + spin) * sr, o.star);
        }
        let (dx, dy) = (x - pivot.0, y - pivot.1);
        pen.pt(pivot.0 + dx * rc - dy * rs, pivot.1 + dx * rs + dy * rc)
    };
    let mut n = 0;
    for i in 0..=N {
        let xn = -1.0 + 2.0 * i as f32 / N as f32;
        let x = cx + xn * w / 2.0;
        let ax = xn.abs() * w / 2.0;
        let edge = w / 2.0 - rad;
        let mut cut = 0.0;
        if ax > edge {
            let d = (ax - edge) / rad.max(1.0);
            cut = rad * (1.0 - (1.0 - d * d).max(0.0).sqrt());
        }
        let mut tp = cy - h / 2.0 + cut;
        let mut bt = cy + h / 2.0 - cut;
        let lid = cy - h / 2.0 + h * o.lid_t + o.tilt * xn * mir * h * 0.32;
        tp = tp.max(lid);
        if o.lid_b > 0.001 {
            let sx = (1.0 - xn * xn).max(0.0).sqrt();
            let at = cy + h * 0.16 - h * 0.46 * sx;
            let th = h * 0.27 * (0.6 + 0.4 * sx);
            tp = lerp(tp, at, o.lid_b);
            bt = lerp(bt, at + th, o.lid_b);
        }
        if bt - tp < MIN_T {
            let mid = (tp + bt) / 2.0 + o.bend * 7.0 * (1.0 - xn * xn);
            tp = mid - MIN_T / 2.0;
            bt = mid + MIN_T / 2.0;
        }
        if let Some([top, bottom]) = out
            .get_mut(n..n + 2)
            .and_then(|pair| <&mut [Point; 2]>::try_from(pair).ok())
        {
            *top = place(x, tp);
            *bottom = place(x, bt);
            n += 2;
        }
    }
    n
}

pub struct Painter {
    strip: [Point; 2 * (N + 1)],
    glow: [Point; 2 * (N + 1)],
}

impl Default for Painter {
    fn default() -> Self {
        Self::new()
    }
}

impl Painter {
    pub fn new() -> Self {
        Self {
            strip: [Point::default(); 2 * (N + 1)],
            glow: [Point::default(); 2 * (N + 1)],
        }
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
        let v = |k: F| rig.v(k);
        let a = |i: usize| clamp(rig.prop(i), 0.0, 1.0);
        let col = |i: usize| rig.colors.get(i).copied().unwrap_or(WHITE);
        pen.rrect(0.0, 0.0, W, H, 0.0, BLACK, 1.0)?;
        let br = sin(t * PI * 2.0 / 3.4);
        let nm = clamp(v(F::Nm), 0.0, 1.2);
        let hop = clamp(v(F::Hop), 0.0, 1.0);
        let hop_y = -(sin(t * 6.5)).abs() * 9.0 * hop;
        let fx = 268.0;
        let fy = 112.0 + hop_y + br * 1.2;
        let sep = 128.0;
        let (gx, gy) = (v(F::Gx), v(F::Gy));
        let gv = rig.spring(F::Gx).v.abs() + rig.spring(F::Gy).v.abs();
        let stretch = if tg.scan_gaze {
            0.0
        } else {
            clamp(gv / 700.0, 0.0, 0.28)
        };
        let land = hop * (1.0 - sin(t * 6.5).abs()).powi(6) * 0.14;
        let rot = v(F::Rot);
        let pivot = (fx, fy + 40.0);
        let fy_n = fy - 20.0 * clamp(v(F::Wh), 0.0, 1.0);
        let len = v(F::Nlen).max(1.0);
        let cell_x = |i: f32| fx + (len / 2.0 - i - 0.5) * CW;
        let back = tg.face[F::Nm as usize] < 0.5;
        let pop_p = clamp((0.42 - nm) / 0.3, 0.0, 1.0);
        let pop_g = if pop_p <= 0.0 {
            0.0
        } else {
            1.0 - exp(-4.5 * pop_p) * cos(pop_p * PI * 3.0)
        };
        let e1 = ease(nm / 0.55);
        let e_a = if back {
            if pop_p > 0.0 {
                1.0
            } else {
                0.0
            }
        } else {
            1.0 - ease((nm - 0.36) / 0.24)
        };

        // ---- speed streaks (hard acceleration up, hard braking down) ----
        if a(p::WIND) > 0.01 {
            let k = a(p::WIND);
            let dir = rig.wind_dir;
            for i in 0..11 {
                let i = i as f32;
                let sd = wrap((sin(i * 91.7 + 3.3) * 43758.5).abs(), 1.0);
                let sd2 = wrap((sin(i * 17.1 + 0.7) * 9631.3).abs(), 1.0);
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
                pen.line(
                    (x, y),
                    (x, y + l),
                    3.2 + sd2 * 2.4,
                    [220.0, 245.0, 255.0],
                    k * 0.5 * fade,
                )?;
            }
        }

        // ---- eyes ----
        if e_a > 0.01 {
            let quiet = v(F::LidT) < 0.6 && v(F::Swirl) < 0.5 && v(F::Star) < 0.5 && nm < 0.2;
            let bl = if quiet {
                blink(if tg.slow { t / 1.7 } else { t })
            } else {
                1.0
            };
            let mut w = v(F::Ew).max(8.0)
                * (1.0 + 0.012 * br)
                * (1.0 + stretch)
                * (1.0 + rot.abs() * 0.35)
                * (1.0 + (1.0 - bl) * 0.12)
                * (1.0 + land);
            let mut h =
                v(F::Eh).max(6.0) * (1.0 + 0.015 * br) * bl * (1.0 - stretch * 0.55) * (1.0 - land);
            if let Some(psc) = tg.psc {
                w *= psc * (1.0 - 0.12 * tg.pst);
                h *= psc * (1.0 + 0.2 * tg.pst);
            }
            let (dw, dh) = (CW * 0.62, CAP * 0.62);
            let sq = sin(PI * e1);
            if back {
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
            let lids = Lids {
                lid_t: clamp(v(F::LidT), 0.0, 1.0) * (1.0 - e1),
                tilt: v(F::Tilt) * (1.0 - e1),
                lid_b: clamp(v(F::LidB), 0.0, 1.0) * (1.0 - e1),
                bend: v(F::Bend),
                star: clamp(v(F::Star), 0.0, 1.0) * (1.0 - e1),
                swirl: v(F::Swirl) * (1.0 - e1),
            };
            let mut eye = col(EYE);
            if tg.pulse_eye {
                let rate = if tg.rate > 0.0 { tg.rate } else { 1.6 };
                eye = mix(
                    eye,
                    [60.0, 8.0, 6.0],
                    0.5 * (0.5 - 0.5 * cos(t * PI * 2.0 * rate)),
                );
            }
            let ea = 0.62;
            let hr = (sep / 2.0) / sin(ea);
            let yaw = clamp(gx / 58.0, -0.78, 0.78);
            let pitch = clamp(gy / 60.0, -0.45, 0.45);
            for (d, mir, cell) in [
                (-1.0_f32, 1.0_f32, len.round().max(1.0) - 1.0),
                (1.0, -1.0, 0.0),
            ] {
                let ang = yaw + d * ea;
                let f = cos(ang).max(0.18) / cos(ea);
                let wsc = lerp(1.0, f, 0.36);
                let hsc = cos(pitch * 1.1);
                let asym = 1.0 + v(F::Asym) * (if d < 0.0 { 0.28 } else { -0.22 }) * (1.0 - e1);
                let px = fx + v(F::Sx) + hr * sin(ang);
                let py = fy + 84.0 * sin(pitch) + d * yaw * pitch * 10.0;
                let ex = if back { px } else { lerp(px, cell_x(cell), e1) };
                let ey = if back { py } else { lerp(py, fy_n, e1) };
                let ww = w * asym * if back { wsc } else { lerp(wsc, 1.0, e1) };
                let hh = h * asym * if back { hsc } else { lerp(hsc, 1.0, e1) };
                let xx = clamp(v(F::Xx), 0.0, 1.15);
                if xx > 0.02 && nm < 0.05 {
                    let l = lerp(ww, ww * 0.78, xx.min(1.0));
                    let an = xx * PI / 4.0;
                    for sg in [1.0, -1.0] {
                        let (c, s) = (cos(sg * an) * l / 2.0, sin(sg * an) * l / 2.0);
                        pen.line(
                            (ex - c, ey + 3.0 - s),
                            (ex + c, ey + 3.0 + s),
                            10.0,
                            eye,
                            e_a,
                        )?;
                    }
                    continue;
                }
                if ww < 0.5 || hh < 0.5 {
                    continue;
                }
                let r = (rad * asym).min(ww / 2.0);
                // glow: one enlarged soft layer, then the eye itself
                for (grow, alpha) in [(14.0, 0.08), (6.0, 0.16)] {
                    let n = eye_strip(
                        &mut self.glow,
                        pen,
                        ex,
                        ey,
                        ww + grow,
                        hh + grow,
                        r + grow / 2.0,
                        lids,
                        mir,
                        t,
                        (rot, pivot.0, pivot.1),
                    );
                    pen.strip(self.glow.get(..n).unwrap_or(&[]), eye, e_a * alpha)?;
                }
                let n = eye_strip(
                    &mut self.strip,
                    pen,
                    ex,
                    ey,
                    ww,
                    hh,
                    r,
                    lids,
                    mir,
                    t,
                    (rot, pivot.0, pivot.1),
                );
                pen.strip(self.strip.get(..n).unwrap_or(&[]), eye, e_a)?;
                if lids.swirl > 0.02 {
                    let mut prev = (ex, ey);
                    for i in 1..=24 {
                        let q = i as f32 / 24.0;
                        let an = q * PI * 5.0 + t * 5.0 * mir;
                        let r2 = q * ww.min(hh) * 0.46;
                        let next = (ex + cos(an) * r2, ey + sin(an) * r2);
                        pen.line(prev, next, 5.0 * lids.swirl.min(1.0), BLACK, e_a)?;
                        prev = next;
                    }
                }
            }
        }

        // ---- digits grow out of the eye blobs ----
        let rev = ease((nm - 0.38) / 0.4);
        let mut num = [0u8; 4];
        let digits = format_num(tg.val, &mut num);
        if rev > 0.01 && !back {
            let size = DSIZE * lerp(0.55, 1.0, back_out(rev));
            pen.text(digits, Font::Bold, size, fx, fy_n, col(NUM), rev)?;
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
                    tint: rgba(tint, clamp(wh, 0.0, 1.0)),
                })?;
            }
            let cyc = if tg.rate > 2.0 { 1.6 } else { 2.4 };
            let hp = wrap(t, cyc) / cyc;
            let drop = if hp < 0.5 {
                0.0
            } else if hp < 0.62 {
                ease((hp - 0.5) / 0.12)
            } else if hp < 0.82 {
                1.0
            } else {
                1.0 - ease((hp - 0.82) / 0.18)
            };
            let bob = sin(t * PI * 2.0 / 1.1) * 3.0 * (1.0 - drop);
            for d in [-1.0, 1.0] {
                let hx = d * (lerp(r + 38.0, r + 8.0, drop) + bob + r * 0.04);
                pen.circle(fx + hx, yc - r * 0.14, 15.0, pal.mint, clamp(wh, 0.0, 1.0))?;
            }
        }

        // ---- face accessories ----
        let (ew, eh) = (v(F::Ew), v(F::Eh));
        if a(p::SWEAT) > 0.01 {
            let k = a(p::SWEAT);
            let q = wrap(t * 0.55, 1.0);
            let (x, y) = (
                fx + sep / 2.0 + ew / 2.0 + 14.0 + gx * 1.6,
                fy - eh / 2.0 - 12.0 + gy * 1.2 - (1.0 - k) * 30.0 + q * 18.0,
            );
            pen.circle(x, y, 8.0 * k, pal.sweat, 1.0 - q * 0.6)?;
            pen.circle(x, y - 6.0 * k, 4.5 * k, pal.sweat, 1.0 - q * 0.6)?;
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
        let corner = |i: f32| 20.0 + (len.round() - i - 0.5) * CW * 0.3;
        if back && nm > 0.02 {
            let ek = ease((1.0 - clamp(nm, 0.0, 1.0)) / 0.8);
            let x = lerp(fx, corner((len - 1.0) / 2.0), ek);
            let y = lerp(fy_n, 216.0, ek) - sin(PI * ek) * 28.0;
            pen.text(
                digits,
                Font::Bold,
                DSIZE * lerp(1.0, 0.3, ek),
                x,
                y,
                mix(col(NUM), col(SPD), ek),
                1.0,
            )?;
        } else if a(p::SPD) > 0.01 {
            let k = a(p::SPD);
            let text = if tg.spd_dash { "--" } else { digits };
            let x = corner((len - 1.0) / 2.0);
            pen.text(
                text,
                Font::Bold,
                DSIZE * 0.3,
                x,
                216.0 + (1.0 - k) * 20.0,
                col(SPD),
                k,
            )?;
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
                pen.text("Z", Font::Bold, z * k, x, fy - 18.0 - ph * 92.0, pal.fg, al)?;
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
        if a(p::TXT) > 0.01 {
            let k = v_prop(rig, p::TXT);
            pen.text(
                tg.caption.as_str(),
                Font::Pretendard,
                32.0,
                fx,
                212.0 + (1.0 - k) * 24.0,
                WHITE,
                a(p::TXT),
            )?;
        }

        // ---- eGPU pill, top-left ----
        if a(p::GPU) > 0.01 {
            let q = clamp(v_prop(rig, p::GPU) * v(F::GpuS), 0.0, 1.3);
            let al = a(p::GPU);
            let c = col(GPU_COLOR);
            let (main, main_font, main_size) = if tg.badge == Badge::Internal {
                ("내장", Font::Pretendard, 26.0)
            } else {
                ("eGPU", Font::Bold, 22.0)
            };
            let label = match tg.badge {
                Badge::Loading => "준비",
                Badge::Error => "오류",
                _ => "",
            };
            let w1 = pen.draw.measure(main_font, main, main_size * pen.s, 0.0).x / pen.s;
            let w2 = if label.is_empty() {
                0.0
            } else {
                pen.draw
                    .measure(Font::Pretendard, label, 26.0 * pen.s, 0.0)
                    .x
                    / pen.s
                    + 10.0
            };
            let pw = (44.0 + w1 + w2) * q;
            pen.rrect(16.0, 14.0, pw, 38.0 * q, 19.0 * q, WHITE, al * 0.10)?;
            pen.rrect_line(16.0, 14.0, pw, 38.0 * q, 19.0 * q, 2.0, c, al * 0.55)?;
            let (dx, dy) = (16.0 + 20.0 * q, 14.0 + 19.0 * q);
            if tg.badge == Badge::Loading {
                pen.arc(dx, dy, 7.0 * q, 4.0, t * 6.0, t * 6.0 + PI * 1.4, c, al)?;
            } else {
                let pul = match tg.badge {
                    Badge::Error => 0.35 + 0.65 * (0.5 + 0.5 * cos(t * PI * 2.0 * 1.6)),
                    Badge::Active => 0.75 + 0.25 * sin(t * 2.0),
                    _ => 1.0,
                };
                pen.circle(dx, dy, 7.0 * q, c, al * pul)?;
            }
            if q > 0.6 {
                let w = pen.text_left(
                    main,
                    main_font,
                    main_size,
                    16.0 + 34.0 * q,
                    dy + 1.0,
                    WHITE,
                    al,
                )?;
                if !label.is_empty() {
                    pen.text_left(
                        label,
                        Font::Pretendard,
                        26.0,
                        16.0 + 34.0 * q + w + 10.0,
                        dy + 2.0,
                        c,
                        al,
                    )?;
                }
            }
        }

        // ---- top-row and edge props ----
        if a(p::HORIZON) > 0.01 {
            let k = a(p::HORIZON);
            let (hw, y) = (230.0, 184.0);
            let (c, s) = (cos(tg.hz_tilt), sin(tg.hz_tilt));
            let at = |u: f32, w: f32| (fx + u * c - w * s, y + u * s + w * c);
            pen.line(
                at(-hw / 2.0, 0.0),
                at(hw / 2.0, 0.0),
                4.0,
                tg.hz_col,
                k * 0.28,
            )?;
            let pc = if tg.hz_pct < 0.0 {
                1.0
            } else {
                tg.hz_pct / 100.0
            };
            pen.line(
                at(-hw / 2.0, 0.0),
                at(-hw / 2.0 + hw * pc, 0.0),
                4.0,
                tg.hz_col,
                k * 0.95,
            )?;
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
        if a(p::DMG) > 0.01 {
            let k = a(p::DMG);
            let (pw, gap, y, h) = (10.0, 5.0, 72.0, 16.0);
            let tw = 6.0 * pw + 5.0 * gap;
            let x0 = 18.0;
            if tg.dm_m >= 0.999 {
                pen.rrect(
                    x0 - 2.0,
                    y - h / 2.0 - 2.0,
                    tw + 4.0,
                    h + 4.0,
                    h / 2.0 + 2.0,
                    tg.dm_col,
                    k * 0.25,
                )?;
                pen.rrect(x0, y - h / 2.0, tw, h, h / 2.0, tg.dm_col, k)?;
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
            if tg.lock_ref {
                for d in [-1.0, 1.0] {
                    pen.circle(x + d * 12.0, y, 6.5, pal.bad, k)?;
                }
            } else {
                pen.arc(x, y, 11.0, 4.0, 0.0, PI * 2.0, WHITE, k * 0.16)?;
                pen.arc(
                    x,
                    y,
                    11.0,
                    4.0,
                    -PI / 2.0,
                    -PI / 2.0 + PI * 2.0 * clamp(tg.lock_p, 0.0, 1.0),
                    pal.dim,
                    k,
                )?;
            }
        }
        if a(p::WIFI) > 0.01 {
            let k = a(p::WIFI);
            let (x, y) = (W - 27.0, H - 13.0);
            for r in [8.0, 15.0] {
                pen.arc(x, y, r, 4.6, -PI * 0.76, -PI * 0.24, pal.mint, k)?;
            }
            pen.circle(x, y - 0.5, 3.3, pal.mint, k)?;
        }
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
            pen.arc(x, y - 7.0 * k, 8.5 * k, 3.5 * k, 0.0, PI * 2.0, c, al)?;
            pen.arc(
                x,
                y + 17.0 * k,
                15.0 * k,
                3.5 * k,
                PI * 1.12,
                PI * 1.88,
                c,
                al,
            )?;
            if tg.face_icon == FaceIcon::Lost {
                pen.text("?", Font::Bold, 20.0 * k, x + 22.0 * k, y - 8.0 * k, c, al)?;
            }
        }
        if a(p::I_TURN) > 0.01 {
            let k = icon_k(p::I_TURN);
            let c = pal.warn;
            let m = if tg.cdir < 0.0 { -1.0 } else { 1.0 };
            let (x, y) = (fx, 30.0);
            pen.rrect_line(
                x - 19.0 * k,
                y - 19.0 * k,
                38.0 * k,
                38.0 * k,
                10.0 * k,
                3.5,
                c,
                a(p::I_TURN),
            )?;
            let q = |u: f32, w: f32| (x + m * u * k, y + w * k);
            pen.polyline(
                &[
                    q(-6.0, 12.0),
                    q(-6.0, 0.0),
                    q(-4.0, -4.5),
                    q(0.0, -6.0),
                    q(7.0, -6.0),
                ],
                6.0,
                c,
                a(p::I_TURN),
            )?;
            pen.polyline(
                &[q(3.0, -12.0), q(9.0, -6.0), q(3.0, 0.0)],
                6.0,
                c,
                a(p::I_TURN),
            )?;
            if tg.atc_dist > 0 {
                let mut buf = [0u8; 8];
                let text = format_dist(tg.atc_dist, &mut buf);
                let w = pen.draw.measure(Font::Bold, text, 20.0 * pen.s, 0.0).x / pen.s;
                let tx = if m < 0.0 {
                    x - 28.0 - w / 2.0
                } else {
                    x + 28.0 + w / 2.0
                };
                pen.text(text, Font::Bold, 20.0, tx, y + 1.0, c, a(p::I_TURN))?;
            }
        }
        if a(p::I_UP) > 0.01 {
            chev(
                pen,
                fx,
                30.0 - 3.0 * sin(t * 4.0),
                14.0 * icon_k(p::I_UP),
                pal.ok,
                false,
                a(p::I_UP),
            )?;
        }
        if a(p::I_DOWN) > 0.01 {
            chev(
                pen,
                fx,
                30.0 + 3.0 * sin(t * 4.0),
                14.0 * icon_k(p::I_DOWN),
                pal.warn,
                true,
                a(p::I_DOWN),
            )?;
        }
        if a(p::I_CURVE) > 0.01 {
            let k = icon_k(p::I_CURVE);
            let m = if tg.cdir < 0.0 { -1.0 } else { 1.0 };
            let s = 15.0 * k;
            let (x, y) = (fx, 30.0);
            let mut pts = [(0.0, 0.0); 9];
            for (i, slot) in pts.iter_mut().enumerate() {
                let u = i as f32 / 8.0;
                // quadratic from (-0.6, 1) via (-0.6, -0.2) to (0.5, -0.5)
                let bx = (1.0 - u) * (1.0 - u) * -0.6 + 2.0 * u * (1.0 - u) * -0.6 + u * u * 0.5;
                let by = (1.0 - u) * (1.0 - u) * 1.0 + 2.0 * u * (1.0 - u) * -0.2 + u * u * -0.5;
                *slot = (x + m * bx * s, y + by * s);
            }
            pen.polyline(&pts, 8.0, pal.warn, a(p::I_CURVE))?;
            pen.polyline(
                &[
                    (x + m * 0.15 * s, y - 0.95 * s),
                    (x + m * 0.6 * s, y - 0.5 * s),
                    (x + m * 0.15 * s, y - 0.05 * s),
                ],
                8.0,
                pal.warn,
                a(p::I_CURVE),
            )?;
        }
        if a(p::FCWCAR) > 0.01 {
            let k = a(p::FCWCAR);
            let sh = sin(t * 40.0) * 2.2;
            let sc = lerp(0.6, 1.12, k);
            let y0 = lerp(-40.0, 36.0, k);
            car_rear(pen, fx + sh, y0, sc, pal.bad, k, 0.2, 1.0)?;
        }
        if a(p::PUFF) > 0.01 {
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
                    0.75 * sin(PI * u),
                )?;
            }
        }
        if a(p::I_LEAD) > 0.01 {
            let k = a(p::I_LEAD);
            let ph = wrap(t, 4.2) / 4.2;
            let app = if ph < 0.7 { ease(ph / 0.7) } else { 1.0 };
            let fade = if ph < 0.86 {
                1.0
            } else {
                1.0 - ease((ph - 0.86) / 0.14)
            };
            let g = 0.35 + 0.65 * app * fade;
            let pulse = 0.85 + 0.15 * sin(t * PI * 2.0 / 1.6);
            pen.rrect_line(
                4.0,
                4.0,
                W - 8.0,
                H - 8.0,
                12.0,
                7.0,
                pal.amber,
                k * g * pulse,
            )?;
            let sc = lerp(0.5, 1.18, app);
            let y0 = lerp(-40.0, lerp(20.0, 58.0, app), k);
            car_rear(
                pen,
                fx + tg.lead_x,
                y0,
                sc,
                pal.amber,
                k * fade,
                0.16,
                0.35 + 0.65 * app,
            )?;
        }
        if a(p::I_CAM) > 0.01 {
            let k = icon_k(p::I_CAM);
            let al = a(p::I_CAM);
            pen.rrect(
                fx - 17.0 * k,
                30.0 - 9.0 * k,
                34.0 * k,
                22.0 * k,
                7.0 * k,
                pal.warn,
                al,
            )?;
            pen.rrect(
                fx - 6.0 * k,
                30.0 - 14.0 * k,
                12.0 * k,
                7.0 * k,
                3.0 * k,
                pal.warn,
                al,
            )?;
            pen.circle(fx, 32.0, 6.5 * k, BLACK, al)?;
            pen.circle(fx, 32.0, 3.0 * k, pal.warn, al)?;
        }
        if a(p::I_BUMP) > 0.01 {
            let k = icon_k(p::I_BUMP);
            let al = a(p::I_BUMP);
            pen.arc(
                fx,
                30.0 + 12.0 * k,
                14.0 * k,
                8.0 * k,
                PI,
                PI * 2.0,
                pal.warn,
                al,
            )?;
            pen.line(
                (fx - 26.0 * k, 30.0 + 11.0 * k),
                (fx + 26.0 * k, 30.0 + 11.0 * k),
                4.0,
                pal.warn,
                al,
            )?;
        }
        if a(p::I_SCHOOL) > 0.01 {
            let k = icon_k(p::I_SCHOOL);
            let al = a(p::I_SCHOOL);
            let w = pen
                .draw
                .measure(Font::Pretendard, "어린이", 22.0 * pen.s, 0.0)
                .x
                / pen.s
                + 22.0;
            pen.rrect(
                fx - w / 2.0 * k,
                30.0 - 16.0 * k,
                w * k,
                32.0 * k,
                16.0 * k,
                pal.warn,
                al,
            )?;
            pen.text("어린이", Font::Pretendard, 22.0 * k, fx, 31.0, BLACK, al)?;
        }
        if a(p::I_PHONE) > 0.01 {
            let k = a(p::I_PHONE);
            let wig = if tg.phone_shake {
                sin(t * PI * 2.0 * 3.2) * 6.0
            } else {
                0.0
            };
            let (x, y) = (
                fx - 176.0 + wig,
                lerp(H + 40.0, 138.0, k) + sin(t * 2.2) * 3.0,
            );
            pen.rrect(x - 20.0, y - 35.0, 40.0, 70.0, 11.0, pal.amber, k * 0.18)?;
            pen.rrect_line(x - 20.0, y - 35.0, 40.0, 70.0, 11.0, 5.0, pal.amber, k)?;
            pen.line((x - 7.0, y - 25.0), (x + 7.0, y - 25.0), 4.0, pal.amber, k)?;
            pen.circle(x, y + 25.0, 3.0, pal.amber, k)?;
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
                    pen.circle(x, y, 17.0, c, k * 0.25)?;
                    pen.circle(x, y, 12.5, c, k)?;
                } else {
                    pen.circle(x, y, 12.5, [44.0, 48.0, 56.0], k)?;
                }
            }
        }
        if a(p::HZ) > 0.01 {
            let on = if wrap(t, 0.8) < 0.42 { 1.0 } else { 0.12 };
            for d in [-1.0, 1.0] {
                let x = if d < 0.0 { 30.0 } else { W - 30.0 };
                pen.polyline(
                    &[
                        (x - d * 12.0, 96.0),
                        (x + d * 8.0, 120.0),
                        (x - d * 12.0, 144.0),
                    ],
                    9.0,
                    pal.amber,
                    a(p::HZ) * on,
                )?;
            }
        }
        if a(p::I_GEAR) > 0.01 {
            gear(pen, rig, fx, pal, a(p::I_GEAR))?;
        }
        if a(p::LIMIT) > 0.01 {
            let q = v_prop(rig, p::LIMIT);
            let r = 32.0 * q;
            pen.circle(492.0, 46.0, r, WHITE, 1.0)?;
            pen.arc(
                492.0,
                46.0,
                r * 0.86,
                r * 0.24,
                0.0,
                PI * 2.0,
                [224.0, 36.0, 27.0],
                1.0,
            )?;
            let mut buf = [0u8; 4];
            let text = format_num(tg.limit.max(0), &mut buf);
            pen.text(text, Font::Bold, r * 0.95, 492.0, 47.0, BLACK, 1.0)?;
        }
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
            pen.rrect_line(
                4.0,
                4.0,
                W - 8.0,
                H - 8.0,
                12.0,
                7.0,
                pal.bad,
                a(p::BORDER) * (0.35 + 0.65 * pul),
            )?;
        }
        if a(p::CHEV) > 0.01 {
            let k = v_prop(rig, p::CHEV);
            let q = wrap(t, 1.2) / 1.2;
            for i in 0..3 {
                let j = (2 - i) as f32;
                let on = ease((q - j * 0.12) / 0.18);
                let off = 1.0 - ease((q - 0.7) / 0.24);
                let x0 = 34.0 + i as f32 * 20.0 - (1.0 - clamp(k, 0.0, 1.0)) * 100.0;
                let (x, f) = if tg.chev_side > 0 {
                    (W - x0, -1.0)
                } else {
                    (x0, 1.0)
                };
                pen.polyline(
                    &[
                        (x + 9.0 * f, 86.0),
                        (x - 9.0 * f, 120.0),
                        (x + 9.0 * f, 154.0),
                    ],
                    9.0,
                    pal.amber,
                    clamp(k, 0.0, 1.0) * (0.18 + 0.82 * on.min(off)),
                )?;
            }
        }
        if a(p::BSD) > 0.01 {
            let k = a(p::BSD);
            let pul = 0.85 + 0.15 * sin(t * 2.0);
            let half = (H / 2.0 - 24.0) * k;
            for (on, left) in [(tg.bsd.0, true), (tg.bsd.1, false)] {
                if !on {
                    continue;
                }
                let bx = if left { 7.0 } else { W - 7.0 };
                let y0 = (H / 2.0 - half).max(if left { 64.0 } else { 24.0 });
                pen.line((bx, y0), (bx, H / 2.0 + half), 16.0, pal.bad, pul * 0.25)?;
                pen.line((bx, y0), (bx, H / 2.0 + half), 10.0, pal.bad, pul)?;
            }
        }
        Ok(())
    }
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

fn chev(
    pen: &mut Pen<'_>,
    x: f32,
    y: f32,
    s: f32,
    c: Rgb,
    down: bool,
    a: f32,
) -> Result<(), Error> {
    let f = if down { -1.0 } else { 1.0 };
    pen.polyline(
        &[
            (x - s, y + f * s * 0.55),
            (x, y - f * s * 0.45),
            (x + s, y + f * s * 0.55),
        ],
        8.0,
        c,
        a,
    )
}

fn twinkle(pen: &mut Pen<'_>, x: f32, y: f32, s: f32, c: Rgb, a: f32) -> Result<(), Error> {
    if s < 0.5 {
        return Ok(());
    }
    let pts = [
        pen.pt(x, y - s),
        pen.pt(x - s * 0.28, y),
        pen.pt(x + s * 0.28, y),
        pen.pt(x, y + s),
    ];
    pen.strip(&pts, c, a)?;
    let pts = [
        pen.pt(x - s, y),
        pen.pt(x, y + s * 0.28),
        pen.pt(x, y - s * 0.28),
        pen.pt(x + s, y),
    ];
    pen.strip(&pts, c, a)
}

/// Rear view of a car (mockup lead / FCW car): body, roof, tail lights.
#[allow(clippy::too_many_arguments)]
fn car_rear(
    pen: &mut Pen<'_>,
    x: f32,
    y0: f32,
    sc: f32,
    c: Rgb,
    a: f32,
    fill: f32,
    lights: f32,
) -> Result<(), Error> {
    let r = |u: f32, w: f32| (x + u * sc, y0 + w * sc);
    let (bx, by) = r(-80.0, -70.0);
    pen.rrect(bx, by, 160.0 * sc, 70.0 * sc, 20.0 * sc, c, a * fill)?;
    pen.rrect_line(bx, by, 160.0 * sc, 70.0 * sc, 20.0 * sc, 6.0, c, a)?;
    let (rx, ry) = r(-52.0, -82.0);
    pen.rrect_line(rx, ry, 104.0 * sc, 40.0 * sc, 14.0 * sc, 5.0, c, a)?;
    for d in [-1.0, 1.0] {
        let (lx, ly) = r(d * 52.0 - 16.0, -30.0);
        pen.rrect(
            lx,
            ly,
            32.0 * sc,
            12.0 * sc,
            6.0 * sc,
            [255.0, 90.0, 74.0],
            a * lights,
        )?;
    }
    Ok(())
}

/// Gear badge: D chevrons sweep up once, R chevrons keep flowing down, P a ring closes with a dot.
fn gear(pen: &mut Pen<'_>, rig: &Rig, fx: f32, pal: &Palette, k: f32) -> Result<(), Error> {
    let tg = &rig.targets;
    let chev = |pen: &mut Pen<'_>, y: f32, al: f32, up: bool, c: Rgb| {
        let f = if up { 1.0 } else { -1.0 };
        pen.polyline(
            &[
                (fx - 18.0, y + 8.0 * f),
                (fx, y - 7.0 * f),
                (fx + 18.0, y + 8.0 * f),
            ],
            8.0,
            c,
            k * clamp(al, 0.0, 1.0),
        )
    };
    match tg.gear {
        b'D' => {
            let d = tg.d_t.unwrap_or(0.0);
            for i in 0..3 {
                let q = d - i as f32 * 0.22;
                if q <= 0.0 || q >= 1.0 {
                    continue;
                }
                chev(
                    pen,
                    lerp(240.0, 146.0, ease(q)),
                    sin(PI * q) * 1.2,
                    true,
                    pal.ok,
                )?;
            }
        }
        b'R' => {
            let e = tg.r_t.unwrap_or(0.0);
            let (per, gap) = (1.3, 1.3 / 3.0);
            let mut n = (e / gap).floor();
            let mut shown = 0;
            while n >= 0.0 && shown < 4 {
                let q = (e - n * gap) / per;
                if q > 0.0 && q < 1.0 {
                    chev(
                        pen,
                        lerp(176.0, 246.0, q),
                        (sin(PI * q) * 1.6).min(1.0),
                        false,
                        pal.amber,
                    )?;
                }
                n -= 1.0;
                shown += 1;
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
