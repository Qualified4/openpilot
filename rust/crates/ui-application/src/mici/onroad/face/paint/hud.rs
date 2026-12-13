//! Motion graphics of the HUD around the eyes: bottom caption, top-centre icon, limit sign, greeting
//! picture, eGPU pill and Wi-Fi. `Rig::cues` supplies the clocks, so nothing here keeps state, and
//! every shape is built on the stack or in the eye mesh's reused buffers.
use super::{
    super::{
        cue::{pop, Cue, Icon, IconPose, SignPose, CORNER_EXIT},
        director::{Badge, GreetingKind},
        signals::Wifi,
        targets::CaptionMotion,
    },
    *,
};

/// 0 → 1 → 0 over `period`, resting at 0.
fn swell(t: f32, period: f32) -> f32 {
    0.5 - 0.5 * cos(t * PI * 2.0 / period)
}
/// 0 → 1 → 0 while `t` runs through 0..1, else 0.
fn arch(t: f32) -> f32 {
    sin(PI * clamp(t, 0.0, 1.0))
}

use openpilot_ui_framework::{
    draw::{PixelBuffer, TextDraw, TextureResource},
    text::Measure,
};

const CAPTION: f32 = 32.0;

/// Zero-allocation `Draw` adapter that applies non-uniform `(rx, ry)` scaling about `(cx, cy)`
/// without pulling in extra native raylib symbols.
struct StretchDraw<'a> {
    inner: &'a mut dyn Draw,
    cx: f32,
    cy: f32,
    rx: f32,
    ry: f32,
}

impl StretchDraw<'_> {
    fn pt(&self, p: Point) -> Point {
        Point {
            x: self.cx + (p.x - self.cx) * self.rx,
            y: self.cy + (p.y - self.cy) * self.ry,
        }
    }

    fn rect(&self, r: Rect) -> Rect {
        Rect {
            x: self.cx + (r.x - self.cx) * self.rx,
            y: self.cy + (r.y - self.cy) * self.ry,
            width: r.width * self.rx,
            height: r.height * self.ry,
        }
    }
}

impl Measure for StretchDraw<'_> {
    fn measure(&self, font: Font, text: &str, size: f32, spacing: f32) -> Point {
        self.inner.measure(font, text, size, spacing)
    }
}

impl Draw for StretchDraw<'_> {
    fn text(&mut self, mut draw: TextDraw<'_>) -> Result<(), Error> {
        draw.position = self.pt(draw.position);
        self.inner.text(draw)
    }

    fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error> {
        self.inner.rounded(self.rect(rect), roundness, color)
    }

    fn border(&mut self, rect: Rect, thickness: f32, color: u32) -> Result<(), Error> {
        self.inner.border(self.rect(rect), thickness, color)
    }

    fn rounded_outline(&mut self, rect: Rect, outline: RoundedOutline) -> Result<(), Error> {
        self.inner.rounded_outline(self.rect(rect), outline)
    }

    fn texture(
        &mut self,
        tint: bool,
        rect: Rect,
        origin: Point,
        rotation: f32,
    ) -> Result<(), Error> {
        self.inner.texture(tint, self.rect(rect), origin, rotation)
    }

    fn scissor(&mut self, clip: Option<Rect>) -> Result<(), Error> {
        self.inner.scissor(clip.map(|r| self.rect(r)))
    }

    fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error> {
        self.inner.circle(self.pt(center), radius, color)
    }

    fn line(&mut self, start: Point, end: Point, thickness: f32, color: u32) -> Result<(), Error> {
        self.inner
            .line(self.pt(start), self.pt(end), thickness, color)
    }

    fn ring(&mut self, mut ring: Ring) -> Result<(), Error> {
        ring.center = self.pt(ring.center);
        self.inner.ring(ring)
    }

    fn triangle_strip(&mut self, points: &[Point], color: u32) -> Result<(), Error> {
        const CAP: usize = 256;
        let mut buf = [Point::default(); CAP];
        let mut offset = 0;
        while offset < points.len() {
            let end = (offset + CAP).min(points.len());
            let len = end - offset;
            for (dst, &src) in buf[..len].iter_mut().zip(&points[offset..end]) {
                *dst = self.pt(src);
            }
            self.inner.triangle_strip(&buf[..len], color)?;
            if end == points.len() {
                break;
            }
            // Step by an even count (CAP - 2) so strip winding stays consistent across chunks.
            offset += CAP - 2;
        }
        Ok(())
    }

    fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
        const CAP: usize = 255; // 85 * 3
        let mut buf = [Point::default(); CAP];
        let mut offset = 0;
        while offset < points.len() {
            let end = (offset + CAP).min(points.len());
            let len = end - offset;
            for (dst, &src) in buf[..len].iter_mut().zip(&points[offset..end]) {
                *dst = self.pt(src);
            }
            self.inner
                .colored_triangles(&buf[..len], &colors[offset..end])?;
            offset = end;
        }
        Ok(())
    }

    fn upload_pixels(
        &mut self,
        buffer: PixelBuffer<'_>,
    ) -> Result<Box<dyn TextureResource>, Error> {
        self.inner.upload_pixels(buffer)
    }

    fn image(&mut self, mut image: ImageDraw) -> Result<(), Error> {
        image.destination = self.rect(image.destination);
        self.inner.image(image)
    }
}

/// Scales `draw` by `(sx, sy)` about mockup point `(x, y)` with zero heap allocations.
fn scaled_xy(
    pen: &mut Pen<'_>,
    (x, y): (f32, f32),
    (sx, sy): (f32, f32),
    draw: impl FnOnce(&mut Pen<'_>) -> Result<(), Error>,
) -> Result<(), Error> {
    if (sx - sy).abs() < 1e-4 {
        return pen.zoom((x, y), sx, draw);
    }
    let base = (sx * sy).sqrt();
    let (rx, ry) = (sx / base, sy / base);
    pen.zoom((x, y), base, |pen| {
        let at = pen.pt(x, y);
        let mut stretch = StretchDraw {
            inner: pen.draw,
            cx: at.x,
            cy: at.y,
            rx,
            ry,
        };
        let mut sub = Pen {
            draw: &mut stretch,
            ox: pen.ox,
            oy: pen.oy,
            s: pen.s,
            calls: pen.calls,
        };
        let drawn = draw(&mut sub);
        pen.calls = sub.calls;
        drawn
    })
}
const CAPTION_Y: f32 = 226.0;

impl Painter {
    pub(super) fn caption(
        &self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        pal: &Palette,
        fx: f32,
        t: f32,
    ) -> Result<(), Error> {
        let text = rig.targets.caption.as_str();
        match rig.targets.caption_motion {
            None => Ok(()),
            Some(CaptionMotion::Notice(_)) => {
                let age = rig.cues.notice.age;
                pen.zoom((fx, 215.0), pop(age, 0.9, 1.03, 0.15), |pen| {
                    let a = lerp(0.6, 1.0, ease(age / 0.06));
                    let (c, y) = (Align::Center, CAPTION_Y);
                    self.font_text(
                        pen,
                        Face::Ko,
                        text,
                        CAPTION,
                        fx,
                        y,
                        c,
                        false,
                        false,
                        WHITE,
                        a,
                    )?;
                    Ok(())
                })
            }
            Some(CaptionMotion::DriveTime { age, left }) => {
                let out = ease((0.3 - left) / 0.3);
                let scale = pop(age, 0.88, 1.03, 0.35) * lerp(1.0, 0.92, out);
                let alpha = ease(age / 0.25) * (1.0 - out);
                let rise = 9.0 * (1.0 - ease(age / 0.35));
                pen.zoom((fx, 215.0), scale, |pen| {
                    pen.oy += rise * pen.s;
                    self.drive_time(pen, pal, text, fx, t, alpha)
                })
            }
        }
    }

    /// White words, mint numbers, a breathing glow and a sparkle at either end.
    fn drive_time(
        &self,
        pen: &mut Pen<'_>,
        pal: &Palette,
        text: &str,
        fx: f32,
        t: f32,
        alpha: f32,
    ) -> Result<(), Error> {
        let breath = 0.5 + 0.5 * sin(t * PI * 2.0 / 1.8);
        let left = fx - self.text_width(pen, Face::Ko, text, CAPTION) * 0.5;
        let mut right = left;
        for (dx, dy, glow) in [
            (-1.8, 0.0, true),
            (1.8, 0.0, true),
            (0.0, -1.8, true),
            (0.0, 1.8, true),
            (0.0, 0.0, false),
        ] {
            let a = alpha * if glow { 0.06 + 0.12 * breath } else { 1.0 };
            let mut x = left + dx;
            let mut rest = text;
            while let Some(ch) = rest.chars().next() {
                let number = ch.is_ascii_digit();
                let end = rest
                    .find(|c: char| c.is_ascii_digit() != number)
                    .unwrap_or(rest.len());
                let (run, tail) = rest.split_at(end);
                let c = if number {
                    mix(pal.mint, WHITE, 0.25 * breath)
                } else {
                    WHITE
                };
                let y = CAPTION_Y + dy;
                let align = Align::Left;
                x +=
                    self.font_text(pen, Face::Ko, run, CAPTION, x, y, align, false, false, c, a)?;
                rest = tail;
            }
            right = x;
        }
        for (x, y, size, phase) in [(left - 6.0, 205.0, 5.5, 0.0), (right + 7.0, 201.0, 4.5, PI)] {
            let k = sin(t * 3.4 + phase).max(0.0);
            twinkle(pen, x, y, size * k, pal.mint, alpha * k)?;
        }
        Ok(())
    }

    pub(super) fn egpu_pill(&self, pen: &mut Pen<'_>, rig: &Rig, t: f32) -> Result<(), Error> {
        let cue = &rig.cues.badge;
        let Some(badge) = cue.key else {
            return Ok(());
        };
        let (q, al) = cue.pose(CORNER_EXIT);
        let c = rig.colors.get(GPU_COLOR).copied().unwrap_or(WHITE);
        let (main, main_face, main_size) = if badge == Badge::Internal {
            ("내장", Face::Ko, 26.0)
        } else {
            ("eGPU", Face::Num, 22.0)
        };
        let label = match badge {
            Badge::Loading => "준비",
            Badge::Error => "오류",
            _ => "",
        };
        let w1 = self.text_width(pen, main_face, main, main_size);
        let w2 = if label.is_empty() {
            0.0
        } else {
            self.text_width(pen, Face::Ko, label, 26.0) + 10.0
        };
        let live = badge == Badge::Active;
        let energy = if live { swell(cue.idle(), 2.4) } else { 0.0 };
        pen.zoom((16.0, 14.0), q, |pen| {
            let pw = 44.0 + w1 + w2;
            pen.rrect(16.0, 14.0, pw, 38.0, 19.0, WHITE, al * 0.10)?;
            let edge = al * (0.55 + 0.3 * energy);
            pen.rrect_line(16.0, 14.0, pw, 38.0, 19.0, 2.0, c, edge)?;
            let (dx, dy) = (36.0, 33.0);
            if badge == Badge::Loading {
                pen.arc(dx, dy, 7.0, 4.0, t * 6.0, t * 6.0 + PI * 1.4, c, al)?;
            } else {
                let pul = match badge {
                    Badge::Error => 0.35 + 0.65 * (0.5 + 0.5 * cos(t * PI * 2.0 * 1.6)),
                    Badge::Active => 0.75 + 0.25 * energy,
                    _ => 1.0,
                };
                if live {
                    // energy leaving the core once per beat
                    let out = wrap(cue.idle(), 2.4) / 1.2;
                    if out < 1.0 {
                        let fade = al * 0.55 * (1.0 - out) * ease(out * 6.0);
                        pen.arc(
                            dx,
                            dy,
                            lerp(7.0, 15.0, ease(out)),
                            2.0,
                            0.0,
                            PI * 2.0,
                            c,
                            fade,
                        )?;
                    }
                }
                pen.circle(dx, dy, 7.0, c, al * pul)?;
            }
            let main_y = if main_face == Face::Ko { 35.0 } else { 34.0 };
            let align = Align::Left;
            self.font_text(
                pen, main_face, main, main_size, 50.0, main_y, align, true, false, WHITE, al,
            )?;
            let x = 60.0 + w1;
            self.font_text(
                pen,
                Face::Ko,
                label,
                26.0,
                x,
                35.0,
                Align::Left,
                true,
                false,
                c,
                al,
            )?;
            Ok(())
        })
    }

    pub(super) fn top_icon(
        &mut self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        pal: &Palette,
        fx: f32,
    ) -> Result<(), Error> {
        let cue = &rig.cues.icon;
        let Some(icon) = cue.key else {
            return Ok(());
        };
        let IconPose {
            sx,
            sy,
            opacity: al,
            dy,
        } = cue.icon();
        if al <= 0.004 || sx < 0.015 || sy < 0.015 {
            return Ok(());
        }
        let side = |left: bool| if left { -1.0 } else { 1.0 };
        let cy = 30.0;
        let oy = pen.oy;
        pen.oy += dy * pen.s;
        let drawn = scaled_xy(pen, (fx, cy), (sx, sy), |pen| {
            match icon {
                Icon::Up => self.speed_arrow(pen, fx, 1.0, pal.ok, al),
                Icon::Down => self.speed_arrow(pen, fx, -1.0, pal.down, al),
                Icon::Camera => camera(pen, fx, pal, al),
                Icon::Bump => bump(pen, fx, pal, al),
                Icon::School => school(pen, fx, pal, al),
                Icon::Curve { left } => {
                    let m = side(left);
                    let s = 15.0;
                    let pts: [ArrowPoint; 9] = std::array::from_fn(|i| {
                        let u = i as f32 / 8.0;
                        let v = 1.0 - u;
                        // quadratic from (-0.6, 1) via (-0.6, -0.2) to (0.5, -0.5)
                        let bx = v * v * -0.6 + 2.0 * u * v * -0.6 + u * u * 0.5;
                        let by = v * v + 2.0 * u * v * -0.2 + u * u * -0.5;
                        (fx + m * bx * s, cy + by * s)
                    });
                    let head = [
                        (fx + m * 0.15 * s, cy - 0.95 * s),
                        (fx + m * 0.6 * s, cy - 0.5 * s),
                        (fx + m * 0.15 * s, cy - 0.05 * s),
                    ];
                    arrow_glow(
                        pen,
                        &mut self.mesh,
                        &[(&pts, al), (&head, al)],
                        8.0,
                        pal.warn,
                    )?;
                    bent_arrow(pen, fx, cy - 0.5 * s, m, 1.0, true, pal.warn, al)
                }
                Icon::Turn { left } => {
                    let (m, c) = (side(left), pal.warn);
                    pen.rrect_line(fx - 19.0, cy - 19.0, 38.0, 38.0, 10.0, 3.5, c, al)?;
                    let q = |u: f32, w: f32| (fx + m * u, cy + w);
                    let shaft = [
                        q(-6.0, 12.0),
                        q(-6.0, 0.0),
                        q(-4.0, -4.5),
                        q(0.0, -6.0),
                        q(7.0, -6.0),
                    ];
                    let head = [q(3.0, -12.0), q(9.0, -6.0), q(3.0, 0.0)];
                    arrow_glow(pen, &mut self.mesh, &[(&shaft, al), (&head, al)], 6.0, c)?;
                    bent_arrow(pen, fx, cy - 6.0, m, 1.0, false, c, al)?;
                    if rig.targets.atc_dist > 0 {
                        let mut buf = [0u8; 8];
                        let text = format_dist(rig.targets.atc_dist, &mut buf);
                        // distance on the turn side, 900 20px NUMF, middle baseline
                        let align = if left { Align::Right } else { Align::Left };
                        let x = fx + m * 28.0;
                        let y = cy + 1.0;
                        self.font_text(
                            pen,
                            Face::Num,
                            text,
                            20.0,
                            x,
                            y,
                            align,
                            true,
                            false,
                            c,
                            al,
                        )?;
                    }
                    Ok(())
                }
            }
        });
        pen.oy = oy;
        drawn
    }

    /// One chevron pointing along `f` (1 up, -1 down).
    fn speed_arrow(
        &mut self,
        pen: &mut Pen<'_>,
        fx: f32,
        f: f32,
        c: Rgb,
        al: f32,
    ) -> Result<(), Error> {
        let main = [
            (fx - 14.0, 30.0 + f * 7.7),
            (fx, 30.0 - f * 6.3),
            (fx + 14.0, 30.0 + f * 7.7),
        ];
        arrow_glow(pen, &mut self.mesh, &[(&main, al)], 8.0, c)?;
        chevron_strip(pen, main, 8.0, c, al)
    }
}

fn camera(pen: &mut Pen<'_>, fx: f32, pal: &Palette, al: f32) -> Result<(), Error> {
    // The raised shutter and the body form one silhouette.
    pen.spans::<21>(
        |i| {
            let (dy, half) = match i {
                0..=4 => {
                    let t = i as f32 * PI / 8.;
                    (-11. - 3. * cos(t), 3. + 3. * sin(t))
                }
                5 => (-9.5, 6.),
                6 => (-9., 6.5),
                7..=13 => {
                    let t = (i - 7) as f32 * PI / 12.;
                    (-2. - 7. * cos(t), 10. + 7. * sin(t))
                }
                _ => {
                    let t = (20 - i) as f32 * PI / 12.;
                    (6. + 7. * cos(t), 10. + 7. * sin(t))
                }
            };
            (30. + dy, fx - half, fx + half)
        },
        pal.warn,
        al,
    )?;
    // Cut the lens with a ring; its centre already has the body colour.
    // Fully black even while the body fades, or the body would show through.
    pen.arc(fx, 32., 4.75, 3.5, 0., 2. * PI, BLACK, 1.0)
}

fn bump(pen: &mut Pen<'_>, fx: f32, pal: &Palette, al: f32) -> Result<(), Error> {
    // End the arch on the top edge of the base, with a soft shoulder.
    let y = 41.;
    let mut strip = [Point::default(); 42];
    for (i, pair) in strip.chunks_exact_mut(2).enumerate() {
        let th = i as f32 * PI / 20.;
        let (u, v) = (cos(th), sin(th));
        let flare = if i == 0 || i == 20 { 1.5 } else { 0. };
        pair[0] = pen.pt(fx - u * (18. + flare), y - (2. + 16. * v));
        pair[1] = pen.pt(fx - u * (10. - flare), y - (2. + 8. * v));
    }
    pen.strip(&strip, pal.warn, al)?;
    pen.line((fx - 26., y), (fx + 26., y), 4., pal.warn, al)
}

fn school(pen: &mut Pen<'_>, fx: f32, pal: &Palette, al: f32) -> Result<(), Error> {
    let size = 22.0 * pen.s;
    let w = pen.draw.measure(Font::Pretendard, "어린이", size, 0.0).x / pen.s + 22.0;
    pen.rrect(fx - w / 2.0, 14.0, w, 32.0, 16.0, pal.warn, al)?;
    pen.text("어린이", Font::Pretendard, 22.0, fx, 31.0, BLACK, 1.0)
}

const SIGN: (f32, f32) = (492.0, 46.0);

pub(super) fn limit_sign(pen: &mut Pen<'_>, rig: &Rig) -> Result<(), Error> {
    const RED: Rgb = [224.0, 36.0, 27.0];
    let cue: &Cue<i32> = &rig.cues.sign;
    let Some(limit) = cue.key else {
        return Ok(());
    };
    let SignPose {
        scale,
        opacity,
        turn,
    } = cue.sign();
    if scale < 0.02 {
        return Ok(());
    }
    // The panel behind is black, so darker colours fade the sign as one piece. Transparent layers
    // would show each other.
    let faded = |c: Rgb| mix(BLACK, c, opacity);
    let draw = |pen: &mut Pen<'_>| {
        let ((x, y), r) = (SIGN, 32.0);
        pen.circle(x, y, r, faded(WHITE), 1.0)?;
        pen.arc(x, y, r * 0.86, r * 0.24, 0.0, PI * 2.0, faded(RED), 1.0)?;
        // The new speed rolls in over the old one, upwards when the limit rises.
        let roll = ease(cue.idle() / 0.28);
        match cue.previous {
            Some(old) if roll < 1.0 => {
                let way = if limit > old { 13.0 } else { -13.0 };
                sign_number(pen, old, -way * roll, 1.0 - ease(roll * 1.6))?;
                sign_number(pen, limit, way * (1.0 - roll), ease(roll * 1.6 - 0.4))
            }
            _ => sign_number(pen, limit, 0.0, 1.0),
        }
    };
    pen.turned(SIGN, turn, |pen| pen.zoom(SIGN, scale, draw))
}

fn sign_number(pen: &mut Pen<'_>, value: i32, dy: f32, a: f32) -> Result<(), Error> {
    let r = 32.0;
    let mut buf = [0u8; 4];
    let text = format_num(value, &mut buf);
    // The ring starts at 0.74r. Fit the entire digit box inside 0.69r,
    // leaving at least 0.05r between the ink and the red arc.
    let font = Font::PretendardRaw;
    // Pretendard SemiBold digits occupy 123 of 200 atlas pixels in height.
    let nominal = r * 1.1;
    let w = pen.draw.measure(font, text, nominal * pen.s, 0.0).x / pen.s;
    let x = w * 0.5;
    let y = nominal * 0.32;
    let radius = (x * x + y * y).sqrt();
    let size = nominal * (0.69 * r / radius.max(0.01)).min(1.0);
    pen.text(text, font, size, SIGN.0, SIGN.1 + dy, BLACK, a)
}

/// Time-of-day picture of the startup greeting in the limit sign's corner; a sign always wins. It runs
/// on the greeting's own clock, so anything that cuts the greeting short takes it away at once.
pub(in super::super) fn greeting(pen: &mut Pen<'_>, rig: &Rig, t: f32) -> Result<(), Error> {
    let Some((kind, age, left)) = rig.targets.greeting else {
        return Ok(());
    };
    if rig.cues.sign.key.is_some() {
        return Ok(());
    }
    let al = ease(age / 0.3) * ease(left / 0.4);
    let scale = pop(age, 0.7, 1.06, 0.4) * lerp(0.9, 1.0, ease(left / 0.4));
    pen.zoom(SIGN, scale, |pen| greeting_picture(pen, kind, age, t, al))
}

/// The shapes of one picture never overlap, so it stays one picture while it is half transparent.
fn greeting_picture(
    pen: &mut Pen<'_>,
    kind: GreetingKind,
    age: f32,
    t: f32,
    al: f32,
) -> Result<(), Error> {
    let (x, y) = SIGN;
    match kind {
        GreetingKind::Morning => coffee(pen, age, al),
        GreetingKind::Noon => {
            const SUN: Rgb = [240.0, 170.0, 44.0];
            let y = y + 2.0 * sin(age * 1.9);
            for i in 0..8 {
                let an = age * 0.55 + i as f32 * PI / 4.0;
                let shine = 0.5 + 0.5 * sin(age * 4.0 + i as f32 * PI / 2.0);
                let (c, s) = (cos(an), sin(an));
                let (r0, r1) = (19.0, 23.5 + 2.0 * shine);
                let (a, b) = ((x + c * r0, y + s * r0), (x + c * r1, y + s * r1));
                pen.line(a, b, 4.0, SUN, al * (0.6 + 0.4 * shine))?;
            }
            // one flat disc: `Pen::circle` stacks a feather under its fill
            pen.rrect(x - 13.4, y - 13.4, 26.8, 26.8, 13.4, SUN, al)
        }
        GreetingKind::Evening => {
            const GOLD: Rgb = [226.0, 166.0, 82.0];
            let rise = 8.0 * (1.0 - ease(age / 0.9));
            moon(
                pen,
                (x - 3.0, y + 2.0 + rise),
                0.05 * sin(age * 1.7),
                GOLD,
                al,
            )?;
            star(
                pen,
                (x + 13.0, y - 11.0),
                8.5,
                t * 3.0,
                GOLD,
                al * ease((age - 0.35) / 0.4),
            )
        }
        GreetingKind::Night => {
            const SILVER: Rgb = [158.0, 184.0, 226.0];
            let sway = sin(age * 1.7);
            moon(pen, (x - 3.0 + sway, y + 2.0), 0.09 * sway, SILVER, al)?;
            for (dx, dy, size, phase) in [
                (13.0, -13.0, 7.5, 0.0),
                (21.0, 3.0, 5.0, 2.1),
                (8.0, -1.0, 4.0, 4.2),
            ] {
                let at = (x + dx - 0.6 * sway, y + dy);
                star(pen, at, size, t * 3.4 + phase, SILVER, al)?;
            }
            Ok(())
        }
    }
}

fn star(
    pen: &mut Pen<'_>,
    at: ArrowPoint,
    size: f32,
    phase: f32,
    c: Rgb,
    a: f32,
) -> Result<(), Error> {
    let k = 0.5 + 0.5 * sin(phase);
    twinkle(
        pen,
        at.0,
        at.1,
        size * lerp(0.75, 1.0, k),
        mix(c, WHITE, 0.4),
        a * lerp(0.5, 1.0, k),
    )
}

/// Crescent open to the upper right, with rounded horns.
fn moon(pen: &mut Pen<'_>, (x, y): ArrowPoint, tilt: f32, c: Rgb, a: f32) -> Result<(), Error> {
    const R: f32 = 18.0;
    /// Radius of the bite and its distance from the moon's centre.
    const BITE: (f32, f32) = (15.0, 9.0);
    const N: usize = 24;
    let (r, d) = BITE;
    let open = -0.6 + tilt;
    let outer = atan_horn((R * R + d * d - r * r) / (2.0 * R * d));
    let inner = atan_horn((R * R - d * d - r * r) / (2.0 * d * r));
    // Both edges run from one horn round the back to the other; stop where a round end still fits.
    let edge = |u: f32| {
        let (ao, ai) = (
            lerp(outer, 2.0 * PI - outer, u),
            lerp(inner, 2.0 * PI - inner, u),
        );
        let o = (x + R * cos(open + ao), y + R * sin(open + ao));
        let i = (
            x + d * cos(open) + r * cos(open + ai),
            y + d * sin(open) + r * sin(open + ai),
        );
        (o, i)
    };
    const INSET: f32 = 0.09;
    const CAP: usize = 6;
    let mut strip = [Point::default(); 2 * (N + 1 + 2 * CAP)];
    for (i, pair) in strip.chunks_exact_mut(2).enumerate() {
        let j = i.saturating_sub(CAP).min(N);
        let (o, n) = edge(lerp(INSET, 1.0 - INSET, j as f32 / N as f32));
        // Past either end the same strip goes on as a half disc.
        let turn = (i as f32 - (j + CAP) as f32) * (0.5 * PI / CAP as f32);
        let (mid, half) = (
            ((o.0 + n.0) * 0.5, (o.1 + n.1) * 0.5),
            ((o.0 - n.0) * 0.5, (o.1 - n.1) * 0.5),
        );
        let (across, along) = (cos(turn).max(0.0), sin(turn));
        let tip = (mid.0 - half.1 * along, mid.1 + half.0 * along);
        pair[0] = pen.pt(tip.0 + half.0 * across, tip.1 + half.1 * across);
        pair[1] = pen.pt(tip.0 - half.0 * across, tip.1 - half.1 * across);
    }
    pen.strip(&strip, c, a)
}

/// Angle whose cosine is `c`, through the one inverse function the face already links.
fn atan_horn(c: f32) -> f32 {
    atan2((1.0 - c * c).max(0.0).sqrt(), c)
}

/// The mug around its coffee, and the handle from the outline of the mug out and back.
fn mug(
    pen: &mut Pen<'_>,
    (x, top): ArrowPoint,
    [mug, brew]: [Rgb; 2],
    a: f32,
) -> Result<(), Error> {
    const HALF: f32 = 16.0;
    const HEIGHT: f32 = 24.0;
    const CORNER: f32 = 5.0;
    /// Half width, middle and half height of the coffee's surface.
    const SURFACE: (f32, f32, f32) = (12.0, 5.5, 2.5);
    /// Distances from the side, denser where an outline turns. Mirrored for the other side.
    const COLUMNS: [f32; 13] = [
        0.0, 0.125, 0.495, 1.09, 1.88, 2.83, 3.89, 4.0, 4.19, 4.73, 5.0, 5.54, 6.5,
    ];
    let inset = |from_end: f32| {
        let d = (CORNER - from_end).max(0.0);
        CORNER - (CORNER * CORNER - d * d).max(0.0).sqrt()
    };
    let mut bands = [[Point::default(); 4 * COLUMNS.len()]; 3];
    for i in 0..2 * COLUMNS.len() {
        let (side, at) = if i < COLUMNS.len() {
            (-1.0, COLUMNS[i])
        } else {
            (1.0, COLUMNS[2 * COLUMNS.len() - 1 - i])
        };
        let cx = x + side * (HALF - at);
        let (wide, mid, r) = SURFACE;
        let d = (r - (at - (HALF - wide))).clamp(0.0, r);
        let open = (r * r - d * d).max(0.0).sqrt();
        let rows = [inset(at), mid - open, mid + open, HEIGHT - inset(at)];
        for (band, row) in bands.iter_mut().zip(rows.windows(2)) {
            band[2 * i] = pen.pt(cx, top + row[0]);
            band[2 * i + 1] = pen.pt(cx, top + row[1]);
        }
    }
    for (band, c) in bands.iter().zip([mug, brew, mug]) {
        pen.strip(band, c, a)?;
    }
    const N: usize = 14;
    /// Inner and outer radius. Both ends sit on the straight side, between the corners.
    const RING: (f32, f32) = (3.2, 7.0);
    let mut handle = [Point::default(); 2 * (N + 1)];
    for (i, pair) in handle.chunks_exact_mut(2).enumerate() {
        let th = PI * (i as f32 / N as f32 - 0.5);
        for (point, r) in pair.iter_mut().zip([RING.1, RING.0]) {
            *point = pen.pt(
                x + HALF + r * cos(th).max(0.0),
                top + 0.5 * HEIGHT + r * sin(th),
            );
        }
    }
    pen.strip(&handle, mug, a)
}

/// A warm mug with two strands of steam swaying upwards.
fn coffee(pen: &mut Pen<'_>, age: f32, a: f32) -> Result<(), Error> {
    const MUG: Rgb = [214.0, 186.0, 152.0];
    const BREW: Rgb = [104.0, 60.0, 34.0];
    const STEAM: Rgb = [255.0, 246.0, 236.0];
    let (x, y) = SIGN;
    let (x, top) = (x - 3.0, y + 1.0);
    mug(pen, (x, top), [MUG, BREW], a)?;
    const N: usize = 14;
    const VERTICES: usize = 2 * N * 6;
    let mut points = [Point::default(); VERTICES];
    let mut colors = [0; VERTICES];
    let mut next = 0;
    for (dx, phase) in [(-6.0, 0.0), (6.0, 1.9)] {
        // The sway travels up the strand, and both ends fade into the air.
        let row = |i: usize| {
            let v = i as f32 / N as f32;
            let sway = 3.4 * (0.35 + 0.65 * v) * sin(v * 5.2 - age * 3.6 + phase);
            let (cx, cy) = (x + dx + sway, top - 4.0 - 23.0 * v);
            let half = 2.2 * (0.7 + 0.3 * arch(v));
            let col = pen.rgba(
                STEAM,
                a * 0.85 * arch(v) * (0.8 + 0.2 * sin(age * 2.2 + phase)),
            );
            [(pen.pt(cx - half, cy), col), (pen.pt(cx + half, cy), col)]
        };
        let mut low = row(0);
        for i in 1..=N {
            let high = row(i);
            for (point, col) in [high[0], low[0], high[1], high[1], low[0], low[1]] {
                points[next] = point;
                colors[next] = col;
                next += 1;
            }
            low = high;
        }
    }
    debug_assert_eq!(next, VERTICES);
    pen.mesh(&points, &colors)
}

/// Dot, inner arc and outer arc light up in turn: as they appear, and as a faint ripple afterwards.
/// Offline the same shape is a soft red, slowly searching outwards.
pub(super) fn wifi(pen: &mut Pen<'_>, rig: &Rig, pal: &Palette) -> Result<(), Error> {
    let cue = &rig.cues.wifi;
    let Some(linked) = cue.key else {
        return Ok(());
    };
    let (scale, fade) = cue.pose(CORNER_EXIT);
    let scale = if cue.leaving { scale } else { 1.0 };
    let weak = rig.targets.wifi == Wifi::Weak;
    let base = if linked { pal.mint } else { pal.bad };
    // A link comes up out of the faint shape that was searching for it.
    let faint = if cue.previous.is_some() { 0.26 } else { 0.0 };
    let level: [(f32, f32); 3] = std::array::from_fn(|i| {
        let i = i as f32;
        let seen = if cue.leaving {
            fade
        } else {
            ease((cue.age - 0.13 * i) / 0.18)
        };
        if !linked {
            let wave = arch((wrap(cue.idle(), 2.8) - 0.4 * i) / 1.2);
            return (seen * (0.26 + 0.26 * wave), 0.0);
        }
        let wave = arch((wrap(cue.idle(), 3.5) - 0.18 * i) / 0.6);
        if weak && i == 2.0 {
            return (seen * (0.2 + 0.2 * swell(cue.idle(), 2.8)), 0.0);
        }
        (lerp(faint, 0.84 + 0.16 * wave, seen), 0.45 * wave)
    });
    let (x, y) = (W - 27.0, H - 13.0);
    pen.zoom((x, y), scale, |pen| {
        // chubby round-capped arcs with a white-mint top light (#E6FFF5 → mint) and a soft glow
        // Match the original dot's soft edge. Collapse its three
        // source-over fills into disjoint bands, including during fades.
        let dot = |pen: &mut Pen<'_>, r: f32, c, a: f32| {
            let center = pen.pt(x, y - 0.5);
            let outer = 0.22 * a;
            let edge = outer + (1.0 - outer) * 0.45 * a;
            for (lo, hi, opacity) in [(0.4, 0.9, outer), (0.0, 0.4, edge)] {
                pen.calls += 1;
                pen.draw.ring(Ring {
                    center,
                    inner: (r + lo) * pen.s,
                    outer: (r + hi) * pen.s,
                    start: 0.0,
                    end: 360.0,
                    segments: 24,
                    color: pen.rgba(c, opacity),
                })?;
            }
            pen.calls += 1;
            pen.draw
                .circle(center, r * pen.s, pen.rgba(c, edge + (1.0 - edge) * a))
        };
        let top = [230.0, 255.0, 245.0];
        let glow = if linked { 1.0 } else { 0.4 };
        for (thick, alpha) in [(11.0, 0.08), (7.5, 0.16)] {
            let alpha = alpha * glow;
            for (r, (a, _)) in [(8.0, level[1]), (15.0, level[2])] {
                // Only the lit strokes have round caps. The original
                // halo stops at the radial edges of the two arcs.
                pen.calls += 1;
                pen.draw.ring(Ring {
                    center: pen.pt(x, y),
                    inner: (r - thick * 0.5) * pen.s,
                    outer: (r + thick * 0.5) * pen.s,
                    start: -0.76 * 180.0,
                    end: -0.24 * 180.0,
                    segments: 24,
                    color: pen.rgba(base, a * alpha),
                })?;
            }
            dot(pen, 3.3 + (thick - 4.6) / 2.0, base, level[0].0 * alpha)?;
        }
        let tint = |lift: f32, flash: f32| {
            if linked {
                mix(mix(base, top, lift), WHITE, flash)
            } else {
                base
            }
        };
        for (r, lift, (a, flash)) in [(8.0, 0.45, level[1]), (15.0, 0.8, level[2])] {
            pen.arc(x, y, r, 4.6, -PI * 0.76, -PI * 0.24, tint(lift, flash), a)?;
        }
        let (a, flash) = level[0];
        dot(pen, 3.3, tint(0.15, flash), a)
    })
}

#[cfg(test)]
mod tests {
    use super::{super::super::tests::raster::Raster, *};

    /// Over black, twice the opacity must give every pixel twice the light. Where one shape lies on
    /// another, the lower one shows through and breaks that. `GREETING_FADE_DIR` keeps the frames.
    #[test]
    fn greeting_pictures_fade_as_one_shape() {
        let picture = |kind, age: f32, al: f32| {
            const S: f32 = 6.0;
            let mut raster = Raster::new(80 * 6, 80 * 6);
            let mut pen = Pen {
                draw: &mut raster,
                ox: 40.137 * S - SIGN.0 * S,
                oy: 40.071 * S - SIGN.1 * S,
                s: S,
                calls: 0,
            };
            greeting_picture(&mut pen, kind, age, age, al).expect("paint");
            raster
        };
        for kind in [
            GreetingKind::Morning,
            GreetingKind::Noon,
            GreetingKind::Evening,
            GreetingKind::Night,
        ] {
            for age in [0.2, 0.9, 1.6, 2.3] {
                let (half, faint) = (picture(kind, age, 0.4), picture(kind, age, 0.2));
                if let Some(dir) = std::env::var_os("GREETING_FADE_DIR") {
                    for (name, raster) in [("40", &half), ("20", &faint)] {
                        let file = format!("{kind:?}-{age}-{name}.png");
                        std::fs::write(std::path::Path::new(&dir).join(file), raster.png())
                            .expect("png");
                    }
                }
                let lit = half.px.iter().filter(|px| px[0] > 1.0).count();
                assert!(lit > 8_000, "{kind:?} {lit}");
                let uneven = half
                    .px
                    .iter()
                    .zip(&faint.px)
                    .filter(|(half, faint)| (0..3).any(|i| (half[i] - 2.0 * faint[i]).abs() > 4.0))
                    .count();
                println!("{kind:?} {age}: {uneven} of {lit} pixels");
                assert!(uneven * 1000 <= lit, "{kind:?} at {age}: {uneven} of {lit}");
            }
        }
    }
}
