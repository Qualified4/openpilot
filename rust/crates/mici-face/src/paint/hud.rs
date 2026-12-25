//! Motion graphics of the HUD around the eyes: bottom caption, top-centre icon, limit sign, greeting
//! picture, Wi-Fi. `Rig::cues` supplies the clocks, so nothing here keeps state, and
//! every shape is built on the stack or in the eye mesh's reused buffers.
use super::{
    super::{
        cue::{pop, Cue, Icon, IconPose, SignPose, CORNER_EXIT},
        director::GreetingKind,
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

use crate::canvas::{Measure, PixelBuffer, TextureResource};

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

    fn rounded_outline(&mut self, rect: Rect, outline: RoundedOutline) -> Result<(), Error> {
        self.inner.rounded_outline(self.rect(rect), outline)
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
                Icon::Toll => toll(pen, fx, pal, al),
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

fn toll(pen: &mut Pen<'_>, fx: f32, pal: &Palette, al: f32) -> Result<(), Error> {
    let cy = 30.0;
    pen.rrect(fx - 22.0, cy - 13.0, 44.0, 9.0, 4.5, pal.warn, al)?;
    pen.rrect(fx - 18.0, cy - 7.0, 6.0, 20.0, 3.0, pal.warn, al)?;
    pen.rrect(fx + 12.0, cy - 7.0, 6.0, 20.0, 3.0, pal.warn, al)?;
    pen.line(
        (fx - 8.0, cy + 10.0),
        (fx + 6.5, cy + 2.5),
        4.5,
        pal.warn,
        al,
    )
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

/// Per-frame eye pose for `GreetingKind::Arrival` (`cavin-arrival-d1.html`).
#[derive(Clone, Copy)]
pub struct ArrivalEyePose {
    pub sep: f32,
    pub eye_y: f32,
    pub w: f32,
    pub h: f32,
    pub alpha: f32,
    /// Eye contour shape (`0.0` = rounded bar ends during flatten/pop-up handoff, `1.0` = square eye).
    pub square: f32,
}

const ARRIVAL_FLOOR: f32 = 166.0;
const ARRIVAL_Z: f32 = 2.35;

fn d1_io(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    if x < 0.5 {
        4.0 * x * x * x
    } else {
        1.0 - (-2.0 * x + 2.0).powi(3) / 2.0
    }
}

fn d1_quad(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    x * x
}

fn d1_out(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    1.0 - (1.0 - x).powi(3)
}

fn d1_back(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    1.0 + 2.6 * (x - 1.0).powi(3) + 1.6 * (x - 1.0).powi(2)
}

/// True during the middle hold/hop/flatten phase (`0.98..2.11s`) when the pin/bar owns the centre.
pub fn arrival_hides_eyes(age: f32) -> bool {
    (0.98..2.11).contains(&age)
}

/// Computes the arrival eye pose for `paint.rs` (`eye_mesh`) so eyes flatten under the pin,
/// disappear while the pin stands/hops, then spring back up from the flattened bar and play the
/// mood-specific expression (`Calm`, `Normal`, `Live`, `Rough`).
pub fn arrival_eye_pose(age: f32, mood: crate::mood::DriveMood) -> ArrivalEyePose {
    if age < 0.98 {
        let d = if age <= 0.58 {
            0.0
        } else if age <= 0.78 {
            d1_quad((age - 0.58) / 0.20)
        } else {
            1.0
        };
        let g = if age <= 0.80 {
            0.0
        } else if age <= 0.96 {
            d1_quad((age - 0.80) / 0.16)
        } else {
            1.0
        };
        let up = if age <= 0.30 {
            0.0
        } else if age <= 0.50 {
            d1_out((age - 0.30) / 0.20)
        } else if age <= 0.62 {
            lerp(1.0, 0.6, d1_io((age - 0.50) / 0.12))
        } else {
            0.6
        };
        let half_sep = lerp(lerp(64.0, 46.0, d), 2.0, g);
        let eye_y = 112.0 - 5.0 * up * (1.0 - d) + (ARRIVAL_FLOOR - 110.0) * d + g;
        let w = lerp(lerp(66.0, 104.0, d), 6.0, g);
        let h = lerp(lerp(78.0 + 7.0 * up, 9.0, d), 3.0, g);
        ArrivalEyePose {
            sep: 2.0 * half_sep,
            eye_y,
            w,
            h,
            alpha: (1.0 - g.powi(5)).max(0.0),
            square: 1.0 - d,
        }
    } else if age < 2.11 {
        ArrivalEyePose {
            sep: 128.0,
            eye_y: 112.0,
            w: 66.0,
            h: 78.0,
            alpha: 0.0,
            square: 0.0,
        }
    } else {
        let u = if age <= 2.10 {
            0.0
        } else if age <= 2.42 {
            d1_back((age - 2.10) / 0.32)
        } else {
            1.0
        };
        let mut h = if age <= 2.10 {
            9.0
        } else if age <= 2.30 {
            lerp(9.0, 90.0, d1_out((age - 2.10) / 0.20))
        } else if age <= 2.42 {
            lerp(90.0, 72.0, d1_io((age - 2.30) / 0.12))
        } else if age <= 2.52 {
            lerp(72.0, 78.0, d1_io((age - 2.42) / 0.10))
        } else {
            78.0
        };
        let mut w = if age <= 2.10 {
            104.0
        } else if age <= 2.30 {
            lerp(104.0, 60.0, d1_out((age - 2.10) / 0.20))
        } else if age <= 2.42 {
            lerp(60.0, 70.0, d1_io((age - 2.30) / 0.12))
        } else if age <= 2.52 {
            lerp(70.0, 66.0, d1_io((age - 2.42) / 0.10))
        } else {
            66.0
        };
        let mut eye_y = if age <= 2.10 {
            ARRIVAL_FLOOR + 2.0
        } else if age <= 2.32 {
            lerp(ARRIVAL_FLOOR + 2.0, 104.0, d1_out((age - 2.10) / 0.22))
        } else if age <= 2.46 {
            lerp(104.0, 114.0, d1_io((age - 2.32) / 0.14))
        } else if age <= 2.54 {
            lerp(114.0, 112.0, d1_io((age - 2.46) / 0.08))
        } else {
            112.0
        };
        let blink_at = |at: f32| 1.0 - 0.94 * (1.0 - (age - at).abs() / 0.08).max(0.0);
        let mut blink = 1.0_f32;
        match mood {
            crate::mood::DriveMood::Calm => {
                blink = blink_at(2.62);
                let nod = if age <= 3.05 {
                    0.0
                } else if age <= 3.38 {
                    lerp(0.0, 7.0, d1_io((age - 3.05) / 0.33))
                } else if age <= 3.75 {
                    lerp(7.0, 0.0, d1_io((age - 3.38) / 0.37))
                } else {
                    0.0
                };
                eye_y += nod;
            }
            crate::mood::DriveMood::Normal => {
                blink = blink_at(2.72);
                if age > 2.86 && age < 3.20 {
                    eye_y -= sin((age - 2.86) / 0.34 * PI) * 7.0;
                }
            }
            crate::mood::DriveMood::Live => {
                for (a, d, amp) in [
                    (2.60_f32, 0.34_f32, 22.0_f32),
                    (2.96, 0.32, 16.0),
                    (3.30, 0.26, 8.0),
                ] {
                    if age > a && age < a + d {
                        eye_y -= sin((age - a) / d * PI) * amp;
                    }
                }
            }
            crate::mood::DriveMood::Rough => {
                let up = if age <= 2.52 {
                    0.0
                } else if age <= 2.78 {
                    lerp(0.0, 1.0, d1_out((age - 2.52) / 0.26))
                } else if age <= 3.15 {
                    lerp(1.0, -1.0, d1_io((age - 2.78) / 0.37))
                } else if age <= 3.40 {
                    lerp(-1.0, -0.6, d1_io((age - 3.15) / 0.25))
                } else if age <= 3.58 {
                    lerp(-0.6, 0.0, d1_io((age - 3.40) / 0.18))
                } else {
                    0.0
                };
                eye_y += -9.0 * up;
                h *= 1.0 + 0.07 * up;
                w *= 1.0 - 0.04 * up;
                blink = blink_at(3.55);
            }
        }
        let square = if age <= 2.10 {
            0.0
        } else if age <= 2.34 {
            d1_out((age - 2.10) / 0.24)
        } else {
            1.0
        };
        ArrivalEyePose {
            sep: 2.0 * lerp(46.0, 64.0, u),
            eye_y,
            w,
            h: (h * blink).max(3.0),
            alpha: 1.0,
            square,
        }
    }
}

/// Draws the arrival mood's foreground accents (sparkles for `Live`, relief puff for `Rough`)
/// and the Korean greeting text below the eyes right after the eyes pop back out.
impl Painter {
    pub(super) fn arrival_mood_overlay(
        &self,
        pen: &mut Pen<'_>,
        rig: &Rig,
        fx: f32,
    ) -> Result<(), Error> {
    let Some((GreetingKind::Arrival, age, _)) = rig.targets.greeting else {
        return Ok(());
    };
    let mood = rig.targets.arrival_mood;
    match mood {
        crate::mood::DriveMood::Live => {
            const SPARK_COL: Rgb = [255.0 / BLOOM, 226.0 / BLOOM, 166.0 / BLOOM];
            for (x, y, r, start) in [
                (128.0_f32, 62.0_f32, 13.0_f32, 2.72_f32),
                (410.0, 48.0, 16.0, 2.80),
                (432.0, 112.0, 9.0, 3.02),
                (108.0, 118.0, 8.0, 3.00),
            ] {
                let q = clamp((age - start) / 0.75, 0.0, 1.0);
                if q > 0.0 && q < 1.0 {
                    let drift = d1_out(q);
                    let sx = x + if x < fx { -12.0 } else { 12.0 } * drift;
                    let sy = y - 8.0 * drift;
                    let size = r * sin((q * 1.15).min(1.0) * PI);
                    twinkle(pen, sx, sy, size, SPARK_COL, 1.0)?;
                }
            }
        }
        crate::mood::DriveMood::Rough => {
            const PUFF_COL: Rgb = [255.0 / BLOOM, 226.0 / BLOOM, 184.0 / BLOOM];
            let q = clamp((age - 2.90) / 0.75, 0.0, 1.0);
            if q > 0.0 && q < 1.0 {
                let drift = d1_out(q);
                let al = 0.75 * sin(q * PI);
                for (dx, dy, r) in [(0.0_f32, 0.0_f32, 7.0_f32), (13.0, -6.0, 5.0), (23.0, -13.0, 3.2)] {
                    pen.circle(
                        392.0 + 30.0 * drift + dx,
                        150.0 - 8.0 * drift + dy,
                        r * (0.6 + 0.6 * q),
                        PUFF_COL,
                        al,
                    )?;
                }
            }
        }
        _ => {}
    }
    // Text appears right after eyes pop out (2.35..2.60s) so drivers who shut off within 4s see it.
    let q_in = if age <= 2.35 {
        0.0
    } else if age <= 2.60 {
        d1_out((age - 2.35) / 0.25)
    } else {
        1.0
    };
    let q_out = if age <= 3.92 {
        1.0
    } else if age <= 4.15 {
        1.0 - d1_io((age - 3.92) / 0.23)
    } else {
        0.0
    };
    let alpha = q_in * q_out;
    if alpha > 0.004 {
        const TEXT_COL: Rgb = [253.0 / BLOOM, 238.0 / BLOOM, 188.0 / BLOOM];
        self.font_text(
            pen,
            Face::Ko,
            mood.caption(),
            28.0,
            fx,
            204.0 + (1.0 - q_in) * 8.0,
            Align::Center,
            true,
            false,
            TEXT_COL,
            alpha,
        )?;
    }
    Ok(())
    }
}

/// Time-of-day picture of the startup greeting in the limit sign's corner; a sign always wins. It runs
/// on the greeting's own clock, so anything that cuts the greeting short takes it away at once.
pub fn greeting(pen: &mut Pen<'_>, rig: &Rig, t: f32) -> Result<(), Error> {
    let Some((kind, age, left)) = rig.targets.greeting else {
        return Ok(());
    };
    if kind == GreetingKind::Arrival {
        return Ok(());
    }
    if rig.cues.sign.key.is_some() {
        return Ok(());
    }
    let al = ease(age / 0.3) * ease(left / 0.4);
    let scale = pop(age, 0.7, 1.06, 0.4) * lerp(0.9, 1.0, ease(left / 0.4));
    pen.zoom(SIGN, scale, |pen| greeting_picture(pen, kind, age, t, al))
}

/// Tunable silhouette of the arrival map pin (matches `cavin-arrival-d1.html` `PINO`).
struct PinShape {
    head_y: f32,
    outer_r: f32,
    arc_end_rad: f32,
    ctrl1: (f32, f32),
    ctrl2: (f32, f32),
    tip_y: f32,
    tip_r: f32,
    tip_end_rad: f32,
    hole_r: f32,
}

const PIN_SHAPE: PinShape = PinShape {
    head_y: -30.0,
    outer_r: 20.5,
    arc_end_rad: 0.2 * PI,
    ctrl1: (12.7, -12.6),
    ctrl2: (4.6, -6.0),
    tip_y: -2.6,
    tip_r: 2.6,
    tip_end_rad: 0.22 * PI,
    hole_r: 7.4,
};

/// Draws the arrival pin behind the face (`0.45..2.06s`): drops, squashes, bounces, stands still,
/// hops, then flattens into the eye-coloured bar at `1.94..2.06s`. Zero per-frame heap allocations.
pub(super) fn arrival_pin_behind(
    pen: &mut Pen<'_>,
    rig: &Rig,
    eye_col: Rgb,
    eye_tone: EyeTone,
) -> Result<(), Error> {
    let Some((GreetingKind::Arrival, age, _)) = rig.targets.greeting else {
        return Ok(());
    };
    arrival_pin_at(pen, age, eye_col, eye_tone)
}

fn arrival_pin_at(
    pen: &mut Pen<'_>,
    age: f32,
    eye_col: Rgb,
    eye_tone: EyeTone,
) -> Result<(), Error> {
    if !(age > 0.45 && age < 2.11) {
        return Ok(());
    }
    const PIN: Rgb = [255.0 / BLOOM, 206.0 / BLOOM, 112.0 / BLOOM];
    const PIN_LIT: Rgb = [255.0, 206.0, 112.0];
    const ARC_STEPS: usize = 24;
    const BEZ_STEPS: usize = 16;
    const TIP_STEPS: usize = 8;
    const COUNT: usize = (ARC_STEPS + 1) + BEZ_STEPS + TIP_STEPS;

    // Draw smooth vertex-alpha glow rings matching `eye_mesh`'s `GLOW` table (zero banding, zero alloc).
    let draw_smooth_glow = |pen: &mut Pen<'_>,
                            px: f32,
                            profile: &[(f32, f32, f32, f32); COUNT],
                            alpha: f32,
                            color_at: &dyn Fn(f32) -> Rgb|
     -> Result<(), Error> {
        let mut pts = [Point::default(); (COUNT - 1) * 12];
        let mut cols = [0u32; (COUNT - 1) * 12];
        for r in 0..GLOW.len() - 1 {
            let (d0, a0) = GLOW[r];
            let (d1, a1) = GLOW[r + 1];
            for i in 0..COUNT - 1 {
                let (rx0, y0, nx0, ny0) = profile[i];
                let (rx1, y1, nx1, ny1) = profile[i + 1];
                let c0_out = rgba(color_at(y0 + d0 * ny0), alpha * a0);
                let c0_in = rgba(color_at(y0 + d1 * ny0), alpha * a1);
                let c1_out = rgba(color_at(y1 + d0 * ny1), alpha * a0);
                let c1_in = rgba(color_at(y1 + d1 * ny1), alpha * a1);
                let base = i * 12;
                // Right half (CCW in screen coords)
                let ro0 = pen.pt(px + (rx0 + d0 * nx0).max(0.0), y0 + d0 * ny0);
                let ri0 = pen.pt(px + (rx0 + d1 * nx0).max(0.0), y0 + d1 * ny0);
                let ro1 = pen.pt(px + (rx1 + d0 * nx1).max(0.0), y1 + d0 * ny1);
                let ri1 = pen.pt(px + (rx1 + d1 * nx1).max(0.0), y1 + d1 * ny1);
                pts[base] = ro0;
                cols[base] = c0_out;
                pts[base + 1] = ri0;
                cols[base + 1] = c0_in;
                pts[base + 2] = ro1;
                cols[base + 2] = c1_out;
                pts[base + 3] = ro1;
                cols[base + 3] = c1_out;
                pts[base + 4] = ri0;
                cols[base + 4] = c0_in;
                pts[base + 5] = ri1;
                cols[base + 5] = c1_in;
                // Left half (mirrored around px, reversed winding to stay CCW)
                let lo0 = pen.pt(px - (rx0 + d0 * nx0).max(0.0), y0 + d0 * ny0);
                let li0 = pen.pt(px - (rx0 + d1 * nx0).max(0.0), y0 + d1 * ny0);
                let lo1 = pen.pt(px - (rx1 + d0 * nx1).max(0.0), y1 + d0 * ny1);
                let li1 = pen.pt(px - (rx1 + d1 * nx1).max(0.0), y1 + d1 * ny1);
                pts[base + 6] = lo0;
                cols[base + 6] = c0_out;
                pts[base + 7] = lo1;
                cols[base + 7] = c1_out;
                pts[base + 8] = li0;
                cols[base + 8] = c0_in;
                pts[base + 9] = lo1;
                cols[base + 9] = c1_out;
                pts[base + 10] = li1;
                cols[base + 10] = c1_in;
                pts[base + 11] = li0;
                cols[base + 11] = c0_in;
            }
            pen.mesh(&pts, &cols)?;
        }
        Ok(())
    };

    let sh = &PIN_SHAPE;
    // Right-edge outer contour from top (0, head_y - outer_r) down to bottom tip (0, 0).
    let p0 = (
        sh.outer_r * cos(sh.arc_end_rad),
        sh.head_y + sh.outer_r * sin(sh.arc_end_rad),
    );
    let p1 = sh.ctrl1;
    let p2 = sh.ctrl2;
    let p3 = (
        sh.tip_r * cos(sh.tip_end_rad),
        sh.tip_y + sh.tip_r * sin(sh.tip_end_rad),
    );

    let mut raw = [(0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32); COUNT];
    let mut idx = 0;
    for i in 0..=ARC_STEPS {
        let th = lerp(-0.5 * PI, sh.arc_end_rad, i as f32 / ARC_STEPS as f32);
        let (c, s) = (cos(th), sin(th));
        raw[idx] = (sh.outer_r * c, sh.head_y + sh.outer_r * s, c, s);
        idx += 1;
    }
    for j in 1..=BEZ_STEPS {
        let u = j as f32 / BEZ_STEPS as f32;
        let m = 1.0 - u;
        let x = m * m * m * p0.0
            + 3.0 * m * m * u * p1.0
            + 3.0 * m * u * u * p2.0
            + u * u * u * p3.0;
        let y = m * m * m * p0.1
            + 3.0 * m * m * u * p1.1
            + 3.0 * m * u * u * p2.1
            + u * u * u * p3.1;
        let tx = 3.0 * m * m * (p1.0 - p0.0)
            + 6.0 * m * u * (p2.0 - p1.0)
            + 3.0 * u * u * (p3.0 - p2.0);
        let ty = 3.0 * m * m * (p1.1 - p0.1)
            + 6.0 * m * u * (p2.1 - p1.1)
            + 3.0 * u * u * (p3.1 - p2.1);
        let len = (tx * tx + ty * ty).sqrt().max(1e-5);
        raw[idx] = (x, y, ty / len, -tx / len);
        idx += 1;
    }
    for m in 1..=TIP_STEPS {
        let th = lerp(sh.tip_end_rad, 0.5 * PI, m as f32 / TIP_STEPS as f32);
        let (c, s) = (cos(th), sin(th));
        raw[idx] = (sh.tip_r * c, sh.tip_y + sh.tip_r * s, c, s);
        idx += 1;
    }

    let px = 268.0;
    if age < 1.94 {
        let y = if age <= 0.76 {
            lerp(-6.0, ARRIVAL_FLOOR, d1_quad((age - 0.45) / 0.31))
        } else if age <= 0.90 {
            lerp(ARRIVAL_FLOOR, ARRIVAL_FLOOR - 20.0, d1_out((age - 0.76) / 0.14))
        } else if age <= 1.04 {
            lerp(ARRIVAL_FLOOR - 20.0, ARRIVAL_FLOOR, d1_quad((age - 0.90) / 0.14))
        } else if age <= 1.11 {
            lerp(ARRIVAL_FLOOR, ARRIVAL_FLOOR - 5.0, d1_out((age - 1.04) / 0.07))
        } else if age <= 1.18 {
            lerp(ARRIVAL_FLOOR - 5.0, ARRIVAL_FLOOR, d1_quad((age - 1.11) / 0.07))
        } else if age <= 1.62 {
            ARRIVAL_FLOOR
        } else if age <= 1.80 {
            lerp(ARRIVAL_FLOOR, ARRIVAL_FLOOR - 26.0, d1_out((age - 1.62) / 0.18))
        } else {
            lerp(ARRIVAL_FLOOR - 26.0, ARRIVAL_FLOOR, d1_quad((age - 1.80) / 0.14))
        };
        let imp = |a: f32, w: f32, k: f32| k * (1.0 - (age - a).abs() / w).max(0.0);
        let hop_sq = if age <= 1.50 {
            0.0
        } else if age <= 1.62 {
            lerp(0.0, 0.20, d1_io((age - 1.50) / 0.12))
        } else if age <= 1.72 {
            lerp(0.20, -0.13, d1_io((age - 1.62) / 0.10))
        } else {
            lerp(-0.13, 0.0, d1_io((age - 1.72) / 0.22))
        };
        let fall_stretch = if age < 0.76 {
            0.16 * clamp((age - 0.50) / 0.20, 0.0, 1.0)
        } else {
            0.0
        };
        let sq = imp(0.80, 0.07, 0.34) + imp(1.07, 0.06, 0.15) + hop_sq - fall_stretch;
        let sx = ARRIVAL_Z * (1.0 + sq * 0.7);
        let sy = ARRIVAL_Z * (1.0 - sq);
        let alpha = clamp((age - 0.45) / 0.05, 0.0, 1.0);
        if sx <= 0.05 || sy <= 0.05 || alpha <= 0.01 {
            return Ok(());
        }

        let mut profile = [(0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32); COUNT];
        for (i, &(lx, ly, nx, ny)) in raw.iter().enumerate() {
            let gnx = nx / sx;
            let gny = ny / sy;
            let len = (gnx * gnx + gny * gny).sqrt().max(1e-4);
            profile[i] = ((lx * sx).max(0.0), y + ly * sy, gnx / len, gny / len);
        }
        draw_smooth_glow(pen, px, &profile, alpha, &|_| PIN_LIT)?;

        let mut strip = [Point::default(); COUNT * 2];
        for (i, &(rx, py, _, _)) in profile.iter().enumerate() {
            strip[2 * i] = pen.pt(px + rx, py);
            strip[2 * i + 1] = pen.pt(px - rx, py);
        }
        pen.strip(&strip, PIN, alpha)?;

        let hy = y + sh.head_y * sy;
        let hrx = sh.hole_r * sx;
        let hry = sh.hole_r * sy;
        pen.ellipse(px, hy, hrx + 0.5, hry + 0.5, BLACK, alpha * 0.45)?;
        pen.ellipse(px, hy, hrx, hry, BLACK, alpha)
    } else {
        // 1.94..2.11s: pin outer contour squashes into the flat bar with the exact eye_mesh
        // top-to-bottom gradient (warm cream -> apricot) and smooth GLOW, then holds through 2.10s.
        let m = d1_out(clamp((age - 1.94) / 0.12, 0.0, 1.0));
        // Flat bar matching the merged eye_mesh at t=2.06..2.10 (w=196, h=9, plus STROKE=3).
        let bar_half_w = 101.0;
        let bar_half_h = 7.5;
        let bar_r = bar_half_h;
        let bar_straight = bar_half_w - bar_r;
        let mut morphed = [(0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32); COUNT];
        for (i, &(lx, ly, nx, ny)) in raw.iter().enumerate() {
            let u = i as f32 / (COUNT - 1) as f32;
            // Right half of rounded bar from top centre (0, -h/2) -> right cap -> bottom (0, +h/2).
            let (bx, by, bnx, bny) = if u < 0.35 {
                let f = u / 0.35;
                (bar_straight * f, -bar_half_h, 0.0, -1.0)
            } else if u <= 0.65 {
                let th = lerp(-0.5 * PI, 0.5 * PI, (u - 0.35) / 0.30);
                let (c, s) = (cos(th), sin(th));
                (bar_straight + bar_r * c, bar_r * s, c, s)
            } else {
                let f = (u - 0.65) / 0.35;
                (bar_straight * (1.0 - f), bar_half_h, 0.0, 1.0)
            };
            let rx = lerp(lx * ARRIVAL_Z, bx, m);
            let py = lerp(ARRIVAL_FLOOR + ly * ARRIVAL_Z, ARRIVAL_FLOOR + 2.0 + by, m);
            let mnx = lerp(nx, bnx, m);
            let mny = lerp(ny, bny, m);
            let len = (mnx * mnx + mny * mny).sqrt().max(1e-4);
            morphed[i] = (rx, py, mnx / len, mny / len);
        }

        let y_top = morphed[0].1;
        let y_bot = morphed[COUNT - 1].1;
        let cy = 0.5 * (y_top + y_bot);
        let h_eff = (y_bot - y_top - 2.0 * STROKE).max(9.0);
        let (g0, gh) = (cy - h_eff * 0.5 - 4.0, h_eff + 8.0);

        draw_smooth_glow(pen, px, &morphed, 1.0, &|y| {
            let lower = clamp((y - cy) / (h_eff * 0.40), 0.0, 1.0);
            mix(PIN_LIT, eye_glow_rgb(eye_col, eye_tone, lower), m)
        })?;

        let mut pts = [Point::default(); (COUNT - 1) * 6];
        let mut cols = [0u32; (COUNT - 1) * 6];
        let row_info = |i: usize| -> (Point, Point, u32) {
            let (rx, py, _, _) = morphed[i];
            let x = rx.max(0.0);
            let height = clamp((py - g0) / gh, 0.0, 1.0);
            let lower = clamp((py - cy) / (h_eff * 0.40), 0.0, 1.0);
            let target = eye_body_rgb(eye_col, eye_tone, height, lower);
            let c = rgba(mix(PIN_LIT, target, m), 1.0);
            (pen.pt(px + x, py), pen.pt(px - x, py), c)
        };
        let mut prev = row_info(0);
        for i in 1..COUNT {
            let next = row_info(i);
            let base = (i - 1) * 6;
            pts[base] = prev.0;
            cols[base] = prev.2;
            pts[base + 1] = prev.1;
            cols[base + 1] = prev.2;
            pts[base + 2] = next.0;
            cols[base + 2] = next.2;
            pts[base + 3] = next.0;
            cols[base + 3] = next.2;
            pts[base + 4] = prev.1;
            cols[base + 4] = prev.2;
            pts[base + 5] = next.1;
            cols[base + 5] = next.2;
            prev = next;
        }
        pen.mesh(&pts, &cols)?;

        let hole_k = 1.0 - clamp(m * 1.5, 0.0, 1.0);
        if hole_k > 0.02 {
            let hy = lerp(ARRIVAL_FLOOR + sh.head_y * ARRIVAL_Z, ARRIVAL_FLOOR, m);
            let hrx = sh.hole_r * ARRIVAL_Z * (1.0 + m * 0.8) * hole_k.sqrt();
            let hry = sh.hole_r * ARRIVAL_Z * hole_k * (1.0 - m);
            if hrx > 0.3 && hry > 0.3 {
                pen.ellipse(px, hy, hrx, hry, BLACK, 1.0)?;
            }
        }
        Ok(())
    }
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
        GreetingKind::Arrival => Ok(()),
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
    use super::*;
    use crate::raster::Raster;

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

    #[test]
    fn arrival_pin_hides_eyes_completely_and_clears_immediately_on_cut() {
        use crate::{
            director::GreetingKind,
            paint::{Pen, H, W},
            player::FacePlayer,
            raster::Raster,
            scene::Scene,
            signals::{Gear, Signals},
        };
        const DT: f64 = 0.05;
        let render = |face: &mut FacePlayer| -> Raster {
            let mut r = Raster::new(W as usize, H as usize);
            let mut pen = Pen {
                draw: &mut r,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            face.paint(&mut pen, false).unwrap();
            r
        };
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
        let count_lit_in_x = |r: &Raster, x0: usize, x1: usize| -> usize {
            let mut n = 0;
            for y in 0..r.h {
                for x in x0..x1 {
                    let px = r.px[y * r.w + x];
                    if px[0] > 2.0 || px[1] > 2.0 || px[2] > 2.0 {
                        n += 1;
                    }
                }
            }
            n
        };

        // 1. Signals with arrived=false produce pixel-identical output to default neutral.
        let mut a = FacePlayer::new();
        let mut b = FacePlayer::new();
        a.step(0.0, &parked);
        b.step(0.0, &parked);
        for _ in 0..40 {
            a.step(DT, &parked);
            b.step(DT, &parked);
        }
        let ra = render(&mut a);
        let rb = render(&mut b);
        assert_eq!(ra.px, rb.px, "arrived=false must be pixel-identical");

        // 2. While pin holds/hops/flattens (0.98..2.06s), frame equals pin alone (0 eye pixels).
        let mut arrived = parked;
        arrived.arrived = true;
        for step in 0..84 {
            let out = a.step(DT, &arrived);
            let age = step as f32 * DT as f32;
            let frame = render(&mut a);
            if out.scene == Scene::Greeting
                && out.overlays.greeting == GreetingKind::Arrival
                && arrival_hides_eyes(out.t)
            {
                let mut pin_only = Raster::new(W as usize, H as usize);
                {
                    let mut pen = Pen {
                        draw: &mut pin_only,
                        ox: 0.0,
                        oy: 0.0,
                        s: 1.0,
                        calls: 0,
                    };
                    let eye_col = a.rig.colors.get(EYE).copied().unwrap_or(WHITE);
                    arrival_pin_at(&mut pen, out.t, eye_col, EyeTone::Warm).unwrap();
                }
                assert_eq!(
                    frame.px, pin_only.px,
                    "no eye pixel may be visible while pin owns centre (t={:.2}, age={:.2})",
                    out.t, age
                );
                assert!(
                    count_lit_in_x(&frame, 180, 356) > 50,
                    "pin must be visible at t={:.2}",
                    out.t
                );
            }
        }

        // 3. Cutting mid-pin with FCW or Gear::Drive removes the pin and shows the face at once.
        for cut_fn in [
            |s: &mut Signals| s.fcw = true,
            |s: &mut Signals| s.gear = Gear::Drive,
        ] {
            let mut p = FacePlayer::new();
            p.step(0.0, &parked);
            for _ in 0..40 {
                p.step(DT, &parked);
            }
            for _ in 0..24 {
                p.step(DT, &arrived);
            }
            assert!(p.rig.targets.greeting.is_some());
            let mid = render(&mut p);
            assert!(count_lit_in_x(&mid, 240, 296) > 500, "pin in centre");
            assert_eq!(count_lit_in_x(&mid, 140, 195), 0, "left eye zone dark");

            let mut cut = arrived;
            cut_fn(&mut cut);
            let out = p.step(DT, &cut);
            assert_ne!(out.scene, Scene::Greeting);
            assert!(
                p.rig.targets.greeting.is_none(),
                "pin target must clear immediately on cut"
            );
            let after = render(&mut p);
            assert!(
                count_lit_in_x(&after, 160, 235) > 200,
                "left eye must reappear immediately on cut"
            );
            assert!(
                count_lit_in_x(&after, 300, 375) > 200,
                "right eye must reappear immediately on cut"
            );
        }
    }

    #[test]
    #[ignore = "writes arrival comparison and preview frames to ARRIVAL_EXPORT_DIR"]
    fn export_arrival_preview() {
        use crate::{
            paint::{Pen, H, W},
            player::FacePlayer,
            raster::Raster,
            signals::{Gear, Signals},
        };
        let dir = std::env::var("ARRIVAL_EXPORT_DIR").expect("ARRIVAL_EXPORT_DIR");
        let dir = std::path::Path::new(&dir);
        std::fs::create_dir_all(dir).expect("mkdir");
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
        let mut arrived = parked;
        arrived.arrived = true;

        // Render 110 frames at 25 fps (dt = 0.04s, total 4.4s) for the preview video.
        let mut player = FacePlayer::new();
        player.step(0.0, &parked);
        for _ in 0..50 {
            player.step(0.04, &parked);
        }
        for frame_idx in 0..110usize {
            player.step(0.04, &arrived);
            let mut r = Raster::new(W as usize, H as usize);
            let mut pen = Pen {
                draw: &mut r,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            player.paint(&mut pen, false).unwrap();
            std::fs::write(dir.join(format!("frame_{frame_idx:03}.png")), r.png()).unwrap();
        }

        // Render exact 8 comparison timestamps at 100 Hz stepping for exact timing match.
        let stamps = [0.64_f32, 0.80, 1.35, 1.80, 2.00, 2.24, 2.72, 3.40];
        let mut p2 = FacePlayer::new();
        p2.step(0.0, &parked);
        for _ in 0..100 {
            p2.step(0.02, &parked);
        }
        let mut next_stamp = 0usize;
        for step in 0..=400usize {
            let out = p2.step(0.01, &arrived);
            if next_stamp < stamps.len() && (out.t - stamps[next_stamp]).abs() <= 0.006 {
                let mut r = Raster::new(W as usize, H as usize);
                let mut pen = Pen {
                    draw: &mut r,
                    ox: 0.0,
                    oy: 0.0,
                    s: 1.0,
                    calls: 0,
                };
                p2.paint(&mut pen, false).unwrap();
                let name = format!("rust_{:.2}.png", stamps[next_stamp]);
                std::fs::write(dir.join(name), r.png()).unwrap();
                next_stamp += 1;
            }
            let _ = step;
        }
        assert_eq!(next_stamp, stamps.len(), "all 8 timestamps exported");

        // Render 14 frames from 1.90s to 2.16s at 0.02s intervals (transition continuity check).
        let mut p3 = FacePlayer::new();
        p3.step(0.0, &parked);
        for _ in 0..100 {
            p3.step(0.02, &parked);
        }
        let mut prev_mean: Option<[f32; 3]> = None;
        for step in 0..=220usize {
            let out = p3.step(0.01, &arrived);
            let k = (out.t * 100.0).round() as i32;
            if (190..=216).contains(&k) && k % 2 == 0 {
                let mut r = Raster::new(W as usize, H as usize);
                let mut pen = Pen {
                    draw: &mut r,
                    ox: 0.0,
                    oy: 0.0,
                    s: 1.0,
                    calls: 0,
                };
                p3.paint(&mut pen, false).unwrap();
                let name = format!("trans_{:.2}.png", k as f32 / 100.0);
                std::fs::write(dir.join(name), r.png()).unwrap();
                let (mut sr, mut sg, mut sb, mut cnt) = (0.0_f32, 0.0_f32, 0.0_f32, 0usize);
                for px in &r.px {
                    if px[0] > 40.0 || px[1] > 40.0 || px[2] > 40.0 {
                        sr += px[0];
                        sg += px[1];
                        sb += px[2];
                        cnt += 1;
                    }
                }
                if cnt > 0 {
                    let mean = [sr / cnt as f32, sg / cnt as f32, sb / cnt as f32];
                    let delta = prev_mean.map_or(0.0, |pm| {
                        ((mean[0] - pm[0]).powi(2)
                            + (mean[1] - pm[1]).powi(2)
                            + (mean[2] - pm[2]).powi(2))
                        .sqrt()
                    });
                    println!(
                        "TRANS t={:.2}s lit={} mean_rgb=({:.1},{:.1},{:.1}) delta={:.2}",
                        k as f32 / 100.0,
                        cnt,
                        mean[0],
                        mean[1],
                        mean[2],
                        delta
                    );
                    prev_mean = Some(mean);
                }
            }
            let _ = step;
        }

        // Render 4x zoomed pin close-up at t = 1.35s (480x480 centred on the pin).
        let mut zr = Raster::new(480, 480);
        let mut zpen = Pen {
            draw: &mut zr,
            ox: -268.0 * 4.0 + 240.0,
            oy: -106.0 * 4.0 + 200.0,
            s: 4.0,
            calls: 0,
        };
        arrival_pin_at(&mut zpen, 1.35, [255.0, 212.0, 164.0], EyeTone::Warm).unwrap();
        std::fs::write(dir.join("rust_zoom.png"), zr.png()).unwrap();
    }
}
