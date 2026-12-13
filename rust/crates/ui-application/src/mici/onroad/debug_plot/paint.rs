use super::DebugPlot;
use crate::{
    mici::onroad::face::glyphs,
    onroad::model_renderer::math,
    paint::{self, color, Text},
};
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer},
    geometry::{Point, Rect},
    text::Font,
    text_layout::float,
    Error,
};
use std::f32::consts::PI;

/// Formats a 24-hour local clock as fixed-width `HH:MM:SS` ASCII digits.
pub(crate) fn format_clock_24h(hour: u32, minute: u32, second: u32) -> [u8; 8] {
    let h = hour % 24;
    let m = minute % 60;
    let s = second % 60;
    [
        b'0' + (h / 10) as u8,
        b'0' + (h % 10) as u8,
        b':',
        b'0' + (m / 10) as u8,
        b'0' + (m % 10) as u8,
        b':',
        b'0' + (s / 10) as u8,
        b'0' + (s % 10) as u8,
    ]
}

/// Logical 536x240 layout positions `(x_center, is_colon)` for fixed-width `HH:MM:SS`.
pub(crate) fn clock_slots() -> ([f32; 8], f32) {
    const SIZE: f32 = 96.0;
    const DIGIT_W: f32 = SIZE * 0.600 * 1.04;
    const COLON_W: f32 = 26.0;
    const TOTAL_W: f32 = 6.0 * DIGIT_W + 2.0 * COLON_W;
    let mut x = (536.0 - TOTAL_W) * 0.5;
    let mut centers = [0.0_f32; 8];
    for (i, slot) in centers.iter_mut().enumerate() {
        let w = if i == 2 || i == 5 { COLON_W } else { DIGIT_W };
        *slot = x + w * 0.5;
        x += w;
    }
    (centers, SIZE)
}
impl DebugPlot {
    /// Draws the local 24-hour `HH:MM:SS` clock on the right black screen when `ShowPlotMode == 0`.
    /// Uses the existing Nunito Black fixed-width rounded digits and lightweight halo glow.
    pub(super) fn paint_clock(
        &mut self,
        draw: &mut dyn Draw,
        hour: u32,
        minute: u32,
        second: u32,
    ) -> Result<(), Error> {
        let rect = self.state.rect;
        draw.rounded(rect, 0.0, color(0, 0, 0, 255))?;
        if self.glyph_tex.is_none() && !self.glyph_failed {
            let (w, h, mask, over) = glyphs::rasterize();
            let dims = (w as i32, h as i32);
            let up = |draw: &mut dyn Draw, rgba: &[u8]| {
                draw.upload_pixels(PixelBuffer {
                    dimensions: dims,
                    rgba,
                })
            };
            match (up(draw, &mask), up(draw, &over)) {
                (Ok(m), Ok(o)) => self.glyph_tex = Some([m, o]),
                _ => self.glyph_failed = true,
            }
        }
        let s = (rect.width / 536.0).min(rect.height / 240.0);
        let s = if s.is_finite() && s > 0.0 { s } else { 1.0 };
        let ox = rect.x + (rect.width - 536.0 * s) * 0.5;
        let oy = rect.y + (rect.height - 240.0 * s) * 0.5;
        let chars = format_clock_24h(hour, minute, second);
        let (centers, size) = clock_slots();
        let cy = 120.0;
        let base = cy + 0.241 * size;
        let main_tint = color(238, 242, 248, 245);
        let halo_tint = color(210, 224, 245, 34);
        let over_tint = color(255, 255, 255, 235);
        if let Some([mask, over]) = &self.glyph_tex {
            let (mask_id, over_id) = (mask.id(), over.id());
            for (ch, cx) in chars.into_iter().zip(centers) {
                if ch == b':' {
                    for dy in [-15.5_f32, 15.5_f32] {
                        let pt = Point {
                            x: ox + cx * s,
                            y: oy + (cy + dy) * s,
                        };
                        draw.circle(pt, 6.8 * s, halo_tint)?;
                        draw.circle(pt, 4.6 * s, main_tint)?;
                    }
                    continue;
                }
                let Some((face, cell)) = glyphs::find(ch as char) else {
                    continue;
                };
                let k = size / face.px_per_em();
                let adv = cell.advance * size;
                let pos = cx - adv * 0.5;
                let dest = Rect {
                    x: ox + (pos - cell.pad * k) * s,
                    y: oy + (base - face.baseline() * k) * s,
                    width: cell.width * k * s,
                    height: face.cell_height() * k * s,
                };
                let source = Rect {
                    x: cell.x,
                    y: cell.y,
                    width: cell.width,
                    height: face.cell_height(),
                };
                for q in 0..8 {
                    let ang = q as f32 * PI / 4.0;
                    let mut d = dest;
                    d.x += ang.cos() * 1.6 * s;
                    d.y += ang.sin() * 1.6 * s;
                    draw.image(ImageDraw {
                        id: mask_id,
                        source,
                        destination: d,
                        origin: Point { x: 0.0, y: 0.0 },
                        rotation: 0.0,
                        tint: halo_tint,
                    })?;
                }
                for (id, tint) in [(mask_id, main_tint), (over_id, over_tint)] {
                    draw.image(ImageDraw {
                        id,
                        source,
                        destination: dest,
                        origin: Point { x: 0.0, y: 0.0 },
                        rotation: 0.0,
                        tint,
                    })?;
                }
            }
        } else {
            let text = std::str::from_utf8(&chars).unwrap_or("00:00:00");
            paint::text(
                draw,
                Point {
                    x: ox + 72.0 * s,
                    y: oy + 80.0 * s,
                },
                Text {
                    value: text,
                    font: Font::Bold,
                    size: f64::from(size * 0.85 * s),
                    color: main_tint,
                    spacing: 2.0,
                },
            )?;
        }
        Ok(())
    }

    pub(super) fn paint_plot(&self, draw: &mut dyn Draw, title: &str) -> Result<(), Error> {
        let rect = self.state.rect;
        let x = f64::from(rect.x);
        let y = f64::from(rect.y);
        let width = math::integer(f64::from(rect.width))?;
        let height = math::integer(f64::from(rect.height))?;
        let x0 = math::integer(x)?;
        let y0 = math::integer(y)?;
        let x1 = math::integer(x + f64::from(rect.width))?;
        let y1 = math::integer(y + f64::from(rect.height))?;
        let grid = color(60, 60, 60, 120);
        for gx in ((x0 - x0.rem_euclid(100))..=x1).step_by(100) {
            draw.integer_line((gx, y0), (gx, y1), grid)?;
        }
        for gy in ((y0 - y0.rem_euclid(100))..=y1).step_by(100) {
            draw.integer_line((x0, gy), (x1, gy), grid)?;
        }
        draw.rounded_segments(
            Rect {
                x: float(f64::from(x0)),
                y: float(f64::from(y0)),
                width: float(f64::from(x1 - x0)),
                height: float(f64::from(y1 - y0)),
            },
            0.0,
            0,
            color(0, 0, 0, 70),
            false,
        )?;
        paint::text(
            draw,
            Point {
                x: float(f64::from(x0 + 10)),
                y: float(f64::from(y0 + 8)),
            },
            Text {
                value: title,
                font: Font::Display,
                size: 26.0,
                color: u32::MAX,
                spacing: 0.0,
            },
        )?;
        draw.default_text(
            &format!(
                "min={:.2}  max={:.2}",
                self.samples.minimum, self.samples.maximum
            ),
            (x0 + 10, y0 + 30),
            22,
            color(200, 200, 200, 255),
        )?;
        let colors = [
            color(255, 220, 0, 255),
            color(0, 255, 0, 255),
            color(255, 165, 0, 255),
        ];
        for (series, color) in colors.into_iter().enumerate() {
            if self.samples.size < 2 {
                continue;
            }
            let plot_y = y + 46.0;
            let plot_height = f64::from((height - 46).max(60));
            let dx = (f64::from(width.max(1)) / 299.0).max(1.0);
            let range = self.samples.maximum - self.samples.minimum;
            let ratio = if range < 1e-6 {
                plot_height
            } else {
                plot_height / range
            };
            let mut previous = None;
            for index in 0..self.samples.size {
                let value = self.samples.value(series, self.samples.size - 1 - index);
                let point = (
                    x + f64::from(index) * dx,
                    plot_y + plot_height - (value - self.samples.minimum) * ratio,
                );
                if let Some((px, py)) = previous {
                    for offset in -1..=1 {
                        draw.integer_line(
                            (math::integer(px)?, math::integer(py)? + offset),
                            (math::integer(point.0)?, math::integer(point.1)? + offset),
                            color,
                        )?;
                    }
                }
                previous = Some(point);
            }
            let (px, py) = previous.ok_or(Error::Contract("debug plot series missing"))?;
            let label = format!("{:.2}", self.samples.value(series, 0));
            let mut lx = math::integer(px + 12.0)?;
            let mut ly = math::integer(py + if series > 0 { 30.0 } else { 0.0 })?;
            let left = x0 + 6;
            let right = x1 - 6;
            let top = y0 + 6;
            let bottom = y1 - 6;
            let text_width = draw.measure_default(&label, 30)?;
            if lx + text_width > right {
                lx = left.max(right - text_width);
            }
            if lx < left {
                lx = left;
            }
            if ly + 30 > bottom {
                ly = top.max(bottom - 30);
            }
            if ly < top {
                ly = top;
            }
            draw.default_text(&label, (lx, ly), 30, color)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod clock_tests {
    use super::{clock_slots, format_clock_24h};

    #[test]
    fn formats_24_hour_clock_fixed_width() {
        assert_eq!(&format_clock_24h(0, 0, 0), b"00:00:00");
        assert_eq!(&format_clock_24h(9, 5, 7), b"09:05:07");
        assert_eq!(&format_clock_24h(23, 59, 59), b"23:59:59");
        assert_eq!(&format_clock_24h(24, 60, 60), b"00:00:00");
    }

    #[test]
    fn clock_slots_are_centered_and_fixed_width() {
        let (centers, size) = clock_slots();
        assert_eq!(size, 96.0);
        // Symmetric around 536 / 2 = 268
        assert!((centers[0] + centers[7] - 536.0).abs() < 1e-3);
        assert!((centers[1] + centers[6] - 536.0).abs() < 1e-3);
        assert!((centers[2] + centers[5] - 536.0).abs() < 1e-3);
        assert!((centers[3] + centers[4] - 536.0).abs() < 1e-3);
        // Monotonic and within viewport
        assert!(centers[0] > 30.0 && centers[7] < 506.0);
        for pair in centers.windows(2) {
            assert!(pair[1] > pair[0]);
        }
    }
}
