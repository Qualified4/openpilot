//! The two commaai/openpilot icons_mici silhouettes, shared by the face and home.
//! Alpha only, Lanczos resized to 39 px high from chestnut.png (d05f85ba6e53)
//! and chestnut_orange.png (bf97a6738b29). No image decoder needed on WASM.
use super::{ease, lerp, Error, ImageDraw, Pen, Point, Rect, Rgb, BLOOM, PI};
use crate::{
    canvas::{PixelBuffer, TextureResource},
    cue::{Cues, CORNER_EXIT},
    director::Badge,
};

pub const HEIGHT: i32 = 39;
pub fn pixels(error: bool) -> (i32, Vec<u8>) {
    let alpha: &[u8] = if error {
        include_bytes!("gpu_error.alpha")
    } else {
        include_bytes!("gpu.alpha")
    };
    let width = alpha.len() as i32 / HEIGHT;
    let rgba = alpha.iter().flat_map(|&a| [255, 255, 255, a]).collect();
    (width, rgba)
}

const GROW_SECS: f32 = 0.22;
const HOLD_SECS: f32 = 3.0;
const CLOSE_AT: f32 = GROW_SECS + HOLD_SECS;
const CLOSE_SECS: f32 = 0.34;
const DOT_FADE_SECS: f32 = 30.0;

/// Extend an already visible icon without making it shrink and pop again.
pub(crate) fn replay_age(age: f32) -> f32 {
    if age <= CLOSE_AT {
        age.min(GROW_SECS)
    } else {
        0.0
    }
}

const X: f32 = 36.0;
const Y: f32 = 34.0;
const MINT: Rgb = [120.0 / BLOOM, 245.0 / BLOOM, 201.0 / BLOOM];
const AMBER: Rgb = [255.0 / BLOOM, 171.0 / BLOOM, 29.0 / BLOOM];
const ICE: Rgb = [235.0 / BLOOM, 249.0 / BLOOM, 255.0 / BLOOM];

#[derive(Default)]
pub(super) struct Icons {
    normal: Option<Box<dyn TextureResource>>,
    failed: Option<Box<dyn TextureResource>>,
}

impl Icons {
    fn icon(
        &mut self,
        pen: &mut Pen<'_>,
        failed: bool,
        width: f32,
        color: Rgb,
        alpha: f32,
    ) -> Result<(), Error> {
        if alpha <= 0.004 || width <= 0.0 {
            return Ok(());
        }
        let slot = if failed {
            &mut self.failed
        } else {
            &mut self.normal
        };
        if slot.is_none() {
            let (w, rgba) = pixels(failed);
            *slot = Some(pen.draw.upload_pixels(PixelBuffer {
                dimensions: (w, HEIGHT),
                rgba: &rgba,
            })?);
        }
        let Some(texture) = slot else { return Ok(()) };
        let (w, h) = texture.dimensions();
        let height = width * h as f32 / w as f32;
        pen.calls += 1;
        pen.draw.image(ImageDraw {
            id: texture.id(),
            source: Rect {
                width: w as f32,
                height: h as f32,
                ..Rect::default()
            },
            destination: pen.rect(X - width * 0.5, Y - height * 0.5, width, height),
            origin: Point::default(),
            rotation: 0.0,
            tint: pen.rgba(color, alpha),
        })
    }

    pub(super) fn paint(&mut self, pen: &mut Pen<'_>, cues: &Cues) -> Result<(), Error> {
        let cue = &cues.badge;
        let Some(badge) = cue.key else { return Ok(()) };
        let visibility = if cue.leaving {
            1.0 - ease(cue.age / CORNER_EXIT)
        } else {
            1.0
        };
        if visibility <= 0.004 {
            return Ok(());
        }
        pen.zoom((X, Y), visibility, |pen| {
            match badge {
                Badge::Hidden => Ok(()),
                Badge::Error => self.icon(pen, true, 40.0, AMBER, visibility),
                Badge::Loading => {
                    pen.arc(X, Y, 22.0, 2.5, 0.0, PI * 2.0, ICE, 0.16 * visibility)?;
                    let start = -0.5 * PI;
                    pen.arc(
                        X,
                        Y,
                        22.0,
                        2.5,
                        start,
                        start + 2.0 * PI * cues.gpu_progress,
                        ICE,
                        visibility,
                    )?;
                    self.icon(pen, false, 23.0, ICE, visibility)
                }
                Badge::Active => {
                    // Freeze the morph and brightness during the separate unplug animation.
                    let t = cue.idle() - if cue.leaving { cue.age } else { 0.0 };
                    let dot_age = (t - CLOSE_AT - CLOSE_SECS).max(0.0);
                    // Scale RGB together: overlapping feather and glow layers compound alpha.
                    let brightness = 1.0 - dot_age / DOT_FADE_SECS;
                    if brightness < 0.5 / 255.0 {
                        return Ok(());
                    }
                    let mint = MINT.map(|channel| channel * brightness);
                    let grow = ease(t / GROW_SECS);
                    let close = ease((t - CLOSE_AT) / CLOSE_SECS);
                    let scale = 1.0 + 0.18 * grow;
                    // Bring the inner edge to zero as the outer edge approaches the dot.
                    let outer = lerp(23.25 * scale, 5.5, close);
                    let inner = 20.75 * scale * (1.0 - close);
                    let radius = (outer + inner) * 0.5;
                    let stroke = outer - inner;
                    for (spread, opacity) in [(7.0, 0.035), (4.5, 0.07), (2.5, 0.13), (1.0, 0.19)] {
                        let alpha = visibility * opacity * (0.5 + grow) * (1.0 - 0.66 * close);
                        pen.arc(
                            X,
                            Y,
                            radius,
                            stroke + 2.0 * spread,
                            0.0,
                            2.0 * PI,
                            mint,
                            alpha,
                        )?;
                    }
                    if inner <= 0.01 {
                        return pen.circle(X, Y, outer, mint, visibility);
                    }
                    pen.arc(X, Y, radius, stroke, 0.0, 2.0 * PI, mint, visibility)?;
                    self.icon(
                        pen,
                        false,
                        23.0 * scale * (1.0 - close),
                        mint,
                        visibility * (1.0 - close),
                    )
                }
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        raster::Raster,
        targets::{p, Targets},
    };

    // Exercise the real clock and mask upload, with a transparent background to measure coverage.
    fn render(cues: &mut Cues, badge: Badge, progress: f32, dt: f32) -> Raster {
        let mut tg = Targets {
            badge,
            gpu_progress: progress,
            ..Targets::default()
        };
        tg.props[p::GPU] = f32::from(badge != Badge::Hidden);
        cues.step(&tg, dt, false);
        let mut raster = Raster::transparent(72, 68);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Icons::default().paint(&mut pen, cues).unwrap();
        assert!(raster.texts.is_empty());
        raster
    }

    fn pixel(r: &Raster, x: usize, y: usize) -> [f32; 4] {
        r.px[y * r.w + x]
    }

    #[test]
    fn progress_is_clockwise_with_clearance_and_a_track() {
        let mut cues = Cues::new();
        let zero = render(&mut cues, Badge::Loading, 0.0, 0.0);
        let quarter = render(&mut cues, Badge::Loading, 0.25, 0.1);
        let full = render(&mut cues, Badge::Loading, 1.0, 0.1);
        for (x, y, lit) in [
            (36, 12, true),
            (51, 18, true),
            (57, 34, true),
            (36, 56, false),
            (14, 34, false),
        ] {
            assert!((0.1..0.25).contains(&pixel(&zero, x, y)[3]));
            assert_eq!(pixel(&quarter, x, y)[3] > 0.8, lit);
            assert!(pixel(&full, x, y)[3] > 0.8);
        }
        assert!(pixel(&full, 27, 29)[3] > 0.9);
        for (i, px) in full.px.iter().enumerate() {
            let d = (i as f32 % 72.0 + 0.5 - X).hypot((i / 72) as f32 + 0.5 - Y);
            if (15.0..20.0).contains(&d) {
                assert_eq!(px[3], 0.0);
            }
        }
    }

    #[test]
    fn egpu_indicator_contracts_to_an_eleven_pixel_dot_then_fades() {
        let mut cues = Cues::new();
        render(&mut cues, Badge::Loading, 1.0, 0.0);
        let start = render(&mut cues, Badge::Active, 0.0, 0.0);
        let peak = render(&mut cues, Badge::Active, 0.0, 0.22);
        for dt in [0.78, 1.9, 0.32] {
            let held = render(&mut cues, Badge::Active, 0.0, dt);
            assert!(held.px == peak.px, "icon changed at {}s", cues.badge.age);
        }
        let closing = render(&mut cues, Badge::Active, 0.0, 0.17);
        let dot = render(&mut cues, Badge::Active, 0.0, 0.17);
        assert!(pixel(&start, 58, 34)[3] > 0.9);
        assert!(pixel(&start, 62, 34)[3] < 0.5);
        assert!(pixel(&peak, 62, 34)[3] > 0.9);
        assert!((0.0..0.5).contains(&pixel(&peak, 66, 34)[3]) && pixel(&peak, 66, 34)[3] > 0.0);
        assert!(pixel(&closing, 50, 34)[3] > 0.9);
        assert_eq!(pixel(&closing, 62, 34)[3], 0.0);
        assert!(pixel(&dot, 36, 34)[1] > pixel(&dot, 36, 34)[0]);
        let area = dot.px.iter().filter(|p| p[3] > 0.9).count();
        assert!((85..=105).contains(&area), "{area}");
        let green = pixel(&dot, 36, 34)[1];
        for (dt, seconds) in [(5.0, 5.0), (10.0, 15.0), (14.0, 29.0)] {
            let fading = render(&mut cues, Badge::Active, 0.0, dt);
            let ratio = pixel(&fading, 36, 34)[1] / green;
            assert!(
                (ratio - (1.0 - seconds / 30.0)).abs() < 0.005,
                "{seconds}s: {ratio}"
            );
        }
        let gone = render(&mut cues, Badge::Active, 0.0, 1.0);
        assert!(gone.px.iter().all(|p| p[3] == 0.0));
    }

    #[test]
    fn egpu_indicator_error_replaces_a_dim_dot_at_full_brightness() {
        let mut cues = Cues::new();
        render(&mut cues, Badge::Active, 0.0, 0.0);
        render(&mut cues, Badge::Active, 0.0, 32.56);
        let error = render(&mut cues, Badge::Error, 0.0, 0.05);
        assert_eq!(
            error.px,
            render(&mut Cues::new(), Badge::Error, 0.0, 0.0).px
        );
    }

    #[test]
    fn amber_exclamation_persists_until_unplugged() {
        let mut cues = Cues::new();
        let error = render(&mut cues, Badge::Error, 0.0, 0.0);
        assert!(pixel(&error, 54, 30)[0] > pixel(&error, 54, 30)[1]);
        assert!(pixel(&error, 54, 44)[3] > 0.5);
        assert_eq!(pixel(&error, 51, 30)[3], 0.0);
        assert_eq!(error.px, render(&mut cues, Badge::Error, 0.0, 60.0).px);
        assert_eq!(error.px, render(&mut cues, Badge::Hidden, 0.0, 0.0).px);
        let shrinking = render(&mut cues, Badge::Hidden, 0.0, 0.11);
        assert!(shrinking.px.iter().any(|p| p[3] > 0.0));
        assert_eq!(pixel(&shrinking, 54, 30)[3], 0.0);
        let gone = render(&mut cues, Badge::Hidden, 0.0, 0.11);
        assert!(gone.px.iter().all(|p| p[3] == 0.0));
    }
}
