//! The two commaai/openpilot icons_mici silhouettes, shared by the face and home.
//! Alpha only, Lanczos resized to 39 px high from chestnut.png (d05f85ba6e53)
//! and chestnut_orange.png (bf97a6738b29). No image decoder needed on WASM.
//! Rows 30 to 33, the gap above the stand, are cleared: the resize left a faint line there.
use super::{ease, lerp, Error, ImageDraw, Pen, Point, Rect, Rgb, BLOOM, PI};
use crate::{
    canvas::{PixelBuffer, TextureResource},
    cue::{pop, Cues, CORNER_EXIT},
    director::Badge,
    math::ease_in,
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

const GROW_SECS: f32 = 0.60;
// Stages of the touch entrance, as shares of `GROW_SECS`.
const RING_AT: f32 = 0.155;
const RING_SPAN: f32 = 0.436;
const ICON_AT: f32 = 0.236;
const GLOW_FADE_AT: f32 = 0.295;
const GLOW_FADE_SPAN: f32 = 0.382;
const HOLD_SECS: f32 = 3.0;
const CLOSE_AT: f32 = GROW_SECS + HOLD_SECS;
const DOT_FADE_SECS: f32 = 30.0;

const PULL_SECS: f32 = 0.36;
const DOT: f32 = 4.0;

/// Brightness of a dot this long after the icon closed into it. It scales RGB together:
/// overlapping feather and glow layers compound alpha.
fn dot_brightness(age: f32) -> f32 {
    let left = 1.0 - age.max(0.0) / DOT_FADE_SECS;
    if left < 0.5 / 255.0 {
        0.0
    } else {
        left
    }
}

/// Extend a visible icon without interrupting its entrance. A press while it
/// closes finishes the pull, at a negative age, then grows again from that dot.
pub(crate) fn replay(cues: &mut Cues) {
    let age = &mut cues.badge.age;
    if *age > CLOSE_AT {
        let exit = *age - CLOSE_AT;
        let pulled = exit / PULL_SECS;
        cues.badge_from = if pulled < 1.0 {
            (DOT, 1.0)
        } else {
            (DOT, dot_brightness(exit - PULL_SECS))
        };
        *age = PULL_SECS * (pulled.min(1.0) - 1.0);
        cues.badge_replay = true;
    } else if *age >= GROW_SECS {
        *age = GROW_SECS;
        cues.badge_replay = true;
    }
}

// Align with the set speed on the left and leave 2 px above the 32 px ring.
const WIDTH: f32 = 44.0;
const X: f32 = super::CX0 + WIDTH * 0.5;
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

    fn touch_enter(
        &mut self,
        pen: &mut Pen<'_>,
        q: f32,
        (radius, brightness): (f32, f32),
        visibility: f32,
    ) -> Result<(), Error> {
        // Start from the dot as it was left and light it up as it swells. Open
        // its centre as the icon takes over, both centred on the resting icon.
        let open = 1.0 - ease_in(1.0 - (q - RING_AT) / RING_SPAN);
        let swell = ease(q / RING_AT);
        let mint = MINT.map(|channel| channel * lerp(brightness, 1.0, swell));
        let outer = lerp(radius, 11.0, swell) + 21.0 * open;
        let inner = (outer - 1.25) * open * (2.0 - open);
        let glow = visibility * (1.0 - ease((q - GLOW_FADE_AT) / GLOW_FADE_SPAN));
        // The dot's halo and soft edge fade out under the disc instead of vanishing.
        let soft = visibility * (1.0 - swell);
        pen.circle(X, Y, outer + 3.0, mint, 0.12 * soft)?;
        pen.circle(X, Y, outer, mint, soft)?;
        pen.arc(
            X,
            Y,
            (outer + inner) * 0.5,
            outer - inner,
            0.0,
            PI * 2.0,
            mint,
            glow,
        )?;
        let scale = pop(q - ICON_AT, 0.0, 1.09, 1.0 - ICON_AT);
        self.icon(pen, false, WIDTH * scale, MINT, visibility)
    }

    fn loading_enter(
        &mut self,
        pen: &mut Pen<'_>,
        q: f32,
        progress: f32,
        visibility: f32,
    ) -> Result<(), Error> {
        // Continue directly from the loading ring and small icon, expanding and
        // fading the ring out as the icon grows to full size in mint.
        let ring_alpha = visibility * (1.0 - ease(q / 0.72));
        if ring_alpha > 0.004 {
            let tint = ease(q / 0.45);
            let ring_color = [
                lerp(ICE[0], MINT[0], tint),
                lerp(ICE[1], MINT[1], tint),
                lerp(ICE[2], MINT[2], tint),
            ];
            let expand = ease(q);
            let radius = lerp(22.0, 30.0, expand);
            let stroke = lerp(2.5, 1.25, expand);
            let filled = lerp(progress, 1.0, ease(q / 0.35));
            pen.arc(
                X,
                Y,
                radius,
                stroke,
                0.0,
                PI * 2.0,
                ring_color,
                0.16 * ring_alpha,
            )?;
            let start = -0.5 * PI;
            pen.arc(
                X,
                Y,
                radius,
                stroke,
                start,
                start + 2.0 * PI * filled,
                ring_color,
                ring_alpha,
            )?;
        }
        let tint = ease(q / 0.55);
        let icon_color = [
            lerp(ICE[0], MINT[0], tint),
            lerp(ICE[1], MINT[1], tint),
            lerp(ICE[2], MINT[2], tint),
        ];
        let scale = pop(q, 23.0 / WIDTH, 1.06, 1.0);
        self.icon(pen, false, WIDTH * scale, icon_color, visibility)
    }

    fn close_and_fade(&mut self, pen: &mut Pen<'_>, t: f32, visibility: f32) -> Result<(), Error> {
        // Before zero the pull is finishing ahead of a fresh entrance.
        let exit = if t < 0.0 { t + PULL_SECS } else { t - CLOSE_AT };
        let brightness = dot_brightness(exit - PULL_SECS);
        if brightness <= 0.0 {
            return Ok(());
        }
        let pull = (exit / PULL_SECS).min(1.0).powi(2);
        let core = ease((pull - 0.28) / 0.60);
        self.icon(
            pen,
            false,
            WIDTH * (1.0 - pull),
            MINT,
            visibility * (1.0 - core),
        )?;
        let mint = MINT.map(|channel| channel * brightness);
        let alpha = visibility * core;
        let r = lerp(8.0, DOT, pull);
        pen.circle(X, Y, r + 3.0, mint, 0.12 * alpha)?;
        pen.circle(X, Y, r, mint, alpha)
    }

    pub(super) fn paint(&mut self, pen: &mut Pen<'_>, cues: &Cues) -> Result<(), Error> {
        if let Some((level, elastic)) = cues.hdp {
            return cues.drop.paint(pen, level, elastic, cues);
        }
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
                    if (0.0..GROW_SECS).contains(&t) {
                        let q = t / GROW_SECS;
                        if cues.badge_replay {
                            return self.touch_enter(pen, q, cues.badge_from, visibility);
                        }
                        if cue.previous == Some(Badge::Loading) {
                            return self.loading_enter(pen, q, cues.gpu_progress, visibility);
                        }
                        let width = WIDTH * lerp(44.0 / 52.0, 1.0, ease(q));
                        return self.icon(pen, false, width, MINT, visibility);
                    }
                    if (GROW_SECS..=CLOSE_AT).contains(&t) {
                        return self.icon(pen, false, WIDTH, MINT, visibility);
                    }
                    self.close_and_fade(pen, t, visibility)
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
        let mut raster = Raster::transparent(76, 68);
        raster.image_trace = Some(Vec::new());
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
    fn hdp_raster_bounds_and_status() {
        for badge in [Badge::Hidden, Badge::Error, Badge::Active, Badge::Loading] {
            let mut cues = Cues::new();
            let mut tg = Targets {
                hdp: Some((3, 0.5)),
                badge,
                gpu_progress: 0.5,
                ..Targets::default()
            };
            tg.props[p::GPU] = f32::from(badge != Badge::Hidden);
            for i in 0..60 {
                cues.step(&tg, 1. / 60., false);
                cues.drop.step(1. / 60., i == 0, cues.badge.key);
            }
            let mut raster = Raster::transparent(170, 68);
            let mut pen = Pen {
                draw: &mut raster,
                ox: 0.,
                oy: 0.,
                s: 1.,
                calls: 0,
            };
            Icons::default().paint(&mut pen, &cues).unwrap();
            assert_eq!(raster.texts, ["3", "eGPU"]);
            assert!(pixel(&raster, 91, 34)[3] > 0.95);
            assert_eq!(pixel(&raster, 73, 34)[3], 0.);
            assert!(raster
                .px
                .chunks_exact(170)
                .all(|row| row[150..].iter().all(|p| p[3] == 0.)));
            if badge == Badge::Error {
                assert!(pixel(&raster, 91, 34)[0] > pixel(&raster, 91, 34)[1]);
            }
            if badge == Badge::Loading {
                assert!(pixel(&raster, 97, 34)[1] > pixel(&raster, 85, 34)[1]);
            }
        }
    }

    #[test]
    fn the_gap_above_the_stand_is_empty() {
        for error in [false, true] {
            let (width, rgba) = pixels(error);
            let row = |y: usize| {
                let start = y * width as usize * 4;
                // The error mark stands to the right of the 52 px card.
                rgba[start..start + 52 * 4].iter().skip(3).step_by(4)
            };
            assert!((30..34).all(|y| row(y).all(|&a| a == 0)));
            assert!(row(29).any(|&a| a == 255) && row(34).any(|&a| a >= 250));
        }
    }

    #[test]
    fn progress_is_clockwise_with_clearance_and_a_track() {
        let mut cues = Cues::new();
        let zero = render(&mut cues, Badge::Loading, 0.0, 0.0);
        let quarter = render(&mut cues, Badge::Loading, 0.25, 0.1);
        let full = render(&mut cues, Badge::Loading, 1.0, 0.1);
        for (x, y, lit) in [
            (42, 12, true),
            (57, 18, true),
            (63, 34, true),
            (42, 56, false),
            (20, 34, false),
        ] {
            assert!((0.1..0.25).contains(&pixel(&zero, x, y)[3]));
            assert_eq!(pixel(&quarter, x, y)[3] > 0.8, lit);
            assert!(pixel(&full, x, y)[3] > 0.8);
        }
        assert!(pixel(&full, 33, 29)[3] > 0.9);
        for (i, px) in full.px.iter().enumerate() {
            let d = (i as f32 % 76.0 + 0.5 - X).hypot((i / 76) as f32 + 0.5 - Y);
            if (15.0..20.0).contains(&d) {
                assert_eq!(px[3], 0.0);
            }
        }
    }

    #[test]
    fn egpu_indicator_contracts_to_an_eight_pixel_dot_then_fades() {
        let mut cues = Cues::new();
        let loading = render(&mut cues, Badge::Loading, 1.0, 0.0);
        let start = render(&mut cues, Badge::Active, 0.0, 0.0);
        assert!(start.px == loading.px);
        let peak = render(&mut cues, Badge::Active, 0.0, 0.60);
        for dt in [0.78, 1.9, 0.32] {
            let held = render(&mut cues, Badge::Active, 0.0, dt);
            assert!(held.px == peak.px, "icon changed at {}s", cues.badge.age);
        }
        let closing = render(&mut cues, Badge::Active, 0.0, 0.26);
        let dot = render(&mut cues, Badge::Active, 0.0, 0.10);
        assert!(pixel(&peak, 61, 34)[3] > 0.9);
        assert_eq!(pixel(&peak, 42, 8)[3], 0.0);
        assert_eq!(pixel(&peak, 64, 34)[3], 0.0);
        assert!((0.3..0.8).contains(&pixel(&closing, 51, 34)[3]));
        assert_eq!(pixel(&closing, 64, 34)[3], 0.0);
        assert!(pixel(&dot, 42, 34)[1] > pixel(&dot, 42, 34)[0]);
        let area = dot.px.iter().filter(|p| p[3] > 0.9).count();
        assert!((45..=58).contains(&area), "{area}");
        let green = pixel(&dot, 42, 34)[1];
        for (dt, seconds) in [(5.0, 5.0), (10.0, 15.0), (14.0, 29.0)] {
            let fading = render(&mut cues, Badge::Active, 0.0, dt);
            let ratio = pixel(&fading, 42, 34)[1] / green;
            assert!(
                (ratio - (1.0 - seconds / 30.0)).abs() < 0.005,
                "{seconds}s: {ratio}"
            );
        }
        let gone = render(&mut cues, Badge::Active, 0.0, 1.0);
        assert!(gone.px.iter().all(|p| p[3] == 0.0));
    }

    #[test]
    fn touch_keeps_the_dot_ring_and_icon_on_one_centre() {
        let mut cues = Cues::new();
        render(&mut cues, Badge::Active, 0.0, 0.0);
        render(&mut cues, Badge::Active, 0.0, 34.0);
        replay(&mut cues);
        for frame in 0..=278 {
            let dt = if frame == 0 { 0.0 } else { 1.0 / 60.0 };
            let r = render(&mut cues, Badge::Active, 0.0, dt);
            for (_, rect) in r.image_trace.as_ref().unwrap() {
                assert!((rect.x + rect.width * 0.5 - 42.0).abs() < 0.001);
                assert!((rect.y + rect.height * 0.5 - 34.0).abs() < 0.001);
            }
            let mut bounds = (r.w, r.h, 0, 0);
            for (i, pixel) in r.px.iter().enumerate() {
                if pixel[3] > 0.0 {
                    bounds.0 = bounds.0.min(i % r.w);
                    bounds.1 = bounds.1.min(i / r.w);
                    bounds.2 = bounds.2.max(i % r.w + 1);
                    bounds.3 = bounds.3.max(i / r.w + 1);
                }
            }
            assert!(bounds.0 >= 10 && bounds.1 >= 2, "clipped at frame {frame}");
            if frame <= 21 || frame >= 238 {
                // The starting disc and the fading dot have the same centre.
                assert_eq!((bounds.0 + bounds.2, bounds.1 + bounds.3), (84, 68));
            }
            if frame == 19 {
                // The full ring stays visible.
                assert_eq!(bounds, (10, 2, 74, 66));
            } else if frame == 37 {
                assert_eq!((bounds.0, bounds.2, bounds.3 - bounds.1), (20, 64, 33));
            }
        }
    }

    #[test]
    fn touch_opens_a_ring_then_returns_to_a_fading_dot() {
        let mut cues = Cues::new();
        let active = Badge::Active;
        render(&mut cues, active, 0.0, 0.0);
        render(&mut cues, active, 0.0, 34.0);
        replay(&mut cues);
        let dot = render(&mut cues, active, 0.0, 0.0);
        assert!(pixel(&dot, 42, 34)[3] > 0.9);
        assert_eq!(pixel(&dot, 52, 34)[3], 0.0);
        let ring = render(&mut cues, active, 0.0, 0.136);
        assert_eq!(pixel(&ring, 42, 34)[3], 0.0);
        assert!(pixel(&ring, 60, 34)[3] > 0.9);
        let peak = render(&mut cues, active, 0.0, 0.26);
        assert!(pixel(&peak, 64, 34)[3] > 0.9);
        let held = render(&mut cues, active, 0.0, 0.204);
        assert_eq!(pixel(&held, 64, 34)[3], 0.0);
        assert_eq!(held.px, render(&mut cues, active, 0.0, HOLD_SECS).px);
        let core = render(&mut cues, active, 0.0, PULL_SECS);
        assert!(pixel(&core, 42, 34)[3] > 0.9);
        assert_eq!(pixel(&core, 52, 34)[3], 0.0);
        let green = pixel(&core, 42, 34)[1];
        for (dt, seconds) in [(5.0, 5.0), (10.0, 15.0), (14.0, 29.0)] {
            let ratio = pixel(&render(&mut cues, active, 0.0, dt), 42, 34)[1] / green;
            assert!(
                (ratio - (1.0 - seconds / 30.0)).abs() < 0.005,
                "{seconds}s: {ratio}"
            );
        }
        let gone = render(&mut cues, active, 0.0, 1.0);
        assert!(gone.px.iter().all(|p| p[3] == 0.0));
        render(&mut cues, Badge::Error, 0.0, 0.0);
        assert!(!cues.badge_replay);
    }

    #[test]
    fn a_press_at_any_moment_never_jumps() {
        let active = Badge::Active;
        // Summed green follows both the drawn area and its brightness, in full-brightness pixels.
        let area = |r: &Raster| r.px.iter().map(|p| p[1] / 245.0).sum::<f32>();
        let dt = 1.0 / 60.0;
        for touched in [false, true] {
            let dimming = [5.0, 15.0, 29.0, 33.0].map(|s| CLOSE_AT + PULL_SECS + s);
            for press in (0..=240).map(|i| i as f32 * dt).chain(dimming) {
                let mut cues = Cues::new();
                render(&mut cues, active, 0.0, 0.0);
                if touched {
                    render(&mut cues, active, 0.0, 34.0);
                    replay(&mut cues);
                }
                let before = render(&mut cues, active, 0.0, press);
                replay(&mut cues);
                let mut last = area(&render(&mut cues, active, 0.0, 0.0));
                let jump = (last - area(&before)).abs();
                // Once it is a dot both showings share the exact same 8 px dot and halo.
                let limit = if press > CLOSE_AT + 1.0 { 5.0 } else { 90.0 };
                assert!(jump < limit, "touched {touched}, press {press}: {jump}");
                for frame in 0..60 {
                    let now = area(&render(&mut cues, active, 0.0, dt));
                    let step = (now - last).abs();
                    assert!(
                        step < 330.0,
                        "touched {touched}, press {press}, frame {frame}: {step}"
                    );
                    last = now;
                }
            }
        }
    }

    #[test]
    fn first_showing_bridges_loading_and_matches_touch_fade() {
        let mut first = Cues::new();
        let loading = render(&mut first, Badge::Loading, 1.0, 0.0);
        let at_zero = render(&mut first, Badge::Active, 0.0, 0.0);
        assert!(
            at_zero.px == loading.px,
            "Loading->Active must continue from the loading ring instead of cutting abruptly"
        );

        let mut touched = Cues::new();
        render(&mut touched, Badge::Active, 0.0, 0.0);
        render(&mut touched, Badge::Active, 0.0, 40.0);
        replay(&mut touched);
        render(&mut touched, Badge::Active, 0.0, 0.0);

        let mut elapsed = 0.0_f32;
        for target in [1.0, 3.0, 4.0, 5.0, 10.0, 20.0, 30.0, 35.0] {
            let dt = target - elapsed;
            elapsed = target;
            let a = render(&mut first, Badge::Active, 0.0, dt);
            let b = render(&mut touched, Badge::Active, 0.0, dt);
            assert!(a.px == b.px, "first and touch differ at {target}s");
        }
    }

    #[test]
    fn egpu_indicator_error_replaces_a_dim_dot_at_full_brightness() {
        let mut cues = Cues::new();
        render(&mut cues, Badge::Active, 0.0, 0.0);
        render(&mut cues, Badge::Active, 0.0, 32.94);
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
        assert!(pixel(&error, 60, 30)[0] > pixel(&error, 60, 30)[1]);
        assert!(pixel(&error, 60, 44)[3] > 0.5);
        assert_eq!(pixel(&error, 57, 30)[3], 0.0);
        assert_eq!(error.px, render(&mut cues, Badge::Error, 0.0, 60.0).px);
        assert_eq!(error.px, render(&mut cues, Badge::Hidden, 0.0, 0.0).px);
        let shrinking = render(&mut cues, Badge::Hidden, 0.0, 0.11);
        assert!(shrinking.px.iter().any(|p| p[3] > 0.0));
        assert_eq!(pixel(&shrinking, 60, 30)[3], 0.0);
        let gone = render(&mut cues, Badge::Hidden, 0.0, 0.11);
        assert!(gone.px.iter().all(|p| p[3] == 0.0));
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Droplet {
    p: f32,
    v: f32,
    bridge: f32,
    hold: f32,
}
impl Droplet {
    pub const CLOSED: Self = Self {
        p: 0.,
        v: 0.,
        bridge: 1.,
        hold: 0.,
    };
    pub fn step(&mut self, elapsed: f32, touch: bool, badge: Option<Badge>) {
        self.hold = if touch {
            HOLD_SECS + GROW_SECS
        } else {
            (self.hold - elapsed).max(0.)
        };
        let open = self.hold > 0. || matches!(badge, Some(Badge::Error | Badge::Loading));
        let goal = if open { 1. } else { 0. };
        let mut left = elapsed.min(0.5);
        while left > 0. {
            let h = left.min(1. / 120.);
            self.v += ((goal - self.p) * 190. - self.v * 18.) * h;
            self.p = (self.p + self.v * h).max(0.);
            if self.p == 0. {
                self.v = self.v.max(0.);
            }
            let (target, rate) = if open && self.p > 0.9 {
                (0., 8.)
            } else {
                (1., 14.)
            };
            self.bridge += (target - self.bridge) * (1. - (-rate * h).exp());
            left -= h;
        }
    }

    fn paint(&self, pen: &mut Pen<'_>, level: u8, elastic: f32, cues: &Cues) -> Result<(), Error> {
        const CX: f32 = 42.;
        const TEAL: Rgb = [34. / BLOOM, 211. / BLOOM, 216. / BLOOM];
        const LIQUID: Rgb = [16. / BLOOM, 41. / BLOOM, 43. / BLOOM];
        let x = lerp(57.05, 91.2, self.p);
        let stretch = (self.v.abs() * 0.035).min(0.18);
        let r = lerp(7.15, 13., ease(self.p * 1.3));
        let k = 25. * self.bridge * (self.p * 6.).min(1.);
        let len = r * stretch;
        let r = r * (1. - stretch * 0.55);
        pen.circle(CX, Y, 25.2, LIQUID, 1.)?;
        if self.p > 0.001 {
            // Sample the smooth union at the neck only. All vertices live on the stack.
            let field = |u: f32, y: f32| {
                let a = ((u - CX).powi(2) + y * y).sqrt() - 25.2;
                let b = ((u - u.clamp(x, x + len)).powi(2) + y * y).sqrt() - r;
                if k < 0.01 {
                    return a.min(b);
                }
                let h = (0.5 + 0.5 * (b - a) / k).clamp(0., 1.);
                lerp(b, a, h) - k * h * (1. - h)
            };
            let mut strip = [pen.pt(CX, Y); 130];
            for (i, pair) in strip.chunks_exact_mut(2).enumerate() {
                let u = lerp(CX, (x + len + r).max(67.2), i as f32 / 64.);
                let (mut lo, mut hi) = (0., 30.);
                for _ in 0..9 {
                    let mid = (lo + hi) * 0.5;
                    if field(u, mid) < 0. {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                pair[0] = pen.pt(u, Y - lo);
                pair[1] = pen.pt(u, Y + lo);
            }
            pen.strip(&strip, LIQUID, 1.)?;
        }
        let open = 0.22 * ease(k / 12.5) * ease(self.p * 3.);
        for i in 0..4 {
            let start = (i as f32 - 1.) * PI / 2. + 0.25;
            let end = start + PI / 2. - 0.5 - if i == 0 { open } else { 0. };
            let start = start + if i == 1 { open } else { 0. };
            let on = i < level;
            let f = (level as f32 - elastic - i as f32).clamp(0., 1.);
            pen.arc(
                CX,
                Y,
                22.,
                2.,
                start,
                end,
                if on {
                    TEAL
                } else {
                    [74. / BLOOM, 93. / BLOOM, 94. / BLOOM]
                },
                if on { 0.7 } else { 0.55 },
            )?;
            if f > 0.02 {
                pen.arc(
                    CX,
                    Y,
                    22.,
                    4.6,
                    start,
                    lerp(start, end, f),
                    TEAL,
                    (f * 5.).min(1.),
                )?;
            }
        }
        pen.text(
            ["", "1", "2", "3", "4"][level as usize],
            super::Font::Pretendard,
            25.,
            CX,
            Y,
            [238. / BLOOM, 248. / BLOOM, 246. / BLOOM],
            1.,
        )?;
        let alpha = if matches!(cues.badge.key, Some(Badge::Error | Badge::Loading)) {
            1.
        } else {
            ease((self.p - 0.45) / 0.4)
        };
        match cues.badge.key.filter(|_| !cues.badge.leaving) {
            Some(Badge::Loading) => {
                pen.arc(x, Y, 6., 2., 0., 2. * PI, ICE, 0.3 * alpha)?;
                pen.arc(
                    x,
                    Y,
                    6.,
                    2.,
                    -PI / 2.,
                    -PI / 2. + 2. * PI * cues.gpu_progress,
                    ICE,
                    alpha,
                )?;
            }
            Some(Badge::Active) => pen.circle(x, Y, 4.6, MINT, alpha)?,
            Some(Badge::Error) => pen.circle(x, Y, 4.6, AMBER, alpha)?,
            _ => pen.arc(
                x,
                Y,
                3.8,
                1.8,
                0.,
                2. * PI,
                [125. / BLOOM, 139. / BLOOM, 139. / BLOOM],
                alpha,
            )?,
        }
        pen.text(
            "eGPU",
            super::Font::Pretendard,
            14.,
            (x + r + 24.).min(129.),
            Y,
            [185. / BLOOM, 201. / BLOOM, 199. / BLOOM],
            ease((self.p - 0.8) / 0.2) * (1. - self.bridge),
        )
    }
}

#[test]
fn hdp_drop_replays_without_a_gpu_and_pins_progress_and_failure() {
    for state in [
        None,
        Some(Badge::Active),
        Some(Badge::Loading),
        Some(Badge::Error),
    ] {
        let mut drop = Droplet::CLOSED;
        for i in 0..=300 {
            drop.step(1. / 60., i == 0, state);
            assert!(drop.p >= 0. && drop.p < 1.1);
            if (36..=214).contains(&i) {
                assert!((drop.p - 1.).abs() < 0.03);
            }
        }
        let pinned = matches!(state, Some(Badge::Error | Badge::Loading));
        assert_eq!(drop.p > 0.99, pinned);
        for _ in 0..60 {
            drop.step(1. / 60., false, None);
        }
        assert!(drop.p < 0.01);
    }
}
