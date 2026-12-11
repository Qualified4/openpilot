//! 01F yoke: the traced span data (`yoke_data.rs`, generated from the approved mockup, never re-drawn)
//! rasterised once into a white RGBA mask, uploaded as one texture and tinted per frame.
use super::yoke_data::{FILL, OUTLINE};

/// Texture pixels per yoke unit (the yoke is drawn at R = 64 logical px, so this is 2× supersampling).
pub const PX_PER_UNIT: f32 = 128.0;
/// Half extents in yoke units (spans reach x ±1.018, y −0.582…+0.590).
/// 133 / 128: an integer pixel centre keeps the mirrored halves pixel-exact.
const HALF_W: f32 = 133.0 / 128.0;
const TOP: f32 = -0.6;
const BOTTOM: f32 = 0.6;
/// Fraction of the texture height where the yoke's y = 0 sits (rotation / placement origin).
pub const CENTER_Y: f32 = -TOP / (BOTTOM - TOP);
pub const WIDTH: usize = (2.0 * HALF_W * PX_PER_UNIT) as usize;
pub const HEIGHT: usize = ((BOTTOM - TOP) * PX_PER_UNIT) as usize;
/// Span row height in yoke units (mockup `p.rect(x0, y, x1 - x0, .0045)`).
const ROW: f32 = 0.0045;
/// The body between outline and windows is a soft tint of the line colour (mockup `globalAlpha *= .32`).
const FILL_ALPHA: u8 = 82;

/// White RGBA mask of the 01F yoke: outline opaque, body at 32 %.
pub fn rasterize() -> Vec<u8> {
    let mut alpha = vec![0u8; WIDTH * HEIGHT];
    let mut paint = |spans: &[(i16, i16, i16)], value: u8| {
        for &(x0, x1, y) in spans {
            let (x0, x1, y) = (
                f32::from(x0) / 1000.0,
                f32::from(x1) / 1000.0,
                f32::from(y) / 1000.0,
            );
            let r0 = ((y - TOP) * PX_PER_UNIT).floor().max(0.0) as usize;
            let r1 = (((y + ROW) - TOP) * PX_PER_UNIT).ceil().max(0.0) as usize;
            for (lo, hi) in [(x0, x1), (-x1, -x0)] {
                let c0 = ((lo + HALF_W) * PX_PER_UNIT).floor().max(0.0) as usize;
                let c1 = ((hi + HALF_W) * PX_PER_UNIT).ceil().max(0.0) as usize;
                for row in r0..r1.min(HEIGHT) {
                    for col in c0..c1.min(WIDTH) {
                        if let Some(px) = alpha.get_mut(row * WIDTH + col) {
                            *px = (*px).max(value);
                        }
                    }
                }
            }
        }
    };
    paint(&FILL, FILL_ALPHA);
    paint(&OUTLINE, 255);
    let mut rgba = vec![255u8; WIDTH * HEIGHT * 4];
    for (px, a) in rgba.chunks_exact_mut(4).zip(alpha) {
        if let Some(slot) = px.get_mut(3) {
            *slot = a;
        }
    }
    rgba
}
