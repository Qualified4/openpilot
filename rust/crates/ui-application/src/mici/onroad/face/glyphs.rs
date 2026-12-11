//! The mockup's fonts for the face: Nunito Black (`NUMF`: digits and Latin labels) and Jua (`KOF`:
//! the Korean captions). The device has neither and the renderer's font set is fixed, so the outlines
//! (`glyph_data.rs`, generated from the OFL fonts for exactly the characters the face uses) are
//! rasterised once into one atlas, uploaded twice: a white coverage mask (tinted per draw) and the
//! mockup's digit top-light / bottom-shade gradient as an overlay.
use super::glyph_data::{Glyph, JUA, NUNITO};

const ATLAS_W: usize = 2048;
const PAD: usize = 4;
const SS: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Face {
    /// Nunito Black at 128 px/em (the face number reaches 124 px).
    Num,
    /// Jua at 64 px/em (captions are 32 px).
    Ko,
}

impl Face {
    fn glyphs(self) -> &'static [Glyph] {
        match self {
            Face::Num => &NUNITO,
            Face::Ko => &JUA,
        }
    }
    pub fn px_per_em(self) -> f32 {
        match self {
            Face::Num => 128.0,
            Face::Ko => 64.0,
        }
    }
    /// Em box kept per cell above / below the baseline.
    fn ascent(self) -> f32 {
        match self {
            Face::Num => 0.9,
            Face::Ko => 0.95,
        }
    }
    fn descent(self) -> f32 {
        match self {
            Face::Num => 0.1,
            Face::Ko => 0.3,
        }
    }
    pub fn cell_height(self) -> f32 {
        ((self.ascent() + self.descent()) * self.px_per_em()).ceil() + 2.0 * PAD as f32
    }
    /// Baseline row inside a cell.
    pub fn baseline(self) -> f32 {
        PAD as f32 + self.ascent() * self.px_per_em()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    /// Advance in em.
    pub advance: f32,
    /// The glyph origin sits this many atlas px right of `x`.
    pub pad: f32,
}

/// Atlas layout: Nunito on the first row(s), then Jua, rows wrapped at `ATLAS_W`.
fn layout(mut visit: impl FnMut(Face, &Glyph, Cell)) -> usize {
    let (mut x, mut y) = (0usize, 0usize);
    for face in [Face::Num, Face::Ko] {
        let h = face.cell_height() as usize;
        if x > 0 {
            x = 0;
            y += Face::Num.cell_height() as usize;
        }
        for glyph in face.glyphs() {
            let w = (f32::from(glyph.1) / 1000.0 * face.px_per_em()).ceil() as usize + 2 * PAD;
            if x + w > ATLAS_W {
                x = 0;
                y += h;
            }
            visit(
                face,
                glyph,
                Cell {
                    x: x as f32,
                    y: y as f32,
                    width: w as f32,
                    advance: f32::from(glyph.1) / 1000.0,
                    pad: PAD as f32,
                },
            );
            x += w;
        }
        y += h;
        x = 0;
    }
    y
}

pub fn find(face: Face, ch: char) -> Option<Cell> {
    let mut out = None;
    layout(|f, g, cell| {
        if out.is_none() && f == face && g.0 == ch {
            out = Some(cell);
        }
    });
    out
}

/// Width in px of `text` at `size`, or `None` when a character is missing from the atlas.
pub fn measure(face: Face, text: &str, size: f32) -> Option<f32> {
    let glyphs = face.glyphs();
    text.chars().try_fold(0.0, |w, ch| {
        glyphs
            .iter()
            .find(|g| g.0 == ch)
            .map(|g| w + f32::from(g.1) / 1000.0 * size)
    })
}

/// Mockup `digit()` gradient over the glyph: white .5 at the cap top (0.74 em above the baseline) →
/// .12 at 40 % → 0 at 60 %, then black → .22 at the baseline. Returns (white?, alpha).
fn shade(t: f32) -> (bool, f32) {
    let t = t.clamp(0.0, 1.0);
    if t < 0.4 {
        (true, 0.5 + (0.12 - 0.5) * t / 0.4)
    } else if t < 0.6 {
        (true, 0.12 * (1.0 - (t - 0.4) / 0.2))
    } else {
        (false, 0.22 * (t - 0.6) / 0.4)
    }
}

/// (width, height, white coverage mask RGBA, gradient overlay RGBA).
pub fn rasterize() -> (usize, usize, Vec<u8>, Vec<u8>) {
    let height = layout(|_, _, _| {});
    let width = ATLAS_W;
    let mut cover = vec![0.0f32; width * height];
    let mut grad = vec![(true, 0.0f32); width * height];
    let sub = 1.0 / SS as f32;
    let mut hits: Vec<(f32, i32)> = Vec::with_capacity(128);
    layout(|face, (_, _, contours), cell| {
        let (ppe, base) = (face.px_per_em(), cell.y + face.baseline());
        let ox = cell.x + cell.pad;
        let (x_end, rows) = ((cell.x + cell.width) as usize, face.cell_height() as usize);
        for sy in 0..rows * SS {
            let py = cell.y + (sy as f32 + 0.5) * sub;
            let fy = (base - py) / ppe * 1000.0;
            hits.clear();
            for contour in contours.iter() {
                let n = contour.len();
                for i in 0..n {
                    let (Some(&(x0, y0)), Some(&(x1, y1))) =
                        (contour.get(i), contour.get((i + 1) % n))
                    else {
                        continue;
                    };
                    let (y0f, y1f) = (f32::from(y0), f32::from(y1));
                    if (y0f <= fy && y1f > fy) || (y1f <= fy && y0f > fy) {
                        let k = (fy - y0f) / (y1f - y0f);
                        let x = f32::from(x0) + k * (f32::from(x1) - f32::from(x0));
                        hits.push((ox + x / 1000.0 * ppe, if y1f > y0f { 1 } else { -1 }));
                    }
                }
            }
            hits.sort_by(|a, b| a.0.total_cmp(&b.0));
            let row = cell.y as usize + sy / SS;
            let mut wind = 0;
            for pair in hits.windows(2) {
                let [(xa, d), (xb, _)] = pair else { continue };
                let (xa, xb) = (*xa, *xb);
                wind += d;
                if wind == 0 || xb <= xa {
                    continue;
                }
                let (c0, c1) = (
                    xa.floor().max(0.0) as usize,
                    (xb.ceil() as usize).min(x_end),
                );
                for col in c0..c1 {
                    let (lo, hi) = (xa.max(col as f32), xb.min(col as f32 + 1.0));
                    if hi > lo {
                        if let Some(px) = cover.get_mut(row * width + col) {
                            *px += (hi - lo) * sub;
                        }
                    }
                }
            }
        }
        if face == Face::Num {
            for r in 0..rows {
                let row = cell.y as usize + r;
                let t = (row as f32 + 0.5 - (base - 0.74 * ppe)) / (0.74 * ppe);
                for col in cell.x as usize..x_end {
                    if let Some(g) = grad.get_mut(row * width + col) {
                        *g = shade(t);
                    }
                }
            }
        }
    });
    let mut mask = vec![255u8; width * height * 4];
    let mut over = vec![0u8; width * height * 4];
    for (i, (c, (white, a))) in cover.iter().zip(grad.iter()).enumerate() {
        let c = c.clamp(0.0, 1.0);
        if let Some(alpha) = mask.get_mut(i * 4 + 3) {
            *alpha = (c * 255.0).round() as u8;
        }
        if let Some(px) = over.get_mut(i * 4..i * 4 + 4) {
            let v = if *white { 255 } else { 0 };
            px.copy_from_slice(&[v, v, v, (c * a * 255.0).round() as u8]);
        }
    }
    (width, height, mask, over)
}
