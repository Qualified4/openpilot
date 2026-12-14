//! Vertex-coloured triangles as pixels. Canvas2D has no such fill, and one path per triangle would
//! leave a seam along every shared edge.
use openpilot_mici_face::canvas::Point;

/// Samples per pixel and axis.
const SS: usize = 2;

#[derive(Default)]
pub struct Mesh {
    /// Premultiplied colour and alpha, 0..=1, one per sample.
    samples: Vec<[f32; 4]>,
    /// Straight RGBA for `ImageData`.
    pub rgba: Vec<u8>,
    pub x: i32,
    pub y: i32,
    pub width: usize,
    pub height: usize,
}

fn edge(a: Point, b: Point, x: f32, y: f32) -> f32 {
    (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x)
}
/// A sample on a shared edge belongs to exactly one of the two triangles.
fn owns(a: Point, b: Point) -> bool {
    a.y > b.y || (a.y == b.y && a.x < b.x)
}

impl Mesh {
    /// Returns false when nothing lies within `limit` (canvas width and height).
    pub fn fill(&mut self, points: &[Point], colors: &[u32], limit: (f32, f32)) -> bool {
        let (mut x0, mut y0, mut x1, mut y1) = (limit.0, limit.1, 0.0_f32, 0.0_f32);
        for p in points {
            if !p.x.is_finite() || !p.y.is_finite() {
                return false;
            }
            (x0, y0) = (x0.min(p.x), y0.min(p.y));
            (x1, y1) = (x1.max(p.x), y1.max(p.y));
        }
        let (x0, y0) = (x0.max(0.0).floor(), y0.max(0.0).floor());
        let (x1, y1) = (x1.min(limit.0).ceil(), y1.min(limit.1).ceil());
        if x1 <= x0 || y1 <= y0 {
            return false;
        }
        (self.x, self.y) = (x0 as i32, y0 as i32);
        (self.width, self.height) = ((x1 - x0) as usize, (y1 - y0) as usize);
        let (w, h) = (self.width * SS, self.height * SS);
        self.samples.clear();
        self.samples.resize(w * h, [0.0; 4]);
        let place = |p: Point| Point {
            x: (p.x - x0) * SS as f32,
            y: (p.y - y0) * SS as f32,
        };
        for (tri, tint) in points.chunks_exact(3).zip(colors.chunks_exact(3)) {
            let mut t = [place(tri[0]), place(tri[1]), place(tri[2])];
            let mut c = [tint[0], tint[1], tint[2]].map(|c| c.to_le_bytes().map(f32::from));
            let mut area = edge(t[0], t[1], t[2].x, t[2].y);
            if area == 0.0 {
                continue;
            }
            if area < 0.0 {
                t.swap(1, 2);
                c.swap(1, 2);
                area = -area;
            }
            let own = [owns(t[1], t[2]), owns(t[2], t[0]), owns(t[0], t[1])];
            let span = |get: fn(Point) -> f32, size: usize| {
                let (a, b, c) = (get(t[0]), get(t[1]), get(t[2]));
                let lo = a.min(b).min(c).floor().max(0.0) as usize;
                let hi = a.max(b).max(c).ceil().max(0.0) as usize;
                lo..hi.min(size)
            };
            for y in span(|p| p.y, h) {
                for x in span(|p| p.x, w) {
                    let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                    let e = [
                        edge(t[1], t[2], px, py),
                        edge(t[2], t[0], px, py),
                        edge(t[0], t[1], px, py),
                    ];
                    if (0..3).any(|i| e[i] < 0.0 || (e[i] == 0.0 && !own[i])) {
                        continue;
                    }
                    let at = |i: usize| {
                        (c[0][i] * e[0] + c[1][i] * e[1] + c[2][i] * e[2]) / (area * 255.0)
                    };
                    let a = at(3);
                    let sample = &mut self.samples[y * w + x];
                    for (i, v) in sample.iter_mut().enumerate() {
                        *v = *v * (1.0 - a) + if i < 3 { at(i) * a } else { a };
                    }
                }
            }
        }
        self.rgba.clear();
        for y in 0..self.height {
            for x in 0..self.width {
                let mut sum = [0.0_f32; 4];
                for i in 0..SS * SS {
                    let sample = self.samples[(y * SS + i / SS) * w + x * SS + i % SS];
                    for (s, v) in sum.iter_mut().zip(sample) {
                        *s += v;
                    }
                }
                let a = sum[3].max(1e-6);
                let byte = |v: f32| (v * 255.0).round().clamp(0.0, 255.0) as u8;
                self.rgba.extend([
                    byte(sum[0] / a),
                    byte(sum[1] / a),
                    byte(sum[2] / a),
                    byte(sum[3] / (SS * SS) as f32),
                ]);
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f32, y: f32) -> Point {
        Point { x, y }
    }

    #[test]
    fn a_shared_edge_is_covered_once_and_colours_blend_between_corners() {
        let half = u32::from_le_bytes([255, 0, 0, 128]);
        let square = [
            p(1., 1.),
            p(5., 1.),
            p(5., 5.),
            p(1., 1.),
            p(5., 5.),
            p(1., 5.),
        ];
        let mut mesh = Mesh::default();
        assert!(mesh.fill(&square, &[half; 6], (8., 8.)));
        assert_eq!((mesh.x, mesh.y, mesh.width, mesh.height), (1, 1, 4, 4));
        assert!(mesh.rgba.chunks(4).all(|px| px == [255, 0, 0, 128]));

        let (clear, white) = (u32::from_le_bytes([255, 255, 255, 0]), u32::MAX);
        let fade = [clear, white, white, clear, white, clear];
        assert!(mesh.fill(&square, &fade, (8., 8.)));
        let row: Vec<u8> = mesh.rgba.chunks(4).take(4).map(|px| px[3]).collect();
        assert_eq!(row, [32, 96, 159, 223]);
        assert!(mesh.rgba.chunks(4).all(|px| px[..3] == [255; 3]));
    }

    #[test]
    fn nothing_visible_draws_nothing() {
        let mut mesh = Mesh::default();
        let off = [p(-9., -9.), p(-1., -9.), p(-1., -1.)];
        assert!(!mesh.fill(&off, &[u32::MAX; 3], (8., 8.)));
        assert!(!mesh.fill(&[p(f32::NAN, 0.); 3], &[u32::MAX; 3], (8., 8.)));
    }
}
