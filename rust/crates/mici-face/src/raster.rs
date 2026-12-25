//! Software rasteriser implementing `Draw`, plus a minimal PNG writer (flate2 + CRC32).
//! Text has no font here: each glyph is drawn as a tinted cell so layout and overlap stay visible.
use crate::canvas::{
    Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Rect, Ring, RoundedOutline,
    TextDraw, TextureResource,
};

pub struct Texture {
    id: u32,
    w: i32,
    h: i32,
}
impl TextureResource for Texture {
    fn id(&self) -> u32 {
        self.id
    }
    fn dimensions(&self) -> (i32, i32) {
        (self.w, self.h)
    }
}

pub struct Raster {
    pub w: usize,
    pub h: usize,
    /// Colour 0..=255 premultiplied by the alpha 0..=1 in the last place.
    pub px: Vec<[f32; 4]>,
    textures: Vec<(usize, usize, Vec<u8>)>,
    pub calls: usize,
    pub texts: Vec<String>,
    pub font_trace: Option<Vec<(String, Font)>>,
    pub image_trace: Option<Vec<(Rect, Rect)>>,
}

fn unpack(c: u32) -> [f32; 4] {
    let b = c.to_le_bytes();
    [
        f32::from(b[0]),
        f32::from(b[1]),
        f32::from(b[2]),
        f32::from(b[3]) / 255.0,
    ]
}

fn char_width(ch: char, size: f32) -> f32 {
    if ch.is_ascii() {
        size * 0.58
    } else {
        size * 0.95
    }
}

impl Raster {
    pub fn new(w: usize, h: usize) -> Self {
        Self {
            w,
            h,
            px: vec![[0.0, 0.0, 0.0, 1.0]; w * h],
            textures: Vec::new(),
            calls: 0,
            texts: Vec::new(),
            font_trace: None,
            image_trace: None,
        }
    }
    /// Nothing drawn yet: every pixel has alpha 0.
    pub fn transparent(w: usize, h: usize) -> Self {
        Self {
            px: vec![[0.0; 4]; w * h],
            ..Self::new(w, h)
        }
    }
    fn blend(&mut self, x: i64, y: i64, c: [f32; 4]) {
        if x < 0 || y < 0 || x >= self.w as i64 || y >= self.h as i64 || c[3] <= 0.0 {
            return;
        }
        let p = &mut self.px[y as usize * self.w + x as usize];
        let a = c[3].min(1.0);
        for i in 0..3 {
            p[i] = p[i] * (1.0 - a) + c[i] * a;
        }
        p[3] += a * (1.0 - p[3]);
    }
    fn fill<F: Fn(f32, f32) -> bool>(
        &mut self,
        bbox: (f32, f32, f32, f32),
        c: [f32; 4],
        inside: F,
    ) {
        let x0 = bbox.0.floor().max(0.0) as i64;
        let y0 = bbox.1.floor().max(0.0) as i64;
        let x1 = bbox.2.ceil().min(self.w as f32) as i64;
        let y1 = bbox.3.ceil().min(self.h as f32) as i64;
        for y in y0..y1 {
            for x in x0..x1 {
                if inside(x as f32 + 0.5, y as f32 + 0.5) {
                    self.blend(x, y, c);
                }
            }
        }
    }
    /// Gouraud-shaded triangle with top-left fill rule so shared edges never double-blend.
    fn colored_triangle(
        &mut self,
        a: Point,
        mut b: Point,
        mut c: Point,
        ca: [f32; 4],
        mut cb: [f32; 4],
        mut cc: [f32; 4],
    ) {
        let edge =
            |p: Point, q: Point, x: f32, y: f32| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
        let mut area = edge(a, b, c.x, c.y);
        if area.abs() < 1e-6 {
            return;
        }
        if area < 0.0 {
            std::mem::swap(&mut b, &mut c);
            std::mem::swap(&mut cb, &mut cc);
            area = -area;
        }
        let inv_area = 1.0 / area;
        let is_top_left = |p: Point, q: Point| {
            let dy = q.y - p.y;
            let dx = q.x - p.x;
            dy < 0.0 || (dy == 0.0 && dx > 0.0)
        };
        let tl0 = is_top_left(b, c);
        let tl1 = is_top_left(c, a);
        let tl2 = is_top_left(a, b);
        let x0 = a.x.min(b.x).min(c.x).floor().max(0.0) as i64;
        let y0 = a.y.min(b.y).min(c.y).floor().max(0.0) as i64;
        let x1 = a.x.max(b.x).max(c.x).ceil().min(self.w as f32) as i64;
        let y1 = a.y.max(b.y).max(c.y).ceil().min(self.h as f32) as i64;
        for y in y0..y1 {
            let py = y as f32 + 0.5;
            for x in x0..x1 {
                let px = x as f32 + 0.5;
                let e0 = edge(b, c, px, py);
                let e1 = edge(c, a, px, py);
                let e2 = edge(a, b, px, py);
                let in0 = if tl0 { e0 >= 0.0 } else { e0 > 0.0 };
                let in1 = if tl1 { e1 >= 0.0 } else { e1 > 0.0 };
                let in2 = if tl2 { e2 >= 0.0 } else { e2 > 0.0 };
                if in0 && in1 && in2 {
                    let w0 = e0 * inv_area;
                    let w1 = e1 * inv_area;
                    let w2 = e2 * inv_area;
                    let col = [
                        w0 * ca[0] + w1 * cb[0] + w2 * cc[0],
                        w0 * ca[1] + w1 * cb[1] + w2 * cc[1],
                        w0 * ca[2] + w1 * cb[2] + w2 * cc[2],
                        w0 * ca[3] + w1 * cb[3] + w2 * cc[3],
                    ];
                    self.blend(x, y, col);
                }
            }
        }
    }
    fn triangle(&mut self, a: Point, b: Point, c: Point, color: [f32; 4]) {
        let bbox = (
            a.x.min(b.x).min(c.x),
            a.y.min(b.y).min(c.y),
            a.x.max(b.x).max(c.x),
            a.y.max(b.y).max(c.y),
        );
        let edge =
            |p: Point, q: Point, x: f32, y: f32| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
        self.fill(bbox, color, |x, y| {
            let (e0, e1, e2) = (edge(a, b, x, y), edge(b, c, x, y), edge(c, a, x, y));
            (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0)
        });
    }
    fn in_rrect(r: Rect, rad: f32, x: f32, y: f32) -> bool {
        if x < r.x || y < r.y || x > r.x + r.width || y > r.y + r.height {
            return false;
        }
        let rad = rad.min(r.width / 2.0).min(r.height / 2.0);
        let cx = x.max(r.x + rad).min(r.x + r.width - rad);
        let cy = y.max(r.y + rad).min(r.y + r.height - rad);
        (x - cx).powi(2) + (y - cy).powi(2) <= rad * rad
    }
    /// 2×2 box downsample.
    pub fn downsample(&self) -> Raster {
        let (w, h) = (self.w / 2, self.h / 2);
        let mut out = Raster::new(w, h);
        for y in 0..h {
            for x in 0..w {
                let mut acc = [0.0; 4];
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let p = self.px[(2 * y + dy) * self.w + 2 * x + dx];
                    for i in 0..4 {
                        acc[i] += p[i] / 4.0;
                    }
                }
                out.px[y * w + x] = acc;
            }
        }
        out
    }
    pub fn png(&self) -> Vec<u8> {
        use std::io::Write;
        fn crc32(data: &[u8]) -> u32 {
            let mut crc = 0xFFFF_FFFFu32;
            for &b in data {
                crc ^= u32::from(b);
                for _ in 0..8 {
                    crc = if crc & 1 != 0 {
                        (crc >> 1) ^ 0xEDB8_8320
                    } else {
                        crc >> 1
                    };
                }
            }
            !crc
        }
        let mut raw = Vec::with_capacity((self.w * 3 + 1) * self.h);
        for y in 0..self.h {
            raw.push(0);
            for x in 0..self.w {
                let p = self.px[y * self.w + x];
                raw.extend(p[..3].iter().map(|v| v.round().clamp(0.0, 255.0) as u8));
            }
        }
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        z.write_all(&raw).expect("zlib");
        let data = z.finish().expect("zlib");
        let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
        let mut chunk = |kind: &[u8; 4], body: &[u8]| {
            out.extend((body.len() as u32).to_be_bytes());
            let mut c = kind.to_vec();
            c.extend(body);
            out.extend(&c);
            out.extend(crc32(&c).to_be_bytes());
        };
        let mut ihdr = Vec::new();
        ihdr.extend((self.w as u32).to_be_bytes());
        ihdr.extend((self.h as u32).to_be_bytes());
        ihdr.extend([8, 2, 0, 0, 0]);
        chunk(b"IHDR", &ihdr);
        chunk(b"IDAT", &data);
        chunk(b"IEND", &[]);
        out
    }
}

impl Measure for Raster {
    fn measure(&self, _font: Font, text: &str, size: f32, _spacing: f32) -> Point {
        Point {
            x: text.chars().map(|ch| char_width(ch, size)).sum(),
            y: size,
        }
    }
}

impl Draw for Raster {
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        self.calls += 1;
        self.texts.push(text.text.to_owned());
        if let Some(trace) = &mut self.font_trace {
            trace.push((text.text.to_owned(), text.font));
        }
        let c = unpack(text.color);
        let mut x = text.position.x;
        for ch in text.text.chars() {
            let w = char_width(ch, text.size);
            if !ch.is_whitespace() && ch != '·' {
                let r = Rect {
                    x: x + w * 0.08,
                    y: text.position.y + text.size * 0.18,
                    width: w * 0.84,
                    height: text.size * 0.68,
                };
                let rad = r.width.min(r.height) * 0.25;
                self.fill(
                    (r.x, r.y, r.x + r.width, r.y + r.height),
                    [c[0], c[1], c[2], c[3] * 0.85],
                    |px, py| Self::in_rrect(r, rad, px, py),
                );
            }
            x += w;
        }
        Ok(())
    }
    fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error> {
        self.calls += 1;
        let rad = roundness.clamp(0.0, 1.0) * rect.width.min(rect.height) / 2.0;
        self.fill(
            (rect.x, rect.y, rect.x + rect.width, rect.y + rect.height),
            unpack(color),
            |x, y| Self::in_rrect(rect, rad, x, y),
        );
        Ok(())
    }
    fn rounded_outline(&mut self, rect: Rect, style: RoundedOutline) -> Result<(), Error> {
        self.calls += 1;
        let t = style.thickness / 2.0;
        let rad = style.roundness.clamp(0.0, 1.0) * rect.width.min(rect.height) / 2.0;
        let outer = Rect {
            x: rect.x - t,
            y: rect.y - t,
            width: rect.width + 2.0 * t,
            height: rect.height + 2.0 * t,
        };
        let inner = Rect {
            x: rect.x + t,
            y: rect.y + t,
            width: rect.width - 2.0 * t,
            height: rect.height - 2.0 * t,
        };
        self.fill(
            (
                outer.x,
                outer.y,
                outer.x + outer.width,
                outer.y + outer.height,
            ),
            unpack(style.color),
            |x, y| {
                Self::in_rrect(outer, rad + t, x, y)
                    && !Self::in_rrect(inner, (rad - t).max(0.0), x, y)
            },
        );
        Ok(())
    }
    fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error> {
        self.calls += 1;
        self.fill(
            (
                center.x - radius,
                center.y - radius,
                center.x + radius,
                center.y + radius,
            ),
            unpack(color),
            |x, y| (x - center.x).powi(2) + (y - center.y).powi(2) <= radius * radius,
        );
        Ok(())
    }
    fn line(&mut self, a: Point, b: Point, thick: f32, color: u32) -> Result<(), Error> {
        self.calls += 1;
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let (nx, ny) = (-dy / len * thick / 2.0, dx / len * thick / 2.0);
        let p = |x: f32, y: f32| Point { x, y };
        let c = unpack(color);
        let quad = [
            p(a.x + nx, a.y + ny),
            p(a.x - nx, a.y - ny),
            p(b.x + nx, b.y + ny),
            p(b.x - nx, b.y - ny),
        ];
        self.triangle(quad[0], quad[1], quad[2], c);
        self.triangle(quad[1], quad[3], quad[2], c);
        Ok(())
    }
    fn ring(&mut self, ring: Ring) -> Result<(), Error> {
        self.calls += 1;
        let (s, e) = (ring.start.min(ring.end), ring.start.max(ring.end));
        let full = e - s >= 359.9;
        let c = ring.center;
        self.fill(
            (
                c.x - ring.outer,
                c.y - ring.outer,
                c.x + ring.outer,
                c.y + ring.outer,
            ),
            unpack(ring.color),
            |x, y| {
                let d = ((x - c.x).powi(2) + (y - c.y).powi(2)).sqrt();
                if d < ring.inner || d > ring.outer {
                    return false;
                }
                if full {
                    return true;
                }
                let ang = (y - c.y).atan2(x - c.x).to_degrees();
                (-2..=2).any(|k| {
                    let a = ang + 360.0 * k as f32;
                    a >= s && a <= e
                })
            },
        );
        Ok(())
    }
    fn triangle_strip(&mut self, points: &[Point], color: u32) -> Result<(), Error> {
        self.calls += 1;
        let c = unpack(color);
        for i in 2..points.len() {
            self.triangle(points[i - 2], points[i - 1], points[i], c);
        }
        Ok(())
    }
    fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
        self.calls += 1;
        for (tri, cols) in points.chunks_exact(3).zip(colors.chunks_exact(3)) {
            if let ([a, b, d], [ca, cb, cd]) = (tri, cols) {
                self.colored_triangle(*a, *b, *d, unpack(*ca), unpack(*cb), unpack(*cd));
            }
        }
        Ok(())
    }
    fn upload_pixels(
        &mut self,
        pixels: PixelBuffer<'_>,
    ) -> Result<Box<dyn TextureResource>, Error> {
        let (w, h) = pixels.dimensions;
        self.textures
            .push((w as usize, h as usize, pixels.rgba.to_vec()));
        Ok(Box::new(Texture {
            id: self.textures.len() as u32,
            w,
            h,
        }))
    }
    fn image(&mut self, image: ImageDraw) -> Result<(), Error> {
        self.calls += 1;
        let Some((tw, th, data)) = self.textures.get(image.id as usize - 1).cloned() else {
            return Err(Error::Contract("unknown texture"));
        };
        if let Some(trace) = &mut self.image_trace {
            trace.push((image.source, image.destination));
        }
        let tint = unpack(image.tint);
        let d = image.destination;
        let (sin, cos) = image.rotation.to_radians().sin_cos();
        let reach = d.width.hypot(d.height);
        self.fill(
            (d.x - reach, d.y - reach, d.x + reach, d.y + reach),
            [0.0; 4],
            |_, _| false,
        );
        let x0 = (d.x - reach).floor().max(0.0) as i64;
        let y0 = (d.y - reach).floor().max(0.0) as i64;
        let x1 = (d.x + reach).ceil().min(self.w as f32) as i64;
        let y1 = (d.y + reach).ceil().min(self.h as f32) as i64;
        for y in y0..y1 {
            for x in x0..x1 {
                let (rx, ry) = (x as f32 + 0.5 - d.x, y as f32 + 0.5 - d.y);
                let (ux, uy) = (
                    rx * cos + ry * sin + image.origin.x,
                    -rx * sin + ry * cos + image.origin.y,
                );
                if ux < 0.0 || uy < 0.0 || ux >= d.width || uy >= d.height {
                    continue;
                }
                let sx = (image.source.x + ux / d.width * image.source.width) as usize;
                let sy = (image.source.y + uy / d.height * image.source.height) as usize;
                if sx >= tw || sy >= th {
                    continue;
                }
                let i = (sy * tw + sx) * 4;
                let a = f32::from(data[i + 3]) / 255.0 * tint[3];
                let c = [
                    f32::from(data[i]) / 255.0 * tint[0],
                    f32::from(data[i + 1]) / 255.0 * tint[1],
                    f32::from(data[i + 2]) / 255.0 * tint[2],
                    a,
                ];
                self.blend(x, y, c);
            }
        }
        Ok(())
    }
}
