//! The device's `Draw` over the face's software canvases, so `FaceView` runs here as it does there.
use openpilot_mici_face::{
    canvas::{self, Error as Failed},
    raster::Raster as Software,
};
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, Ring, RoundedOutline, TextDraw, TextureResource},
    geometry::{Point, Rect},
    text::{Font, Measure},
    Error,
};
use std::ops::{Deref, DerefMut};

pub struct Host<D> {
    pub canvas: D,
    points: Vec<canvas::Point>,
}
pub type Raster = Host<Software>;

impl Raster {
    pub fn new(w: usize, h: usize) -> Self {
        Host::over(Software::new(w, h))
    }
}
impl<D> Host<D> {
    pub fn over(canvas: D) -> Self {
        Self {
            canvas,
            points: Vec::new(),
        }
    }
    fn load(&mut self, points: &[Point]) {
        self.points.clear();
        self.points.extend(points.iter().map(|&p| point(p)));
    }
}
impl<D> Deref for Host<D> {
    type Target = D;
    fn deref(&self) -> &D {
        &self.canvas
    }
}
impl<D> DerefMut for Host<D> {
    fn deref_mut(&mut self) -> &mut D {
        &mut self.canvas
    }
}

fn point(p: Point) -> canvas::Point {
    canvas::Point { x: p.x, y: p.y }
}
fn rect(r: Rect) -> canvas::Rect {
    canvas::Rect {
        x: r.x,
        y: r.y,
        width: r.width,
        height: r.height,
    }
}
fn font(font: Font) -> canvas::Font {
    match font {
        Font::Pretendard => canvas::Font::Pretendard,
        Font::PretendardRaw => canvas::Font::PretendardRaw,
        _ => canvas::Font::Bold,
    }
}
fn back(Failed::Contract(message): Failed) -> Error {
    Error::Contract(message)
}

struct Texture(Box<dyn canvas::TextureResource>);
impl TextureResource for Texture {
    fn id(&self) -> u32 {
        self.0.id()
    }
    fn dimensions(&self) -> (i32, i32) {
        self.0.dimensions()
    }
}

impl<D: canvas::Draw> Measure for Host<D> {
    fn measure(&self, face: Font, text: &str, size: f32, spacing: f32) -> Point {
        let canvas::Point { x, y } = self.canvas.measure(font(face), text, size, spacing);
        Point { x, y }
    }
}
impl<D: canvas::Draw> Draw for Host<D> {
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        let text = canvas::TextDraw {
            font: font(text.font),
            text: text.text,
            position: point(text.position),
            size: text.size,
            spacing: text.spacing,
            color: text.color,
        };
        self.canvas.text(text).map_err(back)
    }
    fn rounded(&mut self, at: Rect, roundness: f32, color: u32) -> Result<(), Error> {
        self.canvas
            .rounded(rect(at), roundness, color)
            .map_err(back)
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        Err(Error::Contract("the face draws no plain border"))
    }
    fn rounded_outline(&mut self, at: Rect, style: RoundedOutline) -> Result<(), Error> {
        let style = canvas::RoundedOutline {
            roundness: style.roundness,
            segments: style.segments,
            thickness: style.thickness,
            color: style.color,
        };
        self.canvas.rounded_outline(rect(at), style).map_err(back)
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        Err(Error::Contract("camera texture is not part of the face"))
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
        Err(Error::Contract("the face does not clip"))
    }
    fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error> {
        self.canvas
            .circle(point(center), radius, color)
            .map_err(back)
    }
    fn line(&mut self, a: Point, b: Point, thick: f32, color: u32) -> Result<(), Error> {
        self.canvas
            .line(point(a), point(b), thick, color)
            .map_err(back)
    }
    fn ring(&mut self, ring: Ring) -> Result<(), Error> {
        let ring = canvas::Ring {
            center: point(ring.center),
            inner: ring.inner,
            outer: ring.outer,
            start: ring.start,
            end: ring.end,
            segments: ring.segments,
            color: ring.color,
        };
        self.canvas.ring(ring).map_err(back)
    }
    fn triangle_strip(&mut self, points: &[Point], color: u32) -> Result<(), Error> {
        self.load(points);
        self.canvas
            .triangle_strip(&self.points, color)
            .map_err(back)
    }
    fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
        self.load(points);
        self.canvas
            .colored_triangles(&self.points, colors)
            .map_err(back)
    }
    fn upload_pixels(
        &mut self,
        pixels: PixelBuffer<'_>,
    ) -> Result<Box<dyn TextureResource>, Error> {
        let pixels = canvas::PixelBuffer {
            dimensions: pixels.dimensions,
            rgba: pixels.rgba,
        };
        let texture = self.canvas.upload_pixels(pixels).map_err(back)?;
        Ok(Box::new(Texture(texture)))
    }
    fn image(&mut self, image: ImageDraw) -> Result<(), Error> {
        let image = canvas::ImageDraw {
            id: image.id,
            source: rect(image.source),
            destination: rect(image.destination),
            origin: point(image.origin),
            rotation: image.rotation,
            tint: image.tint,
        };
        self.canvas.image(image).map_err(back)
    }
}

/// The adapter to the device's renderer changes no pixel and passes the renderer's own error on.
#[test]
fn the_device_canvas_draws_what_the_face_draws() {
    use super::{driving, FaceView, H, W};
    use openpilot_mici_face::FacePlayer;
    let size = Rect {
        x: 3.0,
        y: 5.0,
        width: W,
        height: H,
    };
    let (mut view, mut player) = (FaceView::new(), FacePlayer::new());
    let (w, h) = (W as usize, H as usize);
    let (mut a, mut b) = (Raster::new(w, h), Software::new(w, h));
    for i in 0..160 {
        let now = 100.0 + f64::from(i) * 0.05;
        let calls = view
            .render_signals(driving(), size, now, &mut a)
            .expect("view");
        player.step_at(now, &driving());
        assert_eq!(player.render(&mut b, rect(size), false), Ok(calls));
        assert!(a.px == b.px, "frame {i}");
    }

    struct Broken;
    impl Measure for Broken {
        fn measure(&self, _: Font, _: &str, _: f32, _: f32) -> Point {
            Point::default()
        }
    }
    impl Draw for Broken {
        fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
            Ok(())
        }
        fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Err(Error::Integer)
        }
        fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
            Ok(())
        }
        fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
            Ok(())
        }
    }
    let failed = view.render_signals(driving(), size, 200.0, &mut Broken);
    assert!(matches!(failed, Err(Error::Integer)), "{failed:?}");
}
