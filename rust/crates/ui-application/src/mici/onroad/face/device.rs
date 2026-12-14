//! The face's canvas on the device's renderer.
use openpilot_mici_face::canvas::{self, Error as Failed, Font as FaceFont};
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, Ring, RoundedOutline, TextDraw, TextureResource},
    geometry::{Point, Rect},
    text::Font,
    Error,
};

/// Kept between frames: the point buffer, so a frame allocates nothing, and the renderer's own error.
#[derive(Default)]
pub struct Scratch {
    points: Vec<Point>,
    failed: Option<Error>,
}
impl Scratch {
    /// The renderer's error behind the one the face passed on.
    pub fn error(&mut self, error: Failed) -> Error {
        let Failed::Contract(message) = error;
        self.failed.take().unwrap_or(Error::Contract(message))
    }
}

pub struct Device<'a> {
    draw: &'a mut dyn Draw,
    scratch: &'a mut Scratch,
}

struct Texture(Box<dyn TextureResource>);
impl canvas::TextureResource for Texture {
    fn id(&self) -> u32 {
        self.0.id()
    }
    fn dimensions(&self) -> (i32, i32) {
        self.0.dimensions()
    }
}

fn point(p: canvas::Point) -> Point {
    Point { x: p.x, y: p.y }
}
fn rect(r: canvas::Rect) -> Rect {
    Rect {
        x: r.x,
        y: r.y,
        width: r.width,
        height: r.height,
    }
}
fn font(font: FaceFont) -> Font {
    match font {
        FaceFont::Bold => Font::Bold,
        FaceFont::Pretendard => Font::Pretendard,
        FaceFont::PretendardRaw => Font::PretendardRaw,
    }
}

impl<'a> Device<'a> {
    pub fn new(draw: &'a mut dyn Draw, scratch: &'a mut Scratch) -> Self {
        Self { draw, scratch }
    }
    fn keep<T>(&mut self, result: Result<T, Error>) -> Result<T, Failed> {
        result.map_err(|error| {
            self.scratch.failed = Some(error);
            Failed::Contract("renderer")
        })
    }
    fn load(&mut self, points: &[canvas::Point]) {
        self.scratch.points.clear();
        self.scratch
            .points
            .extend(points.iter().copied().map(point));
    }
}

impl canvas::Measure for Device<'_> {
    fn measure(&self, face: FaceFont, text: &str, size: f32, spacing: f32) -> canvas::Point {
        let Point { x, y } = self.draw.measure(font(face), text, size, spacing);
        canvas::Point { x, y }
    }
}

impl canvas::Draw for Device<'_> {
    fn text(&mut self, text: canvas::TextDraw<'_>) -> Result<(), Failed> {
        let drawn = self.draw.text(TextDraw {
            font: font(text.font),
            text: text.text,
            position: point(text.position),
            size: text.size,
            spacing: text.spacing,
            color: text.color,
        });
        self.keep(drawn)
    }
    fn rounded(&mut self, at: canvas::Rect, roundness: f32, color: u32) -> Result<(), Failed> {
        let drawn = self.draw.rounded(rect(at), roundness, color);
        self.keep(drawn)
    }
    fn rounded_outline(
        &mut self,
        at: canvas::Rect,
        style: canvas::RoundedOutline,
    ) -> Result<(), Failed> {
        let drawn = self.draw.rounded_outline(
            rect(at),
            RoundedOutline {
                roundness: style.roundness,
                segments: style.segments,
                thickness: style.thickness,
                color: style.color,
            },
        );
        self.keep(drawn)
    }
    fn circle(&mut self, center: canvas::Point, radius: f32, color: u32) -> Result<(), Failed> {
        let drawn = self.draw.circle(point(center), radius, color);
        self.keep(drawn)
    }
    fn line(
        &mut self,
        start: canvas::Point,
        end: canvas::Point,
        thick: f32,
        color: u32,
    ) -> Result<(), Failed> {
        let drawn = self.draw.line(point(start), point(end), thick, color);
        self.keep(drawn)
    }
    fn ring(&mut self, ring: canvas::Ring) -> Result<(), Failed> {
        let drawn = self.draw.ring(Ring {
            center: point(ring.center),
            inner: ring.inner,
            outer: ring.outer,
            start: ring.start,
            end: ring.end,
            segments: ring.segments,
            color: ring.color,
        });
        self.keep(drawn)
    }
    fn triangle_strip(&mut self, points: &[canvas::Point], color: u32) -> Result<(), Failed> {
        self.load(points);
        let drawn = self.draw.triangle_strip(&self.scratch.points, color);
        self.keep(drawn)
    }
    fn colored_triangles(
        &mut self,
        points: &[canvas::Point],
        colors: &[u32],
    ) -> Result<(), Failed> {
        self.load(points);
        let drawn = self.draw.colored_triangles(&self.scratch.points, colors);
        self.keep(drawn)
    }
    fn upload_pixels(
        &mut self,
        pixels: canvas::PixelBuffer<'_>,
    ) -> Result<Box<dyn canvas::TextureResource>, Failed> {
        let texture = self.draw.upload_pixels(PixelBuffer {
            dimensions: pixels.dimensions,
            rgba: pixels.rgba,
        });
        Ok(Box::new(Texture(self.keep(texture)?)))
    }
    fn image(&mut self, image: canvas::ImageDraw) -> Result<(), Failed> {
        let drawn = self.draw.image(ImageDraw {
            id: image.id,
            source: rect(image.source),
            destination: rect(image.destination),
            origin: point(image.origin),
            rotation: image.rotation,
            tint: image.tint,
        });
        self.keep(drawn)
    }
    fn turn(&mut self, at: canvas::Point, degrees: f32) {
        if let Some(r) = self.draw.native_renderer() {
            r.push_matrix();
            r.translate([at.x, at.y, 0.0]);
            r.rotate(degrees);
            r.translate([-at.x, -at.y, 0.0]);
        }
    }
    fn unturn(&mut self) {
        if let Some(r) = self.draw.native_renderer() {
            r.pop_matrix();
        }
    }
}
