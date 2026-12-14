//! What the face needs from a renderer: a few shapes, two fonts and textures. The device adapts raylib
//! to it, Road Viewer a Canvas2D context, the tests a software rasteriser.

/// RGBA bytes packed little-endian (`0xAABBGGRR`), straight alpha.
pub const fn color(r: u8, g: u8, b: u8, a: u8) -> u32 {
    u32::from_le_bytes([r, g, b, a])
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Contract(&'static str),
}
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self::Contract(message) = self;
        write!(f, "mici face: {message}")
    }
}
impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub height: f32,
}

/// Renderer fonts, used only for text the face's own glyph atlas does not hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Font {
    Bold,
    Pretendard,
    /// Pretendard SemiBold, without a substitute for the display language.
    PretendardRaw,
}

/// `position` is the top left corner of the text box, which is `size` high.
pub struct TextDraw<'a> {
    pub font: Font,
    pub text: &'a str,
    pub position: Point,
    pub size: f32,
    pub spacing: f32,
    pub color: u32,
}
/// `source` of a texture, tinted, with its `origin` (inside `destination`) placed on `destination.x/y`
/// and turned about it by `rotation` degrees.
pub struct ImageDraw {
    pub id: u32,
    pub source: Rect,
    pub destination: Rect,
    pub origin: Point,
    pub rotation: f32,
    pub tint: u32,
}
/// An uploaded texture, freed on drop.
pub trait TextureResource {
    fn id(&self) -> u32;
    fn dimensions(&self) -> (i32, i32);
}
pub struct PixelBuffer<'a> {
    pub dimensions: (i32, i32),
    pub rgba: &'a [u8],
}
/// `roundness` is the corner radius over half the shorter side. The stroke lies outside the rectangle.
#[derive(Clone, Copy, Debug)]
pub struct RoundedOutline {
    pub roundness: f32,
    pub segments: i32,
    pub thickness: f32,
    pub color: u32,
}
/// Angles in degrees, 0 at +x, clockwise (y points down).
pub struct Ring {
    pub center: Point,
    pub inner: f32,
    pub outer: f32,
    pub start: f32,
    pub end: f32,
    pub segments: i32,
    pub color: u32,
}

pub trait Measure {
    fn measure(&self, font: Font, text: &str, size: f32, spacing: f32) -> Point;
}

pub trait Draw: Measure {
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error>;
    fn rounded(&mut self, rect: Rect, roundness: f32, color: u32) -> Result<(), Error>;
    fn rounded_outline(&mut self, rect: Rect, style: RoundedOutline) -> Result<(), Error>;
    fn circle(&mut self, center: Point, radius: f32, color: u32) -> Result<(), Error>;
    fn line(&mut self, start: Point, end: Point, thick: f32, color: u32) -> Result<(), Error>;
    fn ring(&mut self, ring: Ring) -> Result<(), Error>;
    fn triangle_strip(&mut self, points: &[Point], color: u32) -> Result<(), Error>;
    /// Triangle list (three points each), one colour per vertex.
    fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error>;
    fn upload_pixels(&mut self, pixels: PixelBuffer<'_>)
        -> Result<Box<dyn TextureResource>, Error>;
    fn image(&mut self, image: ImageDraw) -> Result<(), Error>;
    /// Turns everything drawn until `unturn` by `degrees` about `at`. A renderer that cannot do it
    /// keeps the picture upright.
    fn turn(&mut self, _at: Point, _degrees: f32) {}
    fn unturn(&mut self) {}
}
