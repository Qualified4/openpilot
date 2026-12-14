//! The mici face for a browser: plain C exports and a Canvas2D behind imported functions, no bundler
//! and no generated glue. `web/mici-face.js` is the other side.
mod mesh;

use mesh::Mesh;
use openpilot_mici_face::{
    canvas::{
        Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Rect, Ring, RoundedOutline,
        TextDraw, TextureResource,
    },
    FacePlayer, Signals,
};

#[cfg(target_arch = "wasm32")]
mod js {
    #[link(wasm_import_module = "canvas")]
    extern "C" {
        pub fn measure(font: u32, text: *const u8, len: usize, size: f32) -> f32;
        pub fn text(font: u32, text: *const u8, len: usize, x: f32, y: f32, size: f32, color: u32);
        pub fn rounded(x: f32, y: f32, w: f32, h: f32, roundness: f32, color: u32);
        pub fn outline(x: f32, y: f32, w: f32, h: f32, roundness: f32, thick: f32, color: u32);
        pub fn circle(x: f32, y: f32, r: f32, color: u32);
        pub fn line(x0: f32, y0: f32, x1: f32, y1: f32, thick: f32, color: u32);
        pub fn ring(x: f32, y: f32, inner: f32, outer: f32, start: f32, end: f32, color: u32);
        pub fn strip(points: *const f32, count: usize, color: u32);
        pub fn pixels(rgba: *const u8, w: usize, h: usize, x: i32, y: i32);
        pub fn upload(rgba: *const u8, w: usize, h: usize) -> u32;
        pub fn release(id: u32);
        #[allow(clippy::too_many_arguments)]
        pub fn image(
            id: u32,
            sx: f32,
            sy: f32,
            sw: f32,
            sh: f32,
            dx: f32,
            dy: f32,
            dw: f32,
            dh: f32,
            ox: f32,
            oy: f32,
            degrees: f32,
            tint: u32,
        );
        pub fn turn(x: f32, y: f32, degrees: f32);
        pub fn unturn();
    }
}
/// The host build only exists for `cargo test` and clippy.
#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments)]
mod js {
    pub unsafe fn measure(_: u32, _: *const u8, len: usize, size: f32) -> f32 {
        len as f32 * size * 0.5
    }
    pub unsafe fn text(_: u32, _: *const u8, _: usize, _: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn rounded(_: f32, _: f32, _: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn outline(_: f32, _: f32, _: f32, _: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn circle(_: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn line(_: f32, _: f32, _: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn ring(_: f32, _: f32, _: f32, _: f32, _: f32, _: f32, _: u32) {}
    pub unsafe fn strip(_: *const f32, _: usize, _: u32) {}
    pub unsafe fn pixels(_: *const u8, _: usize, _: usize, _: i32, _: i32) {}
    pub unsafe fn upload(_: *const u8, _: usize, _: usize) -> u32 {
        1
    }
    pub unsafe fn release(_: u32) {}
    pub unsafe fn image(
        _: u32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: f32,
        _: u32,
    ) {
    }
    pub unsafe fn turn(_: f32, _: f32, _: f32) {}
    pub unsafe fn unturn() {}
}

fn font(font: Font) -> u32 {
    match font {
        Font::Bold => 0,
        Font::Pretendard => 1,
        Font::PretendardRaw => 2,
    }
}

struct Texture(u32, (i32, i32));
impl TextureResource for Texture {
    fn id(&self) -> u32 {
        self.0
    }
    fn dimensions(&self) -> (i32, i32) {
        self.1
    }
}
impl Drop for Texture {
    fn drop(&mut self) {
        unsafe { js::release(self.0) }
    }
}

struct Canvas<'a> {
    size: (f32, f32),
    mesh: &'a mut Mesh,
    flat: &'a mut Vec<f32>,
}
// SAFETY of the calls below: every pointer is to a live slice and the host only reads during the call.
impl Measure for Canvas<'_> {
    fn measure(&self, face: Font, text: &str, size: f32, _: f32) -> Point {
        Point {
            x: unsafe { js::measure(font(face), text.as_ptr(), text.len(), size) },
            y: size,
        }
    }
}
impl Draw for Canvas<'_> {
    fn text(&mut self, t: TextDraw<'_>) -> Result<(), Error> {
        let (x, y) = (t.position.x, t.position.y);
        unsafe {
            js::text(
                font(t.font),
                t.text.as_ptr(),
                t.text.len(),
                x,
                y,
                t.size,
                t.color,
            );
        }
        Ok(())
    }
    fn rounded(&mut self, r: Rect, roundness: f32, color: u32) -> Result<(), Error> {
        unsafe { js::rounded(r.x, r.y, r.width, r.height, roundness, color) };
        Ok(())
    }
    fn rounded_outline(&mut self, r: Rect, s: RoundedOutline) -> Result<(), Error> {
        unsafe {
            js::outline(
                r.x,
                r.y,
                r.width,
                r.height,
                s.roundness,
                s.thickness,
                s.color,
            );
        }
        Ok(())
    }
    fn circle(&mut self, c: Point, radius: f32, color: u32) -> Result<(), Error> {
        unsafe { js::circle(c.x, c.y, radius, color) };
        Ok(())
    }
    fn line(&mut self, a: Point, b: Point, thick: f32, color: u32) -> Result<(), Error> {
        unsafe { js::line(a.x, a.y, b.x, b.y, thick, color) };
        Ok(())
    }
    fn ring(&mut self, r: Ring) -> Result<(), Error> {
        let c = r.center;
        unsafe { js::ring(c.x, c.y, r.inner, r.outer, r.start, r.end, r.color) };
        Ok(())
    }
    fn triangle_strip(&mut self, points: &[Point], color: u32) -> Result<(), Error> {
        self.flat.clear();
        self.flat.extend(points.iter().flat_map(|p| [p.x, p.y]));
        unsafe { js::strip(self.flat.as_ptr(), points.len(), color) };
        Ok(())
    }
    fn colored_triangles(&mut self, points: &[Point], colors: &[u32]) -> Result<(), Error> {
        if self.mesh.fill(points, colors, self.size) {
            let m = &self.mesh;
            unsafe { js::pixels(m.rgba.as_ptr(), m.width, m.height, m.x, m.y) };
        }
        Ok(())
    }
    fn upload_pixels(&mut self, p: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
        let (w, h) = p.dimensions;
        let id = unsafe { js::upload(p.rgba.as_ptr(), w as usize, h as usize) };
        Ok(Box::new(Texture(id, p.dimensions)))
    }
    fn image(&mut self, i: ImageDraw) -> Result<(), Error> {
        let (s, d) = (i.source, i.destination);
        unsafe {
            js::image(
                i.id, s.x, s.y, s.width, s.height, d.x, d.y, d.width, d.height, i.origin.x,
                i.origin.y, i.rotation, i.tint,
            );
        }
        Ok(())
    }
    fn turn(&mut self, at: Point, degrees: f32) {
        unsafe { js::turn(at.x, at.y, degrees) }
    }
    fn unturn(&mut self) {
        unsafe { js::unturn() }
    }
}

/// One face on one canvas, with its reused buffers.
pub struct Face {
    player: FacePlayer,
    json: Vec<u8>,
    mesh: Mesh,
    flat: Vec<f32>,
}

#[no_mangle]
pub extern "C" fn face_new() -> *mut Face {
    Box::into_raw(Box::new(Face {
        player: FacePlayer::new(),
        json: Vec::new(),
        mesh: Mesh::default(),
        flat: Vec::new(),
    }))
}

/// # Safety
/// `face` comes from `face_new` and is not used again.
#[no_mangle]
pub unsafe extern "C" fn face_free(face: *mut Face) {
    drop(unsafe { Box::from_raw(face) });
}

/// Room for `len` bytes of signals JSON, valid until the next call with this face.
///
/// # Safety
/// `face` comes from `face_new`.
#[no_mangle]
pub unsafe extern "C" fn face_json(face: *mut Face, len: usize) -> *mut u8 {
    let face = unsafe { &mut *face };
    face.json.clear();
    face.json.resize(len, 0);
    face.json.as_mut_ptr()
}

/// Steps to `now` seconds (log clock) with the JSON written at `face_json`. Returns the scene's index,
/// or -1 when the JSON is not `Signals`; the face then keeps its state.
///
/// # Safety
/// `face` comes from `face_new`.
#[no_mangle]
pub unsafe extern "C" fn face_step(face: *mut Face, now: f64) -> i32 {
    let face = unsafe { &mut *face };
    match serde_json::from_slice::<Signals>(&face.json) {
        Ok(signals) => face.player.step_at(now, &signals).scene as i32,
        Err(_) => -1,
    }
}

/// # Safety
/// `face` comes from `face_new`.
#[no_mangle]
pub unsafe extern "C" fn face_restart(face: *mut Face) {
    unsafe { &mut *face }.player.restart();
}

/// Draws into `x, y, width, height` of a canvas `canvas_width` × `canvas_height` pixels large. Returns
/// the number of draw calls, or -1.
///
/// # Safety
/// `face` comes from `face_new`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn face_render(
    face: *mut Face,
    x: f32,
    y: f32,
    width: f32,
    height: f32,
    canvas_width: f32,
    canvas_height: f32,
    transparent_bg: bool,
) -> i32 {
    let face = unsafe { &mut *face };
    let mut canvas = Canvas {
        size: (canvas_width, canvas_height),
        mesh: &mut face.mesh,
        flat: &mut face.flat,
    };
    let rect = Rect {
        x,
        y,
        width,
        height,
    };
    match face.player.render(&mut canvas, rect, transparent_bg) {
        Ok(calls) => calls as i32,
        Err(_) => -1,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_steps_and_renders_and_bad_json_is_refused() {
        let face = face_new();
        let step = |json: &str, now: f64| unsafe {
            std::slice::from_raw_parts_mut(face_json(face, json.len()), json.len())
                .copy_from_slice(json.as_bytes());
            face_step(face, now)
        };
        let drive = r#"{"car_seen":true,"car_fresh":true,"started":true,"enabled":true,
            "lat_active":true,"long_active":true,"gear":"Drive","v_ego":20,"v_cruise":80,"set_kph":80}"#;
        let mut scene = -1;
        for i in 0..160 {
            scene = step(drive, 1000.0 + f64::from(i) * 0.05);
        }
        assert_eq!(scene, openpilot_mici_face::scene::Scene::Cruise as i32);
        let calls = unsafe { face_render(face, 0., 0., 536., 240., 536., 240., true) };
        assert!((1..200).contains(&calls), "{calls}");
        assert_eq!(step("{\"gear\":\"Sideways\"}", 1008.0), -1);
        unsafe { face_free(face) };
    }
}
