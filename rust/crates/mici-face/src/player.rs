//! The whole chain behind one value: step it with samples, then draw it.
use super::{
    canvas::{Draw, Error, PixelBuffer, Rect, TextureResource},
    director::{Director, Output},
    glyphs,
    paint::{Glyphs, Painter, Pen, H, W},
    rig::{Rig, F},
    signals::Signals,
    targets::{targets, DAY},
    yoke,
};

/// The idle clock wraps here so f32 animation time keeps sub-millisecond precision.
pub const CLOCK_WRAP: f64 = 7400.0;

/// Draw one player on one canvas: the textures it uploaded live there.
pub struct FacePlayer {
    pub director: Director,
    pub rig: Rig,
    pub painter: Painter,
    pub clock: f64,
    last: Option<f64>,
    yoke: Option<Box<dyn TextureResource>>,
    yoke_failed: bool,
    /// Nunito atlases (mask, gradient overlay), kept alive while the painter uses their ids.
    glyph_tex: Option<[Box<dyn TextureResource>; 2]>,
    glyph_failed: bool,
}

impl Default for FacePlayer {
    fn default() -> Self {
        Self::new()
    }
}

impl FacePlayer {
    pub fn new() -> Self {
        Self {
            director: Director::new(),
            rig: Rig::new(),
            painter: Painter::new(),
            clock: 0.0,
            last: None,
            yoke: None,
            yoke_failed: false,
            glyph_tex: None,
            glyph_failed: false,
        }
    }

    /// Advances by `dt` seconds. The first step only sets the starting pose.
    pub fn step(&mut self, dt: f64, signals: &Signals) -> Output {
        self.step_at(self.last.unwrap_or(0.0) + dt, signals)
    }

    /// Advances to `now` in seconds of the log's monotonic clock, the one `Signals::bump_guided_ns` and
    /// `Signals::started_time` count in. Going back, or more than a second ahead, restarts the scenes.
    pub fn step_at(&mut self, now: f64, signals: &Signals) -> Output {
        let out = self.director.step(now, *signals);
        self.show(now, &out);
        out
    }

    /// Moves the rig towards an output made elsewhere (the offroad demos).
    pub fn show(&mut self, now: f64, out: &Output) {
        let dt = match self.last {
            Some(last) if now.is_finite() && now >= last => (now - last).min(0.25),
            _ => 0.0,
        };
        if now.is_finite() {
            self.last = Some(now);
        }
        self.clock += dt;
        if self.clock >= CLOCK_WRAP {
            self.clock -= CLOCK_WRAP;
        }
        self.rig.update(dt as f32, out.t, targets(out, &DAY));
    }

    /// Forgets the pose, not the scene timers or the textures.
    pub fn reset_pose(&mut self) {
        self.rig = Rig::new();
        self.last = None;
    }

    /// Starts over for another drive or after a seek; the uploaded textures stay.
    pub fn restart(&mut self) {
        self.director = Director::new();
        self.reset_pose();
        self.clock = 0.0;
        let glyphs = self.painter.glyphs;
        self.painter = Painter::new();
        self.painter.glyphs = glyphs;
    }

    /// Uploads the textures the next frame needs, each once. A failed upload is not tried again: text
    /// falls back to the renderer's fonts and the wheel stays away.
    pub fn prepare(&mut self, draw: &mut dyn Draw) {
        let wheel = self.rig.targets.face.get(F::Wh as usize).copied();
        if wheel.unwrap_or(0.0) > 0.0 && self.yoke.is_none() && !self.yoke_failed {
            let rgba = yoke::rasterize();
            match draw.upload_pixels(PixelBuffer {
                dimensions: (yoke::WIDTH as i32, yoke::HEIGHT as i32),
                rgba: &rgba,
            }) {
                Ok(texture) => self.yoke = Some(texture),
                Err(_) => self.yoke_failed = true,
            }
        }
        if self.glyph_tex.is_none() && !self.glyph_failed {
            let (w, h, mask, over) = glyphs::rasterize();
            let mut up = |rgba: &[u8]| {
                draw.upload_pixels(PixelBuffer {
                    dimensions: (w as i32, h as i32),
                    rgba,
                })
            };
            match (up(&mask), up(&over)) {
                (Ok(m), Ok(o)) => {
                    self.painter.glyphs = Some(Glyphs {
                        mask: m.id(),
                        over: o.id(),
                    });
                    self.glyph_tex = Some([m, o]);
                }
                _ => self.glyph_failed = true,
            }
        }
    }

    /// Paints with an explicit mapping of the 536×240 face space. Call `prepare` first.
    pub fn paint(&mut self, pen: &mut Pen<'_>, transparent_bg: bool) -> Result<(), Error> {
        let yoke = self.yoke.as_ref().map(|texture| {
            let (w, h) = texture.dimensions();
            (texture.id(), w as f32, h as f32)
        });
        self.painter.transparent_bg = transparent_bg;
        self.painter
            .paint(pen, &self.rig, &DAY, self.clock as f32, yoke)
    }

    /// Draws the face as large as it fits into `rect`, centred; returns the number of draw calls.
    /// With `transparent_bg` only the eyes, icons, numbers and warnings are drawn.
    pub fn render(
        &mut self,
        draw: &mut dyn Draw,
        rect: Rect,
        transparent_bg: bool,
    ) -> Result<usize, Error> {
        self.prepare(draw);
        let (ox, oy, s) = fit(rect);
        let mut pen = Pen {
            draw,
            ox,
            oy,
            s,
            calls: 0,
        };
        self.paint(&mut pen, transparent_bg)?;
        Ok(pen.calls)
    }
}

/// Origin and scale that centre the face in `rect`.
pub fn fit(rect: Rect) -> (f32, f32, f32) {
    let s = (rect.width / W).min(rect.height / H);
    let s = if s.is_finite() && s > 0.0 { s } else { 1.0 };
    (
        rect.x + (rect.width - W * s) / 2.0,
        rect.y + (rect.height - H * s) / 2.0,
        s,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        raster::Raster,
        scene::Scene,
        signals::{Gear, Source},
    };

    const DT: f64 = 0.05;
    const RECT: Rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };

    fn driving() -> Signals {
        Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            enabled: true,
            engageable: true,
            lat_active: true,
            long_active: true,
            gear: Gear::Drive,
            v_ego: 20.0,
            v_cruise: 80.0,
            set_kph: 80.0,
            ..Signals::NEUTRAL
        }
    }
    fn camera() -> Signals {
        Signals {
            source: Source::Hda,
            desired_speed: 60.0,
            camera_limit: 60,
            ..driving()
        }
    }
    fn player(s: &Signals, secs: f64) -> (FacePlayer, Output) {
        let mut face = FacePlayer::new();
        let mut out = face.step(0.0, s);
        for _ in 0..(secs / DT).round() as usize {
            out = face.step(DT, s);
        }
        (face, out)
    }

    #[test]
    fn samples_at_20_hz_play_the_scenes() {
        let (mut face, out) = player(&driving(), 8.0);
        assert_eq!(out.scene, Scene::Cruise);
        assert!((face.clock - 8.0).abs() < 1e-6);
        let mut seen = Vec::new();
        for _ in 0..20 {
            seen.push(face.step(DT, &camera()).scene);
        }
        assert_eq!(seen.last(), Some(&Scene::Cam));
        // the same samples against the log's clock give the same face
        let (by_dt, _) = player(&driving(), 3.0);
        let mut by_clock = FacePlayer::new();
        for i in 0..=60 {
            by_clock.step_at(1000.0 + f64::from(i) * DT, &driving());
        }
        for (a, b) in by_dt.rig.face.iter().zip(&by_clock.rig.face) {
            assert!((a.x - b.x).abs() < 1e-3, "{} {}", a.x, b.x);
        }
    }

    #[test]
    fn a_transparent_background_leaves_alpha_zero_around_the_face() {
        let (mut face, _) = player(&driving(), 8.0);
        let (w, h) = (W as usize, H as usize);
        let mut clear = Raster::transparent(w, h);
        face.render(&mut clear, RECT, true).expect("clear");
        // textures belong to the canvas they were uploaded to
        let (mut face, _) = player(&driving(), 8.0);
        let mut solid = Raster::transparent(w, h);
        face.render(&mut solid, RECT, false).expect("solid");
        assert!(solid.px.iter().all(|px| px[3] == 1.0));
        for (x, y) in [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1), (w / 2, 6)] {
            assert_eq!(clear.px[y * w + x], [0.0; 4], "{x},{y}");
        }
        let empty = clear.px.iter().filter(|px| px[3] == 0.0).count();
        assert!(empty * 2 > w * h, "{empty} of {}", w * h);
        let eyes = clear.px.iter().filter(|px| px[3] > 0.95).count();
        assert!(eyes > 3_000, "{eyes}");
        // over black, the transparent face is the solid one
        for (i, (a, b)) in clear.px.iter().zip(&solid.px).enumerate() {
            assert!((0..3).all(|c| (a[c] - b[c]).abs() < 0.05), "pixel {i}");
        }
    }

    /// Scenes whose icons, wheel and frames are there too: no shape paints the whole picture.
    #[test]
    fn no_scene_fills_a_transparent_background() {
        for scene in Scene::ALL {
            let mut face = FacePlayer::new();
            let mut out = face.step(0.0, &driving());
            out.scene = scene;
            for i in 1..=30 {
                out.t = i as f32 * DT as f32;
                face.show(f64::from(i) * DT, &out);
            }
            let mut raster = Raster::transparent(W as usize, H as usize);
            face.render(&mut raster, RECT, true).expect("frame");
            let empty = raster.px.iter().filter(|px| px[3] == 0.0).count();
            assert!(empty * 5 > raster.px.len(), "{scene:?}: {empty}");
        }
    }

    #[test]
    fn restart_plays_like_a_new_face_and_keeps_the_textures() {
        let (mut face, _) = player(&camera(), 5.0);
        let mut raster = Raster::transparent(W as usize, H as usize);
        face.render(&mut raster, RECT, true).expect("frame");
        face.restart();
        assert!(face.painter.glyphs.is_some());
        let mut fresh = FacePlayer::new();
        for _ in 0..100 {
            let (a, b) = (face.step(DT, &driving()), fresh.step(DT, &driving()));
            assert_eq!(a.scene, b.scene);
        }
        assert_eq!(face.rig.v(F::Gx), fresh.rig.v(F::Gx));
    }

    #[cfg(feature = "serde")]
    #[test]
    fn signals_survive_json_and_missing_fields_are_neutral() {
        let json = serde_json::to_string(&camera()).expect("json");
        assert_eq!(
            serde_json::from_str::<Signals>(&json).expect("signals"),
            camera()
        );
        let few: Signals =
            serde_json::from_str(r#"{"started":true,"gear":"Drive","events":3}"#).expect("few");
        let want = Signals {
            started: true,
            gear: Gear::Drive,
            events: crate::signals::Events(3),
            ..Signals::NEUTRAL
        };
        assert_eq!(few, want);
    }
}
