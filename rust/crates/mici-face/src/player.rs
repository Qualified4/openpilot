//! The whole chain behind one value: step it with samples, then draw it.
use super::{
    canvas::{Draw, Error, PixelBuffer, Rect, TextureResource},
    director::{Badge, Director, Output},
    glyphs,
    paint::{Glyphs, Painter, Pen, H, W},
    rig::{Rig, F},
    signals::Signals,
    targets::{targets, DAY},
    variation::{self, Variation},
    yoke,
};

/// Below this the number has landed in the corner and the eyes are fully back.
pub const NUMBER_REST: f32 = 0.05;

/// The idle clock wraps here so f32 animation time keeps sub-millisecond precision.
pub const CLOCK_WRAP: f64 = 7400.0;

/// Draw one player on one canvas: the textures it uploaded live there.
pub struct FacePlayer {
    pub director: Director,
    pub rig: Rig,
    pub painter: Painter,
    pub clock: f64,
    last: Option<f64>,
    replay_badge: bool,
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
            replay_badge: false,
            yoke: None,
            yoke_failed: false,
            glyph_tex: None,
            glyph_failed: false,
        }
    }

    /// Restart on the next painted sample, even if the touch follows a long frame gap.
    pub fn replay_active_badge(&mut self) {
        self.replay_badge = true;
    }

    pub fn cancel_badge_replay(&mut self) {
        self.replay_badge = false;
        self.rig.cues.drop = crate::paint::gpu::Droplet::CLOSED;
    }

    /// Advances by `dt` seconds. The first step only sets the starting pose.
    pub fn step(&mut self, dt: f64, signals: &Signals) -> Output {
        self.step_at(self.last.unwrap_or(0.0) + dt, signals)
    }

    /// Advances to `now` in seconds of the log's monotonic clock, the one `Signals::bump_guided_ns` and
    /// `Signals::started_time` count in. Going back, or more than a second ahead, restarts the scenes.
    pub fn step_at(&mut self, now: f64, signals: &Signals) -> Output {
        let out = self.director.step(now, *signals);
        self.advance(now, &out, None);
        out
    }

    /// Moves the rig towards an output made elsewhere (the offroad demos).
    pub fn show(&mut self, now: f64, out: &Output) {
        self.show_demo(now, out, Variation::Current, out.t);
    }

    /// Preview a specific expression using seconds since the demo gesture began.
    pub fn show_demo(&mut self, now: f64, out: &Output, pick: Variation, elapsed: f32) {
        self.advance(now, out, Some((pick, elapsed)));
    }

    fn advance(&mut self, now: f64, out: &Output, demo: Option<(Variation, f32)>) {
        // The director restarts its scenes on a clock that goes back or jumps (a seek); life's
        // gestures, delay line and seed restart with them.
        if self.last.is_some_and(|last| {
            !now.is_finite() || now < last || now - last > crate::director::MAX_GAP
        }) {
            self.rig.restart_life();
            self.painter.forget_motion();
        }
        let elapsed = match self.last {
            Some(last) if now.is_finite() && now >= last => now - last,
            _ => 0.0,
        };
        if now.is_finite() {
            self.last = Some(now);
        }
        let frame_time = elapsed.min(crate::director::MAX_GAP);
        let dt = frame_time.min(0.25);
        self.clock += dt;
        if self.clock >= CLOCK_WRAP {
            self.clock -= CLOCK_WRAP;
        }
        let mut pose = targets(out, &DAY);
        if let Some((pick, elapsed)) = demo {
            variation::demo(&mut pose, out, pick, elapsed);
        } else {
            if self.rig.life.seeded_for(pose.life.seed) == Some(false) {
                self.rig.restart_life();
            }
            self.rig.life.ensure_seed(pose.life.seed);
            self.rig
                .life
                .schedule
                .vary(&mut pose, out, frame_time as f32);
        }
        self.rig.update(dt as f32, out.t, pose);
        let cues = &mut self.rig.cues;
        if cues.hdp.is_some() {
            cues.drop
                .step(elapsed as f32, self.replay_badge, cues.badge.key);
        } else {
            cues.drop = crate::paint::gpu::Droplet::CLOSED;
        }
        let badge = &mut self.rig.cues.badge;
        if badge.key == Some(Badge::Active) && !badge.leaving {
            if self.replay_badge {
                crate::paint::gpu::replay(&mut self.rig.cues);
            } else if badge.age > 0.0 {
                // The dot timeout follows elapsed time even when spring integration is capped.
                badge.age += (elapsed - dt) as f32;
            }
        }
        self.replay_badge = false;
        // The section cheer waits until the number has really landed, however slow the frames.
        self.director
            .set_number_rest(self.rig.v(F::Nm) < NUMBER_REST);
    }

    /// Forgets the pose, not the scene timers or the textures.
    pub fn reset_pose(&mut self) {
        self.rig = Rig::new();
        self.last = None;
        self.replay_badge = false;
        self.painter.forget_motion();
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
        for (i, (a, b)) in by_dt.rig.face.iter().zip(&by_clock.rig.face).enumerate() {
            // life's fixation drift is sub-pixel; a frame's phase moves it by hundredths of a pixel
            let tol = if i == F::Gx as usize || i == F::Gy as usize {
                0.05
            } else {
                1e-3
            };
            assert!((a.x - b.x).abs() < tol, "{i}: {} {}", a.x, b.x);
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

    fn stopped_off() -> Signals {
        Signals {
            enabled: false,
            engageable: false,
            lat_active: false,
            long_active: false,
            standstill: true,
            v_ego: 0.0,
            face_detected: true,
            ..driving()
        }
    }

    /// Head yaw of every frame after `edge` flips `refuse_sound` on at standstill.
    fn refusal_yaws(base: Signals) -> (Vec<Scene>, Vec<f32>) {
        let (mut face, _) = player(&base, 3.0);
        let refused = Signals {
            refuse_sound: true,
            ..base
        };
        let (mut scenes, mut yaws) = (Vec::new(), Vec::new());
        for _ in 0..40 {
            let out = face.step(DT, &refused);
            let tg = targets(&out, &DAY);
            scenes.push(out.scene);
            yaws.push(tg.head_shake);
        }
        (scenes, yaws)
    }

    /// 도리도리 on a refused engage at standstill turns the whole head left and right; the old gaze
    /// wiggle went through a spring and moved the eyes by under 2 px.
    #[test]
    fn a_refused_engage_at_standstill_shakes_the_head() {
        for (base, scene) in [
            (stopped_off(), Scene::NoEngage),
            (
                Signals {
                    brake_hold: true,
                    ..stopped_off()
                },
                Scene::HoldRefuse,
            ),
        ] {
            let (scenes, yaws) = refusal_yaws(base);
            assert_eq!(scenes[0], scene);
            let peak = yaws.iter().fold(0.0_f32, |m, y| m.max(y.abs()));
            assert!(peak > 0.18, "{scene:?}: peak yaw {peak}");
            let flips = yaws.windows(2).filter(|w| w[0] * w[1] < 0.0).count();
            assert!(
                flips >= 3,
                "{scene:?}: {flips} direction changes in {yaws:?}"
            );
            // it settles back to the front before the scene ends
            assert!(yaws[30..].iter().all(|y| *y == 0.0), "{yaws:?}");
        }
    }

    #[test]
    fn refuse_yaw_is_three_fading_cycles() {
        use crate::targets::{refuse_yaw, REFUSE_SHAKE};
        assert_eq!(refuse_yaw(-0.01), 0.0);
        assert_eq!(refuse_yaw(REFUSE_SHAKE), 0.0);
        let samples: Vec<f32> = (0..=90).map(|i| refuse_yaw(i as f32 * 0.01)).collect();
        let flips = samples.windows(2).filter(|w| w[0] * w[1] < 0.0).count();
        assert_eq!(flips, 5, "{samples:?}");
        let early = samples[..30].iter().fold(0.0_f32, |m, y| m.max(y.abs()));
        let late = samples[60..].iter().fold(0.0_f32, |m, y| m.max(y.abs()));
        assert!(early > 0.25 && late < early, "{early} {late}");
    }

    fn section() -> Signals {
        Signals {
            section_hold: true,
            section_active: true,
            face_detected: true,
            ..camera()
        }
    }

    #[test]
    fn a_section_shows_its_camera_and_limit_all_the_way() {
        let icons = [
            crate::targets::p::I_CAM,
            crate::targets::p::LIMIT,
            crate::targets::p::I_UP,
            crate::targets::p::I_DOWN,
        ];
        let shown = |s: &Signals, out: &Output| {
            let tg = targets(out, &DAY);
            assert_eq!(
                tg.limit,
                s.camera_limit.max(s.navi_posted),
                "{:?}",
                out.scene
            );
            icons.map(|prop| tg.props[prop] > 0.0)
        };
        // The camera distance can also be gone while the section goes on, and the car may stop.
        let passed = Signals {
            camera_limit: 0,
            navi_posted: 60,
            ..section()
        };
        let stopped = Signals {
            v_ego: 0.0,
            v_ego_cluster: 0.0,
            standstill: true,
            ..section()
        };
        for s in [section(), passed, stopped] {
            let (mut face, _) = player(&s, 5.0);
            for _ in 0..(20.0 / DT) as usize {
                assert_eq!(shown(&s, &face.step(DT, &s)), [true, true, false, false]);
            }
        }
        // A new average speed target updates the corner quietly under the same camera.
        let (mut face, _) = player(&section(), 5.0);
        let moved = Signals {
            desired_speed: section().desired_speed + 6.0,
            ..section()
        };
        let mut rolled = false;
        let mut last_target = None;
        for _ in 0..(8.0 / DT) as usize {
            let out = face.step(DT, &moved);
            rolled |= out.scene == Scene::Speedup;
            last_target = targets(&out, &DAY).corner_target;
            assert_eq!(shown(&moved, &out), [true, true, false, false]);
        }
        assert!(!rolled);
        assert_eq!(last_target, Some(moved.desired_speed as i32));
        // It leaves with the section and gives way to a warning.
        let after = Signals {
            section_hold: false,
            section_active: false,
            ..driving()
        };
        let tg = targets(&player_after(&section(), &after, 2.0), &DAY);
        assert_eq!(icons.map(|prop| tg.props[prop] > 0.0), [false; 4]);
        let warned = Signals {
            fcw: true,
            ..section()
        };
        let tg = targets(&player_after(&section(), &warned, 0.5), &DAY);
        assert_eq!(icons.map(|prop| tg.props[prop] > 0.0), [false; 4]);
    }

    fn player_after(first: &Signals, then: &Signals, secs: f64) -> Output {
        let (mut face, mut out) = player(first, 5.0);
        for _ in 0..(secs / DT) as usize {
            out = face.step(DT, then);
        }
        out
    }

    #[test]
    fn a_section_looks_bored_and_now_and_then_glances_aside() {
        let (mut face, out) = player(&section(), 2.0);
        assert_eq!(out.scene, Scene::Cruise);
        let tg = targets(&out, &DAY);
        let plain = targets(
            &player(
                &Signals {
                    face_detected: true,
                    ..driving()
                },
                2.0,
            )
            .1,
            &DAY,
        );
        assert!(tg.face[F::Eh as usize] < plain.face[F::Eh as usize]);
        assert!(tg.section_hold);
        assert!(tg.face[F::LidT as usize] >= 0.5 && tg.face[F::Tilt as usize].abs() < 1e-6);
        let (mut glance, mut calm) = (0.0_f32, 1.0_f32);
        // every run of seven looks (about 30 s) shows each look once
        for _ in 0..(40.0 / DT) as usize {
            let tg = targets(&face.step(DT, &section()), &DAY);
            glance = glance.max(tg.face[F::Gx as usize].abs());
            calm = calm.min(tg.face[F::LidT as usize]);
        }
        assert!(glance > 12.0, "glance {glance}");
        // the calm cruising square eyes come back for a while
        assert!(calm <= 0.12 + 1e-6, "calm lid {calm}");
    }

    /// Cheer ages seen while `after` plays for `secs` once a section has ended.
    fn cheers(after: Signals, secs: f64) -> Vec<f32> {
        let (mut face, _) = player(&section(), 5.0);
        (0..(secs / DT) as usize)
            .filter_map(|_| face.step(DT, &after).overlays.section_cheer)
            .collect()
    }

    #[test]
    fn a_section_end_cheers_once_after_the_number_is_back() {
        let plain = Signals {
            face_detected: true,
            ..driving()
        };
        let ages = cheers(plain, 12.0);
        assert!(!ages.is_empty(), "no cheer");
        assert!(ages.windows(2).all(|w| w[1] > w[0]), "one run: {ages:?}");
        assert!(ages.len() as f32 * DT as f32 <= crate::director::SECTION_CHEER_SECS + 0.06);
        let (mut face, _) = player(&section(), 5.0);
        let mut first = None;
        for i in 0..240 {
            let out = face.step(DT, &plain);
            if out.overlays.section_cheer.is_some() {
                assert_eq!(out.scene, Scene::Cruise);
                first.get_or_insert(i);
            }
        }
        assert!(first.is_some());
        // A new camera slowdown or a warning takes the face: no cheer.
        assert!(cheers(camera(), 12.0).is_empty());
        let warned = Signals {
            critical: true,
            ..plain
        };
        assert!(cheers(warned, 12.0).is_empty());
    }

    #[test]
    fn point_camera_is_focused_then_fed_up_and_bump_and_school_differ() {
        use crate::targets::{CAMERA_FOCUS_SECS, CAMERA_MOOD_CYCLE};
        let cam = Signals {
            face_detected: true,
            ..camera()
        };
        let (mut face, out) = player(&cam, 4.0);
        assert_eq!(out.scene, Scene::Cam);
        let (mut focus, mut fed_up) = (false, false);
        for _ in 0..((CAMERA_MOOD_CYCLE * 2.0) as f64 / DT) as usize {
            let tg = targets(&face.step(DT, &cam), &DAY);
            let lid = tg.face[F::LidT as usize];
            focus |= (lid - 0.3).abs() < 1e-3 && tg.face[F::LidB as usize] > 0.1;
            fed_up |= (lid - 0.5).abs() < 1e-3 && tg.face[F::Gx as usize].abs() > 10.0;
        }
        assert!(
            focus && fed_up,
            "focus {focus} fed up {fed_up} ({CAMERA_FOCUS_SECS})"
        );
        let sign = |source: Source| {
            let s = Signals {
                source,
                face_detected: true,
                ..camera()
            };
            let (_, out) = player(&s, 4.0);
            (out.scene, targets(&out, &DAY))
        };
        let (scene, school) = sign(Source::School);
        assert_eq!(scene, Scene::School);
        assert!((school.face[F::LidT as usize] - 0.22).abs() < 1e-6);
        assert!((school.face[F::Tilt as usize] + 0.15).abs() < 1e-6);
        let (scene, bump) = sign(Source::Bump);
        assert_eq!(scene, Scene::Bump);
        // A sigh, not a frown: lids sag at the outside, both eyes alike, looking down at the road.
        assert!(bump.face[F::Tilt as usize] < -0.1 && bump.face[F::Asym as usize] == 0.0);
        assert!((bump.face[F::LidT as usize] - 0.46).abs() < 1e-6);
        assert!(bump.face[F::Gy as usize] >= 7.0);
        let section = targets(&player(&section(), 3.0).1, &DAY);
        assert!(section.face[F::Tilt as usize].abs() < 1e-6);
        assert!(section.face[F::LidT as usize] >= 0.5);
    }

    fn render(face: &mut FacePlayer, raster: &mut Raster) {
        face.render(raster, RECT, true).expect("frame");
    }

    fn reverse(level: u8) -> Signals {
        Signals {
            started: true,
            car_seen: true,
            car_fresh: true,
            standstill: true,
            gear: Gear::Reverse,
            parking_proximity: level,
            ..Signals::NEUTRAL
        }
    }

    #[test]
    fn sign_change_keeps_a_moving_countdown_visible() {
        // Segment 13, seconds from first carState. At 20 Hz the same frame sees
        // schoolZoneActive (39.171788) and hda desiredSpeed 50 -> 49 (39.177060).
        let mut s = Signals {
            v_cruise: 60.0,
            set_kph: 60.0,
            camera_limit: 30,
            navi_posted: 30,
            navi_target: 31,
            road_limit: 30,
            source: Source::Hda,
            face_detected: true,
            lead: true,
            lead_d: 15.6,
            v_ego: 7.987,
            ..driving()
        };
        let mut face = FacePlayer::new();
        let mut raster = Raster::transparent(536, 240);
        let mut eye_frames = 0;
        for tick in 650..=790 {
            let t = f64::from(tick) * DT;
            s.desired_speed = match tick {
                ..=711 => 53.0,
                ..=740 => 52.0,
                ..=762 => 51.0,
                ..=783 => 50.0,
                _ => 49.0,
            };
            if tick >= 784 {
                s.navi_bare = true;
                s.source = Source::School;
            }
            let out = face.step_at(t, &s);
            if tick >= 781 {
                shot(&mut face, &mut raster, &format!("zone-{tick}"));
                let expected = if tick < 784 {
                    Scene::Cam
                } else {
                    Scene::School
                };
                assert_eq!(out.scene, expected);
                assert_eq!(face.rig.targets.val, s.desired_speed as i32);
                // On entry the painter hides the eyes completely at Nm = 0.60.
                if face.rig.v(F::Nm) < 0.60 {
                    eye_frames += 1;
                }
            }
        }
        assert_eq!(eye_frames, 0);
    }

    fn shot(player: &mut FacePlayer, raster: &mut Raster, name: &str) {
        raster.px.fill([0.; 4]);
        render(player, raster);
        if let Ok(path) = std::env::var("MICI_DRIVE_SHOTS") {
            std::fs::write(format!("{path}-{name}.png"), raster.png()).unwrap();
        }
    }

    #[test]
    fn touching_the_active_badge_leaves_curve_and_warning_pixels_alone() {
        let active = Signals {
            egpu_present: true,
            egpu_active: true,
            ..driving()
        };
        for s in [
            Signals {
                source: Source::Vturn,
                vturn_speed: 60,
                desired_speed: 60.0,
                ..active
            },
            Signals {
                critical: true,
                ..active
            },
        ] {
            let (mut face, _) = player(&active, 5.0);
            for _ in 0..10 {
                face.step(DT, &s);
            }
            face.replay_active_badge();
            face.step(DT, &s);
            let out = face.step(0.1, &s);
            assert_eq!(
                out.scene,
                if s.critical {
                    Scene::Takeover
                } else {
                    Scene::Curve
                }
            );
            assert!(face.rig.cues.badge_replay);
            let mut raster = Raster::transparent(536, 240);
            render(&mut face, &mut raster);
            let with_badge = raster.px.clone();
            raster.px.fill([0.; 4]);
            face.rig.cues.badge.key = None;
            render(&mut face, &mut raster);
            assert!(with_badge != raster.px);
            for (i, pixel) in raster.px.iter().enumerate() {
                if i % 536 >= 76 || i / 536 >= 68 {
                    assert_eq!(*pixel, with_badge[i], "pixel {i}");
                }
            }
        }
    }

    #[test]
    fn egpu_indicator_starts_active_and_recovers_after_a_sticky_error() {
        let mut face = FacePlayer::new();
        let mut raster = Raster::transparent(536, 240);
        let mut s = Signals {
            egpu_present: true,
            egpu_active: true,
            ..driving()
        };
        face.step(0.0, &s);
        assert_eq!(face.rig.cues.badge.age, 0.0);
        face.step(0.60, &s);
        shot(&mut face, &mut raster, "icon");
        assert!(raster.px[34 * 536 + 61][3] > 0.9);
        for (time, name) in [(1.0, "1s"), (2.9, "2.9s"), (3.6, "3.6s")] {
            while face.last.unwrap() + DT < time {
                face.step(DT, &s);
            }
            face.step_at(time, &s);
            shot(&mut face, &mut raster, name);
            assert!(raster.px[34 * 536 + 61][3] > 0.9, "{time}s");
        }
        face.step(0.26, &s);
        shot(&mut face, &mut raster, "closing");
        assert!((0.3..0.8).contains(&raster.px[34 * 536 + 51][3]));
        face.step(0.10, &s);
        shot(&mut face, &mut raster, "dot");
        assert!(raster.px[34 * 536 + 42][3] > 0.9);
        for (seconds, name) in [(5, "5s"), (10, "15s"), (14, "29s")] {
            for _ in 0..seconds * 20 {
                face.step(DT, &s);
            }
            shot(&mut face, &mut raster, name);
        }
        face.step(1.0, &s);
        shot(&mut face, &mut raster, "hidden");
        assert_eq!(raster.px[34 * 536 + 42][3], 0.0);

        s.egpu_failed = true;
        face.step(DT, &s);
        assert_eq!(face.rig.cues.badge.key, Some(Badge::Error));
        shot(&mut face, &mut raster, "error");
        assert!(raster.px[30 * 536 + 60][3] > 0.5);
        for _ in 0..640 {
            face.step(DT, &s);
        }
        assert_eq!(face.rig.cues.badge.key, Some(Badge::Error));
        s.egpu_failed = false;
        face.step(DT, &s);
        assert_eq!(face.rig.cues.badge.key, Some(Badge::Active));
        assert_eq!(face.rig.cues.badge.age, 0.0);
        for _ in 0..68 {
            face.step(0.5, &s);
        }
        assert!(face.rig.cues.badge.age >= 33.99);
        face.replay_active_badge();
        face.step(DT, &s);
        face.step(0.60, &s);
        shot(&mut face, &mut raster, "replay");
        assert!(raster.px[34 * 536 + 61][3] > 0.9);
    }

    #[test]
    fn drive_fix_proximity_holds_the_strongest_zone_through_blink() {
        let mut player = FacePlayer::new();
        for _ in 0..40 {
            player.step(DT, &reverse(0));
        }

        for low in [1, 1, 1, 2, 5] {
            // SPAS1 zone cycles 3/5. A second zone can keep the decoded maximum at 1 or 2.
            for (level, frames) in [(3, 29), (low, 21)] {
                for _ in 0..frames {
                    let out = player.step(0.02, &reverse(level));
                    assert_eq!(out.overlays.park_prox_level, 3);
                }
            }
            if low == 2 {
                shot(&mut player, &mut Raster::transparent(536, 240), "prox");
            }
        }
        player.step(DT, &reverse(3));
        for _ in 0..10 {
            assert_eq!(player.step(DT, &reverse(2)).overlays.park_prox_level, 3);
        }
        for _ in 0..3 {
            player.step(DT, &reverse(2));
        }
        // At the end of the 3-to-2 hold, a single clear sample must
        // not signal relief while the other zone is still blinking.
        assert_eq!(player.step(DT, &reverse(5)).overlays.park_prox_level, 2);
        assert_eq!(player.step(DT, &reverse(2)).overlays.park_prox_level, 2);
        assert_eq!(player.step(DT, &reverse(3)).overlays.park_prox_level, 3);
        assert_eq!(player.step(DT, &reverse(0)).overlays.park_prox_level, 0);
    }

    /// R -> P with the sensors still at 3: the eyes, the `P` and `> <`, each filled once.
    #[test]
    fn parking_letter_is_filled_once_and_takes_over_from_the_ultrasonics() {
        let mut player = FacePlayer::new();
        for _ in 0..60 {
            player.step(DT, &reverse(3));
        }
        let park = Signals {
            gear: Gear::Park,
            ..reverse(0)
        };
        let mut seen = vec![];
        for _ in 0..80 {
            let out = player.step(DT, &park);
            if seen.last() != Some(&out.scene) {
                seen.push(out.scene);
            }
            if out.scene == Scene::GearP && (0.40..0.45).contains(&out.t) {
                let mut raster = Raster::transparent(536, 240);
                shot(&mut player, &mut raster, "park-letter");
                let peak = raster.px.iter().map(|px| px[3]).fold(0.0_f32, f32::max);
                assert!(peak <= 1.0 + 1e-3, "{peak}");
                // the hole of the P stays open, its stem is solid
                let at = |x: usize, y: usize| raster.px[y * 536 + x][3];
                assert!(
                    at(247, 105) > 0.95 && at(272, 80) < 0.9,
                    "{} {}",
                    at(247, 105),
                    at(272, 80)
                );
            }
        }
        assert_eq!(seen, [Scene::ParkProximity, Scene::GearP, Scene::Stop]);
    }

    /// A turn's number flies to the corner on release. A curve's bursts where it is.
    #[test]
    fn drive_fix_release_flies_to_the_set_speed_except_after_a_curve() {
        for source in [Source::Atc, Source::Vturn] {
            released_number(source);
        }
    }

    fn released_number(source: Source) {
        let mut player = FacePlayer::new();
        let mut s = Signals {
            v_cruise: 90.,
            set_kph: 90.,
            local_hour: None,
            source: Source::Hda,
            desired_speed: 73.,
            camera_limit: 70,
            face_detected: true,
            started_time: 1.5,
            ..driving()
        };
        for _ in 0..82 {
            player.step(DT, &s);
        }
        s.source = source;
        s.atc_active = source == Source::Atc;
        s.vturn_speed = -72;
        s.camera_limit = 0;

        let mut raster = Raster::transparent(536, 240);
        for (speed, frames) in [
            (72., 16),
            (69., 143),
            (74., 15),
            (81., 20),
            (88., 20),
            (89., 9),
            (90., 1),
            (91., 5),
            (95., 24),
        ] {
            s.desired_speed = speed;
            for i in 0..frames {
                let out = player.step(DT, &s);
                if speed == 90. {
                    assert_eq!(out.scene, Scene::Speedup);
                }
                if speed == 95. && [5, 7, 9, 11].contains(&i) {
                    shot(&mut player, &mut raster, &format!("{source:?}-{i}"));
                    // The curve digits stay centred while the turn digits fly to the corner.
                    let flies = source == Source::Atc;
                    if i != if flies { 9 } else { 5 } {
                        continue;
                    }
                    // Outgoing digits in flight cross the space between centre and set speed.
                    let ink = raster
                        .px
                        .chunks(536)
                        .skip(80)
                        .take(110)
                        .flat_map(|row| &row[100..170])
                        .filter(|px| px[3] > 0.2)
                        .count();
                    assert_eq!(ink > 100, flies, "{source:?}: {ink} pixels in transit");
                }
            }
        }
    }

    /// A reset or a seek starts the blind-spot lines over instead of carrying their glow along.
    #[test]
    fn blind_spot_lines_start_over_after_a_reset_or_a_seek() {
        let bsd = Signals {
            left_blindspot: true,
            ..driving()
        };
        let mut raster = Raster::transparent(W as usize, H as usize);
        let (mut face, _) = player(&bsd, 1.0);
        let warm = |face: &mut FacePlayer, raster: &mut Raster| {
            for _ in 0..30 {
                face.step(DT, &bsd);
                render(face, raster);
            }
            assert!(face.painter.bsd_lines().span(0).is_some());
        };
        warm(&mut face, &mut raster);
        face.reset_pose();
        assert_eq!(face.painter.bsd_lines().level, [0.0; 2]);
        warm(&mut face, &mut raster);
        face.step_at(0.0, &bsd);
        assert_eq!(face.painter.bsd_lines().level, [0.0; 2]);
        render(&mut face, &mut raster);
        assert!(face.painter.bsd_lines().level[0] < 0.2);
    }

    /// Audit Major 1: a refusal shake cut by a warning, or ending on its own, leaves no turn behind.
    #[test]
    fn the_refusal_shake_stops_at_once_when_cut_or_done() {
        let base = stopped_off();
        let refused = Signals {
            refuse_sound: true,
            ..base
        };
        let mut raster = Raster::transparent(W as usize, H as usize);
        let (mut face, _) = player(&base, 3.0);
        let mut peak = 0.0_f32;
        for _ in 0..4 {
            face.step(DT, &refused);
            render(&mut face, &mut raster);
            peak = peak.max(face.painter.shown_turn().yaw.abs());
        }
        assert!(peak > 0.15, "{peak}");
        let warned = Signals {
            critical: true,
            ..refused
        };
        let out = face.step(DT, &warned);
        assert_eq!(out.scene, Scene::Takeover);
        render(&mut face, &mut raster);
        assert_eq!(face.painter.shown_turn().yaw, 0.0);
        // and on its own: the frame after the shake the head faces front
        let mut raster = Raster::transparent(W as usize, H as usize);
        let (mut face, _) = player(&base, 3.0);
        for i in 0..30 {
            let out = face.step(DT, &refused);
            render(&mut face, &mut raster);
            if targets(&out, &DAY).head_shake == 0.0 && i > 2 {
                assert_eq!(face.painter.shown_turn().yaw, 0.0, "frame {i}");
            }
        }
    }

    fn plain() -> Signals {
        Signals {
            face_detected: true,
            ..driving()
        }
    }

    /// Audit Major 2: the cheer starts once the number has landed in the corner, not as it leaves.
    #[test]
    fn the_section_cheer_waits_for_the_number_to_land() {
        let (mut face, _) = player(&section(), 5.0);
        // the set speed changes as the section ends, so a number rolls through the centre
        let after = Signals {
            set_kph: 90.0,
            v_cruise: 90.0,
            ..plain()
        };
        let mut rose = 0.0_f32;
        for _ in 0..240 {
            let out = face.step(DT, &after);
            rose = rose.max(face.rig.v(F::Nm));
            if out.overlays.section_cheer.is_some() {
                assert!(rose > 0.5, "the number never came up: {rose}");
                assert!(face.rig.v(F::Nm) < 0.05, "Nm {}", face.rig.v(F::Nm));
                return;
            }
        }
        panic!("no cheer");
    }

    /// Audit Major 3: lost signals or a camera inside the section are not its end.
    #[test]
    fn only_a_real_section_end_cheers() {
        let lost = Signals {
            car_fresh: false,
            section_hold: false,
            section_active: false,
            ..section()
        };
        let (mut face, _) = player(&section(), 5.0);
        for _ in 0..5 {
            face.step(DT, &lost);
        }
        let mut cheered = false;
        for _ in 0..200 {
            cheered |= face.step(DT, &plain()).overlays.section_cheer.is_some();
        }
        assert!(!cheered, "a signal drop-out is not a section end");
        let camera_ahead = Signals {
            section_hold: false,
            section_active: true,
            face_detected: true,
            ..camera()
        };
        let (mut face, _) = player(&section(), 5.0);
        for _ in 0..60 {
            assert!(face
                .step(DT, &camera_ahead)
                .overlays
                .section_cheer
                .is_none());
        }
    }

    /// Audit Major 4: a far lead in focus does not take the section's glances.
    #[test]
    fn a_far_lead_keeps_the_section_glance() {
        let (mut face, _) = player(&section(), 3.0);
        let mut glance = 0.0_f32;
        for i in 0..(12.0 / DT) as i64 {
            let s = Signals {
                radar_frame: Some(i),
                lead: true,
                lead_d: 60.0,
                lead_v: 20.0,
                ..section()
            };
            let out = face.step(DT, &s);
            assert_eq!(out.scene, Scene::Cruise);
            if i > 4 {
                assert!(out.overlays.focus, "lead focus at {i}");
            }
            glance = glance.max(targets(&out, &DAY).face[F::Gx as usize].abs());
        }
        assert!(glance > 25.0, "glance {glance}");
    }

    /// Audit Major 5: a warning that cuts the cheer drops its blush and sparkles at once.
    #[test]
    fn a_cut_cheer_leaves_no_blush_or_sparkles() {
        use crate::targets::p;
        let (mut face, _) = player(&section(), 5.0);
        let mut age = None;
        for _ in 0..240 {
            age = face.step(DT, &plain()).overlays.section_cheer;
            if age.is_some_and(|a| a > 0.6) {
                break;
            }
        }
        assert!(age.is_some());
        assert!(face.rig.prop(p::BLUSH) > 0.3 && face.rig.prop(p::SPARK) > 0.3);
        let warned = Signals {
            critical: true,
            ..plain()
        };
        let out = face.step(DT, &warned);
        assert_eq!(out.scene, Scene::Takeover);
        assert!(out.overlays.section_cheer_cut);
        assert_eq!(face.rig.prop(p::BLUSH), 0.0);
        assert_eq!(face.rig.prop(p::SPARK), 0.0);
    }

    /// Audit Minor 1: the section mood keeps its own clock through a number rolling in and out.
    #[test]
    fn the_section_clock_runs_through_other_scenes() {
        let (mut face, _) = player(&section(), 3.0);
        let before = face.step(DT, &section()).overlays.section_age.expect("age");
        // A camera ahead inside the section still leaves Cruise (Scene::Cam) while section_active stays true.
        let camera_ahead = Signals {
            section_hold: false,
            desired_speed: 50.0,
            ..section()
        };
        let mut left_cruise = false;
        let mut last = before;
        for _ in 0..120 {
            let out = face.step(DT, &camera_ahead);
            left_cruise |= out.scene != Scene::Cruise;
            let age = out.overlays.section_age.expect("still in the section");
            assert!(age > last, "{age} after {last}");
            last = age;
        }
        assert!(left_cruise, "the camera ahead did not leave Cruise");
        assert!(last > before + 5.0);
    }

    #[test]
    fn hold_refusal_matches_the_owner_mockup() {
        let base = Signals {
            brake_hold: true,
            ..stopped_off()
        };
        let (mut face, _) = player(&base, 3.0);
        let out = face.step(
            DT,
            &Signals {
                refuse_sound: true,
                ..base
            },
        );
        assert_eq!(out.scene, Scene::HoldRefuse);
        let tg = targets(&out, &DAY);
        assert_eq!(tg.face[F::Tilt as usize], 0.0);
        assert_eq!(tg.face[F::LidT as usize], 0.15);
        assert_eq!(tg.face[F::Gy as usize], 16.0);
        // the shake waits for the look down, then runs for a second like the mockup's
        use crate::targets::{hold_refuse_yaw, HOLD_SHAKE_SECS, HOLD_SHAKE_START};
        assert_eq!(hold_refuse_yaw(HOLD_SHAKE_START - 0.01), 0.0);
        assert_eq!(hold_refuse_yaw(HOLD_SHAKE_START + HOLD_SHAKE_SECS), 0.0);
        assert!(hold_refuse_yaw(HOLD_SHAKE_START + 0.11) > 0.2);
        assert_eq!(tg.caption.as_str(), "오토홀드 중 · 켤 수 없음");
    }

    /// R3 Major: inside a section the limit can let go while the camera distance is over 1 m; only
    /// the navigation's own section flag falling ends it.
    #[test]
    fn a_released_limit_inside_the_section_is_not_its_end() {
        let let_go = Signals {
            section_hold: false,
            section_active: true,
            ..plain()
        };
        let (mut face, _) = player(&section(), 5.0);
        for _ in 0..240 {
            assert!(face.step(DT, &let_go).overlays.section_cheer.is_none());
        }
        let mut cheered = false;
        for _ in 0..240 {
            cheered |= face.step(DT, &plain()).overlays.section_cheer.is_some();
        }
        assert!(cheered, "the real end still cheers");
    }

    /// R3 Minor 1: at a low frame rate (steps longer than the rig's 0.25 s cap) the cheer still waits
    /// for the number to be at rest.
    #[test]
    fn the_cheer_waits_for_the_number_at_a_low_frame_rate() {
        let (mut face, _) = player(&section(), 5.0);
        let after = Signals {
            set_kph: 90.0,
            v_cruise: 90.0,
            ..plain()
        };
        let mut rose = 0.0_f32;
        for _ in 0..60 {
            let out = face.step(0.4, &after);
            rose = rose.max(face.rig.v(F::Nm));
            if out.overlays.section_cheer.is_some() {
                assert!(face.rig.v(F::Nm) < NUMBER_REST, "Nm {}", face.rig.v(F::Nm));
                return;
            }
        }
        panic!("no cheer (number rose to {rose})");
    }

    /// R3 Minor 2: a clock jump or a new drive forgets the section and its end.
    #[test]
    fn a_clock_reset_forgets_the_section() {
        let (mut face, _) = player(&section(), 5.0);
        // the clock jumps back: nothing from before may end a section or age it
        let back = face.step_at(1.0, &plain());
        assert!(back.overlays.section_cheer.is_none());
        let mut cheered = false;
        let mut now = 1.0;
        for _ in 0..240 {
            now += DT;
            cheered |= face.step_at(now, &plain()).overlays.section_cheer.is_some();
        }
        assert!(!cheered);
        let (mut face, _) = player(&section(), 5.0);
        let again = face.step_at(1.0, &section());
        let age = again.overlays.section_age.expect("age");
        assert!(age < 0.06, "the section clock restarts: {age}");
    }

    /// R3 Minor 3: the auto-hold refusal keeps its cream eyes while lateral control is on.
    #[test]
    fn hold_refusal_eyes_stay_cream_with_lateral_on() {
        let base = Signals {
            brake_hold: true,
            lat_active: true,
            ..stopped_off()
        };
        let (mut face, _) = player(&base, 3.0);
        let out = face.step(
            DT,
            &Signals {
                refuse_sound: true,
                ..base
            },
        );
        assert_eq!(out.scene, Scene::HoldRefuse);
        assert_eq!(targets(&out, &DAY).colors[crate::targets::EYE], DAY.eye);
    }

    /// Owner: a section is long but never smiles, and its looks keep changing.
    #[test]
    fn a_section_never_smiles_and_changes_its_look() {
        use crate::targets::{p, SECTION_BORED_CYCLE};
        let (mut face, _) = player(&section(), 3.0);
        let mut looks = Vec::<(i32, i32, i32)>::new();
        for _ in 0..((SECTION_BORED_CYCLE * 2.0) as f64 / DT) as usize {
            let out = face.step(DT, &section());
            assert_eq!(out.scene, Scene::Cruise);
            let tg = targets(&out, &DAY);
            assert_eq!(tg.face[F::LidB as usize], 0.0, "a smile in a section");
            assert_eq!(tg.props[p::BLUSH], 0.0);
            let key = (
                (tg.face[F::LidT as usize] * 10.0).round() as i32,
                (tg.face[F::Gx as usize] / 10.0).round() as i32,
                (tg.face[F::Gy as usize] / 4.0).round() as i32,
            );
            if !looks.contains(&key) {
                looks.push(key);
            }
        }
        assert!(looks.len() >= 6, "{looks:?}");
    }

    /// Owner: plain cruising smiles faintly now and then, as one of life's rare gestures.
    #[test]
    fn plain_cruising_smiles_faintly_now_and_then() {
        let (mut face, _) = player(&plain(), 1.0);
        let (mut smile, mut content, mut frames, mut total) = (0.0_f32, 0.0_f32, 0, 0);
        for _ in 0..(3000.0 / DT) as usize {
            let out = face.step(DT, &plain());
            if out.scene == Scene::Cruise {
                total += 1;
                let lid_b = face.rig.face[F::LidB as usize].t;
                smile = smile.max(lid_b);
                content = content.max(face.rig.face[F::Merry as usize].t);
                frames += usize::from(lid_b > 0.2);
            }
        }
        assert!(smile > 0.28, "smile {smile}");
        assert!(content > 0.98, "the open-eyed one {content}");
        // faint and rare: a few seconds now and then, never most of the drive
        assert!(
            frames >= 20 && frames * 10 < total,
            "{frames} of {total} frames"
        );
    }

    /// R4 Major 1: the navigation still says section while its target lets go: the section looks,
    /// their clock and the no-smile rule hold on.
    #[test]
    fn a_section_whose_target_lets_go_keeps_its_looks_and_never_smiles() {
        const CRUISE_SMILE_CYCLE: f32 = 21.0;
        let let_go = Signals {
            section_hold: false,
            section_active: true,
            ..plain()
        };
        let (mut face, _) = player(&section(), 3.0);
        let mut last = 0.0_f32;
        for i in 0..(f64::from(CRUISE_SMILE_CYCLE) * 1.5 / DT) as i64 {
            let s = Signals {
                radar_frame: Some(i),
                lead: true,
                lead_d: 60.0,
                lead_v: 20.0,
                ..let_go
            };
            let out = face.step(DT, &s);
            let age = out.overlays.section_age.expect("still in the section");
            assert!(age > last, "the section clock runs on: {age} after {last}");
            last = age;
            // The released target rolls the set speed in once; the rest is the section's face.
            if out.scene != Scene::Cruise {
                assert_eq!(out.scene, Scene::Speedup);
                continue;
            }
            let tg = targets(&out, &DAY);
            assert_eq!(
                tg.face[F::LidB as usize],
                0.0,
                "a smile in a section at {i}"
            );
            // the section's looks, not the far lead's wide-open stare
            let mut alone = out;
            alone.overlays.focus = false;
            for key in [F::LidT, F::Eh, F::Gx, F::Gy, F::Sour, F::Droop] {
                let own = targets(&alone, &DAY).face[key as usize];
                assert_eq!(tg.face[key as usize], own, "{key:?} {i}");
            }
        }
    }

    /// R4 Major 2: carrot-man drops the section's HDA target a frame after the car's flag falls;
    /// the end still counts. A target that stays is a camera: no cheer.
    #[test]
    fn a_section_end_survives_a_lagging_hda_target() {
        let lagging = Signals {
            section_hold: false,
            section_active: false,
            face_detected: true,
            ..camera()
        };
        let (mut face, _) = player(&section(), 5.0);
        face.step(DT, &lagging);
        let mut cheered = false;
        for _ in 0..240 {
            cheered |= face.step(DT, &plain()).overlays.section_cheer.is_some();
        }
        assert!(cheered, "the end was dropped");
        let (mut face, _) = player(&section(), 5.0);
        let mut cheered = false;
        for _ in 0..40 {
            cheered |= face.step(DT, &lagging).overlays.section_cheer.is_some();
        }
        for _ in 0..240 {
            cheered |= face.step(DT, &plain()).overlays.section_cheer.is_some();
        }
        assert!(
            !cheered,
            "a camera ahead after the section is a new slowdown"
        );
    }

    /// Owner: the faint smile keeps the eyes compact.
    #[test]
    fn the_faint_smile_keeps_the_eyes_compact() {
        let (mut face, _) = player(&plain(), 1.0);
        let mut seen = false;
        for _ in 0..(3000.0 / DT) as usize {
            let out = face.step(DT, &plain());
            let tg = &face.rig.face;
            if out.scene == Scene::Cruise && tg[F::LidB as usize].t > 0.29 {
                seen = true;
                let (eh, ew) = (tg[F::Eh as usize].t, tg[F::Ew as usize].t);
                assert!(eh <= 74.0 && ew <= 67.0, "eh {eh} ew {ew}");
            }
        }
        assert!(seen);
    }
}
