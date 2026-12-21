//! mici robot face: the default onroad view (owner decision D1, 2026-12-11). A tap on the road view
//! switches between the face and the camera view; only the visible one is rendered.
//! The face itself is the `openpilot-mici-face` crate, shared with Road Viewer; here are its inputs,
//! touch, demos and the device's renderer.
pub mod demo;
mod device;
pub mod signals;
#[cfg(test)]
mod tests;

use crate::context::Context;
use crate::paint::{color, label, Label};
use device::{Device, Scratch};
use director::Output;
pub use openpilot_mici_face::{
    bump, cue, director, glyph_data, glyphs, math, paint, pass, rig, scene, targets, yoke,
};
use openpilot_mici_face::{player::fit, FacePlayer};
use openpilot_startup_ui::renderer::{RenderTarget, Renderer, TargetPaint, TextureFilter};
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{measure, Horizontal},
    Error,
};
use paint::Pen;
use signals::Signals;
use targets::DAY;

/// What a tap on the mici road view does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tap {
    /// Onroad in face mode: forward tap to the face (sleep/doze wake only).
    Face,
    /// Onroad in camera view: no view toggle (moved to Carrot Web `ShowMiciFace`).
    Ignore,
    /// Offroad: the existing behaviour, scroll back to home.
    Home,
}
/// Offroad taps keep going home. Onroad face taps only wake a dozing/sleeping face;
/// switching between face and camera views is controlled via Carrot Web (`ShowMiciFace`).
pub fn on_tap(face_mode: bool, started: bool) -> Tap {
    if !started {
        Tap::Home
    } else if face_mode {
        Tap::Face
    } else {
        Tap::Ignore
    }
}

/// Long-press petting threshold (0.5 s), max hold cap (8.0 s, anti-stuck), and max finger travel (< 18 px).
pub const PET_HOLD_SECS: f64 = 0.5;
pub const PET_MAX_HOLD_SECS: f64 = 8.0;
pub const PET_MAX_MOVE_PX: f32 = 18.0;

/// Tracks press/move/hold/release on the mici face without colliding with `Scroller` horizontal swipes.
#[derive(Clone, Copy, Debug, Default)]
pub struct FaceTouch {
    down: Option<(Point, f64)>,
    moved: bool,
    petting: bool,
    pet_expired: bool,
}

impl FaceTouch {
    pub fn on_press(&mut self, pos: Point, now: f64, face: &mut FaceView) {
        face.player.replay_active_badge();
        // Unconditionally clear any stale petting state from a lost pointer-UP before starting fresh.
        self.petting = false;
        self.pet_expired = false;
        face.end_pet(now, true);
        self.down = Some((pos, now));
        self.moved = false;
    }

    pub fn on_move(&mut self, pos: Point, now: f64, face: &mut FaceView) {
        if let Some((start, _)) = self.down {
            let dx = pos.x - start.x;
            let dy = pos.y - start.y;
            if dx * dx + dy * dy >= PET_MAX_MOVE_PX * PET_MAX_MOVE_PX {
                self.moved = true;
                self.down = None;
                self.petting = false;
                face.end_pet(now, true);
            }
        }
    }

    pub fn update(&mut self, pressed: bool, interaction_gate: bool, now: f64, face: &mut FaceView) {
        if !pressed || !interaction_gate {
            // Preserve the smooth 0.35 s release tail after a normal `on_release` (where `down` and
            // `petting` are already cleared and `interaction_gate` is still true).
            if self.petting || self.down.is_some() || !interaction_gate {
                let immediate = !interaction_gate || !self.petting;
                self.petting = false;
                face.end_pet(now, immediate);
            }
            self.down = None;
            self.moved = false;
            self.pet_expired = false;
            return;
        }
        if let Some((_, start)) = self.down {
            if !self.moved && now.is_finite() {
                let held = now - start;
                if held >= PET_MAX_HOLD_SECS {
                    if self.petting {
                        self.petting = false;
                        face.end_pet(now, false);
                    }
                    self.pet_expired = true;
                } else if !self.pet_expired && held >= PET_HOLD_SECS - 1e-6 && face.hold_pet(now) {
                    self.petting = true;
                }
            }
        }
    }

    pub fn on_release(&mut self, now: f64, face: &mut FaceView) -> bool {
        if self.petting {
            self.petting = false;
            self.down = None;
            self.moved = false;
            self.pet_expired = false;
            face.end_pet(now, false);
            return false;
        }
        let expired = self.pet_expired;
        let short_tap = self.down.is_some() && !self.moved && !expired;
        self.down = None;
        self.moved = false;
        self.pet_expired = false;
        if !expired {
            face.end_pet(now, true);
        }
        if short_tap {
            face.on_tap(now)
        } else {
            false
        }
    }

    pub fn reset(&mut self, now: f64, face: &mut FaceView) {
        self.petting = false;
        self.pet_expired = false;
        face.end_pet(now, true);
        self.down = None;
        self.moved = false;
    }
}

pub struct FaceView {
    player: FacePlayer,
    demo: demo::FaceDemo,
    lights: crate::signal_display::Reader,
    scratch: Scratch,
    supersample: Option<Supersample>,
    supersample_failed: bool,
    stats: Option<FrameStats>,
    /// Last frame's director output (scene, overlays) for callers and tests.
    pub output: Option<Output>,
}

/// Frame pacing seen by the face: start-to-start gaps (include the swap wait, so GPU stalls show up)
/// and the CPU time spent recording the face.
#[derive(Default)]
struct FrameStats {
    window: Option<std::time::Instant>,
    last: Option<std::time::Instant>,
    frames: u32,
    hitches: u32,
    gap_max: f64,
    draw_sum: f64,
    draw_max: f64,
}

impl FrameStats {
    fn record(&mut self, start: std::time::Instant) {
        let draw = start.elapsed().as_secs_f64() * 1000.0;
        if let Some(last) = self.last {
            let gap = start.duration_since(last).as_secs_f64() * 1000.0;
            self.gap_max = self.gap_max.max(gap);
            if gap > 75.0 {
                self.hitches += 1;
            }
        }
        self.last = Some(start);
        self.frames += 1;
        self.draw_sum += draw;
        self.draw_max = self.draw_max.max(draw);
        let window = *self.window.get_or_insert(start);
        let span = start.duration_since(window).as_secs_f64();
        if span >= 5.0 {
            eprintln!(
                "mici face stats: fps={:.1} gap_max={:.0}ms hitches>75ms={} draw_avg={:.1}ms draw_max={:.1}ms",
                f64::from(self.frames - 1) / span,
                self.gap_max,
                self.hitches,
                self.draw_sum / f64::from(self.frames),
                self.draw_max,
            );
            *self = Self {
                window: Some(start),
                last: Some(start),
                frames: 1,
                ..Self::default()
            };
        }
    }
}

/// Double-size face target, drawn back with bilinear filtering.
struct Supersample {
    size: (i32, i32),
    target: RenderTarget,
}

impl Supersample {
    fn new(r: &mut Renderer, size: (i32, i32)) -> Result<Self, Error> {
        let target = r.render_target(size)?;
        r.target_filter(&target, TextureFilter::Bilinear)?;
        Ok(Self { size, target })
    }

    /// Copies the target into `rect` (the painter fills the whole face opaque, so no blending).
    fn draw(&self, r: &mut Renderer, rect: Rect) -> Result<(), Error> {
        const GL_ONE: i32 = 1;
        const GL_FUNC_ADD: i32 = 0x8006;
        r.custom_blend(GL_ONE, 0, GL_FUNC_ADD);
        // render textures are stored bottom-up: flip the source
        let drawn = r.target_texture(
            &self.target,
            TargetPaint {
                source: Rect {
                    x: 0.0,
                    y: 0.0,
                    width: self.size.0 as f32,
                    height: -(self.size.1 as f32),
                },
                destination: rect,
                origin: Point { x: 0.0, y: 0.0 },
                rotation: 0.0,
                tint: color(255, 255, 255, 255),
            },
        );
        r.end_blend();
        drawn
    }
}

fn face_rect(rect: Rect) -> openpilot_mici_face::canvas::Rect {
    openpilot_mici_face::canvas::Rect {
        x: rect.x,
        y: rect.y,
        width: rect.width,
        height: rect.height,
    }
}

impl Default for FaceView {
    fn default() -> Self {
        Self::new()
    }
}

impl FaceView {
    pub fn new() -> Self {
        Self {
            player: FacePlayer::new(),
            demo: demo::FaceDemo::new(),
            lights: Default::default(),
            scratch: Scratch::default(),
            supersample: None,
            supersample_failed: false,
            // diagnostics only: `MICI_FACE_STATS=1` logs frame pacing every 5 s
            stats: (std::env::var("MICI_FACE_STATS").as_deref() == Ok("1"))
                .then(FrameStats::default),
            output: None,
        }
    }

    /// Handles an onroad tap on the face (wakes from stop/park doze/sleep, or triggers tap/tickle).
    pub fn on_tap(&mut self, now: f64) -> bool {
        self.player.director.on_tap(now)
    }

    /// Sustains a 0.5 s long-press petting interaction on the face.
    pub fn hold_pet(&mut self, now: f64) -> bool {
        self.player.director.hold_pet(now)
    }

    /// Ends or cancels the petting interaction (release or horizontal swipe).
    pub fn end_pet(&mut self, now: f64, immediate: bool) {
        self.player.director.end_pet(now, immediate)
    }

    /// Background sync called every UI tick even when the face is scrolled offscreen (e.g. clock/home).
    /// Ensures ignition OFF resets greeting/30-min timers and non-Park driving time stays accurate.
    pub fn sync_background(
        &mut self,
        now: f64,
        started: bool,
        demo_blocked: bool,
        started_time: f64,
        non_park_fresh: bool,
    ) -> demo::DemoTransition {
        self.player
            .director
            .sync_background(now, started, started_time, non_park_fresh);
        let was_demo = self.demo.is_active();
        let transition = self.demo.sync(now, started, demo_blocked);
        if transition == demo::DemoTransition::Activate {
            if !was_demo {
                // Start from the calm face, so even the first demo plays its entrance.
                self.reset_rig_state();
                self.player
                    .rig
                    .update(0.0, 0.0, targets::targets(&self.demo.calm(), &DAY));
            }
            // Pressing the same button again replays its graphics too.
            self.player.rig.cues = cue::Cues::new();
            self.player.rig.restart_number();
        }
        if was_demo && !self.demo.is_active() {
            self.reset_rig_state();
        }
        transition
    }

    pub fn demo_active(&self) -> bool {
        self.demo.is_active()
    }

    pub fn stop_demo(&mut self) {
        let was_demo = self.demo.is_active();
        self.demo.stop();
        if was_demo {
            self.reset_rig_state();
        }
    }

    fn reset_rig_state(&mut self) {
        self.player.reset_pose();
        self.output = None;
    }

    /// The face shares its existing atlas with the dimmed offroad overlay.
    pub(crate) fn offroad_label(
        &self,
        draw: &mut dyn Draw,
        rect: Rect,
        text: &str,
    ) -> Result<(), Error> {
        let mut scratch = Scratch::default();
        let drawn = self.player.painter.offroad_label(
            &mut Device::new(draw, &mut scratch),
            face_rect(rect),
            text,
        );
        drawn.map_err(|e| scratch.error(e))
    }

    /// Reads the live state and draws one frame into `rect`.
    pub fn render(
        &mut self,
        context: &Context,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        self.render_live(
            &context.ui.borrow(),
            &context.messages.borrow().state,
            rect,
            now,
            draw,
        )
    }

    fn render_live(
        &mut self,
        ui: &crate::state::UiState,
        state: &openpilot_messaging::state::State,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let signals = signals::read(ui, state, &mut self.lights);
        self.render_signals(signals, rect, now, draw)?;
        // Draw after the opaque supersampled face. No fade or hold across a change to Critical.
        let steer_sat_visible = self
            .output
            .is_some_and(|out| out.scene == scene::Scene::SteerSat);
        if let Some((title, reason)) = signals::prompt(ui, state, steer_sat_visible) {
            Self::draw_prompt(draw, rect, title, reason)?;
        }
        Ok(())
    }

    fn draw_prompt(
        draw: &mut dyn Draw,
        rect: Rect,
        title: &str,
        reason: &str,
    ) -> Result<(), Error> {
        let height = if reason.is_empty() { 56.0 } else { 88.0 };
        let panel = Rect {
            y: rect.y + rect.height - height,
            height,
            ..rect
        };
        draw.rounded(panel, 0.0, color(0, 0, 0, 255))?;
        let mut line = |text: &str, y, height, size, color| {
            let area = Rect {
                x: rect.x + 24.0,
                y: panel.y + y,
                width: rect.width - 48.0,
                height,
            };
            let width = measure(draw, Font::Display, text, size, 0.0).x;
            let size = if width > area.width {
                (size * f64::from(area.width / width)).max(22.0)
            } else {
                size
            };
            label(
                draw,
                area,
                Label {
                    font: Font::Display,
                    horizontal: Horizontal::Center,
                    color,
                    ..Label::new(text, size)
                },
            )
        };
        line(title, 0.0, 44.0, 36.0, paint::rgba(DAY.amber, 1.0))?;
        if !reason.is_empty() {
            line(reason, 44.0, 36.0, 28.0, color(255, 255, 255, 255))?;
        }
        Ok(())
    }

    /// Draws one frame from explicit signals; returns the number of draw calls.
    pub fn render_signals(
        &mut self,
        signals: Signals,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<usize, Error> {
        let start = std::time::Instant::now();
        let result = self.render_frame(signals, rect, now, draw);
        if let Some(stats) = self.stats.as_mut() {
            stats.record(start);
        }
        result
    }

    fn render_frame(
        &mut self,
        signals: Signals,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<usize, Error> {
        let out = if !signals.started && self.demo.is_active() {
            let out = self.demo.step(now);
            let (pick, age) = self.demo.variation(now, &out);
            self.player.show_demo(now, &out, pick, age);
            out
        } else {
            self.player.step_at(now, &signals)
        };
        self.player
            .prepare(&mut Device::new(&mut *draw, &mut self.scratch));
        let (ox, oy, s) = fit(face_rect(rect));
        // The device rasterises without anti-aliasing: paint into a 2× target and draw it back with
        // bilinear filtering (a 2×2 box filter per screen pixel). Plain painting where there is no
        // native renderer (tests) or the target cannot be made.
        let size = (
            (rect.width * 2.0).round() as i32,
            (rect.height * 2.0).round() as i32,
        );
        let mut ss = false;
        if !self.supersample_failed && size.0 > 2 && size.1 > 2 {
            if let Some(r) = draw.native_renderer() {
                if self.supersample.as_ref().is_none_or(|t| t.size != size) {
                    self.supersample = None;
                    match Supersample::new(r, size) {
                        Ok(t) => self.supersample = Some(t),
                        Err(e) => {
                            eprintln!("mici face: supersampling off ({e:?})");
                            self.supersample_failed = true;
                        }
                    }
                }
                if let Some(t) = self.supersample.as_ref() {
                    match r.offscreen_begin(&t.target) {
                        Ok(()) => ss = true,
                        Err(e) => {
                            eprintln!("mici face: supersampling off ({e:?})");
                            self.supersample_failed = true;
                        }
                    }
                }
            }
        }
        let calls = {
            let mut device = Device::new(&mut *draw, &mut self.scratch);
            let mut pen = Pen {
                draw: &mut device,
                ox: if ss { (ox - rect.x) * 2.0 } else { ox },
                oy: if ss { (oy - rect.y) * 2.0 } else { oy },
                s: if ss { s * 2.0 } else { s },
                calls: 0,
            };
            let painted = self.player.paint(&mut pen, false);
            (painted, pen.calls)
        };
        if ss {
            if let (Some(t), Some(r)) = (self.supersample.as_ref(), draw.native_renderer()) {
                r.offscreen_end();
                if let Err(e) = t.draw(r, rect) {
                    eprintln!("mici face: supersampling off ({e:?})");
                    self.supersample_failed = true;
                }
            }
        }
        calls.0.map_err(|e| self.scratch.error(e))?;
        let calls = calls.1;
        self.output = Some(out);
        Ok(calls)
    }
}
