//! mici robot face: the default onroad view (owner decision D1, 2026-12-11). A tap on the road view
//! switches between the face and the camera view; only the visible one is rendered.
//! Signals → Director (scene) → targets → spring Rig → vector Painter.
pub mod director;
pub mod math;
pub mod paint;
pub mod rig;
pub mod scene;
pub mod signals;
pub mod targets;
#[cfg(test)]
mod tests;
mod yoke;
mod yoke_data;

use crate::context::Context;
use director::{Director, Output};
use openpilot_ui_framework::{
    draw::{Draw, PixelBuffer, TextureResource},
    geometry::Rect,
    Error,
};
use paint::{Painter, Pen, H, W};
use rig::{Rig, F};
use signals::Signals;
use targets::DAY;

/// What a tap on the mici road view does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tap {
    /// Onroad: switch between the face and the camera view (new face mode).
    Toggle(bool),
    /// Offroad: the existing behaviour, scroll back to home.
    Home,
}
/// Onroad taps toggle the view; offroad taps keep going home. Swipes never reach here: the scroller
/// closes the widget's interaction gate while dragging, so a swipe produces no release.
pub fn on_tap(face_mode: bool, started: bool) -> Tap {
    if started {
        Tap::Toggle(!face_mode)
    } else {
        Tap::Home
    }
}

/// The idle clock wraps here so f32 animation time keeps sub-millisecond precision.
const CLOCK_WRAP: f64 = 7400.0;

pub struct FaceView {
    director: Director,
    rig: Rig,
    painter: Painter,
    yoke: Option<Box<dyn TextureResource>>,
    yoke_failed: bool,
    last: Option<f64>,
    clock: f64,
    badge: director::Badge,
    /// Last frame's director output (scene, overlays) for callers and tests.
    pub output: Option<Output>,
}

impl Default for FaceView {
    fn default() -> Self {
        Self::new()
    }
}

impl FaceView {
    pub fn new() -> Self {
        Self {
            director: Director::new(),
            rig: Rig::new(),
            painter: Painter::new(),
            yoke: None,
            yoke_failed: false,
            last: None,
            clock: 0.0,
            badge: director::Badge::Hidden,
            output: None,
        }
    }

    /// Reads the live state and draws one frame into `rect`.
    pub fn render(
        &mut self,
        context: &Context,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let signals = {
            let ui = context.ui.borrow();
            let messages = context.messages.borrow();
            Signals::read(&ui, &messages.state)
        };
        self.render_signals(signals, rect, now, draw).map(|_| ())
    }

    /// Draws one frame from explicit signals; returns the number of draw calls.
    pub fn render_signals(
        &mut self,
        signals: Signals,
        rect: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<usize, Error> {
        let out = self.director.step(now, signals);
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
        let targets = targets::targets(&out, &DAY);
        if targets.badge != self.badge {
            if self.badge != director::Badge::Hidden {
                if let Some(spring) = self.rig.face.get_mut(F::GpuS as usize) {
                    spring.x = 0.72;
                }
            }
            self.badge = targets.badge;
        }
        let wheel = targets.face.get(F::Wh as usize).copied().unwrap_or(0.0) > 0.0;
        self.rig.update(dt as f32, out.t, targets);
        if wheel && self.yoke.is_none() && !self.yoke_failed {
            let rgba = yoke::rasterize();
            match draw.upload_pixels(PixelBuffer {
                dimensions: (yoke::WIDTH as i32, yoke::HEIGHT as i32),
                rgba: &rgba,
            }) {
                Ok(texture) => self.yoke = Some(texture),
                Err(_) => self.yoke_failed = true,
            }
        }
        let yoke = self.yoke.as_ref().map(|texture| {
            let (w, h) = texture.dimensions();
            (texture.id(), w as f32, h as f32)
        });
        let s = (rect.width / W).min(rect.height / H);
        let s = if s.is_finite() && s > 0.0 { s } else { 1.0 };
        let mut pen = Pen {
            draw,
            ox: rect.x + (rect.width - W * s) / 2.0,
            oy: rect.y + (rect.height - H * s) / 2.0,
            s,
            calls: 0,
        };
        self.painter
            .paint(&mut pen, &self.rig, &DAY, self.clock as f32, yoke)?;
        self.output = Some(out);
        Ok(pen.calls)
    }
}
