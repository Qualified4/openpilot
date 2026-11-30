//! Passive pearl-eye DM character shared by C3 and C4, ported from ccnc-hda1
//! onroad/driver_preview.py (3cbdb29da). No camera consumer and no card box.
pub mod policy;
#[cfg(test)]
mod tests;
use crate::{context::Context, paint::color, state::messages};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::driver_monitoring_state::MonitoringPolicy;
use openpilot_ui_framework::{
    draw::{Draw, TextDraw},
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    Error,
};
use policy::{DriverSample, EyeExpression, Frame, Kind, Tracker};

const PEARL: u32 = color(244, 237, 223, 255);
const PUPIL: u32 = color(58, 53, 48, 255);
const SHADOW: u32 = color(15, 17, 22, 210);
const UNKNOWN: u32 = color(145, 145, 153, 220);
const WARNING: u32 = color(255, 151, 105, 255);
const HANDS: u32 = color(160, 204, 229, 255);

/// Read-only onroad DM eyes. It neither writes IsDriverViewEnabled nor handles touches.
pub struct DriverPreview {
    context: Context,
    compact: bool,
    started_frame: i64,
    tracker: Tracker,
}
impl DriverPreview {
    pub fn new(context: Context) -> Self {
        let compact = !context.big;
        Self {
            context,
            compact,
            started_frame: -1,
            tracker: Tracker::default(),
        }
    }
    pub fn draw_onroad(
        &mut self,
        parent: Rect,
        alert_visible: bool,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<bool, crate::Error> {
        let (visible, started_frame) = {
            let ui = self.context.ui.borrow();
            let sm = self.context.messages.borrow();
            (
                ui.started
                    && (messages::selfdrive_state(&sm.state)?.get_enabled()
                        || ui.realtime.value.always_on_dm)
                    && !alert_visible,
                ui.started_frame,
            )
        };
        // Parent views may not call us at all while offroad.
        if self.started_frame != started_frame {
            self.started_frame = started_frame;
            self.tracker.reset();
        }
        if !visible {
            self.tracker.reset();
            return Ok(false);
        }
        let frame = self.frame(now, started_frame)?;
        let (kind, label) = self.tracker.update(&frame);
        let rect = policy::rect(
            f64::from(parent.x),
            f64::from(parent.y),
            f64::from(parent.width),
            f64::from(parent.height),
            self.compact,
        );
        paint(
            draw,
            rect,
            self.compact,
            kind,
            label,
            self.tracker.expression,
        )?;
        Ok(true)
    }

    fn frame(&self, now: f64, started_frame: i64) -> Result<Frame, crate::Error> {
        let sm = self.context.messages.borrow();
        let fresh = |service| -> Result<bool, crate::Error> {
            let topic = sm.state.topic(service)?;
            Ok(topic.valid
                && topic.alive
                && topic.receive_frame > started_frame
                && policy::sample_fresh(now, topic.log_mono_time.to_f64().unwrap_or(0.0) / 1e9))
        };
        let dm = messages::driver_monitoring_state(&sm.state)?;
        let vision = dm.get_vision_policy_state()?;
        let model = messages::driver_state(&sm.state)?;
        let is_rhd = dm.get_is_r_h_d();
        let driver = if is_rhd {
            model.get_right_driver_data()?
        } else {
            model.get_left_driver_data()?
        };
        let list = |values: capnp::primitive_list::Reader<'_, f32>| -> Vec<f64> {
            values.iter().map(f64::from).collect()
        };
        Ok(Frame {
            now,
            monitoring_fresh: fresh("driverMonitoringState")?,
            driver_fresh: fresh("driverStateV2")?,
            frame_id: model.get_frame_id(),
            camera_unavailable: dm.get_camera_unavailable(),
            face_detected: vision.get_face_detected(),
            distracted: vision.get_is_distracted(),
            lockout: dm.get_lockout() || dm.get_always_on_lockout(),
            wheel_policy: dm.get_active_policy()? == MonitoringPolicy::Wheeltouch,
            is_rhd,
            driver: DriverSample {
                orientation: list(driver.get_face_orientation()?),
                orientation_std: list(driver.get_face_orientation_std()?),
                left_eye: f64::from(driver.get_left_eye_prob()),
                right_eye: f64::from(driver.get_right_eye_prob()),
                left_blink: f64::from(driver.get_left_blink_prob()),
                right_blink: f64::from(driver.get_right_blink_prob()),
                sunglasses: f64::from(driver.get_sunglasses_prob()),
            },
        })
    }
}

fn rounded(draw: &mut dyn Draw, r: [f64; 4], segments: i32, tint: u32) -> Result<(), Error> {
    let [x, y, width, height] = r.map(float);
    draw.rounded_segments(
        Rect {
            x,
            y,
            width,
            height,
        },
        1.0,
        segments,
        tint,
        false,
    )
}

fn point(x: f64, y: f64) -> Point {
    Point {
        x: float(x),
        y: float(y),
    }
}

/// Draws the eyes (or the wheel glyph) and the status label inside `rect`.
pub fn paint(
    draw: &mut dyn Draw,
    rect: [f64; 4],
    compact: bool,
    kind: Kind,
    label: &str,
    expression: Option<EyeExpression>,
) -> Result<(), Error> {
    let [rx, ry, rw, rh] = rect;
    let tint = match kind {
        Kind::Tracking => PEARL,
        Kind::Warning => WARNING,
        Kind::Wheel => HANDS,
        Kind::Waiting | Kind::Searching => UNKNOWN,
    };
    let (label_h, font_size) = if compact { (16.0, 11.0) } else { (32.0, 21.0) };
    let scale = (rw / 154.0).min((rh - label_h - 8.0) / 90.0);
    let (cx, cy) = (rx + rw / 2.0, ry + (rh - label_h) * 0.47);
    if kind == Kind::Wheel {
        let radius = 24.0 * scale;
        draw.circle_lines(
            (cx.to_i32().unwrap_or(0), cy.to_i32().unwrap_or(0)),
            float(radius),
            tint,
        )?;
        for (dx, dy) in [(-0.9, -0.2), (0.9, -0.2), (0.0, 0.9)] {
            draw.line(
                point(cx, cy),
                point(cx + dx * radius, cy + dy * radius),
                float((2.0 * scale).max(1.0)),
                tint,
            )?;
        }
    } else {
        for left in [true, false] {
            let ex = cx + if left { -29.0 } else { 29.0 } * scale;
            let known = expression.is_some_and(|e| if left { e.left_known } else { e.right_known });
            let openness = match expression {
                Some(e) if known => {
                    if left {
                        e.left_open
                    } else {
                        e.right_open
                    }
                }
                _ => 0.08,
            };
            paint_eye(draw, ex, cy, scale, openness, known, expression, tint)?;
            if kind == Kind::Warning {
                let direction = if left { 1.0 } else { -1.0 };
                draw.line(
                    point(ex - 14.0 * scale, cy - (35.0 + direction * 3.0) * scale),
                    point(ex + 14.0 * scale, cy - (35.0 - direction * 3.0) * scale),
                    float((3.0 * scale).max(2.0)),
                    tint,
                )?;
            }
        }
    }
    let width = f64::from(text_layout::measure(draw, Font::Bold, label, font_size, 0.0).x);
    let (px, py) = (rx + (rw - width) / 2.0, ry + rh - label_h);
    let size = float(font_size * draw.font_scale());
    for (position, tint) in [(point(px + 1.0, py + 1.0), SHADOW), (point(px, py), tint)] {
        draw.text(TextDraw {
            font: Font::Bold,
            text: label,
            position,
            size,
            spacing: 0.0,
            color: tint,
        })?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn paint_eye(
    draw: &mut dyn Draw,
    cx: f64,
    cy: f64,
    scale: f64,
    openness: f64,
    known: bool,
    expression: Option<EyeExpression>,
    tint: u32,
) -> Result<(), Error> {
    let (width, height) = (42.0 * scale, (54.0 * openness).max(4.0) * scale);
    let eye = if known || tint == WARNING {
        tint
    } else {
        UNKNOWN
    };
    // Only the eyes get a narrow dark silhouette; there is no camera/card box.
    rounded(
        draw,
        [
            cx - width / 2.0 - scale,
            cy - height / 2.0 - scale,
            width + 2.0 * scale,
            height + 2.0 * scale,
        ],
        12,
        SHADOW,
    )?;
    rounded(
        draw,
        [cx - width / 2.0, cy - height / 2.0, width, height],
        12,
        eye,
    )?;
    if let Some(e) = expression.filter(|_| known && openness > 0.22) {
        let (pw, ph) = (width * 0.43, height * 0.48);
        let (px, py) = (cx + e.x * width * 0.16, cy + e.y * height * 0.12);
        rounded(draw, [px - pw / 2.0, py - ph / 2.0, pw, ph], 10, PUPIL)?;
        draw.circle(
            point(px + pw * 0.16, py - ph * 0.2),
            float(pw.min(ph) * 0.14),
            PEARL,
        )?;
    }
    Ok(())
}
