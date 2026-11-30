//! Read-only presentation policy for the onroad DM eyes, ported from ccnc-hda1
//! selfdrive/ui/dm_preview.py and the state handling of onroad/driver_preview.py.
pub const PREVIEW_MAX_AGE: f64 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Waiting,
    Warning,
    Wheel,
    Searching,
    Tracking,
}

pub struct Input {
    pub monitoring_fresh: bool,
    pub camera_unavailable: bool,
    pub driver_fresh: bool,
    pub face_detected: bool,
    pub distracted: bool,
    pub lockout: bool,
    pub wheel_policy: bool,
}

pub fn sample_fresh(now: f64, timestamp: f64) -> bool {
    timestamp > 0.0 && (0.0..PREVIEW_MAX_AGE).contains(&(now - timestamp))
}

pub fn state(input: &Input) -> (Kind, &'static str) {
    if !input.monitoring_fresh {
        (Kind::Waiting, "DM CHECK")
    } else if input.lockout {
        (Kind::Warning, "DM LIMIT")
    } else if input.camera_unavailable {
        (Kind::Wheel, "DM HANDS")
    } else if !input.driver_fresh {
        (Kind::Waiting, "DM CHECK")
    } else if !input.face_detected {
        (Kind::Searching, "DM FACE?")
    } else if input.distracted {
        (Kind::Warning, "DM ALERT")
    } else if input.wheel_policy {
        (Kind::Wheel, "DM HANDS")
    } else {
        (Kind::Tracking, "DM FACE")
    }
}

pub fn rect(x: f64, y: f64, width: f64, height: f64, compact: bool) -> [f64; 4] {
    if compact {
        // D ends at x+373; the 60px side strip begins at x+476 on C4.
        [x + width - 154.0, y + height - 96.0, 84.0, 84.0]
    } else {
        [x + 40.0, y + 220.0, 260.0, 180.0]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EyeExpression {
    pub x: f64,
    pub y: f64,
    pub left_open: f64,
    pub right_open: f64,
    pub left_known: bool,
    pub right_known: bool,
}

/// The driverStateV2 driver fields the eyes read, widened from cereal float32.
#[derive(Clone, Debug, PartialEq)]
pub struct DriverSample {
    pub orientation: Vec<f64>,
    pub orientation_std: Vec<f64>,
    pub left_eye: f64,
    pub right_eye: f64,
    pub left_blink: f64,
    pub right_blink: f64,
    pub sunglasses: f64,
}

/// Mirror head pose into cartoon pupils; this is not measured ocular gaze.
/// Eye confidence and sunglasses gate blink display only, never monitoring policy.
/// Unknown eyes have no pupil and are distinct from a measured closed eyelid.
pub fn eye_expression(driver: &DriverSample) -> EyeExpression {
    let (orientation, uncertainty) = (&driver.orientation, &driver.orientation_std);
    let pose_known = orientation.len() == 3
        && uncertainty.len() == 3
        && orientation.iter().chain(uncertainty).all(|v| v.is_finite())
        && uncertainty[..2].iter().all(|v| (0.0..0.3).contains(v));
    let (x, y) = if pose_known {
        (
            (-orientation[1] / 0.6).clamp(-1.0, 1.0),
            (orientation[0] / 0.5).clamp(-1.0, 1.0),
        )
    } else {
        (0.0, 0.0)
    };
    let glasses = driver.sunglasses;
    let eyelid = |confidence: f64, blink: f64| {
        let known = (0.0..0.9).contains(&glasses)
            && confidence > 0.65
            && confidence <= 1.0
            && (0.0..=1.0).contains(&blink);
        if known {
            ((1.0 - blink).max(0.08), true)
        } else {
            (1.0, false)
        }
    };
    let (left_open, left_known) = eyelid(driver.left_eye, driver.left_blink);
    let (right_open, right_known) = eyelid(driver.right_eye, driver.right_blink);
    EyeExpression {
        x,
        y,
        left_open,
        right_open,
        left_known,
        right_known,
    }
}

pub fn smooth_expression(
    previous: Option<EyeExpression>,
    target: EyeExpression,
    dt: f64,
) -> EyeExpression {
    let Some(previous) = previous else {
        return target;
    };
    let dt = dt.clamp(0.0, 0.1);
    let alpha = 1.0 - (-dt / 0.08).exp();
    let eyelid = |old: f64, new: f64, was_known: bool, known: bool| {
        if !known || !was_known {
            return new;
        }
        // Closing follows a brief model blink quickly; opening softens over ~60 ms.
        let weight = 1.0 - (-dt / if new < old { 0.018 } else { 0.06 }).exp();
        old + weight * (new - old)
    };
    EyeExpression {
        x: previous.x + alpha * (target.x - previous.x),
        y: previous.y + alpha * (target.y - previous.y),
        left_open: eyelid(
            previous.left_open,
            target.left_open,
            previous.left_known,
            target.left_known,
        ),
        right_open: eyelid(
            previous.right_open,
            target.right_open,
            previous.right_known,
            target.right_known,
        ),
        left_known: target.left_known,
        right_known: target.right_known,
    }
}

/// One frame of the inputs DriverPreview reads from SubMaster.
pub struct Frame {
    pub now: f64,
    pub monitoring_fresh: bool,
    pub driver_fresh: bool,
    pub frame_id: u32,
    pub camera_unavailable: bool,
    pub face_detected: bool,
    pub distracted: bool,
    pub lockout: bool,
    pub wheel_policy: bool,
    pub is_rhd: bool,
    /// The driver seat selected by `is_rhd`.
    pub driver: DriverSample,
}

/// Expression state carried between frames; never retains a pose after lost/stale data.
#[derive(Default)]
pub struct Tracker {
    pub expression: Option<EyeExpression>,
    driver_side: Option<bool>,
    draw_time: f64,
    model_frame: Option<u32>,
    model_progress: f64,
}

impl Tracker {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(&mut self, frame: &Frame) -> (Kind, &'static str) {
        let now = frame.now;
        if frame.driver_fresh && self.model_frame != Some(frame.frame_id) {
            self.model_frame = Some(frame.frame_id);
            self.model_progress = now;
        }
        let driver_fresh = frame.driver_fresh && now - self.model_progress < PREVIEW_MAX_AGE;
        let (kind, label) = state(&Input {
            monitoring_fresh: frame.monitoring_fresh,
            camera_unavailable: frame.camera_unavailable,
            driver_fresh,
            face_detected: frame.face_detected,
            distracted: frame.distracted,
            lockout: frame.lockout,
            wheel_policy: frame.wheel_policy,
        });
        let animate = frame.monitoring_fresh
            && driver_fresh
            && !frame.camera_unavailable
            && frame.face_detected
            && matches!(kind, Kind::Tracking | Kind::Warning);
        if animate {
            if self.driver_side != Some(frame.is_rhd) || now - self.draw_time >= PREVIEW_MAX_AGE {
                self.expression = None;
            }
            self.driver_side = Some(frame.is_rhd);
            self.expression = Some(smooth_expression(
                self.expression,
                eye_expression(&frame.driver),
                now - self.draw_time,
            ));
        } else {
            self.expression = None;
        }
        self.draw_time = now;
        let eyes_unknown = self
            .expression
            .is_none_or(|e| !(e.left_known || e.right_known));
        if kind == Kind::Tracking && eyes_unknown {
            (kind, "DM EYES?")
        } else {
            (kind, label)
        }
    }
}
