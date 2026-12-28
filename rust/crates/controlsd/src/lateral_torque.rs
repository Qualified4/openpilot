use crate::{
    interface::ControlInterface,
    lateral::{Lateral, Log, Request},
    parameters::Parameters,
    torque_neural::Acceleration,
    Error,
};
use openpilot_control_policy::{math::interp, pid::Step};
use std::collections::VecDeque;

const DT: f64 = 0.01;
/// One second of targets at 100 Hz.
const BUFFER_LEN: usize = 100;
/// The jerk is read this far ahead of the delayed target (upstream openpilot).
const JERK_LOOKAHEAD_FRAMES: usize = 19;
const JERK_CUTOFF_HZ: f64 = 1.2;
/// Share of the target jerk added to the friction input.
const JERK_GAIN: f64 = 0.3;

/// Past lateral targets, newest first, for the torque controller's P·I error.
#[derive(Default)]
pub struct SetpointBuffer {
    /// (lateral acceleration m/s², curvature 1/m)
    history: VecDeque<(f64, f64)>,
    jerk: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct DelayedTarget {
    pub accel: f64,
    pub curvature: f64,
    /// Low-passed target lateral jerk, m/s³.
    pub jerk: f64,
}
impl SetpointBuffer {
    pub(crate) fn copy_from(&mut self, other: &Self) {
        self.history.clone_from(&other.history);
        self.jerk = other.jerk;
    }

    /// Records this frame's target and returns the one `delay` seconds old.
    pub fn update(&mut self, curvature: f64, speed: f64, delay: f64) -> DelayedTarget {
        let accel = curvature * speed.powi(2);
        let sample = if accel.is_finite() {
            (accel, curvature)
        } else {
            self.history.front().copied().unwrap_or((0., 0.))
        };
        if self.history.is_empty() {
            self.history.resize(BUFFER_LEN, sample);
        } else {
            self.history.pop_back();
            self.history.push_front(sample);
        }
        let frames = Self::delay_frames(delay);
        let (accel, curvature) = self.history[frames];
        let center = frames
            .saturating_sub(JERK_LOOKAHEAD_FRAMES)
            .clamp(2, BUFFER_LEN - 2);
        let raw = (self.history[center - 1].0 - self.history[center + 1].0) / (2. * DT);
        let rc = 1. / (2. * std::f64::consts::PI * JERK_CUTOFF_HZ);
        let alpha = DT / (rc + DT);
        self.jerk += alpha * (raw - self.jerk);
        DelayedTarget {
            accel,
            curvature,
            jerk: self.jerk,
        }
    }
    /// Frames back to the target the car is answering now: 1..=99.
    pub fn delay_frames(delay: f64) -> usize {
        if !delay.is_finite() {
            return 1;
        }
        (delay / DT).round().clamp(1., (BUFFER_LEN - 1) as f64) as usize
    }
}
impl DelayedTarget {
    /// (P·I setpoint with the low-speed term, friction input), both m/s².
    pub fn linear(self, actual_accel: f64, low: f64) -> (f64, f64) {
        (
            self.accel + low * self.curvature,
            self.accel - actual_accel + JERK_GAIN * self.jerk,
        )
    }
}
impl Lateral {
    pub(crate) fn torque_update(
        &mut self,
        interface: &ControlInterface,
        params: &mut impl Parameters,
        request: Request<'_>,
    ) -> Result<(f64, f64, Log), Error> {
        let Request {
            vm,
            input,
            live,
            active,
            curvature,
            limited,
            curvature_limited,
            ..
        } = request;
        self.refresh(params)?;
        self.live(input);
        let cs = &input.car;
        let actual_vm = -vm.curvature(
            (cs.steer_angle - live.offset).to_radians(),
            cs.speed,
            live.roll,
        )?;
        let roll = self.road_roll(input, live, active.then_some(curvature), actual_vm);
        // Filled while inactive too, so engaging compares against a real past target.
        let target = self.setpoint.update(curvature, cs.speed, request.delay);
        if !active {
            return Ok((-0., cs.steer_angle, Log::default()));
        }
        let angle = vm.steer(-curvature, cs.speed, live.roll)?.to_degrees() + live.offset;
        let torque = self
            .torque
            .as_ref()
            .ok_or(Error::Contract("torque tuning"))?;
        let mut actual_jerk = 0.;
        let (actual, deadzone) = if torque.steering_angle {
            if interface.use_nnff || interface.use_nnff_lite {
                actual_jerk =
                    -vm.curvature(cs.steer_rate.to_radians(), cs.speed, 0.)? * cs.speed.powi(2);
            }
            (
                actual_vm,
                vm.curvature(torque.deadzone.to_radians(), cs.speed, 0.)?
                    .abs(),
            )
        } else {
            (interp(cs.speed, &[2., 5.], &[actual_vm, 0.])?, 0.)
        };
        let desired_accel = curvature * cs.speed.powi(2);
        let actual_accel = actual * cs.speed.powi(2);
        let low = interp(cs.speed, &[0., 10., 20., 30.], &[15., 13., 10., 5.])?.powi(2);
        // NNFF keeps its own lookahead; the linear path compares the
        // measurement with the target sent one response delay ago.
        let neural = interface.use_nnff || interface.use_nnff_lite;
        let (setpoint, friction) = if neural {
            (
                desired_accel + low * curvature,
                desired_accel - actual_accel,
            )
        } else {
            target.linear(actual_accel, low)
        };
        let acceleration = Acceleration {
            desired: desired_accel,
            actual: actual_accel,
            deadzone: deadzone * cs.speed.powi(2),
            actual_jerk,
            roll,
            setpoint,
            measurement: actual_accel + low * actual,
            friction,
        };
        let [error, feedforward] = self
            .neural
            .as_mut()
            .ok_or(Error::Contract("torque response"))?
            .response(interface, torque, input, acceleration)?;
        let mut step = Step::new(error, cs.speed, feedforward);
        step.freeze = limited || cs.steering_pressed || cs.speed < 5.;
        let pid = self.pid.as_mut().ok_or(Error::Contract("torque PID"))?;
        let output = pid.update(step)?;
        let mut log = Log {
            active: true,
            error,
            p: pid.p,
            i: pid.i,
            d: pid.d,
            f: pid.f,
            output: -output,
            actual_accel,
            desired_accel,
            desired_jerk: target.jerk,
            ..Log::default()
        };
        log.saturated = self.saturation(
            1. - output.abs() < 1e-3,
            cs,
            limited,
            curvature_limited,
            10.,
        );
        Ok((-output, angle, log))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DELAY: f64 = 0.18;
    #[test]
    fn ordinary_history_preserves_the_delayed_target_and_jerk_on_override() {
        let (mut actual, mut ordinary, mut baseline) = (
            SetpointBuffer::default(),
            SetpointBuffer::default(),
            SetpointBuffer::default(),
        );
        for i in 0..150 {
            let model = (i as f64 * 0.02).sin() * 0.002;
            if i == 80 {
                ordinary.copy_from(&actual);
            }
            if i == 100 {
                std::mem::swap(&mut ordinary, &mut actual);
            }
            let guarded = (80..100).contains(&i);
            if guarded {
                ordinary.update(model, 22., DELAY);
            }
            let sent = actual.update(if guarded { model - 0.0008 } else { model }, 22., DELAY);
            let expected = baseline.update(model, 22., DELAY);
            if i >= 100 {
                assert_eq!(sent.accel, expected.accel);
                assert_eq!(sent.curvature, expected.curvature);
                assert_eq!(sent.jerk, expected.jerk);
            }
        }
    }

    #[test]
    fn delay_frames_round_and_clamp() {
        assert_eq!(SetpointBuffer::delay_frames(0.18), 18);
        assert_eq!(SetpointBuffer::delay_frames(0.189), 19);
        assert_eq!(SetpointBuffer::delay_frames(0.), 1);
        assert_eq!(SetpointBuffer::delay_frames(-1.), 1);
        assert_eq!(SetpointBuffer::delay_frames(0.995), 99);
        assert_eq!(SetpointBuffer::delay_frames(5.), 99);
        assert_eq!(SetpointBuffer::delay_frames(f64::NAN), 1);
        assert_eq!(SetpointBuffer::delay_frames(f64::INFINITY), 1);
    }

    #[test]
    fn returns_target_sent_delay_ago() {
        let mut buffer = SetpointBuffer::default();
        let speed = 20.;
        let mut out = None;
        for frame in 0..150 {
            out = Some(buffer.update(f64::from(frame) * 1e-5, speed, DELAY));
        }
        let out = out.unwrap();
        let expected = f64::from(149 - 18) * 1e-5;
        assert!((out.curvature - expected).abs() < 1e-12, "{out:?}");
        assert!(
            (out.accel - expected * speed * speed).abs() < 1e-9,
            "{out:?}"
        );
    }

    #[test]
    fn first_sample_fills_history_so_engaging_does_not_jump() {
        // Inactive frames keep the buffer filled with the target that follows
        // the measured path, so the first active error starts from it.
        let mut buffer = SetpointBuffer::default();
        let first = buffer.update(0.002, 25., DELAY);
        assert!((first.accel - 1.25).abs() < 1e-12);
        assert_eq!(first.jerk, 0.);
        for _ in 0..200 {
            buffer.update(0.002, 25., DELAY);
        }
        let engaged = buffer.update(0.002, 25., DELAY);
        let (setpoint, friction) = engaged.linear(1.25, 0.);
        assert!((setpoint - 1.25).abs() < 1e-12 && friction.abs() < 1e-12);
    }

    #[test]
    fn non_finite_inputs_repeat_last_target() {
        let mut buffer = SetpointBuffer::default();
        for _ in 0..50 {
            buffer.update(0.001, 20., DELAY);
        }
        for bad in [(f64::NAN, 20.), (0.001, f64::NAN), (f64::INFINITY, 20.)] {
            let out = buffer.update(bad.0, bad.1, DELAY);
            assert!(out.accel.is_finite() && out.jerk.is_finite(), "{out:?}");
        }
        let out = buffer.update(0.001, 0., DELAY);
        assert!(out.accel.is_finite() && out.jerk.is_finite());
    }

    #[test]
    fn delayed_setpoint_removes_phase_error_on_sine_curve() {
        // The car follows the target with exactly the response delay.
        let mut buffer = SetpointBuffer::default();
        let (speed, period) = (20., 4.);
        let target = |t: f64| 1.5 * (2. * std::f64::consts::PI * t / period).sin();
        let (mut old, mut new, mut n) = (0., 0., 0.);
        for frame in 0..1000 {
            let t = f64::from(frame) * DT;
            let desired = target(t);
            let actual = target(t - DELAY);
            let delayed = buffer.update(desired / (speed * speed), speed, DELAY);
            if frame > 200 {
                let (setpoint, _) = delayed.linear(actual, 0.);
                old += (desired - actual).powi(2);
                new += (setpoint - actual).powi(2);
                n += 1.;
            }
        }
        let (old, new) = ((old / n).sqrt(), (new / n).sqrt());
        assert!(old > 0.25, "{old}");
        assert!(new < 0.01 * old, "old {old} new {new}");
    }

    #[test]
    fn jerk_leads_friction_on_curve_entry_and_matches_slope() {
        // Ramp the target 0 -> 2 m/s² over 2 s: jerk 1 m/s³.
        let mut buffer = SetpointBuffer::default();
        let speed = 20.;
        let mut last = None;
        for frame in 0..400 {
            let t = f64::from(frame) * DT;
            let accel = if t < 1. { 0. } else { (t - 1.).min(2.) };
            let out = buffer.update(accel / (speed * speed), speed, DELAY);
            if frame == 299 {
                last = Some(out);
            }
        }
        let ramp = last.unwrap();
        // 1.2 Hz first order settles well within 2 s.
        assert!((ramp.jerk - 1.).abs() < 0.02, "{ramp:?}");
        // Car exactly on the delayed target: friction comes only from the jerk.
        let (_, friction) = ramp.linear(ramp.accel, 0.);
        assert!((friction - JERK_GAIN).abs() < 0.01, "{friction}");
        // Leaving the curve the sign flips.
        let mut buffer = SetpointBuffer::default();
        let mut out = buffer.update(2. / (speed * speed), speed, DELAY);
        for frame in 0..150 {
            let accel = (2. - f64::from(frame) * DT).max(0.);
            out = buffer.update(accel / (speed * speed), speed, DELAY);
        }
        assert!(out.jerk < -0.9, "{out:?}");
    }

    #[test]
    fn jerk_low_pass_matches_1_2_hz_first_order() {
        // A step in target jerk reaches 1 - e^-1 after one time constant.
        let mut buffer = SetpointBuffer::default();
        let speed = 10.;
        buffer.update(0., speed, DELAY);
        let tau = 1. / (2. * std::f64::consts::PI * JERK_CUTOFF_HZ);
        let frames = (tau / DT).round() as i32;
        let mut out = None;
        // Ramp starts at frame 1; the central difference sees it 2 frames later.
        for frame in 1..=(frames + 3) {
            out = Some(buffer.update(f64::from(frame) * DT / (speed * speed), speed, DELAY));
        }
        let jerk = out.unwrap().jerk;
        assert!((jerk - (1. - (-1f64).exp())).abs() < 0.05, "{jerk}");
    }

    #[test]
    fn low_speed_term_uses_delayed_curvature() {
        let target = DelayedTarget {
            accel: 0.5,
            curvature: 0.01,
            jerk: 0.,
        };
        let (setpoint, _) = target.linear(0.4, 225.);
        assert!((setpoint - (0.5 + 225. * 0.01)).abs() < 1e-12);
    }

    #[test]
    fn standstill_keeps_buffer_finite() {
        let mut buffer = SetpointBuffer::default();
        for _ in 0..300 {
            let out = buffer.update(0.05, 0., DELAY);
            assert_eq!(out.accel, 0.);
            assert!(out.jerk.is_finite());
        }
        let out = buffer.update(0.002, 40., 0.995);
        assert!(out.accel.is_finite() && out.jerk.is_finite());
    }
}
