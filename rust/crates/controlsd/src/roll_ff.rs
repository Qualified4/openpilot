//! Road roll for the torque feedforward.
//!
//! `liveParameters.roll` is the device's roll, so it carries the mounting
//! tilt (liveCalibration does not estimate roll) and locationd's transients
//! as well as the road's bank. The feedforward turns each 0.01 rad into
//! 0.04 torque at a 2.5 m/s² factor, and the integrator that would cancel a
//! constant error is frozen below 5 m/s and under driver torque. Three steps
//! keep the bank compensation and drop the rest:
//!
//! 1. the constant part is learned on straight road and subtracted,
//! 2. what is left is held to a real road's bank and rate of change,
//! 3. the result fades out towards standstill.
use openpilot_control_policy::math::clip;

const DT: f64 = 0.01;
/// Largest constant roll taken for mounting tilt, rad.
pub const BIAS_LIMIT: f64 = 0.05;
/// Time constant of the constant-roll estimate while it is learning, s.
const BIAS_TAU: f64 = 60.;
/// Learning needs the integrator's own speed floor and a straight road.
const LEARN_SPEED: f64 = 5.;
const LEARN_ACCEL: f64 = 0.5;
const LEARN_CURVATURE: f64 = 2e-3;
/// Largest road bank compensated, rad (6 %).
pub const ROAD_LIMIT: f64 = 0.06;
/// Fastest change of the compensated bank, rad/s.
pub const ROAD_RATE: f64 = 0.03;
/// No roll feedforward up to 10 km/h, all of it from 30 km/h.
pub const FADE_SPEED: [f64; 2] = [10. / 3.6, 30. / 3.6];

#[derive(Clone, Copy)]
pub struct Sample {
    /// `liveParameters.roll`, rad.
    pub roll: f64,
    pub speed: f64,
    /// Path curvature now, measured or commanded, whichever is larger.
    pub curvature: f64,
    /// liveParameters is valid with its sensors and posenet.
    pub valid: bool,
    /// `liveTorqueParameters.latAccelOffsetFiltered` once its service checks pass.
    pub torque_offset: Option<f64>,
}

#[derive(Default)]
pub struct RollFeedforward {
    /// Constant roll learned so far, rad.
    pub bias: f64,
    seeded: bool,
    /// Road bank after the limit and the rate limit, before the speed fade.
    pub road: f64,
}

impl RollFeedforward {
    /// Runs every control step, engaged or not, and returns the roll for the
    /// torque feedforward in rad.
    pub fn update(&mut self, sample: Sample) -> f64 {
        if !self.seeded {
            // torqued fits lateral accel − g·sin(roll) against steer torque, so
            // a constant roll error b shows up as an offset of −g·b. Its value
            // survives restarts, which the estimate here does not. Neither
            // LateralTorqueCustom mode uses that offset in the feedforward.
            if let Some(offset) = sample.torque_offset.filter(|offset| offset.is_finite()) {
                self.bias = clip(-offset / 9.81, -BIAS_LIMIT, BIAS_LIMIT);
                self.seeded = true;
            }
        }
        if !sample.roll.is_finite() || !sample.speed.is_finite() {
            return self.road * fade(sample.speed);
        }
        let straight = sample.curvature.abs() < LEARN_CURVATURE
            && (sample.curvature * sample.speed.powi(2)).abs() < LEARN_ACCEL;
        if sample.valid && sample.speed >= LEARN_SPEED && straight {
            let target = clip(sample.roll, -BIAS_LIMIT, BIAS_LIMIT);
            self.bias += (target - self.bias) * (DT / BIAS_TAU);
            // A torqued that starts or restarts after this must not replace
            // what the road has taught with its stored or uncalibrated offset.
            self.seeded = true;
        }
        let target = clip(sample.roll - self.bias, -ROAD_LIMIT, ROAD_LIMIT);
        let step = ROAD_RATE * DT;
        self.road += clip(target - self.road, -step, step);
        self.road * fade(sample.speed)
    }
}

fn fade(speed: f64) -> f64 {
    if speed.is_nan() {
        return 0.;
    }
    clip(
        (speed - FADE_SPEED[0]) / (FADE_SPEED[1] - FADE_SPEED[0]),
        0.,
        1.,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const G_PER_FACTOR: f64 = 9.81 / 2.5;

    fn sample(roll: f64, speed: f64) -> Sample {
        Sample {
            roll,
            speed,
            curvature: 0.,
            valid: true,
            torque_offset: None,
        }
    }

    fn run(state: &mut RollFeedforward, seconds: f64, sample: impl Fn(f64) -> Sample) -> f64 {
        let mut out = 0.;
        for tick in 0..(seconds / DT).round() as usize {
            out = state.update(sample(tick as f64 * DT));
        }
        out
    }

    /// (a) Nothing below 10 km/h, where the integrator is frozen, half at
    /// 20 km/h and all of it from 30 km/h.
    #[test]
    fn roll_fades_out_towards_standstill() {
        for (kph, share) in [
            (0., 0.),
            (5., 0.),
            (10., 0.),
            (15., 0.25),
            (20., 0.5),
            (30., 1.),
            (100., 1.),
        ] {
            let mut state = RollFeedforward::default();
            let unlearned = |_| Sample {
                valid: false,
                ..sample(0.03, kph / 3.6)
            };
            let out = run(&mut state, 3., unlearned);
            assert!((out - 0.03 * share).abs() < 1e-9, "{kph} km/h: {out}");
        }
    }

    /// (b) A roll that stays on straight road is mounting tilt: it is learned
    /// and the feedforward loses it.
    #[test]
    fn constant_roll_is_learned_and_subtracted() {
        let mut state = RollFeedforward::default();
        let out = run(&mut state, 180., |_| sample(0.04, 20.));
        assert!((state.bias - 0.04).abs() < 0.0025, "{}", state.bias);
        assert!(out.abs() * G_PER_FACTOR < 0.01, "{out}");
        // The 4ad1 start: 0.042 rad at 4.7 km/h gave 0.165 torque.
        let out = state.update(sample(0.042, 4.7 / 3.6));
        assert_eq!(out, 0.);
    }

    #[test]
    fn learned_roll_stops_at_its_limit() {
        for side in [-1., 1.] {
            let mut state = RollFeedforward::default();
            let out = run(&mut state, 600., |_| sample(0.09 * side, 20.));
            assert!(
                (state.bias - BIAS_LIMIT * side).abs() < 1e-4,
                "{}",
                state.bias
            );
            assert!((out - 0.04 * side).abs() < 1e-4, "{out}");
        }
    }

    /// Curves, low speed and invalid liveParameters teach nothing.
    #[test]
    fn only_valid_straight_driving_teaches() {
        let cases = [
            Sample {
                curvature: 3e-3,
                ..sample(0.04, 10.)
            },
            Sample {
                curvature: 1e-3,
                ..sample(0.04, 30.)
            },
            sample(0.04, 4.9),
            Sample {
                valid: false,
                ..sample(0.04, 20.)
            },
            sample(f64::NAN, 20.),
        ];
        for (index, case) in cases.into_iter().enumerate() {
            let mut state = RollFeedforward::default();
            run(&mut state, 60., |_| case);
            assert_eq!(state.bias, 0., "case {index}");
        }
    }

    /// Cold start: torqued's stored offset of −g·b gives b on the first step,
    /// once, and inside the limit.
    #[test]
    fn torqued_offset_seeds_the_first_step() {
        let seeded = |offset: f64| Sample {
            torque_offset: Some(offset),
            ..sample(0.0265, 0.)
        };
        let mut state = RollFeedforward::default();
        state.update(seeded(-0.26));
        assert!((state.bias - 0.0265).abs() < 1e-4, "{}", state.bias);
        state.update(seeded(0.3));
        assert!(
            (state.bias - 0.0265).abs() < 1e-4,
            "seeded twice: {}",
            state.bias
        );

        let mut state = RollFeedforward::default();
        state.update(seeded(-5.));
        assert_eq!(state.bias, BIAS_LIMIT);

        let mut state = RollFeedforward::default();
        state.update(seeded(f64::NAN));
        state.update(sample(0.0265, 0.));
        assert_eq!(state.bias, 0.);
        state.update(seeded(-0.26));
        assert!(state.bias > 0.02, "a later valid offset still seeds");
    }

    /// torqued starting late or restarting does not replace a bias already
    /// learned on the road, calibrated offset or not.
    #[test]
    fn late_torqued_offset_keeps_the_learned_bias() {
        for offset in [0., 0.3, -0.45] {
            let mut state = RollFeedforward::default();
            run(&mut state, 180., |_| sample(0.04, 20.));
            let learned = state.bias;
            assert!((learned - 0.04).abs() < 0.0025, "{learned}");
            state.update(Sample {
                torque_offset: Some(offset),
                ..sample(0.04, 0.)
            });
            assert_eq!(state.bias, learned, "offset {offset}");
        }

        // One learning step is enough to close the seed.
        let mut state = RollFeedforward::default();
        state.update(sample(0.04, 20.));
        let learned = state.bias;
        assert!(learned > 0.);
        state.update(Sample {
            torque_offset: Some(-0.26),
            ..sample(0.04, 0.)
        });
        assert_eq!(state.bias, learned);

        // An offset on the same step as the first learning still seeds first.
        let mut state = RollFeedforward::default();
        state.update(Sample {
            torque_offset: Some(-0.26),
            ..sample(0.0265, 20.)
        });
        assert!((state.bias - 0.0265).abs() < 1e-4, "{}", state.bias);
    }

    /// (c) The 4ad4 rise, −0.013 → +0.069 in 3 s → +0.116 rad, gave 0.45
    /// torque. The bank stays inside its limit and rate.
    #[test]
    fn surge_is_held_to_the_limit_and_rate() {
        let mut state = RollFeedforward::default();
        let surge = |t: f64| {
            let roll = if t < 3. {
                -0.013 + 0.082 * t / 3.
            } else {
                (0.069 + 0.047 * (t - 3.) / 14.).min(0.116)
            };
            // Winding low-speed road: nothing is learned.
            Sample {
                curvature: 5e-3,
                ..sample(roll, 8.)
            }
        };
        let mut previous = 0.;
        let mut peak: f64 = 0.;
        for tick in 0..2000 {
            state.update(surge(tick as f64 * DT));
            assert!((state.road - previous).abs() <= ROAD_RATE * DT + 1e-12);
            previous = state.road;
            peak = peak.max(state.road.abs());
        }
        assert!((peak - ROAD_LIMIT).abs() < 1e-12, "{peak}");
        assert!(peak * G_PER_FACTOR < 0.24, "torque {}", peak * G_PER_FACTOR);

        // A jump of 0.1 rad in one step moves the bank 0.03 rad in a second.
        let mut state = RollFeedforward::default();
        let out = run(&mut state, 1., |_| Sample {
            curvature: 5e-3,
            ..sample(0.1, 20.)
        });
        assert!((out - ROAD_RATE).abs() < 1e-9, "{out}");
    }

    /// A real bank on top of the learned tilt passes unchanged: 4 % entered
    /// over 2 s in a bend, and the tilt estimate does not move in the bend.
    #[test]
    fn road_bank_passes_through() {
        for side in [-1., 1.] {
            let mut state = RollFeedforward::default();
            state.update(Sample {
                torque_offset: Some(-0.03 * 9.81),
                ..sample(0.03, 20.)
            });
            run(&mut state, 5., |_| sample(0.03, 20.));
            let bias = state.bias;
            assert!((bias - 0.03).abs() < 1e-6);
            let bank = |t: f64| Sample {
                curvature: 4e-3,
                ..sample(0.03 + side * 0.04 * (t / 2.).min(1.), 20.)
            };
            let mut worst: f64 = 0.;
            for tick in 0..1000 {
                let t = tick as f64 * DT;
                let out = state.update(bank(t));
                worst = worst.max((out - side * 0.04 * (t / 2.).min(1.)).abs());
            }
            assert!(worst < 1e-3, "lag {worst}");
            assert_eq!(state.bias, bias);
        }
    }
}
