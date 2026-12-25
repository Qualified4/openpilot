//! Road pitch with its standing error taken out by the car's own IMU.
use crate::inputs::CarState;

const GRAVITY: f64 = 9.81;
const DT: f64 = 0.01;
/// What the calibrated pitch reads too low as gravity along the car (m/s^2). In 26 drives the car's
/// IMU showed 0.107 with a spread of 0.029.
const PITCH_LOW: f64 = 0.107;
/// The error is that of the device's mount and calibration, so it is learned slowly: the noise of
/// both sensors and the time between them average out.
const LEARN_TIME: f64 = 5.;
const LARGEST: f64 = 0.35;

#[derive(Debug)]
pub struct Slope {
    /// The last calibrated device pitch (rad).
    pub pitch: f64,
    low: f64,
    measured: bool,
}

impl Default for Slope {
    fn default() -> Self {
        Self {
            pitch: 0.,
            low: PITCH_LOW,
            measured: false,
        }
    }
}

impl Slope {
    /// The road pitch (rad). A car that does not measure the slope keeps the device's.
    pub fn update(&mut self, car: &CarState) -> f64 {
        let slope = car.slope_accel;
        if self.pitch.is_finite() && slope.is_finite() && slope != 0. && slope.abs() < 3. {
            self.measured = true;
            // Below 1 m/s the wheels do not tell the acceleration well enough.
            if car.speed > 1. {
                let low = (slope - GRAVITY * self.pitch.sin()).clamp(-LARGEST, LARGEST);
                self.low += (low - self.low) * DT / LEARN_TIME;
            }
        }
        if self.measured {
            self.pitch + self.low / GRAVITY
        } else {
            self.pitch
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(slope: f64, error: f64, seconds: f64, measured: bool) -> f64 {
        let mut s = Slope {
            pitch: slope + error,
            ..Slope::default()
        };
        let car = CarState {
            speed: 5.,
            slope_accel: if measured { GRAVITY * slope.sin() } else { 0. },
            ..CarState::default()
        };
        (0..(seconds / DT) as usize)
            .map(|_| s.update(&car))
            .last()
            .unwrap()
    }

    #[test]
    fn a_standing_pitch_error_is_learned_within_half_a_minute() {
        for slope in [-0.03, 0.001, 0.05] {
            for error in [-0.0285, -0.011, 0.0065] {
                let pitch = drive(slope, error, 25., true);
                assert!((pitch - slope).abs() < 5e-4, "{slope} {error}: {pitch}");
            }
        }
    }

    #[test]
    fn a_car_without_the_measurement_keeps_its_pitch() {
        assert_eq!(drive(0.02, 0., 1., false), 0.02);
    }

    #[test]
    fn a_broken_reading_is_not_learned() {
        let mut s = Slope::default();
        let mut car = CarState {
            speed: 5.,
            slope_accel: 0.107,
            ..CarState::default()
        };
        let before = s.update(&car);
        for bad in [f64::NAN, 40.9] {
            car.slope_accel = bad;
            (0..500).for_each(|_| {
                s.update(&car);
            });
        }
        assert!((s.update(&car) - before).abs() < 1e-9);
    }
}
