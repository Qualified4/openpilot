//! The one law: how much faster than its goal the car may be, `room` metres short of the wanted gap.
use super::Tuning;
use openpilot_control_policy::math::smoothstep;

/// Goal speeds between which the cushion below the wanted gap grows from none to full, m/s (10 and
/// 50 km/h). Behind a slow goal there is none: a stop must not creep closer.
const CUSHIONED: [f64; 2] = [10. / 3.6, 50. / 3.6];
/// Closing speeds between which the cushion goes, m/s (0.5 and 2.5 km/h). What a car gives away while
/// it closes in is missing when the lead brakes hard: with a full cushion a logged hard stop touched.
/// A narrower span switches the cushion on and off with the noise of the lead's speed.
const CLOSING: [f64; 2] = [0.5 / 3.6, 2.5 / 3.6];

/// Smooth rise from 0 to 1 between two values.
fn ramp(x: f64, [from, to]: [f64; 2]) -> f64 {
    smoothstep((x - from) / (to - from))
}

/// The closing law towards one goal for this frame.
#[derive(Clone, Copy, Debug)]
pub(super) struct Law {
    /// Constant braking that would use up the spare room exactly, m/s2.
    needed: f64,
    /// Share of the cushion that is left: none for a car that closes in.
    soft: f64,
    tuning: Tuning,
}

impl Law {
    /// `room`: metres left to the wanted gap. `closing`: speed over the goal's, m/s.
    pub fn new(tuning: Tuning, room: f64, closing: f64, goal_speed: f64) -> Self {
        let closing = closing.max(0.);
        let bend = tuning.gentle(goal_speed).0 * tuning.settle_time;
        Self {
            needed: (closing * closing + 2. * bend * closing) / (2. * room.max(0.) + 4.),
            soft: 1. - ramp(closing, CLOSING),
            tuning,
        }
    }

    /// Wanted speed and how fast it falls per metre driven.
    pub fn speed(&self, room: f64, goal_speed: f64) -> (f64, f64) {
        if room <= 0. {
            // Below zero behind a standing goal: the car is too close, so it stops the sooner. Behind
            // a moving one the first metre is given away softly.
            let cushion = self.tuning.cushion * self.soft * ramp(goal_speed, CUSHIONED);
            let settle = self.tuning.settle_time;
            let far = (room * room + cushion * cushion).sqrt();
            let slope = if far > 0. { -room / far } else { 1. };
            return (goal_speed - (far - cushion) / settle, slope / settle);
        }
        let (decel, settle) = self.tuning.gentle(goal_speed);
        let bend = decel * settle;
        let decel = self.needed.clamp(decel, 2.5);
        let root = (bend * bend + 2. * decel * room).sqrt();
        (goal_speed + root - bend, decel / root)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_metre_below_the_gap_is_soft_behind_a_moving_lead_only() {
        let tuning = Tuning::default();
        let law = Law::new(tuning, 0., 0., 0.);
        let lost = |room: f64, goal: f64| goal - law.speed(room, goal).0;
        // c(e) = -(sqrt(e^2 + w^2) - w) / tau with w = 1 m.
        for room in [-0.2_f64, -1., -4.] {
            let want = ((room * room + 1.).sqrt() - 1.) / tuning.settle_time;
            assert!((lost(room, 50. / 3.6) - want).abs() < 1e-12);
            assert!((lost(room, 30.) - want).abs() < 1e-12);
            for slow in [0., 10. / 3.6] {
                assert!((lost(room, slow) + room / tuning.settle_time).abs() < 1e-12);
            }
            let half = lost(room, 30. / 3.6);
            assert!(half > want && half < lost(room, 0.), "{room}: {half}");
        }
        // A car that closes in gets none of it.
        let closing = |kmh: f64| Law::new(tuning, 0., kmh / 3.6, 0.).speed(-1., 20.).0;
        assert!((closing(2.5) - (20. - 1. / tuning.settle_time)).abs() < 1e-12);
        // Noise in the closing speed moves the wanted speed by three times as much at most.
        for i in 0..40 {
            let kmh = f64::from(i) * 0.1;
            let step = closing(kmh) - closing(kmh + 0.2);
            assert!((0. ..0.2 / 3.6 * 3.).contains(&step), "{kmh}: {step}");
        }
        for goal in [0., 1., 3., 20.] {
            for room in [-3., -1., -0.3] {
                let rise = (law.speed(room + 1e-6, goal).0 - law.speed(room - 1e-6, goal).0) / 2e-6;
                assert!(
                    (rise - law.speed(room, goal).1).abs() < 1e-6,
                    "{goal} {room}"
                );
            }
        }
    }

    #[test]
    fn wanted_speed_is_continuous_and_rises_with_room() {
        for (closing, goal) in [(3., 0.), (3., 2.), (3., 20.), (0., 2.), (0., 20.)] {
            let law = Law::new(Tuning::default(), 20., closing, 0.);
            let mut last = law.speed(-5., goal).0;
            for i in 1..4000 {
                let next = law.speed(-5. + f64::from(i) * 0.01, goal).0;
                assert!(next >= last && next - last < 0.08, "{goal} {i}");
                last = next;
            }
            assert!((law.speed(0., goal).0 - goal).abs() < 1e-12);
        }
    }

    #[test]
    fn a_fast_approach_plans_the_braking_that_it_needs() {
        let t = Tuning::default();
        let slow_down = |room: f64, speed: f64| {
            let (wanted, slope) = Law::new(t, room, speed, 0.).speed(room, 0.);
            wanted * slope
        };
        assert!(slow_down(200., 5.) < t.stop_decel);
        assert!(slow_down(40., 12.) > 1.5);
        assert!(slow_down(5., 20.) <= 2.5);
    }
}
