//! The one law: how much faster than its goal the car may be, `room` metres short of the wanted gap.
use super::Tuning;

/// The closing law towards one goal for this frame.
#[derive(Clone, Copy, Debug)]
pub(super) struct Law {
    /// Constant braking that would use up the spare room exactly, m/s2.
    needed: f64,
    tuning: Tuning,
}

impl Law {
    /// `room`: metres left to the wanted gap. `closing`: speed over the goal's, m/s.
    pub fn new(tuning: Tuning, room: f64, closing: f64, goal_speed: f64) -> Self {
        let closing = closing.max(0.);
        let bend = tuning.gentle(goal_speed).0 * tuning.settle_time;
        Self {
            needed: (closing * closing + 2. * bend * closing) / (2. * room.max(0.) + 4.),
            tuning,
        }
    }

    /// Wanted speed and how fast it falls per metre driven.
    pub fn speed(&self, room: f64, goal_speed: f64) -> (f64, f64) {
        if room <= 0. {
            // Below zero behind a standing goal: the car is too close, so it stops the sooner.
            let slope = 1. / self.tuning.settle_time;
            return (goal_speed + room * slope, slope);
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
    fn wanted_speed_is_continuous_and_rises_with_room() {
        let law = Law::new(Tuning::default(), 20., 3., 0.);
        for goal in [0., 2., 20.] {
            let mut last = law.speed(-5., goal).0;
            for i in 1..4000 {
                let next = law.speed(-5. + f64::from(i) * 0.01, goal).0;
                assert!(next > last && next - last < 0.08, "{goal} {i}");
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
