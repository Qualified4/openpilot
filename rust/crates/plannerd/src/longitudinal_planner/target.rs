//! What the experimental mode sends of its MPC plan.
use super::{Input, LongitudinalPlanner, TIMES};
use crate::{longitudinal_mpc, Error};
use openpilot_control_policy::math::{interp, minimum};

impl LongitudinalPlanner {
    pub(super) fn blended_targets(&mut self, input: &Input<'_>, reset: bool) -> Result<(), Error> {
        let speeds = self.mpc.x.map(|row| row[1]);
        let accelerations = self.mpc.x.map(|row| row[2]);
        for (i, time) in TIMES[..17].iter().enumerate() {
            self.speed_trajectory[i] = interp(*time, &longitudinal_mpc::TIMES, &speeds)?;
            self.accel_trajectory[i] = interp(*time, &longitudinal_mpc::TIMES, &accelerations)?;
            self.jerk_trajectory[i] =
                interp(*time, &longitudinal_mpc::TIMES[..12], &self.mpc.jerk)?;
        }
        let car = input.carrot.car;
        let crash_threshold = if self.vehicle.volkswagen_meb { 15 } else { 2 };
        let suppress = self.vehicle.volkswagen_meb && (car.gas_pressed || car.a_ego > 1.);
        self.fcw = self.mpc.crashes(crash_threshold) && !car.standstill && !reset && !suppress;
        let previous = self.desired_acceleration;
        self.desired_acceleration = interp(self.dt, &TIMES[..17], &self.accel_trajectory)?;
        self.set_speed_filter(
            self.desired_speed.value() + self.dt * (self.desired_acceleration + previous) / 2.,
        );
        const LONG_ACTUATOR_DELAY: f64 = 0.2;
        let (acceleration, should_stop, speed) =
            self.acceleration_from_plan(LONG_ACTUATOR_DELAY + 0.05, 0.5)?;
        self.base_acceleration = acceleration;
        let action = &input.carrot.model.action;
        self.target_acceleration = minimum(acceleration, action.desired_acceleration);
        self.target_speed = minimum(speed, action.desired_velocity);
        self.should_stop = action.should_stop || should_stop;
        self.target_jerk = self.jerk_trajectory[0];
        Ok(())
    }

    fn acceleration_from_plan(
        &self,
        time: f64,
        stopping_speed: f64,
    ) -> Result<(f64, bool, f64), Error> {
        let now = self.speed_trajectory[0];
        let acceleration = self.accel_trajectory[0];
        let target = interp(time, &TIMES[..17], &self.speed_trajectory)?;
        let output = 2. * (target - now) / time - acceleration;
        let after = interp(time + 1., &TIMES[..17], &self.speed_trajectory)?;
        Ok((
            output,
            target < stopping_speed && after < stopping_speed,
            now,
        ))
    }
}
