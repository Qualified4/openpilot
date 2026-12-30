use super::{Input, LongitudinalPlanner, TIMES};
use crate::{
    longitudinal_mpc,
    preview::{self, PreviewInput},
    types::{MpcSource, PlannerMode},
    Error,
};
use openpilot_control_policy::math::{interp, minimum};

/// How fast the two-layer request gets harder, m/s3. card raises its own by 5, so a step only jolts.
const BRAKE_RATE: f64 = 6.;
/// What a stop that takes nearly full braking adds: 0.1 s is worth 2 m there.
const JUMP_RATE: f64 = 17.;

/// The planned acceleration, reached at a limited rate. Letting go of the brake is never delayed.
fn limit_onset(planned: f64, last: f64, jump: f64, dt: f64) -> f64 {
    planned.max(last - (BRAKE_RATE + JUMP_RATE * jump) * dt)
}

impl LongitudinalPlanner {
    pub(super) fn targets(
        &mut self,
        input: &Input<'_>,
        reset: bool,
        departing: bool,
    ) -> Result<(), Error> {
        for (i, time) in TIMES[..17].iter().enumerate() {
            self.speed_trajectory[i] = interp(*time, &longitudinal_mpc::TIMES, &self.mpc.speed)?;
            self.accel_trajectory[i] =
                interp(*time, &longitudinal_mpc::TIMES, &self.mpc.acceleration)?;
            self.jerk_trajectory[i] =
                interp(*time, &longitudinal_mpc::TIMES[..12], &self.mpc.jerk)?;
        }
        let car = input.carrot.car;
        let crash_threshold = if self.vehicle.volkswagen_meb { 15 } else { 2 };
        let suppress = self.vehicle.volkswagen_meb && (car.gas_pressed || car.a_ego > 1.);
        self.fcw = self.mpc.crash_count > crash_threshold && !car.standstill && !reset && !suppress;
        let previous = self.desired_acceleration;
        self.desired_acceleration = interp(self.dt, &TIMES[..17], &self.accel_trajectory)?;
        self.set_speed_filter(
            self.desired_speed.value() + self.dt * (self.desired_acceleration + previous) / 2.,
        );
        const LONG_ACTUATOR_DELAY: f64 = 0.2;
        const STOPPING_SPEED: f64 = 0.5;
        let action_time = LONG_ACTUATOR_DELAY + 0.05;
        let (base, should_stop, speed) =
            self.acceleration_from_plan(action_time, STOPPING_SPEED)?;
        let lead = if self.mpc.source == MpcSource::Lead1 {
            &input.carrot.radar.lead_two
        } else {
            &input.carrot.radar.lead_one
        };
        let tesla_active = self.tesla_decision.as_ref().is_some_and(|d| d.active);
        let preview_enabled = self.mpc.mode == PlannerMode::Acc
            && !reset
            && !car.gas_pressed
            && !car.brake_pressed
            && !tesla_active;
        let request = preview::request(PreviewInput {
            // The reference path already looks ahead.
            lead_status: preview_enabled
                && !self.mpc.two_layer
                && lead.status
                && lead.radar
                && lead.radar_track_id >= 0,
            lead_acceleration: lead.a_lead_k,
            ego_acceleration: car.a_ego,
        });
        if preview_enabled {
            let requested = preview::rate_limit(request.offset_s, self.lead_preview);
            self.lead_preview = preview::clip_offset(action_time, requested);
            self.preview_acceleration = request.lead_accel_signal;
            self.preview_action_time = action_time + self.lead_preview;
        } else {
            self.lead_preview = 0.;
            self.preview_acceleration = 0.;
            self.preview_action_time = action_time;
        }
        let (previewed, _, _) =
            self.acceleration_from_plan(self.preview_action_time, STOPPING_SPEED)?;
        let acceleration = if preview_enabled {
            preview::apply_target(base, previewed)
        } else {
            base
        };
        let planned = acceleration;
        let acceleration = if self.mpc.two_layer && !reset {
            limit_onset(planned, self.target_acceleration, self.mpc.jump, self.dt)
        } else {
            planned
        };
        if self.mpc.mode == PlannerMode::Acc && !self.tesla_blended {
            self.target_acceleration = acceleration;
            self.target_speed = speed;
            self.should_stop = if should_stop && departing && acceleration > 0. {
                self.acceleration_from_plan(action_time, 0.15)?.1
            } else {
                should_stop
            };
        } else {
            self.target_acceleration =
                minimum(acceleration, input.carrot.model.action.desired_acceleration);
            self.target_speed = minimum(speed, input.carrot.model.action.desired_velocity);
            self.should_stop = input.carrot.model.action.should_stop || should_stop;
        }
        self.base_acceleration = base;
        self.target_jerk = self.jerk_trajectory[0];
        // The plan is at full braking long before the car. card raises the request by this jerk.
        let behind = self.mpc.urgent * (planned - car.a_ego);
        if behind < 0. {
            self.target_jerk = minimum(self.target_jerk, behind);
        }
        Ok(())
    }

    pub fn acceleration_from_plan(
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

#[cfg(test)]
mod tests {
    use super::limit_onset;

    #[test]
    fn the_request_gets_harder_step_by_step_unless_the_stop_needs_it_all() {
        let steps = |jump: f64| {
            let mut request = 0.;
            (1..100)
                .find(|_| {
                    request = limit_onset(-4., request, jump, 0.05);
                    request == -4.
                })
                .unwrap()
        };
        assert_eq!((steps(0.), steps(1.)), (14, 4));
        assert_eq!(limit_onset(-1., -4., 0., 0.05), -1.);
    }
}
