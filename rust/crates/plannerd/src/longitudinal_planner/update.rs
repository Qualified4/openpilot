use super::{CarrotPlanner, Input, LongControlState, LongitudinalPlanner, Parameters};
use crate::{
    lead_obstacles, longitudinal_mpc, standstill_planning,
    turn_accel::{self, TurnInput},
    types::PlannerMode,
    Error,
};
use num_traits::ToPrimitive;
use openpilot_control_policy::math::{clip, maximum, minimum};

impl LongitudinalPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        self.update_with_signals(input, carrot, parameters, wall_clock, mono_clock, None)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_with_signals(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        signals: Option<&mut dyn crate::carrot::SignalSource>,
    ) -> Result<Option<i32>, Error> {
        let signal_owner = signals.is_some();
        self.mpc.mode = if input.experimental {
            PlannerMode::Blended
        } else {
            PlannerMode::Acc
        };
        let car = input.carrot.car;
        let speed = car.v_ego;
        let cruise_kph = minimum(car.v_cruise, 145.);
        self.cruise_kph = carrot.update_with_signals(
            &input.carrot,
            cruise_kph,
            self.mpc.mode,
            parameters,
            wall_clock,
            mono_clock,
            signals,
        )?;
        self.mpc.mode = carrot.mode;
        let mut cruise = self.cruise_kph * (1. / 3.6);
        if car.v_clu_ratio > 0.5 {
            self.cluster_ratio = car.v_clu_ratio;
            cruise *= car.v_clu_ratio;
        }
        let reset = (if self.vehicle.longitudinal_control {
            input.control_state == LongControlState::Off
        } else {
            !input.enabled
        }) || car.v_cruise == 255.
            || carrot.soft_hold_active != 0;
        if let Some(stop) = &mut self.tesla_stop {
            let decision = stop.update(
                &input.tesla,
                input.boot_ns,
                input.enabled,
                !reset && input.long_active_checks,
            );
            if decision.fault {
                carrot.add_tesla_event(true, mono_clock);
            } else if decision.warn {
                carrot.add_tesla_event(false, mono_clock);
            }
            self.tesla_blended = self.mpc.mode == PlannerMode::Blended && decision.active;
            if decision.active {
                self.mpc.mode = PlannerMode::Acc;
            }
            self.tesla_decision = Some(decision);
        }
        let tesla_stop_distance = self
            .tesla_decision
            .as_ref()
            .filter(|d| d.active)
            .map(|d| maximum(0., d.distance - crate::tesla_traffic_stop::STOP_BUFFER));
        let previous_constraint = !(reset || car.standstill);
        let (limits, mut turn_limits) = if self.mpc.mode == PlannerMode::Acc {
            let limits = [-2., carrot.acceleration(speed)?];
            let future =
                turn_accel::future_curvature(input.carrot.model, input.desired_curvature, 1.)?;
            let turns = turn_accel::limit(
                &TurnInput {
                    speed,
                    curvature: future,
                    acceleration: limits,
                    lateral_maximum: 3.,
                    safety_ratio: 0.70,
                    minimum_speed: 0.1,
                    cruise_speed: Some(cruise),
                    current_curvature: input.curvature,
                },
                Some(input.carrot.model),
            )?;
            (limits, turns)
        } else {
            ([-4., 2.5], [-4., 2.5])
        };
        let turn_blocked = turn_limits[1] < limits[1] - 0.05;
        if reset {
            self.set_speed_filter(speed);
            self.desired_acceleration = clip(car.a_ego, limits[0], limits[1]);
            self.mpc
                .previous_acceleration
                .fill(self.desired_acceleration);
            self.reset_decel_timer = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?;
            self.reset_decel_start = self.desired_acceleration;
        } else if self.reset_decel_timer > 0 {
            let steps = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?
                .max(1);
            let time = clip(
                self.reset_decel_timer
                    .to_f64()
                    .ok_or(Error::Contract("reset ramp counter"))?
                    / steps.to_f64().ok_or(Error::Contract("reset ramp steps"))?,
                0.,
                1.,
            );
            self.reset_decel_timer -= 1;
            let soft = minimum(0., self.reset_decel_start - 0.05);
            let ramped = soft * time + turn_limits[0] * (1. - time);
            turn_limits[0] = maximum(turn_limits[0], minimum(0., ramped));
        }
        let filtered = self.desired_speed.update(speed);
        let [anchored_speed, anchored_accel] = standstill_planning::anchor_standstill(
            [maximum(0., filtered), self.desired_acceleration],
            speed,
            input.actuator_accel,
            reset,
            car.gas_pressed,
        );
        self.set_speed_filter(anchored_speed);
        self.desired_acceleration = anchored_accel;
        let vision_radar = self.vision_lead.radar(
            carrot.config.vision_lead_decel,
            input.carrot.radar,
            input.carrot.model,
            self.dt,
        );
        self.release_bump_brake(
            input,
            carrot,
            super::bump_release::Now {
                radar: vision_radar.as_ref().unwrap_or(input.carrot.radar),
                cruise,
                blocked: reset || turn_blocked,
            },
            mono_clock,
        )?;
        let reference = Self::parse_model(input.carrot.model)?;
        if input.force_deceleration {
            cruise = 0.;
        }
        let lead_tuning_enabled = self.vehicle.longitudinal_control
            && input.enabled
            && input.long_active_checks
            && input.lead_tuning_checks
            && !reset
            && !car.gas_pressed
            && !car.brake_pressed
            && !input.force_deceleration
            && tesla_stop_distance.is_none();
        let cutin = if !reset
            && !car.gas_pressed
            && (!self.vehicle.safety_distance
                || (lead_tuning_enabled && self.mpc.mode == PlannerMode::Acc))
        {
            lead_obstacles::predecel_limit(&input.carrot.radar.lead_cut_in_risk)
        } else {
            None
        };
        turn_limits[0] = minimum(turn_limits[0], self.desired_acceleration + 0.05);
        turn_limits[1] = maximum(turn_limits[1], self.desired_acceleration - 0.05);
        turn_limits[1] = standstill_planning::stopping_queue_settle_cap(
            turn_limits[1],
            self.desired_acceleration,
            speed,
            &input.carrot.radar.lead_one,
            carrot.config.stop_distance,
            self.mpc.mode == PlannerMode::Acc
                && !reset
                && !car.gas_pressed
                && !input.force_deceleration,
        );
        self.update_tracks(input.carrot.radar);
        let response_enabled = carrot.lead_response > 0
            && !carrot.lane_change_active
            && !reset
            && !car.gas_pressed
            && !input.force_deceleration
            && turn_limits[1] > 0.
            && cutin.is_none()
            && !self.should_stop;
        self.mpc.acceleration_limits(turn_limits[0], turn_limits[1]);
        self.mpc
            .current_state(self.desired_speed.value(), self.desired_acceleration)?;
        let change_cost_starting = carrot.config.change_cost_starting;
        let gap_enabled =
            !reset && !car.gas_pressed && !input.force_deceleration && !carrot.lane_change_active;
        // In ACC the gap controller owns the leads; the MPC plans cruise, curves and stops,
        // and its request is the upper limit of the lead-following curve.
        let follow = self.mpc.mode == PlannerMode::Acc && !reset && !self.tesla_blended;
        let lead_radar = *vision_radar.as_ref().unwrap_or(input.carrot.radar);
        let mpc_radar = if follow {
            crate::radar::Radar {
                lead_one: crate::lead::Lead::default(),
                lead_two: crate::lead::Lead::default(),
                ..lead_radar
            }
        } else {
            lead_radar
        };
        let warning = self.mpc.update(
            longitudinal_mpc::Input {
                carrot,
                radar: &mpc_radar,
                grace_radar: &lead_radar,
                reset,
                cruise,
                reference,
                personality: input.carrot.personality,
                previous_accel_constraint: previous_constraint,
                change_cost_starting,
                response_enabled,
                lead_tuning_enabled,
                safety_distance: self.vehicle.safety_distance
                    && lead_tuning_enabled
                    && input.safety_sample_ns != 0,
                sample_ns: input.safety_sample_ns,
                predecel: cutin.is_some(),
                gap_enabled,
                track_frames: self.track_frames,
                measured_acceleration: car.a_ego,
                pitch_rad: input.pitch_rad,
                cutout_enabled: !reset
                    && !car.gas_pressed
                    && !input.force_deceleration
                    && !self.should_stop,
                emergency: input.emergency,
                tesla_stop_distance,
            },
            mono_clock,
        )?;
        let previous = self.target_acceleration;
        self.targets(input, carrot, reset, follow)?;
        let planned = self.target_acceleration;
        if reset || car.gas_pressed {
            self.predecel = lead_obstacles::Predecel::default();
        }
        let cap = self
            .predecel
            .update(self.target_acceleration, previous, cutin, self.dt);
        self.target_acceleration = minimum(self.target_acceleration, cap);
        self.desired_acceleration = minimum(self.desired_acceleration, cap);
        if follow {
            self.follow_lead(&lead_radar, input, carrot);
        } else {
            self.gap_control.reset(self.target_acceleration);
        }
        let alone = !lead_radar.lead_one.status && !lead_radar.lead_two.status;
        if follow && alone && carrot.stopping() && !car.gas_pressed && !car.brake_pressed {
            let accel = self.signal_stop.update(&crate::gap_control::landing::Line {
                speed: car.v_ego,
                accel: previous,
                plan: self.target_acceleration,
                left: self.mpc.line_left,
                pitch: input.pitch_rad,
                dt: self.dt,
            });
            if (accel - self.target_acceleration).abs() > 1e-9 {
                self.target_acceleration = accel;
                self.desired_acceleration = accel;
            }
        } else {
            self.signal_stop.reset();
        }
        self.target_jerk = request_jerk(
            self.target_jerk,
            planned,
            [previous, self.target_acceleration],
            self.dt,
        );
        self.update_coasting(
            input,
            carrot,
            super::coasting::Conditions {
                cruise_kph,
                cruise,
                reset,
                turn_blocked,
                cutin,
            },
            mono_clock,
        );
        if let Some(decision) = self.tesla_decision.clone().filter(|d| d.active) {
            self.coasting_target = 0.;
            self.coasting.reset();
            if decision.hold {
                self.should_stop = true;
                self.target_speed = 0.;
                self.target_acceleration = minimum(self.target_acceleration, 0.);
                self.desired_acceleration = minimum(self.desired_acceleration, 0.);
            }
        }
        if signal_owner {
            self.apply_signal_constraints(&crate::signal::longitudinal::Input {
                now: mono_clock(),
                dt: self.dt,
                prepare_active: carrot.prepare_decision.as_ref().is_some_and(|d| d.active),
                control_active: carrot.prepare_control_active,
                hold: !crate::signal::start::departed_signal_stop(car.v_ego)
                    && carrot.start_decision.as_ref().is_some_and(|d| d.hold),
                reset,
                gas: car.gas_pressed,
                brake: car.brake_pressed,
                acc: self.mpc.mode == PlannerMode::Acc,
                lead_one: input.carrot.radar.lead_one.status,
                lead_two: input.carrot.radar.lead_two.status,
                lead_one_distance: input.carrot.radar.lead_one.d_rel,
                lead_two_distance: input.carrot.radar.lead_two.d_rel,
                soft_hold_active: car.soft_hold_active,
                ego_speed: car.v_ego,
                ego_accel: car.a_ego,
            });
        }
        if follow {
            // Signal stops and the Tesla hold may have asked for less than the lead request.
            self.gap_control.sync(self.target_acceleration);
        }
        Ok(warning)
    }

    fn follow_lead(
        &mut self,
        radar: &crate::radar::Radar,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
    ) {
        let car = input.carrot.car;
        let plan = self.target_acceleration;
        let following_time =
            longitudinal_mpc::steady_following_time(input.carrot.personality.index(), car.v_ego)
                * carrot.follow_factor;
        let Some(output) = self.gap_control.update(&crate::gap_control::Input {
            leads: [&radar.lead_one, &radar.lead_two],
            ego_speed: car.v_ego,
            ego_accel: car.a_ego,
            following_time,
            shortest_gap: input.carrot.personality.index() == 0,
            stop: carrot.config.stop_distance,
            dt: self.dt,
            plan,
            gas: car.gas_pressed,
            plan_stops: self.should_stop,
            pitch: input.pitch_rad,
        }) else {
            return;
        };
        self.mpc.desired_distance = output.target_distance;
        if output.accel < plan {
            // The lead binds: its curve is the plan's next state too.
            self.target_acceleration = output.accel;
            self.desired_acceleration = output.accel;
            self.mpc.source = crate::types::MpcSource::Lead0;
        } else {
            self.gap_control.sync(plan);
        }
        if output.hold {
            self.should_stop = true;
            self.target_acceleration = minimum(self.target_acceleration, 0.);
            self.desired_acceleration = minimum(self.desired_acceleration, 0.);
        }
        let threshold = if self.vehicle.volkswagen_meb { 15 } else { 2 };
        let suppress = self.vehicle.volkswagen_meb && (car.gas_pressed || car.a_ego > 1.);
        self.fcw |= self.gap_control.crash_count > threshold && !car.standstill && !suppress;
    }
}

/// The jerk to publish with a request that went from `from` to `to` in `dt`. A lead or a side-car
/// cap can ask for less than the MPC `planned`, and the MPC knows neither: its jerk then climbs back
/// to its own plan while the brake builds up, and card would allow only the slowest build-up.
fn request_jerk(mpc: f64, planned: f64, [from, to]: [f64; 2], dt: f64) -> f64 {
    if to < planned && to < from {
        (to - from) / dt
    } else {
        mpc
    }
}

#[cfg(test)]
mod tests {
    use super::request_jerk;

    /// 000004f4 segment 10: the lead request fell at about 3 m/s3 with the MPC jerk at +3.8.
    #[test]
    fn a_lead_that_deepens_the_brake_publishes_a_falling_jerk() {
        let jerk = request_jerk(3.76, -1.6, [-2.02, -2.17], 0.05);
        assert!((jerk + 3.).abs() < 1e-9, "{jerk}");
    }

    #[test]
    fn the_mpc_jerk_stays_with_its_own_plan_and_with_an_easing_brake() {
        assert_eq!(request_jerk(-0.8, -1., [-0.96, -1.], 0.05), -0.8);
        assert_eq!(request_jerk(3.76, -1.6, [-2.17, -2.1], 0.05), 3.76);
    }
}
