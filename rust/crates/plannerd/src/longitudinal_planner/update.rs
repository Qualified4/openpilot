use super::{CarrotPlanner, Input, LongControlState, LongitudinalPlanner, Parameters};
use crate::{
    autospeed, idm,
    lane_change_gap::CreditInput,
    lead_obstacles::{cutout_relief, FollowGeometry},
    longitudinal_mpc,
    radar::Radar,
    traffic_stop,
    turn_accel::{self, TurnInput},
    types::{MpcSource, PlannerMode},
    vision_lead, Error,
};
use openpilot_control_policy::{
    drive::TIMES,
    math::{clip, interp, maximum, minimum},
};

/// What an ACC plan needs besides the frame itself.
struct Follow<'a> {
    radar: &'a Radar,
    /// The set speed after navigation and curves, m/s.
    cruise: f64,
    accel_max: f64,
    tesla_stop: Option<f64>,
    reset: bool,
}

impl LongitudinalPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        suspended: bool,
    ) -> Result<Option<i32>, Error> {
        let previous = self.target_acceleration;
        let requested = input.experimental && self.vehicle.longitudinal_control;
        let blocked = input.emergency
            || self.fcw
            || previous <= -2.
            || previous > 2.
            || autospeed::imminent(input.carrot.radar, input.carrot.car.v_ego);
        let selected = if blocked {
            self.was_autospeed
        } else {
            requested
        };
        let elapsed = input.tick_ns.saturating_sub(self.last_tick_ns);
        let dt = if self.last_tick_ns == 0 || elapsed == 0 {
            self.dt
        } else {
            elapsed as f64 * 1e-9
        };
        self.last_tick_ns = input.tick_ns;
        self.mode = if selected {
            PlannerMode::Blended
        } else {
            PlannerMode::Acc
        };
        let car = input.carrot.car;
        let speed = car.v_ego;
        let cruise_kph = minimum(car.v_cruise, 145.);
        carrot.stop_moves_with_car = true;
        self.cruise_kph = carrot.update(
            &input.carrot,
            cruise_kph,
            self.mode,
            parameters,
            wall_clock,
            mono_clock,
            suspended,
        )?;
        self.mode = carrot.mode;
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
            // Tesla owns the stop. Deferring an engine switch must not
            // toggle model braking on alternate ticks of a hard stop.
            self.tesla_blended = requested && decision.active;
            if decision.active {
                self.mode = PlannerMode::Acc;
            }
            self.tesla_decision = Some(decision);
        }
        let tesla_stop_distance = self
            .tesla_decision
            .as_ref()
            .filter(|d| d.active)
            .map(|d| maximum(0., d.distance - crate::tesla_traffic_stop::STOP_BUFFER));
        let set_limit = car.v_cruise.min(145.) / 3.6
            * if car.v_clu_ratio > 0.5 {
                car.v_clu_ratio
            } else {
                1.
            };
        // At the speed ceiling, wait for IDM to remove positive acceleration
        // before switching. The cap and the handover slew bound then agree.
        let defer_at_limit = selected
            && !self.was_autospeed
            && !reset
            && previous > 0.
            && !input.force_deceleration
            && speed >= cruise.min(set_limit);
        if defer_at_limit {
            self.mode = PlannerMode::Acc;
        }
        let acc = self.mode == PlannerMode::Acc;
        let ceiling = if acc {
            carrot.acceleration(speed)?
        } else {
            2.5
        };
        let turn_ceiling = if acc {
            turn_accel::limit(
                &TurnInput {
                    speed,
                    curvature: turn_accel::future_curvature(
                        input.carrot.model,
                        input.desired_curvature,
                        1.,
                    )?,
                    acceleration: [-2., ceiling],
                    lateral_maximum: 3.,
                    safety_ratio: 0.70,
                    minimum_speed: 0.1,
                    cruise_speed: Some(cruise),
                    current_curvature: input.curvature,
                },
                Some(input.carrot.model),
            )?[1]
        } else {
            ceiling
        };
        let turn_blocked = turn_ceiling < ceiling - 0.05;
        let active = selected && !defer_at_limit && tesla_stop_distance.is_none();
        // Autospeed fuses the unmodified radar acceleration with the model once.
        let vision_radar = vision_lead::mpc_radar(
            carrot.config.vision_lead_decel && !active,
            input.carrot.radar,
            input.carrot.model,
        );
        let radar = vision_radar.as_ref().unwrap_or(input.carrot.radar);
        self.release_bump_brake(
            input,
            carrot,
            super::bump_release::Now {
                radar,
                cruise,
                // A slight bend lowers the ceiling, too. Only a turn that is too fast already
                // needs a brake.
                blocked: reset || turn_ceiling <= 0.,
            },
            mono_clock,
        )?;
        let hdp_ready = self.vehicle.safety_distance
            && self.vehicle.longitudinal_control
            && input.enabled
            && input.long_active_checks
            && input.hdp_fresh;
        self.hdp_active = input.hdp_enabled && hdp_ready;
        self.hdp_level = input.carrot.personality.index() as u8 + 1;
        self.update_tracks(input.carrot.radar);
        let warning = if active {
            self.hdp_active = false;
            self.autospeed(
                input,
                carrot,
                (radar, cruise, set_limit, reset),
                dt,
                mono_clock,
            )?
        } else if acc {
            self.follow(
                input,
                carrot,
                &Follow {
                    radar,
                    cruise,
                    accel_max: turn_ceiling,
                    tesla_stop: tesla_stop_distance,
                    reset,
                },
                mono_clock,
            )?;
            None
        } else {
            self.blend(input, carrot, (radar, cruise, reset), mono_clock)?
        };
        // IDM releases inherited braking at up to 4 m/s³. Limit that release
        // through convergence, without resetting IDM's path on each frame.
        let returning = self.was_autospeed || self.returning_to_idm;
        self.returning_to_idm = false;
        if returning
            && !active
            && !reset
            && tesla_stop_distance.is_none()
            && !self.fcw
            && !input.emergency
            && !autospeed::imminent(radar, speed)
            && !car.gas_pressed
            && !car.brake_pressed
        {
            let step = dt.min(self.dt);
            let mut limited = self.target_acceleration.min(previous + 1.5 * step);
            // Never soften the IDM safety boundary or delay a stop request.
            if !self.should_stop && self.idm_log.safe_accel >= 0. {
                limited = limited.max(previous - 3. * step);
            }
            if limited != self.target_acceleration {
                self.returning_to_idm = true;
                self.target_acceleration = limited;
                self.desired_acceleration = limited;
                self.target_jerk = (limited - previous) / dt;
            }
        }
        self.was_autospeed = active;
        self.update_coasting(
            input,
            carrot,
            super::coasting::Conditions {
                cruise_kph,
                cruise,
                reset,
                turn_blocked,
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
        Ok(warning)
    }

    /// ACC: the IDM engine.
    fn follow(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        follow: &Follow<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<(), Error> {
        let car = input.carrot.car;
        let level = input.carrot.personality.index();
        let driver = follow.reset || car.gas_pressed || car.brake_pressed;
        let started = clock();
        let stop_line = match follow.tesla_stop {
            Some(distance) => Some(distance),
            None if carrot.stop_distance < 500. => Some(traffic_stop::stop_point(
                carrot.stop_distance,
                carrot.config.traffic_stop_adjust,
                carrot.traffic_stop_model_lead_offset,
                idm::spacing::STANDSTILL,
                carrot.user_stop_distance >= 0.,
            )),
            None => None,
        };
        // carrot also slows its cruise target towards a stop line. The line itself is a goal here.
        let speed = if stop_line.is_some() {
            follow.cruise
        } else {
            carrot.cruise_speed
        };
        let set = minimum(car.v_cruise, 145.) / 3.6 * self.cluster_ratio;
        let credit = self.lane_change_credit(input, carrot, follow, driver)?;
        let plan = self.idm.update(&idm::Input {
            leads: [&follow.radar.lead_one, &follow.radar.lead_two],
            fresh: input.radar_valid,
            speed: car.v_ego,
            measured_accel: car.a_ego,
            driver,
            level,
            hdp: self.hdp_active,
            cap: idm::SpeedCap {
                speed,
                ahead: carrot.curve_ahead,
                floor: idm::SpeedCap::floor(speed < set - 0.3, carrot.announced_curve),
                accel_max: follow.accel_max,
            },
            stop_line,
            credit,
            lane_change: carrot.lane_change_active || carrot.lane_change_gap.active,
            curvature: input.curvature,
        });
        let log = &plan.log;
        if log.status == idm::Status::Lost && self.idm_status != idm::Status::Lost {
            self.note = Some("IDM: no usable radar or plan, slowing down".into());
        }
        self.idm_status = log.status;
        let source = match plan.goal {
            idm::Source::Lead0 => MpcSource::Lead0,
            idm::Source::Lead1 => MpcSource::Lead1,
            idm::Source::StopLine => MpcSource::E2e,
            idm::Source::Cruise | idm::Source::Safety => MpcSource::Cruise,
        };
        self.mpc.adopt(&plan, source);
        for (i, time) in TIMES[..17].iter().enumerate() {
            [
                self.speed_trajectory[i],
                self.accel_trajectory[i],
                self.jerk_trajectory[i],
            ] = plan.at(*time);
        }
        let lead_speed = follow.radar.lead_one.v_lead.max(0.);
        self.mpc.following_time = idm::spacing::time(level, lead_speed);
        self.mpc.desired_distance = log.gap_goal;
        self.fcw = plan.warning && !car.standstill && !follow.reset;
        self.base_acceleration = log.plan_accel;
        self.target_acceleration = plan.request;
        self.target_speed = plan.speed;
        self.target_jerk = plan.jerk;
        self.should_stop = plan.stop;
        if self.tesla_blended {
            let action = &input.carrot.model.action;
            self.target_acceleration = minimum(plan.request, action.desired_acceleration);
            self.target_speed = minimum(plan.speed, action.desired_velocity);
            self.should_stop |= action.should_stop;
        }
        // The experimental mode goes on from here.
        self.desired_acceleration = self.target_acceleration;
        self.set_speed_filter(car.v_ego);
        self.idm_log = *log;
        self.mpc.times = [clock() - started, 0., 0., 0.];
        Ok(())
    }

    /// Room given away behind a lead that leaves the lane, or that this car leaves behind.
    fn lane_change_credit(
        &self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        follow: &Follow<'_>,
        driver: bool,
    ) -> Result<[f64; idm::NODES], Error> {
        let mut credit = [0.; idm::NODES];
        if driver || input.force_deceleration || self.should_stop {
            return Ok(credit);
        }
        let times: [f64; idm::NODES] =
            std::array::from_fn(|i| idm::DEAD_TIME + (i + 1) as f64 * idm::STEP);
        let lead = &follow.radar.lead_one;
        let speed = input.carrot.car.v_ego;
        let time = idm::spacing::time(input.carrot.personality.index(), lead.v_lead.max(0.));
        if carrot.lane_change_gap.active {
            credit.copy_from_slice(&carrot.lane_change_gap.credit(
                Some(lead),
                &times,
                CreditInput {
                    speed,
                    max_accel: follow.accel_max,
                    follow: time,
                    stop_distance: idm::spacing::STANDSTILL,
                    ratio: carrot.config.lane_change_ratio,
                },
            )?);
        } else {
            credit = cutout_relief(
                lead,
                FollowGeometry {
                    speed,
                    follow_time: time,
                    stop_distance: idm::spacing::STANDSTILL,
                },
                &times,
            );
        }
        Ok(credit)
    }

    fn autospeed(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        (radar, cruise, set_limit, reset): (&Radar, f64, f64, bool),
        dt: f64,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let car = input.carrot.car;
        let radar = &radar.without_unusable_leads();
        let model = input.carrot.model;
        let speed = car.v_ego;
        let profile = autospeed::Profile::from(input.carrot.personality);
        let previous = if reset {
            if car.a_ego.is_finite() {
                car.a_ego
            } else {
                0.
            }
        } else {
            self.target_acceleration
        }
        .clamp(-3.5, 2.);
        if !self.was_autospeed || reset {
            self.set_speed_filter(speed);
            self.autospeed.start(previous, speed, radar, profile, reset);
            if !self.was_autospeed {
                self.mpc.seed_autospeed(speed, previous)?;
            } else {
                self.mpc.hold(previous);
            }
        } else {
            self.autospeed.advance(profile, dt.min(self.dt));
        }
        let filtered = self.desired_speed.update(speed).max(0.);
        self.mpc.current_state(filtered, previous)?;
        let warning = self.mpc.update_autospeed(
            radar,
            model,
            &self.autospeed,
            profile.jerk,
            !(reset || car.standstill),
            clock,
        )?;
        let threshold = if self.vehicle.volkswagen_meb { 15 } else { 2 };
        let suppress = self.vehicle.volkswagen_meb && (car.gas_pressed || car.a_ego > 1.);
        self.fcw = self.mpc.crashes(threshold) && !reset && !car.standstill && !suppress;
        let speeds = self.mpc.x.map(|x| x[1]);
        let accels = self.mpc.x.map(|x| x[2]);
        for (i, &time) in TIMES[..17].iter().enumerate() {
            self.speed_trajectory[i] = interp(time, &longitudinal_mpc::TIMES, &speeds)?;
            self.accel_trajectory[i] = interp(time, &longitudinal_mpc::TIMES, &accels)?;
            self.jerk_trajectory[i] = interp(time, &longitudinal_mpc::TIMES[..12], &self.mpc.jerk)?;
        }
        let mpc = autospeed::plan_accel(
            &self.speed_trajectory,
            self.accel_trajectory[0],
            self.vehicle.longitudinal_actuator_delay + self.dt,
        )?;
        let (limit, floor) = if input.force_deceleration {
            (0., -1.2)
        } else if cruise < set_limit - 1e-6 {
            (cruise, -carrot.config.navigation_decel.clamp(1.2, 3.5))
        } else {
            (set_limit, -0.5)
        };
        let mut cap = autospeed::cruise_accel(
            limit,
            filtered,
            self.autospeed.cruise,
            previous,
            self.dt,
            floor,
        )?;
        if speed >= limit {
            cap = cap.min(0.);
        }
        self.autospeed.cruise = cap;
        let e2e = self
            .autospeed
            .model_accel(model, speed, input.roll, profile, self.dt);
        let mut raw = mpc;
        if cap < raw {
            raw = cap;
            self.mpc.source = MpcSource::Cruise;
        }
        if e2e < raw {
            raw = e2e;
            self.mpc.source = MpcSource::E2e;
        }
        self.should_stop = model.action.should_stop || (speed < 0.3 && (mpc < 0.1 || cap < 0.1));
        let danger = input.emergency || self.fcw || autospeed::imminent(radar, speed);
        let mut output = self.autospeed.limit(
            raw.clamp(-3.5, 2.),
            previous,
            dt.min(self.dt),
            danger,
            reset,
        );
        if speed >= limit {
            output = output.min(0.);
        }
        self.set_speed_filter(filtered + self.dt * (previous + output) / 2.);
        self.target_acceleration = output;
        self.base_acceleration = mpc;
        self.target_speed = speed;
        let jerk = ((output - previous) / dt).clamp(-5., 5.);
        let last_jerk = self.target_jerk.clamp(-5., 5.);
        self.target_jerk = if reset {
            0.
        } else {
            last_jerk + dt / (0.1 + dt) * (jerk - last_jerk)
        };
        self.desired_acceleration = output;
        self.idm.restart(output);
        self.idm_log = idm::Log::default();
        Ok(warning)
    }

    /// Legacy temporary blend during E2ePrepare.
    fn blend(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        (radar, mut cruise, reset): (&Radar, f64, bool),
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let car = input.carrot.car;
        if reset {
            self.set_speed_filter(car.v_ego);
            self.desired_acceleration = clip(car.a_ego, -4., 2.5);
            self.mpc.hold(self.desired_acceleration);
        }
        if input.force_deceleration {
            cruise = 0.;
        }
        let filtered = self.desired_speed.update(car.v_ego);
        self.set_speed_filter(maximum(0., filtered));
        self.mpc
            .maximum_acceleration(maximum(2.5, self.desired_acceleration - 0.05));
        self.mpc
            .current_state(self.desired_speed.value(), self.desired_acceleration)?;
        let warning = self.mpc.update(
            &longitudinal_mpc::Input {
                radar,
                reset,
                cruise,
                reference: Self::parse_model(input.carrot.model)?,
                personality: input.carrot.personality,
                previous_accel_constraint: !(reset || car.standstill),
                stop_distance: idm::spacing::STANDSTILL,
                comfort_brake: carrot.comfort_brake,
            },
            clock,
        )?;
        self.blended_targets(input, reset)?;
        // ACC goes on from the request that was sent.
        self.idm.restart(self.target_acceleration);
        self.idm_log = idm::Log::default();
        Ok(warning)
    }
}
