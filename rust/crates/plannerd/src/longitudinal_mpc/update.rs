use super::{
    cost::curve_tracking,
    safety_gap::{Geometry, SafetyGap},
    trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, Weights, TIMES,
};
use crate::{
    solver::{Field, Statistic},
    Error,
};
use openpilot_control_policy::math::{interp, maximum};

impl LongitudinalMpc {
    pub fn update(
        &mut self,
        mut input: Input<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let speed = self.initial[1];
        let acceleration = self.initial[2];
        self.status = input.radar.has_lead();
        let following = input
            .carrot
            .following_time(input.personality, speed, acceleration)?;
        let brake = input.carrot.comfort_brake;
        let stop = input.carrot.config.stop_distance;
        let (lead0, speed0, cost0) = trajectory::lead(&input.radar.lead_one, speed, stop);
        let (lead1, speed1, cost1) = trajectory::lead(&input.radar.lead_two, speed, stop);
        let tesla_stop = input
            .tesla_stop_distance
            .is_some_and(|d| !input.reset && d.is_finite() && (0. ..255.).contains(&d));
        if tesla_stop {
            self.mode = PlannerMode::Acc;
        }
        let (mode, cruise, stop_x) = if self.mode == PlannerMode::Blended {
            (self.mode, input.cruise, 1000.)
        } else {
            (
                if tesla_stop {
                    PlannerMode::Acc
                } else {
                    input.carrot.mode
                },
                input.carrot.cruise_speed,
                input.carrot.stop_distance,
            )
        };
        let predicted_speed = self
            .x
            .map(|row| trajectory::numpy_max_zero(row[1] + speed - self.x[0][1]));
        let radar = input.radar;
        let leads = [&radar.lead_one, &radar.lead_two];
        let enabled = input.safety_distance
            && !input.reset
            && !tesla_stop
            && [speed, stop, brake, following, acceleration, self.dt]
                .iter()
                .all(|v| v.is_finite())
            && predicted_speed.iter().all(|v| v.is_finite())
            && brake > 0.
            && self.dt > 0.;
        let safe = if enabled {
            Some(SafetyGap::update(
                input.carrot.config.lead_decel[input.personality.index()],
                self.dt,
                brake,
                acceleration,
                &mut self.safety_inverse_decel,
            )?)
        } else {
            // Re-engagement starts with the current setting, including changes while stopped.
            self.safety_inverse_decel = None;
            None
        };
        let safety_response = enabled && mode == PlannerMode::Acc;
        let safe = if safety_response {
            safe.map(|gap| gap.following_profile(speed))
        } else {
            safe
        };
        let cruise = self
            .stop_grace
            .cruise(safety_response, radar, speed, stop, cruise, self.dt);
        let prev_x = self.x;
        let demand = super::engine::LongitudinalDemand {
            mode,
            ego_speed: speed,
            measured_accel: input.measured_acceleration,
            following,
            brake,
            stop,
            safe,
            safety_response,
            response_enabled: input.response_enabled,
            lead_tuning_enabled: input.lead_tuning_enabled,
            lead_response: input.carrot.lead_response,
            leads: [
                super::engine::LeadDemand {
                    lead: leads[0],
                    track_frames: input.track_frames[0],
                    trajectory: &lead0,
                    speed0,
                },
                super::engine::LeadDemand {
                    lead: leads[1],
                    track_frames: input.track_frames[1],
                    trajectory: &lead1,
                    speed0: speed1,
                },
            ],
            predicted_speed,
            previous_x: &prev_x,
            danger_factor: self.danger_factor,
            emergency: input.emergency,
            predecel: input.predecel,
            reset: input.reset,
            lane_change_active: input.carrot.lane_change_active,
            curve_tracking: 1.,
            following_jerk_factor: input.carrot.following.jerk_factor,
        };
        let env = super::engine::compute_envelope(&demand);
        let per_lead = env.per_lead;
        let lead_following = env.lead_following;
        let trajectories = [lead0, lead1];
        let cost = [cost0, cost1];
        let geometry = Geometry {
            safe: per_lead,
            predicted_speed,
            reaction: std::array::from_fn(|_node| {
                std::array::from_fn(|index| {
                    per_lead[index].map_or(SafetyGap::REACTION, |gap| gap.reaction)
                })
            }),
            mode,
            following,
            lead_following,
            brake,
            stop,
        };
        self.gap_predicted_speed = predicted_speed;
        self.base_desired_distances = env.base_desired;
        self.cutin_credit.update(
            geometry.safe[0].map(|_| leads[0]),
            input.sample_ns,
            !input.carrot.lane_change_gap.active
                && !input.carrot.lane_change_active
                && !input.predecel,
            self.base_desired_distances[0] - leads[0].d_rel - geometry.comfort(0, speed, speed),
            self.dt,
        );
        let physical = std::array::from_fn(|i| {
            std::array::from_fn(|index| {
                trajectories[index][i][0] + geometry.equivalence(index, trajectories[index][i][1])
            })
        });
        let cost_shifts = std::array::from_fn(|i| {
            std::array::from_fn(|lead| {
                if mode != PlannerMode::Acc {
                    return 0.;
                }
                let [distance, speed] = cost[lead][i];
                (physical[i][lead] - (distance + geometry.equivalence(lead, speed))).max(0.)
            })
        });
        for row in &mut self.parameters {
            row[0] = if input.reset { acceleration } else { -4. };
            row[1] = maximum(
                0.,
                if input.reset {
                    acceleration
                } else {
                    self.maximum_accel
                },
            );
        }
        let obstacles = self.obstacles(
            &mut input,
            cruise,
            stop_x,
            &physical,
            &geometry,
            [&lead0.map(|row| row[1]), &lead1.map(|row| row[1])],
        )?;
        let node0_lead = (obstacles.binding[0] < 2).then_some(obstacles.binding[0]);
        let end = &obstacles.targets[12];
        let end_lead = (obstacles.binding[12] < 2).then_some(obstacles.binding[12]);
        let end_lead_weight = if let Some(el) = end_lead {
            let other_min = trajectory::numpy_min(&end[2..obstacles.columns]);
            if other_min.is_finite() && end[el].is_finite() {
                ((other_min - end[el]) / 2.0).clamp(0., 1.)
            } else {
                1.0
            }
        } else {
            0.0
        };
        let curve_tracking =
            if mode == PlannerMode::Acc && !input.reset && !tesla_stop && input.carrot.vision_curve
            {
                curve_tracking(&obstacles.binding, speed - cruise)
            } else {
                1.
            };
        let mut demand = demand;
        demand.curve_tracking = curve_tracking;
        let unified = super::engine::compute_costs(
            &demand,
            &env,
            super::engine::BindingContext {
                node0_lead,
                end_lead,
                end_lead_weight,
            },
        );
        self.response_active = unified.recovery_open > 0.05;
        self.response_level = if self.response_active {
            input.carrot.lead_response
        } else {
            0
        };
        let weights = Weights {
            previous_accel_constraint: input.previous_accel_constraint,
            jerk_factor: unified.jerk_factor,
            change_cost_starting: input.change_cost_starting,
            change_cost_factor: unified.change_cost_factor,
            jerk_cost_factor: unified.jerk_cost_factor,
            obstacle_cost_factor: unified.obstacle_cost_factor,
        };
        self.set_plan_weights(weights, unified.stop_speed_weight, &[0.; 12])?;
        self.apply_unified_margins(
            &input,
            &geometry,
            &trajectories,
            &physical,
            &obstacles,
            &env.comfort_margins,
            &cost_shifts,
        );
        for (index, row) in self.reference.iter_mut().enumerate() {
            row[1] = input.reference.x[index];
            row[2] = input.reference.speed[index];
            row[3] = input.reference.acceleration[index];
            row[5] = input.reference.jerk[index];
        }
        for stage in 0..12 {
            self.solver
                .set(stage, Field::Reference, &self.reference[stage])?;
        }
        self.solver
            .set(12, Field::Reference, &self.reference[12][..5])?;
        for (i, row) in self.parameters.iter_mut().enumerate() {
            let column = obstacles.binding[i];
            row[2] = if geometry.safe.iter().any(Option::is_some) {
                obstacles.rows[i][column]
            } else {
                trajectory::numpy_min(&obstacles.rows[i][..obstacles.columns])
            };
            row[3] = self.previous_acceleration[i];
            let [follow, danger, brake] = geometry.solver_values(i, column, row[5]);
            row[4] = follow;
            row[5] = danger;
            row[6] = brake;
            row[7] = stop;
        }
        self.following_time = lead_following;
        self.solve_failed = false;
        let warning = self.run(clock)?;
        if mode == PlannerMode::Acc {
            self.predicted_danger_margin = 1000.;
            let mut min_margin = f64::INFINITY;
            for (index, lead) in leads.iter().enumerate() {
                if !lead.status || !super::engine::lead_kinematics_finite(lead) {
                    continue;
                }
                for (i, time) in TIMES.iter().enumerate() {
                    if *time > 0.2 && *time < 3. {
                        let raw_pos =
                            super::engine::raw_lead_position(lead, &trajectories[index], i);
                        let raw_phys =
                            raw_pos + geometry.equivalence(index, trajectories[index][i][1]);
                        let margin = raw_phys
                            - self.x[i][0]
                            - geometry.danger(index, self.x[i][1], self.danger_factor);
                        if margin.is_finite() {
                            min_margin = min_margin.min(margin);
                        }
                    }
                }
            }
            if min_margin.is_finite() {
                self.predicted_danger_margin = min_margin;
            }
        }
        let crashed = leads.iter().enumerate().any(|(index, lead)| {
            lead.status
                && lead.model_prob > 0.9
                && super::engine::lead_kinematics_finite(lead)
                && TIMES.iter().enumerate().any(|(i, time)| {
                    *time < 5.
                        && super::engine::raw_lead_position(lead, &trajectories[index], i)
                            - self.x[i][0]
                            < 0.25
                })
        });
        self.crash_count = if crashed { self.crash_count + 1 } else { 0 };
        if self.mode == PlannerMode::Blended {
            let close = |index| {
                (0..13).any(|i| {
                    (obstacles.rows[i][index] - geometry.distance(index, self.x[i][1]))
                        - self.x[i][0]
                        < 0.
                })
            };
            if close(0) {
                self.source = MpcSource::Lead0;
            }
            if close(1) && physical[0][1] - physical[0][0] != 0. {
                self.source = MpcSource::Lead1;
            }
        }
        Ok(warning)
    }

    pub fn run(&mut self, clock: &mut impl FnMut() -> f64) -> Result<Option<i32>, Error> {
        for stage in 0..13 {
            self.solver
                .set(stage, Field::Parameters, &self.parameters[stage])?;
        }
        self.solver.set(0, Field::LowerBound, &self.initial)?;
        self.solver.set(0, Field::UpperBound, &self.initial)?;
        self.solution_status = self.solver.solve();
        self.times = [
            Statistic::TotalTime,
            Statistic::QpTime,
            Statistic::LinearizationTime,
            Statistic::IntegratorTime,
        ]
        .map(|field| self.solver.statistic(field));
        for (stage, row) in self.x.iter_mut().enumerate() {
            self.solver.get(stage, Field::State, row)?;
        }
        for (stage, row) in self.u.iter_mut().enumerate() {
            self.solver.get(stage, Field::Control, row)?;
        }
        self.speed = self.x.map(|row| row[1]);
        self.acceleration = self.x.map(|row| row[2]);
        self.jerk = self.u.map(|row| row[0]);
        for (i, value) in self.previous_acceleration.iter_mut().enumerate() {
            *value = interp(TIMES[i] + self.dt, &TIMES, &self.acceleration)?;
        }
        let now = clock();
        let mut warning = None;
        if self.solution_status != 0 {
            self.solve_failed = true;
            if now > self.last_warning + 5. {
                self.last_warning = now;
                warning = Some(self.solution_status);
            }
            self.reset()?;
        }
        Ok(warning)
    }
}
