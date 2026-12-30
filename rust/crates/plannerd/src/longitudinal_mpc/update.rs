use super::{
    cost::{curve_tracking, release_weights},
    lead_jerk::CurrentLead,
    reference::{self, steady_gap, Boundary, Bounds, Diagnostics, Goal},
    safety_gap::{Geometry, SafetyGap},
    stop_gap::{stop_speed_weight, StopGapSample},
    trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, Weights, TIMES,
};
use crate::{
    carrot::CarrotPlanner,
    lead_response::{self, ResponseInput},
    solver::{Field, Statistic},
    standstill_planning::low_speed_lead_creep_suppress,
    traffic_stop, Error,
};
use openpilot_control_policy::math::{interp, maximum, smoothstep, uphill_gravity};

// A brief slowdown from highway speed must not spend braking distance before
// the next acceleration. Ease recovery back in only on return to city speed.
fn city_reentry(highway: &mut bool, speed: f64) -> f64 {
    if speed >= 65. / 3.6 {
        *highway = true;
    } else if speed <= 50. / 3.6 {
        *highway = false;
    }
    if *highway {
        1. - smoothstep((speed * 3.6 - 50.) / 5.)
    } else {
        1.
    }
}

fn recovery_weight(speed: f64, leads: [&crate::lead::Lead; 2], desired: [f64; 2]) -> f64 {
    if !(2.5..65. / 3.6).contains(&speed) {
        return 0.;
    }
    let mut weight: Option<f64> = None;
    for (lead, base) in leads.into_iter().zip(desired) {
        if !lead.status {
            continue;
        }
        if !lead.valid_for_tuning() || !base.is_finite() || base <= 0. {
            return 0.;
        }
        let far = smoothstep((lead.d_rel / base - 1.2) / 0.3);
        let calm = 1. - smoothstep((-lead.a_lead_k - 0.2) / 0.6);
        let steady = 1. - smoothstep((speed - lead.v_lead - 0.5) / 1.5);
        weight = Some(weight.unwrap_or(1.).min(far * calm * steady));
    }
    let slow = 1. - smoothstep((speed - 13.89) / 4.17);
    weight.unwrap_or(0.) * smoothstep((speed - 2.5) / 2.5) * slow
}

/// How far past the distance the driver has set the older plan stops at a red light, m. The setting
/// was tuned by where the car ended up, so the reference path aims there.
fn stop_line_carry(carrot: &CarrotPlanner, speed: f64) -> f64 {
    let model_lead = carrot.traffic_stop_model_lead_offset;
    if model_lead.is_finite() && model_lead > 0. {
        // A standing car behind the line: keep the distance to it.
        return 0.;
    }
    // The model's stop used to come in late by 0.4 s of driving, a distance set by hand did not.
    let late = if carrot.user_stop_distance >= 0. {
        0.
    } else {
        1.5
    };
    late + 0.5 + traffic_stop::creep_allowance(speed)
}

struct Follow<'a> {
    setting: SafetyGap,
    /// The next lower gap setting and the seconds taken off the first lead's gap.
    elastic: Option<(SafetyGap, f64)>,
    cruise: f64,
    stop: f64,
    lead_following: f64,
    physical: [[[f64; 2]; 13]; 2],
    obstacles: &'a super::obstacles::Obstacles,
    raw: &'a [[f64; 2]; 13],
}

impl LongitudinalMpc {
    pub fn update(
        &mut self,
        mut input: Input<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let speed = self.initial[1];
        let reentry = city_reentry(&mut self.highway_following, speed);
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
        let setting = safe;
        let two_layer = self.two_layer && safety_response;
        let mut elastic = None;
        let safe = if safety_response {
            safe.map(|gap| gap.following_profile(speed))
        } else {
            safe
        };
        let cruise = self
            .stop_grace
            .cruise(safety_response, radar, speed, stop, cruise, self.dt);
        let per_lead = leads.map(|lead| {
            safe.filter(|_| lead.valid_for_tuning()).map(|gap| {
                if safety_response {
                    gap.for_lead(speed, lead)
                } else {
                    gap
                }
            })
        });
        let lead_following = if per_lead.iter().any(Option::is_some) {
            safe.map_or(following, |gap| gap.following(speed))
        } else {
            following
        };
        let a_lamp = -0.30 - uphill_gravity(input.pitch_rad);
        let trajectories = [lead0, lead1];
        let cost = [cost0, cost1];
        let mut geometry = Geometry {
            safe: per_lead,
            predicted_speed,
            reaction: std::array::from_fn(|node| {
                std::array::from_fn(|index| {
                    if let Some(gap) = per_lead[index].filter(|_| safety_response) {
                        gap.stopping_reaction(
                            predicted_speed[node],
                            trajectories[index][node][1],
                            acceleration,
                        )
                    } else {
                        SafetyGap::REACTION
                    }
                })
            }),
            mode,
            following,
            lead_following,
            brake,
            stop,
        };
        self.gap_predicted_speed = predicted_speed;
        self.base_desired_distances = std::array::from_fn(|index| {
            let lead_speed = [speed0, speed1][index];
            geometry.safe[index].map_or_else(
                || trajectory::scalar_desired_distance(speed, lead_speed, following, brake, stop),
                |gap| gap.desired(speed, lead_speed, stop),
            )
        });
        self.cutin_credit.update(
            geometry.safe[0].map(|_| leads[0]),
            input.sample_ns,
            !input.carrot.lane_change_gap.active
                && !input.carrot.lane_change_active
                && !input.predecel,
            self.base_desired_distances[0] - leads[0].d_rel - geometry.comfort(0, speed, speed),
            self.dt,
        );
        // Credit is determined on the unmodified profile. Only the first column may change.
        self.elastic_room = None;
        let level = input.personality.index();
        if let Some(base) = safe.filter(|_| {
            safety_response
                && input.elastic_ready
                && (self.hdp_active || self.elastic.recovering())
                && level > 0
                && per_lead[0].is_some()
        }) {
            let lower_setting = SafetyGap::update(
                input.carrot.config.lead_decel[level - 1],
                self.dt,
                brake,
                acceleration,
                &mut None,
            )?;
            let lower = lower_setting.following_profile(speed);
            let seconds = self.elastic.update(super::elastic_gap::Sample {
                stamp: input.sample_ns,
                level,
                active: self.hdp_active,
                inhibit: self.cutin_credit.credit > 0.
                    || input.predecel
                    || input.carrot.lane_change_gap.active
                    || input.carrot.lane_change_active
                    || input.track_frames[0] < 3,
                speed,
                stop,
                lead: leads[0],
                base,
                lower,
            });
            if seconds > 0. {
                elastic = Some((lower_setting, seconds));
                let compressed = base.compressed(lower, seconds);
                let gap = compressed.for_lead(speed, leads[0]);
                let floor = lower.for_lead(speed, leads[0]);
                self.base_desired_distances[0] = gap.desired(speed, speed0, stop);
                let remaining = (base.following(speed) - seconds - lower.following(speed)).max(0.);
                self.elastic_room =
                    Some(geometry.compress_first(gap, floor, remaining, &lead0, acceleration));
            }
        } else {
            self.elastic = Default::default();
        }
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
        if let Some(setting) = setting.filter(|_| two_layer) {
            let warning = self.follow_reference(
                &input,
                Follow {
                    setting,
                    elastic,
                    cruise,
                    stop,
                    lead_following,
                    physical: [lead0, lead1],
                    obstacles: &obstacles,
                    raw: &physical,
                },
                clock,
            )?;
            self.watch_collision(&input, &lead0);
            return Ok(warning);
        }
        self.approach.update(
            geometry.safe[0]
                .filter(|_| mode == PlannerMode::Acc)
                .map(|_| leads[0]),
            lead0[12][1],
            speed,
            stop,
            self.dt,
        );
        let lead_index = usize::from(self.source == MpcSource::Lead1);
        let response_lead = leads[lead_index];
        // The response path keeps the source's 4 m default. Only the
        // extrapolation and settle cap use the configured stop distance.
        let response_creep = if response_lead.status {
            low_speed_lead_creep_suppress(
                speed,
                response_lead.d_rel,
                response_lead.v_lead,
                response_lead.a_lead_k,
                4.,
            )
        } else {
            0.
        };
        let request = lead_response::request(ResponseInput {
            level: input.carrot.lead_response,
            enabled: mode == PlannerMode::Acc
                && input.response_enabled
                && input.track_frames[lead_index] >= 3,
            allow_opening: input.lead_tuning_enabled && response_lead.valid_for_tuning(),
            source: self.source,
            lead_status: response_lead.status
                && response_lead.radar
                && response_lead.radar_track_id >= 0,
            lead_acceleration: response_lead.a_lead_k * (1. - response_creep),
            ego_acceleration: input.measured_acceleration,
            relative_speed: response_lead.v_rel,
            gap_margin: if response_lead.status {
                response_lead.d_rel - self.base_desired_distances[lead_index]
            } else {
                -1.
            },
            speed_error: cruise - speed,
        });
        let request = self
            .response_state
            .update(request, self.dt, response_lead.radar_track_id)?;
        self.response_active = request.active;
        self.response_level = if request.active { request.level } else { 0 };
        // Use the lead binding at the end of the actual ACC horizon, which can
        // differ from the source selected at node zero.
        let end = &obstacles.targets[12];
        let stop_index = trajectory::argmin(&end[..2]);
        let stop_lead = leads[stop_index];
        let valid_stop_lead = stop_lead.valid_for_tuning();
        if valid_stop_lead {
            self.stop_gap
                .select_lead((stop_index, stop_lead.radar, stop_lead.radar_track_id));
        }
        let obstacle_cost_factor = self.stop_gap.update(&StopGapSample {
            enabled: mode == PlannerMode::Acc
                && input.lead_tuning_enabled
                && !input.reset
                && !tesla_stop,
            lead_status: valid_stop_lead,
            lead_sets_stop: end[stop_index] <= trajectory::numpy_min(end) + 1e-6,
            v_ego: speed,
            lead_end_speed: [lead0[12][1], lead1[12][1]][stop_index],
            gap_excess: stop_lead.d_rel - self.base_desired_distances[stop_index],
            dt: self.dt,
            a_lamp,
        });
        let lead_jerk_scale = self.lead_jerk.scale(
            mode == PlannerMode::Acc && !input.reset && geometry.safe[0].is_some(),
            &input.radar.lead_one,
            std::array::from_fn(|index| {
                leads[index].status.then(|| CurrentLead {
                    // This frame's lead path (its aLeadK included) against the plan so far, from
                    // now to 3 s, the same span as the predicted danger margin plus node zero.
                    margin: TIMES
                        .iter()
                        .enumerate()
                        .filter(|(_, time)| **time < 3.)
                        .map(|(i, _)| {
                            let (position, ego) = if i == 0 {
                                (0., speed)
                            } else {
                                (self.x[i][0], self.x[i][1])
                            };
                            physical[i][index]
                                - position
                                - geometry.danger(index, ego, self.danger_factor)
                        })
                        .fold(f64::INFINITY, f64::min),
                    a_lead: leads[index].a_lead_k,
                })
            }),
        );
        let curve_tracking =
            if mode == PlannerMode::Acc && !input.reset && !tesla_stop && input.carrot.vision_curve
            {
                curve_tracking(&obstacles.binding, speed - cruise)
            } else {
                1.
            };
        let mut weights = Weights {
            previous_accel_constraint: input.previous_accel_constraint,
            jerk_factor: input.carrot.following.jerk_factor * lead_jerk_scale,
            change_cost_starting: input.change_cost_starting,
            change_cost_factor: request.a_change_cost_factor,
            jerk_cost_factor: request.jerk_cost_factor,
            obstacle_cost_factor: obstacle_cost_factor * self.approach.cost() * curve_tracking,
        };
        // ACC clears the speed and acceleration references in obstacles().
        // Weight those zero targets only while the corresponding lead binds.
        let lift = if safety_response && per_lead[lead_index].is_some() {
            let margin =
                physical[0][lead_index] - geometry.danger(lead_index, speed, self.danger_factor);
            let lift = weights.tune_lead(&input, lead_index, speed, acceleration, margin);
            if weights.jerk_factor > 1. {
                let rho = reentry * recovery_weight(speed, leads, self.base_desired_distances);
                if rho > 0. {
                    weights.jerk_factor = 1. + (weights.jerk_factor - 1.) * (1. - rho);
                }
            }
            lift
        } else {
            0.
        };
        let release = release_weights(&obstacles.binding, lead_index, cruise > speed + 0.5, lift);
        let stop_weight =
            if safety_response && valid_stop_lead && obstacles.binding[12] == stop_index {
                stop_speed_weight(speed, stop, stop_lead)
            } else {
                0.
            };
        self.set_plan_weights(weights, stop_weight, &release)?;
        let comfort_reliefs = self.gaps(
            &input,
            &geometry,
            &trajectories,
            &physical,
            &obstacles,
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
        let mut warning = self.run(clock)?;
        if comfort_reliefs.iter().flatten().any(|v| *v != 0.)
            && self.solution_status == 0
            && self.comfort_states.iter().any(|state| state.relief > 0.)
        {
            let reserve_ok = [lead0, lead1].iter().enumerate().all(|(index, lead)| {
                if !comfort_reliefs.iter().any(|row| row[index] != 0.) {
                    return true;
                }
                let gaps = std::array::from_fn(|i| lead[i][0] - self.x[i][0]);
                let danger = std::array::from_fn(|i| {
                    physical[i][index]
                        - self.x[i][0]
                        - geometry.danger(index, self.x[i][1], self.danger_factor)
                });
                crate::braking_gap::has_reserve(&self.speed, &gaps, &danger, &TIMES, stop)
            });
            if !reserve_ok {
                for (row, relief) in self.gap_margins.iter_mut().zip(comfort_reliefs) {
                    for i in 0..2 {
                        row[i] += relief[i];
                    }
                }
                for state in &mut self.comfort_states {
                    state.relief = 0.;
                }
                // Admission used the preceding solution, not the just-computed trial.
                let predicted_speed = self.gap_predicted_speed;
                self.gap_reference(&predicted_speed, &obstacles);
                self.displayed_gap(&input, &physical, &obstacles, &geometry, [speed0, speed1]);
                for stage in 0..12 {
                    self.solver
                        .set(stage, Field::Reference, &self.reference[stage])?;
                }
                self.solver
                    .set(12, Field::Reference, &self.reference[12][..5])?;
                let trial_times = self.times;
                warning = self.run(clock)?.or(warning);
                for (value, trial) in self.times.iter_mut().zip(trial_times) {
                    *value += trial;
                }
            }
        }
        if mode == PlannerMode::Acc {
            self.predicted_danger_margin = 1000.;
            if input.radar.lead_one.status {
                let margins: Vec<_> = TIMES
                    .iter()
                    .enumerate()
                    .filter(|(_, time)| **time > 0.2 && **time < 3.)
                    .map(|(i, _)| {
                        physical[i][0]
                            - self.x[i][0]
                            - geometry.danger(0, self.x[i][1], self.danger_factor)
                    })
                    .collect();
                self.predicted_danger_margin = trajectory::numpy_min(&margins);
            }
        }
        if mode == PlannerMode::Acc
            && !input.reset
            && !self.solve_failed
            && input.radar.lead_one.status
            && geometry.safe[0].is_some()
        {
            self.lead_jerk
                .record(self.predicted_danger_margin, &input.radar.lead_one);
        }
        self.watch_collision(&input, &lead0);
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

    fn watch_collision(&mut self, input: &Input<'_>, lead: &[[f64; 2]; 13]) {
        let crashed = TIMES
            .iter()
            .enumerate()
            .any(|(i, time)| *time < 5. && lead[i][0] - self.x[i][0] < 0.25);
        self.crash_count = if crashed && input.radar.lead_one.model_prob > 0.9 {
            self.crash_count + 1
        } else {
            0
        };
    }

    /// Track one reference path with one set of weights.
    fn follow_reference(
        &mut self,
        input: &Input<'_>,
        follow: Follow<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let speed = self.initial[1];
        let stop = follow.stop;
        let leads = [&input.radar.lead_one, &input.radar.lead_two];
        let boundary = Boundary::new(stop);
        if let Some(note) = self.far_cutout.update(leads[0], input.sample_ns, speed) {
            self.notes.push(note);
        }
        let mut goals = [None; 3];
        // Without a lead the boundary is far out of reach.
        let mut nearest = [1e4_f64; 13];
        self.urgent = 0.;
        self.jump = 0.;
        // Share of full braking that the car does not have yet.
        let idle = (1. + input.measured_acceleration / 4.).clamp(0., 1.);
        for (index, lead) in leads.into_iter().enumerate() {
            if !lead.status {
                self.accel_forecasts[index] = Default::default();
                continue;
            }
            let room = boundary.obstacle(follow.physical[index][0]) - boundary.distance(speed);
            let spare = room / speed.max(1.);
            let accel = self.accel_forecasts[index].update(
                lead,
                input.sample_ns,
                spare,
                [
                    speed,
                    idle,
                    stop,
                    steady_gap(follow.setting, lead.v_lead, stop),
                ],
            );
            self.urgent = self.urgent.max(self.accel_forecasts[index].urgent);
            self.jump = self.jump.max(self.accel_forecasts[index].jump);
            let mut path = reference::forecast(lead, accel, speed, stop, spare);
            let edge = reference::boundary_path(lead, speed, stop, room, spare);
            for (node, row) in edge.into_iter().enumerate() {
                nearest[node] = nearest[node].min(boundary.obstacle(row));
            }
            if index == 0 {
                // Room granted for a lane change or for a lead that leaves the lane.
                for (node, row) in path.iter_mut().enumerate() {
                    row[0] += follow.obstacles.rows[node][0] - follow.raw[node][0];
                }
            }
            let filter = self.accel_forecasts[index];
            goals[index] = Some(Goal::lead(&path, stop, |lead_speed| {
                let gap = steady_gap(follow.setting, lead_speed, stop)
                    + filter.extra_gap(lead, lead_speed);
                match follow.elastic.filter(|_| index == 0) {
                    Some((lower, seconds)) => {
                        (gap - seconds * lead_speed).max(steady_gap(lower, lead_speed, stop))
                    }
                    None => gap,
                }
            }));
            self.base_desired_distances[index] = path[0][0] - goals[index].map_or(0., |g| g.x[0]);
        }
        let line = follow.obstacles.rows[0][3] - stop + stop_line_carry(input.carrot, speed);
        if line < 500. {
            goals[2] = Some(Goal::stop_line(line));
        }
        let path = reference::path(
            speed,
            goals,
            &Bounds {
                cruise: follow.cruise,
                minimum_accel: self.cruise_minimum_accel,
                maximum_accel: self.maximum_accel,
            },
        );
        self.source = match path.source {
            Some(0) => MpcSource::Lead0,
            Some(1) => MpcSource::Lead1,
            Some(_) => MpcSource::E2e,
            None => MpcSource::Cruise,
        };
        self.desired_distance = if leads.iter().any(|lead| lead.status) {
            self.base_desired_distances
                [usize::from(self.source == MpcSource::Lead1 || !leads[0].status)]
        } else {
            0.
        };
        self.response_active = false;
        self.response_level = 0;
        let stopping = if path.source.is_some() {
            1. - smoothstep(path.v[12])
        } else {
            0.
        };
        self.set_tracking_weights(stopping, self.urgent)?;
        let delay = boundary.planning_delay(speed, self.urgent * idle);
        for (i, obstacle) in nearest.into_iter().enumerate() {
            self.reference[i] = [0., path.x[i], path.v[i], 0., 0., 0.];
            let row = &self.reference[i];
            self.solver.set(
                i,
                Field::Reference,
                if i < 12 { &row[..] } else { &row[..5] },
            )?;
            self.parameters[i][2..].copy_from_slice(&[
                obstacle,
                self.previous_acceleration[i],
                delay,
                1.,
                boundary.decel,
                boundary.margin,
            ]);
        }
        self.following_time = follow.lead_following;
        self.solve_failed = false;
        let warning = self.run(clock)?;
        self.diagnostics = Diagnostics {
            goal_gap: self.base_desired_distances[0],
            safety_margin: (0..13)
                .filter(|i| TIMES[*i] < 5.)
                .map(|i| self.parameters[i][2] - self.x[i][0] - boundary.distance(self.x[i][1]))
                .fold(f64::INFINITY, f64::min),
        };
        self.predicted_danger_margin = self.diagnostics.safety_margin.min(1000.);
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

#[cfg(test)]
mod recovery_tests {
    use super::{city_reentry, recovery_weight};

    #[test]
    fn brief_highway_slowdown_does_not_restart_recovery() {
        let mut highway = false;
        for (kph, expected) in [
            (56., 1.),
            (70., 0.),
            (56., 0.),
            (52.5, 0.5),
            (50., 1.),
            (56., 1.),
        ] {
            assert!((city_reentry(&mut highway, kph / 3.6) - expected).abs() < 1e-9);
        }
    }
    use crate::lead::Lead;

    #[test]
    fn all_active_leads_must_allow_recovery() {
        let far = Lead {
            status: true,
            d_rel: 20.,
            v_lead: 10.,
            ..Lead::default()
        };
        let none = Lead::default();
        let weight = |speed, a: &Lead, b: &Lead| recovery_weight(speed, [a, b], [10., 10.]);
        assert_eq!(weight(10., &far, &none), 1.);
        assert_eq!(weight(10., &none, &far), 1.);
        assert_eq!(weight(10., &none, &none), 0.);
        for speed in [0., 2.4, 2.5, 65. / 3.6, 22.] {
            assert_eq!(
                weight(
                    speed,
                    &Lead {
                        v_lead: speed,
                        ..far
                    },
                    &none
                ),
                0.
            );
        }
        for blocked in [
            Lead { d_rel: 12., ..far },
            Lead { v_lead: 8., ..far },
            Lead {
                a_lead_k: -0.8,
                ..far
            },
        ] {
            assert_eq!(weight(10., &far, &blocked), 0.);
            assert_eq!(weight(10., &blocked, &none), 0.);
        }
        assert!((weight(16., &Lead { v_lead: 16., ..far }, &none) - 0.5).abs() < 0.02);
    }
}
