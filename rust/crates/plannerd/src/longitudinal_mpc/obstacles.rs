use super::{
    safety_gap::Geometry, trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, TIMES,
};
use crate::{
    lane_change_gap::CreditInput,
    lead_obstacles::{cutout_relief, FollowGeometry},
    traffic_stop, Error,
};
use openpilot_control_policy::math::clip;

pub(super) struct Obstacles {
    pub rows: [[f64; 4]; 13],
    pub columns: usize,
    pub targets: [[f64; 4]; 13],
    pub binding: [usize; 13],
    credit: f64,
    shift: [f64; 13],
    tf_excess: [f64; 13],
}

impl Obstacles {
    pub fn margin(&self, node: usize, lead: usize, margin: f64) -> f64 {
        if lead == 0 && self.credit > 0. {
            let moved = self.shift[node];
            (margin + moved)
                .min(self.tf_excess[node])
                .max(margin - (self.credit - moved))
        } else {
            margin
        }
    }
}

impl LongitudinalMpc {
    pub(super) fn obstacles(
        &mut self,
        input: &mut Input<'_>,
        cruise: f64,
        stop_x: f64,
        physical: &[[f64; 2]; 13],
        geometry: &Geometry,
        lead_speeds: [&[f64; 13]; 2],
    ) -> Result<Obstacles, Error> {
        let mut result = Obstacles {
            rows: [[0.; 4]; 13],
            columns: if geometry.mode == PlannerMode::Acc {
                4
            } else {
                2
            },
            targets: [[0.; 4]; 13],
            binding: [0; 13],
            // Never stack a cut-in shift with an outstanding E1 reduction.
            credit: if self.elastic_room.is_some() || self.two_layer {
                0.
            } else {
                self.cutin_credit.credit
            },
            shift: [0.; 13],
            tf_excess: [0.; 13],
        };
        let follow = geometry.following;
        match geometry.mode {
            PlannerMode::Acc => {
                let mut integral = 0.;
                let mut previous = 0.;
                let cruise_obstacles: [f64; 13] = std::array::from_fn(|i| {
                    let lower = self.initial[1] + (TIMES[i] * self.cruise_minimum_accel * 1.05);
                    let upper = self.initial[1] + (TIMES[i] * self.maximum_accel * 1.05);
                    let speed = clip(cruise, lower, upper);
                    integral += (TIMES[i] - previous) * speed;
                    previous = TIMES[i];
                    integral
                        + trajectory::safe_distance(
                            speed,
                            follow,
                            input.carrot.comfort_brake,
                            input.carrot.config.stop_distance,
                        )
                });
                let adjustment = traffic_stop::distance_adjust(
                    input.carrot.config.traffic_stop_adjust,
                    self.initial[1],
                    input.carrot.traffic_stop_model_lead_offset,
                );
                let model_offset = input.carrot.traffic_stop_model_lead_offset;
                let compensation = if model_offset.is_finite() && model_offset > 0. {
                    0.
                } else {
                    geometry.stop
                };
                let mut traffic = traffic_stop::obstacle_distance(
                    stop_x,
                    cruise_obstacles[0],
                    adjustment + compensation,
                )?;
                // An ego stop endpoint, not a model endpoint or a measured lead:
                // cancel the standstill gap; it shares the e2e source column.
                if let Some(distance) = input
                    .tesla_stop_distance
                    .filter(|d| !input.reset && d.is_finite() && (0. ..255.).contains(d))
                {
                    traffic = traffic.min(distance + input.carrot.config.stop_distance);
                }
                let mut relief = [0.; 13];
                if input.cutout_enabled && !input.reset {
                    if input.carrot.lane_change_gap.active {
                        relief.copy_from_slice(&input.carrot.lane_change_gap.credit(
                            Some(&input.radar.lead_one),
                            &TIMES,
                            CreditInput {
                                speed: self.initial[1],
                                max_accel: self.maximum_accel,
                                follow: geometry.lead_following,
                                stop_distance: input.carrot.config.stop_distance,
                                ratio: input.carrot.config.lane_change_ratio,
                            },
                        )?);
                    } else {
                        relief = cutout_relief(
                            &input.radar.lead_one,
                            FollowGeometry {
                                speed: self.initial[1],
                                follow_time: geometry.lead_following,
                                stop_distance: input.carrot.config.stop_distance,
                            },
                            &TIMES,
                        );
                    }
                }
                for i in 0..13 {
                    let speed = geometry.predicted_speed[i];
                    if let Some(room) = self.elastic_room {
                        relief[i] = relief[i].min(room[i]);
                    }
                    if result.credit > 0. {
                        let tf_distance = geometry.tf_distance(speed);
                        let tf_equivalence = trajectory::stopped_equivalence(lead_speeds[0][i]);
                        let floor = geometry.distance(0, speed)
                            - geometry.equivalence(0, lead_speeds[0][i]);
                        let tf_floor = 0.8 * tf_distance - tf_equivalence;
                        result.shift[i] = (floor - tf_floor).clamp(0., result.credit);
                        result.tf_excess[i] =
                            (tf_distance - tf_equivalence - (floor - result.shift[i])).max(0.);
                    }
                    result.rows[i] = [
                        physical[i][0] + relief[i] + result.shift[i],
                        physical[i][1],
                        cruise_obstacles[i],
                        traffic,
                    ];
                    result.targets[i] = result.rows[i];
                    for (index, gap) in geometry.safe.iter().enumerate() {
                        if gap.is_some() {
                            result.targets[i][index] -=
                                geometry.target_distance(i, index) - geometry.tf_distance(speed);
                        }
                    }
                    result.binding[i] = trajectory::argmin(&result.targets[i]);
                }
                self.source = [
                    MpcSource::Lead0,
                    MpcSource::Lead1,
                    MpcSource::Cruise,
                    MpcSource::E2e,
                ][result.binding[0]];
                if cruise == 0. && self.source == MpcSource::Cruise {
                    for row in &mut self.parameters {
                        row[0] = -input.carrot.config.navigation_decel;
                    }
                }
                input.reference.x.fill(0.);
                input.reference.speed.fill(0.);
                input.reference.acceleration.fill(0.);
                input.reference.jerk.fill(0.);
                self.danger_factor = 0.8;
                for row in &mut self.parameters {
                    row[5] = self.danger_factor;
                }
            }
            PlannerMode::Blended => {
                for row in &mut self.parameters {
                    row[5] = 1.;
                }
                let origin = input.reference.x[0];
                let mut position = origin;
                for i in 0..13 {
                    result.rows[i][..2].copy_from_slice(&physical[i]);
                    result.targets[i] = result.rows[i];
                    let speed = geometry.predicted_speed[i];
                    let share = 1. - ((speed - 4.) / 3.).clamp(0., 1.);
                    for (index, gap) in geometry.safe.iter().enumerate() {
                        if let Some(gap) = gap {
                            let lead_speed = lead_speeds[index][i];
                            let margin = gap.comfort_with_closing(speed, lead_speed, share);
                            result.rows[i][index] -= margin;
                            if index == 0 && result.credit > 0. {
                                let tf = geometry.tf_distance(speed)
                                    - trajectory::stopped_equivalence(lead_speed);
                                let target = gap.distance(speed, geometry.stop)
                                    - gap.equivalence(lead_speed)
                                    + margin;
                                result.rows[i][index] += (target - tf).clamp(0., result.credit);
                            }
                            result.targets[i][index] = result.rows[i][index]
                                - (gap.distance(speed, geometry.stop)
                                    - geometry.tf_distance(speed));
                        }
                    }
                    result.binding[i] = trajectory::argmin(&result.targets[i][..2]);
                    let target = TIMES[i] * clip(cruise, self.initial[1] - 2., 1e3) + origin;
                    if i > 0 {
                        position += ((input.reference.speed[i] + input.reference.speed[i - 1])
                            / 2.)
                            * (TIMES[i] - TIMES[i - 1]);
                    }
                    if i == 1 {
                        self.source = if position < target {
                            MpcSource::E2e
                        } else {
                            MpcSource::Cruise
                        };
                    }
                    input.reference.x[i] = trajectory::numpy_min(&[position, target]);
                }
            }
        }
        Ok(result)
    }
}
