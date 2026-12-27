use super::{
    obstacles::Obstacles, safety_gap::Geometry, trajectory, Input, LongitudinalMpc, PlannerMode,
    TIMES,
};
use crate::gap_recovery::{GapForecast, GapSample};
use openpilot_control_policy::math::{maximum, smoothstep};

impl LongitudinalMpc {
    pub(super) fn gaps(
        &mut self,
        input: &Input<'_>,
        geometry: &Geometry,
        trajectories: &[[[f64; 2]; 13]; 2],
        physical: &[[f64; 2]; 13],
        obstacles: &Obstacles,
        cost_shifts: &[[f64; 2]; 13],
    ) -> [[f64; 2]; 13] {
        let speed = self.initial[1];
        let predicted_speed = geometry.predicted_speed;
        let following = geometry.lead_following;
        let mut integral = 0.;
        let mut previous_time = 0.;
        let predicted_distance: [f64; 13] = std::array::from_fn(|i| {
            let velocity = if i == 0 {
                predicted_speed[0]
            } else {
                (predicted_speed[i] + predicted_speed[i - 1]) * 0.5
            };
            integral += (TIMES[i] - previous_time) * velocity;
            previous_time = TIMES[i];
            integral
        });
        self.gap_margins.fill([0.; 2]);
        let mut reliefs = [[0.; 2]; 13];
        for (index, lead) in [&input.radar.lead_one, &input.radar.lead_two]
            .into_iter()
            .enumerate()
        {
            let eligible = geometry.mode == PlannerMode::Acc
                && input.gap_enabled
                && !input.reset
                && !input.carrot.lane_change_active
                && input.track_frames[index] >= 3
                && lead.status
                && lead.radar;
            self.gap_states[index].update(GapSample {
                level: input.carrot.lead_response,
                track_id: lead.radar_track_id,
                enabled: eligible,
                dt: self.dt,
                ego_speed: speed,
                lead_speed: if eligible { lead.v_lead } else { 0. },
                relative_speed: if eligible { lead.v_rel } else { 0. },
                distance: if eligible { lead.d_rel } else { 0. },
                desired_distance: self.base_desired_distances[index],
                base_tf: following,
                stop_distance: input.carrot.config.stop_distance,
            });
            // Reduce only the cost of closing a surplus, never the stopping constraint.
            // Use the measured surplus for the whole horizon so a forecast error
            // cannot create its own clearance. Keep the full margin on fast approaches.
            let (weight, budget, taper) = if eligible && geometry.safe[index].is_some() {
                let slack = lead.d_rel - geometry.stop - speed * following;
                let closing_speed = (speed - lead.v_lead).max(0.);
                let weight = smoothstep((lead.v_lead - 14.) / 6.)
                    * smoothstep(slack / 6.)
                    * (1. - smoothstep(-lead.a_lead_k / 1.5));
                (
                    weight,
                    slack.clamp(0., 14.),
                    1. - smoothstep((closing_speed - 1.5) / 2.),
                )
            } else {
                (0., 0., 0.)
            };
            let lead_speeds = trajectories[index].map(|row| row[1]);
            let distances =
                std::array::from_fn(|i| trajectories[index][i][0] - predicted_distance[i]);
            let desired = std::array::from_fn(|i| {
                geometry.distance(index, predicted_speed[i])
                    - geometry.equivalence(index, lead_speeds[i])
                    + geometry.comfort(index, predicted_speed[i], lead_speeds[i])
            });
            let margins = self.gap_states[index].margins(GapForecast {
                level: input.carrot.lead_response,
                times: &TIMES,
                ego_speeds: &predicted_speed,
                lead_speeds: &lead_speeds,
                base_tf: following,
                stop_distance: input.carrot.config.stop_distance,
                lead_distances: Some(&distances),
                desired_distances: Some(&desired),
            });
            let danger = std::array::from_fn(|i| {
                physical[i][index]
                    - predicted_distance[i]
                    - geometry.danger(index, predicted_speed[i], self.parameters[0][5])
            });
            let comfort = &mut self.comfort_states[index];
            comfort.update(crate::braking_gap::Observation {
                enabled: eligible,
                track_id: lead.radar_track_id,
                dt: self.dt,
                distance: if eligible { lead.d_rel } else { 0. },
                relative_speed: if eligible { lead.v_rel } else { 0. },
            });
            let relief = comfort.comfort_relief(crate::braking_gap::ComfortInput {
                dt: self.dt,
                enabled: eligible && margins[0] <= 0.01,
                base_tf: geometry.safe[index].map_or(following, |gap| {
                    crate::braking_gap::MIN_FOLLOW_TIME + gap.comfort_time
                }),
                ego_speeds: &predicted_speed,
                lead_speeds: &lead_speeds,
                lead_accel: if eligible { lead.a_lead_k } else { 0. },
                physical_gaps: &distances,
                danger_margins: &danger,
                times: &TIMES,
                stop_distance: input.carrot.config.stop_distance,
            });
            for (i, margin) in margins.into_iter().enumerate() {
                let ego = predicted_speed[i];
                let comfort_margin = geometry.comfort(index, ego, lead_speeds[i]);
                let closing_margin = (comfort_margin - 0.20 * ego).max(0.);
                let comfort_margin =
                    comfort_margin - weight * budget.min(closing_margin + 0.15 * ego) * taper;
                let approach = if index == 0 && obstacles.binding[i] == 0 {
                    self.approach.margin(
                        ego,
                        geometry.distance(index, ego) + comfort_margin,
                        geometry.stop,
                    )
                } else {
                    0.
                };
                self.gap_margins[i][index] =
                    margin - relief[i] + comfort_margin + approach + cost_shifts[i][index];
                reliefs[i][index] = relief[i];
            }
        }
        self.displayed_gap(
            input,
            physical,
            obstacles,
            geometry,
            trajectories.map(|lead| lead[0][1]),
        );
        self.gap_reference(&predicted_speed, obstacles);
        reliefs
    }

    pub(super) fn displayed_gap(
        &mut self,
        input: &Input<'_>,
        physical: &[[f64; 2]; 13],
        obstacles: &Obstacles,
        geometry: &Geometry,
        lead_speeds: [f64; 2],
    ) {
        let margins: [f64; 2] = std::array::from_fn(|index| {
            obstacles.margin(0, index, self.gap_margins[0][index])
                - geometry.comfort(index, geometry.predicted_speed[0], lead_speeds[index])
        });
        let preferred: [f64; 2] =
            std::array::from_fn(|index| obstacles.rows[0][index] - margins[index]);
        let statuses = [input.radar.lead_one.status, input.radar.lead_two.status];
        let valid: [bool; 2] = std::array::from_fn(|i| {
            statuses[i]
                && preferred[i].is_finite()
                && self.base_desired_distances[i].is_finite()
                && physical[0][i].is_finite()
        });
        self.desired_distance = if valid.iter().any(|v| *v) {
            let selected = trajectory::argmin(&std::array::from_fn::<_, 2, _>(|i| {
                if valid[i] {
                    preferred[i]
                } else {
                    f64::INFINITY
                }
            }));
            let relief = physical[0][selected] - obstacles.rows[0][selected];
            maximum(
                0.,
                self.base_desired_distances[selected] + margins[selected] + relief,
            )
        } else {
            0.
        };
    }

    pub(super) fn gap_reference(&mut self, predicted_speed: &[f64; 13], obstacles: &Obstacles) {
        for (i, speed) in predicted_speed.iter().enumerate() {
            let mut preferred = obstacles.targets[i];
            for (column, value) in preferred[..2].iter_mut().enumerate() {
                *value -= obstacles.margin(i, column, self.gap_margins[i][column]);
            }
            let shift = trajectory::numpy_min(&obstacles.targets[i][..obstacles.columns])
                - trajectory::numpy_min(&preferred[..obstacles.columns]);
            self.reference[i][0] = shift / (trajectory::numpy_max_zero(*speed) + 10.);
        }
    }
}
