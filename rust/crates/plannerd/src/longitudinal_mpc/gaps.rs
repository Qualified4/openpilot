use super::{obstacles::Obstacles, safety_gap::Geometry, trajectory, Input, LongitudinalMpc};
use openpilot_control_policy::math::maximum;

impl LongitudinalMpc {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_unified_margins(
        &mut self,
        input: &Input<'_>,
        geometry: &Geometry,
        trajectories: &[[[f64; 2]; 13]; 2],
        physical: &[[f64; 2]; 13],
        obstacles: &Obstacles,
        comfort_margins: &[[f64; 2]; 13],
        cost_shifts: &[[f64; 2]; 13],
    ) {
        self.gap_margins.fill([0.; 2]);
        for i in 0..13 {
            for index in 0..2 {
                self.gap_margins[i][index] = comfort_margins[i][index] + cost_shifts[i][index];
            }
        }
        self.displayed_gap(
            input,
            physical,
            obstacles,
            geometry,
            trajectories.map(|lead| lead[0][1]),
        );
        self.gap_reference(&geometry.predicted_speed, obstacles);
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
