use super::LateralPlanner;
use openpilot_control_policy::math::maximum;

#[derive(Debug, serde::Serialize)]
pub struct Output {
    pub path_points: Vec<f64>,
    pub headings: [f64; 17],
    pub distances: [f64; 17],
    pub curvatures: [f64; 17],
    pub curvature_rates: [f64; 17],
    pub solution_valid: bool,
    pub use_lane_lines: bool,
    pub lane_width: f64,
    pub position: [Vec<f64>; 3],
    pub debug_text: String,
}

impl LateralPlanner {
    pub fn output(&self) -> Output {
        let curvature_divisor = maximum(self.ego_speed, 6.);
        Output {
            path_points: self.y.to_vec(),
            headings: std::array::from_fn(|i| self.mpc.x[i][2]),
            distances: std::array::from_fn(|i| self.mpc.x[i][0]),
            curvatures: std::array::from_fn(|i| {
                self.mpc.x[i][3]
                    / if self.planned_speed[i].is_nan() {
                        f64::NAN
                    } else {
                        maximum(self.planned_speed[i], 6.)
                    }
            }),
            curvature_rates: std::array::from_fn(|i| {
                if i < 16 {
                    self.mpc.u[i][0] / curvature_divisor
                } else {
                    0.
                }
            }),
            solution_valid: self.invalid_count < super::MAX_INVALID,
            use_lane_lines: false,
            lane_width: self.lane.lane_width,
            position: [
                self.mpc.x.iter().map(|row| row[0]).collect(),
                self.mpc.x.iter().map(|row| row[1]).collect(),
                self.path.iter().map(|row| row[2]).collect(),
            ],
            debug_text: format!(
                "laneless | {:.1}m | {:.1}m | {:.1}m | ",
                self.lane.side_widths[0], self.lane.lane_width, self.lane.side_widths[1]
            ),
        }
    }
}
