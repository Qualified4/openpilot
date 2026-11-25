use crate::{
    centering::{Centering, Sample},
    inputs::Inputs,
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::{
    corner_center::{ramp, PARAM},
    math::smooth,
};

#[derive(Default)]
pub(crate) struct ModelCentering {
    pub(crate) centering: Centering,
    pub(crate) corner_curvature: f64,
    corner_driver_frames: u32,
    corner_reset_model_time: u64,
}

impl ModelCentering {
    fn reset_corner(&mut self, model_time: u64) {
        self.corner_curvature = 0.;
        self.corner_driver_frames = 0;
        self.corner_reset_model_time = model_time;
    }

    pub(crate) fn model_target(
        &mut self,
        input: &Inputs,
        params: &mut impl Parameters,
        corner_supported: bool,
        previous: f64,
    ) -> Result<f64, Error> {
        let cs = &input.car;
        let model = &input.model;
        let turn_or_lane = model.desire.iter().skip(1).take(4).sum::<f64>() >= 0.2;
        let atc = input.carrot.turn_type.as_str();
        let atc_idle = matches!(atc, "" | "none" | "straight") || atc.ends_with(" prepare");
        let allowed = !model.lane_change && !turn_or_lane && atc_idle && !cs.steering_pressed;
        let correction = if corner_supported && params.integer(PARAM)? > 0 {
            // The explicitly enabled corner controller owns this branch even
            // during its fade or while its inputs do not permit a correction.
            self.centering = Centering::default();
            self.corner_driver_frames = if cs.steering_pressed {
                50
            } else {
                self.corner_driver_frames.saturating_sub(1)
            };
            let plan = &input.lateral;
            let target = if allowed
                && self.corner_driver_frames == 0
                && input.model_checks
                && model.desired_curvature.is_finite()
                && plan.model_time > self.corner_reset_model_time
                && plan.model_time <= input.model_time
            {
                plan.corner_curvature.unwrap_or(0.)
            } else {
                0.
            };
            self.corner_curvature = ramp(self.corner_curvature, target, cs.speed, 0.01);
            self.corner_curvature
        } else {
            self.reset_corner(input.model_time);
            self.centering.update(&Sample {
                strength: f64::from(params.integer("LanelessCentering")?) * 0.01,
                allowed,
                speed: cs.speed,
                model_curvature: model.desired_curvature,
                lane_x: &model.lane_x,
                left_y: &model.left_y,
                right_y: &model.right_y,
                left_prob: model.left_prob,
                right_prob: model.right_prob,
                path_x: &model.path_x,
                path_y: &model.path_y,
            })
        };
        Ok(smooth(model.desired_curvature + correction, previous, 0.1))
    }

    pub(crate) fn reset(&mut self, model_time: u64) {
        self.centering = Centering::default();
        self.reset_corner(model_time);
    }
}
