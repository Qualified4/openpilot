use crate::{
    centering::{strength_from_param, Bounds, Centering, Lane, Sample},
    inputs::Inputs,
    parameters::Parameters,
    Error,
};

#[derive(Default)]
pub(crate) struct ModelCentering {
    pub(crate) centering: Centering,
    pub(crate) active: bool,
}

impl ModelCentering {
    /// The laneless centring curvature this step, before controlsd's own
    /// smoothing and limits (ccnc-hda1 controlsd `laneless_centering.update`).
    pub(crate) fn correction(
        &mut self,
        input: &Inputs,
        params: &mut impl Parameters,
        active: bool,
    ) -> Result<(f64, f64), Error> {
        let active = active
            && input.model_checks
            && !input.model.jetlink_latched
            && input.model.desired_curvature.is_finite();
        self.active = active;
        let cs = &input.car;
        let model = &input.model;
        let lane = (model.lanes && input.model_fresh).then(|| Lane {
            left_x: &model.left_x,
            left_y: &model.left_y,
            right_x: &model.right_x,
            right_y: &model.right_y,
            path_x: &model.path_x,
            path_y: &model.path_y,
            left_prob: model.left_prob,
            right_prob: model.right_prob,
            left_std: model.left_std,
            right_std: model.right_std,
        });
        let bounds = (model.lanes && model.edges && input.model_fresh).then(|| Bounds {
            left_edge_x: &model.edge_left_x,
            left_edge_y: &model.edge_left_y,
            right_edge_x: &model.edge_right_x,
            right_edge_y: &model.edge_right_y,
            left_edge_std: model.edge_left_std,
            right_edge_std: model.edge_right_std,
            left_outer_x: &model.outer_left_x,
            left_outer_y: &model.outer_left_y,
            right_outer_x: &model.outer_right_x,
            right_outer_y: &model.outer_right_y,
            left_outer_prob: model.outer_left_prob,
            right_outer_prob: model.outer_right_prob,
        });
        let strength = if active {
            strength_from_param(params.integer("LanelessCentering")?)
        } else {
            0.
        };
        let curvature = self.centering.update(&Sample {
            strength,
            speed: cs.speed,
            model_curvature: model.desired_curvature,
            lane,
            bounds,
            frame_id: model.frame_id,
            desire: model.desire_raw,
            lane_change: model.lane_change,
            desire_state: &model.desire,
            left_blinker: cs.left_blinker,
            right_blinker: cs.right_blinker,
            steering_pressed: cs.steering_pressed,
            left_blindspot: cs.left_blindspot,
            right_blindspot: cs.right_blindspot,
            atc_type: &input.carrot.turn_type,
            leads_left: &input.radar.leads_left,
            leads_right: &input.radar.leads_right,
            radar_valid: input.radar.fresh,
        });
        Ok((curvature, strength))
    }
}
