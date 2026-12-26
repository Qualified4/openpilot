//! Lead handover at a stop and motorway suspension of the model's traffic light stop.
use super::{CarrotPlanner, Input, XState};
pub(super) fn lead_in_stop_range(present: bool, distance: f64, stop: f64) -> bool {
    present && distance.is_finite() && distance > 0. && stop.is_finite() && distance - stop < 2.
}
impl CarrotPlanner {
    pub(super) fn signal_policy(&mut self, input: &Input<'_>, suspended: bool) {
        if suspended != self.signal_detection_suspended {
            self.velocity_filter.clear();
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
        }
        self.signal_detection_suspended = suspended;
        if suspended
            && input.car.soft_hold_active == 0
            && self.user_stop_distance < 0.
            && matches!(
                self.x_state,
                XState::E2eStop | XState::E2eStopped | XState::E2ePrepare
            )
        {
            self.x_state = XState::E2eCruise;
            self.actual_stop_distance = 0.;
            self.stopping_count = 0;
        }
    }
}
