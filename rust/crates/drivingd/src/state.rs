use openpilot_modeld::action::{dynamic_lat_smooth_seconds, Action};

pub struct Settings {
    pub custom_lateral_delay: f64,
    pub lateral_smooth: f64,
    pub longitudinal_delay: f64,
    pub v_ego_stopping: f64,
    pub camera_yaw_trim: i32,
}

pub struct State {
    iteration: u64,
    pub settings: Settings,
    pub lateral_delay: f64,
    pub previous_action: Action,
}

impl State {
    /// Start from the same tuned settings `refresh` applies every 100 frames,
    /// so the first frames use the drive's long_action_t instead of a separate
    /// CarParams formula (0.875 s on HDA1 vs 0.275 s at LongActuatorDelay 20).
    pub fn new(settings: Settings) -> Self {
        Self {
            iteration: 0,
            settings,
            lateral_delay: 0.0,
            previous_action: Action::default(),
        }
    }

    pub fn begin_iteration(&mut self) -> bool {
        self.iteration = self.iteration.wrapping_add(1);
        self.iteration.is_multiple_of(100)
    }

    pub fn refresh(&mut self, settings: Settings) {
        self.settings = settings;
    }

    pub fn action_times(&self) -> (f64, f64) {
        (
            self.lateral_delay + 0.05 + 0.025,
            self.settings.longitudinal_delay + 0.05 + 0.025,
        )
    }

    pub fn complete_action(&mut self, action: Action, live_lateral_delay: f64) {
        self.lateral_delay = if self.settings.custom_lateral_delay > 0.0 {
            self.settings.custom_lateral_delay
        } else {
            live_lateral_delay
        } + dynamic_lat_smooth_seconds(self.settings.lateral_smooth);
        // The source feeds back a cereal Action builder, whose numeric fields are Float32.
        self.previous_action = Action {
            desired_curvature: f64::from(action.desired_curvature as f32),
            desired_acceleration: f64::from(action.desired_acceleration as f32),
            should_stop: action.should_stop,
            desired_velocity: f64::from(action.desired_velocity as f32),
        };
    }
}

#[cfg(test)]
mod tests {
    use super::{Settings, State};

    fn settings(longitudinal_delay: f64) -> Settings {
        Settings {
            custom_lateral_delay: 0.0,
            lateral_smooth: 0.0,
            longitudinal_delay,
            v_ego_stopping: 0.5,
            camera_yaw_trim: 0,
        }
    }

    #[test]
    fn long_action_t_is_the_same_before_and_after_the_first_refresh() {
        // LongActuatorDelay default 20 (params_keys.h) → 0.2 s.
        let mut state = State::new(settings(0.2));
        let first = state.action_times().1;
        assert!((first - 0.275).abs() < 1e-12, "{first}");
        while !state.begin_iteration() {}
        state.refresh(settings(0.2));
        assert_eq!(state.action_times().1, first);
    }
}
