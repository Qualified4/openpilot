use serde::Serialize;

pub const ALWAYS_ON_SLEEP_MAX_WARNINGS: u32 = 3;
pub const ALWAYS_ON_SLEEP_MIN_FRAMES: u32 = 301; // int(15. / DT_DMON) + 1
pub const ALWAYS_ON_SLEEP_ALERT_COOLDOWN: u32 = 1800; // int(90. / DT_DMON)
pub const ALWAYS_ON_SLEEP_WINDOW_SIZE: usize = 101; // int(5. / DT_DMON) + 1
pub const ALWAYS_ON_SLEEP_SLEEP_THRESH: f64 = 0.85;
pub const ALWAYS_ON_SLEEP_PHONE_THRESH: f64 = 0.1;
pub const ALWAYS_ON_SLEEP_POSE_RANGE: f64 = 15.0 * std::f64::consts::PI / 180.0;

#[derive(Debug, Serialize)]
pub struct AlwaysOnSleepFilter {
    #[serde(skip)]
    pose_samples: [[f64; 3]; ALWAYS_ON_SLEEP_WINDOW_SIZE],
    pub frames: u32,
    pub warning: bool,
    pub warning_cooldown: u32,
    pub warning_count: u32,
}

impl Default for AlwaysOnSleepFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl AlwaysOnSleepFilter {
    pub fn new() -> Self {
        Self {
            pose_samples: [[0.; 3]; ALWAYS_ON_SLEEP_WINDOW_SIZE],
            frames: 0,
            warning: false,
            warning_cooldown: 0,
            warning_count: 0,
        }
    }

    pub fn reset(&mut self) {
        self.frames = 0;
        self.warning = false;
    }

    pub fn update(&mut self, face_orientation: &[f64], sleep_prob: f64, phone_prob: f64) {
        if face_orientation.len() < 2 || !sleep_prob.is_finite() || !phone_prob.is_finite() {
            self.frames = 0;
            return;
        }
        let sample = [
            face_orientation[0],
            face_orientation[1],
            face_orientation.get(2).copied().unwrap_or(0.),
        ];
        if !sample.iter().all(|v| v.is_finite()) {
            self.frames = 0;
            return;
        }
        self.pose_samples[(self.frames as usize) % ALWAYS_ON_SLEEP_WINDOW_SIZE] = sample;
        self.frames = self.frames.saturating_add(1);
        let n = (self.frames as usize).min(ALWAYS_ON_SLEEP_WINDOW_SIZE);
        let mut mins = self.pose_samples[0];
        let mut maxs = self.pose_samples[0];
        for entry in &self.pose_samples[1..n] {
            for axis in 0..3 {
                if entry[axis] < mins[axis] {
                    mins[axis] = entry[axis];
                }
                if entry[axis] > maxs[axis] {
                    maxs[axis] = entry[axis];
                }
            }
        }
        let max_ptp = (0..3)
            .map(|axis| maxs[axis] - mins[axis])
            .fold(0.0_f64, f64::max);
        if sleep_prob <= ALWAYS_ON_SLEEP_SLEEP_THRESH
            || phone_prob > ALWAYS_ON_SLEEP_PHONE_THRESH
            || max_ptp > ALWAYS_ON_SLEEP_POSE_RANGE
        {
            self.frames = 0;
        }
    }

    pub fn update_warning(&mut self, enabled: bool) {
        self.warning_cooldown = self.warning_cooldown.saturating_sub(1);
        self.warning = enabled
            && self.warning_count < ALWAYS_ON_SLEEP_MAX_WARNINGS
            && self.warning_cooldown == 0
            && self.frames >= ALWAYS_ON_SLEEP_MIN_FRAMES;
        if self.warning {
            self.warning_count += 1;
            self.warning_cooldown = ALWAYS_ON_SLEEP_ALERT_COOLDOWN;
        }
    }
}
