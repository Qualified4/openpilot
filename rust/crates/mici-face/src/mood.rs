//! Streaming O(1)-memory drive mood classifier for the arrival greeting.
//!
//! Accumulates moving duration and three EMA-filtered event counts (hard braking, brisk
//! acceleration, brisk cornering) using only scalar state. Short drives (< 2 min moving) or
//! mid-drive UI restarts with insufficient history fall back to `DriveMood::Normal`.
use super::signals::Signals;

/// EMA time constant (seconds) for longitudinal and lateral acceleration filtering.
const EMA_TAU_SECS: f64 = 0.40;
/// Minimum continuous hold time (seconds) for hard braking / brisk acceleration.
const HOLD_LON_SECS: f64 = 0.40;
/// Minimum continuous hold time (seconds) for brisk cornering.
const HOLD_LAT_SECS: f64 = 0.50;
/// Cooldown (seconds) after an event is counted.
const EVENT_COOLDOWN_SECS: f64 = 3.0;
/// Minimum accumulated moving time (seconds) required to leave `DriveMood::Normal`.
pub const MIN_MOVING_SECS: f64 = 120.0;
/// Normalization floor (minutes) so short drives do not inflate per-10-minute rates.
const NORM_FLOOR_MINS: f64 = 10.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DriveMood {
    Calm,
    #[default]
    Normal,
    Live,
    Rough,
}

impl DriveMood {
    pub const ALL: [Self; 4] = [Self::Calm, Self::Normal, Self::Live, Self::Rough];

    pub const fn caption(self) -> &'static str {
        match self {
            Self::Calm => "편안하게 도착했어요",
            Self::Normal => "도착했어요",
            Self::Live => "신나게 달려왔어요",
            Self::Rough => "휴, 무사히 도착했어요",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct EventCounter {
    hold_s: f64,
    cd_s: f64,
    count: u32,
}

impl EventCounter {
    fn reset_hold(&mut self) {
        self.hold_s = 0.0;
    }

    fn step(&mut self, dt: f64, cond: bool, min_hold_s: f64) {
        if self.cd_s > 1e-6 {
            self.cd_s = (self.cd_s - dt).max(0.0);
            self.hold_s = 0.0;
            return;
        }
        if cond {
            self.hold_s += dt;
            if self.hold_s >= min_hold_s - 1e-6 {
                self.count = self.count.saturating_add(1);
                self.cd_s = EVENT_COOLDOWN_SECS;
                self.hold_s = 0.0;
            }
        } else {
            self.hold_s = 0.0;
        }
    }
}

/// O(1) streaming drive statistics for arrival mood classification.
#[derive(Clone, Copy, Debug, Default)]
pub struct DriveMoodTracker {
    ae_f: f64,
    alat_f: f64,
    moving_s: f64,
    brk: EventCounter,
    acc: EventCounter,
    lat: EventCounter,
}

impl DriveMoodTracker {
    pub const fn new() -> Self {
        Self {
            ae_f: 0.0,
            alat_f: 0.0,
            moving_s: 0.0,
            brk: EventCounter {
                hold_s: 0.0,
                cd_s: 0.0,
                count: 0,
            },
            acc: EventCounter {
                hold_s: 0.0,
                cd_s: 0.0,
                count: 0,
            },
            lat: EventCounter {
                hold_s: 0.0,
                cd_s: 0.0,
                count: 0,
            },
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Updates streaming drive statistics from one frame of `Signals`.
    pub fn step(&mut self, dt: f64, s: &Signals, continuous: bool) {
        if !s.started {
            self.reset();
            return;
        }
        if !continuous || !s.car_fresh || dt <= 0.0 || dt > 1.0 {
            self.ae_f = 0.0;
            self.alat_f = 0.0;
            self.brk.reset_hold();
            self.acc.reset_hold();
            self.lat.reset_hold();
            return;
        }
        let v = if s.v_ego.is_finite() {
            f64::from(s.v_ego.max(0.0))
        } else {
            0.0
        };
        let ae = if s.a_ego.is_finite() {
            f64::from(s.a_ego)
        } else {
            0.0
        };
        let yr = s
            .pose_yaw_rate
            .or(s.yaw_rate)
            .filter(|y| y.is_finite())
            .map_or(0.0, f64::from);
        let alat = (v * yr).abs();

        let alpha = dt / (EMA_TAU_SECS + dt);
        self.ae_f += alpha * (ae - self.ae_f);
        self.alat_f += alpha * (alat - self.alat_f);

        if v >= 0.5 && !s.standstill {
            self.moving_s += dt;
        }

        // Count hard braking regardless of whether longitudinal control is active.
        self.brk
            .step(dt, v >= 3.0 && self.ae_f <= -3.0, HOLD_LON_SECS);
        self.acc
            .step(dt, v >= 1.0 && self.ae_f >= 2.0, HOLD_LON_SECS);
        self.lat
            .step(dt, v >= 5.0 && self.alat_f >= 3.0, HOLD_LAT_SECS);
    }

    /// Classifies the current drive into one of the four arrival moods.
    pub fn classify(&self) -> DriveMood {
        if self.moving_s < MIN_MOVING_SECS {
            return DriveMood::Normal;
        }
        let t_10m = (self.moving_s / 60.0).max(NORM_FLOOR_MINS) / 10.0;
        let brk_rate = f64::from(self.brk.count) / t_10m;
        let active_cnt = self.acc.count.saturating_add(self.lat.count);
        let active_rate = f64::from(active_cnt) / t_10m;

        if self.brk.count >= 2 && brk_rate >= 1.5 {
            DriveMood::Rough
        } else if active_cnt >= 3 && active_rate >= 4.0 {
            DriveMood::Live
        } else if self.brk.count == 0 && active_rate <= 1.5 {
            DriveMood::Calm
        } else {
            DriveMood::Normal
        }
    }

    /// Diagnostic snapshot `(n_brk, n_acc, n_lat, moving_s)` for unit/replay tests.
    pub fn snapshot(&self) -> (u32, u32, u32, f64) {
        (self.brk.count, self.acc.count, self.lat.count, self.moving_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signals::Gear;

    fn drive_sig(v: f32, a: f32, yr: f32) -> Signals {
        Signals {
            started: true,
            car_seen: true,
            car_fresh: true,
            gear: Gear::Drive,
            standstill: v < 0.1,
            v_ego: v,
            a_ego: a,
            pose_yaw_rate: Some(yr),
            ..Signals::NEUTRAL
        }
    }

    #[test]
    fn short_drive_under_two_minutes_is_normal() {
        let mut tr = DriveMoodTracker::new();
        let s = drive_sig(15.0, 0.0, 0.0);
        // 110s of calm driving -> still Normal (< 120s)
        for _ in 0..2200 {
            tr.step(0.05, &s, true);
        }
        assert_eq!(tr.classify(), DriveMood::Normal);
        // 15s more -> 125s >= 120s -> Calm
        for _ in 0..300 {
            tr.step(0.05, &s, true);
        }
        assert_eq!(tr.classify(), DriveMood::Calm);
    }

    #[test]
    fn rough_live_calm_normal_thresholds() {
        // Rough: 2 hard brakes in 10 min (B = 2.0 >= 1.5, n_brk = 2 >= 2)
        let mut tr = DriveMoodTracker::new();
        let cruise = drive_sig(20.0, 0.0, 0.0);
        let brake = drive_sig(20.0, -4.5, 0.0);
        for _ in 0..2400 {
            tr.step(0.05, &cruise, true);
        }
        for _ in 0..2 {
            for _ in 0..30 {
                tr.step(0.05, &brake, true);
            }
            for _ in 0..100 {
                tr.step(0.05, &cruise, true);
            }
        }
        assert!(tr.snapshot().0 >= 2);
        assert_eq!(tr.classify(), DriveMood::Rough);

        // Live: 4 brisk accelerations in 10 min (E = 4.0 >= 4.0, cnt >= 3)
        let mut tr = DriveMoodTracker::new();
        let accel = drive_sig(15.0, 3.0, 0.0);
        for _ in 0..2400 {
            tr.step(0.05, &cruise, true);
        }
        for _ in 0..4 {
            for _ in 0..30 {
                tr.step(0.05, &accel, true);
            }
            for _ in 0..100 {
                tr.step(0.05, &cruise, true);
            }
        }
        assert!(tr.snapshot().1 >= 4);
        assert_eq!(tr.classify(), DriveMood::Live);
    }
}
