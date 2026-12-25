//! One-shot top-centre tollgate icon watch (`0x4A3 HDA_INFO_4A3.TollExist == 1`).
//!
//! Shows the tollgate icon once for `TOLL_SHOW_SECS` (~3 s) on a 0 → 1 rising edge.
//! If a higher-priority top icon (camera, speed bump, school zone, turn/curve, speed arrow)
//! or warning occupies the slot when the signal rises, the icon waits and appears once the
//! slot is clear, provided `navi_toll` is still `true`.
use super::signals::Signals;

/// Display duration of the one-shot tollgate icon (seconds).
pub const TOLL_SHOW_SECS: f64 = 3.0;

#[derive(Clone, Copy, Debug, Default)]
pub struct TollWatch {
    prev_toll: bool,
    pending: bool,
    shown_start: Option<f64>,
}

impl TollWatch {
    pub const fn new() -> Self {
        Self {
            prev_toll: false,
            pending: false,
            shown_start: None,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advances the watch and returns whether the tollgate icon should be shown this frame.
    pub fn step(&mut self, now: f64, s: &Signals, slot_free: bool) -> bool {
        if !s.started {
            self.reset();
            return false;
        }
        let toll = s.car_fresh && s.navi_toll;
        if toll && !self.prev_toll {
            self.pending = true;
            self.shown_start = None;
        }
        self.prev_toll = toll;
        if !toll {
            self.pending = false;
            self.shown_start = None;
            return false;
        }
        if let Some(start) = self.shown_start {
            if now >= start && now - start < TOLL_SHOW_SECS {
                return slot_free;
            }
            return false;
        }
        if self.pending && slot_free {
            self.pending = false;
            self.shown_start = Some(now);
            return true;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sig(toll: bool) -> Signals {
        Signals {
            started: true,
            car_seen: true,
            car_fresh: true,
            navi_toll: toll,
            ..Signals::NEUTRAL
        }
    }

    #[test]
    fn rises_once_for_three_seconds_and_defers_while_blocked() {
        let mut w = TollWatch::new();
        assert!(!w.step(10.0, &sig(false), true));
        // Rises while camera/bump/school occupies slot -> deferred, does not burn timer.
        for i in 1..=40 {
            assert!(!w.step(10.0 + i as f64 * 0.05, &sig(true), false));
        }
        // Slot becomes free at t=12.05 while toll is still 1 -> shows for 3.0s.
        let t0 = 12.05;
        assert!(w.step(t0, &sig(true), true));
        assert!(w.step(t0 + 2.95, &sig(true), true));
        assert!(!w.step(t0 + 3.0, &sig(true), true));
        // Stays off for the rest of the same episode (e.g. 2 min jam).
        assert!(!w.step(t0 + 120.0, &sig(true), true));
        // Drops to 0 and rises again at next tollgate -> shows once more.
        assert!(!w.step(t0 + 121.0, &sig(false), true));
        assert!(w.step(t0 + 122.0, &sig(true), true));
    }

    #[test]
    fn cancelled_if_toll_drops_before_slot_frees() {
        let mut w = TollWatch::new();
        assert!(!w.step(1.0, &sig(false), true));
        assert!(!w.step(1.05, &sig(true), false));
        assert!(!w.step(2.0, &sig(false), false));
        assert!(!w.step(2.05, &sig(false), true));
    }
}
