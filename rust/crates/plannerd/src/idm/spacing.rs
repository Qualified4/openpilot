//! The wanted gap `3.5 + u * T(u)` behind a lead at `u` m/s, and the part HDP may take off it.
use super::{
    estimate::{Change, Target},
    Input,
};

/// Gap behind a standing lead, m.
pub const STANDSTILL: f64 = 3.5;
/// Width of the rounded corner of level 1 near 73 km/h, s.
const CORNER: f64 = 0.01;

/// Following time of a gap level (0 to 3), s.
pub fn time(level: usize, speed: f64) -> f64 {
    match level {
        0 => {
            let (flat, rising) = (0.80, 0.65 + speed / 136.);
            let apart = rising - flat;
            0.5 * (flat + rising + (apart * apart + CORNER * CORNER).sqrt())
        }
        1 => 0.80 + speed / 40.,
        2 => 0.90 + 0.0481 * speed,
        _ => 0.95 + 0.0625 * speed,
    }
}

pub fn gap(level: usize, speed: f64) -> f64 {
    let speed = speed.max(0.);
    STANDSTILL + speed * time(level, speed)
}

/// A first lead can borrow distance while coasting, or time under HDP, never both.
#[derive(Clone, Copy, Debug, Default)]
pub(super) enum Adjustment {
    #[default]
    None,
    Coast(f64),
    Hdp {
        seconds: f64,
        filtered: f64,
    },
}

impl Adjustment {
    pub fn behind(self, level: usize, speed: f64) -> f64 {
        let full = gap(level, speed);
        match self {
            Self::None => full,
            Self::Coast(metres) => full - metres,
            Self::Hdp { seconds, .. } => {
                (full - seconds * speed).max(gap(level.saturating_sub(1), speed).min(full))
            }
        }
    }
}

#[derive(Default)]
pub(super) struct Spacing {
    pub adjustment: Adjustment,
    track: i32,
    level: usize,
    pub fraction: f64,
}

impl Spacing {
    /// Kept back for actuator delay if a slow approach becomes a hard brake, s.
    const RESERVE: f64 = 0.15;
    /// Fastest recovery of missing room, m/s.
    const OPENING: f64 = 0.5;

    pub fn update(
        &mut self,
        input: &Input<'_>,
        change: Change,
        lead: Option<&Target>,
        speed: f64,
        dt: f64,
    ) {
        let Some(lead) = lead else {
            *self = Self::default();
            return;
        };
        let level = input.level;
        let wider = level > self.level;
        let same = self.track == lead.track && self.level == level;
        (self.track, self.level) = (lead.track, level);
        self.fraction = 0.;
        let missing = (gap(level, lead.speed) - lead.gap).max(0.);
        let closing = speed - lead.speed;
        // Coast after a cut-in, wider setting or pedal intervention. This
        // replaces any HDP credit, so the same deficit is never counted twice.
        let coast = if (wider || input.driver || change == Change::New) && closing < 0.5 {
            missing
        } else if let Adjustment::Coast(m) = self.adjustment {
            (m - Self::OPENING * dt).min(missing)
        } else {
            0.
        };
        if coast > 0. {
            self.adjustment = Adjustment::Coast(coast);
            return;
        }
        if !lead.radar || level == 0 || speed < 5. {
            self.adjustment = Adjustment::None;
            return;
        }

        let (mut seconds, filtered) = match self.adjustment {
            Adjustment::Hdp { seconds, filtered } => (seconds, filtered),
            _ => (0., 0.),
        };
        let cap = (time(level, speed) - time(level - 1, speed)).max(0.);
        let limit = (cap - Self::RESERVE).max(0.);
        let active = same && input.hdp && !input.lane_change && !input.driver;
        let short = (missing / speed).min(cap);
        let pulled = filtered + dt / (0.5 + dt) * (short - filtered);
        let filtered = if active { pulled.min(short) } else { 0. };
        let floor = gap(level - 1, lead.speed);
        let need =
            (-lead.accel).max(0.) + closing.max(0.).powi(2) / (2. * (lead.gap - floor).max(1.));
        if !active || (need < 0.6 && closing <= 0.2) {
            seconds -= (cap / 8.).min(Self::OPENING / speed) * dt;
        } else if need < 0.6 {
            seconds += (filtered.min(limit) - seconds).clamp(0., cap / 1.5 * dt);
        }
        seconds = seconds.clamp(0., limit);
        self.adjustment = Adjustment::Hdp { seconds, filtered };
        if input.hdp && cap > 0. {
            self.fraction = seconds / cap;
        }
    }
}
