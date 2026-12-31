//! The wanted gap `3.5 + u * T(u)` behind a lead at `u` m/s, and the part HDP may take off it.
use super::estimate::Target;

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

/// What the driver allows the gap to be right now.
pub(super) struct Room<'a> {
    pub level: usize,
    pub hdp: bool,
    /// Something else already changes the gap, or the lead is too new.
    pub inhibit: bool,
    pub speed: f64,
    pub lead: Option<&'a Target>,
    pub dt: f64,
}

/// HDP lets a closing car use part of the next lower level instead of braking.
#[derive(Default)]
pub(super) struct Elastic {
    seconds: f64,
    filtered: f64,
    track: i32,
    level: usize,
    pub fraction: f64,
}

impl Elastic {
    /// Kept back for the actuator delay when a slow approach turns into a hard brake, s.
    const RESERVE: f64 = 0.15;

    /// Seconds taken off the following time of the first lead.
    pub fn update(&mut self, room: &Room<'_>) -> f64 {
        let Some(lead) = room.lead.filter(|_| room.level > 0 && room.speed >= 5.) else {
            *self = Self::default();
            return 0.;
        };
        let speed = room.speed;
        let cap = (time(room.level, speed) - time(room.level - 1, speed)).max(0.);
        let limit = (cap - Self::RESERVE).max(0.);
        let same = lead.track == self.track && room.level == self.level;
        (self.track, self.level) = (lead.track, room.level);
        let closing = (speed - lead.speed).max(0.);
        let short = ((gap(room.level, lead.speed) - lead.gap) / speed).clamp(0., cap);
        let floor = gap(room.level - 1, lead.speed);
        let need = (-lead.accel).max(0.) + closing * closing / (2. * (lead.gap - floor).max(1.));
        if !same || !room.hdp || room.inhibit {
            self.filtered = 0.;
            self.seconds -= (cap / 8.).min(0.5 / speed) * room.dt;
        } else {
            let pulled = self.filtered + room.dt / (0.5 + room.dt) * (short - self.filtered);
            self.filtered = pulled.min(short);
            if need < 0.6 && closing <= 0.2 {
                self.seconds -= (cap / 8.).min(0.5 / speed) * room.dt;
            } else if need < 0.6 {
                self.seconds +=
                    (self.filtered.min(limit) - self.seconds).clamp(0., cap / 1.5 * room.dt);
            }
        }
        self.seconds = self.seconds.clamp(0., limit);
        self.fraction = if room.hdp && cap > 0. {
            self.seconds / cap
        } else {
            0.
        };
        self.seconds
    }
}
