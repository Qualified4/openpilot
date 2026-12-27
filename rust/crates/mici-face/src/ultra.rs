//! The parking ultrasonics as one unbroken pose. Levels only move the goals of slow followers, so
//! 1 → 2 → 3 → 2 → clear is a single motion with nothing to start or end.
use crate::{
    math::{clamp, ease, exp, lerp, sin},
    rig::Rgb,
    signals::Signals,
};

pub const ZONES: usize = 10;
const D: f32 = std::f32::consts::FRAC_1_SQRT_2;
/// Where each zone of `carState.parkingZones` lies: front left/centre/right, rear left/centre/right,
/// side front left/right, side rear left/right. Screen up is the front of the car.
pub const ZONE_DIR: [(f32, f32); ZONES] = [
    (-D, -D),
    (0.0, -1.0),
    (D, -D),
    (-D, D),
    (0.0, 1.0),
    (D, D),
    (-0.94, -0.34),
    (0.94, -0.34),
    (-0.94, 0.34),
    (0.94, 0.34),
];
/// A zone at its closest blinks: 0.6 s of 3, then 0.4 s of 5. It stays this long after its last sign.
pub const ZONE_HOLD_SECS: f64 = 0.55;
/// How long each close side is watched while boxed in.
const LOOK_SECS: f32 = 0.75;

/// Held levels `0..=3`, one per zone.
pub type Levels = [u8; ZONES];

/// Every zone on its own hold. The last place is `parkingProximity`, for logs without zones.
#[derive(Clone, Copy, Debug)]
pub struct ZoneHold {
    /// When each zone was last at step 1, 2 and 3 or closer.
    seen: [[f64; 3]; ZONES + 1],
    active: bool,
}

const NEVER: [f64; 3] = [f64::NEG_INFINITY; 3];

impl Default for ZoneHold {
    fn default() -> Self {
        Self {
            seen: [NEVER; ZONES + 1],
            active: false,
        }
    }
}

impl ZoneHold {
    pub fn active(&self) -> bool {
        self.active
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Returns the held zones and the closest level. Zones are all 0 when only the maximum is known.
    pub fn step(&mut self, now: f64, s: &Signals) -> (Levels, u8) {
        if !s.started || !s.car_fresh {
            self.reset();
            return Default::default();
        }
        let raw = |i: usize| match s.parking_zones {
            0 if i == ZONES => s.parking_proximity,
            zones if i < ZONES => (zones >> (3 * i) & 7) as u8,
            _ => 0,
        };
        let mut held = [0; ZONES + 1];
        for (i, (seen, level)) in self.seen.iter_mut().zip(&mut held).enumerate() {
            let raw = match raw(i) {
                raw @ 1..=3 => raw,
                5 => 0,
                // off, stale or unknown: nothing to hold
                _ => {
                    *seen = NEVER;
                    continue;
                }
            };
            for (step, seen) in (1..=3).zip(seen) {
                if raw >= step {
                    *seen = now;
                }
                if (0.0..ZONE_HOLD_SECS).contains(&(now - *seen)) {
                    *level = step;
                }
            }
        }
        let top = held.iter().copied().max().unwrap_or(0);
        self.active = top > 0;
        let mut zones = Levels::default();
        zones.copy_from_slice(&held[..ZONES]);
        (zones, top)
    }
}

/// Critically damped: never overshoots.
#[derive(Clone, Copy, Debug, Default)]
struct Follow {
    x: f32,
    v: f32,
}

impl Follow {
    fn step(&mut self, dt: f32, to: f32, rate: f32) {
        let (d, e) = (self.x - to, exp(-rate * dt));
        let c = self.v + rate * d;
        self.x = to + (d + c * dt) * e;
        self.v = (self.v - rate * c * dt) * e;
    }
}

/// What the followers are asked for this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Input {
    pub zones: Levels,
    /// The closest level; without any zone the side is unknown.
    pub level: u8,
    pub release: Release,
}

/// How the eyes let go once no zone is asked for.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Release {
    /// Clear: they settle back.
    #[default]
    Calm,
    /// The next scene needs the eyes in place.
    Quick,
    /// A warning: its own colour shows at once.
    Now,
}

impl Release {
    const fn rate(self) -> f32 {
        match self {
            Self::Calm => 5.0,
            Self::Quick => 13.0,
            Self::Now => 40.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Ultra {
    level: Follow,
    look: [Follow; 2],
    away: [Follow; 2],
    huddle: Follow,
    clock: f32,
    watched: usize,
}

/// One eye's offsets and sizes.
#[derive(Clone, Copy, Debug)]
pub struct Lean {
    pub dx: f32,
    pub dy: f32,
    pub sx: f32,
    pub sy: f32,
    /// Share of the height the top comes down by.
    pub lid: f32,
}

impl Ultra {
    pub fn step(&mut self, dt: f32, input: &Input) {
        let top = if input.release == Release::Calm {
            input.level.min(3)
        } else {
            0
        };
        // the closest level decides alone; farther zones neither pull the gaze nor cancel it
        let (mut x, mut y, mut n) = (0.0, 0.0, 0.0);
        for (zone, d) in input.zones.iter().zip(ZONE_DIR) {
            if *zone == top && top > 0 {
                (x, y, n) = (x + d.0, y + d.1, n + 1.0);
            }
        }
        let len = (x * x + y * y).sqrt();
        // nowhere to back off to: opposite sides cancel out, or the side is not known
        let boxed = top > 0 && len < 0.5_f32.max(0.5 * n);
        let far = f32::from(top);
        let (look, away) = if boxed && n > 0.0 {
            self.clock += dt;
            if self.clock >= LOOK_SECS || input.zones.get(self.watched) != Some(&top) {
                self.clock = 0.0;
                self.watched = self.next(&input.zones, top);
            }
            (ZONE_DIR.get(self.watched).copied().unwrap_or_default(), 0.0)
        } else if boxed || top == 0 {
            ((0.0, 0.0), 0.0)
        } else {
            self.clock = LOOK_SECS;
            ((x / len, y / len), (far - 0.5) / 2.5)
        };
        let calm = input.release.rate();
        let rate = |on: bool, fast: f32| if on { fast } else { calm };
        self.level.step(dt, far, rate(far > self.level.x, 9.0));
        self.look[0].step(dt, look.0, rate(top > 0, 11.0));
        self.look[1].step(dt, look.1, rate(top > 0, 11.0));
        self.away[0].step(dt, -look.0 * away, rate(away > 0.0, 6.5));
        self.away[1].step(dt, -look.1 * away, rate(away > 0.0, 6.5));
        self.huddle.step(dt, f32::from(u8::from(boxed)), rate(boxed, 8.0));
    }

    /// The next close side, mostly across from the one just watched.
    fn next(&self, zones: &Levels, top: u8) -> usize {
        const TOUR: [usize; ZONES] = [6, 7, 1, 4, 0, 5, 2, 3, 8, 9];
        let from = TOUR.iter().position(|i| *i == self.watched).unwrap_or(0);
        (1..=ZONES)
            .filter_map(|step| TOUR.get((from + step) % ZONES).copied())
            .find(|i| zones.get(*i) == Some(&top))
            .unwrap_or(self.watched)
    }

    /// `d`: -1 the left eye, 1 the right one.
    pub fn eye(&self, d: f32) -> Lean {
        let tense = clamp(self.level.x / 3.0, 0.0, 1.0);
        let (gx, gy) = (self.look[0].x, self.look[1].x);
        let h = self.huddle.x;
        // the head turns: the eye on that side comes forward, the other one goes back
        let turn = 0.065 * gx * d * (1.0 - 0.8 * h);
        // wide at the second step, a little narrower at the third
        let alert = 0.045 * sin(std::f32::consts::PI * clamp(tense * 0.75, 0.0, 1.0)) * (1.0 - h);
        // boxed in: 92 % at the first step, 90 % at the third
        let size = (1.0 + alert) * (1.0 - h * lerp(0.07, 0.10, tense));
        Lean {
            dx: 13.0 * gx + 30.0 * self.away[0].x - 7.0 * h * d,
            dy: 9.0 * gy + 24.0 * self.away[1].x + 3.0 * h - 2.0 * gx * d,
            sx: size * (1.0 + turn - 0.02 * gx.abs() * (1.0 - h)),
            sy: size * (1.0 + turn - 0.035 * gy * (1.0 - h)),
            lid: 0.13 * ease(tense * 1.5 - 0.5) * (1.0 - 0.6 * h) + 0.10 * gy.max(0.0) * (1.0 - h),
        }
    }

    /// How far the colour has left the everyday one.
    pub fn heat(&self) -> f32 {
        ease(self.level.x / 2.0)
    }

    pub fn tint(&self, eye: Rgb) -> Rgb {
        let blend = |a: Rgb, b: Rgb, k: f32| std::array::from_fn(|i| lerp(a[i], b[i], k));
        let stops: [Rgb; 4] = [
            eye,
            blend(eye, [255.0, 224.0, 130.0], 0.45),
            [255.0, 176.0, 87.0],
            [255.0, 131.0, 104.0],
        ];
        let l = clamp(self.level.x, 0.0, 2.999);
        let i = l as usize;
        blend(stops[i], stops[i + 1], l - i as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.05;

    fn signals(zones: Levels) -> Signals {
        Signals {
            started: true,
            car_fresh: true,
            parking_zones: pack(zones),
            ..Signals::NEUTRAL
        }
    }

    fn pack(zones: Levels) -> u32 {
        zones
            .iter()
            .enumerate()
            .fold(0, |all, (i, z)| all | u32::from(*z) << (3 * i))
    }

    fn settled(zones: Levels) -> Ultra {
        let mut ultra = Ultra::default();
        let level = zones.iter().copied().filter(|z| *z < 4).max().unwrap_or(0);
        for _ in 0..200 {
            ultra.step(DT as f32, &Input { zones, level, release: Release::Calm });
        }
        ultra
    }

    /// 0.6 s of 3 and 0.4 s of 5, two zones out of step, beside a steady 2.
    #[test]
    fn blinking_zones_hold_still_and_off_lets_go_at_once() {
        let mut hold = ZoneHold::default();
        for i in 0..400 {
            let now = f64::from(i) * DT;
            let blink = |offset: f64| if (now + offset) % 1.0 < 0.6 { 3 } else { 5 };
            let mut zones = [5; ZONES];
            (zones[3], zones[5], zones[8]) = (blink(0.0), blink(0.5), 2);
            let (held, level) = hold.step(now, &signals(zones));
            if i >= 20 {
                assert_eq!(held, [0, 0, 0, 3, 0, 3, 0, 0, 2, 0], "at {now:.2}");
                assert_eq!(level, 3);
            }
        }
        assert_eq!(hold.step(20.0, &signals([0; ZONES])), ([0; ZONES], 0));
        assert_eq!(hold.step(20.05, &signals([5; ZONES])), ([0; ZONES], 0));
    }

    #[test]
    fn a_zone_that_clears_is_let_go_after_the_hold() {
        let mut hold = ZoneHold::default();
        let mut close = [5; ZONES];
        close[1] = 3;
        hold.step(0.0, &signals(close));
        assert_eq!(hold.step(0.5, &signals([5; ZONES])).1, 3);
        assert_eq!(hold.step(0.56, &signals([5; ZONES])).1, 0);
    }

    #[test]
    fn a_log_with_only_the_maximum_still_reacts() {
        let mut hold = ZoneHold::default();
        let s = Signals { parking_proximity: 2, ..signals([0; ZONES]) };
        assert_eq!(hold.step(0.0, &s), ([0; ZONES], 2));
    }

    /// Every single zone: the eyes move away from it, by more the closer it is.
    #[test]
    fn eyes_back_off_from_each_zone() {
        for (i, dir) in ZONE_DIR.into_iter().enumerate() {
            let shift = |level: u8| {
                let mut zones = [0; ZONES];
                zones[i] = level;
                let ultra = settled(zones);
                let (l, r) = (ultra.eye(-1.0), ultra.eye(1.0));
                -((l.dx + r.dx) * dir.0 + (l.dy + r.dy) * dir.1) * 0.5
            };
            assert!(shift(2) > 2.0 && shift(3) > shift(2) + 5.0, "zone {i}");
        }
    }

    #[test]
    fn boxed_in_eyes_huddle_in_the_middle_and_look_both_ways() {
        let pairs: [&[usize]; 4] = [&[6, 7], &[1, 4], &[0, 5], &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
        for pair in pairs {
            for level in 1..=3 {
                let mut zones = [0; ZONES];
                pair.iter().for_each(|i| zones[*i] = level);
                let mut ultra = settled(zones);
                let (mut low, mut high) = (f32::MAX, f32::MIN);
                for _ in 0..200 {
                    ultra.step(DT as f32, &Input { zones, level, release: Release::Calm });
                    let (l, r) = (ultra.eye(-1.0), ultra.eye(1.0));
                    let size = (l.sx + r.sx + l.sy + r.sy) / 4.0;
                    assert!((0.895..=0.925).contains(&size), "{pair:?} {level}: {size}");
                    assert!((l.dx + r.dx).abs() < 27.0);
                    let along = ultra.look[0].x + ultra.look[1].x;
                    (low, high) = (low.min(along), high.max(along));
                }
                assert!(low < -0.5 && high > 0.5, "{pair:?} {level}");
            }
        }
    }

    /// 1 ↔ 2 ↔ 3 ↔ clear, over and over, on any side: no frame jumps.
    #[test]
    fn levels_going_back_and_forth_are_one_motion() {
        let mut ultra = Ultra::default();
        let mut last: [Lean; 2] = [ultra.eye(-1.0), ultra.eye(1.0)];
        for i in 0..6000_usize {
            let level = [0, 1, 2, 3, 2, 1, 3, 0][i / 24 % 8];
            let mut zones = [0; ZONES];
            zones[i / 192 % ZONES] = level;
            zones[(i / 192 * 7 + 3) % ZONES] = level;
            ultra.step(1.0 / 60.0, &Input { zones, level, release: Release::Calm });
            for (old, d) in last.iter_mut().zip([-1.0, 1.0]) {
                let new = ultra.eye(d);
                assert!((new.dx - old.dx).abs() < 5.0 && (new.dy - old.dy).abs() < 4.0, "{i}");
                assert!((new.sx - old.sx).abs() < 0.02 && (new.sy - old.sy).abs() < 0.02, "{i}");
                assert!((new.lid - old.lid).abs() < 0.02, "{i}");
                *old = new;
            }
        }
    }
}
