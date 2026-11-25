//! Final model lane-crossing turn-signal hold.
use super::controller_model::Model;
use openpilot_cereal::log_capnp::LaneChangeState;

#[derive(Default, serde::Serialize, serde::Deserialize)]
pub struct BlinkHold {
    pub crossed: bool,
    pub released: bool,
    pub y_min: Option<f64>,
}
impl BlinkHold {
    fn crossing(&mut self, desire: u16, [left, right]: [f64; 2]) -> bool {
        let target = (if desire == 3 { left } else { right }).abs();
        let minimum = self.y_min.map_or(
            target,
            |previous| {
                if target < previous {
                    target
                } else {
                    previous
                }
            },
        );
        self.y_min = Some(minimum);
        self.crossed |= minimum < 1. && target - minimum > 1.5;
        self.crossed
    }

    pub fn update(&mut self, desire: u16, lines: Option<[f64; 2]>, requested: u8) -> u8 {
        let hold = if ![3, 4].contains(&desire) {
            *self = Self::default();
            0
        } else if self.released {
            0
        } else {
            if let Some(lines) = lines {
                let other = lines[usize::from(desire == 3)].abs();
                if self.crossing(desire, lines) && other >= (0.6 - 0.5) * width(lines) {
                    self.released = true;
                }
            }
            if self.released {
                0
            } else if desire == 3 {
                3
            } else {
                4
            }
        };
        match requested {
            1 => 3,
            2 => 4,
            _ => hold,
        }
    }
}

fn width([left, right]: [f64; 2]) -> f64 {
    left.abs() + right.abs()
}

#[derive(Clone, Copy, Default)]
enum Phase {
    #[default]
    Blocked,
    Idle,
    Waiting(u8),
    Changing {
        side: u8,
        since: u64,
    },
    Released,
}

/// Carry a driver request already admitted by the model's lever-wait path
/// into the confirmed change. The camera frame remains the output boundary.
#[derive(Default)]
pub(super) struct Hda1Hold {
    phase: Phase,
    crossing: BlinkHold,
    last_frame: Option<u32>,
    last_update: Option<u64>,
    deep: u8,
}

impl Hda1Hold {
    pub(super) fn update(
        &mut self,
        legacy: &mut BlinkHold,
        model: &Model,
        available: bool,
        lamps: u8,
        now: u64,
    ) -> u8 {
        use LaneChangeState::{LaneChangeStarting, Off, PreLaneChange};
        let (Some(frame), Some(state)) = (model.frame_id, model.lane_change_state) else {
            *self = Self::default();
            *legacy = BlinkHold::default();
            return 0;
        };
        let side = model.lane_change_side;
        if !available || lamps == 3 || (side != 0 && lamps != 0 && lamps != side) {
            *self = Self::default();
            *legacy = BlinkHold::default();
            return 0;
        }
        if state == Off {
            *self = Self {
                phase: Phase::Idle,
                last_update: Some(now),
                ..Self::default()
            };
            *legacy = BlinkHold::default();
            return 0;
        }
        if self.last_update.replace(now).is_some_and(|last| {
            now.checked_sub(last)
                .is_none_or(|elapsed| elapsed >= 200_000_000)
        }) {
            *self = Self::default();
            *legacy = BlinkHold::default();
            return 0;
        }
        match (self.phase, state) {
            (Phase::Blocked, _) => return 0,
            (_, PreLaneChange) => {
                *legacy = BlinkHold::default();
                let requested = model.blinker_hold;
                let continuing = matches!(self.phase, Phase::Waiting(side) if side == requested);
                if matches!(requested, 1 | 2)
                    && (side == 0 || requested == side)
                    && (lamps == requested || continuing && lamps == 0)
                {
                    self.phase = Phase::Waiting(requested);
                    return requested + 2;
                }
                self.phase = if matches!(self.phase, Phase::Changing { .. } | Phase::Released) {
                    Phase::Released
                } else {
                    Phase::Idle
                };
                return 0;
            }
            (Phase::Waiting(waiting), LaneChangeStarting)
                if waiting == side && model.desire == u16::from(side) + 2 =>
            {
                *self = Self {
                    phase: Phase::Changing { side, since: now },
                    last_update: Some(now),
                    ..Self::default()
                };
            }
            (Phase::Changing { side: active, .. }, LaneChangeStarting) if active == side => {}
            (Phase::Waiting(_) | Phase::Changing { .. }, _) => {
                self.phase = Phase::Released;
                return 0;
            }
            (Phase::Released, _) => return 0,
            (Phase::Idle, _) => {
                return legacy.update(model.desire, model.lane_pair, model.blinker_hold);
            }
        }
        let Phase::Changing { since, .. } = self.phase else {
            return 0;
        };
        let desire = u16::from(side) + 2;
        if model.desire != desire || !(since..since.saturating_add(10_000_000_000)).contains(&now) {
            self.phase = Phase::Released;
            return 0;
        }
        if self.last_frame != Some(frame) {
            if !self
                .last_frame
                .is_some_and(|last| last.wrapping_add(1) == frame)
            {
                self.deep = 0;
            }
            self.last_frame = Some(frame);
            let deep = model.lane_pair.is_some_and(|lines| {
                let width = width(lines);
                let other = lines[usize::from(side == 1)].abs();
                width.is_finite()
                    && self.crossing.crossing(desire, lines)
                    && (2.5..=4.5).contains(&width)
                    && other >= (0.7 - 0.5) * width
            });
            self.deep = if deep { self.deep + 1 } else { 0 };
            if self.deep == 3 {
                self.phase = Phase::Released;
                return 0;
            }
        }
        side + 2
    }
}
