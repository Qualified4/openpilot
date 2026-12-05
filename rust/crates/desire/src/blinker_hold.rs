//! ccnc-hda1 (cda210086) `desire_lib/blinker_hold.py`: CanfdBlinkerHoldChange /
//! CanfdBlinkerHoldWait keep the lamp of the driver's own lane change request
//! lit; DesireHelper publishes the side in modelV2.meta.laneChangeBlinkerHold
//! and the Hyundai CAN-FD controller lights it through SPAS2.
//!
//! - wait: the driver asked, but the change waits in preLaneChange; at most
//!   WAIT_MAX_S.
//! - change: the change runs; held until the car centre is RELEASE_PROGRESS
//!   (70 %) into the new lane for ACROSS_FRAMES model frames after the
//!   crossing, laneChangeFinishing starts, or CHANGE_MAX_S.
//!
//! Every release but a latched lever owns the side with a short isolation, so
//! the lamp tail can neither start a second change nor re-arm the wait; a lamp
//! still lit MASK_MAX_S after the release is the driver's and is unmasked.
use crate::indicator::boundary::BoundaryIndicator;
use crate::types::State;

const DT_MDL: f64 = 0.05;
pub const CHANGE_MAX_S: f64 = 10.0;
pub const WAIT_MAX_S: f64 = 15.0;
pub const RELEASE_ISOLATE_S: f64 = 1.0;
pub const MASK_MAX_S: f64 = 5.0;
pub const RELEASE_PROGRESS: f64 = 0.7;
pub const ACROSS_FRAMES: u32 = 3;
pub const LANE_WIDTH_MIN_M: f64 = 2.5;
pub const LANE_WIDTH_MAX_M: f64 = 4.5;
const LEVER_LATCHED: u8 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Wait,
    Change,
}

/// This frame's model lane lines put the car centre RELEASE_PROGRESS through
/// a change toward `left`. `lines[i]` is `laneLines[i].y`.
pub fn into_new_lane(lines: &[Vec<f64>], left: bool) -> bool {
    if lines.len() < 3 || lines[1].is_empty() || lines[2].is_empty() {
        return false;
    }
    let (target, other) = if left { (1, 2) } else { (2, 1) };
    let (y_target, y_other) = (lines[target][0].abs(), lines[other][0].abs());
    let width = y_target + y_other;
    (LANE_WIDTH_MIN_M..=LANE_WIDTH_MAX_M).contains(&width) && y_other >= (RELEASE_PROGRESS - 0.5) * width
}

/// The per-frame inputs of `BlinkerHold.update`.
pub struct Inputs<'a> {
    pub now: f64,
    pub hold_change: bool,
    pub hold_wait: bool,
    pub state: State,
    pub driver_enabled: bool,
    pub driver_st: u8,
    pub blinker_state: u8,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub lever: u8,
    pub drive: bool,
    pub lane_lines: &'a [Vec<f64>],
    pub crossed: bool,
    pub bsd_wait: bool,
}

#[derive(Clone, Debug)]
pub struct BlinkerHold {
    pub side: u8,
    pub phase: Option<Phase>,
    pub timer: f64,
    pub done: bool,
    pub deep: u32,
    pub reason: &'static str,
    pub mask: u8,
    pub mask_time: f64,
}

impl Default for BlinkerHold {
    fn default() -> Self {
        Self { side: 0, phase: None, timer: 0., done: false, deep: 0, reason: "", mask: 0, mask_time: 0. }
    }
}

impl BlinkerHold {
    /// After DesireHelper's FSM (`state` is this frame's). Returns the side to hold.
    pub fn update(&mut self, indicator: &mut BoundaryIndicator, i: &Inputs<'_>) -> u8 {
        let lamps = u8::from(i.left_blinker) | (u8::from(i.right_blinker) << 1);
        self.expire_mask(i.now, lamps, indicator);
        if i.state == State::Off {
            self.done = false;
        }
        // A BSD interruption leaves the original driver request in PreLaneChange.
        // Dropping Change here must not install the normal completed-change mask.
        if i.bsd_wait && i.state == State::PreLaneChange && self.phase == Some(Phase::Change) {
            self.timer = 0.;
            self.deep = 0;
            if i.hold_wait {
                self.phase = Some(Phase::Wait);
            } else {
                self.side = 0;
                self.phase = None;
            }
        }
        if self.side != 0 {
            let reason = self.end_reason(i, lamps);
            if reason.is_empty() {
                self.timer += DT_MDL;
            } else {
                self.release(i.now, indicator, reason);
            }
        }
        if self.side == 0
            && !self.done
            && i.driver_enabled
            && matches!(i.blinker_state, 1 | 2)
            && i.driver_st == i.blinker_state
            && i.lever != LEVER_LATCHED
            && i.drive
            && lamps != 3
        {
            if i.hold_wait && i.state == State::PreLaneChange {
                (self.side, self.phase, self.timer) = (i.blinker_state, Some(Phase::Wait), 0.);
            } else if i.hold_change && i.state == State::Starting {
                (self.side, self.phase, self.timer, self.deep) = (i.blinker_state, Some(Phase::Change), 0., 0);
            }
        }
        self.side
    }

    fn end_reason(&mut self, i: &Inputs<'_>, lamps: u8) -> &'static str {
        if !i.drive {
            return "gear";
        }
        if lamps == 3 {
            return "hazard";
        }
        if i.lever == LEVER_LATCHED {
            return "latched";
        }
        if i.driver_st != 0 && i.driver_st != self.side {
            return "opposite";
        }
        if i.state == State::Off {
            return "cancel";
        }
        if self.phase == Some(Phase::Wait) {
            if i.state == State::Starting {
                if !i.hold_change {
                    return "started";
                }
                (self.phase, self.timer, self.deep) = (Some(Phase::Change), 0., 0);
                return "";
            }
            if !i.hold_wait {
                return "setting";
            }
            if i.blinker_state != self.side {
                return "redirect";
            }
            return if self.timer >= WAIT_MAX_S { "timeout" } else { "" };
        }
        if !i.hold_change {
            return "setting";
        }
        if i.state != State::Starting {
            return "finished";
        }
        if self.timer >= CHANGE_MAX_S {
            return "timeout";
        }
        self.deep = if i.crossed && into_new_lane(i.lane_lines, self.side == 1) { self.deep + 1 } else { 0 };
        if self.deep >= ACROSS_FRAMES {
            "across"
        } else {
            ""
        }
    }

    fn release(&mut self, now: f64, indicator: &mut BoundaryIndicator, reason: &'static str) {
        if reason != "latched" {
            self.mask = self.side & !indicator.blocked;
            self.mask_time = now;
            indicator.own_isolated(now, self.side, RELEASE_ISOLATE_S);
        }
        (self.side, self.phase, self.done, self.reason) = (0, None, true, reason);
    }

    fn expire_mask(&mut self, now: f64, lamps: u8, indicator: &mut BoundaryIndicator) {
        if self.mask == 0 {
            return;
        }
        if indicator.blocked & self.mask == 0 {
            self.mask = 0;
        } else if now - self.mask_time >= MASK_MAX_S && lamps & self.mask != 0 {
            indicator.blocked &= !self.mask;
            self.mask = 0;
        }
    }
}

#[cfg(test)]
mod golden {
    //! Replays `blinker_hold_golden.json.zst`: ccnc-hda1 blinker_hold.py run
    //! unchanged by `j-port-blinker/scripts/golden_blinker_hold.py`.
    use super::*;
    use serde_json::Value;

    #[test]
    fn blinker_hold_matches_ccnc_hda1() {
        let raw = zstd::decode_all(&include_bytes!("blinker_hold_golden.json.zst")[..]).unwrap();
        let rows: Vec<Value> = serde_json::from_slice(&raw).unwrap();
        let mut run = -1;
        let mut hold = BlinkerHold::default();
        fn admit(_: &crate::types::Car, _: &crate::types::Model, _: u8, _: f64) -> bool {
            false
        }
        let mut indicator = BoundaryIndicator::new(None, admit, 0.);
        for (n, row) in rows.iter().enumerate() {
            if row["run"].as_i64().unwrap() != run {
                run = row["run"].as_i64().unwrap();
                hold = BlinkerHold::default();
            }
            let i = &row["input"];
            // the harness indicator: `blocked` as the original left it (own() and the dark-1 s clear)
            indicator.blocked = i["blocked_in"].as_u64().unwrap() as u8;
            let lines: Vec<Vec<f64>> = i["lines"]
                .as_array()
                .unwrap()
                .iter()
                .map(|l| l.as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect())
                .collect();
            let state = match i["state"].as_u64().unwrap() {
                1 => State::PreLaneChange,
                2 => State::Starting,
                3 => State::Finishing,
                _ => State::Off,
            };
            let side = hold.update(
                &mut indicator,
                &Inputs {
                    now: i["now"].as_f64().unwrap(),
                    hold_change: i["hold_change"].as_bool().unwrap(),
                    hold_wait: i["hold_wait"].as_bool().unwrap(),
                    state,
                    driver_enabled: i["driver_enabled"].as_bool().unwrap(),
                    driver_st: i["driver_st"].as_u64().unwrap() as u8,
                    blinker_state: i["blinker_state"].as_u64().unwrap() as u8,
                    left_blinker: i["left"].as_bool().unwrap(),
                    right_blinker: i["right"].as_bool().unwrap(),
                    lever: i["lever"].as_u64().unwrap() as u8,
                    drive: i["drive"].as_bool().unwrap(),
                    lane_lines: &lines,
                    crossed: i["crossed"].as_bool().unwrap(),
                    bsd_wait: false,
                },
            );
            assert_eq!(u64::from(side), row["side"].as_u64().unwrap(), "row {n}");
            assert_eq!(hold.reason, row["reason"].as_str().unwrap(), "row {n}");
            assert_eq!(u64::from(indicator.blocked), row["blocked"].as_u64().unwrap(), "row {n}");
        }
        assert_eq!(rows.len(), 20420);
    }
}
