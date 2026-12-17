//! ccnc-hda1 (cda210086) CAN-FD blinker output of `carcontroller.py`:
//! `kick_pulse` (CanfdBlinkerKick, CanfdBlinkerKickModel), `hold_side`
//! (CanfdBlinkerHoldChange / CanfdBlinkerHoldWait), `bvm_view_msg`
//! (CanfdBvmView), `aprk_blinkers` (CanfdBlinkerMenuTest and the APRK
//! handshake) and `lane_crossing.LaneCrossing`.
//!
//! On ccnc-hda1 this path runs on every CAN-FD car that neither has the HDA2
//! blinker path nor the CANFD_SPAS_BLINKERS lease; carrot-wip's KickOutput
//! (`kick.rs`, safety flag CANFD_BLINKER_KICK) is never configured there.
//! Constants, conditions and timing follow the original line by line; the
//! golden tests in `lane_kick_golden.rs` replay the original's outputs. One
//! difference: a crossing must hold for `crossing::CONFIRM_FRAMES` more model
//! frames before it kicks (`lane_kick_confirm.rs`).
use super::{bus::CanBus, canfd_maintenance, spas, wire::CanWriter, Error};
use crate::lane_marking::LaneMarking;
use openpilot_can::{Frame, Packet};
use openpilot_cereal::{car_capnp::car_state, log_capnp};
use openpilot_params::Params;

const APRK_EXT_SESSION: [u8; 8] = spas::EXTENDED;
const APRK_COM_DISABLE: [u8; 8] = [0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0];
const APRK_DEFAULT_SESSION: [u8; 8] = spas::DEFAULT;
/// `int(0.4 / DT_CTRL)`.
const APRK_REPLY_FRAMES: i64 = 40;
const APRK_QUIET_NANOS: i64 = 100_000_000;
/// `int(1.0 / DT_CTRL)`.
const BLINKER_PULSE_FRAMES: i64 = 100;
/// `int(2.0 / DT_CTRL)`: a yellow seen on that side in the last 2 s blocks a kick.
const YELLOW_HOLD_FRAMES: i64 = 200;
/// `int(3.0 / DT_CTRL)`: a hold asked for this soon after a kick is refused.
const HOLD_AFTER_KICK_FRAMES: i64 = 300;
/// `int(0.2 / DT_CTRL)`: SVM_STATUS_400 at the car's own 5 Hz.
const BVM_SEND_FRAMES: i64 = 20;
/// A stock SVM_STATUS_400 older than 0.5 s on the card monotonic clock is
/// stale for the reverse view.
const BVM_STALE_NS: u64 = 500_000_000;
/// Stock 0x400 sends at 5 Hz; yield for 1 s (5 stock frames) after stock BVM
/// was active (`byte[4] != 0`) so our view never fights the car's own window.
const BVM_STOCK_HOLD_NS: u64 = 1_000_000_000;
/// CarControllerParams.STEER_THRESHOLD on CAN-FD.
const STEER_THRESHOLD_CANFD: f64 = 250.;
const DT_CTRL: f64 = 0.01;
pub const SVM_STATUS_400: u32 = 0x400;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aprk {
    Idle,
    Ask,
    WaitQuiet,
    Active,
    Failed,
}

/// `lane_crossing.py`: the car starting to cross a lane line, from modelV2.
pub mod crossing {
    use std::collections::VecDeque;

    pub const NEAR_M: f64 = 0.9;
    pub const RATE_MPS: f64 = 0.4;
    pub const SEEN_S: f64 = 3.0;
    pub const RELABEL_M: f64 = 0.4;
    pub const RELABEL_HOLD_S: f64 = 2.0;
    pub const COOLDOWN_S: f64 = 5.0;
    pub const FROM_M: f64 = 1.2;
    pub const FROM_S: f64 = 2.0;
    pub const EDGE_ROOM_M: f64 = 2.0;
    pub const EDGE_ROOM_UNSEEN_M: f64 = 3.0;
    pub const OUTER_UNSEEN_S: f64 = 5.0;
    pub const TORQUE_S: f64 = 1.0;
    /// Model frames the line must stay inside NEAR_M after the crossing
    /// conditions first hold. A car closing on a line stays near it; a line
    /// back outside within these frames was the model's line jumping
    /// (000004ad--10: 1.35 -> 0.79 -> 1.72 m in 0.4 s while driving straight).
    pub const CONFIRM_FRAMES: u32 = 2;

    /// The modelV2 fields LaneCrossing reads.
    #[derive(Clone, Debug, Default, PartialEq)]
    pub struct Lines {
        pub frame_id: u32,
        /// `laneLines[i].y[0]` (None: empty y), `laneLines` length.
        pub line_y0: Vec<Option<f64>>,
        pub probs: Vec<f64>,
        /// `roadEdges[i].y[0]`, `roadEdges` length.
        pub edge_y0: Vec<Option<f64>>,
    }

    #[derive(Clone, Debug)]
    pub struct LaneCrossing {
        frame_id: Option<u32>,
        prev: [Option<(f64, f64)>; 3],
        hist: [Vec<(f64, f64)>; 3],
        rate: [f64; 3],
        seen: [f64; 3],
        outer_seen: [f64; 3],
        hold: f64,
        last: f64,
        torque: VecDeque<(f64, f64)>,
        /// Side (1 left, 2 right) waiting for this many more frames inside NEAR_M.
        pending: Option<(usize, u32)>,
        /// 0 kicks on the first frame, as the original does.
        pub(super) confirm: u32,
    }

    impl Default for LaneCrossing {
        fn default() -> Self {
            Self {
                frame_id: None,
                prev: [None; 3],
                hist: [Vec::new(), Vec::new(), Vec::new()],
                rate: [0.; 3],
                seen: [-99.; 3],
                outer_seen: [-99.; 3],
                hold: -99.,
                last: -99.,
                torque: VecDeque::new(),
                pending: None,
                confirm: CONFIRM_FRAMES,
            }
        }
    }

    impl LaneCrossing {
        /// 3 (left) or 4 (right) on the model frame a crossing starts while
        /// allowed, else 0. `torque`: carState.steeringTorque.
        pub fn update(
            &mut self,
            md: Option<&Lines>,
            t: f64,
            allowed: bool,
            torque: Option<f64>,
            torque_min: f64,
        ) -> u8 {
            if let Some(q) = torque {
                while self
                    .torque
                    .front()
                    .is_some_and(|(ft, _)| t - ft >= TORQUE_S)
                {
                    self.torque.pop_front();
                }
                self.torque.push_back((t, q));
            }
            let Some(md) = md else { return 0 };
            if Some(md.frame_id) == self.frame_id || md.line_y0.len() < 3 || md.line_y0[1].is_none()
            {
                return 0;
            }
            self.frame_id = Some(md.frame_id);
            // lines 1 and 2 must both have y here; the original raises otherwise
            let (Some(l), Some(r)) = (md.line_y0[1], md.line_y0[2]) else {
                return 0;
            };
            let y = [0., l.abs(), r.abs()];
            for i in 1..=2 {
                if let Some((py, pt)) = self.prev[i] {
                    if (py - y[i]).abs() > RELABEL_M {
                        self.rate[i] = 0.;
                        self.hold = t;
                    } else {
                        self.rate[i] = 0.5 * self.rate[i] + 0.5 * (py - y[i]) / (t - pt).max(1e-3);
                    }
                }
                self.prev[i] = Some((y[i], t));
                self.hist[i].retain(|(ht, _)| t - ht < FROM_S);
                self.hist[i].push((t, y[i]));
                if md.probs.get(i).is_some_and(|p| *p > 0.5) {
                    self.seen[i] = t;
                }
                if md.probs.len() > 3 && md.probs[3 * (i - 1)] > 0.3 {
                    self.outer_seen[i] = t;
                }
            }
            if !allowed
                || t - self.hold < RELABEL_HOLD_S
                || t - self.last < COOLDOWN_S
                || t - self.seen[1].min(self.seen[2]) >= SEEN_S
            {
                self.pending = None;
                return 0;
            }
            if let Some((i, left)) = self.pending.take() {
                if y[i] < NEAR_M {
                    if left > 1 {
                        self.pending = Some((i, left - 1));
                        return 0;
                    }
                    self.last = t;
                    return if i == 1 { 3 } else { 4 };
                }
            }
            for i in 1..=2 {
                let from = self.hist[i]
                    .iter()
                    .map(|(_, hy)| *hy)
                    .fold(f64::NEG_INFINITY, f64::max);
                if y[i] < NEAR_M
                    && self.rate[i] > RATE_MPS
                    && -self.rate[3 - i] > RATE_MPS
                    && from >= FROM_M
                    && !self.no_lane_beyond(md, i, y[i], t)
                    && self.pushed(i, torque.is_some(), torque_min)
                {
                    if self.confirm > 0 {
                        self.pending = Some((i, self.confirm));
                        return 0;
                    }
                    self.last = t;
                    return if i == 1 { 3 } else { 4 };
                }
            }
            0
        }

        fn pushed(&self, i: usize, gated: bool, torque_min: f64) -> bool {
            let sign = if i == 1 { 1. } else { -1. };
            !gated || self.torque.iter().any(|(_, q)| sign * q >= torque_min)
        }

        fn no_lane_beyond(&self, md: &Lines, i: usize, y: f64, t: f64) -> bool {
            if md.edge_y0.len() < 2 {
                return false;
            }
            let Some(edge) = md.edge_y0[i - 1] else {
                return false;
            };
            let room = edge.abs() - y;
            room < EDGE_ROOM_M
                || (room < EDGE_ROOM_UNSEEN_M && t - self.outer_seen[i] >= OUTER_UNSEEN_S)
        }
    }
}

/// What one 100 Hz cycle reads from carState.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Car {
    pub drive: bool,
    /// `gearShifter == reverse`.
    pub reverse: bool,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub steering_torque: f64,
    /// `naviTunnel or naviRoundabout`.
    pub tunnel: bool,
    pub cruise_cancel: bool,
    pub left_lane_line: i32,
    pub right_lane_line: i32,
    /// A fresh CCNC yellow colour head (`ccnc_lane_marking.heads(...)[1] == "yellow"`).
    pub ccnc_yellow: [bool; 2],
}

/// `_lane_change_meta`: (laneChangeState, laneChangeDirection,
/// laneChangeBlinkerHold, indicatorIsolationMask) of the latest modelV2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Meta {
    pub state: log_capnp::LaneChangeState,
    pub direction: log_capnp::LaneChangeDirection,
    pub hold: log_capnp::LaneChangeDirection,
    pub isolation_mask: u8,
}

/// One cycle's model input.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Model {
    pub lines: Option<crossing::Lines>,
    pub meta: Option<Meta>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    pub kick: bool,
    pub kick_mode: i32,
    pub kick_model: bool,
    pub test: i32,
    pub hold_change: bool,
    pub hold_wait: bool,
    pub bvm_view: i32,
    /// CanfdBvmReverse: 0 off, 1 left, 2 right view while in reverse.
    pub bvm_reverse: i32,
}

impl Settings {
    pub fn read(params: &Params) -> Result<Self, Error> {
        let int = |key| super::parameters::setting_int(params, key);
        let flag = |key| -> Result<bool, Error> { Ok(params.get_bool(key)?) };
        Ok(Self {
            kick: flag("CanfdBlinkerKick")?,
            kick_mode: int("CanfdBlinkerKickMode")?,
            kick_model: flag("CanfdBlinkerKickModel")?,
            test: int("CanfdBlinkerMenuTest")?,
            hold_change: flag("CanfdBlinkerHoldChange")?,
            hold_wait: flag("CanfdBlinkerHoldWait")?,
            bvm_view: int("CanfdBvmView")?,
            bvm_reverse: int("CanfdBvmReverse")?,
        })
    }
}

/// One frame this path wants on the bus, before the SPAS pair is packed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Send {
    Raw {
        address: u32,
        bus: u8,
        data: Vec<u8>,
    },
    /// `create_spas_messages(left, right)`: SPAS1 and SPAS2 on ECAN.
    Spas { left: bool, right: bool },
}

pub struct LaneKick {
    bus: CanBus,
    pub settings: Settings,
    pub aprk: Aprk,
    aprk_frame: i64,
    aprk_nanos: i64,
    aprk_acked: bool,
    aprk_buses: Vec<u8>,
    crossing: crossing::LaneCrossing,
    blinker_side: u8,
    pub blinker_pulse_end: i64,
    lane_change_prev: log_capnp::LaneChangeState,
    model_pulse: bool,
    yellow_until: [i64; 2],
    hold_refused: bool,
    // carstate `_update_aprk`
    pub can_nanos: i64,
    pub stock_nanos: i64,
    pub ack_nanos: i64,
    pub svm_status_400: Option<Vec<u8>>,
    /// Card monotonic time the latest stock SVM_STATUS_400 was received.
    svm_seen_ns: Option<u64>,
    /// Card monotonic time stock SVM_STATUS_400 last reported an active view (`byte[4] != 0`).
    bvm_stock_active_ns: Option<u64>,
}

fn side_bit(direction: log_capnp::LaneChangeDirection) -> u8 {
    match direction {
        log_capnp::LaneChangeDirection::Left => 1,
        log_capnp::LaneChangeDirection::Right => 2,
        _ => 0,
    }
}

impl LaneKick {
    pub fn new(bus: CanBus) -> Self {
        Self {
            bus,
            settings: Settings {
                kick_mode: 1,
                ..Settings::default()
            },
            aprk: Aprk::Idle,
            aprk_frame: 0,
            aprk_nanos: 0,
            aprk_acked: false,
            aprk_buses: Vec::new(),
            crossing: crossing::LaneCrossing::default(),
            blinker_side: 0,
            blinker_pulse_end: 0,
            lane_change_prev: log_capnp::LaneChangeState::Off,
            model_pulse: false,
            yellow_until: [0, 0],
            hold_refused: false,
            can_nanos: 0,
            stock_nanos: 0,
            ack_nanos: 0,
            svm_status_400: None,
            svm_seen_ns: None,
            bvm_stock_active_ns: None,
        }
    }

    /// carstate `_update_aprk`: last CAN update, last stock SPAS1/SPAS2 on
    /// ECAN, last positive `50 03` from APRK on ECAN or ACAN, latest stock
    /// SVM_STATUS_400 on ECAN, stamped with the card monotonic `now_ns` it was
    /// received at.
    pub fn observe(&mut self, packets: &[Packet], now_ns: u64) {
        for packet in packets {
            let t = i64::try_from(packet.mono_time).unwrap_or(i64::MAX);
            self.can_nanos = self.can_nanos.max(t);
            for frame in &packet.frames {
                if frame.bus == self.bus.ecan && spas::SPAS.iter().any(|(a, _)| *a == frame.address)
                {
                    self.stock_nanos = self.stock_nanos.max(t);
                } else if frame.address == spas::RESPONSE
                    && (frame.bus == self.bus.ecan || frame.bus == self.bus.acan)
                    && frame.data.len() >= 3
                    && frame.data[1] == 0x50
                    && frame.data[2] == 0x03
                {
                    self.ack_nanos = self.ack_nanos.max(t);
                } else if frame.bus == self.bus.ecan && frame.address == SVM_STATUS_400 {
                    if frame.data.len() == 8 && frame.data[4] != 0 {
                        self.bvm_stock_active_ns = Some(now_ns);
                    }
                    self.svm_status_400 = Some(frame.data.clone());
                    self.svm_seen_ns = Some(now_ns);
                }
            }
        }
    }

    /// The carcontroller branch condition: `blinker_control or blinker_test or
    /// aprk_state or blinker_hold_change or blinker_hold_wait`.
    pub fn running(&self) -> bool {
        let s = &self.settings;
        s.kick || s.test != 0 || self.aprk != Aprk::Idle || s.hold_change || s.hold_wait
    }

    pub fn kick_pulse(&mut self, car: &Car, model: &Model, frame: i64) -> bool {
        let lamp = car.left_blinker || car.right_blinker;
        let state = model.meta.map(|m| m.state);
        let changing = matches!(
            state,
            Some(
                log_capnp::LaneChangeState::LaneChangeStarting
                    | log_capnp::LaneChangeState::LaneChangeFinishing
            )
        );
        let mut side = self.crossing.update(
            model.lines.as_ref(),
            frame as f64 * DT_CTRL,
            self.settings.kick && car.drive && !lamp && !car.tunnel && !changing,
            Some(car.steering_torque),
            STEER_THRESHOLD_CANFD,
        );
        for (i, line) in [car.left_lane_line, car.right_lane_line]
            .into_iter()
            .enumerate()
        {
            if line.div_euclid(10) == 2 || car.ccnc_yellow[i] {
                self.yellow_until[i] = frame + YELLOW_HOLD_FRAMES;
            }
        }
        if side != 0 && frame < self.yellow_until[usize::from(side - 3)] {
            side = 0;
        }
        let mut model_kick = false;
        if let Some(meta) = model.meta {
            let bit = side_bit(meta.direction);
            model_kick = meta.state == log_capnp::LaneChangeState::LaneChangeStarting
                && self.lane_change_prev != meta.state
                && bit != 0
                && self.settings.kick
                && self.settings.kick_model
                && car.drive
                && !lamp
                && !car.tunnel
                && !car.cruise_cancel
                && meta.isolation_mask & bit != 0;
            self.lane_change_prev = meta.state;
            if model_kick {
                side = bit + 2;
            } else if meta.state == log_capnp::LaneChangeState::Off
                && self.model_pulse
                && frame < self.blinker_pulse_end
            {
                self.blinker_pulse_end = frame;
            }
        }
        if side != 0 {
            self.blinker_side = side;
            self.blinker_pulse_end = frame + BLINKER_PULSE_FRAMES;
            self.model_pulse = model_kick;
        }
        frame < self.blinker_pulse_end
    }

    pub fn hold_side(&mut self, car: &Car, model: &Model, frame: i64) -> u8 {
        if !(self.settings.hold_change || self.settings.hold_wait) {
            self.hold_refused = false;
            return 0;
        }
        let Some(meta) = model.meta else { return 0 };
        let side = match meta.hold {
            log_capnp::LaneChangeDirection::Left => 3,
            log_capnp::LaneChangeDirection::Right => 4,
            _ => 0,
        };
        if side == 0 {
            self.hold_refused = false;
            return 0;
        }
        if 0 < self.blinker_pulse_end && frame < self.blinker_pulse_end + HOLD_AFTER_KICK_FRAMES {
            self.hold_refused = true;
        }
        use log_capnp::LaneChangeState as S;
        let phase = (self.settings.hold_wait && meta.state == S::PreLaneChange)
            || (self.settings.hold_change
                && matches!(meta.state, S::LaneChangeStarting | S::LaneChangeFinishing));
        let hazard = car.left_blinker && car.right_blinker;
        if phase && car.drive && !hazard && !self.hold_refused {
            side
        } else {
            0
        }
    }

    fn stock_bvm_active(&self, now_ns: u64) -> bool {
        self.bvm_stock_active_ns
            .is_some_and(|seen| now_ns >= seen && now_ns - seen < BVM_STOCK_HOLD_NS)
    }

    /// `bvm_view_msg`: the latest stock SVM_STATUS_400 with only BVM_VIEW
    /// (byte 4) changed, every 0.2 s. Yields when stock `0x400` already shows
    /// its own blind-spot view (`stock[4] != 0`).
    pub fn bvm_view_msg(&self, setting: i32, frame: i64) -> Option<Send> {
        let view = match setting {
            1 => 3,
            2 => 6,
            _ => return None,
        };
        let stock = self.svm_status_400.as_ref()?;
        if stock.len() != 8 || frame % BVM_SEND_FRAMES != 0 {
            return None;
        }
        if stock[4] != 0
            || !matches!(stock[3], 0 | 0x70)
            || [0, 1, 2, 5, 6, 7].iter().any(|&i| stock[i] != 0)
        {
            return None;
        }
        let mut data = stock.clone();
        data[4] = view;
        Some(Send::Raw {
            address: SVM_STATUS_400,
            data,
            bus: self.bus.ecan,
        })
    }

    fn uds(&self, data: [u8; 8]) -> Vec<Send> {
        self.aprk_buses
            .iter()
            .map(|bus| Send::Raw {
                address: spas::APRK,
                data: data.to_vec(),
                bus: *bus,
            })
            .collect()
    }

    fn give_back(&mut self, want: bool, mut ret: Vec<Send>) -> Vec<Send> {
        ret.extend(self.uds(APRK_DEFAULT_SESSION));
        self.aprk = if want { Aprk::Failed } else { Aprk::Idle };
        self.aprk_buses.clear();
        ret
    }

    /// `aprk_blinkers`, every 10 ms.
    pub fn aprk_blinkers(&mut self, car: &Car, model: &Model, frame: i64) -> Vec<Send> {
        let mut ret = Vec::new();
        let pulse = self.kick_pulse(car, model, frame);
        let hold = self.hold_side(car, model, frame);
        let test = matches!(self.settings.test, 1 | 2);
        let want = test || (self.settings.kick && car.drive && pulse) || hold != 0;
        let (now, stock, ack) = (self.can_nanos, self.stock_nanos, self.ack_nanos);
        if !want {
            return self.give_back(want, ret);
        }
        match self.aprk {
            Aprk::Idle => {
                self.aprk_buses = vec![self.bus.ecan, self.bus.acan];
                ret.extend(self.uds(APRK_EXT_SESSION));
                self.aprk = Aprk::Ask;
                self.aprk_frame = frame;
                self.aprk_nanos = now;
            }
            Aprk::Ask => {
                if ack >= self.aprk_nanos && ack > 0 {
                    ret.extend(self.uds(APRK_COM_DISABLE));
                    self.aprk = Aprk::WaitQuiet;
                    self.aprk_frame = frame;
                } else if frame - self.aprk_frame >= APRK_REPLY_FRAMES {
                    if self.settings.kick_mode == 0 {
                        return self.give_back(want, ret);
                    }
                    self.aprk = Aprk::Active;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                    self.aprk_acked = false;
                    if pulse && !test {
                        self.blinker_pulse_end = frame + BLINKER_PULSE_FRAMES;
                    }
                }
            }
            Aprk::WaitQuiet => {
                if frame - self.aprk_frame >= APRK_QUIET_NANOS / 10_000_000
                    && now - stock >= APRK_QUIET_NANOS
                {
                    self.aprk = Aprk::Active;
                    self.aprk_frame = frame;
                    self.aprk_nanos = now;
                    self.aprk_acked = true;
                    if pulse && !test {
                        self.blinker_pulse_end = frame + BLINKER_PULSE_FRAMES;
                    }
                } else if frame - self.aprk_frame >= APRK_REPLY_FRAMES {
                    return self.give_back(want, ret);
                }
            }
            Aprk::Active => {
                if self.aprk_acked && stock > self.aprk_nanos {
                    return self.give_back(want, ret);
                }
                if frame % 100 == 0 {
                    ret.extend(self.uds(spas::PRESENT));
                }
                if !self.aprk_acked && self.settings.kick_mode == 2 && frame % 4 != 0 {
                    return ret;
                }
                let s = self.settings.test;
                let left = (pulse && self.blinker_side == 3) || s == 1 || hold == 3;
                let right = (pulse && self.blinker_side == 4) || s == 2 || hold == 4;
                ret.push(Send::Spas { left, right });
            }
            Aprk::Failed => {}
        }
        ret
    }

    /// The latest stock SVM_STATUS_400 was received 0..=0.5 s before `now_ns`;
    /// a clock that went backwards is not fresh.
    fn stock_fresh(&self, now_ns: u64) -> bool {
        self.svm_seen_ns
            .and_then(|seen| now_ns.checked_sub(seen))
            .is_some_and(|age| age <= BVM_STALE_NS)
    }

    /// The carcontroller CAN-FD blinker block after the HDA2 branch: APRK and
    /// SPAS while `running()`, then the blind-spot view. In reverse with
    /// CanfdBvmReverse set, the reverse side goes on a fresh stock frame unless
    /// the driver signals one side only, which yields to stock (CanfdBvmView
    /// too); hazards keep the chosen side. Otherwise CanfdBvmView.
    pub fn sends(
        &mut self,
        car: &Car,
        model: &Model,
        frame: i64,
        now_ns: u64,
        aprk: bool,
    ) -> Vec<Send> {
        let mut out = if aprk && self.running() {
            self.aprk_blinkers(car, model, frame)
        } else {
            Vec::new()
        };
        let side = self.settings.bvm_reverse;
        if !self.stock_bvm_active(now_ns) {
            if car.reverse && matches!(side, 1 | 2) {
                if !(car.left_blinker ^ car.right_blinker) && self.stock_fresh(now_ns) {
                    out.extend(self.bvm_view_msg(side, frame));
                }
            } else if self.settings.bvm_view != 0 {
                out.extend(self.bvm_view_msg(self.settings.bvm_view, frame));
            }
        }
        out
    }

    pub fn pack(
        writer: &mut CanWriter,
        bus: CanBus,
        sends: Vec<Send>,
    ) -> Result<Vec<Frame>, Error> {
        let mut out = Vec::new();
        for send in sends {
            match send {
                Send::Raw { address, bus, data } => out.push(Frame { address, data, bus }),
                Send::Spas { left, right } => {
                    out.extend(canfd_maintenance::spas(writer, bus, [left, right])?)
                }
            }
        }
        Ok(out)
    }
}

/// The carState fields of one cycle.
pub fn car_input(
    cs: car_state::Reader<'_>,
    marking: Option<&LaneMarking>,
    monotonic_ns: u64,
) -> Car {
    let marking_now = if marking.is_some() { monotonic_ns } else { 0 };
    Car {
        drive: cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Drive),
        reverse: cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Reverse),
        left_blinker: cs.get_left_blinker(),
        right_blinker: cs.get_right_blinker(),
        steering_torque: f64::from(cs.get_steering_torque()),
        tunnel: cs.get_navi_tunnel() || cs.get_navi_roundabout(),
        cruise_cancel: cs.get_cruise_cancel_state(),
        left_lane_line: i32::from(cs.get_left_lane_line()),
        right_lane_line: i32::from(cs.get_right_lane_line()),
        ccnc_yellow: [0, 1].map(|side| marking.is_some_and(|m| m.color_yellow(side, marking_now))),
    }
}

/// The modelV2 fields of one cycle.
pub fn model_input(model: Option<openpilot_cereal::log_capnp::model_data_v2::Reader<'_>>) -> Model {
    let Some(md) = model else {
        return Model::default();
    };
    let first = |list: Option<capnp::primitive_list::Reader<'_, f32>>| {
        list.and_then(|y| (!y.is_empty()).then(|| f64::from(y.get(0))))
    };
    let lines = md.get_lane_lines().ok().map(|lines| crossing::Lines {
        frame_id: md.get_frame_id(),
        line_y0: lines.iter().map(|l| first(l.get_y().ok())).collect(),
        probs: md
            .get_lane_line_probs()
            .map(|p| p.iter().map(f64::from).collect())
            .unwrap_or_default(),
        edge_y0: md
            .get_road_edges()
            .map(|e| e.iter().map(|l| first(l.get_y().ok())).collect())
            .unwrap_or_default(),
    });
    let meta = md.get_meta().ok().and_then(|meta| {
        Some(Meta {
            state: meta.get_lane_change_state().ok()?,
            direction: meta
                .get_lane_change_direction()
                .unwrap_or(log_capnp::LaneChangeDirection::None),
            hold: meta
                .get_lane_change_blinker_hold()
                .unwrap_or(log_capnp::LaneChangeDirection::None),
            isolation_mask: meta.get_indicator_isolation_mask(),
        })
    });
    Model { lines, meta }
}

#[cfg(test)]
#[path = "lane_kick_golden.rs"]
mod golden;

#[cfg(test)]
#[path = "lane_kick_confirm.rs"]
mod confirm;

#[cfg(test)]
mod reverse_view_tests {
    use super::*;

    const STOCK: [u8; 8] = [0, 0, 0, 0x70, 0, 0, 0, 0];

    fn kick(bvm_reverse: i32, bvm_view: i32) -> LaneKick {
        let mut k = LaneKick::new(CanBus {
            ecan: 0,
            acan: 1,
            cam: 2,
        });
        k.settings.bvm_reverse = bvm_reverse;
        k.settings.bvm_view = bvm_view;
        k
    }

    /// Card monotonic time of a control frame at 100 Hz.
    fn ns(frame: i64) -> u64 {
        u64::try_from(frame).unwrap() * 10_000_000
    }

    fn stock_packet(k: &mut LaneKick, now_ns: u64) {
        k.observe(
            &[Packet {
                mono_time: 1,
                frames: vec![Frame {
                    address: SVM_STATUS_400,
                    data: STOCK.to_vec(),
                    bus: 0,
                }],
            }],
            now_ns,
        );
    }

    /// byte 4 of each 0x400 one `sends` call returns.
    fn views(k: &mut LaneKick, car: &Car, frame: i64, now_ns: u64) -> Vec<u8> {
        k.sends(car, &Model::default(), frame, now_ns, true)
            .into_iter()
            .map(|send| match send {
                Send::Raw { data, .. } => data[4],
                Send::Spas { .. } => panic!("unexpected SPAS"),
            })
            .collect()
    }

    fn reverse() -> Car {
        Car {
            reverse: true,
            ..Car::default()
        }
    }

    /// Runs frames with a stock 0x400 every 20 frames (5 Hz), returning (frame, byte4) of each send.
    fn run(
        k: &mut LaneKick,
        car: &Car,
        frames: std::ops::Range<i64>,
        stock: bool,
    ) -> Vec<(i64, u8)> {
        let mut out = Vec::new();
        for frame in frames {
            if stock && frame % 20 == 0 {
                stock_packet(k, ns(frame));
            }
            for send in k.sends(car, &Model::default(), frame, ns(frame), true) {
                match send {
                    Send::Raw { address, bus, data } => {
                        assert_eq!((address, bus, data.len()), (SVM_STATUS_400, 0, 8));
                        let mut rest = data.clone();
                        rest[4] = 0;
                        assert_eq!(rest, STOCK.to_vec());
                        out.push((frame, data[4]));
                    }
                    Send::Spas { .. } => panic!("unexpected SPAS"),
                }
            }
        }
        out
    }

    #[test]
    fn option_off_sends_nothing_in_any_gear() {
        for car in [
            reverse(),
            Car {
                drive: true,
                ..Car::default()
            },
            Car::default(),
        ] {
            let mut k = kick(0, 0);
            assert!(run(&mut k, &car, 0..400, true).is_empty());
        }
    }

    #[test]
    fn reverse_left_and_right_at_5hz() {
        for (setting, byte) in [(1, 3), (2, 6)] {
            let mut k = kick(setting, 0);
            let got = run(&mut k, &reverse(), 0..200, true);
            assert_eq!(got, (0..10).map(|i| (i * 20, byte)).collect::<Vec<_>>());
        }
    }

    #[test]
    fn not_reverse_sends_nothing() {
        // P, N, unknown all read as drive=false, reverse=false; D is drive=true.
        for car in [
            Car::default(),
            Car {
                drive: true,
                ..Car::default()
            },
        ] {
            let mut k = kick(1, 0);
            assert!(run(&mut k, &car, 0..400, true).is_empty());
        }
    }

    #[test]
    fn leaving_reverse_stops_next_slot_without_manual_view() {
        for after in [
            Car::default(),
            Car {
                drive: true,
                ..Car::default()
            },
        ] {
            let mut k = kick(1, 0);
            assert_eq!(run(&mut k, &reverse(), 0..100, true).len(), 5);
            assert!(run(&mut k, &after, 100..400, true).is_empty());
        }
    }

    #[test]
    fn leaving_reverse_returns_to_manual_view() {
        let mut k = kick(1, 2);
        assert!(run(&mut k, &reverse(), 0..100, true)
            .iter()
            .all(|&(_, b)| b == 3));
        let after = run(
            &mut k,
            &Car {
                drive: true,
                ..Car::default()
            },
            100..200,
            true,
        );
        assert_eq!(after, (5..10).map(|i| (i * 20, 6)).collect::<Vec<_>>());
    }

    #[test]
    fn reverse_wins_over_manual_view_and_manual_alone_is_unchanged() {
        let mut k = kick(1, 2);
        assert!(run(&mut k, &reverse(), 0..200, true)
            .iter()
            .all(|&(_, b)| b == 3));
        let mut k = kick(0, 2);
        assert_eq!(run(&mut k, &reverse(), 0..200, true).len(), 10);
    }

    #[test]
    fn hazards_keep_the_chosen_side() {
        for (setting, byte) in [(1, 3), (2, 6)] {
            let mut k = kick(setting, 0);
            let car = Car {
                left_blinker: true,
                right_blinker: true,
                ..reverse()
            };
            assert!(run(&mut k, &car, 0..200, true)
                .iter()
                .all(|&(_, b)| b == byte));
            assert_eq!(run(&mut k, &car, 200..400, true).len(), 10);
        }
    }

    #[test]
    fn one_driver_blinker_yields_to_stock() {
        for setting in [1, 2] {
            for (l, r) in [(true, false), (false, true)] {
                let mut k = kick(setting, 0);
                let car = Car {
                    left_blinker: l,
                    right_blinker: r,
                    ..reverse()
                };
                assert!(run(&mut k, &car, 0..400, true).is_empty());
            }
        }
    }

    #[test]
    fn one_driver_blinker_yields_over_manual_view_then_manual_returns_after_reverse() {
        for (l, r) in [(true, false), (false, true)] {
            let mut k = kick(1, 2);
            let car = Car {
                left_blinker: l,
                right_blinker: r,
                ..reverse()
            };
            assert!(run(&mut k, &car, 0..400, true).is_empty());
            let after = run(
                &mut k,
                &Car {
                    drive: true,
                    left_blinker: l,
                    right_blinker: r,
                    ..Car::default()
                },
                400..500,
                true,
            );
            assert_eq!(after, (20..25).map(|i| (i * 20, 6)).collect::<Vec<_>>());
        }
    }

    #[test]
    fn apply_skipped_two_seconds_after_last_stock_sends_nothing() {
        let mut k = kick(1, 0);
        stock_packet(&mut k, ns(80));
        assert_eq!(views(&mut k, &reverse(), 80, ns(80)), vec![3]);
        // update kept running without stock; apply was skipped until 2 s later
        assert!(views(&mut k, &reverse(), 100, ns(80) + 2_000_000_000).is_empty());
        // the 0.5 s edge is still fresh, one nanosecond past it is not
        let mut k = kick(1, 0);
        stock_packet(&mut k, ns(0));
        assert_eq!(views(&mut k, &reverse(), 20, BVM_STALE_NS), vec![3]);
        assert!(views(&mut k, &reverse(), 40, BVM_STALE_NS + 1).is_empty());
    }

    #[test]
    fn clock_or_frame_going_backwards_sends_nothing() {
        let mut k = kick(1, 0);
        stock_packet(&mut k, ns(100));
        // apply clock earlier than the receive stamp
        assert!(views(&mut k, &reverse(), 120, ns(99)).is_empty());
        assert!(views(&mut k, &reverse(), 80, ns(80)).is_empty());
        // the frame counter going back does not revive stale stock either
        let mut k = kick(1, 0);
        stock_packet(&mut k, ns(100));
        assert!(views(&mut k, &reverse(), 160, ns(160)).is_empty());
        assert!(views(&mut k, &reverse(), 80, ns(160)).is_empty());
    }

    #[test]
    fn new_stock_after_a_gap_resumes() {
        let mut k = kick(1, 0);
        stock_packet(&mut k, ns(0));
        assert!(views(&mut k, &reverse(), 400, ns(400)).is_empty());
        stock_packet(&mut k, ns(415));
        assert_eq!(views(&mut k, &reverse(), 420, ns(420)), vec![3]);
    }

    #[test]
    fn never_seen_stock_sends_nothing() {
        let mut k = kick(1, 0);
        assert!(run(&mut k, &reverse(), 0..400, false).is_empty());
    }

    #[test]
    fn stale_stock_stops_and_fresh_stock_resumes() {
        let mut k = kick(1, 0);
        assert_eq!(run(&mut k, &reverse(), 0..100, true).len(), 5);
        // the last stock frame was at 80: fresh through 130, slot 100 and 120 still go
        let lost = run(&mut k, &reverse(), 100..400, false);
        assert_eq!(lost, vec![(100, 3), (120, 3)]);
        // stock returns at 400
        let back = run(&mut k, &reverse(), 400..500, true);
        assert_eq!(back, (20..25).map(|i| (i * 20, 3)).collect::<Vec<_>>());
    }

    #[test]
    fn stock_set_without_observe_is_stale() {
        let mut k = kick(1, 0);
        k.svm_status_400 = Some(STOCK.to_vec());
        assert!(run(&mut k, &reverse(), 0..200, false).is_empty());
    }

    #[test]
    fn bvm_yields_to_stock_view_and_holds_for_one_second() {
        let mut k = kick(1, 0);
        let mut active = STOCK;
        active[4] = 4; // stock right BVM active
        k.observe(
            &[Packet {
                mono_time: 0,
                frames: vec![Frame {
                    address: SVM_STATUS_400,
                    data: active.to_vec(),
                    bus: 0,
                }],
            }],
            ns(0),
        );
        // Immediate yield while stock byte[4] != 0.
        assert!(k.bvm_view_msg(1, 0).is_none());
        assert!(views(&mut k, &reverse(), 0, ns(0)).is_empty());
        // Stock returns to idle at frame 20 (0.2 s), still within 1 s hold.
        stock_packet(&mut k, ns(20));
        assert!(views(&mut k, &reverse(), 20, ns(20)).is_empty());
        stock_packet(&mut k, ns(80));
        assert!(views(&mut k, &reverse(), 80, ns(80)).is_empty());
        // At frame 100 (1.0 s) after last active stock view, our view resumes.
        stock_packet(&mut k, ns(100));
        assert_eq!(views(&mut k, &reverse(), 100, ns(100)), vec![3]);
    }

    /// BVM_REPLAY="<rlog.zst> ...": card at the carState rate on real ECAN 0x400,
    /// option 0 and option 1 side by side; prints counts per file.
    #[test]
    fn bvm_replay() {
        use openpilot_cereal::log_capnp::event;
        let Ok(files) = std::env::var("BVM_REPLAY") else {
            return;
        };
        let options = capnp::message::ReaderOptions {
            traversal_limit_in_words: None,
            nesting_limit: 64,
        };
        for path in files.split_whitespace() {
            let raw = zstd::decode_all(std::fs::File::open(path).unwrap()).unwrap();
            let mut rest = &raw[..];
            let (mut off, mut left) = (kick(0, 0), kick(1, 0));
            let (mut frame, mut reverse_cs, mut stock) = (0_i64, 0, 0);
            let (mut off_sends, mut in_r, mut out_r, mut bytes) =
                (0, 0, 0, std::collections::BTreeSet::new());
            let mut last_r_send: Option<i64> = None;
            let mut gaps = std::collections::BTreeMap::<i64, u32>::new();
            while !rest.is_empty() {
                let Ok(message) =
                    capnp::serialize::read_message_from_flat_slice(&mut rest, options)
                else {
                    break;
                };
                let Ok(root) = message.get_root::<event::Reader<'_>>() else {
                    continue;
                };
                match root.which() {
                    Ok(event::Which::Can(Ok(frames))) => {
                        let frames: Vec<Frame> = frames
                            .iter()
                            .filter(|f| f.get_src() == 0)
                            .filter_map(|f| {
                                Some(Frame {
                                    address: f.get_address(),
                                    data: f.get_dat().ok()?.to_vec(),
                                    bus: 0,
                                })
                            })
                            .collect();
                        stock += frames
                            .iter()
                            .filter(|f| f.address == SVM_STATUS_400)
                            .count();
                        let packet = [Packet {
                            mono_time: root.get_log_mono_time(),
                            frames,
                        }];
                        off.observe(&packet, root.get_log_mono_time());
                        left.observe(&packet, root.get_log_mono_time());
                    }
                    Ok(event::Which::CarState(Ok(cs))) => {
                        let car = car_input(cs, None, root.get_log_mono_time());
                        reverse_cs += usize::from(car.reverse);
                        off_sends += off
                            .sends(
                                &car,
                                &Model::default(),
                                frame,
                                root.get_log_mono_time(),
                                false,
                            )
                            .len();
                        for send in left.sends(
                            &car,
                            &Model::default(),
                            frame,
                            root.get_log_mono_time(),
                            false,
                        ) {
                            let Send::Raw { data, .. } = send else {
                                panic!("SPAS")
                            };
                            bytes.insert(data[4]);
                            if car.reverse {
                                in_r += 1;
                                if let Some(prev) = last_r_send {
                                    *gaps.entry(frame - prev).or_default() += 1;
                                }
                                last_r_send = Some(frame);
                            } else {
                                out_r += 1;
                            }
                        }
                        frame += 1;
                    }
                    _ => {}
                }
            }
            println!(
                "BVM_REPLAY {path}: carState={frame} reverse={reverse_cs} stock0x400={stock} option0_sends={off_sends} option1_sends_in_R={in_r} option1_sends_outside_R={out_r} byte4={bytes:?} gaps={gaps:?}"
            );
        }
    }

    #[test]
    fn malformed_stock_sends_nothing() {
        let mut k = kick(1, 0);
        k.observe(
            &[Packet {
                mono_time: 1,
                frames: vec![Frame {
                    address: SVM_STATUS_400,
                    data: vec![0, 0, 0, 0x70, 3, 0, 1, 0],
                    bus: 0,
                }],
            }],
            0,
        );
        assert!(k
            .sends(&reverse(), &Model::default(), 0, 0, true)
            .is_empty());
    }
}
