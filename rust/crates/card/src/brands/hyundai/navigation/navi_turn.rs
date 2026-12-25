//! Selected-route city turns from legacy CAN-FD ADASIS (0x4B9 SEGMENT, 0x4BF STUB),
//! ported line by line from carrot-wip c3e5070 `opendbc/car/hyundai/navi_turn.py`.
//!
//! Log-only: card writes `vehicleNaviTurn{Info,Distance,Source}` and nothing reads them.
//! Frames come straight from the raw packets so that every receipt of a burst is used
//! in order (the parser keeps only the last value) and wrong-length frames never count.

use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state;

pub const SEGMENT: u32 = 0x4B9;
pub const STUB: u32 = 0x4BF;
const PROSHORT: u32 = 0x4BA;
pub const POSITION: u32 = 0x4B4;
pub const HDA: u32 = 0x4A3;
/// Explicit stock TBT. Once seen, geometry must never stand in for it (upstream latch).
pub const EXPLICIT_TBT: u32 = 0x2A3;

const RECEIPT_MAX_AGE_NS: u64 = 2_000_000_000;
const POSITION_MAX_AGE_NS: u64 = 1_000_000_000;
const HDA_MAX_AGE_NS: u64 = 2_000_000_000;
const ROUTE_MAX_AGE_NS: u64 = 600_000_000_000;
/// Curve route lifetimes (split per CHECK-4):
/// - New deceleration demand requires 0x4B9 within 150 s (shortest threshold that misses 0/35
///   real ramp sharp curves across design+holdout; max observed approach-start age is 146.1 s).
/// - Stored points and an already-active curve survive up to 180 s, then clear to state 3.
const CURVE_PUBLISH_ROUTE_MAX_AGE_NS: u64 = 150_000_000_000;
const CURVE_STORE_ROUTE_MAX_AGE_NS: u64 = 180_000_000_000;
const CURVE_DEDUPE_NS: u64 = 300_000_000;
const CURVE_SHIFT_M: f64 = 16.;
const CURVE_SCALE: f64 = 1.16;
const CURVE_STORE_MIN_CURV: f64 = 1. / 150.;
const CURVE_SELECT_MIN_CURV: f64 = 1. / 100.;
const CURVE_MIN_LEN_M: f64 = 14.;
const CURVE_HORIZON_M: f64 = 250.;
const CURVE_SELECT_BUDGET: f64 = 2.2;
const CURVE_SELECT_DECEL: f64 = 0.9;
const CURVE_SELECT_RESPONSE_S: f64 = 1.4;
const CURVE_SELECT_FLOOR_MS: f64 = 30. / 3.6;
const PUBLISH_DELAY_NS: u64 = 1_000_000_000;
const PASS_HOLD_NS: u64 = 8_000_000_000;
const PASS_HOLD_M: f64 = 35.;
const MAX_POINTS: usize = 32;
/// Upstream CANParser keeps 500 timestamps per address; a longer burst cannot be
/// aligned there, so it resets. The same bound caps what one cycle may store here.
const BURST_MAX: usize = 500;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Segment = 0,
    Stub = 1,
    Proshort = 2,
    Curve = 3,
}

#[derive(Clone, Copy, Debug)]
struct Receipt {
    time: u64,
    kind: Kind,
    order: u32,
    raw: u64,
}

#[derive(Clone, Copy, Debug)]
struct Point {
    target: f64,
    /// 0 ambiguous, 1 left, 2 right.
    side: u8,
    angle: f64,
    created: u64,
    passed: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turn {
    /// Carrot xTurnInfo: 1 left, 2 right.
    pub side: i8,
    pub distance: f64,
}

/// Display-only horizon. Keep separate from the selected-route city turns:
/// the stock navigator also supplies junctions on the unguided path (route 0).
#[derive(Default)]
struct Junctions {
    route: Option<(u8, u8)>,
    targets: Vec<(u8, f64)>,
}

impl Junctions {
    fn segment(&mut self, raw: u64) {
        if raw == u64::MAX {
            return;
        }
        let path = ((raw >> 13) & 63) as u8;
        let mode = ((raw >> 22) & 3) as u8;
        let route = (mode <= 1 && !matches!(path, 0 | 63) && raw & 0x1fff != 0x1fff)
            .then_some((path, mode));
        if route != self.route || route.is_none() {
            self.targets.clear();
        }
        self.route = route;
    }

    fn record(&mut self, frame: Kind, raw: u64, distance: f64) {
        let path = ((raw >> 13) & 63) as u8;
        let offset = raw & 0x1fff;
        if self.route.map(|r| r.0) != Some(path) || !(1..=2000).contains(&offset) {
            return;
        }
        let kind = match frame {
            Kind::Stub => match (raw >> 24) & 255 {
                0x49 => 1,
                0x01 => 2,
                _ => return,
            },
            Kind::Proshort if (raw >> 53) & 31 == 16 => match (raw >> 33) & 1023 {
                1 => 1,
                2 => 2,
                _ => return,
            },
            _ => return,
        };
        let target = distance + offset as f64;
        // Repeated horizons and a nearby taper must not push the preview forward.
        if self
            .targets
            .iter()
            .any(|&(k, t)| k == kind && (target - t).abs() <= 35.)
        {
            return;
        }
        let index = self.targets.partition_point(|&(_, t)| t < target);
        if index < MAX_POINTS {
            if self.targets.len() == MAX_POINTS {
                self.targets.pop();
            }
            self.targets.insert(index, (kind, target));
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct CurvePoint {
    start: f64,
    end: f64,
    raw_curvature: f64,
    raw_length: f64,
}

/// Stock-navigation ramp curvature profile from 0x4BA type 1.
/// Kept separate from city-turn points: road-class changes and explicit TBT (0x2A3)
/// do not clear stored points, while 0x4B9 route-state changes do.
struct Curves {
    route_state: u8,
    route_time: u64,
    last_raw: Option<(u64, u64)>,
    points: Vec<CurvePoint>,
    /// Exact point `(start, raw_curvature)` that already required deceleration at `v_ego`
    /// while 0x4B9 was fresh (<= 150 s); only this single point may continue up to 180 s.
    active_point: Option<(f64, f64)>,
}

impl Default for Curves {
    fn default() -> Self {
        Self {
            route_state: 3,
            route_time: 0,
            last_raw: None,
            points: Vec::new(),
            active_point: None,
        }
    }
}

impl Curves {
    fn clear_all(&mut self) {
        self.route_state = 3;
        self.route_time = 0;
        self.last_raw = None;
        self.points.clear();
        self.active_point = None;
    }

    fn segment(&mut self, time: u64, raw: u64) {
        if raw == u64::MAX {
            return;
        }
        let path = ((raw >> 13) & 63) as u8;
        let raw_mode = ((raw >> 22) & 3) as u8;
        let state = if raw_mode == 2 {
            2
        } else if (raw & 0x1FFF) == 0x1FFF || matches!(path, 0 | 63) {
            3
        } else {
            raw_mode
        };
        if state != self.route_state {
            self.points.clear();
            self.active_point = None;
            self.route_state = state;
        }
        self.route_time = time;
    }

    fn record(
        &mut self,
        time: u64,
        raw: u64,
        distance: f64,
        position_offset: f64,
        allow_insert: bool,
    ) {
        let offset = raw & 0x1FFF;
        if offset == 0x1FFF {
            return;
        }
        if self
            .last_raw
            .is_some_and(|(t, r)| r == raw && age(time, t).is_some_and(|a| a <= CURVE_DEDUPE_NS))
        {
            self.last_raw = Some((time, raw));
            return;
        }
        self.last_raw = Some((time, raw));

        let length = f64::from(((raw >> 23) & 0x3FF) as u16) * 2.;
        let code = ((raw >> 33) & 0x3FF) as i32;
        let delta = code - 511;
        let raw_curvature = if delta == 0 || delta >= 512 {
            0.
        } else {
            1. / (4. * f64::from(delta))
        };

        let b = distance + f64::from(offset as u16) - position_offset;
        let e = b + length;

        // Overlap erase/trim corrections always apply up to the 180 s store lifetime.
        self.points.retain_mut(|q| {
            if q.start >= b && q.start < e {
                return false;
            }
            if q.start < b && b < q.end {
                q.end = b;
            }
            true
        });

        if allow_insert
            && raw_curvature != 0.
            && length > CURVE_MIN_LEN_M
            && raw_curvature.abs() * CURVE_SCALE > CURVE_STORE_MIN_CURV
        {
            let point = CurvePoint {
                start: b,
                end: e,
                raw_curvature,
                raw_length: length,
            };
            let at = self
                .points
                .partition_point(|other| other.start.total_cmp(&b).is_le());
            if at < MAX_POINTS {
                if self.points.len() == MAX_POINTS {
                    self.points.pop();
                }
                self.points.insert(at, point);
            }
        }
    }

    fn prune(&mut self, distance: f64) {
        self.points.retain(|q| q.end > distance - 30.);
    }

    fn select(
        &self,
        distance: f64,
        v_ego: f64,
        only_key: Option<(f64, f64)>,
    ) -> Option<(f64, f64, (f64, f64), bool)> {
        let v = if v_ego.is_finite() && v_ego > 0. {
            v_ego
        } else {
            0.
        };
        let mut best: Option<(f64, f64, f64, (f64, f64))> = None;
        for q in &self.points {
            if let Some((ks, kk)) = only_key {
                if (q.start - ks).abs() >= 1e-6 || (q.raw_curvature - kk).abs() >= 1e-9 {
                    continue;
                }
            }
            let curv = q.raw_curvature * CURVE_SCALE;
            if q.raw_length <= CURVE_MIN_LEN_M || curv.abs() <= CURVE_SELECT_MIN_CURV {
                continue;
            }
            let start = q.start - CURVE_SHIFT_M;
            let end = q.end - CURVE_SHIFT_M;
            let dist = start - distance;
            if end <= distance || dist >= CURVE_HORIZON_M {
                continue;
            }
            let vc = (CURVE_SELECT_BUDGET / curv.abs())
                .sqrt()
                .max(CURVE_SELECT_FLOOR_MS);
            let room = (dist - CURVE_SELECT_RESPONSE_S * v).max(0.);
            let score = vc * vc + 2. * CURVE_SELECT_DECEL * room;
            if best.is_none_or(|(best_score, _, _, _)| score < best_score) {
                best = Some((score, dist.max(0.), curv, (q.start, q.raw_curvature)));
            }
        }
        best.map(|(score, d, c, key)| (d, c, key, v > 0. && score < v * v))
    }
}

#[derive(Default)]
pub struct NaviTurn {
    pending: Vec<Receipt>,
    junctions: Junctions,
    curves: Curves,
    curve_live: bool,
    counts: [usize; 4],
    position: Option<(u64, u64)>,
    hda: Option<(u64, u8)>,
    explicit_tbt_seen: bool,
    seen: [u64; 4],
    path: Option<u8>,
    route_time: u64,
    reset_time: u64,
    points: Vec<Point>,
    last_time: Option<u64>,
    last_distance: Option<f64>,
}

fn age(now: u64, time: u64) -> Option<u64> {
    now.checked_sub(time)
}

fn fresh(now: u64, time: u64, max_age: u64) -> bool {
    time > 0 && age(now, time).is_some_and(|age| age <= max_age)
}

impl NaviTurn {
    /// Takes this cycle's ECAN receipts. Anything left from a cycle that never reached
    /// `update` (an error return) is dropped first, so storage is bounded per cycle.
    pub fn ingest(&mut self, packets: &[Packet], ecan: u8) {
        self.pending.clear();
        self.counts = [0; 4];
        for packet in packets {
            for frame in packet.frames.iter().filter(|frame| frame.bus == ecan) {
                if frame.address == EXPLICIT_TBT {
                    self.explicit_tbt_seen = true;
                    continue;
                }
                let Ok(bytes) = <[u8; 8]>::try_from(frame.data.as_slice()) else {
                    continue;
                };
                let raw = u64::from_le_bytes(bytes);
                let time = packet.mono_time;
                match frame.address {
                    SEGMENT => self.receive(Kind::Segment, time, raw),
                    STUB => self.receive(Kind::Stub, time, raw),
                    PROSHORT => match (raw >> 53) & 31 {
                        16 => self.receive(Kind::Proshort, time, raw),
                        1 => self.receive(Kind::Curve, time, raw),
                        _ => {}
                    },
                    POSITION => self.position = Some((time, raw)),
                    HDA => self.hda = Some((time, (raw & 7) as u8)),
                    _ => {}
                }
            }
        }
    }

    fn receive(&mut self, kind: Kind, time: u64, raw: u64) {
        let count = &mut self.counts[kind as usize];
        *count += 1;
        if *count <= BURST_MAX {
            let order = self.pending.len() as u32;
            self.pending.push(Receipt {
                time,
                kind,
                order,
                raw,
            });
        }
    }

    fn reset(&mut self, now: u64) {
        self.path = None;
        self.points.clear();
        self.reset_time = now;
        self.junctions.route = None;
        self.junctions.targets.clear();
        self.curves.clear_all();
        self.seen = [now; 4];
    }

    /// `now` is the parser's last packet time and `distance` the odometer before this
    /// cycle's integration (upstream calls the receiver before adding vEgo * DT_CTRL).
    pub fn update(&mut self, now: u64, distance: f64) -> Option<Turn> {
        let tbt = self.explicit_tbt_seen;
        if !distance.is_finite() {
            self.path = None;
            self.points.clear();
            self.junctions.route = None;
            self.junctions.targets.clear();
            self.curves.clear_all();
            self.curve_live = false;
            self.pending.clear();
            return None;
        }
        if self.last_time.is_some_and(|last| now < last)
            || self.last_distance.is_some_and(|last| distance < last - 0.5)
        {
            self.reset(now);
            self.last_distance = Some(distance);
        }
        self.last_time = Some(now);
        // Filtered vEgo can be slightly negative at a standstill: absorb that jitter.
        let distance = self
            .last_distance
            .map_or(distance, |last| distance.max(last));
        self.last_distance = Some(distance);

        let live = self
            .hda
            .is_some_and(|(time, _)| fresh(now, time, HDA_MAX_AGE_NS))
            && self.position.is_some_and(|(time, raw)| {
                fresh(now, time, POSITION_MAX_AGE_NS)
                    && raw & 0x1FFF != 0x1FFF
                    && (raw >> 21) & 0x1FF < 510
            });
        self.curve_live = live;
        if !live {
            self.curves.clear_all();
        }
        if !live || tbt {
            self.points.clear();
        }
        if age(now, self.route_time).is_none_or(|a| a > ROUTE_MAX_AGE_NS) {
            self.junctions.route = None;
        }
        if !live || self.junctions.route.is_none() {
            self.junctions.targets.clear();
        }
        self.junctions.targets.retain(|&(_, t)| t > distance);
        if self.counts[..2].iter().any(|&count| count > BURST_MAX) {
            // A lost reset in an unalignable burst must not leave old turns armed.
            self.pending.clear();
            self.reset(now);
            return None;
        }

        let position_offset = self
            .position
            .map(|(_, raw)| f64::from((raw & 0x1FFF) as u16));
        let seen = self.seen;
        let mut pending = std::mem::take(&mut self.pending);
        pending
            .retain(|r| fresh(now, r.time, RECEIPT_MAX_AGE_NS) && r.time > seen[r.kind as usize]);
        // SEGMENT first at equal receipts, so a recalculation is never hidden.
        pending.sort_unstable_by_key(|r| (r.time, r.kind, r.order));
        for receipt in &pending {
            let slot = &mut self.seen[receipt.kind as usize];
            *slot = (*slot).max(receipt.time);
            match receipt.kind {
                Kind::Segment => {
                    self.junctions.segment(receipt.raw);
                    self.curves.segment(receipt.time, receipt.raw);
                    self.segment(receipt.time, receipt.raw);
                }
                Kind::Stub | Kind::Proshort => {
                    if live {
                        self.junctions.record(receipt.kind, receipt.raw, distance);
                    }
                    if receipt.kind == Kind::Stub
                        && live
                        && !tbt
                        && receipt.time > self.reset_time
                        && self.path.is_some()
                    {
                        self.stub(receipt.time, receipt.raw, distance);
                    }
                }
                Kind::Curve => {
                    if live
                        && fresh(
                            receipt.time,
                            self.curves.route_time,
                            CURVE_STORE_ROUTE_MAX_AGE_NS,
                        )
                    {
                        let allow_insert = fresh(
                            receipt.time,
                            self.curves.route_time,
                            CURVE_PUBLISH_ROUTE_MAX_AGE_NS,
                        );
                        if let Some(pos_off) = position_offset {
                            self.curves.record(
                                receipt.time,
                                receipt.raw,
                                distance,
                                pos_off,
                                allow_insert,
                            );
                        }
                    }
                }
            }
        }
        pending.clear();
        self.pending = pending;

        if !fresh(now, self.curves.route_time, CURVE_STORE_ROUTE_MAX_AGE_NS) {
            self.curves.points.clear();
            self.curves.active_point = None;
            self.curves.route_state = 3;
        }
        self.curves.prune(distance);

        if self.path.is_none() || age(now, self.route_time).is_none_or(|age| age > ROUTE_MAX_AGE_NS)
        {
            self.path = None;
            self.points.clear();
        }
        if !live || tbt {
            return None;
        }
        self.points.retain_mut(|point| {
            let offset = point.target - distance;
            if offset <= 0. && point.passed.is_none() {
                point.passed = Some(now);
            }
            offset > -PASS_HOLD_M
                && point
                    .passed
                    .is_none_or(|passed| now.saturating_sub(passed) < PASS_HOLD_NS)
        });
        let link = self.hda.map_or(u8::MAX, |(_, link)| link);
        let point = self.points.first()?;
        if !matches!(link, 0 | 5) || point.side == 0 {
            return None;
        }
        if age(now, point.created).is_none_or(|age| age < PUBLISH_DELAY_NS) {
            return None;
        }
        Some(Turn {
            side: point.side as i8,
            distance: point.target - distance,
        })
    }

    pub fn publish_junction(&self, ret: &mut car_state::Builder<'_>) {
        let Some(&(kind, target)) = self.junctions.targets.first() else {
            return;
        };
        let remaining = target - self.last_distance.unwrap_or_default();
        if remaining > 0. && remaining <= 600. {
            ret.set_vehicle_navi_junction_type(kind);
            ret.set_vehicle_navi_junction_distance(remaining as f32);
            ret.set_vehicle_navi_junction_side(0);
        }
    }

    pub fn publish_curve(&mut self, ret: &mut car_state::Builder<'_>, v_ego: f64) {
        let link = self.hda.map_or(u8::MAX, |(_, link)| link);
        let road_allowed = self.curve_live && matches!(link, 2 | 3);
        let route_state = if self.curve_live {
            self.curves.route_state
        } else {
            3
        };
        let route_active = route_state == 1;
        let now = self.last_time.unwrap_or(0);
        let fresh_for_new = fresh(now, self.curves.route_time, CURVE_PUBLISH_ROUTE_MAX_AGE_NS);
        ret.set_vehicle_navi_curve_route_state(route_state);
        ret.set_vehicle_navi_curve_route_active(route_active);
        ret.set_vehicle_navi_curve_road_allowed(road_allowed);
        if self.curve_live && route_active && road_allowed {
            let distance = self.last_distance.unwrap_or_default();
            if fresh_for_new {
                if let Some((dist, curv, key, needs_decel)) =
                    self.curves.select(distance, v_ego, None)
                {
                    self.curves.active_point = needs_decel.then_some(key);
                    ret.set_vehicle_navi_curve_distance(dist as f32);
                    ret.set_vehicle_navi_curve_curvature(curv as f32);
                    return;
                }
                self.curves.active_point = None;
            } else if let Some(key) = self.curves.active_point {
                if let Some((dist, curv, _, _)) = self.curves.select(distance, v_ego, Some(key)) {
                    ret.set_vehicle_navi_curve_distance(dist as f32);
                    ret.set_vehicle_navi_curve_curvature(curv as f32);
                    return;
                }
                self.curves.active_point = None;
            }
        } else {
            self.curves.active_point = None;
        }
        ret.set_vehicle_navi_curve_distance(0.);
        ret.set_vehicle_navi_curve_curvature(0.);
    }

    /// Publishes the 0x4B9 SEGMENT route state already decoded in `self.curves` without modifying
    /// turn or curve state: 0 unknown/stale, 1 unguided, 2 guiding, 3 recalculating.
    pub fn publish_route(&self, ret: &mut car_state::Builder<'_>) {
        let route = match self.last_time {
            Some(now)
                if self.curve_live
                    && fresh(now, self.curves.route_time, CURVE_STORE_ROUTE_MAX_AGE_NS) =>
            {
                match self.curves.route_state {
                    0 => 1,
                    1 => 2,
                    2 => 3,
                    _ => 0,
                }
            }
            _ => 0,
        };
        ret.set_vehicle_navi_route(route);
    }

    fn segment(&mut self, time: u64, raw: u64) {
        if raw == u64::MAX {
            return; // Padding neither cancels nor renews the selected route.
        }
        let path = ((raw >> 13) & 63) as u8;
        let route = if raw & 0x1FFF == 0x1FFF {
            3
        } else {
            (raw >> 22) & 3
        };
        let selected = route == 1 && path != 0 && path != 63;
        if !selected || self.path != Some(path) {
            self.points.clear();
            self.reset_time = time;
        }
        self.path = selected.then_some(path);
        self.route_time = time;
    }

    fn stub(&mut self, time: u64, raw: u64, distance: f64) {
        let path = ((raw >> 13) & 63) as u8;
        let sub_path_flags = (raw >> 21) & 7;
        let branch = (raw >> 24) & 0xFF;
        let attr = (raw >> 32) & 0xFF;
        if branch != 0xA9 || sub_path_flags != 0 || self.path != Some(path) {
            return;
        }
        if attr & 8 == 0 {
            self.junctions.targets.clear();
            self.junctions.route = None;
            // Most probable path: never an instruction, and it ends the selected route.
            self.points.clear();
            self.path = None;
            self.reset_time = time;
            return;
        }
        let offset = (raw & 0x1FFF) as f64;
        let angle = f64::from((raw >> 40) as u8 as i8) * 1.40625;
        // Only clear city left/right turns; bends, forks, U-turns and roundabouts need TBT.
        if !(offset > 0. && offset <= 2000. && (45. ..=135.).contains(&angle.abs())) {
            return;
        }
        let target = distance + offset;
        let side = if angle < 0. { 1 } else { 2 };
        // A repeated horizon frame must not move the turn; a contradicting one voids it.
        if let Some(near) = self
            .points
            .iter_mut()
            .find(|point| (point.target - target).abs() < 15.)
        {
            if near.side != side {
                near.side = 0;
            }
            return;
        }
        let mut point = Point {
            target,
            side,
            angle,
            created: time,
            passed: None,
        };
        for other in &mut self.points {
            // Two sharp nearby turns may be a U-turn or compound junction.
            if (other.target - target).abs() < 60. && (other.angle + angle).abs() > 135. {
                other.side = 0;
                point.side = 0;
            }
        }
        let at = self.points.partition_point(|other| other.target <= target);
        self.points.insert(at, point);
        self.points.truncate(MAX_POINTS);
    }
}

/// Hyundai CAN-FD with legacy ADASIS ids; wrapped (PV5) and EV4 are not ported yet.
pub fn supported(canfd: bool, wrapped: bool, ev4: bool) -> bool {
    canfd && !(wrapped || ev4)
}

/// Supported receivers always report `Source=2`; `-1` is the inactive instruction.
pub fn publish(ret: &mut car_state::Builder<'_>, turn: Option<Turn>) {
    let (info, distance) = turn.map_or((-1, 0.), |turn| (turn.side, turn.distance as f32));
    ret.set_vehicle_navi_turn_source(2);
    ret.set_vehicle_navi_turn_info(info);
    ret.set_vehicle_navi_turn_distance(distance);
}

#[cfg(test)]
#[path = "navi_turn_golden.rs"]
mod golden;

#[cfg(test)]
mod tests {
    //! Ports of carrot-wip c3e5070 `test_vehicle_navi_adasis_turn.py` (TURN receiver) and
    //! the receipt rules of `test_navi_stub.py` rewritten for the 0xA9 turn stub, plus
    //! exact bounds. Every result goes through a serialized CarState.
    use super::*;
    use capnp::message::{Builder, ReaderOptions};
    use openpilot_can::Frame;

    const S: u64 = 1_000_000_000;
    const LEFT: i8 = -60; // -84.375 deg, the recorded owner payload
    const RIGHT: i8 = 62; // 87.1875 deg

    fn ns(t: f64) -> u64 {
        (t * 1e9).round() as u64
    }
    fn raw_frame(address: u32, data: Vec<u8>, bus: u8) -> Frame {
        Frame { address, data, bus }
    }
    fn frame(address: u32, raw: u64) -> Frame {
        raw_frame(address, raw.to_le_bytes().to_vec(), 0)
    }
    fn route(state: u64, path: u64) -> Frame {
        frame(
            SEGMENT,
            800 | (path & 63) << 13 | (state & 3) << 22 | 1 << 24,
        )
    }
    fn padding() -> Frame {
        frame(SEGMENT, u64::MAX)
    }
    #[allow(clippy::too_many_arguments)]
    fn stub_raw(
        offset: u64,
        path: u64,
        counter: u64,
        flags: u64,
        branch: u64,
        attr: u64,
        angle: i8,
        lane_fow: u64,
    ) -> u64 {
        offset & 0x1FFF
            | (path & 63) << 13
            | (counter & 3) << 19
            | (flags & 7) << 21
            | (branch & 0xFF) << 24
            | (attr & 0xFF) << 32
            | u64::from(angle as u8) << 40
            | (lane_fow & 0xFF) << 48
    }
    fn stub_at(offset: u64, angle: i8) -> Frame {
        frame(STUB, stub_raw(offset, 8, 0, 0, 0xA9, 0xAD, angle, 0))
    }
    fn stub() -> Frame {
        stub_at(54, LEFT)
    }
    fn position(offset: u64, speed: u64) -> Frame {
        frame(POSITION, offset & 0x1FFF | (speed & 0x1FF) << 21)
    }
    fn hda(link: u64) -> Frame {
        frame(HDA, link & 7)
    }
    fn heartbeat(link: u64) -> [Frame; 2] {
        [position(0, 0), hda(link)]
    }

    type Out = (u8, i8, f32);
    const OFF: Out = (2, -1, 0.);

    fn serialized(turn: Option<Turn>) -> Out {
        let mut message = Builder::new_default();
        publish(&mut message.init_root::<car_state::Builder>(), turn);
        let words = capnp::serialize::write_message_to_words(&message);
        let reader =
            capnp::serialize::read_message(&mut words.as_slice(), ReaderOptions::new()).unwrap();
        let cs = reader.get_root::<car_state::Reader>().unwrap();
        (
            cs.get_vehicle_navi_turn_source(),
            cs.get_vehicle_navi_turn_info(),
            cs.get_vehicle_navi_turn_distance(),
        )
    }

    struct Rig {
        nt: NaviTurn,
        distance: f64,
    }

    impl Rig {
        fn bare() -> Self {
            Rig {
                nt: NaviTurn::default(),
                distance: 0.,
            }
        }
        /// Upstream fixture: selected route path 8 and a heartbeat at t=1 s.
        fn new() -> Self {
            let mut rig = Self::bare();
            let mut frames = vec![route(1, 8)];
            frames.extend(heartbeat(0));
            rig.tick(1., &frames);
            rig
        }
        fn packets(&mut self, now: u64, packets: &[Packet]) -> Out {
            self.nt.ingest(packets, 0);
            serialized(self.nt.update(now, self.distance))
        }
        fn at(&mut self, now: u64, frames: &[Frame]) -> Out {
            self.packets(
                now,
                &[Packet {
                    mono_time: now,
                    frames: frames.to_vec(),
                }],
            )
        }
        fn tick(&mut self, t: f64, frames: &[Frame]) -> Out {
            self.at(ns(t), frames)
        }
        fn settled(&mut self, t: f64, frames: &[Frame]) -> Out {
            self.settled_link(t, frames, 0)
        }
        fn settled_link(&mut self, t: f64, frames: &[Frame], link: u64) -> Out {
            self.tick(t, frames);
            self.tick(t + 1.01, &heartbeat(link))
        }
    }

    #[test]
    fn stock_junction_preview_uses_odometer_and_never_frw_info_alone() {
        for (branch, kind) in [(0x49, 1), (0x01, 2)] {
            let mut rig = Rig::new();
            let read = |rig: &Rig| {
                let mut message = Builder::new_default();
                let mut cs = message.init_root::<car_state::Builder>();
                rig.nt.publish_junction(&mut cs);
                let cs = cs.into_reader();
                (
                    cs.get_vehicle_navi_junction_type(),
                    cs.get_vehicle_navi_junction_distance(),
                    cs.get_vehicle_navi_junction_side(),
                )
            };
            rig.tick(1.1, &[frame(HDA, u64::MAX)]);
            assert_eq!(read(&rig), (0, 0., 0));
            let stub = frame(STUB, stub_raw(1500, 8, 0, 0, branch, 0, 0, 0));
            let zone = frame(PROSHORT, 1500 | 8 << 13 | u64::from(kind) << 33 | 16 << 53);
            rig.tick(1.2, std::slice::from_ref(&stub));
            assert_eq!(rig.nt.junctions.targets.len(), 1);
            rig.tick(1.3, &[stub, zone.clone()]);
            assert_eq!(rig.nt.junctions.targets.len(), 1);
            rig.distance = 899.;
            rig.tick(30., &heartbeat(0));
            assert_eq!(read(&rig), (0, 0., 0));
            rig.distance = 900.;
            rig.tick(31., &heartbeat(0));
            assert_eq!(read(&rig), (kind, 600., 0));
            rig.distance = 1501.;
            rig.tick(52., &heartbeat(0));
            assert_eq!(read(&rig), (0, 0., 0));
            rig.tick(52.1, &[zone]);
            assert_eq!(rig.nt.junctions.targets.len(), 1);
            rig.tick(52.2, &[route(2, 8)]);
            assert!(rig.nt.junctions.targets.is_empty());
        }
    }

    #[test]
    fn unsupported_cars_keep_schema_defaults_and_supported_inactive_is_minus_one() {
        let mut message = Builder::new_default();
        message.init_root::<car_state::Builder>();
        let words = capnp::serialize::write_message_to_words(&message);
        let reader =
            capnp::serialize::read_message(&mut words.as_slice(), ReaderOptions::new()).unwrap();
        let cs = reader.get_root::<car_state::Reader>().unwrap();
        assert_eq!(
            (
                cs.get_vehicle_navi_turn_source(),
                cs.get_vehicle_navi_turn_info(),
                cs.get_vehicle_navi_turn_distance()
            ),
            (0, 0, 0.)
        );
        assert_eq!(serialized(None), OFF);
        assert!(supported(true, false, false));
        assert!(!supported(false, false, false));
        assert!(!supported(true, true, false));
        assert!(!supported(true, false, true));
    }

    #[test]
    fn selected_route_counts_down() {
        let mut n = Rig::new();
        assert_eq!(n.settled(1.01, &[stub()]), (2, 1, 54.));
        n.distance = 20.;
        assert_eq!(n.tick(2.03, &[]).2, 34.);
        // Repeated receipt of the same horizon offset cannot move the target.
        assert_eq!(n.tick(2.04, &[stub_at(34, LEFT)]).2, 34.);
        assert_eq!(n.nt.points.len(), 1);
    }

    #[test]
    fn unselected_or_ambiguous_geometry_cannot_request_turn() {
        let cases = [
            stub_raw(54, 8, 0, 0, 0xA9, 0xA6, LEFT, 0), // MPP
            stub_raw(54, 9, 0, 0, 0xA9, 0xAD, LEFT, 0),
            stub_raw(54, 0, 0, 0, 0xA9, 0xAD, LEFT, 0),
            stub_raw(54, 8, 0, 1, 0xA9, 0xAD, LEFT, 0),
            stub_raw(54, 8, 0, 0, 0x49, 0xAD, LEFT, 0),
            stub_raw(8191, 8, 0, 0, 0xA9, 0xAD, LEFT, 0),
            stub_raw(54, 8, 0, 0, 0xA9, 0xAD, 20, 0), // 28.125 deg
            stub_raw(54, 8, 0, 0, 0xA9, 0xAD, -128, 0), // -180 deg
        ];
        for raw in cases {
            assert_eq!(
                Rig::new().settled(1.01, &[frame(STUB, raw)]),
                OFF,
                "{raw:#x}"
            );
        }
    }

    #[test]
    fn cancel_recalculate_invalid_and_path_change_drop_old_turn() {
        for (state, path) in [(0, 8), (2, 0), (3, 63), (1, 9), (1, 0), (1, 63)] {
            let mut n = Rig::new();
            assert_eq!(n.settled(1.01, &[stub()]).1, 1);
            assert_eq!(n.tick(2.03, &[route(state, path)]), OFF);
            // A new announcement does not resurrect old cached geometry.
            assert_eq!(n.tick(2.04, &[route(1, 8)]), OFF);
            assert_eq!(n.settled(2.05, &[stub_at(54, RIGHT)]).1, 2);
        }
    }

    #[test]
    fn route_low_bits_all_set_is_invalid() {
        let mut n = Rig::new();
        n.settled(1.01, &[stub()]);
        assert_eq!(
            n.tick(2.03, &[frame(SEGMENT, 0x1FFF | 8 << 13 | 1 << 22)]),
            OFF
        );
        assert_eq!(n.nt.path, None);
    }

    #[test]
    fn recalculation_in_same_batch_cannot_be_hidden_by_last_segment() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        assert_eq!(n.tick(1.02, &[route(2, 0), route(1, 8), stub()]), OFF);
        assert_eq!(n.settled(1.03, &[stub_at(54, RIGHT)]).1, 2);
    }

    #[test]
    fn padding_does_not_renew_route_and_horizon_is_not_a_heartbeat() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        let mut frames = vec![padding()];
        frames.extend(heartbeat(0));
        assert_eq!(n.tick(2.02, &frames).1, 1);
        assert_eq!(n.tick(602., &frames), OFF);
    }

    #[test]
    fn lost_liveness_or_odometry_clears_candidates() {
        for loss in ["position", "hda", "position_invalid", "rollback", "clock"] {
            let mut n = Rig::new();
            n.tick(1.01, &[stub()]);
            let out = match loss {
                "position" => n.tick(2.1, &[hda(0)]),
                "hda" => n.tick(3.1, &[position(0, 0)]),
                "position_invalid" => n.tick(1.02, &[position(8191, 0)]),
                "rollback" => {
                    n.distance = -1.;
                    n.tick(1.02, &[])
                }
                _ => n.tick(0.5, &[]),
            };
            assert_eq!(out, OFF, "{loss}");
            assert_eq!(n.tick(4., &heartbeat(0)), OFF, "{loss}");
        }
    }

    #[test]
    fn non_city_road_does_not_turn() {
        for link in [1, 2, 3, 4, 6, 7] {
            let mut n = Rig::new();
            let mut frames = vec![stub()];
            frames.extend(heartbeat(link));
            assert_eq!(n.settled_link(1.01, &frames, link), OFF, "{link}");
        }
        let mut n = Rig::new();
        let mut frames = vec![stub()];
        frames.extend(heartbeat(5));
        assert_eq!(n.settled_link(1.01, &frames, 5).1, 1);
    }

    #[test]
    fn bounded_passage_hold_and_close_conflicting_points() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        n.distance = 64.;
        n.tick(1.02, &[]);
        assert_eq!(n.tick(2.02, &heartbeat(0)).2, -10.);
        assert_eq!(n.tick(9.03, &heartbeat(0)), OFF);
        n.tick(9.04, &[stub_at(100, LEFT), stub_at(105, 64)]);
        assert_eq!(n.tick(10.06, &heartbeat(0)), OFF);
    }

    #[test]
    fn approach_can_wait_at_red_light_without_renewing_passage_hold() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub_at(10, LEFT)]);
        assert_eq!(n.tick(30., &heartbeat(0)).1, 1);
        n.distance = 46.;
        assert_eq!(n.tick(30.01, &[]), OFF);
    }

    #[test]
    fn wrong_length_does_not_enter_navigation_batch() {
        for address in [SEGMENT, STUB, POSITION, HDA] {
            let mut n = Rig::new();
            let before = (n.nt.position, n.nt.hda);
            let mut data = 0u64.to_le_bytes().to_vec();
            data.push(0);
            n.nt.ingest(
                &[Packet {
                    mono_time: ns(1.01),
                    frames: vec![raw_frame(address, data, 0)],
                }],
                0,
            );
            assert!(n.nt.pending.is_empty());
            assert_eq!(n.nt.counts, [0, 0, 0, 0]);
            assert_eq!((n.nt.position, n.nt.hda), before);
        }
    }

    #[test]
    fn wrong_size_after_valid_receipt_cannot_hide_it() {
        let mut n = Rig::new();
        let mut short = 0u64.to_le_bytes().to_vec();
        short.pop();
        let frames = [stub(), raw_frame(STUB, short.clone(), 0)];
        n.tick(1.01, &frames);
        assert_eq!(n.nt.points.len(), 1);
        // A valid POSITION followed by a short one keeps the valid receipt time.
        n.tick(1.5, &[position(0, 0), raw_frame(POSITION, short, 0)]);
        assert_eq!(n.nt.position.unwrap().0, ns(1.5));
    }

    #[test]
    fn compound_turns_are_not_guessed_as_independent_instructions() {
        let mut n = Rig::new();
        assert_eq!(n.tick(1.01, &[stub_at(129, LEFT)]), OFF);
        n.tick(1.51, &[stub_at(169, -73)]);
        assert_eq!(n.tick(2.03, &heartbeat(0)), OFF);
    }

    #[test]
    fn small_negative_filtered_speed_at_stop_is_not_a_route_reset() {
        let mut n = Rig::new();
        n.settled(1.01, &[stub()]);
        n.distance = -0.01;
        assert_eq!(n.tick(2.03, &[]), (2, 1, 54.));
    }

    #[test]
    fn odometer_drop_of_exactly_half_metre_is_jitter_and_more_resets() {
        let mut n = Rig::new();
        n.distance = 10.;
        n.settled(1.01, &[stub()]);
        n.distance = 9.5;
        assert_eq!(n.tick(2.03, &[]), (2, 1, 54.));
        n.distance = 9.5 - 1e-9;
        assert_eq!(n.tick(2.04, &[]), OFF);
        assert_eq!(n.nt.path, None);
    }

    #[test]
    fn non_finite_distance_clears_without_touching_odometer_history() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut n = Rig::new();
            n.distance = 10.;
            n.settled(1.01, &[stub()]);
            let history = (n.nt.last_time, n.nt.last_distance);
            n.distance = bad;
            assert_eq!(n.tick(2.03, &[route(1, 8), stub()]), OFF);
            assert_eq!((n.nt.last_time, n.nt.last_distance), history);
            assert!(n.nt.points.is_empty() && n.nt.path.is_none());
            // Recovery uses the corrected (never smaller) odometer for new targets.
            n.distance = 9.8;
            n.tick(2.04, &[route(1, 8)]);
            n.tick(2.05, &[stub()]);
            assert_eq!(n.nt.points[0].target, 64.);
            assert_eq!(n.tick(3.06, &heartbeat(0)), (2, 1, 54.));
        }
    }

    #[test]
    fn overflow_cannot_hide_route_reset_and_retain_an_old_turn() {
        let mut n = Rig::new();
        n.settled(1.01, &[stub()]);
        let mut frames = vec![route(2, 0)];
        frames.extend(std::iter::repeat_n(route(1, 8), 500));
        assert_eq!(n.tick(2.03, &frames), OFF);
        assert_eq!(n.settled(2.04, &[stub()]), OFF);
        assert!(n.nt.pending.capacity() <= 2 * BURST_MAX);
    }

    #[test]
    fn burst_of_exactly_500_is_used_and_501_resets_until_next_segment() {
        for address in [SEGMENT, STUB] {
            let filler = if address == SEGMENT {
                route(1, 8)
            } else {
                stub_at(54, LEFT)
            };
            let mut n = Rig::new();
            n.settled(1.01, &[stub()]);
            let burst = vec![filler.clone(); 500];
            assert_eq!(n.tick(2.03, &burst).1, 1);
            assert_eq!(n.nt.path, Some(8));
            let burst = vec![filler; 501];
            assert_eq!(n.tick(2.04, &burst), OFF);
            assert_eq!(
                (n.nt.path, n.nt.reset_time, n.nt.seen),
                (None, ns(2.04), [ns(2.04); 4])
            );
            assert!(n.nt.points.is_empty());
            // Replaying paired receipts from before the overflow cannot revive the old turn.
            let replay = Packet {
                mono_time: ns(2.03),
                frames: vec![route(1, 8), stub()],
            };
            assert_eq!(n.packets(ns(2.05), &[replay]), OFF);
            assert_eq!(n.nt.path, None);
            // Stubs at the reset are refused; the next valid SEGMENT reopens the route.
            assert_eq!(n.settled(2.05, &[stub()]), OFF);
            n.tick(3.1, &[route(1, 8)]);
            assert_eq!(n.settled(3.2, &[stub()]).1, 1);
        }
    }

    #[test]
    fn storage_stays_bounded_for_huge_bursts_and_skipped_updates() {
        let mut n = Rig::new();
        let burst: Vec<Frame> = (0..3000).map(|_| stub()).collect();
        for i in 0..10 {
            // ingest without update (an error return in card) never accumulates
            n.nt.ingest(
                &[Packet {
                    mono_time: ns(2. + f64::from(i) * 0.01),
                    frames: burst.clone(),
                }],
                0,
            );
            assert_eq!(n.nt.pending.len(), BURST_MAX);
        }
        n.nt.ingest(&[], 0);
        assert!(n.nt.pending.is_empty());
    }

    #[test]
    fn explicit_tbt_latch_prevents_horizon_fallback() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        // 0x2A3 on another bus is not the explicit stream.
        assert!(!{
            n.nt.ingest(
                &[Packet {
                    mono_time: ns(1.015),
                    frames: vec![raw_frame(EXPLICIT_TBT, vec![0; 16], 2)],
                }],
                0,
            );
            n.nt.explicit_tbt_seen
        });
        assert_eq!(
            n.tick(1.02, &[raw_frame(EXPLICIT_TBT, vec![0; 16], 0), stub()]),
            OFF
        );
        assert!(n.nt.points.is_empty());
        assert_eq!(n.tick(10., &[route(1, 8), position(0, 0), hda(0)]), OFF);
        assert_eq!(n.settled(10.01, &[stub()]), OFF);
        assert!(n.nt.explicit_tbt_seen);
    }

    #[test]
    fn burst_keeps_both_turns_before_padding_and_does_not_duplicate() {
        let mut n = Rig::new();
        n.tick(
            1.01,
            &[
                stub_at(100, LEFT),
                stub_at(300, RIGHT),
                frame(STUB, u64::MAX),
            ],
        );
        assert_eq!(n.nt.points.len(), 2);
        assert_eq!(n.nt.path, Some(8));
        assert_eq!(n.tick(2.02, &heartbeat(0)), (2, 1, 100.));
        assert_eq!(n.nt.points.len(), 2);
    }

    #[test]
    fn stub_at_route_reset_receipt_is_discarded() {
        let mut n = Rig::new();
        n.tick(
            1.01,
            &[
                route(1, 9),
                frame(STUB, stub_raw(54, 9, 0, 0, 0xA9, 0xAD, LEFT, 0)),
            ],
        );
        assert!(n.nt.points.is_empty());
        n.tick(
            1.02,
            &[frame(STUB, stub_raw(54, 9, 0, 0, 0xA9, 0xAD, LEFT, 0))],
        );
        assert_eq!(n.nt.points.len(), 1);
    }

    #[test]
    fn receipts_are_used_with_their_own_time_and_freshness() {
        // Two packets in one update: the stub keeps its own receipt time.
        let mut n = Rig::new();
        let now = ns(1.5);
        n.packets(
            now,
            &[
                Packet {
                    mono_time: ns(1.01),
                    frames: vec![stub()],
                },
                Packet {
                    mono_time: now,
                    frames: heartbeat(0).to_vec(),
                },
            ],
        );
        assert_eq!(n.nt.points[0].created, ns(1.01));
        assert_eq!(n.at(ns(2.01) - 1, &heartbeat(0)), OFF);
        assert_eq!(n.at(ns(2.01), &heartbeat(0)).1, 1);

        // Exactly 2 s old is accepted, 1 ns older and future receipts are not.
        for (receipt, used) in [(0, true), (1, false)] {
            let mut n = Rig::new();
            let now = ns(4.);
            n.packets(
                now,
                &[
                    Packet {
                        mono_time: now - 2 * S - receipt,
                        frames: vec![stub()],
                    },
                    Packet {
                        mono_time: now,
                        frames: vec![route(1, 8), position(0, 0), hda(0)],
                    },
                ],
            );
            assert_eq!(n.nt.points.len(), usize::from(used));
        }
        let mut n = Rig::new();
        n.nt.ingest(
            &[Packet {
                mono_time: ns(1.02),
                frames: vec![stub()],
            }],
            0,
        );
        n.nt.update(ns(1.01), 0.);
        assert!(n.nt.points.is_empty());
    }

    #[test]
    fn wrong_bus_is_not_consumed() {
        for bus in [1, 2, 128, 130] {
            let mut n = Rig::new();
            let mut wrong = stub();
            wrong.bus = bus;
            n.tick(1.01, &[wrong]);
            assert!(n.nt.points.is_empty(), "{bus}");
        }
    }

    #[test]
    fn unset_route_cannot_admit_any_path() {
        let mut n = Rig::bare();
        n.tick(1., &heartbeat(0));
        n.tick(
            1.01,
            &[
                stub(),
                frame(STUB, stub_raw(54, 0, 0, 0, 0xA9, 0xAD, LEFT, 0)),
            ],
        );
        assert!(n.nt.points.is_empty());
        n.tick(
            1.02,
            &[
                route(1, 0),
                frame(STUB, stub_raw(54, 0, 0, 0, 0xA9, 0xAD, LEFT, 0)),
            ],
        );
        assert!(n.nt.points.is_empty() && n.nt.path.is_none());
    }

    #[test]
    fn mpp_ends_route_and_padding_is_ignored() {
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        n.tick(1.02, &[frame(STUB, u64::MAX)]);
        assert_eq!((n.nt.path, n.nt.points.len()), (Some(8), 1));
        n.tick(
            1.03,
            &[frame(STUB, stub_raw(300, 8, 0, 0, 0xA9, 0xA6, LEFT, 0))],
        );
        assert_eq!((n.nt.path, n.nt.points.len()), (None, 0));
        // A following STUB cannot restore a route. Only a new selected SEGMENT can.
        assert_eq!(n.settled(1.04, &[stub_at(500, RIGHT)]), OFF);
        n.tick(2.1, &[route(1, 8)]);
        n.distance = 10.;
        n.tick(2.2, &[stub_at(500, RIGHT)]);
        n.distance = 20.;
        assert_eq!(n.tick(3.3, &heartbeat(0)), (2, 2, 490.));
    }

    #[test]
    fn counter_and_lane_fow_do_not_change_the_turn() {
        for (counter, lane_fow) in [(0, 0), (1, 0x12), (3, 0xFF)] {
            let mut n = Rig::new();
            let raw = stub_raw(54, 8, counter, 0, 0xA9, 0xAD, LEFT, lane_fow);
            assert_eq!(n.settled(1.01, &[frame(STUB, raw)]), (2, 1, 54.));
        }
    }

    #[test]
    fn offset_and_angle_bounds() {
        for (offset, ok) in [(0, false), (1, true), (2000, true), (2001, false)] {
            let mut n = Rig::new();
            assert_eq!(
                n.settled(1.01, &[stub_at(offset, LEFT)]).1 == 1,
                ok,
                "{offset}"
            );
        }
        // raw * 1.40625: -32 -45, -33 -46.4, 31 43.6, 32 45, 96 135, 97 136.4, -128 -180
        for (angle, ok) in [
            (-32, true),
            (-33, true),
            (31, false),
            (32, true),
            (96, true),
            (97, false),
            (-96, true),
            (-97, false),
            (-128, false),
        ] {
            let mut n = Rig::new();
            assert_eq!(
                n.settled(1.01, &[stub_at(54, angle)]).1 != -1,
                ok,
                "{angle}"
            );
        }
    }

    #[test]
    fn conflict_and_compound_distance_bounds_are_strict() {
        // Same side within 15 m is a repeat; exactly 15 m is a new point.
        for (gap, points) in [(14, 1), (15, 2)] {
            let mut n = Rig::new();
            n.tick(1.01, &[stub_at(100, LEFT), stub_at(100 + gap, LEFT)]);
            assert_eq!(n.nt.points.len(), points, "{gap}");
        }
        // Opposite side within 15 m voids the point.
        let mut n = Rig::new();
        n.tick(1.01, &[stub_at(100, LEFT), stub_at(114, RIGHT)]);
        assert_eq!((n.nt.points.len(), n.nt.points[0].side), (1, 0));
        // Compound: < 60 m and |a + b| > 135 deg. -60 + -37 = -136.4, -60 + -36 = -135.
        for (gap, angle, side) in [(59, -37, 0), (60, -37, 1), (59, -36, 1)] {
            let mut n = Rig::new();
            n.tick(1.01, &[stub_at(100, LEFT), stub_at(100 + gap, angle)]);
            assert_eq!(n.nt.points[0].side, side, "{gap} {angle}");
        }
    }

    #[test]
    fn liveness_bounds() {
        for (speed, live) in [(509, true), (510, false), (511, false)] {
            let mut n = Rig::new();
            n.tick(1.01, &[stub()]);
            let out = n.tick(2.02, &[position(0, speed), hda(0)]);
            assert_eq!(out.1 == 1, live, "{speed}");
        }
        // POSITION exactly 1 s old is live, 1 ns older is not; HDA 2 s likewise.
        for (pos_age, hda_age, live) in [
            (S, 0, true),
            (S + 1, 0, false),
            (0, 2 * S, true),
            (0, 2 * S + 1, false),
        ] {
            let mut n = Rig::new();
            n.tick(1.01, &[stub()]);
            let now = ns(4.);
            let mut sends = [(now - pos_age, position(0, 0)), (now - hda_age, hda(0))];
            sends.sort_by_key(|(time, _)| *time);
            for (time, frame) in sends {
                n.at(time, &[frame]);
            }
            assert_eq!(n.at(now, &[]).1 == 1, live, "{pos_age} {hda_age}");
        }
        // Receipt times of 0 are never fresh.
        let mut n = Rig::bare();
        n.at(0, &[route(1, 8), position(0, 0), hda(0)]);
        assert!(!n.nt.hda.is_some_and(|(t, _)| fresh(0, t, HDA_MAX_AGE_NS)));
        n.at(0, &[stub()]);
        assert!(n.nt.points.is_empty());
    }

    #[test]
    fn timer_bounds() {
        // Publish delay: created + 1 s - 1 ns hidden, + 1 s shown.
        let mut n = Rig::new();
        let created = ns(1.01);
        n.at(created, &[stub()]);
        n.at(created + S - 2, &heartbeat(0));
        assert_eq!(n.at(created + S - 1, &[]), OFF);
        assert_eq!(n.at(created + S, &[]).1, 1);
        // Route renewal: exactly 600 s keeps it, 1 ns more drops it.
        let mut n = Rig::new();
        n.tick(1.01, &[stub_at(54, LEFT)]);
        let route_time = ns(1.);
        n.at(route_time + 600 * S - 1, &heartbeat(0));
        assert_eq!(n.at(route_time + 600 * S, &[]).1, 1);
        assert_eq!(n.at(route_time + 600 * S + 1, &[]), OFF);
        // Passage hold: passed + 8 s - 1 ns kept, + 8 s removed.
        let mut n = Rig::new();
        n.tick(1.01, &[stub()]);
        n.distance = 60.;
        let passed = ns(2.02);
        n.at(passed, &heartbeat(0));
        n.at(passed + 8 * S - 2, &heartbeat(0));
        assert_eq!(n.at(passed + 8 * S - 1, &[]).1, 1);
        assert_eq!(n.at(passed + 8 * S, &[]), OFF);
        // Passed distance: -34.99 m kept, exactly -35 m removed.
        let mut n = Rig::new();
        n.settled(1.01, &[stub()]);
        n.distance = 54. + 34.99;
        assert_eq!(n.tick(2.03, &[]).1, 1);
        n.distance = 54. + 35.;
        assert_eq!(n.tick(2.04, &[]), OFF);
    }

    #[test]
    fn many_turns_in_one_burst_are_all_read_and_the_nearest_32_kept() {
        let mut n = Rig::new();
        let frames: Vec<Frame> = (0..64).rev().map(|i| stub_at(100 + i * 20, LEFT)).collect();
        n.tick(1.01, &frames);
        assert_eq!(n.nt.points.len(), MAX_POINTS);
        assert_eq!(n.nt.points[0].target, 100.);
        assert_eq!(n.nt.points[31].target, 100. + 31. * 20.);
        // Same-side sharp turns 20 m apart are compound geometry, so all are voided.
        assert!(n.nt.points.iter().all(|p| p.side == 0));
    }

    fn curve_raw(offset: u64, length_m: u64, code: u64) -> u64 {
        (offset & 0x1FFF) | ((length_m / 2) & 0x3FF) << 23 | (code & 0x3FF) << 33 | (1u64 << 53)
    }

    fn curve_frame(offset: u64, length_m: u64, code: u64) -> Frame {
        frame(PROSHORT, curve_raw(offset, length_m, code))
    }

    fn read_curve(rig: &mut Rig, v_ego: f64) -> (f32, f32, u8, bool, bool) {
        let mut message = Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder>();
        rig.nt.publish_curve(&mut cs, v_ego);
        let cs = cs.into_reader();
        (
            cs.get_vehicle_navi_curve_distance(),
            cs.get_vehicle_navi_curve_curvature(),
            cs.get_vehicle_navi_curve_route_state(),
            cs.get_vehicle_navi_curve_route_active(),
            cs.get_vehicle_navi_curve_road_allowed(),
        )
    }

    #[test]
    fn curve_decode_sign_shift_and_road_route_gates() {
        let mut n = Rig::new();
        // Received on motorway (link 1) before entering ramp: must be stored and kept across link change!
        // code = 511 + 15 = 526 -> raw R = 4 * 15 = 60 m, left (+), corrected curv = 1.16 / 60.
        n.tick(1.1, &[hda(1), position(10, 100), curve_frame(160, 60, 526)]);
        // On link 1 (motorway), road_allowed is false -> curvature 0.
        let (d, k, st, act, allowed) = read_curve(&mut n, 20.);
        assert_eq!((d, k, st, act, allowed), (0., 0., 1, true, false));

        // Switch to ramp (link 2): stored curve point is preserved and published!
        n.tick(1.2, &[hda(2), position(10, 100)]);
        let (d, k, st, act, allowed) = read_curve(&mut n, 20.);
        // start = 0 + 160 - 10 - 16 = 134 m.
        assert!((d - 134.).abs() < 1e-3, "dist {d}");
        assert!((f64::from(k) - CURVE_SCALE / 60.).abs() < 1e-5, "curv {k}");
        assert_eq!((st, act, allowed), (1, true, true));

        // Right curve: code = 511 - 15 = 496 -> negative curvature.
        n.tick(1.6, &[hda(3), position(10, 100), curve_frame(160, 60, 496)]);
        let (_, kr, _, _, _) = read_curve(&mut n, 20.);
        assert!(
            (f64::from(kr) + CURVE_SCALE / 60.).abs() < 1e-5,
            "curv {kr}"
        );

        // Non-ramp links 0, 1, 5 and non-active route states 0, 2, 3 publish curvature 0.
        for link in [0, 1, 5] {
            n.tick(1.7 + link as f64 * 0.05, &[hda(link), position(10, 100)]);
            assert_eq!(read_curve(&mut n, 20.).1, 0., "link {link}");
        }
        for state in [0, 2, 3] {
            let mut m = Rig::new();
            m.tick(1.1, &[hda(2), position(10, 100), curve_frame(160, 60, 526)]);
            m.tick(1.2, &[route(state, 8), hda(2), position(10, 100)]);
            let (_, k, st, act, _) = read_curve(&mut m, 20.);
            assert_eq!(k, 0., "state {state}");
            assert_eq!(st, state as u8);
            assert!(!act);
            assert!(m.nt.curves.points.is_empty());
        }
    }

    #[test]
    fn curve_overlap_trim_no_curve_erase_dedupe_and_cap() {
        let mut n = Rig::new();
        // Store a curve from 100..200 m (offset 100, pos 0, len 100, R=60m).
        n.tick(1.1, &[hda(2), position(0, 100), curve_frame(100, 100, 526)]);
        assert_eq!(n.nt.curves.points.len(), 1);
        // Duplicate within 0.3 s is ignored.
        n.tick(1.2, &[hda(2), position(0, 100), curve_frame(100, 100, 526)]);
        assert_eq!(n.nt.curves.points.len(), 1);
        // "No curve" (code 511) from 140..200 trims first point to 100..140 and is not stored.
        n.tick(1.5, &[hda(2), position(0, 100), curve_frame(140, 60, 511)]);
        assert_eq!(n.nt.curves.points.len(), 1);
        assert_eq!(n.nt.curves.points[0].end, 140.);
        // "No curve" (code 1023) covering 100..160 erases it completely.
        n.tick(1.9, &[hda(2), position(0, 100), curve_frame(100, 60, 1023)]);
        assert!(n.nt.curves.points.is_empty());

        // Explicit TBT (0x2A3) must NOT clear curve points.
        n.tick(2.1, &[hda(2), position(0, 100), curve_frame(160, 60, 526)]);
        n.tick(
            2.2,
            &[
                raw_frame(EXPLICIT_TBT, vec![0; 16], 0),
                hda(2),
                position(0, 100),
            ],
        );
        assert_eq!(n.nt.curves.points.len(), 1);
        assert!(read_curve(&mut n, 20.).1 > 0.);

        // 32-point cap keeps the nearest 32 points.
        let mut m = Rig::new();
        let mut frames = vec![hda(2), position(0, 100)];
        for i in (0..40u64).rev() {
            frames.push(curve_frame(100 + i * 30, 20, 526));
        }
        m.tick(1.1, &frames);
        assert_eq!(m.nt.curves.points.len(), MAX_POINTS);
        assert_eq!(m.nt.curves.points[0].start, 100.);
        assert_eq!(m.nt.curves.points[31].start, 100. + 31. * 30.);
    }

    #[test]
    fn curve_route_timeout_splits_new_demand_and_store_lifetime() {
        // CHECK-4: Without 0x4B9 past 150 s, a newly received curve point cannot start a demand.
        let mut n = Rig::new();
        n.tick(
            151.1,
            &[hda(2), position(0, 100), curve_frame(160, 60, 526)],
        );
        assert_eq!(read_curve(&mut n, 20.).1, 0.);
        // A previously stored point (received while 0x4B9 was fresh) cannot start a new demand
        // when entering the ramp past 150 s.
        let mut m = Rig::new();
        m.tick(1.1, &[hda(1), position(0, 100), curve_frame(160, 60, 526)]);
        m.tick(151.1, &[hda(2), position(0, 100)]);
        assert_eq!(read_curve(&mut m, 20.).1, 0.);
        // An already-active demand (that required decel at v_ego=20 before 150 s) continues up to
        // 180 s, then clears to state 3 past 180 s.
        let mut k = Rig::new();
        k.tick(1.1, &[hda(2), position(0, 100), curve_frame(160, 60, 526)]);
        assert!(read_curve(&mut k, 20.).1 > 0.);
        k.tick(181.0, &[hda(2), position(0, 100)]);
        assert!(read_curve(&mut k, 20.).1 > 0.);
        k.tick(181.1, &[hda(2), position(0, 100)]);
        let (_, curv, st, act, _) = read_curve(&mut k, 20.);
        assert_eq!((curv, st, act), (0., 3, false));
        assert!(k.nt.curves.points.is_empty());

        // CHECK-2 §4a: A cancel/trim correction (code 511) received at 150.05 s MUST still erase
        // the active curve point!
        let mut c = Rig::new();
        c.tick(
            150.95,
            &[hda(2), position(0, 100), curve_frame(160, 80, 526)],
        );
        assert!(read_curve(&mut c, 25.).1 > 0.);
        c.tick(
            151.05,
            &[hda(2), position(0, 100), curve_frame(150, 100, 511)],
        );
        assert_eq!(read_curve(&mut c, 25.).1, 0.);

        // CHECK-2 §4b: At v_ego=12.5 m/s (45 km/h), a point that did NOT require decel before 150 s
        // cannot arm continuation, and a second point cannot be switched to past 150 s.
        let mut s = Rig::new();
        s.tick(
            150.95,
            &[
                hda(2),
                position(0, 100),
                curve_frame(26, 40, 539),
                curve_frame(280, 80, 521),
            ],
        );
        // First point (R=112m raw -> 96.5m corr, curve speed ~52.5 km/h > 45 km/h) does not need decel.
        let _ = read_curve(&mut s, 12.5);
        assert!(s.nt.curves.active_point.is_none());
        // Past 150 s after passing first point, second point (280 m) must NOT activate!
        s.distance = 80.;
        s.tick(154.95, &[hda(2), position(0, 100)]);
        assert_eq!(read_curve(&mut s, 12.5).1, 0.);
    }

    #[test]
    fn non_active_route_states_never_publish_even_with_fresh_curve_point() {
        // CHECK-6 mutation killer: removing `route_active` from publish_curve must fail this test.
        for state in [0u64, 2, 3] {
            let mut m = Rig::new();
            m.tick(1.1, &[route(state, 8), hda(2), position(0, 100)]);
            // Send a fresh curve point AFTER transitioning to non-active state.
            m.tick(1.2, &[hda(2), position(0, 100), curve_frame(160, 60, 526)]);
            assert!(
                !m.nt.curves.points.is_empty(),
                "point is stored in state {state}"
            );
            let (_, k, st, act, _) = read_curve(&mut m, 20.);
            assert_eq!(k, 0., "state {state} must not publish curvature");
            assert_eq!(st, state as u8);
            assert!(!act);
        }
    }
}
