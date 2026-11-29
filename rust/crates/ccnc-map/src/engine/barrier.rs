//! Lane-excluding structural wall / guardrail estimator (`BarrierMap` v2).
//!
//! Fixed-size (`16 x 5 m` bins per side, `O(1)`, zero heap allocation on hot path)
//! with Invariants W1 (drivable-lane exclusion zone), W2 (differential edge-backed vs
//! unbacked promotion), W3 (vehicle punch-through + asymmetric tunnel/rapid-change lifetime),
//! and Rules B1/B2 (wall clutter absorption + beyond-wall & mirror-reflection ghost rejection).

use super::object::TrackedObject;
use super::road_frame::{line_y, RoadFrame};
use super::{RoadObservation, VisionObservation};
use crate::input::live_tracks::RawPoint;
use crate::world::PoseAt;

pub const WALL_BIN_M: f64 = 5.0;
pub const WALL_BINS: usize = 16; // s in [-10 m .. +70 m]
const WALL_S_MIN: f64 = -10.0;
pub const WALL_CONFIRM_LOG_ODDS: f64 = 1.25;
const LOG_ODDS_MIN: f64 = -2.0;
const LOG_ODDS_MAX: f64 = 5.0;
const ECHO_RING_LEN: usize = 48;
const ECHO_WINDOW_S: f64 = 1.5;

const TAU_WALL_BASE_S: f64 = 4.0;
const TAU_WALL_RAPID_S: f64 = 1.3;
const RAMP_OPENING_JUMP_M: f64 = 1.50;

#[derive(Clone, Copy, Debug, Default)]
pub struct WallBin {
    pub d_wall: f64,
    pub d_var: f64,
    pub log_odds: f64,
    pub static_posts: u8,
    pub edge_backed: bool,
}

impl WallBin {
    pub fn confirmed(&self) -> bool {
        self.log_odds >= WALL_CONFIRM_LOG_ODDS && self.d_wall.abs() > 0.5
    }
}

#[derive(Clone, Copy, Debug)]
struct StaticEcho {
    time: f64,
    wx: f64,
    wy: f64,
    side: u8,
    valid: bool,
}

impl Default for StaticEcho {
    fn default() -> Self {
        Self {
            time: f64::NEG_INFINITY,
            wx: 0.0,
            wy: 0.0,
            side: 0,
            valid: false,
        }
    }
}

pub struct BarrierMap {
    pub sides: [[WallBin; WALL_BINS]; 2], // [0: Left, 1: Right]
    recent_echoes: [StaticEcho; ECHO_RING_LEN],
    cursor: usize,
    s_shift_acc: f64,
}

impl Default for BarrierMap {
    fn default() -> Self {
        Self {
            sides: [[WallBin::default(); WALL_BINS]; 2],
            recent_echoes: [StaticEcho::default(); ECHO_RING_LEN],
            cursor: 0,
            s_shift_acc: 0.0,
        }
    }
}

impl BarrierMap {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn bin_index(s: f64) -> Option<usize> {
        if !s.is_finite() {
            return None;
        }
        let idx = ((s - WALL_S_MIN) / WALL_BIN_M).floor() as isize;
        if (0..WALL_BINS as isize).contains(&idx) {
            Some(idx as usize)
        } else {
            None
        }
    }

    fn bin_center_s(idx: usize) -> f64 {
        WALL_S_MIN + (idx as f64 + 0.5) * WALL_BIN_M
    }

    /// Shift bins longitudinally as ego advances by `ds >= 0`.
    pub fn shift_longitudinal(&mut self, ds: f64) {
        if !ds.is_finite() || ds <= 0.0 {
            return;
        }
        self.s_shift_acc += ds;
        let shift_bins = (self.s_shift_acc / WALL_BIN_M).floor() as usize;
        if shift_bins == 0 {
            return;
        }
        self.s_shift_acc -= shift_bins as f64 * WALL_BIN_M;
        for side in 0..2 {
            if shift_bins >= WALL_BINS {
                self.sides[side] = [WallBin::default(); WALL_BINS];
            } else {
                for i in 0..(WALL_BINS - shift_bins) {
                    self.sides[side][i] = self.sides[side][i + shift_bins];
                }
                for i in (WALL_BINS - shift_bins)..WALL_BINS {
                    self.sides[side][i] = WallBin::default();
                }
            }
        }
    }

    /// Co-shift wall lateral positions when `World-Spine Lock` recenters by `±W`.
    /// When spine shifts right by `+W`, pass `delta_d = -W` so `d_wall <- d_wall - W`.
    pub fn shift_lateral(&mut self, delta_d: f64) {
        if !delta_d.is_finite() || delta_d.abs() < 1e-6 {
            return;
        }
        for side in 0..2 {
            let sign = if side == 0 { -1.0 } else { 1.0 };
            for bin in &mut self.sides[side] {
                if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                    continue;
                }
                let shifted = bin.d_wall + delta_d;
                if shifted * sign <= 0.5 {
                    *bin = WallBin::default();
                } else {
                    bin.d_wall = shifted;
                }
            }
        }
    }

    /// Compute Invariant W1 minimum allowed wall lateral distance `d_wall_min(side, s) > 0`.
    pub(super) fn d_wall_min(
        side: usize,
        s: f64,
        frame: &RoadFrame,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        ego: PoseAt,
    ) -> f64 {
        let w = frame.lane_width();
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let default_inner = (frame.center_offset() + sign * 0.5 * w).abs().max(1.2);

        let Some(road) = road else {
            return default_inner + 0.45;
        };
        let Some(model) = road.lines else {
            return default_inner + 0.45;
        };

        let inner_idx = if side == 0 { 1 } else { 2 };
        let outer_idx = if side == 0 { 0 } else { 3 };
        let p_inner = model.lane_line_probs.get(inner_idx).copied().unwrap_or(0.0);
        let p_outer = model.lane_line_probs.get(outer_idx).copied().unwrap_or(0.0);
        let edge_std = road
            .road_edge_stds
            .get(side)
            .copied()
            .unwrap_or(f32::INFINITY);

        let project_line = |line: &crate::input::model_v2::Line, x_query: f64| -> Option<f64> {
            let ym = line_y(line, x_query.max(0.0))?;
            let (wx, wy) = model_pose.to_world(x_query.max(0.0), -ym);
            let (ex, ey) = ego.to_ego(wx, wy);
            let (_, d) = frame.project(ex, -ey);
            Some(d)
        };

        let d_inner = model
            .lane_lines
            .get(inner_idx)
            .filter(|_| p_inner >= 0.45)
            .and_then(|l| project_line(l, s))
            .map_or(default_inner, f64::abs);

        if edge_std < 1.10 {
            if let Some(d_edge) = model.road_edges.get(side).and_then(|l| project_line(l, s)) {
                return (d_inner + 0.45).max(d_edge.abs() - 0.85);
            }
        }
        if p_outer >= 0.45 {
            if let Some(d_outer) = model
                .lane_lines
                .get(outer_idx)
                .and_then(|l| project_line(l, s))
            {
                return (d_outer.abs() - 0.45).max(d_inner + 0.45);
            }
        }
        if p_inner >= 0.55 {
            return d_inner + w - 0.55;
        }
        d_inner + 0.45
    }

    /// Update BarrierMap from current tick's road edges, radar static echoes, vision boxes, and tracked vehicles.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn update(
        &mut self,
        now: f64,
        dt: f64,
        speed: f64,
        yaw: Option<f64>,
        frame: &RoadFrame,
        road: Option<RoadObservation<'_>>,
        model_pose: PoseAt,
        ego: PoseAt,
        radar: &[RawPoint],
        vision: &[VisionObservation],
        objects: &[TrackedObject],
    ) {
        let dt = dt.clamp(0.0, 0.25);
        let yaw_abs = yaw.map_or(0.0, f64::abs);
        let rapid_uncertain = frame.s_valid() < 12.0 && yaw_abs > 0.12;
        let stable_tunnel = frame.s_valid() >= 35.0;

        // Track which bins saw a static echo or mirror pair this tick (for tunnel persistence).
        let mut refreshed = [[false; WALL_BINS]; 2];

        // 1. Ingest static radar echoes while driving (v_ego > 2.5 m/s).
        if speed > 2.5 {
            let static_tol = (0.06 * speed).max(1.3);
            for p in radar {
                if p.track_id == 0 || p.source != 0 || !p.measured || p.track_state < 2 {
                    continue;
                }
                let (x, y, v_rel) = (f64::from(p.d_rel), -f64::from(p.y_rel), f64::from(p.v_rel));
                if !(1.0..=70.0).contains(&x) || !y.is_finite() || y.abs() > 13.0 {
                    continue;
                }
                let cos_theta = x / x.hypot(y).max(0.5);
                let v_ground = v_rel + speed * cos_theta;
                let (s, d) = frame.project(x, y);
                let Some(bin_idx) = Self::bin_index(s) else {
                    continue;
                };
                if d.abs() < 1.2 {
                    continue;
                }
                let side = usize::from(d > 0.0);

                // Check tunnel mirror-pair support even for moving echoes.
                if stable_tunnel && self.sides[side][bin_idx].confirmed() {
                    let d_wall = self.sides[side][bin_idx].d_wall;
                    if (d - d_wall).abs() <= 0.75 {
                        refreshed[side][bin_idx] = true;
                    } else if Self::matches_mirror_of_interior(s, d, v_rel, d_wall, side, objects) {
                        refreshed[side][bin_idx] = true;
                    }
                }

                if v_ground.abs() > static_tol {
                    continue;
                }
                // Skip if a GPU vision vehicle box is nearby.
                let near_vision = vision
                    .iter()
                    .any(|v| v.position && v.confidence >= 0.45 && (v.x - x).hypot(v.y - y) <= 1.2);
                if near_vision {
                    continue;
                }

                let (wx, wy) = ego.to_world(x, -y);
                self.recent_echoes[self.cursor] = StaticEcho {
                    time: now,
                    wx,
                    wy,
                    side: side as u8,
                    valid: true,
                };
                self.cursor = (self.cursor + 1) % ECHO_RING_LEN;
            }
        }

        // 2. RoadEdges direct reinforcement + Ramp Opening separation (Scenario 2).
        if let Some(road_obs) = road {
            if let Some(model) = road_obs.lines {
                for side in 0..2 {
                    let edge_std = road_obs
                        .road_edge_stds
                        .get(side)
                        .copied()
                        .unwrap_or(f32::INFINITY);
                    if edge_std >= 1.15 {
                        continue;
                    }
                    let Some(edge_line) = model.road_edges.get(side) else {
                        continue;
                    };
                    let sign = if side == 0 { -1.0 } else { 1.0 };
                    for idx in 0..WALL_BINS {
                        let s_c = Self::bin_center_s(idx);
                        if s_c < 0.0 {
                            continue;
                        }
                        let Some(ym) = line_y(edge_line, s_c) else {
                            continue;
                        };
                        let (wx, wy) = model_pose.to_world(s_c, -ym);
                        let (ex, ey) = ego.to_ego(wx, wy);
                        let (_, d_edge) = frame.project(ex, -ey);
                        if d_edge * sign <= 0.8 {
                            continue;
                        }
                        let d_min = Self::d_wall_min(side, s_c, frame, road, model_pose, ego);
                        if d_edge.abs() < d_min {
                            continue;
                        }
                        let bin = &mut self.sides[side][idx];
                        // Ramp opening: sudden outward jump > 1.50 m -> reset instead of averaging into lane!
                        if bin.log_odds > 0.25
                            && (d_edge.abs() - bin.d_wall.abs()) > RAMP_OPENING_JUMP_M
                        {
                            *bin = WallBin {
                                d_wall: d_edge,
                                d_var: f64::from(edge_std * edge_std).max(0.15),
                                log_odds: (0.9 * f64::from(1.15 - edge_std))
                                    .clamp(0.0, LOG_ODDS_MAX),
                                static_posts: 0,
                                edge_backed: true,
                            };
                        } else if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                            bin.d_wall = d_edge;
                            bin.d_var = f64::from(edge_std * edge_std).max(0.15);
                            bin.log_odds = (bin.log_odds + 0.9 * f64::from(1.15 - edge_std))
                                .clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                            bin.edge_backed = true;
                        } else {
                            let obs_var = f64::from(edge_std * edge_std).max(0.15);
                            let k = (bin.d_var / (bin.d_var + obs_var)).clamp(0.15, 0.5);
                            bin.d_wall += k * (d_edge - bin.d_wall);
                            bin.d_var = ((1.0 - k) * bin.d_var).max(0.08);
                            bin.log_odds = (bin.log_odds + 0.9 * f64::from(1.15 - edge_std))
                                .clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                            bin.edge_backed = true;
                        }
                        refreshed[side][idx] = true;
                    }
                }
            }
        }

        // 3. Collinear static echo chain promotion with Invariants W1 & W2.
        for side in 0..2 {
            let sign = if side == 0 { -1.0 } else { 1.0 };
            let edge_std = road
                .and_then(|r| r.road_edge_stds.get(side).copied())
                .unwrap_or(f32::INFINITY);

            // Project valid recent echoes for this side into current Frenet frame.
            let mut pts: [(f64, f64); ECHO_RING_LEN] = [(0.0, 0.0); ECHO_RING_LEN];
            let mut n_pts = 0usize;
            for e in &self.recent_echoes {
                if !e.valid
                    || e.side as usize != side
                    || now - e.time > ECHO_WINDOW_S
                    || e.time > now
                {
                    continue;
                }
                let (ex, ey) = ego.to_ego(e.wx, e.wy);
                let (s, d) = frame.project(ex, -ey);
                if (-5.0..=68.0).contains(&s) && d * sign > 1.2 {
                    pts[n_pts] = (s, d);
                    n_pts += 1;
                }
            }
            if n_pts < 3 {
                continue;
            }

            // Compute median-like mean d, span, 2m longitudinal buckets, and lateral std.
            let mut s_min = f64::INFINITY;
            let mut s_max = f64::NEG_INFINITY;
            let mut sum_d = 0.0;
            for &(s, d) in &pts[..n_pts] {
                s_min = s_min.min(s);
                s_max = s_max.max(s);
                sum_d += d;
            }
            let mean_d = sum_d / n_pts as f64;
            let mut var_d = 0.0;
            let mut buckets: [i32; ECHO_RING_LEN] = [0; ECHO_RING_LEN];
            let mut n_buckets = 0usize;
            for &(s, d) in &pts[..n_pts] {
                var_d += (d - mean_d).powi(2);
                let b = (s / 2.0).floor() as i32;
                if !buckets[..n_buckets].contains(&b) {
                    buckets[n_buckets] = b;
                    n_buckets += 1;
                }
            }
            let sigma_d = (var_d / n_pts as f64).sqrt();
            let span = s_max - s_min;
            let s_mid = 0.5 * (s_min + s_max);

            // Invariant W1: Drivable-Lane Exclusion Zone!
            let d_min = Self::d_wall_min(side, s_mid, frame, road, model_pose, ego);
            if mean_d.abs() < d_min {
                continue;
            }

            // Check edge backing at s_mid.
            let d_edge_mid = road
                .filter(|_| edge_std < 1.15)
                .and_then(|r| r.lines)
                .and_then(|m| m.road_edges.get(side))
                .and_then(|line| line_y(line, s_mid.max(0.0)))
                .map(|ym| {
                    let (wx, wy) = model_pose.to_world(s_mid.max(0.0), -ym);
                    let (ex, ey) = ego.to_ego(wx, wy);
                    frame.project(ex, -ey).1
                });
            let edge_backed = d_edge_mid.is_some_and(|de| (mean_d - de).abs() <= 0.90);

            let promoted = if edge_backed {
                n_buckets >= 3 && span >= 6.0 && sigma_d <= 0.35
            } else {
                // Invariant W2: strict unbacked gate (v >= 8 m/s, 4 buckets, >= 10 m, sigma <= 0.30,
                // zero recent vision vehicle boxes or moved vehicles within 1.2 m).
                let has_nearby_vehicle = objects.iter().any(|o| {
                    (o.moved || o.evidence.last_vision_t.is_some_and(|t| now - t <= 2.0))
                        && o.s >= s_min - 2.0
                        && o.s <= s_max + 2.0
                        && (o.d - mean_d).abs() <= 1.2
                });
                speed >= 8.0
                    && n_buckets >= 4
                    && span >= 10.0
                    && sigma_d <= 0.30
                    && !has_nearby_vehicle
            };

            if promoted {
                let start_bin = Self::bin_index(s_min).unwrap_or(0);
                let end_bin = Self::bin_index(s_max).unwrap_or(WALL_BINS - 1);
                for idx in start_bin..=end_bin {
                    let s_c = Self::bin_center_s(idx);
                    let bin_d_min = Self::d_wall_min(side, s_c, frame, road, model_pose, ego);
                    if mean_d.abs() < bin_d_min {
                        continue;
                    }
                    let bin = &mut self.sides[side][idx];
                    if bin.log_odds <= 0.0 && bin.d_wall == 0.0 {
                        bin.d_wall = mean_d;
                        bin.d_var = (sigma_d * sigma_d).max(0.08);
                    } else {
                        bin.d_wall += 0.30 * (mean_d - bin.d_wall);
                        bin.d_var = (0.7 * bin.d_var + 0.3 * sigma_d * sigma_d).max(0.05);
                    }
                    let boost = if edge_backed { 1.1 } else { 1.0 };
                    bin.log_odds = (bin.log_odds + boost).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                    bin.static_posts = bin.static_posts.saturating_add(1);
                    bin.edge_backed |= edge_backed;
                    refreshed[side][idx] = true;
                }
            }
        }

        // 4. Invariant W3: Vehicle Punch-Through erosion.
        for o in objects {
            let is_real_vehicle = (o.moved && o.verified_travel >= 1.5)
                || o.evidence
                    .last_vision_t
                    .is_some_and(|t| now - t <= 0.5 && o.vision_hits > 0);
            if !is_real_vehicle || o.d.abs() < 0.8 {
                continue;
            }
            let side = usize::from(o.d > 0.0);
            if let Some(idx) = Self::bin_index(o.s) {
                let bin = &mut self.sides[side][idx];
                if bin.d_wall.abs() > 0.5 && (o.d - bin.d_wall).abs() <= 0.80 {
                    bin.log_odds = (bin.log_odds - 2.0).clamp(LOG_ODDS_MIN, LOG_ODDS_MAX);
                    refreshed[side][idx] = false;
                }
            }
        }

        // 5. Asymmetric time decay (tunnel persistence vs rapid-change fast clearance).
        if dt > 0.0 {
            for side in 0..2 {
                for idx in 0..WALL_BINS {
                    let bin = &mut self.sides[side][idx];
                    if bin.log_odds <= 0.0 {
                        bin.log_odds *= (-dt / TAU_WALL_BASE_S).exp();
                        continue;
                    }
                    if refreshed[side][idx] {
                        if stable_tunnel && bin.log_odds >= WALL_CONFIRM_LOG_ODDS {
                            bin.log_odds = bin.log_odds.max(1.8);
                        }
                        continue;
                    }
                    let s_c = Self::bin_center_s(idx);
                    let tau = if rapid_uncertain && s_c > frame.s_valid() {
                        TAU_WALL_RAPID_S
                    } else {
                        TAU_WALL_BASE_S
                    };
                    bin.log_odds *= (-dt / tau).exp();
                    if bin.log_odds < 0.05 {
                        bin.static_posts = 0;
                    }
                }
            }
        }
    }

    /// Rule B1: absorb static radar return lying directly on a confirmed wall (`|d - d_wall| <= 0.55 m`)
    /// when there is no vision vehicle box supporting it.
    pub(super) fn absorbs_static_clutter(
        &self,
        s: f64,
        d: f64,
        is_static: bool,
        has_vehicle_box: bool,
    ) -> bool {
        if !is_static || has_vehicle_box || d.abs() < 0.8 {
            return false;
        }
        let side = usize::from(d > 0.0);
        let Some(idx) = Self::bin_index(s) else {
            return false;
        };
        let bin = &self.sides[side][idx];
        bin.confirmed() && (d - bin.d_wall).abs() <= 0.55
    }

    /// Rule B2: reject unconfirmed-by-vision track beyond a confirmed wall (`|d| > |d_wall| + 0.35 m`)
    /// OR mirror-reflection ghost (`d_mirror = 2 * d_wall - d_veh`) of an interior confirmed vehicle.
    pub(super) fn rejects_beyond_or_mirror(
        &self,
        s: f64,
        d: f64,
        v_s: f64,
        has_vehicle_box: bool,
        objects: &[TrackedObject],
    ) -> bool {
        if d.abs() < 0.8 {
            return false;
        }
        let side = usize::from(d > 0.0);
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let Some(idx) = Self::bin_index(s) else {
            return false;
        };
        let bin = &self.sides[side][idx];
        if !bin.confirmed() {
            return false;
        }
        // Rule B2b: mirror reflection ghost of an interior vehicle (even if moving!).
        if Self::matches_mirror_of_interior(s, d, v_s, bin.d_wall, side, objects) {
            return true;
        }
        // Rule B2a: beyond-wall track without vision box.
        !has_vehicle_box && d * sign > bin.d_wall * sign + 0.35
    }

    fn matches_mirror_of_interior(
        s: f64,
        d: f64,
        v_s: f64,
        d_wall: f64,
        side: usize,
        objects: &[TrackedObject],
    ) -> bool {
        let sign = if side == 0 { -1.0 } else { 1.0 };
        // Only consider points outside the wall (on the mirror side).
        if d * sign <= d_wall * sign {
            return false;
        }
        objects.iter().any(|v| {
            v.existence_log_odds >= 0.5
                && v.d * sign < d_wall * sign - 0.3
                && (s - v.s).abs() <= 4.5
                && (v_s - v.v_s).abs() <= 3.0
                && (d - (2.0 * d_wall - v.d)).abs() <= 1.2
        })
    }

    /// Diagnostic helper: returns true if any confirmed wall bin lies strictly inside the adjacent
    /// drivable lane (used in tests and replay verification).
    #[cfg(test)]
    pub(super) fn has_wall_at(&self, side: usize, s: f64) -> Option<f64> {
        let idx = Self::bin_index(s)?;
        let bin = &self.sides[side][idx];
        bin.confirmed().then_some(bin.d_wall)
    }
}
