//! Unified Longitudinal Control Engine (Phase 1: Lead Following, Approach, Stop, Restart).
//!
//! Modeled after the Map Engine (`ccnc_mapd`), all longitudinal situation sources emit a
//! standardized `LongitudinalDemand` instead of directly mutating MPC weights or gap margins.
//! A single continuous pipeline then computes:
//!   Stage 1: `LongitudinalDemand` — normalized inputs from cruise, leads, stop line, and settings.
//!   Stage 2: `UnifiedEnvelope`    — one invariant physical safety wall `D_safe` (raw observed
//!                                   distance, never weakened by comfort relief) + one continuous
//!                                   desired gap `D_des` shared identically with display & clearance.
//!   Stage 3: `UnifiedCostField`   — one continuous urgency `U in [0, 1]` (closing/braking risk
//!                                   only, never firing at calm standstill) and gap-excess recovery
//!                                   `R_open in [0, 1]` producing one coherent MPC weight set
//!                                   (no `StopGapWeight 20x * Approach 5x = 500`, no `stop_speed_weight 200`,
//!                                   no symmetric `LeadJerk 5x` paralysis).
//!   Stage 4: Single-horizon 13-node acados MPC solve (zero post-solve rollback retries).

use super::{
    safety_gap::SafetyGap,
    trajectory::{safe_distance, stopped_equivalence},
    PlannerMode, TIMES,
};
use crate::{lead::Lead, standstill_planning::low_speed_lead_creep_suppress};
use openpilot_control_policy::math::smoothstep;

/// Stage 1: Common demand schema for one lead slot.
#[derive(Clone, Copy)]
pub(super) struct LeadDemand<'a> {
    pub lead: &'a Lead,
    pub track_frames: u64,
    pub trajectory: &'a [[f64; 2]; 13],
    pub speed0: f64,
}

/// Stage 1: Unified demand bundle passed into the engine.
pub(super) struct LongitudinalDemand<'a> {
    pub mode: PlannerMode,
    pub ego_speed: f64,
    pub measured_accel: f64,
    pub following: f64,
    pub brake: f64,
    pub stop: f64,
    pub safe: Option<SafetyGap>,
    pub safety_response: bool,
    pub lead_tuning_enabled: bool,
    pub leads: [LeadDemand<'a>; 2],
    pub predicted_speed: [f64; 13],
    pub previous_x: &'a [[f64; 3]; 13],
    pub danger_factor: f64,
    pub emergency: bool,
    pub predecel: bool,
    pub reset: bool,
    pub lane_change_active: bool,
    pub curve_tracking: f64,
    pub following_jerk_factor: f64,
}

/// Horizon binding summary passed from obstacle selection to Stage 3 cost synthesis.
#[derive(Clone, Copy, Debug)]
pub(super) struct BindingContext {
    /// Active lead binding at node 0 (`Some(0)` or `Some(1)`), or `None` if cruise/stop-line binds.
    pub node0_lead: Option<usize>,
    /// Continuous dominance weights in `[0, 1]` for `[lead0, lead1]` at horizon end node 12.
    /// Smoothly blends both non-lead margin and lead0/lead1 rank swaps (sum <= 1.0).
    pub end_lead_weights: [f64; 2],
}

/// Compute continuous `[lead0, lead1]` dominance weights at horizon end node 12.
/// Avoids any step discontinuity when `lead0` and `lead1` swap rank or yield to cruise/stop-line.
pub(super) fn compute_end_lead_weights(
    lead_targets: [f64; 2],
    active: [bool; 2],
    other_min: f64,
) -> [f64; 2] {
    let valid0 = active[0] && lead_targets[0].is_finite();
    let valid1 = active[1] && lead_targets[1].is_finite();
    let (lead_min, share0) = match (valid0, valid1) {
        (true, true) => (
            lead_targets[0].min(lead_targets[1]),
            smoothstep(((lead_targets[1] - lead_targets[0]) + 1.0) / 2.0),
        ),
        (true, false) => (lead_targets[0], 1.0),
        (false, true) => (lead_targets[1], 0.0),
        (false, false) => return [0.0, 0.0],
    };
    let w_any_lead = if other_min.is_finite() {
        smoothstep((other_min - lead_min) / 2.0)
    } else {
        1.0
    };
    [w_any_lead * share0, w_any_lead * (1.0 - share0)]
}

/// Stage 2: Unified safety wall + continuous desired gap for all 13 horizon nodes and 2 lead slots.
pub(super) struct UnifiedEnvelope {
    pub per_lead: [Option<SafetyGap>; 2],
    pub lead_following: f64,
    pub base_desired: [f64; 2],
    pub comfort_margins: [[f64; 2]; 13],
    /// Minimum 0..=6 (0..2.5 s) physical danger margin across active leads using RAW observed `d_rel`.
    pub min_raw_danger_margin: f64,
    /// Per-lead minimum 0..=6 raw danger margin (used for closing/braking urgency gating).
    pub per_lead_raw_margin: [f64; 2],
}

/// Stage 3: Single coherent MPC cost set derived from one continuous urgency field.
#[derive(Clone, Copy, Debug)]
pub(super) struct UnifiedCosts {
    pub obstacle_cost_factor: f64,
    pub change_cost_factor: f64,
    pub jerk_factor: f64,
    pub jerk_cost_factor: f64,
    pub stop_speed_weight: f64,
    #[cfg_attr(not(test), allow(dead_code))]
    pub urgency: f64,
    pub recovery_open: f64,
}

/// Raw unclipped lead position at horizon node `node`: uses observed `lead.d_rel` plus the
/// relative displacement `traj[node][0] - traj[0][0]`, so solver clipping never masks a close lead.
#[inline]
pub(super) fn raw_lead_position(lead: &Lead, trajectory: &[[f64; 2]; 13], node: usize) -> f64 {
    lead.d_rel + (trajectory[node][0] - trajectory[0][0])
}

/// Check whether all physical kinematics of an active lead are finite.
#[inline]
pub(super) fn lead_kinematics_finite(lead: &Lead) -> bool {
    [
        lead.d_rel,
        lead.v_lead,
        lead.v_rel,
        lead.a_lead_k,
        lead.a_lead_tau,
    ]
    .into_iter()
    .all(f64::is_finite)
}

/// Stage 2: Compute the invariant physical safety wall (from raw observed distance) and single
/// continuous desired gap shared identically by MPC, displayed gap, and bump clearance.
pub(super) fn compute_envelope(d: &LongitudinalDemand<'_>) -> UnifiedEnvelope {
    let per_lead: [Option<SafetyGap>; 2] = std::array::from_fn(|idx| {
        d.safe
            .filter(|_| d.leads[idx].lead.valid_for_tuning())
            .map(|gap| {
                if d.safety_response {
                    gap.for_lead(d.ego_speed, d.leads[idx].lead)
                        .with_closing_allowance(d.ego_speed, d.leads[idx].lead, d.stop)
                } else {
                    gap
                }
            })
    });
    let lead_following = if per_lead.iter().any(Option::is_some) {
        d.safe.map_or(d.following, |g| g.following(d.ego_speed))
    } else {
        d.following
    };

    // Single shared desired/comfort formula (identical to `SafetyGap::desired` and `clearance.rs`,
    // retaining `fade_weight` under hard braking and 8->14 m/s closing anticipation).
    let base_desired: [f64; 2] = std::array::from_fn(|idx| {
        let u0 = d.leads[idx].speed0;
        if let Some(gap) = per_lead[idx] {
            gap.desired(d.ego_speed, u0, d.stop)
        } else {
            safe_distance(d.ego_speed, d.following, d.brake, d.stop) - stopped_equivalence(u0)
        }
    });

    let comfort_margins: [[f64; 2]; 13] = std::array::from_fn(|node| {
        let ego = d.predicted_speed[node];
        std::array::from_fn(|idx| {
            let u = d.leads[idx].trajectory[node][1];
            per_lead[idx].map_or(0., |gap| gap.comfort(ego, u))
        })
    });

    // Compute minimum 0..=6 (0..2.5 s) physical danger margin across BOTH active leads using
    // RAW observed `d_rel` (immune to solver distance clipping and CutinCredit/cutout shifts).
    let mut min_raw_danger_margin = f64::INFINITY;
    let mut per_lead_raw_margin = [f64::INFINITY; 2];
    for (idx, lead_gap) in per_lead.iter().enumerate() {
        let lead = d.leads[idx].lead;
        if !lead.status {
            continue;
        }
        if !lead_kinematics_finite(lead) {
            per_lead_raw_margin[idx] = 0.;
            min_raw_danger_margin = 0.;
            continue;
        }
        for (node, time) in TIMES.iter().enumerate() {
            if *time > 3.0 {
                break;
            }
            let (pos, ego) = if node == 0 {
                (0., d.ego_speed)
            } else {
                (d.previous_x[node][0], d.previous_x[node][1].max(0.))
            };
            let lead_pos = raw_lead_position(lead, d.leads[idx].trajectory, node);
            let lead_v = d.leads[idx].trajectory[node][1];
            let (phys_lead, danger_dist) = if let Some(gap) = lead_gap {
                (
                    lead_pos + gap.equivalence(lead_v),
                    gap.distance(ego, d.stop),
                )
            } else {
                (
                    lead_pos + stopped_equivalence(lead_v),
                    d.danger_factor * safe_distance(ego, d.following, d.brake, d.stop),
                )
            };
            let margin = phys_lead - pos - danger_dist;
            if margin.is_finite() {
                per_lead_raw_margin[idx] = per_lead_raw_margin[idx].min(margin);
                min_raw_danger_margin = min_raw_danger_margin.min(margin);
            } else {
                per_lead_raw_margin[idx] = 0.;
                min_raw_danger_margin = 0.;
            }
        }
    }

    UnifiedEnvelope {
        per_lead,
        lead_following,
        base_desired,
        comfort_margins,
        min_raw_danger_margin,
        per_lead_raw_margin,
    }
}

/// Stage 3: Compute one coherent set of MPC weights from a single continuous urgency field.
///
/// Key structural properties:
/// - `stop_speed_weight` uses a gentle continuous ultra-low-speed settling ramp (`0 -> 45` below
///   `1.8 m/s`, never a `200` step cliff), eliminating the pre-stop 2nd deceleration hump while
///   guaranteeing clean stop completion (`vend <= 0.1 m/s`).
/// - Obstacle weight scales smoothly `1x -> 4x` (`W_obs = 5 -> 20`) blended continuously across
///   both leads via `end_lead_weights` (never stacking `20x * 5x = 100x`).
/// - Urgency `U in [0, 1]` gates margin risk by actual closing/moving/braking state so calm
///   standstill (`v = 0, v_rel >= 0, a_lead >= 0`) has `U = 0`, preventing symmetric launch spikes.
/// - All transitions (`track_frames`, secondary lead calm, lead0/lead1 end & `node0=None` swaps)
///   are continuous smoothsteps.
pub(super) fn compute_costs(
    d: &LongitudinalDemand<'_>,
    env: &UnifiedEnvelope,
    binding: BindingContext,
) -> UnifiedCosts {
    if d.mode != PlannerMode::Acc || d.reset {
        return UnifiedCosts {
            obstacle_cost_factor: d.curve_tracking,
            change_cost_factor: 1.,
            jerk_factor: d.following_jerk_factor,
            jerk_cost_factor: 1.,
            stop_speed_weight: 0.,
            urgency: 0.,
            recovery_open: 0.,
        };
    }

    // 0. Horizon-end obstacle weight (`1x -> 4x`, `W_obs = 5 -> 20`) and continuous ultra-low-speed
    //    stop-completion weight (`0 -> 45`, smoothstepped without a 200 cliff). Both blend smoothly
    //    across `lead0` and `lead1` via `end_lead_weights` (RC-1, RC-4) and remain active on
    //    non-HDA1 / sample-loss ticks whenever `lead_tuning_enabled` holds (RC-2).
    let mut stop_obs_extra = 0.0_f64;
    let mut stop_speed_weight = 0.0_f64;
    if d.lead_tuning_enabled {
        let slow_ego = 1.0 - smoothstep((d.ego_speed - 2.0) / 6.0);
        let settle_ego = 1.0 - smoothstep((d.ego_speed - 0.3) / 1.5);
        for (idx, w) in binding.end_lead_weights.into_iter().enumerate() {
            if w <= 0.0 {
                continue;
            }
            let lead = d.leads[idx].lead;
            let end_speed = d.leads[idx].trajectory[12][1];
            if !lead.status || !end_speed.is_finite() || !lead.d_rel.is_finite() {
                continue;
            }
            let slow_lead_obs = 1.0 - smoothstep((end_speed.max(0.) - 0.5) / 2.0);
            stop_obs_extra += 3.0 * slow_ego * slow_lead_obs * w;
            let slow_lead_stop = 1.0 - smoothstep((end_speed.max(0.) - 0.10) / 0.50);
            let near_stop = 1.0 - smoothstep((lead.d_rel - d.stop - 0.5) / 3.5);
            stop_speed_weight += 45.0 * settle_ego * slow_lead_stop * near_stop * w;
        }
    }
    let obstacle_cost_factor = (1.0 + stop_obs_extra) * d.curve_tracking;

    // Non-HDA1 or sample-loss fallback: preserve continuous stop settling without HDA1-only tuning.
    if !d.safety_response {
        return UnifiedCosts {
            obstacle_cost_factor,
            change_cost_factor: 1.0,
            jerk_factor: d.following_jerk_factor,
            jerk_cost_factor: 1.0,
            stop_speed_weight,
            urgency: 0.,
            recovery_open: 0.,
        };
    }

    // 1. Single continuous urgency U in [0, 1] across BOTH active leads.
    //    Margin risk is gated by moving/closing/braking so calm standstill never triggers U = 1.
    let mut u_margin = 0.0_f64;
    let mut u_brake = 0.0_f64;
    let mut u_jerk = 0.0_f64;
    let mut u_tight = 0.0_f64;
    let mut any_invalid = false;
    for (idx, item) in d.leads.iter().enumerate() {
        let lead = item.lead;
        if !lead.status {
            continue;
        }
        if !lead_kinematics_finite(lead) {
            any_invalid = true;
            continue;
        }
        let risk_gate = smoothstep((d.ego_speed - 1.5) / 2.5)
            .max(smoothstep((-lead.v_rel - 0.10) / 0.40))
            .max(smoothstep((-lead.a_lead_k - 0.40) / 0.60));
        if env.per_lead_raw_margin[idx].is_finite() {
            let m_urg = (1.0 - smoothstep((env.per_lead_raw_margin[idx] - 2.0) / 8.0)) * risk_gate;
            u_margin = u_margin.max(m_urg);
        }
        u_brake = u_brake.max(smoothstep((-lead.a_lead_k - 0.30) / 1.30));
        if lead.j_lead.is_finite() {
            let j_term = smoothstep((-lead.j_lead - 0.75) / 1.5)
                * smoothstep((-lead.a_lead_k - 0.25) / 0.85)
                * smoothstep((1.0 - lead.v_rel) / 1.2);
            u_jerk = u_jerk.max(j_term);
        }
        if d.measured_accel.is_finite() {
            let rel_a = smoothstep((d.measured_accel.clamp(-3., 3.) - lead.a_lead_k - 0.6) / 0.8)
                * smoothstep((1.0 - lead.v_rel) / 0.8)
                * smoothstep((-lead.a_lead_k - 0.1) / 0.9);
            u_brake = u_brake.max(rel_a);
        }
        let tight = smoothstep((d.stop + 0.62 * d.ego_speed - lead.d_rel) / 2.0)
            * smoothstep((d.ego_speed - 3.0) / 4.0)
            * smoothstep((0.8 - lead.v_rel) / 0.8);
        u_tight = u_tight.max(0.9 * tight);
    }

    let u_emerg = if d.emergency || d.predecel || any_invalid {
        1.0
    } else {
        0.0
    };
    let urgency = u_margin
        .max(u_brake)
        .max(u_jerk)
        .max(u_tight)
        .max(u_emerg)
        .clamp(0., 1.);

    // 2. Single optimal continuous opening/departure factor `R_open in [0, 1]` (no legacy 0..=5
    //    option branching; owner directive: one unified optimal default behavior).
    //    When `node0_lead` is `None`, blend continuously across `end_lead_weights` so a tie swap
    //    between `lead0` and `lead1` never jumps `change_cost_factor` or `jerk_factor` (RC-4).
    let primary_weights: [f64; 2] = match binding.node0_lead {
        Some(0) => [1.0, 0.0],
        Some(1) => [0.0, 1.0],
        _ => {
            let sum = binding.end_lead_weights[0] + binding.end_lead_weights[1];
            if sum > 1.0 {
                [
                    binding.end_lead_weights[0] / sum,
                    binding.end_lead_weights[1] / sum,
                ]
            } else {
                binding.end_lead_weights
            }
        }
    };
    let all_leads_calm = d.leads.iter().fold(1.0_f64, |acc, l| {
        if !l.lead.status {
            return acc;
        }
        if !lead_kinematics_finite(l.lead) {
            return 0.0;
        }
        let w_a = smoothstep((l.lead.a_lead_k + 0.35) / 0.25);
        let w_v = smoothstep((l.lead.v_rel + 0.90) / 0.30);
        acc * w_a * w_v
    });
    let mut recovery_open = 0.0_f64;
    let mut depart_open = 0.0_f64;
    let mut launch_smooth = 0.0_f64;
    for (idx, w) in primary_weights.into_iter().enumerate() {
        if w <= 0.0 {
            continue;
        }
        let lead = d.leads[idx].lead;
        if !lead.status || !lead_kinematics_finite(lead) {
            continue;
        }
        if d.lead_tuning_enabled
            && lead.radar
            && lead.radar_track_id >= 0
            && !d.lane_change_active
            && env.min_raw_danger_margin.is_finite()
        {
            let w_track = smoothstep((d.leads[idx].track_frames as f64 - 1.0) / 3.0);
            let steady_ref = d.stop + env.lead_following * d.ego_speed.max(0.);
            let w_moving = smoothstep((d.ego_speed - 5.5) / 2.5);
            let w_excess = smoothstep((lead.d_rel - steady_ref - 1.5) / 4.0);
            let w_safe = smoothstep((env.min_raw_danger_margin - 5.0) / 7.0) * (1.0 - urgency);
            let w_not_closing = smoothstep((lead.v_rel + 0.5) / 0.7);
            let w_lead_ok = smoothstep((lead.a_lead_k + 0.20) / 0.35);
            let moving_open = (w_track
                * w_moving
                * w_excess
                * w_safe
                * w_not_closing
                * w_lead_ok
                * all_leads_calm)
                .clamp(0., 1.);

            let creep = low_speed_lead_creep_suppress(
                d.ego_speed,
                lead.d_rel,
                lead.v_lead,
                lead.a_lead_k,
                d.stop,
            );
            let eff_a_lead = lead.a_lead_k * (1.0 - creep);
            let steady_lead = if lead.j_lead.is_finite() {
                1.0 - smoothstep((lead.j_lead.abs() - 1.8) / 1.8)
            } else {
                0.0
            };
            let w_accel = smoothstep((eff_a_lead - 0.15) / 0.35);
            let w_vrel = smoothstep((lead.v_rel - 0.35) / 0.65);
            let w_gap = smoothstep((lead.d_rel - d.stop - 0.90) / 1.80);
            let w_dep_safe = (1.0 - urgency) * all_leads_calm * steady_lead;
            let depart = (w_track * w_accel * w_vrel * w_gap * w_dep_safe).clamp(0., 1.);
            recovery_open += w * moving_open.max(depart);
            depart_open += w * depart;
        }
        let slow_ego = 1.0 - smoothstep((d.ego_speed - 0.2) / 2.8);
        let pulling_away = smoothstep((lead.v_lead - d.ego_speed + 0.15) / 0.55)
            * smoothstep((lead.a_lead_k + 0.3) / 0.6);
        let steady_lead = if lead.j_lead.is_finite() {
            1.0 - smoothstep((lead.j_lead.abs() - 1.5) / 1.5)
        } else {
            0.0
        };
        let clear_depart = smoothstep((lead.v_lead - 0.6) / 1.1)
            * smoothstep((lead.d_rel - d.stop - 0.5) / 1.6)
            * steady_lead;
        let base_dep = 3.2 * (1.0 - 0.72 * clear_depart);
        launch_smooth += w * base_dep * slow_ego * pulling_away * (1.0 - urgency);
    }
    recovery_open = recovery_open.clamp(0., 1.);
    depart_open = depart_open.clamp(0., 1.);

    // 3. Single continuous change-cost and jerk weights.
    let calm_margin = if env.min_raw_danger_margin.is_finite() {
        smoothstep((env.min_raw_danger_margin - 5.0) / 10.0)
    } else {
        0.0
    };
    let moving_calm = smoothstep((d.ego_speed - 1.5) / 3.5);
    let closing_fast = d.leads.iter().fold(0.0_f64, |acc, l| {
        if l.lead.status && l.lead.v_rel.is_finite() {
            acc.max(smoothstep((-l.lead.v_rel - 3.0) / 4.0))
        } else {
            acc
        }
    });
    let calm =
        calm_margin * moving_calm * (1.0 - urgency) * (1.0 - recovery_open) * (1.0 - closing_fast);

    let open_change = (1.0 - 0.55 * depart_open).min(1.0 - 0.65 * recovery_open);
    let change_cost_factor = ((1.0 - 0.86 * urgency) * open_change).clamp(0.08, 1.0);
    let jerk_factor =
        d.following_jerk_factor * (1.0 - 0.40 * urgency) * (1.0 + 2.2 * calm + launch_smooth);
    let jerk_cost_factor = (1.0 - 0.40 * depart_open).clamp(0.40, 1.0);

    UnifiedCosts {
        obstacle_cost_factor,
        change_cost_factor,
        jerk_factor,
        jerk_cost_factor,
        stop_speed_weight,
        urgency,
        recovery_open,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_demand<'a>(
        ego_speed: f64,
        lead0: &'a Lead,
        lead1: &'a Lead,
        traj0: &'a [[f64; 2]; 13],
        traj1: &'a [[f64; 2]; 13],
        prev_x: &'a [[f64; 3]; 13],
        safe: Option<SafetyGap>,
    ) -> LongitudinalDemand<'a> {
        LongitudinalDemand {
            mode: PlannerMode::Acc,
            ego_speed,
            measured_accel: 0.,
            following: 1.1,
            brake: 2.4,
            stop: 3.5,
            safe,
            safety_response: safe.is_some(),
            lead_tuning_enabled: true,
            leads: [
                LeadDemand {
                    lead: lead0,
                    track_frames: 20,
                    trajectory: traj0,
                    speed0: lead0.v_lead.max(0.),
                },
                LeadDemand {
                    lead: lead1,
                    track_frames: 20,
                    trajectory: traj1,
                    speed0: lead1.v_lead.max(0.),
                },
            ],
            predicted_speed: [ego_speed; 13],
            previous_x: prev_x,
            danger_factor: 0.8,
            emergency: false,
            predecel: false,
            reset: false,
            lane_change_active: false,
            curve_tracking: 1.,
            following_jerk_factor: 1.,
        }
    }

    #[test]
    fn urgency_fires_under_hard_braking_and_never_uses_stop_speed_wall() {
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 10,
            d_rel: 12.,
            v_lead: 8.,
            v_rel: -2.,
            a_lead_k: -2.5,
            j_lead: -2.0,
            a_lead_tau: 0.5,
            ..Lead::default()
        };
        let lead1 = Lead::default();
        let traj0 = [[12., 8.]; 13];
        let traj1 = [[50., 20.]; 13];
        let prev_x = [[0., 10., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(10.);
        let d = make_demand(10., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        let costs = compute_costs(
            &d,
            &env,
            BindingContext {
                node0_lead: Some(0),
                end_lead_weights: [1., 0.],
            },
        );
        assert_eq!(costs.stop_speed_weight, 0.0);
        assert!(costs.urgency > 0.9, "urgency={}", costs.urgency);
        assert!(costs.change_cost_factor < 0.25);
        assert_eq!(costs.recovery_open, 0.0);
    }

    #[test]
    fn calm_standstill_has_zero_urgency_and_preserves_launch_damping() {
        // RT-8: both vehicles stopped at stop+1m must NOT trigger urgency=1.0.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 5,
            d_rel: 4.5,
            v_lead: 0.2,
            v_rel: 0.2,
            a_lead_k: 0.1,
            j_lead: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead::default();
        let traj0 = [[4.5, 0.2]; 13];
        let traj1 = [[50., 10.]; 13];
        let prev_x = [[0., 0., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(0.);
        let d = make_demand(0., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        let costs = compute_costs(
            &d,
            &env,
            BindingContext {
                node0_lead: Some(0),
                end_lead_weights: [1., 0.],
            },
        );
        assert_eq!(costs.urgency, 0.0);
        assert_eq!(costs.change_cost_factor, 1.0);
        assert!(costs.jerk_factor > 1.5, "launch_smooth should stay active");
    }

    #[test]
    fn raw_distance_detects_close_lead_even_when_solver_trajectory_clips_up() {
        // RT-4: ego=8 m/s, stopped lead at raw d_rel=2 m -> solver clips traj[0][0] to 4 m.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: 2.0,
            v_lead: 0.0,
            v_rel: -8.0,
            a_lead_k: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead::default();
        let traj0 = [[4.0, 0.0]; 13]; // simulated solver-clipped trajectory
        let traj1 = [[50., 18.]; 13];
        let prev_x = [[0., 8., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(8.);
        let d = make_demand(8., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        assert!(
            env.min_raw_danger_margin < -10.0,
            "raw margin must reflect 2m, got {}",
            env.min_raw_danger_margin
        );
        assert_eq!(raw_lead_position(&lead0, &traj0, 0), 2.0);
    }

    #[test]
    fn end_lead_selection_uses_horizon_end_lead1_when_order_reverses() {
        // RT-5: node0 binds fast lead0 (10 m/s), node12 binds stopped lead1 (0 m/s).
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 15.,
            v_lead: 10.,
            v_rel: 6.,
            a_lead_k: 0.5,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead {
            status: true,
            radar: true,
            radar_track_id: 2,
            d_rel: 25.,
            v_lead: 0.,
            v_rel: -4.,
            a_lead_k: 0.,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let traj0 = [[15., 10.]; 13];
        let traj1 = [[25., 0.]; 13];
        let prev_x = [[0., 4., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(4.);
        let d = make_demand(4., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        let costs_l1 = compute_costs(
            &d,
            &env,
            BindingContext {
                node0_lead: Some(0),
                end_lead_weights: [0., 1.],
            },
        );
        let costs_cruise = compute_costs(
            &d,
            &env,
            BindingContext {
                node0_lead: None,
                end_lead_weights: [0., 1.],
            },
        );
        assert!(
            costs_l1.obstacle_cost_factor > 2.5,
            "stopped lead1 at horizon end must raise obstacle weight, got {}",
            costs_l1.obstacle_cost_factor
        );
        assert!(costs_cruise.obstacle_cost_factor > 2.5);
    }

    #[test]
    fn response_disabled_or_nan_lead_kinematics_are_handled_safely() {
        // RT-7 & RT-9: response_enabled=false blocks recovery_open; NaN v_lead/tau triggers urgency=1.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 9,
            d_rel: 40.,
            v_lead: 12.,
            v_rel: 0.,
            a_lead_k: 0.,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead::default();
        let traj0 = [[40., 12.]; 13];
        let traj1 = [[90., 22.]; 13];
        let prev_x = [[0., 12., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(12.);
        let mut d = make_demand(12., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        d.lead_tuning_enabled = false;
        let env = compute_envelope(&d);
        let c_off = compute_costs(
            &d,
            &env,
            BindingContext {
                node0_lead: Some(0),
                end_lead_weights: [1., 0.],
            },
        );
        assert_eq!(c_off.recovery_open, 0.0);

        // NaN tau must trigger urgency=1.0
        let bad_lead = Lead {
            a_lead_tau: f64::NAN,
            ..lead0
        };
        let d_bad = make_demand(12., &bad_lead, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env_bad = compute_envelope(&d_bad);
        let c_bad = compute_costs(
            &d_bad,
            &env_bad,
            BindingContext {
                node0_lead: Some(0),
                end_lead_weights: [1., 0.],
            },
        );
        assert_eq!(c_bad.urgency, 1.0);
        assert_eq!(c_bad.recovery_open, 0.0);
    }

    #[test]
    fn cost_transitions_are_continuous_across_track_age_and_secondary_lead_accel() {
        // RT-13: no jump at track_frames 2->3 or secondary lead a_lead_k -0.26 -> -0.24.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 3,
            d_rel: 38.,
            v_lead: 12.,
            v_rel: 0.,
            a_lead_k: 0.,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let traj0 = [[38., 12.]; 13];
        let traj1 = [[55., 12.]; 13];
        let prev_x = [[0., 12., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(12.);
        let bc = BindingContext {
            node0_lead: Some(0),
            end_lead_weights: [1., 0.],
        };
        let mut prev_r = 0.;
        for frames in 1..=5 {
            let lead1 = Lead::default();
            let mut d = make_demand(12., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
            d.leads[0].track_frames = frames;
            let env = compute_envelope(&d);
            let r = compute_costs(&d, &env, bc).recovery_open;
            assert!(r >= prev_r - 1e-12);
            prev_r = r;
        }
        let eval_l1 = |a_l1: f64| {
            let lead1 = Lead {
                status: true,
                radar: true,
                radar_track_id: 4,
                d_rel: 55.,
                v_lead: 12.,
                v_rel: 0.,
                a_lead_k: a_l1,
                a_lead_tau: 1.5,
                ..Lead::default()
            };
            let d = make_demand(12., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
            let env = compute_envelope(&d);
            compute_costs(&d, &env, bc).recovery_open
        };
        let r_lo = eval_l1(-0.26);
        let r_hi = eval_l1(-0.24);
        assert!(
            (r_hi - r_lo).abs() < 0.25,
            "smooth across -0.25: {r_lo} -> {r_hi}"
        );
    }

    #[test]
    fn end_lead_rank_swap_is_continuous_and_stop_settling_is_smooth() {
        // RC-1 & RC-4: swapping lead0 (stopped) and lead1 (2.5 m/s) at node 12 must NOT jump W_obs
        // or stop_speed_weight; near-stop settling is smooth and turns off when lead moves away.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 4.2,
            v_lead: 0.0,
            v_rel: -0.4,
            a_lead_k: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead {
            status: true,
            radar: true,
            radar_track_id: 2,
            d_rel: 4.2,
            v_lead: 2.5,
            v_rel: 2.1,
            a_lead_k: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let traj0 = [[4.2, 0.0]; 13];
        let traj1 = [[4.2, 2.5]; 13];
        let prev_x = [[0., 0.4, 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(0.4);
        let d = make_demand(0.4, &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        let eval_at = |t0: f64, t1: f64| {
            let w = compute_end_lead_weights([t0, t1], [true, true], 30.0);
            compute_costs(
                &d,
                &env,
                BindingContext {
                    node0_lead: Some(0),
                    end_lead_weights: w,
                },
            )
        };
        let c_lo = eval_at(9.999, 10.001);
        let c_hi = eval_at(10.001, 9.999);
        assert!(
            (c_hi.obstacle_cost_factor - c_lo.obstacle_cost_factor).abs() < 0.02,
            "obstacle weight must be continuous across lead swap: {} vs {}",
            c_lo.obstacle_cost_factor,
            c_hi.obstacle_cost_factor
        );
        assert!(
            (c_hi.stop_speed_weight - c_lo.stop_speed_weight).abs() < 0.2,
            "stop_speed_weight must be continuous across lead swap: {} vs {}",
            c_lo.stop_speed_weight,
            c_hi.stop_speed_weight
        );
        let c_stopped = eval_at(8.0, 15.0);
        assert!(
            c_stopped.stop_speed_weight > 30.0 && c_stopped.stop_speed_weight <= 45.0,
            "gentle stop settling active near stop: {}",
            c_stopped.stop_speed_weight
        );
        let c_moving = eval_at(15.0, 8.0);
        assert_eq!(
            c_moving.stop_speed_weight, 0.0,
            "stop settling off when moving lead dominates"
        );
    }

    #[test]
    fn node0_none_tie_swap_is_continuous_in_change_and_jerk_costs() {
        // RC-4: when node0_lead=None and lead0/lead1 cross a tie at node 12, change_cost_factor,
        // jerk_factor, and jerk_cost_factor must all transition continuously without a jump.
        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 10.0,
            v_lead: 2.5,
            v_rel: 2.0,
            a_lead_k: 1.0,
            j_lead: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead {
            status: true,
            radar: true,
            radar_track_id: 2,
            d_rel: 5.0,
            v_lead: 0.3,
            v_rel: -0.2,
            a_lead_k: 0.0,
            j_lead: 0.0,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let traj0 = [[10.0, 2.5]; 13];
        let traj1 = [[5.0, 0.3]; 13];
        let prev_x = [[0., 0.5, 0.]; 13];
        let safe = SafetyGap::for_personality(0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(0.5);
        let d = make_demand(0.5, &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        let env = compute_envelope(&d);
        let eval_tie = |t0: f64, t1: f64| {
            let w = compute_end_lead_weights([t0, t1], [true, true], 40.0);
            compute_costs(
                &d,
                &env,
                BindingContext {
                    node0_lead: None,
                    end_lead_weights: w,
                },
            )
        };
        let lo = eval_tie(11.999, 12.001);
        let hi = eval_tie(12.001, 11.999);
        assert!(
            (hi.change_cost_factor - lo.change_cost_factor).abs() < 0.02,
            "change_cost_factor jump: {} vs {}",
            lo.change_cost_factor,
            hi.change_cost_factor
        );
        assert!(
            (hi.jerk_factor - lo.jerk_factor).abs() < 0.02,
            "jerk_factor jump: {} vs {}",
            lo.jerk_factor,
            hi.jerk_factor
        );
        assert!(
            (hi.jerk_cost_factor - lo.jerk_cost_factor).abs() < 0.02,
            "jerk_cost_factor jump: {} vs {}",
            lo.jerk_cost_factor,
            hi.jerk_cost_factor
        );
    }

    #[test]
    fn retained_gap_tiers_and_driving_mode_work_independent_of_deprecated_keys() {
        // Owner settings boundary: gap tiers 0..=3 remain strictly monotone and distinct, and
        // driving mode jerk factor propagates cleanly without deprecated LeadDecelGap/lead_response.
        let mut times = [0.0; 4];
        for (tier, slot) in times.iter_mut().enumerate() {
            let gap = SafetyGap::for_personality(tier, 0.05, 2.4, 0., &mut None)
                .unwrap()
                .following_profile(15.0);
            *slot = gap.following(15.0);
        }
        assert!(
            times[0] < times[1] && times[1] < times[2] && times[2] < times[3],
            "gap tiers 1..=4 must stay strictly increasing: {times:?}"
        );

        let lead0 = Lead {
            status: true,
            radar: true,
            radar_track_id: 1,
            d_rel: 25.,
            v_lead: 15.,
            v_rel: 0.,
            a_lead_k: 0.,
            a_lead_tau: 1.5,
            ..Lead::default()
        };
        let lead1 = Lead::default();
        let traj0 = [[25., 15.]; 13];
        let traj1 = [[80., 25.]; 13];
        let prev_x = [[0., 15., 0.]; 13];
        let safe = SafetyGap::for_personality(0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(15.0);
        let mut d_norm = make_demand(15., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        d_norm.following_jerk_factor = 1.0;
        let mut d_fast = make_demand(15., &lead0, &lead1, &traj0, &traj1, &prev_x, Some(safe));
        d_fast.following_jerk_factor = 0.7;
        let env = compute_envelope(&d_norm);
        let bc = BindingContext {
            node0_lead: Some(0),
            end_lead_weights: [1., 0.],
        };
        let c_norm = compute_costs(&d_norm, &env, bc);
        let c_fast = compute_costs(&d_fast, &env, bc);
        assert!(
            c_fast.jerk_factor < c_norm.jerk_factor,
            "driving mode jerk_factor must propagate: fast={} norm={}",
            c_fast.jerk_factor,
            c_norm.jerk_factor
        );
    }
}
