//! Unified Longitudinal Control Engine (Phase 1: Lead Following, Approach, Stop, Restart).
//!
//! Modeled after the Map Engine (`ccnc_mapd`), all longitudinal situation sources emit a
//! standardized `LongitudinalDemand` instead of directly mutating MPC weights or gap margins.
//! A single continuous pipeline then computes:
//!   Stage 1: `LongitudinalDemand` — normalized inputs from cruise, leads, stop line, and driver settings.
//!   Stage 2: `UnifiedEnvelope`    — one invariant physical safety wall `D_safe` + one continuous
//!                                   desired gap `D_des` (no `early_tanh`, no `Approach`, no
//!                                   `gap_recovery`, no `braking_gap` rollback, no `stopping_reaction` cut).
//!   Stage 3: `UnifiedCostField`   — one continuous urgency `U in [0, 1]` and gap-excess recovery
//!                                   `R_open in [0, 1]` producing one coherent MPC weight set
//!                                   (no `StopGapWeight 20x * Approach 5x = 500`, no `stop_speed_weight 200`,
//!                                   no `departure 7x`, no symmetric `LeadJerk 5x` paralysis).
//!   Stage 4: Single-horizon 13-node acados MPC solve.

use super::{
    safety_gap::SafetyGap,
    trajectory::{safe_distance, stopped_equivalence},
    PlannerMode, TIMES,
};
use crate::lead::Lead;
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

/// Stage 2: Unified safety wall + continuous desired gap for all 13 horizon nodes and 2 lead slots.
pub(super) struct UnifiedEnvelope {
    pub per_lead: [Option<SafetyGap>; 2],
    pub lead_following: f64,
    pub base_desired: [f64; 2],
    pub comfort_margins: [[f64; 2]; 13],
    /// Minimum 0..=6 (0..2.5 s) physical danger margin across active leads.
    pub min_danger_margin: f64,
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

/// Stage 2: Compute the invariant physical safety wall and single continuous desired gap.
///
/// Key structural changes vs legacy ZF:
/// - No `early_tanh` 2x boost (eliminates 76 m early braking at 11:59).
/// - No `Approach` separate decel curve or 5x cost multiplier.
/// - No `LeadGapState` (`gap_recovery`) adding extra time headroom on gap opening.
/// - No `LeadComfortState` (`braking_gap`) conditional subtraction or post-solve rollback.
/// - No `stopping_reaction` (-92% R cut) fighting `stop_speed_weight`.
pub(super) fn compute_envelope(d: &LongitudinalDemand<'_>) -> UnifiedEnvelope {
    let per_lead: [Option<SafetyGap>; 2] = std::array::from_fn(|idx| {
        d.safe
            .filter(|_| d.leads[idx].lead.valid_for_tuning())
            .map(|gap| {
                if d.safety_response {
                    gap.for_lead(d.ego_speed, d.leads[idx].lead)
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

    // Single continuous comfort + physics closing margin:
    // - Below highway speed (lead < 16 m/s): pure physics `raw_closing` (eliminates 11:59 76 m early braking).
    // - At highway speed (lead 16 -> 22 m/s): smooth anticipation preserved for high-speed FCW (12:29).
    // - Smooth fade to 0 as ego approaches standstill so stop target converges cleanly to `d.stop`.
    let single_comfort = |gap: SafetyGap, ego: f64, lead_v: f64| -> f64 {
        let ego = ego.max(0.);
        let lead_v = lead_v.max(0.);
        let raw_close = gap.raw_closing(ego, lead_v);
        let hwy_w = smoothstep((lead_v - 16.0) / 6.0);
        let x = 2. * raw_close / 34.;
        let e = (-2. * x).exp();
        let early = 34. * ((1. - e) / (1. + e));
        let close = raw_close + hwy_w * (raw_close.max(early) - raw_close);
        let low_speed_fade = smoothstep((ego - 0.5) / 4.5);
        (gap.comfort_time * ego + close) * low_speed_fade
    };

    let base_desired: [f64; 2] = std::array::from_fn(|idx| {
        let u0 = d.leads[idx].speed0;
        if let Some(gap) = per_lead[idx] {
            gap.distance(d.ego_speed, d.stop) - gap.equivalence(u0)
                + single_comfort(gap, d.ego_speed, u0)
        } else {
            safe_distance(d.ego_speed, d.following, d.brake, d.stop) - stopped_equivalence(u0)
        }
    });

    let comfort_margins: [[f64; 2]; 13] = std::array::from_fn(|node| {
        let ego = d.predicted_speed[node];
        std::array::from_fn(|idx| {
            let u = d.leads[idx].trajectory[node][1];
            per_lead[idx].map_or(0., |gap| single_comfort(gap, ego, u))
        })
    });

    // Compute minimum 0..=6 (0..2.5 s) physical danger margin across BOTH active leads.
    let mut min_danger_margin = f64::INFINITY;
    for (idx, lead_gap) in per_lead.iter().enumerate() {
        let lead = d.leads[idx].lead;
        if !lead.status {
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
            let lead_pos = d.leads[idx].trajectory[node][0];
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
                min_danger_margin = min_danger_margin.min(margin);
            } else {
                min_danger_margin = 0.;
            }
        }
    }

    UnifiedEnvelope {
        per_lead,
        lead_following,
        base_desired,
        comfort_margins,
        min_danger_margin,
    }
}

/// Stage 3: Compute one coherent set of MPC weights from a single continuous urgency field.
///
/// Key structural changes vs legacy ZF:
/// - Replaces `StopGapWeight (20x) * Approach (5x) = 500x` with a single gentle low-speed
///   obstacle weight `1x -> 3.5x` (`W_obs = 5 -> 17.5`).
/// - Removes `stop_speed_weight (0 -> 58 -> 200)` completely (`0.0`), eliminating the 2nd decel hump.
/// - Removes `departure (7x jerk)` paralysis on restart while keeping gentle low-speed smoothness.
/// - Replaces symmetric `LeadJerk (5x)` with directional calm: smooths closing/steady following
///   (`1x -> 3.0x`) when safe, but stays at `1.0x` when recovering an oversized gap (`d_rel > D_des`)
///   or departing from standstill.
pub(super) fn compute_costs(
    d: &LongitudinalDemand<'_>,
    env: &UnifiedEnvelope,
    selected_lead: usize,
    lead_binds_end: bool,
) -> UnifiedCosts {
    if d.mode != PlannerMode::Acc || d.reset || !d.safety_response {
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

    // 1. Single continuous urgency U in [0, 1] across BOTH active leads.
    let mut u_brake = 0.0_f64;
    let mut u_jerk = 0.0_f64;
    let mut u_tight = 0.0_f64;
    let mut any_invalid = false;
    for idx in 0..2 {
        let lead = d.leads[idx].lead;
        if !lead.status {
            continue;
        }
        if !lead.a_lead_k.is_finite() || !lead.d_rel.is_finite() || !lead.v_rel.is_finite() {
            any_invalid = true;
            continue;
        }
        u_brake = u_brake.max(smoothstep((-lead.a_lead_k - 0.75) / 1.75));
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

    let u_margin = if env.min_danger_margin.is_finite() {
        1.0 - smoothstep((env.min_danger_margin - 2.0) / 8.0)
    } else {
        0.0
    };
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

    // 2. Single continuous gap-excess recovery factor R_open in [0, 1].
    // Active ONLY when safe (urgency low, ample 0..2.5s margin across both leads, lead not braking,
    // not closing fast) AND actual gap clearly exceeds steady desired gap.
    let lead = d.leads[selected_lead].lead;
    let steady_ref = d.stop + env.lead_following * d.ego_speed.max(0.);
    let all_leads_calm = d.leads.iter().all(|l| {
        !l.lead.status
            || (l.lead.a_lead_k.is_finite()
                && l.lead.a_lead_k > -0.25
                && l.lead.v_rel.is_finite()
                && l.lead.v_rel > -0.8)
    });
    let recovery_open = if lead.status
        && lead.radar
        && lead.radar_track_id >= 0
        && d.leads[selected_lead].track_frames >= 3
        && !d.lane_change_active
        && all_leads_calm
        && env.min_danger_margin.is_finite()
    {
        let w_excess = smoothstep((lead.d_rel - steady_ref - 1.5) / 4.0);
        let w_safe = smoothstep((env.min_danger_margin - 5.0) / 7.0) * (1.0 - urgency);
        let w_not_closing = smoothstep((lead.v_rel + 0.6) / 0.8);
        let w_lead_ok = smoothstep((lead.a_lead_k + 0.20) / 0.35);
        (w_excess * w_safe * w_not_closing * w_lead_ok).clamp(0., 1.)
    } else {
        0.0
    };

    // 3. Single continuous obstacle weight: gentle 1x -> 4.0x when stopping behind a slow lead,
    // never stacking 20x * 5x = 100x.
    let stop_obs_extra = if lead.status && lead_binds_end {
        let slow_ego = 1.0 - smoothstep((d.ego_speed - 2.0) / 6.0);
        let slow_lead = 1.0 - smoothstep((lead.v_lead.max(0.) - 0.5) / 2.0);
        3.0 * slow_ego * slow_lead
    } else {
        0.0
    };
    let obstacle_cost_factor = (1.0 + stop_obs_extra) * d.curve_tracking;

    // 4. Single continuous change-cost and jerk weights.
    // - High urgency -> fast crisp braking (change_cost down to 14%, jerk down to 60%).
    // - Low urgency + closing/steady -> smooth Limousine Drive (jerk up to 3.2x).
    // - Low urgency + oversized gap recovery -> calm fades to 0, change_cost eases up to 65%.
    // - Standstill departure -> gentle 1.0 -> 2.5x smoothness (replacing ZF's 7x paralysis)
    //   only while ego < 1.5 m/s and lead is still slow/close, fading to 1x on sustained departure.
    let calm_margin = if env.min_danger_margin.is_finite() {
        smoothstep((env.min_danger_margin - 5.0) / 10.0)
    } else {
        0.0
    };
    let moving_calm = smoothstep((d.ego_speed - 1.5) / 3.5);
    let calm = calm_margin * moving_calm * (1.0 - urgency) * (1.0 - recovery_open);

    let launch_smooth = if lead.status && lead.v_lead.is_finite() && lead.d_rel.is_finite() {
        let slow_ego = 1.0 - smoothstep((d.ego_speed - 0.2) / 1.5);
        let not_gone = 1.0 - smoothstep((lead.v_lead - 1.2) / 1.2);
        let close_gap = 1.0 - smoothstep((lead.d_rel - d.stop - 1.5) / 2.5);
        1.5 * slow_ego * not_gone * close_gap * (1.0 - urgency)
    } else {
        0.0
    };

    let change_cost_factor =
        ((1.0 - 0.86 * urgency) * (1.0 - 0.65 * recovery_open)).clamp(0.08, 1.0);
    let jerk_factor =
        d.following_jerk_factor * (1.0 - 0.40 * urgency) * (1.0 + 2.2 * calm + launch_smooth);

    UnifiedCosts {
        obstacle_cost_factor,
        change_cost_factor,
        jerk_factor,
        jerk_cost_factor: 1.0,
        stop_speed_weight: 0.0,
        urgency,
        recovery_open,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unified_costs_drop_smoothly_under_urgency_and_never_apply_stop_speed_wall() {
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 10,
            d_rel: 12.,
            v_lead: 8.,
            v_rel: -2.,
            a_lead_k: -2.5,
            j_lead: -2.0,
            ..Lead::default()
        };
        let traj = [[12., 8.]; 13];
        let prev_x = [[0., 10., 0.]; 13];
        let safe = SafetyGap::update(4.0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(10.);
        let demand = LongitudinalDemand {
            mode: PlannerMode::Acc,
            ego_speed: 10.,
            measured_accel: 0.,
            following: 1.1,
            brake: 2.4,
            stop: 3.5,
            safe: Some(safe),
            safety_response: true,
            leads: [
                LeadDemand {
                    lead: &lead,
                    track_frames: 20,
                    trajectory: &traj,
                    speed0: 8.,
                },
                LeadDemand {
                    lead: &Lead::default(),
                    track_frames: 0,
                    trajectory: &traj,
                    speed0: 20.,
                },
            ],
            predicted_speed: [10.; 13],
            previous_x: &prev_x,
            danger_factor: 0.8,
            emergency: false,
            predecel: false,
            reset: false,
            lane_change_active: false,
            curve_tracking: 1.,
            following_jerk_factor: 1.,
        };
        let env = compute_envelope(&demand);
        let costs = compute_costs(&demand, &env, 0, true);
        assert_eq!(costs.stop_speed_weight, 0.0);
        assert!(costs.urgency > 0.9, "urgency={}", costs.urgency);
        assert!(costs.change_cost_factor < 0.25);
        assert_eq!(costs.recovery_open, 0.0);
    }
}
