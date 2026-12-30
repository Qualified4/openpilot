use super::{Input, LongitudinalMpc, PlannerMode, TIMES};
use crate::{lead::Lead, solver::Field, Error};
use openpilot_control_policy::math::{clip, interp, smoothstep};

#[derive(Clone, Copy, Debug)]
pub struct Weights {
    pub previous_accel_constraint: bool,
    pub jerk_factor: f64,
    pub change_cost_starting: f64,
    pub change_cost_factor: f64,
    pub jerk_cost_factor: f64,
    pub obstacle_cost_factor: f64,
}

const CRUISE: usize = 2;
/// Cost of entering the danger zone in the one-layer plan.
const LEGACY_SLACK: f64 = 100.;
/// Cost of entering the two-layer boundary. At 100 a hard brake behind a braking lead came too late.
const BOUNDARY_SLACK: f64 = 1e5;

/// Obstacle cost for a curve the car is too fast for. The cruise cost alone closes a 10 km/h
/// excess with only -0.5 m/s2. It grows with the excess, so a mild curve keeps the usual cost.
/// Any node bound by a lead or a stop line keeps that plan's tuning.
pub(super) fn curve_tracking(binding: &[usize; 13], excess: f64) -> f64 {
    if binding.iter().any(|column| *column != CRUISE) || !excess.is_finite() {
        return 1.;
    }
    1. + ((excess - 0.5) / 2.).clamp(0., 1.)
}

impl Default for Weights {
    fn default() -> Self {
        Self {
            previous_accel_constraint: true,
            jerk_factor: 1.,
            change_cost_starting: 10.,
            change_cost_factor: 1.,
            jerk_cost_factor: 1.,
            obstacle_cost_factor: 1.,
        }
    }
}

/// Lower jerk and change penalties as braking builds or the actual gap gets tight.
fn braking_demand(lead: &Lead, speed: f64, measured: f64, stop: f64) -> f64 {
    let relative = if measured.is_finite() {
        smoothstep((measured.clamp(-3., 3.) - lead.a_lead_k - 0.6) / 0.8)
            * smoothstep((1. - lead.v_rel) / 0.8)
    } else {
        0.
    };
    let jerk = if lead.j_lead.is_finite() {
        smoothstep((-lead.j_lead - 0.75) / 1.5)
            * smoothstep((-lead.a_lead_k - 0.25) / 0.85)
            * smoothstep((1. - lead.v_rel) / 1.2)
    } else {
        0.
    };
    let tight = smoothstep((stop + 0.62 * speed - lead.d_rel) / 2.)
        * smoothstep((speed - 3.) / 4.)
        * smoothstep((0.8 - lead.v_rel) / 0.8);
    (relative.max(jerk) * smoothstep((-lead.a_lead_k - 0.1) / 0.9)).max(0.9 * tight)
}

/// Jerk cost behind a lead. The extra damping grows with kinetic energy up to twice the cost: near
/// zero below 5 km/h, where it delayed stops and starts, and most of it back by 12 km/h, where a brake
/// eased and came back without it. A hard-braking lead takes it away at any speed.
fn lead_damping(speed: f64, severe: f64) -> f64 {
    let moving = speed.powi(4) / (speed.powi(4) + 3_f64.powi(4));
    (1. - 0.26 * severe) * (1. + moving * (1. - severe))
}

impl Weights {
    /// Tune a valid safety-distance lead and return the strength of a measured brake release.
    pub(super) fn tune_lead(
        &mut self,
        input: &Input<'_>,
        index: usize,
        speed: f64,
        acceleration: f64,
        margin: f64,
    ) -> f64 {
        let leads = [&input.radar.lead_one, &input.radar.lead_two];
        let lead = leads[index];
        let measured = input.measured_acceleration;
        let demand = braking_demand(lead, speed, measured, input.carrot.config.stop_distance);
        let severe = if lead.v_rel < 0.5 {
            smoothstep((-lead.a_lead_k - 1.7) / 1.6)
        } else {
            0.
        };
        let departure = smoothstep((2.5 - speed) / 2.)
            * smoothstep((lead.v_lead - speed + 0.15) / 0.55)
            * smoothstep((lead.a_lead_k + 0.3) / 0.6);
        // Keep the full creep damping until a tracked lead pulls away decisively.
        let opening = if lead.radar
            && input.track_frames[index] >= 3
            && !input.predecel
            && lead.d_rel > input.carrot.config.stop_distance
            && lead.a_lead_k > 0.
            && !leads[1 - index].status
        {
            smoothstep((lead.v_rel - 0.5) / 1.) * smoothstep(lead.a_lead_k / 0.5)
        } else {
            0.
        };
        let mut gain = 1. + (6. - 3. * opening) * departure;
        let mut lift = 0.;
        if input.gap_enabled
            && !input.predecel
            && lead.radar
            && input.track_frames[index] >= 3
            && measured.is_finite()
            && margin.is_finite()
            && lead.j_lead.is_finite()
        {
            let mild = smoothstep((speed.min(lead.v_lead) - 3.) / 5.)
                * smoothstep((lead.a_lead_k + 2.2) / 1.1)
                * smoothstep((lead.v_rel + 2.) / 1.5);
            // Smooth the transition when ego is already braking harder than the lead.
            gain += 3.
                * mild
                * (1. - demand)
                * smoothstep((0.55 - lead.a_lead_k) / 0.55)
                * smoothstep((0.6 - measured) / 0.6)
                + 2.5
                    * smoothstep(-measured - 0.6)
                    * smoothstep((lead.a_lead_k - measured - 0.35) / 0.9)
                    * mild;
            if mild > 0.
                && leads.iter().all(|other| {
                    !other.status || (other.valid_for_tuning() && other.a_lead_k > -1.5)
                })
            {
                let dv = lead.v_rel + 0.45 * (lead.a_lead_k - measured).clamp(0., 1.5);
                let clear =
                    smoothstep((lead.v_rel - 0.35) / 0.55) * smoothstep((margin - 0.75) / 1.25);
                let easing = smoothstep((lead.a_lead_k + 1.12 + 0.4 * clear) / 0.55);
                lift = mild
                    * easing
                    * smoothstep((lead.j_lead + 2.5) / 1.5)
                    * smoothstep((dv + 0.55) / 0.68)
                    * smoothstep((-acceleration.min(measured) - 0.02) / 0.23)
                    * smoothstep((margin + 4.) / 2.)
                    * (1. - smoothstep((-measured - 0.65) / 1.2));
            }
        }
        // Following a lead, damp jerk more and tie the plan to the last one half as much: less
        // overshoot after the lead's brake.
        self.jerk_factor *= lead_damping(speed, severe) * (1. - 0.3 * demand) * gain;
        self.change_cost_factor = 0.5
            * self.change_cost_factor.min(1. - 0.5 * lift)
            * (1. - severe * 0.6)
            * (1. - 0.86 * demand);
        lift
    }
}

/// Allow cruise stages during a lead release, but never a stop line or the other lead.
pub(super) fn release_weights(
    binding: &[usize; 13],
    index: usize,
    accelerating: bool,
    lift: f64,
) -> [f64; 12] {
    if lift == 0. {
        return [0.; 12];
    }
    let allow_cruise =
        accelerating && binding.iter().filter(|&&column| column < CRUISE).count() >= 3;
    std::array::from_fn(|i| {
        if binding[i] == index || (binding[i] == CRUISE && allow_cruise) {
            20. * lift * (1. - (TIMES[i] / 2.5).min(1.))
        } else {
            0.
        }
    })
}

impl LongitudinalMpc {
    pub fn set_weights(&mut self, input: Weights) -> Result<(), Error> {
        self.set_plan_weights(input, 0., &[0.; 12])
    }

    /// The two-layer weights: the same for every gap, speed, stop and launch.
    /// `stopping`: the reference ends in a stop, which has a place and not just a speed.
    /// `urgent`: the lead starts to brake hard. Both from 0 to 1.
    pub(super) fn set_tracking_weights(&mut self, stopping: f64, urgent: f64) -> Result<(), Error> {
        let light = 1. - 0.7 * urgent;
        let position = 0.1 + 1.9 * stopping;
        // Behind a lead whose speed only wavers a smooth ride counts more.
        let jerk = 40. + 60. * self.accel_forecasts[0].wavers;
        self.change_cost = 80. * light;
        self.jerk_cost_factor = 1.;
        self.weight_cache.write(
            self.mode,
            [0., position, 4., 0., self.change_cost, jerk * light],
            &[0.; 12],
            BOUNDARY_SLACK,
            |stage, field, values| self.solver.set(stage, field, values),
        )
    }

    pub(super) fn set_plan_weights(
        &mut self,
        input: Weights,
        stop_weight: f64,
        release: &[f64; 12],
    ) -> Result<(), Error> {
        let costs = match self.mode {
            PlannerMode::Acc => {
                self.change_cost = (if input.previous_accel_constraint {
                    200.
                } else {
                    input.change_cost_starting
                }) * clip(input.change_cost_factor, 0., 1.);
                self.jerk_cost_factor = clip(input.jerk_cost_factor, 0., 1.);
                [
                    5. * input.obstacle_cost_factor.max(1.),
                    0.,
                    stop_weight,
                    0.,
                    self.change_cost,
                    input.jerk_factor * self.jerk_cost_factor * 20.,
                ]
            }
            PlannerMode::Blended => {
                self.change_cost = if input.previous_accel_constraint {
                    40.
                } else {
                    0.
                };
                self.jerk_cost_factor = 1.;
                [0., 0.1, 0.2, 5., self.change_cost, 1.]
            }
        };
        self.weight_cache.write(
            self.mode,
            costs,
            release,
            LEGACY_SLACK,
            |stage, field, values| self.solver.set(stage, field, values),
        )
    }
}

#[derive(Default)]
pub(super) struct WeightCache(Option<(PlannerMode, [u64; 6], u64)>);

impl WeightCache {
    fn write(
        &mut self,
        mode: PlannerMode,
        costs: [f64; 6],
        release: &[f64; 12],
        slack: f64,
        mut set: impl FnMut(usize, Field, &[f64]) -> Result<(), Error>,
    ) -> Result<(), Error> {
        // A static key covers the stop cost, but not per-stage acceleration weights.
        // Invalidate before writing so a partial solver update also forces a rewrite.
        let key = (release.iter().all(|&w| w == 0.) && costs.iter().all(|v| v.is_finite()))
            .then(|| (mode, costs.map(f64::to_bits), slack.to_bits()));
        if key.is_some() && key == self.0 {
            return Ok(());
        }
        self.0 = None;
        let mut weights = [0.; 36];
        for i in 0..6 {
            weights[i * 6 + i] = costs[i];
        }
        for (stage, time) in TIMES[..12].iter().enumerate() {
            weights[21] = costs[3] + release[stage];
            weights[28] = costs[4] * interp(*time, &[0., 1., 2.], &[1., 1., 0.])?;
            set(stage, Field::Weights, &weights)?;
        }
        // No release penalty at the terminal node.
        weights[21] = costs[3];
        let mut terminal = [0.; 25];
        for row in 0..5 {
            for column in 0..5 {
                terminal[row * 5 + column] = weights[row * 6 + column];
            }
        }
        set(12, Field::Weights, &terminal)?;
        for stage in 0..12 {
            set(stage, Field::LowerSlack, &[1e6, 1e6, 1e6, slack])?;
        }
        self.0 = key;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extra_damping_leaves_stops_and_hard_brakes_alone() {
        assert_eq!(lead_damping(0., 0.), 1.);
        let mut previous = 1.;
        for step in 1..=400 {
            let damping = lead_damping(f64::from(step) * 0.1, 0.);
            assert!(damping > previous && damping < 2.);
            previous = damping;
        }
        for speed in [0., 3., 10., 30.] {
            assert!((lead_damping(speed, 1.) - 0.74).abs() < 1e-12);
        }
    }

    #[test]
    fn braking_demand_uses_jerk_or_gap_even_without_measured_acceleration() {
        let mut lead = Lead {
            status: true,
            d_rel: 30.,
            v_lead: 20.,
            ..Lead::default()
        };
        assert_eq!(braking_demand(&lead, 20., 0., 3.5), 0.);
        lead.a_lead_k = -2.;
        assert_eq!(braking_demand(&lead, 20., 0., 3.5), 1.);
        lead.j_lead = -3.;
        assert!(braking_demand(&lead, 20., f64::NAN, 3.5) > 0.9);
        lead.j_lead = f64::NAN;
        lead.d_rel = 10.;
        assert_eq!(braking_demand(&lead, 20., f64::NAN, 3.5), 0.9);
    }

    #[test]
    fn release_only_weights_the_selected_lead_and_eligible_cruise_nodes() {
        let mut binding = [CRUISE; 13];
        binding[..6].copy_from_slice(&[0, 1, CRUISE, 3, 0, CRUISE]);
        let release = release_weights(&binding, 0, true, 0.5);
        assert_eq!(release[0], 10.);
        assert_eq!((release[1], release[3]), (0., 0.));
        assert!(release[2] > release[4] && release[4] > release[5] && release[5] > 0.);
        assert_eq!(release[6..], [0.; 6]);
        assert_eq!(release_weights(&binding, 0, false, 1.)[2], 0.);
        binding[4] = CRUISE;
        assert_eq!(release_weights(&binding, 0, true, 1.)[2], 0.);
    }

    #[test]
    fn dynamic_stages_and_stop_speed_changes_invalidate_cached_weights() {
        let mut cache = WeightCache::default();
        let mut apply = |stop, release: &[f64; 12]| {
            let mut writes = Vec::new();
            cache
                .write(
                    PlannerMode::Acc,
                    [5., 0., stop, 0., 200., 20.],
                    release,
                    LEGACY_SLACK,
                    |stage, field, matrix| {
                        if matches!(field, Field::Weights) {
                            let stride = if stage == 12 { 6 } else { 7 };
                            writes.push((matrix[2 * stride], matrix[3 * stride]));
                        }
                        Ok(())
                    },
                )
                .unwrap();
            writes
        };
        let off = [0.; 12];
        assert_eq!(apply(0., &off), [(0., 0.); 13]);
        assert!(apply(0., &off).is_empty());
        let mut release = off;
        release[0] = 4.;
        assert_eq!(apply(0., &release)[0], (0., 4.));
        release[0] = 2.;
        assert_eq!(apply(0., &release)[0], (0., 2.));
        assert_eq!(apply(0., &off), [(0., 0.); 13]);
        assert_eq!(apply(58., &off), [(58., 0.); 13]);
        assert!(apply(58., &off).is_empty());
        assert_eq!(apply(0., &off), [(0., 0.); 13]);
    }

    #[test]
    fn a_partial_solver_write_cannot_leave_a_cache_hit() {
        let mut cache = WeightCache::default();
        let costs = [1.; 6];
        cache
            .write(
                PlannerMode::Acc,
                costs,
                &[0.; 12],
                LEGACY_SLACK,
                |_, _, _| Ok(()),
            )
            .unwrap();
        let result = cache.write(
            PlannerMode::Acc,
            costs,
            &[1.; 12],
            LEGACY_SLACK,
            |stage, _, _| {
                if stage == 1 {
                    Err(Error::Contract("test failure"))
                } else {
                    Ok(())
                }
            },
        );
        assert!(result.is_err());
        assert!(cache.0.is_none());
    }

    #[test]
    fn curve_tracking_grows_smoothly_with_the_excess_speed() {
        let cost = |excess| curve_tracking(&[2; 13], excess);
        for excess in [-5., 0., 0.5, f64::NAN, f64::INFINITY] {
            assert_eq!(cost(excess), 1.);
        }
        assert_eq!(cost(1.5), 1.5);
        assert_eq!([cost(2.5), cost(20.)], [2.; 2]);
    }

    #[test]
    fn a_lead_or_stop_line_anywhere_on_the_horizon_keeps_its_own_tuning() {
        for node in 0..13 {
            for column in [0, 1, 3] {
                let mut binding = [2; 13];
                binding[node] = column;
                assert_eq!(curve_tracking(&binding, 5.), 1.);
            }
        }
    }
}
