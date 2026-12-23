//! Radar can call a slowly braking lead "about to stop braking" (aLeadK inside radard's quiet band
//! resets aLeadTau to 1.5) while the driving model already sees it braking hard. When both watch the
//! same car, carry the model's braking into the MPC's lead prediction until radar sees it itself.

use crate::{model::Model, radar::Radar};

/// Model lead braking where the rule starts, and where it takes the model's value in full.
const VISION_BRAKE_START: f64 = -0.6;
const VISION_BRAKE_FULL: f64 = -1.2;
/// Radar decay at or below this already keeps the braking; the model adds nothing.
const RADAR_TAU_KNOWN: f64 = 0.3;
const RADAR_TAU_QUIET: f64 = 1.5;
/// Decay used while the model's braking is carried in full.
const HELD_TAU: f64 = 0.4;
/// Time over which the model's braking comes in or goes out for a lead already followed (s).
const SHIFT_TIME: f64 = 0.5;
const MIN_PROBABILITY: f64 = 0.5;

fn unit(value: f64) -> f64 {
    value.clamp(0., 1.)
}

/// How much of the model's braking the radar lead `track` carries now (0..1). It moves gradually:
/// the distance check and the radar decay both switch, and the request must not follow the switch.
#[derive(Clone, Copy, Debug, Default)]
pub struct VisionLead {
    track: Option<i32>,
    strength: f64,
}

impl VisionLead {
    /// The radar input for the planner, or `None` when the published radar lead stands as is.
    pub fn radar(&mut self, enabled: bool, radar: &Radar, model: &Model, dt: f64) -> Option<Radar> {
        let lead = radar.lead_one;
        if !enabled || !lead.status || !lead.radar {
            *self = Self::default();
            return None;
        }
        let wanted = evidence(radar, model).unwrap_or(0.);
        if self.track == Some(lead.radar_track_id) {
            let step = dt / SHIFT_TIME;
            self.strength += (wanted - self.strength).clamp(-step, step);
        } else {
            self.track = Some(lead.radar_track_id);
            self.strength = wanted;
        }
        apply(radar, model, self.strength)
    }
}

/// The share of the model's braking that this frame alone supports.
fn evidence(radar: &Radar, model: &Model) -> Option<f64> {
    let lead = radar.lead_one;
    let vision = model.leads_v3.first()?;
    let distance = *vision.x.first()?;
    let braking = *vision.a.first()?;
    let values = [
        vision.prob,
        distance,
        braking,
        lead.d_rel,
        lead.a_lead_k,
        lead.a_lead_tau,
    ];
    if !lead.status
        || !lead.radar
        || !values.iter().all(|value| value.is_finite())
        || vision.prob <= MIN_PROBABILITY
        || (distance - lead.d_rel).abs() >= f64::max(4., 0.15 * lead.d_rel)
        || lead.a_lead_k >= 0.
        || braking >= lead.a_lead_k
    {
        return None;
    }
    Some(
        unit((VISION_BRAKE_START - braking) / (VISION_BRAKE_START - VISION_BRAKE_FULL))
            * unit((lead.a_lead_tau - RADAR_TAU_KNOWN) / (RADAR_TAU_QUIET - RADAR_TAU_KNOWN)),
    )
}

fn apply(radar: &Radar, model: &Model, strength: f64) -> Option<Radar> {
    let lead = radar.lead_one;
    let braking = *model.leads_v3.first()?.a.first()?;
    if strength <= 0.
        || !braking.is_finite()
        || !lead.a_lead_k.is_finite()
        || braking >= lead.a_lead_k
    {
        return None;
    }
    let mut adjusted = *radar;
    adjusted.lead_one.a_lead_k = lead.a_lead_k + strength * (braking - lead.a_lead_k);
    if lead.a_lead_tau > HELD_TAU {
        adjusted.lead_one.a_lead_tau = lead.a_lead_tau + strength * (HELD_TAU - lead.a_lead_tau);
    }
    Some(adjusted)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{lead::Lead, model::ModelLead};

    fn case(
        prob: f64,
        x: f64,
        a: f64,
        d_rel: f64,
        a_lead_k: f64,
        tau: f64,
        radar: bool,
    ) -> (f64, f64) {
        let radar = Radar {
            lead_one: Lead {
                status: true,
                radar,
                d_rel,
                a_lead_k,
                a_lead_tau: tau,
                ..Lead::default()
            },
            ..Radar::default()
        };
        let model = Model {
            leads_v3: vec![ModelLead {
                prob,
                x: vec![x],
                a: vec![a],
                ..ModelLead::default()
            }],
            ..Model::default()
        };
        VisionLead::default()
            .radar(true, &radar, &model, 0.05)
            .map_or((a_lead_k, tau), |out| {
                (out.lead_one.a_lead_k, out.lead_one.a_lead_tau)
            })
    }

    /// Golden values from the Python prototype `rule()` in j2-vision-lead/scripts/j2sim.py with
    /// J2RULE="0.6,1.2,1.0,0.4" (scripts/golden_vision.py).
    #[test]
    fn matches_python_prototype() {
        let golden: &[([f64; 6], bool, [f64; 2])] = &include!("vision_lead_golden.in");
        for (input, radar, expected) in golden {
            let [prob, x, a, d_rel, a_lead_k, tau] = *input;
            let got = case(prob, x, a, d_rel, a_lead_k, tau, *radar);
            assert!(
                (got.0 - expected[0]).abs() < 1e-12 && (got.1 - expected[1]).abs() < 1e-12,
                "{input:?} radar={radar}: got {got:?}, expected {expected:?}"
            );
        }
    }

    #[test]
    fn leaves_the_lead_alone_without_a_model_lead() {
        let radar = Radar {
            lead_one: Lead {
                status: true,
                radar: true,
                d_rel: 20.,
                a_lead_k: -0.3,
                a_lead_tau: 1.5,
                ..Lead::default()
            },
            ..Radar::default()
        };
        assert!(VisionLead::default()
            .radar(true, &radar, &Model::default(), 0.05)
            .is_none());
    }

    /// 07:31:59 on 2026-12-23: the model's distance crossed the 15% check back and forth.
    #[test]
    fn crossing_the_distance_check_does_not_step_the_lead() {
        let mut vision = VisionLead::default();
        let mut last: Option<f64> = None;
        for tick in 0..60 {
            let radar = Radar {
                lead_one: Lead {
                    status: true,
                    radar: true,
                    radar_track_id: 36,
                    d_rel: 36.,
                    a_lead_k: -0.5,
                    a_lead_tau: 1.5,
                    ..Lead::default()
                },
                ..Radar::default()
            };
            let model = Model {
                leads_v3: vec![ModelLead {
                    prob: 0.98,
                    x: vec![if tick / 6 % 2 == 0 { 41.3 } else { 41.5 }],
                    a: vec![-1.3],
                    ..ModelLead::default()
                }],
                ..Model::default()
            };
            let accel = vision
                .radar(true, &radar, &model, 0.05)
                .map_or(-0.5, |out| out.lead_one.a_lead_k);
            assert!(last.is_none_or(|last| (accel - last).abs() < 0.1));
            last = Some(accel);
        }
    }
}
