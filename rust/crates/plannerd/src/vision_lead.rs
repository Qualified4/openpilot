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
const MIN_PROBABILITY: f64 = 0.5;

fn unit(value: f64) -> f64 {
    value.clamp(0., 1.)
}

/// The radar input for the longitudinal MPC, or `None` when the published radar lead stands as is.
pub fn mpc_radar(enabled: bool, radar: &Radar, model: &Model) -> Option<Radar> {
    if !enabled {
        return None;
    }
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
    let strength = unit((VISION_BRAKE_START - braking) / (VISION_BRAKE_START - VISION_BRAKE_FULL))
        * unit((lead.a_lead_tau - RADAR_TAU_KNOWN) / (RADAR_TAU_QUIET - RADAR_TAU_KNOWN));
    if strength <= 0. {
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
        mpc_radar(true, &radar, &model).map_or((a_lead_k, tau), |out| {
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
        assert!(mpc_radar(true, &radar, &Model::default()).is_none());
    }
}
