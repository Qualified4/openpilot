use crate::lead::Lead;
use openpilot_control_policy::math::{clip, maximum, minimum};

#[derive(Clone, Copy, Debug)]
pub struct FollowGeometry {
    pub speed: f64,
    pub follow_time: f64,
    pub stop_distance: f64,
}

pub fn cutout_relief<const N: usize>(
    lead: &Lead,
    geometry: FollowGeometry,
    horizons: &[f64; N],
) -> [f64; N] {
    let FollowGeometry {
        speed,
        follow_time,
        stop_distance,
    } = geometry;
    let exit_time = lead.cut_out_time;
    let confidence = lead.cut_out_confidence;
    if !lead.status
        || !lead.radar
        || lead.radar_track_id < 0
        || ![
            exit_time,
            confidence,
            speed,
            follow_time,
            stop_distance,
            lead.d_rel,
            lead.v_rel,
            lead.v_lead,
            lead.a_lead_k,
        ]
        .iter()
        .all(|value| value.is_finite())
        || exit_time <= 0.
        || exit_time > 2.5
        || confidence <= 0.
        || confidence > 1.
        || speed < 5.
        || lead.v_lead <= 4.
        || lead.a_lead_k < -2.5
        || follow_time <= 0.
    {
        return [0.; N];
    }
    let clearance = exit_time + 0.30;
    let remaining = lead.d_rel
        + minimum(0., lead.v_rel) * clearance
        + 0.5 * (minimum(-0.5, lead.a_lead_k) - 0.5) * clearance.powi(2);
    if remaining <= maximum(6., stop_distance) {
        return [0.; N];
    }
    let credit = minimum(8., minimum(0.5, 0.5 * follow_time) * speed) * confidence;
    horizons.map(|time| credit * clip((time - clearance) / 0.50, 0., 1.))
}

pub fn predecel_limit(lead: &Lead) -> Option<f64> {
    if !lead.status
        || !lead.radar
        || !lead.score.is_finite()
        || lead.score < 0.15
        || !lead.d_rel.is_finite()
        || !lead.v_rel.is_finite()
        || lead.d_rel <= 0.
        || lead.v_rel >= 0.
    {
        return None;
    }
    let ttc = minimum(8., maximum(2.5, lead.d_rel / maximum(-lead.v_rel, 0.1)));
    let fraction = (ttc - 2.5) / (8. - 2.5);
    Some(-0.65 + fraction * (-0.25 - (-0.65)))
}

/// The most the plan may ask for while a car beside us may cut in: `limit`, reached in steps from
/// `desired_accel`. This bounds the request itself. As an acceleration limit of the MPC it would
/// also cap the speed planned for every later second, and the plan would brake far below it.
pub fn predecel_request(desired_accel: f64, limit: Option<f64>) -> f64 {
    limit.map_or(f64::INFINITY, |limit| maximum(limit, desired_accel - 0.05))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 000004f5 07:39:44: a car passed at 2.2 m in the next lane and the plan braked at -1.55.
    #[test]
    fn a_car_beside_us_never_asks_for_more_than_the_limit() {
        let beside = Lead {
            status: true,
            radar: true,
            d_rel: 2.23,
            v_rel: -2.14,
            score: 0.84,
            ..Lead::default()
        };
        let limit = predecel_limit(&beside);
        assert_eq!(limit, Some(-0.65));
        let mut request = -0.42;
        for _ in 0..40 {
            let next = predecel_request(request, limit);
            assert!((next - request).abs() <= 0.05 + 1e-12);
            request = next;
        }
        assert_eq!(request, -0.65);
        assert_eq!(predecel_request(-2., None), f64::INFINITY);
    }
}
