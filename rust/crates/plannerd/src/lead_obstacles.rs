use crate::lead::Lead;
use openpilot_control_policy::math::{clip, maximum, minimum, smoothstep};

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

/// How fast the plan lets go of the accelerator for a car that may cut in, and how fast it then
/// brakes (m/s^3). A car that only brushes past should hardly be felt.
const LIFT_JERK: f64 = 1.;
const EASE_JERK: f64 = 0.3;
/// How fast the request comes back, reached this long after the warning went (s): a warning that
/// flickers is ridden out as one.
const RETURN_JERK: f64 = 1.;
const RETURN_TIME: f64 = 1.5;

/// The most the plan may ask for while a car beside us may cut in, and until the plan has come
/// back afterwards. This bounds the request itself: as an acceleration limit of the MPC it would
/// also cap the speed planned for every later second, and the plan would brake far below it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Predecel {
    cap: Option<f64>,
    /// Time since the warning went (s).
    clear: f64,
}

impl Predecel {
    /// The cap for this tick, infinite when there is none. It starts from `previous`, the request
    /// last sent out, and leaves only once `plan` is below it, so neither edge of a warning can
    /// step the request.
    pub fn update(&mut self, plan: f64, previous: f64, limit: Option<f64>, dt: f64) -> f64 {
        self.clear = if limit.is_some() { 0. } else { self.clear + dt };
        let back = RETURN_JERK * smoothstep(self.clear / RETURN_TIME);
        self.cap = match limit {
            Some(limit) => {
                let from = self.cap.map_or(previous, |cap| minimum(cap, previous));
                let jerk = if from > 0. { LIFT_JERK } else { EASE_JERK };
                Some(maximum(limit, from - jerk * dt))
            }
            None => self
                .cap
                .map(|cap| cap + back * dt)
                .filter(|cap| *cap < plan),
        };
        self.cap.unwrap_or(f64::INFINITY)
    }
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
        let requests = drive(-0.42, 0.6, limit, |_| true, 2.);
        assert!(requests.iter().all(|request| *request >= -0.65));
        assert_eq!(*requests.last().unwrap(), -0.65);
    }

    /// Requests sent out for a constant `plan` while the warning is on at the times `risk` says.
    fn drive(
        start: f64,
        plan: f64,
        limit: Option<f64>,
        risk: impl Fn(f64) -> bool,
        seconds: f64,
    ) -> Vec<f64> {
        let mut predecel = Predecel::default();
        let mut sent = start;
        (0..(seconds / 0.05) as usize)
            .map(|tick| {
                let limit = limit.filter(|_| risk(tick as f64 * 0.05));
                sent = minimum(plan, predecel.update(plan, sent, limit, 0.05));
                sent
            })
            .collect()
    }

    fn largest_step(requests: &[f64]) -> f64 {
        requests
            .windows(2)
            .map(|pair| (pair[1] - pair[0]).abs())
            .fold(0., f64::max)
    }

    /// 000004ef 240.8 s: speeding up at 28 km/h without a lead, the request jumped by 0.53.
    #[test]
    fn a_flickering_warning_does_not_step_the_request_while_speeding_up() {
        for (on, period) in [(0.05, 0.1), (0.15, 0.35), (0.3, 0.5)] {
            let requests = drive(0.9, 0.9, Some(-0.6), |t| t % period < on, 4.);
            assert!(largest_step(&requests) <= 0.05 + 1e-9, "{requests:?}");
        }
    }

    /// 000004ef 2627.8 s: 110 km/h without a lead, a car alongside for a second or two.
    #[test]
    fn a_passing_warning_at_speed_comes_and_goes_without_a_step() {
        for (seconds, deepest) in [(1., -0.3), (2., -0.6)] {
            let risk = |t: f64| (0.5..0.5 + seconds).contains(&t);
            let requests = drive(0.05, 0.05, Some(-0.6), risk, 6.);
            assert!(largest_step(&requests) <= 0.05 + 1e-9, "{requests:?}");
            assert!(requests.iter().all(|request| *request >= deepest));
            assert_eq!(*requests.last().unwrap(), 0.05);
        }
    }
}
