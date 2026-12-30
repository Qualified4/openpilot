use crate::lead::Lead;

/// Only relax the plan-speed threshold after the stationary-track filter has
/// observed separation. Relative speed alone can also come from rolling back.
pub(crate) fn departing_lead(lead: &Lead, stop: f64, ego: f64, pitch: f64) -> bool {
    lead.valid_for_tuning()
        && lead.radar
        && lead.radar_track_id >= 0
        && lead.d_rel > stop.max(0.5)
        && lead.v_lead > 0.3
        && lead.v_rel > 0.3
        && lead.a_lead_k > 0.
        && (0. ..0.1).contains(&ego)
        && pitch.abs() < 0.05
}

fn smoothstep(u: f64) -> f64 {
    let t = u.clamp(0., 1.);
    t * t * (3. - 2. * t)
}

pub(crate) fn lead_departure_confidence(ego: f64, distance: f64, lead: f64, stop: f64) -> f64 {
    if ![ego, distance, lead, stop].into_iter().all(f64::is_finite) {
        return 1.;
    }
    let speed = smoothstep((lead - 1.50) / (2.40 - 1.50));
    let excess = smoothstep(((distance - stop) - 2.40) / (3.60 - 2.40));
    let rolling = smoothstep((ego - 1.80) / (2.60 - 1.80));
    speed.max(excess).max(rolling)
}

pub(crate) fn rolling_approach_weight(ego: f64) -> f64 {
    if ego.is_finite() {
        smoothstep((ego - 0.35) / (0.55 - 0.35))
    } else {
        0.
    }
}

pub(crate) fn low_speed_lead_creep_suppress(
    ego: f64,
    distance: f64,
    lead: f64,
    acceleration: f64,
    stop: f64,
) -> f64 {
    if !acceleration.is_finite() || acceleration <= 0. {
        return 0.;
    }
    let rolling = rolling_approach_weight(ego);
    if rolling <= 0. {
        return 0.;
    }
    rolling * (1. - lead_departure_confidence(ego, distance, lead, stop))
}

pub(crate) fn anchor_standstill(
    desired: [f64; 2],
    ego: f64,
    actuator_accel: f64,
    reset: bool,
    gas: bool,
) -> [f64; 2] {
    if reset || gas || !ego.is_finite() || ego > 0.05 {
        return desired;
    }
    let [speed, accel] = desired;
    let limit = ego.max(0.) + 0.12;
    let speed = if limit < speed { limit } else { speed };
    let measured = if actuator_accel.is_finite() {
        actuator_accel.max(0.)
    } else {
        0.
    };
    [
        speed,
        if accel > 0. {
            accel.min(measured + 0.15)
        } else {
            accel
        },
    ]
}

pub(crate) fn stopping_queue_settle_cap(
    max_accel: f64,
    desired: f64,
    ego: f64,
    lead: &Lead,
    stop: f64,
    enabled: bool,
) -> f64 {
    if !enabled
        || !lead.status
        || max_accel <= 0.
        || desired > 0.05
        || ![max_accel, desired, ego, lead.d_rel, lead.v_lead, stop]
            .into_iter()
            .all(f64::is_finite)
    {
        return max_accel;
    }
    let rolling = rolling_approach_weight(ego);
    if rolling <= 0. {
        return max_accel;
    }
    let departure = lead_departure_confidence(ego, lead.d_rel, lead.v_lead, stop);
    (max_accel * (1. - rolling * (1. - departure))).max(desired.max(0.))
}

#[cfg(test)]
mod tests {
    use super::low_speed_lead_creep_suppress;

    #[test]
    fn early_departure_requires_clearance_and_forward_motion() {
        use crate::lead::Lead;
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            d_rel: 5.,
            v_rel: 0.4,
            v_lead: 0.4,
            a_lead_k: 0.2,
            ..Lead::default()
        };
        let allowed = |l: Lead, v, pitch| super::departing_lead(&l, 3.5, v, pitch);
        assert!(allowed(lead, 0., 0.));
        assert!(!allowed(lead, -0.1, 0.));
        assert!(!allowed(lead, 0., 0.06));
        for blocked in [
            Lead { d_rel: 0.5, ..lead },
            Lead { v_lead: 0., ..lead },
            Lead { v_rel: 0., ..lead },
            Lead {
                a_lead_k: -0.1,
                ..lead
            },
            Lead {
                radar: false,
                ..lead
            },
        ] {
            assert!(!allowed(blocked, 0., 0.));
        }
    }

    #[test]
    fn rolling_queue_attenuates_opening_lead_but_preserves_launch_and_braking() {
        for (ego, dist, lead, accel, expected) in [
            (1.10, 5.65, 1.42, 0.45, 1.),
            (0.00, 4.00, 1.20, 1.50, 0.),
            (0.35, 4.50, 1.00, 0.80, 0.),
            (1.10, 7.10, 1.35, 0.45, 0.),
            (1.10, 5.65, 2.40, 0.45, 0.),
            (2.60, 5.65, 1.40, 0.45, 0.),
            (1.10, 5.65, 1.35, -0.3, 0.),
            (1.10, 5.65, 1.35, f64::NAN, 0.),
        ] {
            assert_eq!(
                low_speed_lead_creep_suppress(ego, dist, lead, accel, 3.5),
                expected
            );
        }
    }
}
