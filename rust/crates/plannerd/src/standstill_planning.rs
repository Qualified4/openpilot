use crate::lead::Lead;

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
