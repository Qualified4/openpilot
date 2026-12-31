//! The braking that keeps this car off its lead, from unfiltered distance and speed. It shares no
//! constant with the comfort plan.
use openpilot_control_policy::math::smoothstep;

/// Gap that must be left at the end, m.
const MARGIN: f64 = 1.;
/// Driving time before the brake bites, s.
const REACTION: f64 = 0.3;
/// Needed braking where the boundary starts to act, and the span to its full effect, m/s2.
const ONSET: f64 = 1.5;
const SPAN: f64 = 1.;
/// Needed braking above which comfort no longer slows the request down, m/s2.
pub(super) const NEEDED: f64 = 1.;
/// Needed braking that asks the driver for help, m/s2.
pub(super) const WARNING: f64 = 3.5;

/// Deceleration needed not to touch a lead `gap` metres ahead, m/s2.
pub fn needed(gap: f64, speed: f64, lead_speed: f64, lead_accel: f64) -> f64 {
    let room = gap - MARGIN - REACTION * speed;
    let over = |distance: f64, speed: f64| speed * speed / (2. * distance.max(0.3));
    if lead_accel < -1e-3 {
        let braking = -lead_accel;
        let to_stop = over(room + lead_speed * lead_speed / (2. * braking), speed);
        // The lead stands before this car does: only the stopping points count.
        if speed * braking >= lead_speed * to_stop {
            return to_stop;
        }
        // Otherwise both reach the same speed first, while the lead still brakes.
        return braking + over(room, (speed - lead_speed).max(0.));
    }
    over(room, (speed - (lead_speed + lead_accel.max(0.))).max(0.))
}

/// The request that the boundary allows. It fades in, so that it never steps.
pub fn limit(needed: f64) -> f64 {
    -needed * smoothstep((needed - ONSET) / SPAN)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn needed_braking_is_exact_for_constant_braking() {
        for (speed, lead_speed, accel) in [
            (20., 20., -3.),
            (20., 15., -1.),
            (12., 0., 0.),
            (25., 20., 0.),
        ] {
            let gap = 40.;
            let b = needed(gap, speed, lead_speed, accel);
            let (mut v, mut u, mut s, mut least) = (speed, lead_speed, gap - REACTION * speed, gap);
            for _ in 0..200_000 {
                s += (u - v) * 1e-4;
                v = f64::max(v - b * 1e-4, 0.);
                u = f64::max(u + accel * 1e-4, 0.);
                least = f64::min(least, s);
            }
            assert!(
                (least - MARGIN).abs() < 0.02,
                "{speed} {lead_speed} {accel}: {least}"
            );
        }
    }

    #[test]
    fn needed_braking_has_no_step_between_its_cases() {
        for gap in [15., 30., 60.] {
            let mut last = needed(gap, 20., 14., -5.);
            for i in 1..=8000 {
                let next = needed(gap, 20., 14., -5. + f64::from(i) * 1e-3);
                assert!((next - last).abs() < 0.02, "{gap} {i}: {last} {next}");
                last = next;
            }
        }
    }

    #[test]
    fn a_lead_that_pulls_away_needs_no_brake() {
        assert_eq!(needed(8., 15., 14.5, 1.), 0.);
        assert_eq!(limit(1.5), 0.);
        assert_eq!(limit(2.5), -2.5);
    }
}
