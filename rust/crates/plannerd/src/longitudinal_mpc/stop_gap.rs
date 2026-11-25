use crate::lead::Lead;

const MAX_EXTRA_WEIGHT: f64 = 19.;

#[derive(Default)]
pub(super) struct StopGapWeight {
    lead: Option<(usize, bool, i32)>,
    extra_weight: f64,
}

impl StopGapWeight {
    pub(super) fn update(
        &mut self,
        lead: Option<(usize, &Lead)>,
        ego_speed: f64,
        lead_end_speed: f64,
        gap_excess: f64,
        dt: f64,
    ) -> f64 {
        let Some((index, lead)) = lead.filter(|(_, lead)| {
            lead.valid_for_tuning()
                && [ego_speed, lead_end_speed, gap_excess, dt]
                    .iter()
                    .all(|v| v.is_finite())
                && lead_end_speed < 1.
                && gap_excess <= 2.
                && ego_speed < 12.
                && dt > 0.
        }) else {
            *self = Self::default();
            return 1.;
        };
        let key = (index, lead.radar, lead.radar_track_id);
        if self.lead != Some(key) {
            self.extra_weight = 0.;
            self.lead = Some(key);
        }
        let target = MAX_EXTRA_WEIGHT * ((12. - ego_speed) / 6.).clamp(0., 1.);
        // Reach full weight in one second, and reduce weight immediately.
        self.extra_weight = target.min(self.extra_weight + MAX_EXTRA_WEIGHT * dt);
        1. + self.extra_weight
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phase15_final_gap_ramps_and_drops_on_departure_or_new_identity() {
        let mut weight = StopGapWeight::default();
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 5,
            d_rel: 3.7,
            ..Lead::default()
        };
        let mut update = |index, lead, speed, end_speed, excess| {
            weight.update(Some((index, lead)), speed, end_speed, excess, 0.05)
        };
        let first = update(0, &lead, 4., 0., 2.);
        assert!((first - 1.95).abs() < 1e-12);
        for _ in 0..19 {
            update(0, &lead, 4., 0., 2.);
        }
        assert_eq!(update(0, &lead, 4., 0., 2.), 20.);
        assert_eq!(update(0, &lead, 9., 0., 2.), 10.5);
        let replacement = Lead {
            radar_track_id: 6,
            ..lead
        };
        assert_eq!(update(0, &replacement, 4., 0., 2.), first);
        assert_eq!(update(0, &replacement, 4., 1., 2.), 1.);
        assert_eq!(update(1, &lead, 4., 0., 2.), first);
        assert_eq!(update(1, &lead, 4., 0., 2.0001), 1.);
        assert_eq!(update(1, &lead, 12., 0., 1.), 1.);
        let invalid = Lead {
            a_lead_tau: f64::NAN,
            ..lead
        };
        assert_eq!(update(1, &invalid, 4., 0., 1.), 1.);
        assert_eq!(weight.update(None, 0., 0., 0., 0.05), 1.);
    }
}
