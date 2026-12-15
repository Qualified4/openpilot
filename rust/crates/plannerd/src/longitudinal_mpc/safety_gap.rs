use super::trajectory::{safe_distance, stopped_equivalence};
use crate::following::LEAD_DECELS;
use crate::lead::Lead;
use openpilot_control_policy::math::smoothstep;

const REACTION: f64 = 0.6;
const EGO_DECEL: f64 = 4.;
const MAX_RADAR_AGE_NS: u64 = 200_000_000;
const COMFORT_TIMES: [f64; 4] = [0.05, 0.20, 0.30, 0.35];

#[derive(Clone, Copy)]
pub(super) struct SafetyGap {
    inverse_decel: f64,
    pub comfort_time: f64,
    pub brake: f64,
    fade_weight: f64,
}

impl SafetyGap {
    pub fn update(
        lead_decel: f64,
        dt: f64,
        brake: f64,
        accel: f64,
        previous: &mut Option<f64>,
    ) -> Result<Self, crate::Error> {
        let target = 1. / lead_decel;
        let inverse_decel = target.max(previous.unwrap_or(target) - 0.025 * dt);
        *previous = Some(inverse_decel);
        Ok(Self {
            inverse_decel,
            comfort_time: openpilot_control_policy::math::interp(
                1. / inverse_decel,
                &LEAD_DECELS,
                &COMFORT_TIMES,
            )?,
            brake,
            fade_weight: 1. - smoothstep((-accel - 2.4) / (2.9 - 2.4)),
        })
    }

    pub const REACTION: f64 = REACTION;

    pub fn stopping_reaction(ego: f64, lead: f64, accel: f64) -> f64 {
        REACTION * (1. - 0.92 * landing_weight(ego, lead, accel))
    }

    pub fn parabolic_margin(ego: f64, lead: f64, accel: f64, a_lamp: f64) -> f64 {
        let decel = (a_lamp.abs() + 0.25).max(0.80);
        let coefficient = (1. / (2. * decel) - 1. / (2. * EGO_DECEL)).max(0.);
        landing_weight(ego, lead, accel) * ego.max(0.).powi(2) * coefficient
    }

    pub fn following(self, ego: f64) -> f64 {
        (REACTION
            + self.comfort_time
            + ego.max(0.) * (1. / (2. * EGO_DECEL) - self.inverse_decel / 2.))
            .max(0.)
    }

    pub fn distance(self, ego: f64, stop: f64) -> f64 {
        safe_distance(ego, REACTION, EGO_DECEL, stop)
    }

    pub fn equivalence(self, lead: f64) -> f64 {
        lead.powi(2) * self.inverse_decel / 2.
    }

    pub fn comfort(self, ego: f64, lead: f64) -> f64 {
        self.comfort_with_closing(ego, lead, 1.)
    }

    pub fn comfort_with_closing(self, ego: f64, lead: f64, closing_share: f64) -> f64 {
        // Same share for a stopped and a moving lead. A smaller moving-lead share (0.45 s, cross term
        // 0.45) shortened the target by 4-7 m and made 488 replay troughs stronger (-1.17 -> -1.46).
        let (ego, lead) = (ego.max(0.), lead.max(0.));
        let closing = self.closing(ego, lead);
        let fade = 1. - self.fade_weight * (1. - smoothstep((ego - 0.8) / (5.2 - 0.8)));
        (self.comfort_time * ego + closing_share * closing) * fade
    }

    /// Closing margin for an ego at `ego` closing in on a lead at `lead` (both non-negative).
    pub(super) fn raw_closing(self, ego: f64, lead: f64) -> f64 {
        const CLOSING_TIME: f64 = 1.0;
        let closing_factor = (1. / (2. * self.brake) - 1. / (2. * EGO_DECEL)).max(0.);
        closing_factor * (ego.powi(2) - lead.powi(2)).max(0.) + CLOSING_TIME * (ego - lead).max(0.)
    }

    /// The raw closing margin, raised early for a fast lead (8 -> 14 m/s blend) so the gap opens
    /// before the late part of the approach instead of peaking the decel there. `x * tanh(...)`
    /// lifts small and mid margins toward 2x and saturates at 34 m; `max` keeps it boost-only, and
    /// below 8 m/s (slow and stopped leads) the raw margin is used unchanged.
    fn closing(self, ego: f64, lead: f64) -> f64 {
        const EARLY_SATURATION: f64 = 34.;
        let raw = self.raw_closing(ego, lead);
        let weight = smoothstep((lead - 8.) / (14. - 8.));
        // tanh(x) for nonnegative x, using the existing runtime exp symbol.
        let x = 2. * raw / EARLY_SATURATION;
        let e = (-2. * x).exp();
        let early = EARLY_SATURATION * ((1. - e) / (1. + e));
        raw + weight * (raw.max(early) - raw)
    }

    pub fn desired(self, ego: f64, lead: f64, stop: f64) -> f64 {
        self.distance(ego, stop) - self.equivalence(lead) + self.comfort(ego, lead)
    }
}

fn landing_weight(ego: f64, lead: f64, accel: f64) -> f64 {
    if !accel.is_finite() {
        return 0.;
    }
    let prebraked = smoothstep((-accel - 0.15) / (0.50 - 0.15));
    let slow_ego = 1. - smoothstep((ego.max(0.) - 0.40) / (3.00 - 0.40));
    let slow_lead = 1. - smoothstep((lead.max(0.) - 0.30) / (1.50 - 0.30));
    prebraked * slow_ego * slow_lead
}

#[derive(Default)]
pub(super) struct CutinCredit {
    previous: Option<(i32, f64, u64)>,
    pub credit: f64,
}

impl CutinCredit {
    pub fn update(
        &mut self,
        observed: Option<&Lead>,
        sample_ns: u64,
        grant: bool,
        shortfall: f64,
        dt: f64,
    ) {
        let next = observed.filter(|lead| lead.radar && lead.radar_track_id >= 0);
        let previous = std::mem::replace(
            &mut self.previous,
            next.map(|lead| (lead.radar_track_id, lead.d_rel, sample_ns)),
        );
        self.credit = match (previous, next) {
            (Some((id, distance, last_ns)), Some(lead))
                if grant
                    && lead.a_lead_k >= -0.5
                    && sample_ns
                        .checked_sub(last_ns)
                        .is_some_and(|age| age <= MAX_RADAR_AGE_NS) =>
            {
                if id == lead.radar_track_id || (distance - lead.d_rel).abs() < 1.5 {
                    (self.credit - 1.5 * dt).max(0.)
                } else if sample_ns > last_ns && distance - lead.d_rel >= 1.5 && lead.v_rel >= -1.5
                {
                    shortfall.max(0.)
                } else {
                    0.
                }
            }
            _ => 0.,
        };
    }
}

pub(super) struct Geometry {
    pub safe: [Option<SafetyGap>; 2],
    pub predicted_speed: [f64; 13],
    pub reaction: [[f64; 2]; 13],
    pub landing_margin: [[f64; 2]; 13],
    pub following: f64,
    pub lead_following: f64,
    pub brake: f64,
    pub stop: f64,
}

impl Geometry {
    pub fn distance(&self, index: usize, speed: f64) -> f64 {
        self.safe[index].map_or_else(
            || self.tf_distance(speed),
            |gap| gap.distance(speed, self.stop),
        )
    }

    pub fn tf_distance(&self, speed: f64) -> f64 {
        safe_distance(speed, self.following, self.brake, self.stop)
    }

    pub fn comfort(&self, index: usize, ego: f64, lead: f64) -> f64 {
        self.safe[index].map_or(0., |gap| gap.comfort(ego, lead))
    }

    pub fn equivalence(&self, index: usize, lead: f64) -> f64 {
        self.safe[index].map_or_else(|| stopped_equivalence(lead), |gap| gap.equivalence(lead))
    }

    pub fn danger(&self, index: usize, speed: f64, fallback: f64) -> f64 {
        let factor = if self.safe[index].is_some() {
            1.
        } else {
            fallback
        };
        factor * self.distance(index, speed)
    }

    pub fn target_distance(&self, node: usize, lead: usize) -> f64 {
        safe_distance(
            self.predicted_speed[node],
            self.reaction[node][lead],
            EGO_DECEL,
            self.stop,
        )
    }

    pub fn solver_values(&self, node: usize, column: usize, fallback: f64) -> [f64; 3] {
        if self.safe.get(column).is_some_and(Option::is_some) {
            [self.reaction[node][column], 1., EGO_DECEL]
        } else {
            [self.following, fallback, self.brake]
        }
    }
}

#[derive(Default)]
pub(super) struct Approach {
    track: Option<i32>,
    active: bool,
    decel: f64,
    weight: f64,
}

impl Approach {
    pub fn update(&mut self, lead: Option<&Lead>, end_speed: f64, ego: f64, stop: f64, dt: f64) {
        let Some(lead) = lead.filter(|lead| lead.radar && lead.radar_track_id >= 0) else {
            *self = Self::default();
            return;
        };
        let closing = ego - lead.v_lead;
        let stops = end_speed <= 1.;
        let not_pulling_away = stops || lead.a_lead_k <= 0.3;
        let same = self.track == Some(lead.radar_track_id);
        if self.active && same {
            self.active = closing > 1.
                && (not_pulling_away || lead.d_rel < 30.)
                && (lead.v_lead <= 15. / 3.6 + 2. || stops);
        } else {
            if !same {
                self.weight = 0.;
            }
            self.track = Some(lead.radar_track_id);
            let room = (lead.d_rel + stopped_equivalence(lead.v_lead) - stop).max(1.);
            let request = 1.1 * ego.powi(2) / (2. * room);
            self.active = (lead.v_lead <= 15. / 3.6 || stops)
                && not_pulling_away
                && closing >= 15. / 3.6
                && lead.d_rel / ego.max(1.) >= 1.5
                && request <= 2.;
            if self.active {
                self.decel = request.max(0.5);
            }
        }
        self.weight = if self.active {
            (self.weight + dt).min(1.)
        } else {
            let weight = self.weight - dt / 0.5;
            if weight > 1e-6 {
                weight
            } else {
                0.
            }
        };
    }

    pub fn cost(&self) -> f64 {
        1. + 4. * self.weight
    }

    pub fn margin(&self, ego: f64, following: f64, stop: f64) -> f64 {
        if self.weight <= 0. {
            return 0.;
        }
        self.weight * (stop + ego.powi(2) / (2. * self.decel) - following).max(0.)
    }
}

#[cfg(test)]
mod tests {
    use super::SafetyGap;

    /// Python prototype values (d3-follow-307b scripts/golden_comfort.py, longitudinal_gap_safe.py with
    /// the 488 closing margin): (lead decel, brake, accel, ego, lead, comfort, desired at 3.5 m).
    /// The first two rows (lead 15 and 12 m/s) carry the early closing boost for a fast lead
    /// (comfort and desired +5.671 m and +6.682 m over the prototype). The 10 m/s row's raw margin
    /// (35 m) is already above the 34 m saturation, so it and the slower rows stay the prototype's.
    const PYTHON_GOLDEN: [(f64, f64, f64, f64, f64, f64, f64); 7] = [
        (
            4.25,
            2.4,
            -0.5,
            16.7,
            15.0,
            12.696881073613344,
            34.60754283831922,
        ),
        (
            4.25,
            2.4,
            -1.0,
            16.7,
            12.0,
            23.457812704274453,
            54.89788623368621,
        ),
        (4.25, 2.4, -2.6, 20.0, 10.0, 36.0, 89.73529411764706),
        (
            4.25,
            2.4,
            -1.0,
            8.0,
            0.0,
            13.733333333333334,
            30.033333333333335,
        ),
        (
            4.25,
            2.4,
            -0.3,
            3.0,
            2.5,
            0.4395833333333334,
            6.129289215686274,
        ),
        (
            6.5,
            2.4,
            0.3,
            12.0,
            14.0,
            3.5999999999999996,
            17.22307692307692,
        ),
        (8.0, 2.4, -3.0, 22.0, 5.0, 62.95, 138.5875),
    ];

    #[test]
    fn comfort_and_desired_match_python_golden() {
        for (lead_decel, brake, accel, ego, lead, comfort, desired) in PYTHON_GOLDEN {
            let gap = SafetyGap::update(lead_decel, 0.05, brake, accel, &mut None).unwrap();
            assert!(
                (gap.comfort(ego, lead) - comfort).abs() < 1e-9,
                "comfort {ego} {lead}: {} vs {comfort}",
                gap.comfort(ego, lead)
            );
            assert!(
                (gap.desired(ego, lead, 3.5) - desired).abs() < 1e-9,
                "desired {ego} {lead}: {} vs {desired}",
                gap.desired(ego, lead, 3.5)
            );
        }
    }

    fn gap() -> SafetyGap {
        SafetyGap::update(4.25, 0.05, 2.4, -1.0, &mut None).unwrap()
    }

    #[test]
    fn a_slow_or_stopped_lead_keeps_the_raw_closing_margin() {
        let gap = gap();
        for lead in [0., 0.5, 2., 5., 7.5, 7.999] {
            for ego in [0., 1., 5., 8., 12., 20., 30.] {
                assert_eq!(
                    gap.closing(ego, lead),
                    gap.raw_closing(ego, lead),
                    "{ego} {lead}"
                );
            }
        }
    }

    #[test]
    fn a_fast_lead_only_raises_the_closing_margin_and_keeps_it_monotonic() {
        let gap = gap();
        for lead in [14., 16., 20., 25.] {
            let mut previous = 0.;
            for step in 0..=400 {
                let ego = lead + f64::from(step) * 0.05;
                let (closing, raw) = (gap.closing(ego, lead), gap.raw_closing(ego, lead));
                assert!(closing >= raw, "boost-only {ego} {lead}: {closing} < {raw}");
                assert!(closing >= previous, "monotonic {ego} {lead}");
                assert!(closing <= raw.max(34.) + 1e-9, "saturates at 34 m");
                previous = closing;
            }
        }
        // Small closing gaps get close to twice the raw margin.
        let raw = gap.raw_closing(15.5, 15.);
        assert!(gap.closing(15.5, 15.) > 1.9 * raw);
    }

    #[test]
    fn the_desired_gap_is_never_shorter_than_with_the_raw_margin() {
        let gap = gap();
        // Above 5.2 m/s the fade is 1, so comfort is comfort time plus closing margin exactly.
        for lead in [0., 6., 8., 10., 12., 14., 20.] {
            for ego in [8., 14., 20., 28.] {
                let raw = gap.comfort_time * ego + gap.raw_closing(ego, lead);
                assert!(gap.comfort(ego, lead) >= raw - 1e-12, "{ego} {lead}");
            }
        }
    }
}
