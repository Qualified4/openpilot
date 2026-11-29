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
        const CLOSING_TIME: f64 = 1.0;
        let (ego, lead) = (ego.max(0.), lead.max(0.));
        let closing_factor = (1. / (2. * self.brake) - 1. / (2. * EGO_DECEL)).max(0.);
        let closing = closing_factor * (ego.powi(2) - lead.powi(2)).max(0.)
            + CLOSING_TIME * (ego - lead).max(0.);
        let fade = 1. - self.fade_weight * (1. - smoothstep((ego - 0.8) / (5.2 - 0.8)));
        (self.comfort_time * ego + closing_share * closing) * fade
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
    const PYTHON_GOLDEN: [(f64, f64, f64, f64, f64, f64, f64); 7] = [
        (
            4.25,
            2.4,
            -0.5,
            16.7,
            15.0,
            7.025833333333332,
            28.93649509803921,
        ),
        (
            4.25,
            2.4,
            -1.0,
            16.7,
            12.0,
            16.77583333333333,
            48.215906862745086,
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
}
