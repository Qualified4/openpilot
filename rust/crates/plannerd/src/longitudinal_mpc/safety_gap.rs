use super::{
    trajectory::{safe_distance, stopped_equivalence},
    PlannerMode,
};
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
    reaction: f64,
    decel: f64,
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
            reaction: REACTION,
            decel: EGO_DECEL,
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

    // A common braking coefficient cancels at matched speed. Encode the old
    // speed-dependent time here instead of treating a setting as lead physics.
    pub fn following_profile(mut self, speed: f64) -> Self {
        let setting = 1. / self.inverse_decel;
        let v = speed.max(0.);
        // Floor the first preset at 0.8 s, then interpolate to the second.
        // Longer gaps retain their original matched-speed following time.
        let first = 0.80_f64.max(0.65 + v / 136.);
        let time = if setting < LEAD_DECELS[0] {
            first + 0.028 * (setting - LEAD_DECELS[0])
        } else if setting < LEAD_DECELS[1] {
            let share = (setting - LEAD_DECELS[0]) / (LEAD_DECELS[1] - LEAD_DECELS[0]);
            first + share * (0.80 + v / 40. - first)
        } else {
            self.following(v)
        };
        self.comfort_time = 0.20;
        self.reaction = time - self.comfort_time;
        self.inverse_decel = 1. / EGO_DECEL;
        self
    }

    pub fn compressed(mut self, lower: Self, seconds: f64) -> Self {
        if seconds > 0. {
            self.reaction = (self.reaction - seconds).max(lower.reaction);
        }
        self
    }

    pub fn for_lead(mut self, speed: f64, lead: &Lead) -> Self {
        let moving = smoothstep((speed - 3.) / 4.);
        let approaching = smoothstep((speed - lead.v_lead) / 1.5);
        self.reaction += 0.15 * smoothstep((-lead.a_lead_k - 1.5) / 1.2) * moving
            + 0.18 * smoothstep((7. - lead.v_lead) / 4.) * approaching
            + 0.09 * approaching * moving;
        self
    }

    pub fn stopping_reaction(self, ego: f64, lead: f64, accel: f64) -> f64 {
        self.reaction * (1. - 0.92 * landing_weight(ego, lead, accel))
    }

    pub fn following(self, ego: f64) -> f64 {
        (self.reaction
            + self.comfort_time
            + ego.max(0.) * (1. / (2. * self.decel) - self.inverse_decel / 2.))
            .max(0.)
    }

    pub fn distance(self, ego: f64, stop: f64) -> f64 {
        safe_distance(ego, self.reaction, self.decel, stop)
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

    /// Room to slow to the lead at the comfort brake, on top of what `distance` already holds.
    fn closing(self, ego: f64, lead: f64) -> f64 {
        const CLOSING_TIME: f64 = 1.0;
        let closing_factor = (1. / (2. * self.brake) - 1. / (2. * self.decel)).max(0.);
        closing_factor * (ego.powi(2) - lead.powi(2)).max(0.) + CLOSING_TIME * (ego - lead).max(0.)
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
    pub mode: PlannerMode,
    pub following: f64,
    pub lead_following: f64,
    pub brake: f64,
    pub stop: f64,
}

impl Geometry {
    /// Return the room left for all other relaxations at each solver node.
    pub fn compress_first(
        &mut self,
        gap: SafetyGap,
        floor: SafetyGap,
        remaining: f64,
        lead: &[[f64; 2]; 13],
        acceleration: f64,
    ) -> [f64; 13] {
        self.safe[0] = Some(gap);
        std::array::from_fn(|i| {
            let v = self.predicted_speed[i].max(0.);
            let vl = lead[i][1];
            let reaction = gap.stopping_reaction(v, vl, acceleration);
            let lower_reaction = floor.stopping_reaction(v, vl, acceleration);
            self.reaction[i][0] = reaction.max(lower_reaction);
            let physical =
                (gap.desired(v, vl, self.stop) - floor.desired(v, vl, self.stop)).max(0.);
            (remaining * v)
                .min(physical)
                .min((reaction - lower_reaction).max(0.) * v)
        })
    }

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
            self.safe[lead].map_or(EGO_DECEL, |gap| gap.decel),
            self.stop,
        )
    }

    pub fn solver_values(&self, node: usize, column: usize, fallback: f64) -> [f64; 3] {
        if let Some(Some(gap)) = self.safe.get(column) {
            [self.reaction[node][column], 1., gap.decel]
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
    use super::{Lead, SafetyGap, LEAD_DECELS};
    use crate::types::Personality;

    #[test]
    fn acc_presets_match_the_four_following_times() {
        for kph in 20..=160 {
            let speed = f64::from(kph) / 3.6;
            let expected = [
                (0.65 + speed / 136.).max(0.80),
                0.80 + speed / 40.,
                0.90 + speed * (1. / 8. - 1. / 13.),
                0.95 + speed / 16.,
            ];
            for (personality, time) in [
                Personality::Aggressive,
                Personality::Standard,
                Personality::Relaxed,
                Personality::MoreRelaxed,
            ]
            .into_iter()
            .zip(expected)
            {
                let setting = LEAD_DECELS[personality.index()];
                let gap = SafetyGap::update(setting, 0.05, 2.4, 0., &mut None)
                    .unwrap()
                    .following_profile(speed);
                assert!(
                    (gap.following(speed) - time).abs() < 1e-10,
                    "{personality:?} at {kph} km/h"
                );
            }
        }
    }

    #[test]
    fn acc_gap_is_monotone_for_all_stored_settings_and_preserves_long_gaps() {
        let mut last = [0.; 701];
        for kph in 20..=160 {
            let speed = f64::from(kph) / 3.6;
            let lead = Lead {
                v_lead: speed,
                status: true,
                d_rel: 60.,
                ..Lead::default()
            };
            let mut shorter = 0.;
            for (i, previous) in last.iter_mut().enumerate() {
                let setting = crate::parameters::lead_decel(Some((300 + i) as f64), 5.);
                let old = SafetyGap::update(setting, 0.05, 2.4, 0., &mut None).unwrap();
                let gap = old.following_profile(speed).for_lead(speed, &lead);
                let distance = gap.desired(speed, speed, 3.5);
                assert!(
                    distance > shorter && distance > *previous,
                    "setting {setting} at {kph} km/h"
                );
                assert!((distance - 3.5 - speed * gap.following(speed)).abs() < 1e-8);
                if setting >= 5. {
                    assert!((distance - old.desired(speed, speed, 3.5)).abs() < 1e-8);
                }
                if setting == 4.25 {
                    assert!(distance + 1e-8 >= old.desired(speed, speed, 3.5));
                }
                shorter = distance;
                *previous = distance;
            }
        }
    }

    #[test]
    fn closing_or_braking_never_shortens_the_gap() {
        let g = gap().following_profile(20.);
        let lead = Lead {
            v_lead: 20.,
            status: true,
            d_rel: 25.,
            ..Lead::default()
        };
        assert!(g.for_lead(23., &lead).reaction > g.reaction);
        for a in [-2., -2.5, -3., -3.5, -4.] {
            let lead = Lead {
                a_lead_k: a,
                ..lead
            };
            let braking = g.for_lead(20., &lead);
            assert!(braking.desired(20., 20., 3.5) >= g.desired(20., 20., 3.5));
        }
    }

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
            28.936495098039206,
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

    fn gap() -> SafetyGap {
        SafetyGap::update(4.25, 0.05, 2.4, -1.0, &mut None).unwrap()
    }

    #[test]
    fn one_formula_sets_the_closing_room_at_every_speed() {
        for kph in 20..=160 {
            let speed = f64::from(kph) / 3.6;
            let gap = gap().following_profile(speed);
            let matched = gap.desired(speed, speed, 3.5);
            for step in 0..=100 {
                let lead = speed * f64::from(step) / 100.;
                let room = (speed.powi(2) - lead.powi(2)) / (2. * 2.4) + speed - lead;
                let extra = gap.desired(speed, lead, 3.5) - matched;
                assert!((extra - room).abs() < 1e-9, "{kph} km/h, lead {lead}");
            }
        }
    }
}
