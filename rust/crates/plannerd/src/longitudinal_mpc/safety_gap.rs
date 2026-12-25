use super::{
    trajectory::{safe_distance, stopped_equivalence},
    PlannerMode,
};
use crate::following::LEAD_DECELS;
use crate::lead::Lead;
use openpilot_control_policy::math::smoothstep;

const REACTION: f64 = 0.52;
const EGO_DECEL: f64 = 4.;
const MAX_RADAR_AGE_NS: u64 = 200_000_000;
const COMFORT_TIMES: [f64; 4] = [0.05, 0.15, 0.25, 0.35];
// The closing margin grows about 13 m per 1 m/s of closing at 27 m/s, so once a gap opened the
// plan could not close it: on 2026-12-21 the following gap stayed 4-5 m long (1.19-1.41 s) after
// lead taps or a lead speed-up, against 1.04 s at 06:13 with a steady lead.
const SURPLUS_CLOSING_TIME: f64 = 6.;
const MAX_CLOSING_ALLOWANCE: f64 = 0.8;

#[derive(Clone, Copy)]
pub(super) struct SafetyGap {
    inverse_decel: f64,
    pub(super) reaction: f64,
    pub(super) decel: f64,
    pub comfort_time: f64,
    pub brake: f64,
    fade_weight: f64,
    closing_allowance: f64,
}

/// Following time of a gap tier at matched speed (`reaction + comfort_time` of the profile).
pub(super) fn steady_following_time(tier: usize, speed: f64) -> f64 {
    let setting = LEAD_DECELS[tier.min(LEAD_DECELS.len() - 1)];
    let gap = SafetyGap {
        inverse_decel: 1. / setting,
        reaction: REACTION,
        decel: EGO_DECEL,
        comfort_time: openpilot_control_policy::math::interp(setting, &LEAD_DECELS, &COMFORT_TIMES)
            .unwrap_or(COMFORT_TIMES[0]),
        brake: 0.,
        fade_weight: 1.,
        closing_allowance: 0.,
    }
    .following_profile(speed);
    gap.reaction + gap.comfort_time
}

impl SafetyGap {
    /// Build a `SafetyGap` directly from the retained gap-tier index (`0..=3`), separating the
    /// immutable gap-tier base following time curve (`LEAD_DECELS`) from the physical braking
    /// constant (`EGO_DECEL = 4.0 m/s^2`) so deprecated per-tier `LeadDecelGap` overrides cannot
    /// collapse gap-tier differences.
    pub fn for_personality(
        tier_index: usize,
        dt: f64,
        brake: f64,
        accel: f64,
        previous: &mut Option<f64>,
    ) -> Result<Self, crate::Error> {
        let tier_curve = LEAD_DECELS[tier_index.min(LEAD_DECELS.len() - 1)];
        Self::update(tier_curve, dt, brake, accel, previous)
    }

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
            closing_allowance: 0.,
        })
    }

    pub const REACTION: f64 = REACTION;

    // A common braking coefficient cancels at matched speed. Keep the matched-speed
    // time of the level here instead of treating its setting as lead physics.
    pub fn following_profile(mut self, speed: f64) -> Self {
        let time = self.following(speed);
        // The shortest gaps leave less than 0.2 s beyond the reaction time.
        self.comfort_time = 0.20_f64.min(time - REACTION).max(0.);
        self.reaction = time - self.comfort_time;
        self.inverse_decel = 1. / EGO_DECEL;
        self
    }

    pub fn for_lead(mut self, speed: f64, lead: &Lead) -> Self {
        // Blend inverse deceleration, the coefficient of squared speed in
        // both stopping distances. Either braking or closing can restore 4 m/s².
        const SOFT_DECEL: f64 = 6.;
        let closing_speed = speed - lead.v_lead;
        let braking = smoothstep(-lead.a_lead_k - 1.);
        let closing = smoothstep((closing_speed - 1.5) / 1.5);
        self.decel =
            1. / (1. / SOFT_DECEL + braking.max(closing) * (1. / EGO_DECEL - 1. / SOFT_DECEL));
        self.inverse_decel = 1. / self.decel;
        let moving = smoothstep((speed - 3.) / 4.);
        let approaching = smoothstep(closing_speed / 1.5);
        self.reaction += 0.15 * smoothstep((-lead.a_lead_k - 1.5) / 1.2) * moving
            + 0.18 * smoothstep((7. - lead.v_lead) / 4.) * approaching
            + 0.09 * approaching * moving;
        self
    }

    /// Closing speed the comfort margin lets the plan use while the gap holds a surplus over the
    /// desired distance without closing: the surplus spent over 6 s, at most 0.8 m/s. It is zero
    /// while the lead brakes (-0.2 -> -0.6 m/s²), the ego already closes in (0 -> 1 m/s) or the
    /// ego is slow (10 -> 6 m/s), so a braking or approached lead keeps the full margin. Below
    /// 6 m/s it cut the 4ee 12:50 close-gap minimum by 0.25 m. The safety wall (`distance`,
    /// `equivalence`) never sees it.
    pub fn with_closing_allowance(mut self, speed: f64, lead: &Lead, stop: f64) -> Self {
        if ![speed, stop, lead.d_rel, lead.v_lead, lead.a_lead_k]
            .iter()
            .all(|v| v.is_finite())
        {
            return self;
        }
        let lead_speed = lead.v_lead.max(0.);
        let plain = self.distance(speed, stop) - self.equivalence(lead_speed)
            + self.comfort_time * speed.max(0.);
        let allowance = ((lead.d_rel - plain) / SURPLUS_CLOSING_TIME)
            .clamp(0., MAX_CLOSING_ALLOWANCE)
            * smoothstep((lead.a_lead_k + 0.6) / 0.4)
            * smoothstep(1. - (speed - lead.v_lead))
            * smoothstep((speed - 6.) / 4.);
        self.closing_allowance = if allowance.is_finite() { allowance } else { 0. };
        self
    }

    #[allow(dead_code)]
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

    /// Closing margin for an ego at `ego` closing in on a lead at `lead` (both non-negative).
    pub(super) fn raw_closing(self, ego: f64, lead: f64) -> f64 {
        const CLOSING_TIME: f64 = 1.0;
        let closing_factor = (1. / (2. * self.brake) - 1. / (2. * self.decel)).max(0.);
        closing_factor * (ego.powi(2) - lead.powi(2)).max(0.) + CLOSING_TIME * (ego - lead).max(0.)
    }

    /// The raw closing margin, raised early for a fast lead (8 -> 14 m/s blend) so the gap opens
    /// before the late part of the approach instead of peaking the decel there. `x * tanh(...)`
    /// lifts small and mid margins toward 2x and saturates at 34 m; `max` keeps it boost-only, and
    /// below 8 m/s (slow and stopped leads) the raw margin is used unchanged.
    fn closing(self, ego: f64, lead: f64) -> f64 {
        const EARLY_SATURATION: f64 = 34.;
        let lead = lead + self.closing_allowance;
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

#[allow(dead_code)]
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

#[allow(dead_code)]
#[derive(Default)]
pub(super) struct Approach {
    track: Option<i32>,
    active: bool,
    decel: f64,
    weight: f64,
}

#[allow(dead_code)]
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

    fn following(d_rel: f64, v_lead: f64, a_lead_k: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            d_rel,
            v_lead,
            v_rel: v_lead - 27.,
            a_lead_k,
            a_lead_tau: 1.5,
            ..Lead::default()
        }
    }

    fn highway_gap() -> SafetyGap {
        SafetyGap::for_personality(0, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(27.)
    }

    #[test]
    fn a_surplus_gap_lets_the_plan_close_slowly() {
        // 06:05 on 2026-12-21: 27 m/s behind a steady lead with the gap 4-5 m past the target.
        let gap = highway_gap();
        let target = gap.desired(27., 27., 3.5);
        let lead = following(target + 4.8, 27., 0.);
        let open = gap
            .for_lead(27., &lead)
            .with_closing_allowance(27., &lead, 3.5);
        let plain = gap.for_lead(27., &lead);
        assert!((open.closing_allowance - 0.8).abs() < 1e-9);
        // Closing at 0.5 m/s costs no margin instead of several metres.
        assert_eq!(open.comfort(27.5, 27.), open.comfort_time * 27.5);
        assert!(plain.comfort(27.5, 27.) - open.comfort(27.5, 27.) > 4.);
        // The safety wall terms are unchanged.
        assert_eq!(open.distance(27., 3.5), plain.distance(27., 3.5));
        assert_eq!(open.equivalence(27.), plain.equivalence(27.));
        assert_eq!(open.comfort(27., 27.), plain.comfort(27., 27.));
    }

    #[test]
    fn braking_closing_or_no_surplus_keeps_the_full_margin() {
        let gap = highway_gap();
        let target = gap.desired(27., 27., 3.5);
        let allowance = |speed: f64, lead: Lead| {
            gap.for_lead(speed, &lead)
                .with_closing_allowance(speed, &lead, 3.5)
                .closing_allowance
        };
        assert_eq!(allowance(27., following(target + 10., 27., -0.6)), 0.);
        assert_eq!(allowance(28., following(target + 10., 27., 0.)), 0.);
        assert_eq!(allowance(27., following(target, 27., 0.)), 0.);
        assert_eq!(allowance(27., following(f64::NAN, 27., 0.)), 0.);
        // An infinite distance would otherwise clamp to the full 0.8 m/s.
        let mut far = following(f64::INFINITY, 27., 0.);
        assert_eq!(allowance(27., far), 0.);
        far = following(target + 10., f64::INFINITY, 0.);
        assert_eq!(allowance(27., far), 0.);
        far = following(target + 10., 27., f64::INFINITY);
        assert_eq!(allowance(27., far), 0.);
        let slow = gap.desired(6., 6., 3.5);
        assert_eq!(allowance(6., following(slow + 10., 6., 0.)), 0.);
        let half = allowance(27., following(target + 10., 27., -0.4));
        assert!(half > 0. && half < 0.8, "{half}");
    }

    #[test]
    fn acc_presets_match_the_four_following_times() {
        for kph in 20..=160 {
            let speed = f64::from(kph) / 3.6;
            let expected = [
                0.57,
                0.67 + speed * (1. / 8. - 1. / 9.),
                0.77 + speed * (1. / 8. - 1. / 10.4),
                0.87 + speed * (1. / 8. - 1. / 12.),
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
    fn matched_speed_distances_per_gap_level() {
        for (kph, expected) in [
            (10., [5.1, 5.5, 5.9, 6.2]),
            (20., [6.7, 7.7, 8.7, 9.6]),
            (30., [8.3, 10.0, 11.9, 13.6]),
            (40., [9.8, 12.7, 15.6, 18.3]),
            (50., [11.4, 15.5, 19.8, 23.6]),
            (60., [13.0, 18.5, 24.3, 29.6]),
            (80., [16.2, 25.2, 34.9, 43.4]),
            (100., [19.3, 32.8, 47.1, 59.8]),
        ] {
            let speed = kph / 3.6;
            for (tier, metres) in expected.into_iter().enumerate() {
                let distance = 3.5 + speed * super::steady_following_time(tier, speed);
                assert!(
                    (distance - metres).abs() < 0.1,
                    "level {} at {kph} km/h: {distance}",
                    tier + 1
                );
            }
        }
    }

    #[test]
    fn acc_gap_is_monotone_in_setting_and_speed_and_keeps_the_matched_speed_distance() {
        let mut last = [0.; 601];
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
                let setting = crate::parameters::lead_decel(Some((400 + i) as f64), 5.);
                let old = SafetyGap::update(setting, 0.05, 2.4, 0., &mut None).unwrap();
                let gap = old.following_profile(speed).for_lead(speed, &lead);
                let distance = gap.desired(speed, speed, 3.5);
                assert!(
                    distance > shorter && distance > *previous,
                    "setting {setting} at {kph} km/h"
                );
                assert!((distance - 3.5 - speed * gap.following(speed)).abs() < 1e-8);
                assert!((distance - old.desired(speed, speed, 3.5)).abs() < 1e-8);
                shorter = distance;
                *previous = distance;
            }
        }
    }

    #[test]
    fn closing_or_braking_restores_four_and_extends_reaction_time() {
        let g = gap().following_profile(20.);
        let lead = Lead {
            v_lead: 20.,
            status: true,
            d_rel: 25.,
            ..Lead::default()
        };
        assert!((g.for_lead(20., &lead).decel - 6.0).abs() < 1e-9);
        assert!((g.for_lead(23., &lead).decel - 4.).abs() < 1e-9);
        assert!(g.for_lead(23., &lead).reaction > g.reaction);
        for a in [-2., -2.5, -3., -3.5, -4.] {
            let braking = g.for_lead(
                20.,
                &Lead {
                    a_lead_k: a,
                    ..lead
                },
            );
            assert!((braking.decel - 4.).abs() < 1e-9);
            assert!(braking.desired(20., 20., 3.5) >= g.desired(20., 20., 3.5));
        }
    }

    /// Values of an independent Python copy of the prototype formula with the current reaction time,
    /// lead decelerations and comfort times:
    /// (lead decel, brake, accel, ego, lead, comfort, desired at 3.5 m).
    /// The first two rows (lead 15 and 12 m/s) carry the early closing boost for a fast lead. The
    /// 10 m/s row's raw margin (35 m) is already above the 34 m saturation, so it and the slower
    /// rows have none.
    const PYTHON_GOLDEN: [(f64, f64, f64, f64, f64, f64, f64); 7] = [
        (
            4.0,
            2.4,
            -0.5,
            16.7,
            15.0,
            12.696881073613344,
            31.617131073613336,
        ),
        (
            4.0,
            2.4,
            -1.0,
            16.7,
            12.0,
            23.457812704274453,
            52.50306270427444,
        ),
        (4.0, 2.4, -2.6, 20.0, 10.0, 36.0, 87.4),
        (
            4.0,
            2.4,
            -1.0,
            8.0,
            0.0,
            13.733333333333334,
            29.393333333333334,
        ),
        (
            4.0,
            2.4,
            -0.3,
            3.0,
            2.5,
            0.4395833333333334,
            5.843333333333334,
        ),
        (5.2, 2.4, 0.3, 12.0, 14.0, 3.0, 11.893846153846155),
        (6.0, 2.4, -3.0, 22.0, 5.0, 62.95, 136.30666666666667),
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
        SafetyGap::update(4., 0.05, 2.4, -1.0, &mut None).unwrap()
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
