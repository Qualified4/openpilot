//! E1 only changes the first tracked lead. Times are in seconds, distances in metres.
use super::safety_gap::SafetyGap;
use crate::lead::Lead;

#[derive(Default)]
pub(super) struct ElasticGap {
    seconds: f64,
    filtered: f64,
    previous: Option<(u64, i32, f64, usize, f64)>,
    pub fraction: f32,
}

pub(super) struct Sample<'a> {
    pub stamp: u64,
    pub level: usize,
    pub active: bool,
    pub inhibit: bool,
    pub speed: f64,
    pub stop: f64,
    pub lead: &'a Lead,
    pub base: SafetyGap,
    pub lower: SafetyGap,
}

impl ElasticGap {
    pub fn recovering(&self) -> bool {
        self.seconds > 0.
    }
    pub fn update(&mut self, s: Sample<'_>) -> f64 {
        let lead = s.lead;
        let v = s.speed;
        let base = s.base.following(v);
        let cap = (base - s.lower.following(v)).max(0.);
        self.fraction = 0.;
        if s.level == 0
            || s.stamp == 0
            || v < 5.
            || cap <= 0.
            || !cap.is_finite()
            || !lead.radar
            || lead.radar_track_id < 0
            || !lead.valid_for_tuning()
            || lead.fcw
        {
            *self = Self::default();
            return 0.;
        }
        // Keep 0.15 s as headroom for actuator delay
        // if a gradual approach immediately turns into hard braking.
        let limit = (cap - 0.15).max(0.);
        let current = (s.stamp, lead.radar_track_id, lead.d_rel, s.level, base);
        let Some((last, id, d, level, last_base)) = self.previous else {
            self.previous = Some(current);
            return 0.;
        };
        let Some(delta) = s.stamp.checked_sub(last).filter(|dt| *dt <= 200_000_000) else {
            *self = Self::default();
            return 0.;
        };
        let dt = delta as f64 * 1e-9;
        let changed = id != lead.radar_track_id;
        let jump = (d + lead.v_rel * dt - lead.d_rel).abs() >= 1.5;
        if s.level != level {
            if s.active && self.seconds > 0. {
                self.seconds += base - last_base;
            }
            self.filtered = 0.;
        }
        self.seconds = self.seconds.clamp(0., limit);
        let returning = !s.active || changed || jump || s.inhibit || s.level != level;
        if returning {
            self.filtered = 0.;
        }
        if delta != 0 {
            self.previous = Some(current);
            let dv = (v - lead.v_lead).max(0.);
            let distance = |gap: SafetyGap| gap.for_lead(v, lead).desired(v, lead.v_lead, s.stop);
            let raw = ((distance(s.base) - lead.d_rel) / v).clamp(0., cap);
            let decel = (-lead.a_lead_k).max(0.)
                + dv * dv / (2. * (lead.d_rel - distance(s.lower)).max(1.));
            if !returning {
                self.filtered = (self.filtered + dt / (0.5 + dt) * (raw - self.filtered)).min(raw);
            }
            if returning || (decel < 0.6 && dv <= 0.2) {
                self.seconds = (self.seconds - (cap / 8.).min(0.5 / v) * dt).max(0.);
            } else if decel < 0.6 {
                self.seconds += (self.filtered.min(limit) - self.seconds).clamp(0., cap / 1.5 * dt);
            }
        }
        self.seconds = self.seconds.clamp(0., limit);
        if s.active {
            self.fraction = (self.seconds / cap) as f32;
        }
        self.seconds
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn gap(decel: f64, v: f64) -> SafetyGap {
        SafetyGap::update(decel, 0.05, 2.4, 0., &mut None)
            .unwrap()
            .following_profile(v)
    }

    #[test]
    fn approach_hold_release_and_dropouts() {
        let mut e = ElasticGap::default();
        let v = 80. / 3.6;
        let (base, lower) = (gap(5., v), gap(4.25, v));
        let mut lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 7,
            v_lead: 73. / 3.6,
            v_rel: -7. / 3.6,
            ..Default::default()
        };
        let cap = base.following(v) - lower.following(v);
        lead.d_rel = lower.for_lead(v, &lead).desired(v, lead.v_lead, 6.) + 3.3;
        let run = |e: &mut ElasticGap, t: u64, l: &Lead, on: bool, inhibit: bool, speed: f64| {
            e.update(Sample {
                stamp: t * 50_000_000,
                level: 1,
                active: on,
                inhibit,
                speed,
                stop: 6.,
                lead: l,
                base,
                lower,
            })
        };
        for t in 1..=100 {
            run(&mut e, t, &lead, true, false, v);
        }
        assert!(e.fraction > 0.7 && e.seconds <= cap);
        let held = e.seconds;
        lead.a_lead_k = -3.;
        assert_eq!(run(&mut e, 101, &lead, true, false, v), held);
        assert_eq!(run(&mut e, 101, &lead, true, false, v), held);
        lead.radar_track_id += 1;
        let returning = run(&mut e, 102, &lead, true, false, v);
        assert!(returning < held && (held - returning) * v <= 0.0250001);
        assert_eq!(e.filtered, 0.);
        let off = run(&mut e, 103, &lead, false, false, v);
        assert!(off < returning && e.fraction == 0.);
        lead.a_lead_k = 0.;
        assert!(run(&mut e, 104, &lead, true, true, v) < off);
        assert_eq!(e.filtered, 0.);
        assert_eq!(run(&mut e, 103, &lead, true, false, v), 0.);
        for t in 105..=150 {
            run(&mut e, t, &lead, true, false, v);
        }
        assert_eq!(run(&mut e, 156, &lead, true, false, v), 0.);
        for t in 157..=200 {
            run(&mut e, t, &lead, true, false, v);
        }
        assert_eq!(run(&mut e, 201, &lead, true, false, 0.), 0.);
        assert!(e.fraction.is_finite());
    }
    #[test]
    fn lower_bound_including_landing_and_ramp() {
        for v in [0., 0.1, 3., 5., 12., 80. / 3.6, 40.] {
            for settings in crate::following::LEAD_DECELS.windows(2) {
                let lower = gap(settings[0], v);
                let base = gap(settings[1], v);
                assert_eq!(
                    base.compressed(lower, 0.).following(v).to_bits(),
                    base.following(v).to_bits()
                );
                let lead = Lead {
                    v_lead: v * 0.75,
                    a_lead_k: -3.,
                    ..Default::default()
                };
                let floor = lower.for_lead(v, &lead);
                let applied = base.compressed(lower, 20.).for_lead(v, &lead);
                for node in [0., 0.1, 1., 2.5, 10., v] {
                    assert!(
                        applied.stopping_reaction(node, 0.1, -1.)
                            >= floor.stopping_reaction(node, 0.1, -1.)
                    );
                    assert!(
                        applied.desired(node, lead.v_lead, 6.)
                            >= floor.desired(node, lead.v_lead, 6.)
                    );
                }
            }
        }
        let mut inv = Some(1. / 4.25);
        let ramp = SafetyGap::update(8., 0.05, 2.4, 0., &mut inv)
            .unwrap()
            .following_profile(22.);
        let lower = gap(6.5, 22.);
        assert!(ramp.following(22.) < lower.following(22.));
        let mut e = ElasticGap::default();
        let lead = Lead {
            status: true,
            radar: true,
            radar_track_id: 2,
            d_rel: 10.,
            v_lead: 21.,
            ..Default::default()
        };
        for t in 1..30 {
            assert_eq!(
                e.update(Sample {
                    stamp: t * 50_000_000,
                    level: 3,
                    active: true,
                    inhibit: false,
                    speed: 22.,
                    stop: 6.,
                    lead: &lead,
                    base: ramp,
                    lower
                }),
                0.
            );
        }
    }

    #[test]
    fn hdp_preserves_second_lead_and_bounds_combined_relief() {
        use super::super::{safety_gap::Geometry, PlannerMode};
        let v = 22.;
        let (base, lower) = (gap(5., v), gap(4.25, v));
        let mut geometry = Geometry {
            safe: [Some(base); 2],
            predicted_speed: std::array::from_fn(|i| i as f64 * 2.),
            reaction: [[0.9, 1.17]; 13],
            mode: PlannerMode::Acc,
            following: 1.7,
            lead_following: base.following(v),
            brake: 2.4,
            stop: 6.,
        };
        let lead = [[0., 0.5]; 13];
        let second = |g: &Geometry| {
            (0..13)
                .map(|i| {
                    let speed = g.predicted_speed[i];
                    (
                        g.solver_values(i, 1, 0.8),
                        g.target_distance(i, 1),
                        g.comfort(1, speed, 0.5),
                        g.danger(1, speed, 0.8),
                        g.equivalence(1, 0.5),
                    )
                })
                .collect::<Vec<_>>()
        };
        let before = second(&geometry);
        for c in [0.1, 0.4, 0.55] {
            let remaining = (base.following(v) - c - lower.following(v)).max(0.);
            let room =
                geometry.compress_first(base.compressed(lower, c), lower, remaining, &lead, -1.);
            assert_eq!(second(&geometry), before);
            assert_eq!(geometry.lead_following, base.following(v));
            for (i, r) in room.into_iter().enumerate() {
                let speed = geometry.predicted_speed[i];
                let floor = lower.stopping_reaction(speed, 0.5, -1.);
                assert!((0. ..=remaining * speed).contains(&r));
                assert!(geometry.reaction[i][0] * speed - r + 1e-10 >= floor * speed);
                assert!(
                    geometry.safe[0].unwrap().desired(speed, 0.5, 6.) - r + 1e-10
                        >= lower.desired(speed, 0.5, 6.)
                );
            }
        }
    }
}
