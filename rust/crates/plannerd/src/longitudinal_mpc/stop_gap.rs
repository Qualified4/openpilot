#![allow(dead_code)]
use crate::{lead::Lead, radar::Radar};
use openpilot_control_policy::math::smoothstep;

const MAX_EXTRA_WEIGHT: f64 = 19.;

#[derive(serde::Deserialize)]
pub(crate) struct StopGapSample {
    pub enabled: bool,
    pub lead_status: bool,
    pub lead_sets_stop: bool,
    pub v_ego: f64,
    pub lead_end_speed: f64,
    pub gap_excess: f64,
    pub dt: f64,
    #[serde(default = "default_lamp")]
    pub a_lamp: f64,
}

fn default_lamp() -> f64 {
    -0.45
}

/// Speed cost for a slow lead that still binds at the end of the ACC horizon.
pub(super) fn stop_speed_weight(speed: f64, stop: f64, lead: &Lead) -> f64 {
    (58. + 142. * smoothstep(1.3 - speed))
        * smoothstep((3.1 - speed) / 1.5)
        * smoothstep((0.75 - lead.v_lead) / 0.65)
        * smoothstep((stop + 4.8 - lead.d_rel) / 1.5)
}

/// A brief loss of a stationary lead is not evidence of an open road.
/// Count fixed MPC ticks to avoid rounding the two-second boundary up.
#[derive(Default)]
pub(super) struct StopGrace {
    missing_ticks: Option<u32>,
}

impl StopGrace {
    pub fn reset(&mut self) {
        self.missing_ticks = None;
    }

    pub fn cruise(
        &mut self,
        enabled: bool,
        radar: &Radar,
        speed: f64,
        stop: f64,
        cruise: f64,
        dt: f64,
    ) -> f64 {
        if !enabled || radar.has_lead() {
            // A returning lead takes precedence immediately. Only arm a new
            // hold when both vehicles are virtually stationary and close.
            let stopped = enabled
                && speed < 0.35
                && [&radar.lead_one, &radar.lead_two].into_iter().any(|lead| {
                    lead.valid_for_tuning() && lead.v_lead.abs() < 0.3 && lead.d_rel < stop + 2.5
                });
            self.missing_ticks = stopped.then_some(0);
            return cruise;
        }
        let Some(ticks) = &mut self.missing_ticks else {
            return cruise;
        };
        *ticks = ticks.saturating_add(1);
        let launch = (f64::from(*ticks) * dt - 2.).max(0.);
        let target = 0.12 * launch.powi(2);
        if target >= cruise && cruise > 0. {
            self.missing_ticks = None;
        }
        target.min(cruise)
    }
}

pub(crate) struct StopGapWeight {
    lead: Option<(usize, bool, i32)>,
    factor: f64,
}

impl Default for StopGapWeight {
    fn default() -> Self {
        Self {
            lead: None,
            factor: 1.,
        }
    }
}

impl StopGapWeight {
    pub(super) fn select_lead(&mut self, key: (usize, bool, i32)) {
        if self.lead != Some(key) {
            *self = Self::default();
            self.lead = Some(key);
        }
    }

    pub(crate) fn update(&mut self, i: &StopGapSample) -> f64 {
        if !i.enabled || !i.dt.is_finite() || i.dt <= 0. {
            *self = Self::default();
            return 1.;
        }
        let avoid_creep = 0. < i.gap_excess
            && i.gap_excess <= 0.90
            && (0. ..=1.8).contains(&i.v_ego)
            && i.a_lamp.is_finite()
            && i.a_lamp < -0.1
            && i.v_ego.powi(2) / (2. * i.a_lamp.abs()) < i.gap_excess - 0.10;
        let target = if i.lead_status
            && !avoid_creep
            && i.lead_sets_stop
            && [i.v_ego, i.lead_end_speed, i.gap_excess]
                .into_iter()
                .all(f64::is_finite)
            && i.lead_end_speed < 1.
            && i.gap_excess <= 2.
        {
            // Same interpolation (including the operation order) as NumPy on [6, 12].
            let weight = if i.v_ego <= 6. {
                1.
            } else if i.v_ego >= 12. {
                0.
            } else {
                (-1. / 6.) * (i.v_ego - 6.) + 1.
            };
            1. + MAX_EXTRA_WEIGHT * weight
        } else {
            1.
        };
        if target > self.factor {
            self.factor = target.min(self.factor + MAX_EXTRA_WEIGHT * i.dt);
        } else if target < self.factor {
            self.factor = target.max(self.factor - MAX_EXTRA_WEIGHT * i.dt / 0.60);
        }
        self.factor
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standstill_planning::*;
    use serde_json::Value;

    fn stopped_radar() -> Radar {
        Radar {
            lead_two: Lead {
                status: true,
                d_rel: 3.5,
                ..Lead::default()
            },
            ..Radar::default()
        }
    }

    #[test]
    fn loss_holds_two_seconds_then_rolls_up_to_cruise() {
        let mut state = StopGrace::default();
        let missing = Radar::default();
        let mut tick = |radar, cruise| state.cruise(true, radar, 0., 3.5, cruise, 0.05);
        let stopped = stopped_radar();
        assert_eq!(tick(&missing, 25.), 25.);
        assert_eq!(tick(&stopped, 25.), 25.);
        for i in 1..=40 {
            assert_eq!(
                tick(&missing, if i == 1 { 0. } else { 25. }),
                0.,
                "tick {i}"
            );
        }
        let mut previous = 0.;
        for i in 1..=289 {
            let speed = tick(&missing, 25.);
            assert!((speed - (0.12 * (f64::from(i) * 0.05).powi(2)).min(25.)).abs() < 1e-10);
            assert!(speed > previous);
            previous = speed;
        }
        assert_eq!(previous, 25.);
        assert_eq!(tick(&missing, 30.), 30.);
    }

    #[test]
    fn sighting_reset_or_disengagement_cancels_hold_and_ramp_immediately() {
        let missing = Radar::default();
        let stopped = stopped_radar();
        let mut moving = stopped;
        moving.lead_two.v_lead = 1.;
        for ticks in [1, 50] {
            let mut state = StopGrace::default();
            let mut tick = |enabled, radar| state.cruise(enabled, radar, 0., 3.5, 25., 0.05);
            for (enabled, radar) in [(true, &moving), (false, &missing), (false, &stopped)] {
                assert_eq!(tick(true, &stopped), 25.);
                for _ in 0..ticks {
                    assert!(tick(true, &missing) < 25.);
                }
                assert_eq!(tick(enabled, radar), 25.);
                assert_eq!(tick(true, &missing), 25.);
            }
            assert_eq!(tick(true, &stopped), 25.);
            assert_eq!(tick(true, &missing), 0.);
            assert_eq!(tick(true, &stopped), 25.);
            for _ in 0..ticks {
                assert!(tick(true, &missing) < 25.);
            }
            state.reset();
            assert_eq!(state.cruise(true, &missing, 0., 3.5, 25., 0.05), 25.);
        }
    }

    #[test]
    fn speed_cost_fades_on_departure_and_distant_leads_do_not_arm_a_hold() {
        let mut radar = stopped_radar();
        assert_eq!(stop_speed_weight(0., 3.5, &radar.lead_two), 200.);
        assert_eq!(stop_speed_weight(3.1, 3.5, &radar.lead_two), 0.);
        radar.lead_two.v_lead = 0.75;
        assert_eq!(stop_speed_weight(0., 3.5, &radar.lead_two), 0.);
        radar.lead_two.v_lead = 0.;
        radar.lead_two.d_rel = 10.;
        assert_eq!(stop_speed_weight(0., 3.5, &radar.lead_two), 0.);
        let mut state = StopGrace::default();
        state.cruise(true, &radar, 0., 3.5, 25., 0.05);
        assert_eq!(
            state.cruise(true, &Radar::default(), 0., 3.5, 25., 0.05),
            25.
        );
    }

    #[test]
    #[ignore = "requires the pinned stage3 golden_vectors directory"]
    fn planner_golden_vectors() {
        let root = std::path::PathBuf::from(
            std::env::var_os("UNIFIED_LONG_GOLDEN_DIR").expect("golden directory"),
        );
        let open = |name| std::fs::File::open(root.join(name)).unwrap();
        let manifest: Value = serde_json::from_reader(open("manifest.json")).unwrap();
        let file = &manifest["planner_helpers_file"];
        let value: Value = serde_json::from_reader(open(file["file"].as_str().unwrap())).unwrap();
        let mut total = 0;
        let mut failed = 0;
        for (group, count_key, count) in [
            ("alpha_and_settle_cases", "n_alpha_cases", 420),
            ("anchor_cases", "n_anchor_cases", 1500),
            ("stop_gap_ramp_cases", "n_stop_gap_cases", 100),
        ] {
            let cases = value[group].as_array().unwrap();
            assert_eq!(cases.len(), count);
            assert_eq!(file[count_key].as_u64().unwrap(), count as u64);
            let mut maximum = std::collections::BTreeMap::<&str, (f64, usize)>::new();
            let mut mismatches = 0;
            let mut weight = StopGapWeight::default();
            for (index, case) in cases.iter().enumerate() {
                let number = |key| {
                    let number = case[key].as_f64().unwrap();
                    assert!(number.is_finite(), "{group}:{index}:{key}");
                    number
                };
                let mut bad = false;
                let mut compare = |key, actual: f64| {
                    let expected = number(key);
                    let error = (expected - actual).abs();
                    let max = maximum.entry(key).or_default();
                    if error > max.0 {
                        *max = (error, index);
                    }
                    if !actual.is_finite() || error > 1e-12 {
                        bad = true;
                        eprintln!("{group}:{index}:{key}: rust={actual}, expected={expected}, input={case}");
                    }
                };
                match group {
                    "alpha_and_settle_cases" => {
                        let ego = number("v_ego");
                        let stop = number("d_stop_cfg");
                        let lead = Lead {
                            status: true,
                            d_rel: number("d_rel"),
                            v_lead: number("v_lead"),
                            ..Lead::default()
                        };
                        compare(
                            "alpha_depart",
                            lead_departure_confidence(ego, lead.d_rel, lead.v_lead, stop),
                        );
                        compare("beta_roll", rolling_approach_weight(ego));
                        compare(
                            "settle_cap_a_des_neg",
                            stopping_queue_settle_cap(1.6, -0.34, ego, &lead, stop, true),
                        );
                        compare(
                            "settle_cap_a_des_pos",
                            stopping_queue_settle_cap(1.6, 0.40, ego, &lead, stop, true),
                        );
                    }
                    "anchor_cases" => {
                        let [speed, accel] = anchor_standstill(
                            [number("v_desired"), number("a_desired")],
                            number("v_ego"),
                            number("a_act"),
                            case["reset_state"].as_bool().unwrap(),
                            case["gas_pressed"].as_bool().unwrap(),
                        );
                        compare("v_out", speed);
                        compare("a_out", accel);
                    }
                    _ => {
                        let input: StopGapSample = serde_json::from_value(case.clone()).unwrap();
                        assert_eq!(case["tick"].as_u64().unwrap(), index as u64);
                        for field in ["v_ego", "lead_end_speed", "gap_excess", "dt"] {
                            number(field);
                        }
                        compare("factor", weight.update(&input));
                    }
                }
                mismatches += usize::from(bad);
            }
            println!("{group} cases={count} mismatches={mismatches} max_abs_and_case={maximum:?}");
            total += count;
            failed += mismatches;
        }
        println!("planner_cases={total} mismatches={failed}");
        assert_eq!(
            manifest["total_planner_helper_cases"].as_u64().unwrap(),
            total as u64
        );
        assert_eq!(total, 2020);
        assert_eq!(failed, 0);
    }

    #[test]
    fn stop_gap_decays_then_resets_for_a_new_identity_or_manual_control() {
        let mut weight = StopGapWeight::default();
        let mut input = StopGapSample {
            enabled: true,
            lead_status: true,
            lead_sets_stop: true,
            v_ego: 4.,
            lead_end_speed: 0.,
            gap_excess: 2.,
            dt: 0.05,
            a_lamp: -0.45,
        };
        weight.select_lead((0, true, 5));
        for _ in 0..21 {
            weight.update(&input);
        }
        assert_eq!(weight.update(&input), 20.);
        input.lead_end_speed = 1.;
        assert!((weight.update(&input) - (20. - 19. * 0.05 / 0.60)).abs() < 1e-12);
        for _ in 0..12 {
            weight.update(&input);
        }
        assert_eq!(weight.update(&input), 1.);
        weight.select_lead((0, true, 6));
        input.lead_end_speed = 0.;
        assert_eq!(weight.update(&input), 1. + 19. * 0.05);
        input.enabled = false;
        assert_eq!(weight.update(&input), 1.);
    }
}
