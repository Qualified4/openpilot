use crate::{
    carrot::{self, CarrotPlanner},
    coasting::CruiseCoastingPlan,
    idm,
    longitudinal_mpc::{LongitudinalMpc, Reference},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    types::{MpcSource, PlannerMode},
    Error,
};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::{drive::TIMES, math::interp};
use openpilot_runtime_core::filters::FirstOrderFilter;
use std::path::Path;

mod bump_release;
mod coasting;
mod target;
mod update;

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Vehicle {
    #[serde(default)]
    pub safety_distance: bool,
    #[serde(default)]
    pub longitudinal_actuator_delay: f64,
    pub longitudinal_control: bool,
    pub volkswagen_meb: bool,
    /// carrot `create_tesla_traffic_stop`: Tesla, openpilot longitudinal,
    /// not dashcam-only, CAN_TRAFFIC_STOP.
    pub tesla_traffic_stop: bool,
}

pub struct Input<'a> {
    pub carrot: carrot::Input<'a>,
    pub enabled: bool,
    /// Monotonic planner clock, including the injected clock in replay.
    pub tick_ns: u64,
    pub roll: f64,
    pub experimental: bool,
    pub control_state: LongControlState,
    pub force_deceleration: bool,
    /// A collision warning or emergency braking is active in this frame.
    pub emergency: bool,
    pub actuator_accel: f64,
    pub pitch_rad: f64,
    pub desired_curvature: f64,
    pub curvature: f64,
    pub coasting_checks: bool,
    pub navigation_seen: bool,
    /// carState fields and `teslaTrafficControl` for the stop-line constraint.
    pub tesla: crate::tesla_traffic_stop::Car,
    /// `carControl.longActive` and all checks of carState, carControl,
    /// selfdriveState, controlsState and modelV2.
    pub long_active_checks: bool,
    /// Current lead and ego measurements, drive gear, and no driver cancel.
    pub lead_tuning_checks: bool,
    /// radarState is current and its radar reports no fault.
    pub radar_valid: bool,
    /// The leads as radarState and the fast radar overlay report them, before any with broken
    /// values is dropped.
    pub reported: [Radar; 2],
    pub hdp_enabled: bool,
    pub hdp_fresh: bool,
    pub safety_sample_ns: u64,
    /// carState `logMonoTime`-domain now (boot time ns).
    pub boot_ns: u64,
}

pub struct LongitudinalPlanner {
    was_autospeed: bool,
    returning_to_idm: bool,
    autospeed: crate::autospeed::State,
    last_tick_ns: u64,
    vehicle: Vehicle,
    pub mode: PlannerMode,
    idm: idm::Engine,
    pub idm_log: idm::Log,
    idm_status: idm::Status,
    /// A line for the log. The caller takes it after each update.
    pub note: Option<String>,
    pub hdp_active: bool,
    pub hdp_level: u8,
    pub mpc: LongitudinalMpc,
    pub fcw: bool,
    dt: f64,
    pub desired_acceleration: f64,
    desired_speed: FirstOrderFilter,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    track_ids: [i32; 2],
    pub track_frames: [u64; 2],
    pub speed_trajectory: [f64; 17],
    pub accel_trajectory: [f64; 17],
    pub jerk_trajectory: [f64; 17],
    pub cluster_ratio: f64,
    pub cruise_kph: f64,
    coasting: CruiseCoastingPlan,
    pub coasting_percent: i32,
    pub coasting_target: f64,
    tesla_stop: Option<crate::tesla_traffic_stop::TeslaTrafficStop>,
    pub tesla_decision: Option<crate::tesla_traffic_stop::Decision>,
    tesla_blended: bool,
    /// The last speed bump crossing that was handled.
    bump_released: Option<u32>,
}

impl LongitudinalPlanner {
    pub fn load(
        vehicle: Vehicle,
        directory: &Path,
        speed: f64,
        acceleration: f64,
        dt: f64,
    ) -> Result<Self, Error> {
        let tesla_stop = vehicle
            .tesla_traffic_stop
            .then(crate::tesla_traffic_stop::TeslaTrafficStop::default);
        Ok(Self {
            tesla_stop,
            tesla_decision: None,
            tesla_blended: false,
            bump_released: None,
            was_autospeed: false,
            returning_to_idm: false,
            autospeed: Default::default(),
            last_tick_ns: 0,
            vehicle,
            mode: PlannerMode::Acc,
            idm: idm::Engine::new(dt),
            idm_log: idm::Log::default(),
            idm_status: idm::Status::Ok,
            note: None,
            hdp_active: false,
            hdp_level: 0,
            mpc: LongitudinalMpc::load(directory, dt)?,
            fcw: false,
            dt,
            desired_acceleration: acceleration,
            desired_speed: FirstOrderFilter::new(speed, 2., dt, true),
            target_acceleration: 0.,
            base_acceleration: 0.,
            target_speed: 0.,
            target_jerk: 0.,
            should_stop: false,
            track_ids: [-1; 2],
            track_frames: [0; 2],
            speed_trajectory: [0.; 17],
            accel_trajectory: [0.; 17],
            jerk_trajectory: [0.; 17],
            cluster_ratio: 1.,
            cruise_kph: 0.,
            coasting: CruiseCoastingPlan::default(),
            coasting_percent: 0,
            coasting_target: 0.,
        })
    }

    pub fn parse_model(model: &Model) -> Result<Reference, Error> {
        let mut result = Reference {
            x: [0.; 13],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 13],
        };
        if model.position.x.len() == 33
            && model.velocity.x.len() == 33
            && model.acceleration.x.len() == 33
        {
            for (i, time) in crate::longitudinal_mpc::TIMES.iter().enumerate() {
                result.x[i] = interp(*time, &TIMES, &model.position.x)?;
                result.speed[i] = interp(*time, &TIMES, &model.velocity.x)?;
                result.acceleration[i] = interp(*time, &TIMES, &model.acceleration.x)?;
            }
        }
        Ok(result)
    }

    /// Share of the next lower gap setting's difference that HDP uses now.
    pub fn gap_elastic(&self) -> f32 {
        if self.hdp_active && self.mpc.source != MpcSource::Lead1 {
            self.idm.elastic() as f32
        } else {
            0.
        }
    }

    fn update_tracks(&mut self, radar: &Radar) {
        for (index, lead) in [&radar.lead_one, &radar.lead_two].into_iter().enumerate() {
            let id = if lead.status && lead.radar && lead.radar_track_id >= 0 {
                lead.radar_track_id
            } else {
                -1
            };
            if id >= 0 && id == self.track_ids[index] {
                self.track_frames[index] += 1;
            } else if id >= 0 {
                self.track_ids[index] = id;
                self.track_frames[index] = 1;
            } else {
                self.track_ids[index] = -1;
                self.track_frames[index] = 0;
            }
        }
    }

    fn set_speed_filter(&mut self, value: f64) {
        self.desired_speed = FirstOrderFilter::new(value, 2., self.dt, true);
    }
}

#[cfg(test)]
mod autospeed_tests {
    use super::*;
    use crate::{car_state::CarState, carrot::Navigation, lead::Lead, types::Personality};

    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(if key == "AutoNaviSpeedDecelRate" {
                120
            } else {
                0
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    struct Drive {
        planner: LongitudinalPlanner,
        carrot: CarrotPlanner,
        car: CarState,
        radar: Radar,
        model: Model,
        personality: Personality,
        emergency: bool,
        force: bool,
        nav: Option<Navigation>,
        tesla: crate::tesla_traffic_stop::Car,
        off: bool,
    }

    impl Drive {
        fn new(speed: f64) -> Result<Self, Error> {
            let directory = std::env::var_os("PLANNER_ACADOS")
                .expect("set PLANNER_ACADOS to the pinned solver directory");
            let vehicle = Vehicle {
                longitudinal_control: true,
                safety_distance: true,
                volkswagen_meb: false,
                tesla_traffic_stop: false,
                longitudinal_actuator_delay: 0.2,
            };
            let mut model = Model::default();
            model.velocity.x = vec![speed; 33];
            model.position.t = TIMES.to_vec();
            model.position.x = TIMES.map(|t| t * speed).to_vec();
            model.position.y = vec![0.; 33];
            model.action.desired_acceleration = 1.5;
            Ok(Self {
                planner: LongitudinalPlanner::load(
                    vehicle,
                    Path::new(&directory),
                    speed,
                    0.,
                    0.05,
                )?,
                carrot: CarrotPlanner::new(&mut Settings)?,
                car: CarState {
                    v_ego: speed,
                    v_cruise: 120.,
                    v_clu_ratio: 1.,
                    ..Default::default()
                },
                radar: Radar::default(),
                model,
                personality: Personality::Standard,
                emergency: false,
                force: false,
                nav: None,
                tesla: Default::default(),
                off: false,
            })
        }

        fn step(&mut self, experimental: bool) -> Result<f64, Error> {
            let boot_ns = self.planner.last_tick_ns + 50_000_000;
            let input = Input {
                carrot: carrot::Input {
                    car: &self.car,
                    model: &self.model,
                    radar: &self.radar,
                    personality: self.personality,
                    navigation: self.nav.as_ref(),
                    navigation_receive_time: None,
                    lane_valid: false,
                    model_ns: boot_ns,
                    radar_ns: boot_ns,
                    pose_ns: boot_ns,
                    pose_valid: false,
                    yaw_rate: 0.,
                },
                enabled: true,
                experimental,
                tick_ns: boot_ns,
                roll: 0.,
                control_state: if self.off {
                    LongControlState::Off
                } else {
                    LongControlState::Pid
                },
                force_deceleration: self.force,
                emergency: self.emergency,
                actuator_accel: self.car.a_ego,
                pitch_rad: 0.,
                desired_curvature: 0.,
                curvature: 0.,
                coasting_checks: false,
                navigation_seen: self.nav.is_some(),
                tesla: crate::tesla_traffic_stop::Car {
                    sample: if self.tesla.valid { boot_ns } else { 0 },
                    v_ego: self.car.v_ego,
                    ..self.tesla.clone()
                },
                long_active_checks: true,
                lead_tuning_checks: true,
                radar_valid: true,
                reported: [self.radar; 2],
                hdp_enabled: false,
                hdp_fresh: true,
                safety_sample_ns: boot_ns,
                boot_ns,
            };
            self.planner.update(
                &input,
                &mut self.carrot,
                &mut Settings,
                &mut || 1.,
                &mut || 1.,
                false,
            )?;
            assert_eq!(self.planner.mpc.solution_status, 0);
            if self.planner.was_autospeed {
                assert_eq!(self.planner.target_speed, self.car.v_ego);
                assert!(!self.planner.hdp_active);
                assert!((-3.5..=2.).contains(&self.planner.target_acceleration));
            }
            Ok(self.planner.target_acceleration)
        }
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_following_closed_loop() -> Result<(), Error> {
        for level in [0, 1, 3] {
            for kph in [50., 100.] {
                let v = kph / 3.6;
                let mut d = Drive::new(v)?;
                d.personality = Personality::try_from(level)?;
                let gap = 3.5 + v * idm::spacing::time(level as usize, v);
                d.radar.lead_one = Lead {
                    status: true,
                    radar: true,
                    d_rel: gap,
                    v_lead: v,
                    v_lead_k: v,
                    model_prob: 1.,
                    a_lead_tau: 1.5,
                    ..Default::default()
                };
                for _ in 0..10 {
                    d.step(false)?;
                }
                for active in [true, false] {
                    let mut low = 2f64;
                    let mut closest = gap;
                    for i in 0..60 {
                        let previous = d.planner.target_acceleration;
                        let a = d.step(active)?;
                        if i == 0 {
                            assert_eq!(active, d.planner.was_autospeed);
                            assert!(
                                (-0.150001..=0.075001).contains(&(a - previous)),
                                "step {}",
                                a - previous
                            );
                        }
                        d.car.a_ego = a;
                        d.car.v_ego += a * 0.05;
                        d.radar.lead_one.d_rel += (v - d.car.v_ego) * 0.05;
                        d.radar.lead_one.v_rel = v - d.car.v_ego;
                        low = low.min(a);
                        closest = closest.min(d.radar.lead_one.d_rel);
                    }
                    eprintln!(
                        "level {} {kph} km/h auto {active} min {low:.3} gap {gap:.2} -> {:.2}",
                        level + 1,
                        d.radar.lead_one.d_rel
                    );
                    assert!(low >= -2. && closest >= gap - 1.);
                }
            }
        }
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_warning_and_braking() -> Result<(), Error> {
        let mut d = Drive::new(15.)?;
        d.planner.target_acceleration = -3.8;
        d.step(true)?;
        assert!(!d.planner.was_autospeed);
        d.emergency = true;
        d.step(true)?;
        assert!(!d.planner.was_autospeed);
        d.emergency = false;
        d.planner.fcw = true;
        d.step(true)?;
        assert!(!d.planner.was_autospeed && !d.planner.fcw);
        d.step(true)?;
        assert!(d.planner.was_autospeed);
        d.emergency = true;
        d.model.action.desired_acceleration = -4.;
        assert_eq!(d.step(false)?, -3.5);
        assert!(d.planner.was_autospeed);
        d.emergency = false;
        d.step(false)?;
        assert!(d.planner.was_autospeed);
        d.model.action.desired_acceleration = 1.;
        d.radar.lead_one = Lead {
            status: true,
            model_prob: 1.,
            d_rel: 0.1,
            v_lead: 15.,
            a_lead_tau: 1.5,
            ..Default::default()
        };
        for _ in 0..3 {
            d.step(true)?;
        }
        assert!(d.planner.fcw);
        d.radar = Radar::default();
        d.step(true)?;
        assert!(!d.planner.fcw);
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_camera() -> Result<(), Error> {
        let mut speeds = [0.; 2];
        for (i, active) in [false, true].into_iter().enumerate() {
            let mut d = Drive::new(100. / 3.6)?;
            d.car.v_cruise = 100.;
            let mut distance = 350f64;
            let mut lowest = 0f64;
            for _ in 0..600 {
                let limit =
                    ((50f64 / 3.6).powi(2) + 2. * 1.2 * (distance - 6. * 50. / 3.6).max(0.)).sqrt();
                d.nav = Some(Navigation {
                    desired_speed: limit * 3.6,
                    ..Default::default()
                });
                let a = d.step(active)?;
                lowest = lowest.min(a);
                d.car.a_ego = a;
                d.car.v_ego += a * 0.05;
                distance -= d.car.v_ego * 0.05;
                if distance <= 0. {
                    break;
                }
            }
            speeds[i] = d.car.v_ego * 3.6;
            eprintln!(
                "camera auto {active} speed {:.3} min {lowest:.3}",
                speeds[i]
            );
            assert!(distance <= 0. && lowest < -0.5);
        }
        assert!(speeds[1] <= 50.5 && speeds[1] <= speeds[0] + 0.5);
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_restores_prepare_weights_and_guards() -> Result<(), Error> {
        let mut d = Drive::new(5. / 3.6)?;
        d.planner.vehicle.longitudinal_control = false;
        d.step(true)?;
        assert!(!d.planner.was_autospeed);
        d.planner.vehicle.longitudinal_control = true;
        d.step(true)?;
        assert!(!d.planner.mpc.legacy_weights());
        d.carrot.x_state = carrot::XState::E2ePrepare;
        d.step(false)?;
        assert_eq!(d.planner.mode, PlannerMode::Blended);
        assert!(!d.planner.was_autospeed && d.planner.mpc.legacy_weights());
        d.step(true)?;
        assert!(d.planner.was_autospeed && !d.planner.mpc.legacy_weights());
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_real_solver_limits_and_warning_suppression() -> Result<(), Error> {
        let mut d = Drive::new(15.)?;
        d.planner.target_acceleration = 0.5;
        d.model.action.desired_acceleration = -3.;
        let a = d.step(true)?;
        assert!((a - 0.35).abs() < 1e-8);
        d.radar.lead_one = Lead {
            status: true,
            d_rel: 4.,
            v_lead: 10.,
            model_prob: 1.,
            ..Default::default()
        };
        assert!(d.step(true)? <= -3.);
        let mut d = Drive::new(15.)?;
        d.car.v_cruise = 54.;
        assert!(d.step(true)? <= 0.);
        let mut forced = Drive::new(15.)?;
        forced.force = true;
        forced.planner.target_acceleration = 0.5;
        assert!(forced.step(true)? <= 0.);
        assert!(forced.planner.was_autospeed);
        let mut crossing = Drive::new(15.)?;
        crossing.car.v_cruise = 54.;
        crossing.planner.target_acceleration = 0.5;
        crossing.step(true)?;
        assert!(!crossing.planner.was_autospeed);
        crossing.car.v_cruise = 80.;
        crossing.planner.target_acceleration = 0.5;
        crossing.model.action.desired_acceleration = -1.;
        assert!(crossing.step(true)? > 0.);
        crossing.car.v_cruise = 54.;
        assert!(crossing.step(true)? <= 0.);
        assert!(crossing.planner.was_autospeed);
        d.planner.vehicle.volkswagen_meb = true;
        d.radar.lead_one = Lead {
            status: true,
            model_prob: 1.,
            d_rel: 0.1,
            v_lead: 15.,
            a_lead_tau: 1.5,
            ..Default::default()
        };
        for _ in 0..15 {
            d.step(true)?;
            assert!(!d.planner.fcw);
        }
        d.step(true)?;
        assert!(d.planner.fcw);
        d.car.gas_pressed = true;
        d.step(true)?;
        assert!(!d.planner.fcw);
        d.car.standstill = true;
        d.car.gas_pressed = false;
        d.step(true)?;
        assert!(!d.planner.fcw);
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn handover_brake_release_converges_without_steps() -> Result<(), Error> {
        let mut d = Drive::new(20.)?;
        d.model.action.desired_acceleration = -1.7;
        for _ in 0..15 {
            d.step(true)?;
        }
        assert!((d.planner.target_acceleration + 1.7).abs() < 1e-6);
        for _ in 0..60 {
            let previous = d.planner.target_acceleration;
            let a = d.step(false)?;
            assert!(!d.planner.was_autospeed);
            assert!(a - previous <= 0.075001);
            if !d.planner.returning_to_idm {
                break;
            }
        }
        assert!(!d.planner.returning_to_idm);
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn autospeed_regression_tesla_stop_keeps_model_braking() -> Result<(), Error> {
        for brake in [-1.5, -2., -2.5] {
            let mut d = Drive::new(15.)?;
            d.planner.tesla_stop = Some(Default::default());
            d.tesla = crate::tesla_traffic_stop::Car {
                drive: true,
                can_valid: true,
                valid: true,
                light: 1,
                stop_line_distance: 110.,
                ..Default::default()
            };
            d.model.action.desired_acceleration = brake;
            let mut active_ticks = 0;
            for _ in 0..50 {
                let a = d.step(true)?;
                if d.planner.tesla_decision.as_ref().unwrap().active {
                    active_ticks += 1;
                    assert!(!d.planner.was_autospeed && d.planner.tesla_blended);
                    assert_eq!(a, brake);
                }
                d.tesla.stop_line_distance -= d.car.v_ego * 0.05;
                d.car.a_ego = a;
                d.car.v_ego += a * 0.05;
            }
            assert!(active_ticks >= 40);
            d.step(false)?;
            assert!(!d.planner.tesla_blended);
        }
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn autospeed_regression_zero_crossing() -> Result<(), Error> {
        for level in 0..=2 {
            for speed in [20., 20.5, 21.] {
                let mut d = Drive::new(20.)?;
                d.personality = Personality::try_from(level)?;
                d.model.position.x = TIMES.map(|t| t * speed).to_vec();
                let mut peak = 0f64;
                for i in 0..400 {
                    let previous = d.planner.target_acceleration;
                    d.model.action.desired_acceleration = if i % 2 == 0 { 0.01 } else { -0.01 };
                    let a = d.step(true)?;
                    if i > 200 {
                        peak = peak.max((a - previous).abs());
                    }
                }
                eprintln!("level {} offset {} peak {peak:.6}", level + 1, speed - 20.);
                assert!((0.019..=0.024).contains(&peak));
            }
        }
        Ok(())
    }

    #[test]
    #[ignore = "requires pinned acados shared libraries"]
    fn autospeed_regression_invalid_accel_on_reset() -> Result<(), Error> {
        let mut d = Drive::new(15.)?;
        d.off = true;
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            d.car.a_ego = invalid;
            assert!(d.step(true)?.is_finite());
            assert!(d.planner.target_jerk.is_finite());
        }
        d.car.a_ego = 0.;
        d.off = false;
        assert!(d.step(true)?.is_finite());
        Ok(())
    }
}
