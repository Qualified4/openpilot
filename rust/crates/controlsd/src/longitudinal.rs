use crate::unified_long::{
    UnifiedLongController, UnifiedLongInput, DEFAULT_STOP_DISTANCE, MIN_SAFE_STOP_DISTANCE,
};
use crate::{
    config::Config,
    inputs::{Inputs, LongPlan},
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::{
    drive::{CONTROL_N, TIMES},
    math::{clip, minimum},
    pid::{Gains, Pid, Step},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Off,
    Pid,
    Stopping,
    Starting,
}
pub struct Longitudinal {
    pub state: State,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    pub stopping_accel: f64,
    pub reads: u8,
    pub(crate) road_pitch: f64,
    stop_distance: f64,
    unified: UnifiedLongController,
}
/// carrot `is_ray_pedal_control`: the Ray EV Comma Pedal keeps adjustable
/// speed PID gains instead of Hyundai's fixed longitudinal tuning.
pub fn ray_pedal_control(config: &Config) -> bool {
    const REQUIRED: u32 = (1 << 31) | (1 << 29); // CC_ONLY_CAR | PEDAL_INTERCEPTOR
    config.brand == "hyundai"
        && config.openpilot_long
        && config.fingerprint == "KIA_RAY_EV"
        && config.flags & REQUIRED == REQUIRED
}

fn apply_tuning(gains: &mut Gains, kp: f64, ki: f64, kf: f64) {
    // strtof accepts NaN and infinity. Keep the previous tuning as a set.
    if [kp, ki, kf].into_iter().all(f64::is_finite) {
        gains.p.y.clear();
        gains.p.y.push(kp);
        gains.i.y.clear();
        gains.i.y.push(ki);
        gains.f = kf;
    }
}

impl Longitudinal {
    fn refresh_tuning(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
    ) -> Result<(), Error> {
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            return Ok(());
        }
        if config.long_gains.p.x.len() == 1 && config.long_gains.i.x.len() == 1 {
            let kp = params.float("LongTuningKpV")? * 0.01;
            let ki = params.float("LongTuningKiV")? * 0.001;
            let kf = params.float("LongTuningKf")? * 0.01;
            apply_tuning(&mut self.pid.gains, kp, ki, kf);
        }
        Ok(())
    }

    pub fn new(config: &Config, params: &mut impl Parameters) -> Result<Self, Error> {
        let ray = ray_pedal_control(config);
        let gains = if config.brand == "hyundai" && !ray {
            Gains::constants(1., 0., 1.)
        } else {
            config.long_gains.clone()
        };
        const STOPPING_ACCEL: f64 = -0.5;
        let mut out = Self {
            state: State::Off,
            pid: Pid::new(gains, [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            stopping_accel: STOPPING_ACCEL,
            reads: 0,
            road_pitch: 0.,
            stop_distance: DEFAULT_STOP_DISTANCE,
            unified: UnifiedLongController::default(),
        };
        out.refresh_stop(params)?;
        if ray {
            out.refresh_tuning(config, params)?;
        }
        Ok(out)
    }
    fn refresh_stop(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        let distance = params.float("StopDistanceCarrot")? * 0.01;
        self.stop_distance = if distance.is_finite() && distance > 0. {
            distance.clamp(MIN_SAFE_STOP_DISTANCE, 10.)
        } else {
            DEFAULT_STOP_DISTANCE
        };
        Ok(())
    }
    fn reset_pid(&mut self) {
        self.pid.reset();
        self.correction = 0.;
    }
    pub fn reset(&mut self) {
        self.reset_pid();
        self.unified = UnifiedLongController::default();
    }
    pub fn update(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        limits: [f64; 2],
    ) -> Result<[f64; 3], Error> {
        self.reads += 1;
        if self.reads >= 100 {
            self.reads = 0;
            self.refresh_stop(params)?;
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        let plan = &input.longitudinal;
        let cs = &input.car;
        let lead = &input.radar.lead;
        if !active {
            self.reset();
            self.state = State::Off;
            self.last = 0.;
            return Ok([0., plan.acceleration, plan.jerk]);
        }
        // RC-3: Do not consume a reset/invalid longitudinalPlan (e.g. plannerd solve_failed
        // publishing Event.valid = false). Freeze PID and hold safe non-positive deceleration
        // or stop-hold until a valid plan resumes.
        if !plan.valid {
            self.reset_pid();
            let hold_accel = if cs.soft_hold {
                self.state = State::Stopping;
                config.stop_accel
            } else if self.unified.hold_latched || self.state == State::Stopping {
                self.state = State::Stopping;
                self.stopping_accel.min(self.last.min(0.))
            } else {
                self.last.min(0.)
            };
            let accel = limit_accel(hold_accel, limits, &mut self.last);
            return Ok([accel, accel, 0.]);
        }
        if !self.unified.initialized
            || (self.last - self.unified.a_ref).abs() > 1e-6
            || (self.state == State::Stopping && !self.unified.hold_latched)
        {
            self.unified
                .sync_external_state(self.last, self.state == State::Stopping);
        }

        let desired = if cs.soft_hold {
            self.reset_pid();
            config.stop_accel
        } else if self.unified.hold_latched && plan.stop {
            self.reset_pid();
            if plan.acceleration.is_finite() {
                plan.acceleration
            } else {
                self.stopping_accel
            }
        } else {
            let relief = eligible_relief(config.openpilot_long, input, limits[1]);
            if relief == 0. {
                self.correction = 0.;
            }
            let error = if config.brand == "toyota" {
                plan.acceleration - cs.accel
            } else {
                plan.speed - cs.speed
            };
            let mut step = Step::new(error, cs.speed, plan.acceleration);
            step.freeze = self.unified.envelope_limited;
            let previous = self.pid.i;
            let mut output = self.pid.update(step)?;
            if relief > 0. && output < 0. {
                self.pid.i = previous;
                step.freeze = true;
                output = self.pid.update(step)?;
                self.correction =
                    minimum(-output * minimum(1., relief), self.correction + 0.5 * 0.01);
                output = minimum(0., output + self.correction);
            } else {
                self.correction = 0.;
            }
            output
        };

        let out = self.unified.update(&UnifiedLongInput {
            active,
            dt: 0.01,
            v_ego: cs.speed,
            a_ego: cs.accel,
            a_des: desired,
            a_target: plan.acceleration,
            v_target_now: plan.speed,
            j_target_now: plan.jerk,
            accel_min: limits[0],
            accel_max: limits[1],
            should_stop: plan.stop,
            soft_hold: cs.soft_hold,
            brake_pressed: cs.brake,
            gas_pressed: cs.gas,
            cruise_standstill: cs.cruise_standstill,
            fcw: plan.fcw,
            has_lead: lead.status,
            d_rel: if lead.status { lead.distance } else { 100. },
            v_lead: if lead.status { lead.speed } else { 0. },
            pitch_rad: self.road_pitch,
            is_e2e_stop: matches!(plan.x_state, 3 | 5),
            plan_stop_dist: if lead.status {
                None
            } else {
                stop_distance(plan)
            },
            stopping_accel_cfg: self.stopping_accel,
            cp_stop_accel: config.stop_accel,
            cp_stopping_decel_rate: config.stop_rate,
            cp_starting_state: config.starting_state,
            cp_v_starting: config.starting_speed,
            cp_start_accel: config.start_accel,
            d_stop_cfg: self.stop_distance,
            prev_scc_areq_val: 0.,
        });
        self.state = out.mode;
        if self.state != State::Pid {
            self.reset_pid();
        }
        let accel = limit_accel(out.a_cmd, limits, &mut self.last);
        Ok([accel, plan.acceleration, out.j_cmd])
    }
}

fn limit_accel(output: f64, limits: [f64; 2], last: &mut f64) -> f64 {
    let accel = clip(output, limits[0], limits[1]);
    // Keep the offending value for sanitize::apply, but seed Stopping
    // with the zero that the sanitizer actually sends on a bad frame.
    let valid = (accel as f32).is_finite();
    *last = if valid { accel } else { 0. };
    accel
}

fn stop_distance(plan: &LongPlan) -> Option<f64> {
    let n = plan.speeds.len().min(CONTROL_N);
    if n < 2 {
        return None;
    }
    let mut distance = 0.0_f64;
    for (i, pair) in plan.speeds[..n].windows(2).enumerate() {
        let (v0, v1) = (pair[0], pair[1]);
        if !v0.is_finite() || !v1.is_finite() {
            return None;
        }
        if v0 <= 0.05 {
            return distance.is_finite().then_some(distance);
        }
        let dt = TIMES[i + 1] - TIMES[i];
        if v1 <= 0.05 {
            let fraction = ((v0 - 0.05) / (v0 - v1).max(1e-6)).clamp(0., 1.);
            distance += 0.5 * (v0 + 0.05) * dt * fraction;
            return distance.is_finite().then_some(distance);
        }
        distance += 0.5 * (v0 + v1) * dt;
    }
    let v_end = plan.speeds[n - 1];
    let a_end = *plan.accels.get(n - 1)?;
    if !a_end.is_finite() || a_end >= -0.1 {
        return None;
    }
    distance += v_end.powi(2) / (2. * a_end.abs());
    distance.is_finite().then_some(distance)
}

fn eligible_relief(openpilot_long: bool, input: &Inputs, upper: f64) -> f64 {
    let p = &input.longitudinal;
    let cs = &input.car;
    let radar = &input.radar;
    if p.coast_target > 0.
        && p.coast_percent > 0
        && openpilot_long
        && input.stop_object_inputs
        && input.model_checks
        && cs.can_valid
        && !cs.can_timeout
        && !input.vehicle_fault
        && (0. ..=0.2).contains(&input.plan_age)
        && !p.has_lead
        && p.cruise_source
        && !p.fcw
        && !p.stop
        && !cs.brake
        && !cs.gas
        && !cs.carrot_cruise
        && (p.cruise_target - cs.cruise).abs() < 0.001
        && !cs.cruise_standstill
        && !radar.lead.status
        && !radar.lead_two
        && !radar.cut_in
        && cs.accel.is_finite()
        && p.acceleration.is_finite()
        && p.speed.is_finite()
        && upper >= 0.
    {
        relief(cs.speed, p.coast_target, f64::from(p.coast_percent))
    } else {
        0.
    }
}
pub fn relief(speed: f64, target: f64, percent: f64) -> f64 {
    if !(speed.is_finite()
        && target.is_finite()
        && percent.is_finite()
        && target > 10. / 3.6
        && percent > 0.
        && percent <= 10.)
    {
        return 0.;
    }
    let progress = (speed - target) / (target * percent / 100.);
    fn smooth(x: f64) -> f64 {
        let x = clip(x, 0., 1.);
        x * x * (3. - 2. * x)
    }
    smooth(progress / 0.1) * (1. - smooth((progress - 0.6) / 0.4))
}

#[cfg(all(test, feature = "native"))]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_params;

    #[test]
    fn unified_stop_and_launch_use_the_controller_output() {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_stopping_decel_rate(0.8);
        cp.set_v_ego_starting(0.2);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let root = std::env::temp_dir().join(format!("controlsd-limo-{}", std::process::id()));
        let mut params = openpilot_params::Params::open(&root, "d").unwrap();
        params.put("StopDistanceCarrot", b"650").unwrap();
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        assert_eq!(control.stop_distance, 6.5);
        let mut input = Inputs::default();
        let limits = [-4., 2.];

        control.last = -1.3;
        input.car.speed = 1.0;
        input.longitudinal.speed = 1.0;
        input.longitudinal.stop = true;
        input.longitudinal.acceleration = -1.3;
        input.radar.lead.status = true;
        input.radar.lead.distance = 12.;
        let mut eased = -1.3;
        for _ in 0..20 {
            eased = control
                .update(&config, &mut params, true, &input, limits)
                .unwrap()[0];
        }
        assert!(eased > -1.1 && eased <= -0.28);
        input.radar.lead.distance = 2.8;
        assert_eq!(
            control
                .update(&config, &mut params, true, &input, limits)
                .unwrap()[0],
            -1.3
        );
        input.longitudinal.fcw = true;
        input.longitudinal.acceleration = -3.5;
        assert_eq!(
            control
                .update(&config, &mut params, true, &input, limits)
                .unwrap()[0],
            -3.5
        );

        input.longitudinal.fcw = false;
        input.longitudinal.stop = false;
        input.longitudinal.acceleration = 1.5;
        input.longitudinal.jerk = 5.;
        input.car.speed = 0.;
        input.longitudinal.speed = 0.;
        control.road_pitch = 0.2;
        let [first, _, first_jerk] = control
            .update(&config, &mut params, true, &input, limits)
            .unwrap();
        assert!(first > 0. && first < 0.004);
        assert_eq!(first_jerk, 5.);
        for _ in 1..38 {
            control
                .update(&config, &mut params, true, &input, limits)
                .unwrap();
        }
        assert!(control.last > first && control.last < 1.5);
        // Until the wheels roll the S-curve remains at its initial jerk.
        input.car.speed = 0.1;
        input.longitudinal.speed = 0.1;
        for _ in 0..60 {
            control
                .update(&config, &mut params, true, &input, limits)
                .unwrap();
        }
        assert!((control.last - 1.5).abs() < 1e-12);
        input.car.brake = true;
        input.longitudinal.acceleration = -2.;
        assert!(
            control
                .update(&config, &mut params, true, &input, limits)
                .unwrap()[0]
                <= -2.
        );
        std::fs::remove_dir_all(&root).unwrap();
    }

    fn stop_input(speed: f64, accel: f64, should_stop: bool) -> UnifiedLongInput {
        UnifiedLongInput {
            active: true,
            dt: 0.01,
            v_ego: speed,
            a_ego: accel,
            a_des: accel,
            a_target: accel,
            v_target_now: 0.,
            j_target_now: 0.,
            accel_min: -4.,
            accel_max: 2.,
            should_stop,
            soft_hold: false,
            brake_pressed: false,
            gas_pressed: false,
            cruise_standstill: false,
            fcw: false,
            has_lead: true,
            d_rel: 12.,
            v_lead: 0.,
            pitch_rad: 0.,
            is_e2e_stop: false,
            plan_stop_dist: None,
            stopping_accel_cfg: -0.5,
            cp_stop_accel: -2.,
            cp_stopping_decel_rate: 0.8,
            cp_starting_state: false,
            cp_v_starting: 0.1,
            cp_start_accel: 1.,
            d_stop_cfg: 3.5,
            prev_scc_areq_val: 0.,
        }
    }

    #[test]
    fn a_stop_reaches_the_handover_speed_at_the_shared_braking() {
        let mut unified = UnifiedLongController::default();
        unified.sync_external_state(-1.2, false);
        let (mut speed, mut last, mut largest) = (2.4, -1.2, 0.0_f64);
        while speed > 0.45 {
            let out = unified.update(&UnifiedLongInput {
                a_ego: last,
                ..stop_input(speed, -1.2, true)
            });
            largest = largest.max((out.a_cmd - last).abs());
            last = out.a_cmd;
            speed += last * 0.01;
        }
        let shared = openpilot_control_policy::math::STOP_ACCEL;
        assert!((last - shared).abs() < 1e-6, "{last}");
        assert!(largest < 0.02, "{largest}");
    }

    #[test]
    fn a_stop_the_car_owns_survives_a_missing_flag_only_while_braking() {
        // Latch a stop, let it slow to `speed`, then lose the flag for one tick.
        let mode = |speed: f64, change: fn(&mut UnifiedLongInput)| {
            let mut unified = UnifiedLongController::default();
            unified.sync_external_state(-0.38, false);
            for v in [0.60, 0.55, speed] {
                let out = unified.update(&stop_input(v, -0.28, true));
                assert_eq!(out.mode, State::Stopping, "{v}");
            }
            let mut input = stop_input(speed, -0.28, false);
            input.v_target_now = speed;
            change(&mut input);
            unified.update(&input).mode
        };
        assert_eq!(mode(0.49, |_| ()), State::Stopping);
        // A noisy wheel speed above the handover does not take the stop back.
        assert_eq!(mode(0.49, |i| i.v_ego = 0.53), State::Stopping);
        // card has not been asked yet, the plan drives on, or the lead leaves: let go at once.
        assert_eq!(mode(0.51, |_| ()), State::Pid);
        assert_eq!(
            mode(0.49, |i| (i.a_des, i.a_target) = (0.2, 0.2)),
            State::Pid
        );
        assert_eq!(mode(0.49, |i| i.v_lead = 1.), State::Pid);
    }

    #[test]
    fn stopping_history_tracks_the_sanitized_command() {
        let limits = [-2., 1.];
        let mut last = 0.;
        assert_eq!(limit_accel(2., limits, &mut last), 1.);
        assert_eq!(last, 1.);
        assert!(limit_accel(f64::NAN, limits, &mut last).is_nan());
        assert_eq!(last, 0.);
        assert_eq!(limit_accel(-3., limits, &mut last), -2.);
        assert_eq!(last, -2.);
    }

    #[test]
    fn tuning_reuses_buffers_and_keeps_the_previous_set_on_a_bad_value() {
        let mut gains = Gains::constants(1., 0., 1.);
        let buffers = (gains.p.y.as_ptr(), gains.i.y.as_ptr());
        apply_tuning(&mut gains, 2., 0.1, 0.9);
        assert_eq!(buffers, (gains.p.y.as_ptr(), gains.i.y.as_ptr()));
        for [p, i, f] in [
            [f64::NAN, 1., 0.],
            [3., f64::INFINITY, 0.],
            [3., 1., f64::NEG_INFINITY],
        ] {
            apply_tuning(&mut gains, p, i, f);
            assert_eq!(gains.p.y, [2.]);
            assert_eq!(gains.i.y, [0.1]);
            assert_eq!(gains.f, 0.9);
        }
    }

    #[test]
    fn coasting_needs_current_clear_radar_and_a_matching_plan() {
        let mut input = Inputs::default();
        input.stop_object_inputs = true;
        input.model_checks = true;
        input.car.can_valid = true;
        input.car.speed = 21.;
        input.car.cruise = 72.;
        input.longitudinal.cruise_target = 72.;
        input.longitudinal.cruise_source = true;
        input.longitudinal.coast_target = 20.;
        input.longitudinal.coast_percent = 10;
        assert!(eligible_relief(true, &input, 1.) > 0.);
        input.stop_object_inputs = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.stop_object_inputs = true;
        input.longitudinal.has_lead = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.longitudinal.has_lead = false;
        input.car.can_timeout = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.car.can_timeout = false;
        input.model_checks = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.model_checks = true;
        assert!(eligible_relief(true, &input, 1.) > 0.);
    }

    #[test]
    fn invalid_plan_blocks_zero_reset_consumption_and_recovers_when_valid() {
        struct MockParams;
        impl crate::parameters::Parameters for MockParams {
            fn boolean(&mut self, _key: &'static str) -> Result<bool, crate::Error> {
                Ok(false)
            }
            fn integer(&mut self, _key: &'static str) -> Result<i32, crate::Error> {
                Ok(0)
            }
            fn float(&mut self, _key: &'static str) -> Result<f64, crate::Error> {
                Ok(0.)
            }
            fn string(&mut self, _key: &'static str) -> Result<Option<String>, crate::Error> {
                Ok(None)
            }
            fn put_integer(&mut self, _key: &'static str, _value: i32) -> Result<(), crate::Error> {
                Ok(())
            }
            fn put_boolean(
                &mut self,
                _key: &'static str,
                _value: bool,
            ) -> Result<(), crate::Error> {
                Ok(())
            }
        }
        let config = Config {
            fingerprint: "HYUNDAI_SONATA_DN8_24".into(),
            brand: "hyundai".into(),
            flags: 0,
            ext_flags: 0,
            passive: false,
            firmware: String::new(),
            physical: openpilot_control_policy::vehicle::Physical {
                mass: 1500.,
                wheelbase: 2.84,
                center_front: 1.25,
                steer_ratio: 13.5,
                rear_ratio: 0.,
                inertia: 2500.,
                stiffness_front: 1.0,
                stiffness_rear: 1.0,
            },
            angle: false,
            tuning: crate::config::Tuning::Pid(Gains::constants(1., 0., 1.)),
            long_gains: Gains::constants(1.0, 0.2, 1.0),
            min_steer_speed: 0.,
            standstill_steering: false,
            saturation_time: 1.,
            starting_state: false,
            starting_speed: 0.2,
            stop_accel: -2.0,
            start_accel: 0.0,
            stop_rate: 0.8,
            openpilot_long: true,
            pcm_cruise: false,
            steer_delay: 0.1,
            bus_offset: 0,
        };
        let mut params = MockParams;
        let mut ctrl = Longitudinal::new(&config, &mut params).expect("init longitudinal");
        let limits = [-3.5, 2.0];

        // 1. Valid braking plan establishes deceleration (-1.2 m/s^2).
        let mut input = Inputs::default();
        input.car.speed = 10.0;
        input.car.accel = -1.0;
        input.longitudinal.valid = true;
        input.longitudinal.speed = 9.5;
        input.longitudinal.acceleration = -1.2;
        let [a_ok, _, _] = ctrl
            .update(&config, &mut params, true, &input, limits)
            .expect("valid tick");
        assert!(a_ok < -0.5, "expected braking on valid plan, got {a_ok}");

        // 2. Inject plannerd solve_failed payload (valid=false, zero-reset trajectory).
        let mut failed = Inputs::default();
        failed.car.speed = 10.0;
        failed.car.accel = -1.0;
        failed.longitudinal.valid = false;
        failed.longitudinal.speed = 0.0;
        failed.longitudinal.acceleration = 0.0;
        failed.longitudinal.stop = false;
        let [a_fail, t_fail, j_fail] = ctrl
            .update(&config, &mut params, true, &failed, limits)
            .expect("failed tick");
        assert!(
            a_fail <= a_ok + 1e-6 && a_fail <= 0.0,
            "invalid plan must hold safe decel instead of zero-reset surge: a_ok={a_ok}, a_fail={a_fail}"
        );
        assert_eq!(t_fail, a_fail);
        assert_eq!(j_fail, 0.0);

        // 3. Valid plan resumes: controller cleanly recovers normal positive acceleration.
        let mut recovered = Inputs::default();
        recovered.car.speed = 10.0;
        recovered.car.accel = 0.0;
        recovered.longitudinal.valid = true;
        recovered.longitudinal.speed = 10.5;
        recovered.longitudinal.acceleration = 0.8;
        let [a_rec, t_rec, _] = ctrl
            .update(&config, &mut params, true, &recovered, limits)
            .expect("recovered tick");
        assert!(
            a_rec > a_fail,
            "valid plan must resume tracking: a_fail={a_fail}, a_rec={a_rec}"
        );
        assert_eq!(t_rec, 0.8);
    }
}
