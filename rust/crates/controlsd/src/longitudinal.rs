use crate::{
    config::Config,
    inputs::Inputs,
    parameters::Parameters,
    stop_handover::{pass_on, Request},
    Error,
};
use openpilot_control_policy::{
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
    /// The first plan and the first valid carState have come. Until then one of the two speeds
    /// reads 0, and a controlsd that restarts while the cruise drives would brake or pull with
    /// all it has.
    speeds_known: bool,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    pub stopping_accel: f64,
    pub reads: u8,
    pub(crate) road_pitch: f64,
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
            speeds_known: false,
            pid: Pid::new(gains, [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            stopping_accel: STOPPING_ACCEL,
            reads: 0,
            road_pitch: 0.,
        };
        if ray {
            out.refresh_tuning(config, params)?;
        }
        Ok(out)
    }
    fn reset_pid(&mut self) {
        self.pid.reset();
        self.correction = 0.;
    }
    pub fn reset(&mut self) {
        self.reset_pid();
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
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        let plan = &input.longitudinal;
        let cs = &input.car;
        self.speeds_known |= input.long_time != 0 && cs.can_valid;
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
            } else if self.state == State::Stopping {
                self.stopping_accel.min(self.last.min(0.))
            } else {
                self.last.min(0.)
            };
            // No plan yet on restart: a car that is already braking keeps braking.
            let hold_accel = if input.long_time == 0 && cs.can_valid && cs.accel.is_finite() {
                minimum(hold_accel, cs.accel).min(0.)
            } else {
                hold_accel
            };
            let accel = limit_accel(hold_accel, limits, &mut self.last);
            return Ok([accel, accel, 0.]);
        }
        let desired = if cs.soft_hold {
            self.reset_pid();
            config.stop_accel
        } else if plan.stop {
            self.reset_pid();
            plan.acceleration
        } else {
            let relief = eligible_relief(config.openpilot_long, input, limits[1]);
            if relief == 0. {
                self.correction = 0.;
            }
            // Not off: that makes the planner start over, and a car that brakes then brakes
            // less for seconds.
            let error = if !self.speeds_known {
                0.
            } else if config.brand == "toyota" {
                plan.acceleration - cs.accel
            } else {
                plan.speed - cs.speed
            };
            let mut step = Step::new(error, cs.speed, plan.acceleration);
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

        // A broken plan must not let go of the brake.
        let desired = if desired.is_finite() {
            desired
        } else {
            self.last.min(0.)
        };
        let request = Request {
            accel: desired,
            plan_stop: plan.stop,
            speed: cs.speed,
            pitch_rad: self.road_pitch,
            soft_hold: cs.soft_hold,
            cruise_standstill: cs.cruise_standstill,
            brake: cs.brake,
            gas: cs.gas,
            stop_accel: config.stop_accel,
            starting: (config.starting_state && self.speeds_known)
                .then_some([config.starting_speed, config.start_accel]),
        };
        let accel;
        (self.state, accel) = pass_on(&request, self.state == State::Stopping);
        if self.state != State::Pid {
            self.reset_pid();
        }
        let accel = limit_accel(accel, limits, &mut self.last);
        Ok([accel, plan.acceleration, plan.jerk])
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
    fn the_plan_reaches_the_car_unchanged_through_a_stop_and_a_start() {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let root = std::env::temp_dir().join(format!("controlsd-long-{}", std::process::id()));
        let mut params = openpilot_params::Params::open(&root, "d").unwrap();
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        let limits = [-4., 2.];
        input.radar.lead.status = true;
        input.radar.lead.distance = 3.;
        let mut send = |speed: f64, accel: f64, stop: bool| {
            input.car.speed = speed;
            input.longitudinal.speed = speed;
            input.longitudinal.acceleration = accel;
            input.longitudinal.stop = stop;
            let sent = control
                .update(&config, &mut params, true, &input, limits)
                .unwrap()[0];
            (sent, control.state)
        };
        for accel in [-0.7, -1.2, -0.9, -4.] {
            assert_eq!(send(2., accel, false), (accel, State::Pid));
        }
        for accel in [-0.7, -0.4, -0.3] {
            assert_eq!(send(0.4, accel, true), (accel, State::Stopping));
        }
        assert_eq!(send(0., -0.3, true), (-0.3, State::Stopping));
        for accel in [0.05, 0.2, 0.6] {
            assert_eq!(send(0., accel, false), (accel, State::Pid));
        }
        assert_eq!(send(1., f64::NAN, false), (0., State::Pid));
        std::fs::remove_dir_all(&root).unwrap();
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

    #[test]
    fn a_restarted_controller_follows_the_plan_alone_until_it_knows_both_speeds() {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        let mut config =
            Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        config.starting_state = true;
        config.start_accel = 1.;
        let root = std::env::temp_dir().join(format!(
            "controlsd-restart-guard-{}",
            std::process::id()
        ));
        let mut params = openpilot_params::Params::open(&root, "d").unwrap();
        // (plan_arrived, can_valid, speed, expected_accel, expected_state)
        let car_first = [
            (false, true, 21., -1., State::Off),
            (true, true, 21., -2.5, State::Pid),
        ];
        let plan_first = [
            (true, false, 0., -1.5, State::Pid),
            (true, true, 21., -2.5, State::Pid),
        ];
        for order in [car_first, plan_first] {
            let mut loc = Longitudinal::new(&config, &mut params).unwrap();
            // A later CAN gap after both speeds were known keeps normal PID tracking.
            for (plan, valid, speed, expected, state) in
                order.into_iter().chain([(true, false, 21., -2.5, State::Pid)])
            {
                let mut input = Inputs::default();
                if plan {
                    input.long_time = 1;
                    input.longitudinal.valid = true;
                    (input.longitudinal.speed, input.longitudinal.acceleration) = (20., -1.5);
                } else {
                    input.longitudinal.valid = false;
                }
                (input.car.can_valid, input.car.speed) = (valid, speed);
                input.car.accel = if valid { -1. } else { 0. };
                let [accel, ..] = loc
                    .update(&config, &mut params, true, &input, [-3.5, 2.])
                    .unwrap();
                assert_eq!((accel, loc.state), (expected, state));
            }
        }
        // Non-finite car accel before first plan keeps hold_accel (0.0).
        let mut nan_input = Inputs::default();
        nan_input.longitudinal.valid = false;
        nan_input.car.can_valid = true;
        nan_input.car.accel = f64::NAN;
        let mut loc = Longitudinal::new(&config, &mut params).unwrap();
        let [accel, ..] = loc
            .update(&config, &mut params, true, &nan_input, [-3.5, 2.])
            .unwrap();
        assert_eq!(accel, 0.);

        // Off state preserves [0, plan.acceleration, plan.jerk].
        let mut off_input = Inputs::default();
        off_input.car.accel = -1.;
        off_input.longitudinal.acceleration = 0.5;
        off_input.longitudinal.jerk = 0.2;
        let mut loc = Longitudinal::new(&config, &mut params).unwrap();
        let off = loc
            .update(&config, &mut params, false, &off_input, [-3.5, 2.])
            .unwrap();
        assert_eq!(off, [0., 0.5, 0.2]);
        assert_eq!(loc.state, State::Off);
        std::fs::remove_dir_all(&root).unwrap();
    }
}
