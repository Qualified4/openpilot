use crate::{
    config::{Config, Torque, Tuning},
    inputs::{CarState, Inputs, LiveParameters},
    interface::ControlInterface,
    lateral_torque::SetpointBuffer,
    parameters::Parameters,
    roll_ff::{RollFeedforward, Sample},
    torque_neural::Neural,
    Error,
};
use openpilot_control_policy::{
    math::clip,
    pid::{Pid, Step},
    vehicle::VehicleModel,
};

#[derive(Clone, Copy)]
pub struct Request<'a> {
    pub config: &'a Config,
    pub vm: &'a VehicleModel,
    pub input: &'a Inputs,
    pub live: &'a LiveParameters,
    pub active: bool,
    pub curvature: f64,
    /// Seconds from the commanded curvature to the car's response.
    pub delay: f64,
    pub limited: bool,
    pub curvature_limited: bool,
}

#[derive(Default)]
pub struct Log {
    pub active: bool,
    pub angle: f64,
    pub rate: f64,
    pub desired: f64,
    pub error: f64,
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub f: f64,
    pub output: f64,
    pub actual_accel: f64,
    pub desired_accel: f64,
    pub desired_jerk: f64,
    pub saturated: bool,
}
pub struct Lateral {
    pub saturation: f64,
    pub limit: f64,
    pub pid: Option<Pid>,
    pub torque: Option<Torque>,
    pub defaults: Option<Torque>,
    manual_factor: bool,
    manual_friction: bool,
    pub frame: u64,
    pub neural: Option<Neural>,
    pub roll: RollFeedforward,
    pub setpoint: SetpointBuffer,
}
impl Lateral {
    pub fn new(
        config: &Config,
        interface: &ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut out = Self {
            saturation: 0.,
            limit: config.saturation_time,
            pid: None,
            torque: None,
            defaults: None,
            manual_factor: false,
            manual_friction: false,
            frame: 0,
            neural: None,
            roll: RollFeedforward::default(),
            setpoint: SetpointBuffer::default(),
        };
        if !config.angle {
            match &config.tuning {
                Tuning::Pid(gains) => out.pid = Some(Pid::new(gains.clone(), [-1., 1.])),
                Tuning::Torque(torque) => {
                    out.pid = Some(Pid::new(torque.gains.clone(), [-1., 1.]));
                    out.torque = Some(torque.clone());
                    out.defaults = Some(torque.clone());
                    out.read_torque_settings(params)?;
                    out.neural = Some(Neural::new(config, interface, params)?);
                }
                Tuning::Other => return Err(Error::Contract("unsupported lateral tuning")),
            }
        }
        Ok(out)
    }
    pub fn reset(&mut self) {
        self.saturation = 0.;
        if self.torque.is_none() {
            if let Some(pid) = &mut self.pid {
                pid.reset();
            }
        }
    }
    pub(crate) fn saturation(
        &mut self,
        saturated: bool,
        car: &CarState,
        limited: bool,
        curvature_limited: bool,
        minimum: f64,
    ) -> bool {
        if (saturated || curvature_limited)
            && car.speed > minimum
            && !limited
            && !car.steering_pressed
        {
            self.saturation += 0.01;
        } else {
            self.saturation -= 0.01;
        }
        self.saturation = clip(self.saturation, 0., self.limit);
        self.saturation > self.limit - 1e-3
    }
    pub fn live(&mut self, input: &Inputs) {
        if input.torque_checks && input.torque.use_params {
            if let Some(torque) = &mut self.torque {
                if !self.manual_factor {
                    torque.factor = input.torque.factor;
                }
                if !self.manual_friction {
                    torque.friction = input.torque.friction;
                }
                torque.offset = input.torque.offset;
            }
        }
    }
    /// The road roll for the torque feedforward, updated every step so the
    /// constant part is already learned when steering engages. `measured` is
    /// the path curvature from the steering angle, `command` the one asked for.
    pub(crate) fn road_roll(
        &mut self,
        input: &Inputs,
        live: &LiveParameters,
        command: Option<f64>,
        measured: f64,
    ) -> f64 {
        // `f64::max` drops a NaN operand, which would read as a straight road.
        let command = command.map_or(0., f64::abs);
        let curvature = if measured.is_finite() && command.is_finite() {
            measured.abs().max(command)
        } else {
            f64::NAN
        };
        self.roll.update(Sample {
            // `live`, not `input.live`: the caller clears it until lateral is ready.
            roll: live.roll,
            speed: input.car.speed,
            curvature,
            // The flags keep their last value when paramsd stops or publishes
            // an invalid event, so the service checks gate them.
            valid: input.startup.services.live.ready()
                && live.valid
                && live.sensor_valid
                && live.posenet_valid,
            // Roll estimation is independent of the manual torque settings.
            torque_offset: input.torque_checks.then(|| f64::from(input.torque.offset)),
        })
    }
    pub(crate) fn refresh(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        self.frame += 1;
        if !self.frame.is_multiple_of(10) {
            return Ok(());
        }
        self.read_torque_settings(params)
    }

    fn read_torque_settings(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        // Until manager has migrated the complete set, legacy values may
        // belong to a disabled switch. Never infer intent from their numbers.
        let mut raw = [0; 6];
        if params.boolean(openpilot_params::TORQUE_INDIVIDUAL)? {
            for (value, key) in raw.iter_mut().zip(openpilot_params::TORQUE_SETTINGS) {
                *value = params.integer(key)?;
            }
        }
        let [factor, friction, p, i, f, d] = raw;
        let torque = self
            .torque
            .as_mut()
            .ok_or(Error::Contract("torque tuning"))?;
        let defaults = self
            .defaults
            .as_ref()
            .ok_or(Error::Contract("torque defaults"))?;
        let pid = self.pid.as_mut().ok_or(Error::Contract("torque PID"))?;

        // Keep the last learned value during a service dropout. On release
        // use the car default until live() supplies a valid value this frame.
        let manual_factor = (1000..=6000).contains(&factor);
        if manual_factor {
            torque.factor = factor as f32 / 1000.;
        } else if self.manual_factor {
            torque.factor = defaults.factor;
        }
        self.manual_factor = manual_factor;
        let manual_friction = (1..=1000).contains(&friction);
        if manual_friction {
            torque.friction = friction as f32 / 1000.;
        } else if self.manual_friction {
            torque.friction = defaults.friction;
        }
        self.manual_friction = manual_friction;

        // Config::decode builds constant gains for torque controllers. Update
        // the existing knots without allocating or resetting the integrator.
        let gain = |raw, max, default| {
            if (1..=max).contains(&raw) {
                f64::from(raw) / 100.
            } else {
                default
            }
        };
        pid.gains.p.y[0] = gain(p, 200, defaults.gains.p.y[0]);
        pid.gains.i.y[0] = gain(i, 200, defaults.gains.i.y[0]);
        pid.gains.f = gain(f, 200, defaults.gains.f);
        pid.gains.d.y[0] = gain(d, 10000, defaults.gains.d.y[0]);
        Ok(())
    }
    pub fn update(
        &mut self,
        interface: &ControlInterface,
        params: &mut impl Parameters,
        request: Request<'_>,
    ) -> Result<(f64, f64, Log), Error> {
        let Request {
            config,
            vm,
            input,
            live,
            active,
            curvature,
            limited,
            curvature_limited,
            ..
        } = request;
        let cs = &input.car;
        if config.angle {
            let angle = if active {
                vm.steer(-curvature, cs.speed, live.roll)?.to_degrees() + live.offset
            } else {
                cs.steer_angle
            };
            let log = Log {
                active,
                angle: cs.steer_angle,
                desired: if cs.steering_pressed {
                    cs.steer_angle
                } else {
                    angle
                },
                saturated: self.saturation(
                    (angle - cs.steer_angle).abs() > 3.,
                    cs,
                    limited,
                    curvature_limited,
                    5.,
                ),
                ..Log::default()
            };
            return Ok((0., angle, log));
        }
        if self.torque.is_some() {
            return self.torque_update(interface, params, request);
        }
        let no_offset = vm.steer(-curvature, cs.speed, live.roll)?.to_degrees();
        let angle = no_offset + live.offset;
        let mut log = Log {
            angle: cs.steer_angle,
            rate: cs.steer_rate,
            desired: angle,
            error: angle - cs.steer_angle,
            ..Log::default()
        };
        let pid = self.pid.as_mut().ok_or(Error::Contract("lateral PID"))?;
        let output = if active {
            let mut step = Step::new(
                log.error,
                cs.speed,
                interface.identity.steer_feedforward(no_offset, cs.speed),
            );
            step.driver_override = cs.steering_pressed;
            let output = pid.update(step)?;
            log.active = true;
            log.p = pid.p;
            log.i = pid.i;
            log.f = pid.f;
            log.output = output;
            log.saturated = self.saturation(
                1. - output.abs() < 1e-3,
                cs,
                limited,
                curvature_limited,
                10.,
            );
            output
        } else {
            pid.reset();
            0.
        };
        Ok((output, angle, log))
    }
}

#[cfg(test)]
mod road_roll_tests {
    use super::*;
    use crate::inputs::TorqueParameters;
    use openpilot_control_policy::{lateral_readiness::Service, pid::Gains};

    fn lateral(custom: i32) -> Lateral {
        let torque = Torque {
            gains: Gains::constants(1., 0.1, 1.),
            factor: 2.5,
            offset: 0.,
            friction: 0.1,
            steering_angle: true,
            deadzone: 0.,
        };
        Lateral {
            saturation: 0.,
            limit: 1.,
            pid: Some(Pid::new(torque.gains.clone(), [-1., 1.])),
            defaults: Some(torque.clone()),
            torque: Some(torque),
            manual_factor: custom != 0,
            manual_friction: custom != 0,
            frame: 0,
            neural: None,
            roll: RollFeedforward::default(),
            setpoint: SetpointBuffer::default(),
        }
    }

    fn input(roll: f64) -> Inputs {
        let live = LiveParameters {
            roll,
            valid: true,
            sensor_valid: true,
            posenet_valid: true,
            ..LiveParameters::default()
        };
        let mut startup = openpilot_control_policy::lateral_readiness::State::default();
        startup.services.live = Service {
            seen: true,
            valid: true,
            alive: true,
            checks: true,
        };
        Inputs {
            startup,
            car: CarState {
                speed: 20.,
                ..CarState::default()
            },
            live,
            torque: TorqueParameters {
                use_params: true,
                factor: 2.4,
                offset: -0.26,
                friction: 0.12,
            },
            torque_checks: true,
            ..Inputs::default()
        }
    }

    #[test]
    fn custom_and_live_tuning_subtract_the_same_roll_once() {
        let input = input(0.0265 + 0.02);
        let mut rolls = Vec::new();
        for custom in [0, 1] {
            let mut lateral = lateral(custom);
            lateral.live(&input);
            let copied = lateral.torque.as_ref().unwrap().offset;
            assert_eq!(copied, -0.26);
            let mut roll = 0.;
            for _ in 0..100 {
                roll = lateral.road_roll(&input, &input.live, Some(0.), 0.);
            }
            assert!(
                (lateral.roll.bias - 0.0265).abs() < 1e-3,
                "{}",
                lateral.roll.bias
            );
            assert!((roll - 0.02).abs() < 1e-3, "{roll}");
            rolls.push(roll);
        }
        assert_eq!(rolls[0], rolls[1]);
    }

    /// Without a checked liveTorqueParameters or valid liveParameters nothing
    /// is learned, and the roll still passes through its limits.
    #[test]
    fn unchecked_services_teach_nothing() {
        let mut input = input(0.04);
        input.torque_checks = false;
        input.live.posenet_valid = false;
        let mut lateral = lateral(1);
        let mut roll = 0.;
        for _ in 0..500 {
            roll = lateral.road_roll(&input, &input.live, None, 0.);
        }
        assert_eq!(lateral.roll.bias, 0.);
        assert!((roll - 0.04).abs() < 1e-9, "{roll}");
    }

    /// paramsd stopping or publishing invalid events leaves the last flags
    /// true: the service checks stop the learning, seen or not.
    #[test]
    fn unready_live_service_teaches_nothing() {
        for (seen, checks) in [(false, true), (true, false)] {
            let mut input = input(0.04);
            input.torque_checks = false;
            input.startup.services.live.seen = seen;
            input.startup.services.live.checks = checks;
            let mut lateral = lateral(1);
            for _ in 0..500 {
                lateral.road_roll(&input, &input.live, None, 0.);
            }
            assert_eq!(lateral.roll.bias, 0., "seen {seen} checks {checks}");

            input.startup.services.live.seen = true;
            input.startup.services.live.checks = true;
            lateral.road_roll(&input, &input.live, None, 0.);
            assert!(lateral.roll.bias > 0.);
        }
    }

    /// The roll comes from the `live` the controller passes, which is cleared
    /// until lateral is ready, not from the raw message.
    #[test]
    fn roll_is_read_from_the_passed_live_parameters() {
        let mut input = input(0.04);
        input.torque_checks = false;
        let cleared = input.live.for_inactive(Service::default(), 15.).roll;
        assert_eq!(cleared, 0.);
        let passed = LiveParameters {
            roll: 0.01,
            ..input.live
        };
        input.live.roll = 0.04;
        let mut lateral = lateral(1);
        let mut roll = 0.;
        for _ in 0..500 {
            roll = lateral.road_roll(&input, &passed, None, 0.);
        }
        assert!((roll - 0.01).abs() < 1e-3, "{roll}");
        assert!(lateral.roll.bias < 0.01, "{}", lateral.roll.bias);
    }

    /// A NaN curvature on either side is not a straight road.
    #[test]
    fn nan_curvature_teaches_nothing() {
        let input = {
            let mut input = input(0.04);
            input.torque_checks = false;
            input
        };
        let cases = [
            (None, f64::NAN),
            (Some(0.), f64::NAN),
            (Some(f64::NAN), 0.),
            (Some(f64::INFINITY), 0.),
            (Some(f64::NAN), f64::NAN),
        ];
        for (command, measured) in cases {
            let mut lateral = lateral(1);
            let mut roll = 0.;
            for _ in 0..500 {
                roll = lateral.road_roll(&input, &input.live, command, measured);
            }
            assert_eq!(lateral.roll.bias, 0., "{command:?} {measured}");
            assert!((roll - 0.04).abs() < 1e-9, "{roll}");
        }
        let mut lateral = lateral(1);
        lateral.road_roll(&input, &input.live, Some(0.), 0.);
        assert!(lateral.roll.bias > 0.);
    }

    struct MapParams(std::collections::BTreeMap<&'static str, f64>);
    impl Parameters for MapParams {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(*self.0.get(key).unwrap_or(&0.) as i32)
        }
        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            Ok(*self.0.get(key).unwrap_or(&0.))
        }
        fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
            Ok(self.integer(key)? == 1)
        }
        fn string(&mut self, _key: &'static str) -> Result<Option<String>, Error> {
            Ok(None)
        }
        fn put_integer(&mut self, _key: &'static str, _value: i32) -> Result<(), Error> {
            Ok(())
        }
        fn put_boolean(&mut self, _key: &'static str, _value: bool) -> Result<(), Error> {
            Ok(())
        }
    }

    fn refresh(lat: &mut Lateral, params: &mut MapParams, input: &Inputs) {
        lat.frame = 9;
        lat.refresh(params).unwrap();
        lat.live(input);
    }

    #[test]
    fn dormant_legacy_values_do_not_apply_before_migration() {
        let mut lat = lateral(0);
        let mut params = MapParams(std::collections::BTreeMap::from([
            ("LateralTorqueCustom", 0.),
            ("LateralTorqueAccelFactor", 2500.),
            ("LateralTorqueFriction", 100.),
            ("LateralTorqueKpV", 150.),
            ("LateralTorqueKiV", 20.),
            ("LateralTorqueKf", 85.),
            ("LateralTorqueKd", 10.),
        ]));
        let torque = lat.torque.as_mut().unwrap();
        torque.factor = 2.964;
        torque.friction = 0.078;
        lat.defaults = lat.torque.clone();
        refresh(&mut lat, &mut params, &Inputs::default());
        let torque = lat.torque.as_ref().unwrap();
        assert_eq!((torque.factor, torque.friction), (2.964, 0.078));
        let gains = &lat.pid.as_ref().unwrap().gains;
        assert_eq!(
            (gains.p.y[0], gains.i.y[0], gains.f, gains.d.y[0]),
            (1., 0.1, 1., 0.)
        );
        lat.live(&input(0.));
        let torque = lat.torque.unwrap();
        assert_eq!((torque.factor, torque.friction), (2.4, 0.12));
    }

    #[test]
    fn each_gain_is_independent_and_keeps_live_torque() {
        let mut lat = lateral(0);
        for (key, raw, expected) in [
            ("LateralTorqueKf", 85., [1., 0.1, 0.85, 0.]),
            ("LateralTorqueKpV", 140., [1.4, 0.1, 1., 0.]),
            ("LateralTorqueKiV", 20., [1., 0.2, 1., 0.]),
            ("LateralTorqueKd", 10., [1., 0.1, 1., 0.1]),
        ] {
            let mut params = MapParams(std::collections::BTreeMap::from([
                (openpilot_params::TORQUE_INDIVIDUAL, 1.),
                (key, raw),
            ]));
            let mut sample = input(0.);
            refresh(&mut lat, &mut params, &sample);
            let gains = &lat.pid.as_ref().unwrap().gains;
            assert_eq!(
                [gains.p.y[0], gains.i.y[0], gains.f, gains.d.y[0]],
                expected
            );
            sample.torque.factor = 2.65;
            sample.torque.friction = 0.09;
            lat.live(&sample);
            let torque = lat.torque.as_ref().unwrap();
            assert_eq!((torque.factor, torque.friction), (2.65, 0.09));
        }
    }

    #[test]
    fn factor_and_friction_release_independently_on_the_refresh_frame() {
        let mut lat = lateral(0);
        let mut params = MapParams(std::collections::BTreeMap::from([
            (openpilot_params::TORQUE_INDIVIDUAL, 1.),
            ("LateralTorqueCustom", 1.),
            ("LateralTorqueKf", 85.),
        ]));
        let mut sample = input(0.);
        for (factor, friction, expected) in [
            (3500., 0., (3.5, 0.12)),
            (0., 150., (2.4, 0.15)),
            (3100., 160., (3.1, 0.16)),
            (0., 0., (2.4, 0.12)),
            (999., 1001., (2.4, 0.12)),
        ] {
            params.0.insert("LateralTorqueAccelFactor", factor);
            params.0.insert("LateralTorqueFriction", friction);
            refresh(&mut lat, &mut params, &sample);
            let torque = lat.torque.as_ref().unwrap();
            assert_eq!((torque.factor, torque.friction), expected);
            assert_eq!(lat.pid.as_ref().unwrap().gains.f, 0.85);
        }
        sample.torque_checks = false;
        sample.torque.factor = 4.;
        refresh(&mut lat, &mut params, &sample);
        assert_eq!(lat.torque.unwrap().factor, 2.4);
    }

    #[test]
    fn zero_restores_defaults_including_pid_gains() {
        let mut lat = lateral(0);
        let default_gains = lat.defaults.as_ref().unwrap().gains.clone();
        let default_factor = lat.defaults.as_ref().unwrap().factor;
        let default_friction = lat.defaults.as_ref().unwrap().friction;
        let default_offset = lat.defaults.as_ref().unwrap().offset;

        let mut on = MapParams(std::collections::BTreeMap::from([
            (openpilot_params::TORQUE_INDIVIDUAL, 1.),
            ("LateralTorqueAccelFactor", 3500.),
            ("LateralTorqueFriction", 250.),
            ("LateralTorqueKpV", 200.),
            ("LateralTorqueKiV", 50.),
            ("LateralTorqueKf", 120.),
            ("LateralTorqueKd", 15.),
        ]));
        lat.frame = 9;
        lat.refresh(&mut on).unwrap();
        assert!(lat.manual_factor && lat.manual_friction);
        assert!((lat.torque.as_ref().unwrap().factor - 3.5).abs() < 1e-6);
        assert!((lat.torque.as_ref().unwrap().friction - 0.25).abs() < 1e-6);
        assert!((lat.pid.as_ref().unwrap().gains.f - 1.2).abs() < 1e-6);

        let mut off = MapParams(std::collections::BTreeMap::from([(
            openpilot_params::TORQUE_INDIVIDUAL,
            1.,
        )]));
        lat.frame = 19;
        lat.refresh(&mut off).unwrap();
        assert!(!lat.manual_factor && !lat.manual_friction);
        let torque = lat.torque.as_ref().unwrap();
        assert_eq!(torque.factor, default_factor);
        assert_eq!(torque.friction, default_friction);
        assert_eq!(torque.offset, default_offset);
        let gains = &lat.pid.as_ref().unwrap().gains;
        assert_eq!(gains.p.y, default_gains.p.y);
        assert_eq!(gains.i.y, default_gains.i.y);
        assert_eq!(gains.d.y, default_gains.d.y);
        assert_eq!(gains.f, default_gains.f);
    }
}
