use crate::{
    config::{Config, Torque, Tuning},
    inputs::{CarState, Inputs, LiveParameters},
    interface::ControlInterface,
    parameters::Parameters,
    roll_ff::{RollFeedforward, Sample},
    torque_neural::Neural,
    Error,
};
use openpilot_control_policy::{
    math::clip,
    pid::{Gain, Pid, Step},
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
    pub saturated: bool,
}
pub struct Lateral {
    pub saturation: f64,
    pub limit: f64,
    pub pid: Option<Pid>,
    pub torque: Option<Torque>,
    pub defaults: Option<Torque>,
    pub custom: i32,
    pub frame: u64,
    pub neural: Option<Neural>,
    pub roll: RollFeedforward,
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
            custom: 0,
            frame: 0,
            neural: None,
            roll: RollFeedforward::default(),
        };
        if !config.angle {
            match &config.tuning {
                Tuning::Pid(gains) => out.pid = Some(Pid::new(gains.clone(), [-1., 1.])),
                Tuning::Torque(torque) => {
                    out.pid = Some(Pid::new(torque.gains.clone(), [-1., 1.]));
                    out.torque = Some(torque.clone());
                    out.defaults = Some(torque.clone());
                    out.custom = params.integer("LateralTorqueCustom")?;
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
        if self.custom <= 0 && input.torque_checks && input.torque.use_params {
            if let Some(torque) = &mut self.torque {
                torque.factor = input.torque.factor;
                torque.offset = input.torque.offset;
                torque.friction = input.torque.friction;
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
        self.roll.update(Sample {
            roll: input.live.roll,
            speed: input.car.speed,
            curvature: measured.abs().max(command.map_or(0., f64::abs)),
            valid: live.valid && live.sensor_valid && live.posenet_valid,
            // The live value, not `torque.offset`: LateralTorqueCustom only
            // decides whether that copy is refreshed, and nothing reads it.
            torque_offset: input.torque_checks.then(|| f64::from(input.torque.offset)),
        })
    }
    pub(crate) fn refresh(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        self.frame += 1;
        if !self.frame.is_multiple_of(10) {
            return Ok(());
        }
        let custom = params.integer("LateralTorqueCustom")?;
        let torque = self
            .torque
            .as_mut()
            .ok_or(Error::Contract("torque tuning"))?;
        let defaults = self
            .defaults
            .as_ref()
            .ok_or(Error::Contract("torque defaults"))?;
        if custom > 0 {
            torque.factor = (params.float("LateralTorqueAccelFactor")? * 0.001) as f32;
            torque.friction = (params.float("LateralTorqueFriction")? * 0.001) as f32;
            let p = params.float("LateralTorqueKpV")? * 0.01;
            let i = params.float("LateralTorqueKiV")? * 0.01;
            let f = params.float("LateralTorqueKf")? * 0.01;
            let d = params.float("LateralTorqueKd")? * 0.01;
            let pid = self.pid.as_mut().ok_or(Error::Contract("torque PID"))?;
            pid.gains.p = Gain::constant(p);
            pid.gains.i = Gain::constant(i);
            pid.gains.f = f;
            pid.gains.d = Gain::constant(d);
            torque.offset = defaults.offset;
        } else if self.custom > 1 {
            torque.factor = defaults.factor;
            torque.friction = defaults.friction;
            torque.offset = defaults.offset;
        }
        self.custom = custom;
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
    use openpilot_control_policy::pid::Gains;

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
            custom,
            frame: 0,
            neural: None,
            roll: RollFeedforward::default(),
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
        Inputs {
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

    /// LateralTorqueCustom=0 copies torqued's offset into the tuning and =1
    /// does not, but the feedforward never reads that copy. Both modes take
    /// the same constant roll out exactly once.
    #[test]
    fn custom_and_live_tuning_subtract_the_same_roll_once() {
        let input = input(0.0265 + 0.02);
        let mut rolls = Vec::new();
        for custom in [0, 1] {
            let mut lateral = lateral(custom);
            lateral.live(&input);
            let copied = lateral.torque.as_ref().unwrap().offset;
            assert_eq!(copied, if custom == 0 { -0.26 } else { 0. });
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
}
