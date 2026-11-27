use crate::limousine::{Launch, Stop, EMERGENCY, MIN_ACTIVE_SPEED};
use crate::{config::Config, inputs::Inputs, parameters::Parameters, Error};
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
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    pub stopping_accel: f64,
    pub reads: u8,
    pub(crate) road_pitch: f64,
    raw_stopping_accel: Option<f64>,
    stop: Stop,
    launch: Launch,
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

impl Longitudinal {
    fn refresh_tuning(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
    ) -> Result<(), Error> {
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            self.pid.gains = Gains::constants(1., 0., 1.);
        } else if config.long_gains.p.x.len() == 1 && config.long_gains.i.x.len() == 1 {
            self.pid.gains.p.y = vec![params.float("LongTuningKpV")? * 0.01];
            self.pid.gains.i.y = vec![params.float("LongTuningKiV")? * 0.001];
            self.pid.gains.f = params.float("LongTuningKf")? * 0.01;
        }
        Ok(())
    }

    pub fn new(config: &Config, params: &mut impl Parameters) -> Result<Self, Error> {
        let mut out = Self {
            state: State::Off,
            pid: Pid::new(config.long_gains.clone(), [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            stopping_accel: 0.,
            reads: 0,
            road_pitch: 0.,
            raw_stopping_accel: None,
            stop: Stop::default(),
            launch: Launch::default(),
        };
        out.refresh_stop(params)?;
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            out.pid.gains = Gains::constants(1., 0., 1.);
        } else if ray_pedal_control(config) {
            out.refresh_tuning(config, params)?;
        }
        Ok(out)
    }
    fn refresh_stop(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        let value = params.float("StoppingAccel")?;
        self.stopping_accel =
            clip(if value.is_finite() { value } else { -50. }, -100., -50.) * 0.01;
        Ok(())
    }
    fn reset_pid(&mut self) {
        self.pid.reset();
        self.correction = 0.;
    }
    pub fn reset(&mut self) {
        self.reset_pid();
        self.raw_stopping_accel = None;
        self.stop = Stop::default();
        self.launch = Launch::default();
    }
    fn transition(&mut self, config: &Config, active: bool, input: &Inputs) {
        let cs = &input.car;
        let stop = input.longitudinal.stop;
        let starting = !stop && !cs.cruise_standstill && !cs.brake;
        self.state = if !active {
            State::Off
        } else {
            match self.state {
                State::Off if !starting => State::Stopping,
                State::Off | State::Stopping if starting => {
                    if config.starting_state {
                        State::Starting
                    } else {
                        State::Pid
                    }
                }
                State::Starting | State::Pid if stop => {
                    if cs.accel > self.stopping_accel
                        || (input.radar.lead.status && input.radar.lead.distance < 4.)
                        || self.state == State::Starting
                    {
                        State::Stopping
                    } else {
                        self.state
                    }
                }
                State::Starting | State::Pid if cs.speed > config.starting_speed => State::Pid,
                other => other,
            }
        };
        if active && cs.soft_hold {
            self.state = State::Stopping;
        }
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
        self.transition(config, active, input);
        let plan = &input.longitudinal;
        let emergency =
            plan.fcw || (plan.acceleration.is_finite() && plan.acceleration < EMERGENCY);
        if self.state != State::Stopping {
            self.raw_stopping_accel = None;
        }
        let mut output = match self.state {
            State::Off => {
                self.reset();
                0.
            }
            State::Stopping => {
                let raw = self.raw_stopping_accel.get_or_insert(self.last);
                if input.car.soft_hold {
                    *raw = config.stop_accel;
                } else if *raw > self.stopping_accel {
                    *raw = minimum(*raw, 0.) - config.stop_rate * 0.01;
                }
                if input.car.speed <= MIN_ACTIVE_SPEED
                    && !emergency
                    && !input.car.soft_hold
                    && self.stop.active
                {
                    *raw = self.stopping_accel.min(self.last);
                }
                let mut output = *raw;
                if emergency && plan.acceleration.is_finite() {
                    output = output.min(plan.acceleration);
                }
                self.reset_pid();
                self.launch.notify_stopping();
                output
            }
            State::Starting => {
                self.reset_pid();
                config.start_accel
            }
            State::Pid => {
                let relief = eligible_relief(config, input, limits[1]);
                if relief == 0. {
                    self.correction = 0.;
                }
                let error = if config.brand == "toyota" {
                    plan.acceleration - input.car.accel
                } else {
                    plan.speed - input.car.speed
                };
                let mut step = Step::new(error, input.car.speed, plan.acceleration);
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
            }
        };
        let enabled = active && !input.car.soft_hold && !input.car.brake && !input.car.gas;
        let pitch = if self.road_pitch.is_finite() {
            self.road_pitch
        } else {
            0.
        };
        if matches!(self.state, State::Pid | State::Stopping) {
            output = self.stop.update(
                output,
                self.last,
                input,
                enabled,
                self.state == State::Stopping,
                pitch,
            );
            if self.state == State::Stopping
                && self.stop.safety_override
                && plan.acceleration.is_finite()
            {
                output = output.min(plan.acceleration);
            }
        } else {
            self.stop = Stop::default();
        }
        let mut jerk = plan.jerk;
        if matches!(self.state, State::Starting | State::Pid) {
            output = self.launch.update(
                output,
                self.last,
                input,
                enabled,
                self.state == State::Starting,
                pitch,
            );
            if let Some(shaped) = self.launch.shaped_jerk {
                let aligned = 0.5 * shaped;
                if self.launch.tracking_upstream {
                    jerk = aligned;
                } else if jerk > 0. {
                    jerk = jerk.min(aligned);
                }
            }
        }
        self.last = clip(output, limits[0], limits[1]);
        Ok([self.last, plan.acceleration, jerk])
    }
}
fn eligible_relief(config: &Config, input: &Inputs, upper: f64) -> f64 {
    let p = &input.longitudinal;
    let cs = &input.car;
    let radar = &input.radar;
    if p.coast_target > 0.
        && p.coast_percent > 0
        && config.openpilot_long
        && (0. ..=0.2).contains(&input.plan_age)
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
    fn limousine_stop_and_launch_use_the_controller_output() {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_stopping_decel_rate(0.8);
        cp.set_v_ego_starting(0.2);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let root = std::env::temp_dir().join(format!("controlsd-limo-{}", std::process::id()));
        let mut params = openpilot_params::Params::open(&root, "d").unwrap();
        params.put("StoppingAccel", b"-80").unwrap();
        let mut control = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        let limits = [-4., 2.];

        control.last = -1.3;
        input.car.speed = 1.7;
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
        assert!(eased > -1.1 && eased <= -0.42);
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
        control.road_pitch = 0.2;
        let [first, _, first_jerk] = control
            .update(&config, &mut params, true, &input, limits)
            .unwrap();
        assert!(first > 0. && first < 0.004);
        assert!((first_jerk - 0.90).abs() < 1e-12);
        for _ in 1..38 {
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
}
