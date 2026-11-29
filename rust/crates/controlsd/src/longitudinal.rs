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
            stop_distance: DEFAULT_STOP_DISTANCE,
            unified: UnifiedLongController::default(),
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
            let relief = eligible_relief(config, input, limits[1]);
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
        self.last = clip(out.a_cmd, limits[0], limits[1]);
        Ok([self.last, plan.acceleration, out.j_cmd])
    }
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
    fn unified_stop_and_launch_use_the_controller_output() {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_stopping_decel_rate(0.8);
        cp.set_v_ego_starting(0.2);
        let config = Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap();
        let root = std::env::temp_dir().join(format!("controlsd-limo-{}", std::process::id()));
        let mut params = openpilot_params::Params::open(&root, "d").unwrap();
        params.put("StoppingAccel", b"-80").unwrap();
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
}
