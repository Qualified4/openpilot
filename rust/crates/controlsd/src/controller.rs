use crate::{
    config::Config,
    inputs::{Inputs, Pose},
    interface::ControlInterface,
    lateral::{Lateral, Log},
    longitudinal::Longitudinal,
    model_centering::ModelCentering,
    parameters::Parameters,
    suspend::Suspend,
    Error,
};
use openpilot_control_policy::{
    drive::{self, Plan},
    math::{interp, maximum, smooth},
    pid::{Gain, Gains, Multiplicative, Pid, Step},
    vehicle::VehicleModel,
};

pub struct Command {
    pub enabled: bool,
    pub lateral: bool,
    pub longitudinal: bool,
    pub left: bool,
    pub right: bool,
    /// `carControl.assistantLaneSignalId` for a native voice indicator.
    pub assistant_id: String,
    pub accel: f32,
    pub target: f32,
    pub jerk: f32,
    pub curvature: f32,
    pub torque: f32,
    pub angle: f32,
    pub log: Log,
    pub errors: Vec<String>,
}
pub struct Controls {
    pub config: Config,
    pub interface: ControlInterface,
    pub vm: VehicleModel,
    pub longitudinal: Longitudinal,
    pub lateral: Lateral,
    pub suspend: Suspend,
    pub meb: Option<Pid>,
    pub curvature: f64,
    pub desired: f64,
    /// The model's (or lane plan's) curvature after the jerk and lateral
    /// acceleration limits, without the laneless centring correction.
    pub model_curvature: f64,
    /// The centring correction added to `model_curvature` last step.
    pub centering_curvature: f64,
    pub safety_limited: bool,
    pub lateral_startup: openpilot_control_policy::lateral_readiness::Gate,
    pub lateral_started: bool,
    pub lane_lines: bool,
    /// carrot PR580 `lat_err_frames`: angle error above 3 deg in a row.
    pub lat_err_frames: u32,
    model_centering: ModelCentering,
    pub turn_speed: i32,
    pub calibration: [f64; 3],
    pub pose: Option<Pose>,
    pub physical_hold: crate::physical_hold::HoldReader,
}
impl Controls {
    pub fn new(
        config: Config,
        interface: ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut meb = config.meb().then(|| {
            Pid::new(
                Gains {
                    p: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 1.45],
                    },
                    i: Gain {
                        x: vec![10., 40.],
                        y: vec![0., 0.12],
                    },
                    d: Gain::constant(0.),
                    f: 1.,
                },
                [-0.2, 0.2],
            )
        });
        if let Some(pid) = &mut meb {
            pid.multiplicative = Some(Multiplicative {
                previous_override: false,
                factor: 1.,
                min_command: 1e-10,
                reduction_time: 1.,
            });
        }
        let turn_speed = params.integer("AutoTurnControlSpeedTurn")?;
        let longitudinal = Longitudinal::new(&config, params)?;
        let lateral = Lateral::new(&config, &interface, params)?;
        let vm = VehicleModel::new(config.physical.clone());
        let physical_hold = crate::physical_hold::HoldReader::new(&config);
        Ok(Self {
            config,
            interface,
            vm,
            longitudinal,
            lateral,
            suspend: Suspend::default(),
            meb,
            curvature: 0.,
            desired: 0.,
            model_curvature: 0.,
            centering_curvature: 0.,
            safety_limited: false,
            lateral_startup: Default::default(),
            lateral_started: false,
            lane_lines: false,
            lat_err_frames: 0,
            model_centering: ModelCentering::default(),
            turn_speed,
            calibration: [0.; 3],
            pose: None,
            physical_hold,
        })
    }
    /// controlsState.lanelessCenteringAccel (m/s²) and lanelessCenteringBlock.
    pub fn laneless_centering(&self) -> (f64, u32) {
        let centering = &self.model_centering.centering;
        (centering.accel_out, centering.block)
    }
    pub fn control(
        &mut self,
        input: &Inputs,
        params: &mut impl Parameters,
    ) -> Result<Command, Error> {
        self.update_pose(input);
        let cs = &input.car;
        let lateral_ready = self.lateral_startup.update(input.startup_inputs());
        let live = if lateral_ready {
            input.live
        } else {
            input.live.for_inactive(
                input.startup.services.live,
                self.config.physical.steer_ratio,
            )
        };
        let ratio = drive::steer_ratio(
            live.ratio,
            params.float("SteerRatioRate")?,
            params.float("CustomSR")?,
        );
        self.vm.update_geometry(input.center_to_front_ratio);
        self.vm.update(maximum(live.stiffness, 0.1), ratio);
        let angle = (cs.steer_angle - live.offset).to_radians();
        self.curvature = -self.vm.curvature(angle, cs.speed, live.roll)?;
        if self.config.angle
            && matches!(self.config.tuning, crate::config::Tuning::Torque(_))
            && input.torque_checks
            && input.torque.use_params
        {
            return Err(Error::Contract(
                "angle controller cannot update torque tuning",
            ));
        }
        self.lateral.live(input);
        let jetlink_lost =
            input.model.jetlink_latched || (input.model.jetlink && !input.model_checks);
        let always = cs.driving_gear && params.boolean("AlwaysLateral")? && !jetlink_lost;
        let below = cs.speed.abs() <= maximum(self.config.min_steer_speed, 0.3);
        let standstill = self.config.brand == "tesla" && self.config.standstill_steering;
        let lateral = input.selfdrive.current
            && (input.selfdrive.active || always)
            && cs.lat_enabled
            && !cs.fault_temporary
            && !cs.fault_permanent
            && ((cs.standstill && standstill) || (!cs.standstill && !below));
        // AlwaysLateral must also stop while manager drains workers for an impact reboot.
        let impact_reboot = params.boolean("ImpactDashcamReboot")?;
        let lateral = self.suspend.update(cs, lateral, params)?
            && lateral_ready
            && !input.vehicle_fault
            && !impact_reboot;
        let longitudinal = input.selfdrive.enabled
            && !input.override_long
            && !input.vehicle_fault
            && !impact_reboot
            && self.config.openpilot_long;
        if !lateral {
            self.lateral.reset();
        }
        if lateral && !self.lateral_started {
            self.desired = self.curvature;
            self.model_curvature = self.curvature;
            self.centering_curvature = 0.;
            self.lateral_started = true;
        }
        if !longitudinal {
            self.longitudinal.reset();
        }
        let limits = self.interface.identity.accel_limits(
            self.config.flags,
            cs.speed,
            cs.cruise * (1. / 3.6),
        )?;
        self.longitudinal.road_pitch = self
            .pose
            .as_ref()
            .filter(|_| input.calibration_valid && input.live_pose_valid)
            .map_or(0., |pose| pose.orientation[1]);
        let [accel, target, jerk] =
            self.longitudinal
                .update(&self.config, params, longitudinal, input, limits)?;
        self.lane_lines = input.lateral.lane_lines
            && input.carrot.turn_speed.abs() > f64::from(params.integer("UseLaneLineCurveSpeed")?);
        let tau = params.float("LatSmoothSec")? * 0.01;
        let delay = params.float("SteerActuatorDelay")? * 0.01;
        let delay = if delay == 0. { input.delay } else { delay };
        let lag = || {
            drive::lag_adjusted(
                cs.speed,
                delay + tau,
                Plan {
                    psis: &input.lateral.psis,
                    curvatures: &input.lateral.curvatures,
                    distances: &input.lateral.distances,
                },
            )
        };
        // ccnc-hda1 controlsd (e4fe0dbf6): the model curvature and the
        // centring correction are smoothed and limited apart, so a side that
        // closes can take the correction back in one step.
        let mut correction = 0.;
        let mut correction_limits = None;
        let new = if !lateral {
            self.curvature
        } else if self.config.meb() {
            if input.lateral.lane_lines && !input.lateral.curvatures.is_empty() {
                smooth(lag()?, self.model_curvature, tau)
            } else {
                input.model.desired_curvature
            }
        } else if self.lane_lines {
            if input.lateral.curvatures.is_empty() {
                self.curvature
            } else {
                smooth(lag()?, self.model_curvature, tau)
            }
        } else {
            let raw = self.model_centering.correction(input, params)?;
            correction_limits = Some(self.model_centering.centering.curvature_limits);
            correction = smooth(raw, self.centering_curvature, 0.05);
            // τ 0.05 s: 0.1 delays corner entry and overturns the exit (ccnc-hda1 item 106).
            smooth(input.model.desired_curvature, self.model_curvature, 0.05)
        };
        if !lateral || self.lane_lines || self.config.meb() {
            self.model_centering.reset();
        }
        let model_prev = self.model_curvature;
        let (model_curvature, mut curvature_limited) =
            drive::clip_curvature(cs.speed, model_prev, new, live.roll)?;
        self.model_curvature = model_curvature;
        if let Some((left, right)) = correction_limits.filter(|_| correction != 0.) {
            // Leave room to remove the correction in one step if a side
            // closes, with 20 % of the step kept for changes in model rate and speed.
            let step = 0.8 * drive::curvature_step_limit(cs.speed);
            let model_step = model_curvature - model_prev;
            let low = left.max(0f64.min(0f64.max(model_step) - step));
            let high = right.min(0f64.max(0f64.min(model_step) + step));
            correction = if correction < low {
                low
            } else if correction > high {
                high
            } else {
                correction
            };
        }
        if correction != 0. || self.centering_curvature != 0. {
            let (command, limited) = drive::clip_curvature(
                cs.speed,
                self.desired,
                model_curvature + correction,
                live.roll,
            )?;
            curvature_limited = limited;
            correction = command - model_curvature;
        }
        self.centering_curvature = correction;
        self.desired = model_curvature + correction;
        let desired = self.desired;
        let mut curvature = desired;
        if let Some(pid) = &mut self.meb {
            if !lateral {
                pid.reset();
            } else {
                let compensation = -self.vm.roll(live.roll, cs.speed)?;
                let no_roll = -self.vm.curvature(angle, cs.speed, 0.)?;
                let mut actual = no_roll - compensation;
                if let Some(pose) = &self.pose {
                    if cs.speed > 5. {
                        actual = interp(
                            cs.speed,
                            &[2., 5.],
                            &[actual, pose.angular[2] / maximum(cs.speed, 0.1)],
                        )?;
                    }
                }
                let mut step = Step::new(desired - actual, cs.speed, desired - compensation);
                step.freeze = self.safety_limited || cs.speed < 5. || cs.steering_pressed;
                step.driver_override = cs.steering_pressed;
                curvature = pid.update(step)? + (cs.steer_curvature - no_roll);
            }
        }
        let (torque, angle, log) = self.lateral.update(
            &self.interface,
            params,
            crate::lateral::Request {
                config: &self.config,
                vm: &self.vm,
                input,
                live: &live,
                active: lateral,
                curvature: desired,
                limited: self.safety_limited,
                curvature_limited,
            },
        )?;
        let route = input.model.assistant_route.as_str();
        let native_voice = route == "native" && !input.model.assistant_id.is_empty() && lateral;
        let lane_lamps = input.selfdrive.current
            && input.model.lane_change
            && (matches!(route, "" | "ordinary") || native_voice);
        let mut command = Command {
            enabled: input.selfdrive.enabled && !impact_reboot,
            lateral,
            longitudinal,
            // carrot voice_indicator.set_lane_change_blinkers: only ordinary or
            // admitted native voice maneuvers drive the lane-change lamps.
            left: lane_lamps && input.model.lane_left,
            right: lane_lamps && input.model.lane_right,
            assistant_id: if native_voice {
                input.model.assistant_id.clone()
            } else {
                String::new()
            },
            accel: accel as f32,
            target: target as f32,
            jerk: jerk as f32,
            curvature: curvature as f32,
            torque: torque as f32,
            angle: angle as f32,
            log,
            errors: Vec::new(),
        };
        crate::sanitize::apply(&mut command, self.longitudinal.state)?;
        Ok(command)
    }
}
