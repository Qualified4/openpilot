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
    drive,
    math::{interp, maximum, smooth},
    pid::{Gain, Gains, Multiplicative, Pid, Step},
    vehicle::VehicleModel,
};

/// The laneless smoothing of the model's curvature in controlsd.
/// lagd measures the lateral delay from the curvature before this filter
/// (`desiredCurvatureTarget`), so `liveDelay` includes it; places that need
/// the actuator alone subtract it. Same value as
/// `openpilot_torqued::CONTROLS_LATERAL_SMOOTH_S`.
pub const LANELESS_SMOOTH_S: f64 = 0.05;

/// Without cruise, selfdrived warns after 1 s of model silence. Leave the
/// driver the same 3 s to take over as during a soft disable.
const RELEASE_S: f64 = 4.;
/// Control cycles (1 s) with a sound model after which it steers again.
const STEADY: u32 = 100;

#[derive(Default)]
pub struct AlwaysLateral {
    lost: bool,
    steady: u32,
}
impl AlwaysLateral {
    /// Steering without cruise, where the setting asks for it.
    fn update(&mut self, input: &Inputs, wanted: bool) -> bool {
        self.steady = if input.model_checks {
            self.steady.saturating_add(1)
        } else {
            0
        };
        if input.model_age > RELEASE_S {
            self.lost = true;
        } else if self.steady >= STEADY {
            self.lost = false;
        }
        input.car.driving_gear && wanted && !self.lost
    }
}

/// Whether the last cycle steered. A pause of the model is bridged for steering under way;
/// it must not begin on the curvature of a model that is silent.
#[derive(Default)]
pub struct Steering(bool);
impl Steering {
    fn update(&mut self, input: &Inputs, wanted: bool) -> bool {
        self.0 = wanted && (self.0 || current_model(input));
        self.0
    }
}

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
    pub always: AlwaysLateral,
    pub steering: Steering,
    pub meb: Option<Pid>,
    pub curvature: f64,
    pub desired: f64,
    /// The curvature aimed at before controlsd's own smoothing
    /// (`controlsState.desiredCurvatureTarget`, lagd's input).
    pub target: f64,
    /// The model’s curvature after the jerk and lateral
    /// acceleration limits, without the laneless centring correction.
    pub model_curvature: f64,
    /// The centring correction added to `model_curvature` last step.
    pub centering_curvature: f64,
    pub safety_limited: bool,
    pub lateral_startup: openpilot_control_policy::lateral_readiness::Gate,
    pub lateral_started: bool,
    /// carrot PR580 `lat_err_frames`: angle error above 3 deg in a row.
    pub lat_err_frames: u32,
    model_centering: ModelCentering,
    history: CenteringHistory,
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
            always: AlwaysLateral::default(),
            steering: Steering::default(),
            meb,
            curvature: 0.,
            desired: 0.,
            target: 0.,
            model_curvature: 0.,
            centering_curvature: 0.,
            safety_limited: false,
            lateral_startup: Default::default(),
            lateral_started: false,
            lat_err_frames: 0,
            model_centering: ModelCentering::default(),
            history: CenteringHistory::default(),
            turn_speed,
            calibration: [0.; 3],
            pose: None,
            physical_hold,
        })
    }
    /// controlsState.lanelessCenteringAccel (m/s²) and lanelessCenteringBlock.
    pub fn laneless_centering(&self) -> (f64, u32) {
        let centering = &self.model_centering.centering;
        if self.model_centering.active {
            (centering.accel_out, centering.block)
        } else {
            (0., 0)
        }
    }
    /// Signed predictive guard request before final physical limits, m/s².
    pub fn boundary_guard_accel(&self) -> f64 {
        self.model_centering.centering.guard_accel()
    }

    /// The line the laneless centre came from: −1 left, +1 right, 0 both.
    pub fn centering_anchor(&self) -> i8 {
        self.model_centering.centering.anchor_side
    }

    /// Blend and directional vetoes used for offline replay diagnostics.
    pub fn centering_diagnostics(&self) -> (f64, (f64, f64)) {
        let centering = &self.model_centering.centering;
        (centering.blend, centering.curvature_limits)
    }
    /// Offline replay only. No additional cereal fields or per-tick logging.
    pub fn path_diagnostics(&self) -> [f64; 10] {
        let p = &self.model_centering.centering.path;
        [
            p.h,
            p.z,
            p.weights[0],
            p.weights[1],
            p.quality,
            self.history.shift,
            self.history.base,
            u8::from(p.urgent[0]) as f64,
            u8::from(p.urgent[1]) as f64,
            p.range,
        ]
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
        self.vm
            .update_geometry(geometry_ratio(input, lateral_ready));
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
        let always = self.always.update(input, params.boolean("AlwaysLateral")?);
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
        let (enabled, lateral, longitudinal) = activation(
            input,
            impact_reboot,
            self.suspend.update(cs, lateral, params)? && lateral_ready,
            self.config.openpilot_long,
        );
        let lateral = self.steering.update(input, lateral);
        if !lateral {
            self.lateral.reset();
        }
        let starting = lateral && !self.lateral_started;
        self.model_curvature = curvature_seed(self.model_curvature, self.curvature, starting);
        self.desired = curvature_seed(self.desired, self.curvature, starting);
        self.target = curvature_seed(self.target, self.curvature, starting);
        if starting || !self.centering_curvature.is_finite() {
            self.centering_curvature = 0.;
            self.history.seed(self.desired);
        }
        self.lateral_started |= lateral;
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
        let setting = params.float("SteerActuatorDelay")? * 0.01;
        // From the commanded curvature to the car's response: the torque
        // controller compares its P·I measurement with the target this old.
        let response_delay = if setting != 0. {
            setting
        } else if input.delay.is_finite() {
            input.delay
        } else {
            self.config.steer_delay
        };
        let laneless = lateral && !self.config.meb();
        let (raw, strength) = self.model_centering.correction(input, params, laneless)?;
        // (aim, smoothing time constant applied to it)
        let (aim, filter) = if !lateral {
            (self.curvature, None)
        } else if self.config.meb() {
            (input.model.desired_curvature, None)
        } else if input.model.desired_curvature.is_finite() {
            // Base τ 0.05 s above 30 km/h and in turns; extra low-speed straight damping (carrot 4e9f9869).
            let target = input.model.desired_curvature;
            let tau = drive::laneless_curvature_smooth_tau(cs.speed, target, self.model_curvature)?;
            (target, Some(tau))
        } else {
            (self.model_curvature, None)
        };
        let new = match filter {
            Some(tau) => smooth(aim, self.model_curvature, tau),
            None => aim,
        };
        let (model_curvature, mut curvature_limited) =
            drive::clip_curvature(cs.speed, self.model_curvature, new, live.roll)?;
        self.model_curvature = model_curvature;
        if !lateral || self.config.meb() {
            self.history.seed(model_curvature);
            self.desired = model_curvature;
        } else {
            let correcting =
                raw != 0. || self.history.correction != 0. || self.history.residual != 0.;
            let (desired, limited) = self.history.select_path_target(
                &self.model_centering.centering,
                PathTargetInput {
                    model: model_curvature,
                    previous: self.desired,
                    measured: self.curvature,
                    speed: cs.speed,
                    roll: live.roll,
                    raw,
                    strength,
                    laneless,
                },
            )?;
            self.desired = desired;
            if correcting {
                curvature_limited = limited;
            }
        }
        self.centering_curvature = self.desired - model_curvature;
        self.target = aim + self.centering_curvature;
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
                delay: response_delay,
                limited: self.safety_limited,
                curvature_limited,
            },
        )?;
        let (left, right, assistant_id) = lane_signals(input, lateral, impact_reboot);
        let mut command = Command {
            enabled,
            lateral,
            longitudinal,
            // carrot voice_indicator.set_lane_change_blinkers: only ordinary or
            // admitted native voice maneuvers drive the lane-change lamps.
            left,
            right,
            assistant_id: assistant_id.to_owned(),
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

// Before the first lateral readiness, nominal live parameters carry no
// centerToFrontRatio. Zero keeps the last usable geometry.
fn geometry_ratio(input: &Inputs, lateral_ready: bool) -> f64 {
    if lateral_ready || input.live.ready(input.startup.services.live) {
        input.center_to_front_ratio
    } else {
        0.
    }
}

// SCC consumes enabled independently of longActive. AlwaysLateral can run
// while disengaged, but neither path may bypass a fault or impact reboot.
pub(crate) fn activation(
    input: &Inputs,
    impact_reboot: bool,
    lateral: bool,
    openpilot_long: bool,
) -> (bool, bool, bool) {
    let allowed = !input.vehicle_fault && !impact_reboot;
    let enabled = input.selfdrive.enabled && allowed;
    (
        enabled,
        lateral && allowed,
        enabled && !input.override_long && openpilot_long,
    )
}

// The rate limiter and smoothing must use the same starting point.
fn curvature_seed(previous: f64, measured: f64, starting: bool) -> f64 {
    if starting || !previous.is_finite() {
        measured
    } else {
        previous
    }
}

fn current_model(input: &Inputs) -> bool {
    let model = &input.model;
    input.model_checks && model.desired_curvature.is_finite()
}

// The runtime reuses the last decoded model between publications. Apply
// freshness and route admission to the lamp and its request ID together.
fn lane_signals(input: &Inputs, lateral: bool, reboot: bool) -> (bool, bool, &str) {
    let model = &input.model;
    let off = (false, false, "");
    if !input.selfdrive.current
        || !current_model(input)
        || !input.car.can_valid
        || input.car.can_timeout
        || !input.car.driving_gear
        || input.vehicle_fault
        || reboot
        || !model.lane_change
        || model.lane_left == model.lane_right
    {
        return off;
    }
    let id = match model.assistant_route.as_str() {
        "" | "ordinary" => "",
        "native" if lateral && !model.assistant_id.is_empty() => model.assistant_id.as_str(),
        _ => return off,
    };
    (model.lane_left, model.lane_right, id)
}

pub(crate) struct PathTargetInput {
    pub model: f64,
    pub previous: f64,
    pub measured: f64,
    pub speed: f64,
    pub roll: f64,
    pub raw: f64,
    pub strength: f64,
    pub laneless: bool,
}

/// Keep the unmodified controller's history independent of the actual command.
#[derive(Default)]
pub(crate) struct CenteringHistory {
    pub base: f64,
    pub correction: f64,
    pub shift: f64,
    residual: f64,
    ordinary_previous: Option<f64>,
}

impl CenteringHistory {
    pub fn seed(&mut self, base: f64) {
        *self = Self {
            base,
            ..Self::default()
        };
    }

    pub fn select_path_target(
        &mut self,
        c: &crate::centering::Centering,
        input: PathTargetInput,
    ) -> Result<(f64, bool), Error> {
        // Keep both ordinary histories running under their original caps and
        // vetoes. Only the independent guard may use the extra authority.
        let previous = input.previous;
        let ordinary_previous = self.ordinary_previous.take();
        let v2 = input.speed.max(1.).powi(2);
        let mut input = input;
        input.previous = ordinary_previous.unwrap_or(previous);
        let (limits, urgent) = if let Some(ordinary) = c.ordinary {
            input.raw = ordinary.accel / v2;
            (ordinary.limits, ordinary.urgent)
        } else {
            (c.curvature_limits, c.urgent)
        };
        let (desired, limited) = self.ordinary_target(c, &input, limits, urgent)?;
        if c.ordinary.is_none() && ordinary_previous.is_none() {
            return Ok((desired, limited));
        }
        let base = (desired - input.model) * v2;
        let preferred = if c.ordinary.is_some() {
            crate::centering::guarded_accel(base, c.guard_accel())
        } else {
            base
        };
        // Apply the physical roll/jerk envelope to the actual command, also
        // on override. A forced withdrawal may require more than one tick.
        let (actual, hit) = limit_command(
            input.speed,
            input.roll,
            input.model,
            previous,
            preferred,
            (previous - input.previous) * v2,
            false,
        )?;
        if c.ordinary.is_some() || (actual - desired).abs() > 1e-15 {
            self.ordinary_previous = Some(desired);
            Ok((actual, limited || hit))
        } else {
            Ok((desired, limited || hit))
        }
    }

    fn ordinary_target(
        &mut self,
        c: &crate::centering::Centering,
        input: &PathTargetInput,
        limits: (f64, f64),
        urgent: bool,
    ) -> Result<(f64, bool), Error> {
        let PathTargetInput {
            model,
            previous,
            measured,
            speed,
            roll,
            raw,
            strength,
            laneless,
        } = *input;
        let (base, limited) = if raw != 0. || self.correction != 0. {
            apply_centering(CenteringRequest {
                speed,
                roll,
                model,
                measured,
                previous_command: self.base,
                previous_correction: self.correction,
                raw,
                strength,
                limits,
                straight_boost: c.straight_boost,
                anchor: c.anchor_side != 0,
                urgent: laneless && urgent,
            })?
        } else {
            (model, false)
        };
        let v2 = speed.max(1.).powi(2);
        let prior = (self.correction + self.residual) * v2;
        self.base = base;
        self.correction = base - model;
        let b = self.correction * v2;
        let d = c.path.distance(strength);
        self.shift = if laneless
            && measured.abs() < 0.0017
            && c.block & !(crate::centering::Block::Guard as u32) == 0
            && d * raw > 0.
            && d * b > 0.
            // Only a remaining command in the old direction must unwind.
            && prior * d >= 0.
        {
            d
        } else {
            0.
        };
        let a = self.shift * 2. * v2 / (1.5 * speed).max(15.).powi(2);
        // The base can shed 0.025 in one tick when its cap drops, even
        // with no path excess. Rate-limit the actual total on soft handoffs.
        // A negative excess does not imply that the car is steering left.
        let urgent = c.path.urgent[usize::from(prior > 0.)] || !laneless || strength == 0.;
        // Do not initiate a new correction in a bend. A straight's existing
        // excess still needs to fade across the 0.0017 boundary.
        // A smaller path request leaves the base in control. Its cap can
        // still drop abruptly when crossing back onto a straight.
        let base_only = self.residual == 0. && a.abs() <= b.abs();
        let soft = !urgent
            && ((measured.abs() < 0.001 && base_only) || (self.shift == 0. && self.residual != 0.));
        let ramp_down = soft && prior.abs() > 0.010 && prior.abs() - b * prior.signum() > 0.010;
        if base_only && !ramp_down {
            return Ok((base, limited));
        }
        let (lo, hi) = limits;
        let preferred = if ramp_down {
            // Anchor-only limits stop new input immediately. Only withdraw
            // the existing command, without crossing zero or adding authority.
            prior.signum() * (prior.abs() - 0.010)
        } else if self.shift == 0. {
            b.clamp(lo * v2, hi * v2)
        } else {
            let straight = ((0.0017 - measured.abs()) / 0.0007).clamp(0., 1.);
            let target = b + straight * a.signum() * (a.abs() - b.abs()).max(0.);
            let step = if target.abs() > prior.abs() {
                0.001
            } else {
                0.0015
            };
            // Follow total correction, never add an old excess to a rising base.
            let mut total = target.clamp(prior - step, prior + step).abs().max(b.abs());
            if measured.abs() >= 0.001 {
                total = total.min(b.abs().max(a.abs()));
            }
            (b.signum() * total).clamp(lo * v2, hi * v2)
        };
        // Once the old direction is gone, a deficit relative to the base
        // isn't authority to withdraw. Rejoin only on the clear side, at
        // the same rate on either side of the curve boundary. A returning
        // path target must not jump straight to its base floor either.
        let side = usize::from(b > 0.);
        let rejoin = b * prior >= 0.
            && b.abs() > prior.abs()
            && laneless
            && strength > 0.
            && c.block & !(crate::centering::Block::Guard as u32) == 0
            && c.path.weights[side] > 0.
            && !c.path.urgent[side];
        let preferred = if rejoin {
            let cap = prior.abs() + 0.010;
            preferred.clamp(-cap, cap)
        } else {
            preferred
        };
        let (desired, hit) = limit_command(
            speed,
            roll,
            model,
            previous,
            preferred,
            prior,
            ramp_down || (self.shift == 0. && !rejoin),
        )?;
        let desired = if preferred == b && (desired - base).abs() < 1e-15 {
            base
        } else {
            desired
        };
        self.residual = desired - base;
        Ok((desired, limited || hit))
    }
}
struct CenteringRequest {
    speed: f64,
    roll: f64,
    model: f64,
    measured: f64,
    previous_command: f64,
    previous_correction: f64,
    raw: f64,
    strength: f64,
    limits: (f64, f64),
    /// `Centering::straight_boost`: a held car offset's opening of the straight cap.
    straight_boost: f64,
    /// `Centering::anchor_side` is set: the curve's larger cap stays shut.
    anchor: bool,
    urgent: bool,
}

fn apply_centering(request: CenteringRequest) -> Result<(f64, bool), Error> {
    let CenteringRequest {
        speed,
        roll,
        model,
        measured,
        previous_command,
        previous_correction,
        raw,
        strength,
        limits,
        straight_boost,
        anchor,
        urgent,
    } = request;
    let speed_squared = maximum(speed, 1.).powi(2);
    let previous = previous_correction * speed_squared;
    let model_accel = model * speed_squared;
    let side_blocked = previous_correction < limits.0 || previous_correction > limits.1;
    let curve_cap = crate::centering::accel_cap(strength, model_accel);
    // Keep weak straight-line corrections out of the curve's larger authority.
    // Start opening the cap once the vehicle is already following a curve.
    // A car held well off the centre may open it up to 4× in the direction back.
    let boost = if raw * straight_boost > 0. {
        straight_boost.abs().min(1.)
    } else {
        0.
    };
    let straight_cap = ((0.012 + 0.036 * boost) * strength / 1.4).min(curve_cap);
    let opening = if anchor {
        0.
    } else {
        ((measured.abs() - 0.001) / 0.0007).clamp(0., 1.)
    };
    let cap = straight_cap + (curve_cap - straight_cap) * opening;
    let target = (raw * speed_squared)
        .clamp(-cap, cap)
        .clamp(limits.0 * speed_squared, limits.1 * speed_squared);
    let preferred = if urgent || side_blocked {
        0.
    } else if target == 0. || previous.abs() > cap {
        let step = if strength == 0. || previous.abs() > cap {
            0.025
        } else {
            0.010
        };
        target.clamp(previous - step, previous + step)
    } else {
        let step = 0.4 * strength * 0.01;
        smooth(target, previous, 0.05).clamp(previous - step, previous + step)
    };
    limit_command(
        speed,
        roll,
        model,
        previous_command,
        preferred,
        previous,
        target == 0. || urgent || side_blocked,
    )
}

fn limit_command(
    speed: f64,
    roll: f64,
    model: f64,
    previous_command: f64,
    preferred: f64,
    previous: f64,
    withdraw: bool,
) -> Result<(f64, bool), Error> {
    let speed_squared = maximum(speed, 1.).powi(2);
    let model_accel = model * speed_squared;
    let allowed = interp(maximum(speed, 1.), &[80. / 3.6, 120. / 3.6], &[4.5, 3.])?;
    let absolute_lo = (-allowed + 9.81 * roll).max(-0.2 * speed_squared);
    let absolute_hi = (allowed + 9.81 * roll).min(0.2 * speed_squared);
    if absolute_lo > absolute_hi {
        return Err(Error::Contract("incompatible absolute curvature bounds"));
    }

    let prior_command = previous_command * speed_squared;
    let jerk = 0.05;
    let jerk_lo = prior_command - jerk;
    let jerk_hi = prior_command + jerk;
    let lower = absolute_lo.max(jerk_lo);
    let upper = absolute_hi.min(jerk_hi);
    if lower > upper {
        // An independently changing roll/speed envelope can exclude even the
        // closest jerk-limited command. Preserve the physical bounds.
        return Ok((
            prior_command.clamp(absolute_lo, absolute_hi) / speed_squared,
            true,
        ));
    }

    let requested = model_accel + preferred;
    let mut applied = requested.clamp(lower, upper);
    if withdraw {
        // Do not add any new correction during withdrawal, even when the
        // independently limited model uses part of this tick's jerk budget.
        let monotone_lo = lower.max(model_accel + previous.min(0.));
        let monotone_hi = upper.min(model_accel + previous.max(0.));
        if monotone_lo <= monotone_hi {
            applied = requested.clamp(monotone_lo, monotone_hi);
        }
    }
    let absolute_limited = requested.clamp(jerk_lo, jerk_hi) < absolute_lo
        || requested.clamp(jerk_lo, jerk_hi) > absolute_hi;
    let desired = if applied == model_accel {
        model
    } else {
        applied / speed_squared
    };
    Ok((desired, absolute_limited))
}

#[cfg(test)]
mod steering_tests {
    use super::Inputs;

    #[test]
    fn steering_bridges_normal_gaps_and_waits_for_recovery_after_release() {
        let mut always = super::AlwaysLateral::default();
        let mut steering = super::Steering::default();
        let mut input = Inputs::default();
        input.car.driving_gear = true;
        let mut cycle = |age, checks| {
            input.model_age = age;
            input.model_checks = checks;
            let allowed = always.update(&input, true);
            steering.update(&input, allowed)
        };
        assert!(cycle(0., true));
        for gap in [0.05, 0.15, 0.379, 1., 4.] {
            assert!(cycle(gap, false));
        }
        assert!(!cycle(4.01, false));
        assert!((0..99).all(|_| !cycle(0.05, true)));
        assert!(cycle(0.05, true));
    }

    #[test]
    fn steering_without_cruise_ends_with_the_model_and_returns_with_a_steady_one() {
        use super::AlwaysLateral;

        let mut always = AlwaysLateral::default();
        let mut input = Inputs::default();
        input.car.driving_gear = true;
        // `cycles` with this age of the last modelV2: steering in every, in no one?
        let mut run = |cycles: u32, age: f64, checks: bool| {
            (input.model_age, input.model_checks) = (age, checks);
            let on = (0..cycles).filter(|_| always.update(&input, true)).count();
            (on as u32 == cycles, on == 0)
        };
        let (steers, off) = ((true, false), (false, true));
        // Not a sound model yet: that is for the start-up gate to say.
        assert_eq!(run(300, 0., false), steers);
        assert_eq!(run(300, 0., true), steers);
        // Pauses are bridged as ever, also a long one, while the driver is called.
        assert_eq!(run(1, 0.6, false), steers);
        assert_eq!(run(1, 4., false), steers);
        assert_eq!(run(50, 4.01, false), off);
        // A few frames do not bring it back.
        assert_eq!(run(99, 0.05, true), off);
        assert_eq!(run(1, 0.6, false), off);
        assert_eq!(run(99, 0.05, true), off);
        assert_eq!(run(100, 0.05, true), steers);
        // As before: only where asked, and in a driving gear.
        input.model_age = 0.;
        assert!(!always.update(&input, false));
        input.car.driving_gear = false;
        assert!(!always.update(&input, true));
    }

    #[test]
    fn steering_is_carried_over_a_pause_of_the_model_but_never_begins_in_one() {
        use super::Steering;

        let sound = Inputs {
            model_checks: true,
            ..Inputs::default()
        };
        let silent = Inputs::default();
        let mut steering = Steering::default();
        assert!(!steering.update(&silent, true));
        // On from the first cycle with a sound model, and kept from there.
        assert!(steering.update(&sound, true));
        assert!((0..400).all(|_| steering.update(&silent, true)));
        // A stop, P, a pause of the driver's or the switch: from then on it is a start again.
        assert!(!steering.update(&silent, false));
        assert!((0..400).all(|_| !steering.update(&silent, true)));
        assert!(steering.update(&sound, true));
        let mut unsound = sound;
        unsound.model.desired_curvature = f64::NAN;
        assert!(steering.update(&unsound, true));
        assert!(!steering.update(&unsound, false));
        assert!(!steering.update(&unsound, true));
    }
}

#[cfg(test)]
mod centering_limits_tests {
    use super::{apply_centering, CenteringRequest};

    #[test]
    fn activation_preserves_always_lateral_and_long_override() {
        let mut input = super::Inputs::default();
        assert_eq!(
            super::activation(&input, false, true, true),
            (false, true, false)
        );
        input.vehicle_fault = true;
        assert_eq!(
            super::activation(&input, false, true, true),
            (false, false, false)
        );
        input.vehicle_fault = false;
        input.selfdrive.enabled = true;
        input.override_long = true;
        assert_eq!(
            super::activation(&input, false, false, true),
            (true, false, false)
        );
    }

    const SPEED: f64 = 20.;
    const S: f64 = SPEED * SPEED;

    fn request() -> CenteringRequest {
        CenteringRequest {
            speed: SPEED,
            roll: 0.,
            model: -1.5 / S,
            measured: -1.5 / S,
            previous_command: -1.5 / S,
            previous_correction: 0.,
            raw: 0.,
            strength: 1.4,
            limits: (f64::NEG_INFINITY, f64::INFINITY),
            straight_boost: 0.,
            anchor: false,
            urgent: false,
        }
    }

    // Fixed-speed reproductions of the cap drop, shadow crossover and
    // single-line handoff. In each case the old command must ramp down.
    #[test]
    fn straight_soft_handoff_limits_the_total_even_without_path_excess() {
        use super::{CenteringHistory, PathTargetInput};
        use crate::centering::{Block, Centering};
        for sign in [-1., 1.] {
            for (base, total, anchor) in [
                (0.027, 0.027, false),
                (0.01918, 0.01916, false),
                (0., 0.02759, true),
            ] {
                let mut c = Centering::default();
                c.block = Block::Std as u32;
                c.curvature_limits = (f64::NEG_INFINITY, f64::INFINITY);
                if anchor {
                    c.block |= Block::Anchor as u32;
                    c.anchor_side = -sign as i8;
                    c.curvature_limits = if sign < 0. {
                        (0., f64::INFINITY)
                    } else {
                        (f64::NEG_INFINITY, 0.)
                    };
                }
                let mut history = CenteringHistory {
                    base: sign * base / S,
                    correction: sign * base / S,
                    residual: sign * (total - base) / S,
                    ordinary_previous: None,
                    shift: 0.,
                };
                let mut previous = sign * total / S;
                for _ in 0..4 {
                    let (cmd, _) = history
                        .select_path_target(
                            &c,
                            PathTargetInput {
                                model: 0.,
                                previous,
                                measured: 0.,
                                speed: SPEED,
                                roll: 0.,
                                raw: 0.,
                                strength: 1.,
                                laneless: true,
                            },
                        )
                        .unwrap();
                    assert_eq!(history.shift, 0.);
                    assert!((0. ..=previous.abs() + 1e-12).contains(&(cmd * sign)));
                    assert!(
                        (cmd - previous).abs() * S <= 0.010001,
                        "base {base}, total {total}, anchor {anchor}"
                    );
                    previous = cmd;
                }
                assert!(previous.abs() < 1e-12);
            }
        }
    }

    #[test]
    fn bsd_or_parallel_lead_withdraws_point_32_in_seven_ticks() {
        for side in [-1., 1.] {
            let model = 1.5 * side / S;
            let mut previous_accel = 0.32 * side;
            let mut previous_command = model + previous_accel / S;
            let (mut velocity, mut displacement) = (0., 0.);
            for tick in 1..=7 {
                let (command, limited) = apply_centering(CenteringRequest {
                    model,
                    previous_command,
                    previous_correction: previous_accel / S,
                    raw: 0.5 * side / S,
                    limits: if side < 0. {
                        (0., f64::INFINITY)
                    } else {
                        (f64::NEG_INFINITY, 0.)
                    },
                    ..request()
                })
                .unwrap();
                let accel = (command - model) * S;
                assert!(!limited);
                assert!((command - previous_command).abs() * S <= 0.05 + 1e-12);
                assert!(accel * side >= 0. && accel.abs() < previous_accel.abs());
                assert!((accel.abs() - (0.32_f64 - tick as f64 * 0.05).max(0.)).abs() < 1e-12);
                displacement += velocity * 0.01 + accel * 0.00005;
                velocity += accel * 0.01;
                previous_accel = accel;
                previous_command = command;
            }
            assert!(displacement.abs() <= 0.00044);
        }
    }

    #[test]
    fn mode_and_driver_handoffs_respect_jerk_and_never_create_correction() {
        for (strength, raw, urgent) in [(0., 0., false), (1.4, 0., false), (2., 0.5 / S, true)] {
            let mut last = -0.22;
            let model = request().model;
            for _ in 0..23 {
                let (command, _) = apply_centering(CenteringRequest {
                    previous_command: model + last / S,
                    previous_correction: last / S,
                    strength,
                    raw,
                    urgent,
                    ..request()
                })
                .unwrap();
                let next = (command - model) * S;
                assert!(next >= last - 1e-12 && next <= 0.);
                assert!(next - last <= 0.05 + 1e-12);
                last = next;
            }
            assert_eq!(last, 0.);
        }
    }

    /// On a straight the cap opens only toward the held offset, at most 4×,
    /// and every tick stays inside the 0.05 m/s² jerk interval.
    #[test]
    fn a_held_offset_opens_the_straight_cap_only_toward_the_centre() {
        let straight = |raw: f64, boost: f64| {
            let mut previous = 0.;
            for _ in 0..400 {
                let (actual, _) = apply_centering(CenteringRequest {
                    model: 0.,
                    measured: 0.,
                    previous_command: previous / S,
                    previous_correction: previous / S,
                    raw: raw / S,
                    straight_boost: boost,
                    anchor: false,
                    ..request()
                })
                .unwrap();
                let next = actual * S;
                assert!((next - previous).abs() <= 0.05 + 1e-12);
                previous = next;
            }
            previous
        };
        assert!((straight(-0.15, 0.) + 0.012).abs() < 1e-9);
        assert!((straight(-0.15, -1.) + 0.048).abs() < 1e-9);
        assert!((straight(-0.15, -0.5) + 0.030).abs() < 1e-9);
        // Opposite signs, or a boost past ±1, open nothing more.
        assert!((straight(-0.15, 1.) + 0.012).abs() < 1e-9);
        assert!((straight(0.15, -1.) - 0.012).abs() < 1e-9);
        assert!((straight(-0.15, -3.) + 0.048).abs() < 1e-9);
        // A small request is never raised.
        assert!((straight(-0.02, -1.) + 0.02).abs() < 1e-9);
    }

    #[test]
    fn changing_corner_cap_takes_the_smoothed_target_inside_the_jerk_interval() {
        let mut previous = -0.50;
        let model = -1.9 / S;
        let raw = -0.47 / S;
        for _ in 0..8 {
            let (actual, _) = apply_centering(CenteringRequest {
                model,
                previous_command: model + previous / S,
                previous_correction: previous / S,
                raw,
                ..request()
            })
            .unwrap();
            let next = (actual - model) * S;
            assert!(next >= previous - 1e-12 && next <= -0.47 + 1e-12);
            assert!(next - previous < 0.026);
            previous = next;
        }
    }

    #[test]
    fn invalid_curvature_history_recovers_from_measurement_under_the_rate_limit() {
        let actual = 0.005;
        for previous in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let seed = super::curvature_seed(previous, actual, false);
            assert_eq!(seed, actual);
            let request = super::smooth(0.02, seed, 0.1);
            let (next, limited) = super::drive::clip_curvature(20., seed, request, 0.).unwrap();
            assert!(!limited);
            assert!(next > actual && next < request);
            assert_eq!(super::curvature_seed(next, actual, false), next);
            assert_eq!(super::curvature_seed(next, actual, true), actual);
        }
    }

    #[test]
    fn a_cached_signal_and_its_request_expire_together() {
        let mut input = super::Inputs::default();
        input.selfdrive.current = true;
        input.car.can_valid = true;
        input.model_checks = true;
        input.model.lane_change = true;
        input.model.lane_left = true;
        let off = (false, false, "");
        let left = (true, false, "");
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.car.driving_gear = true;
        assert_eq!(super::lane_signals(&input, true, false), left);
        input.model.lane_right = true;
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.model.lane_left = false;
        input.model.assistant_route = "ordinary".into();
        let ordinary = (false, true, "");
        assert_eq!(super::lane_signals(&input, true, false), ordinary);
        input.model.assistant_route = "native".into();
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.model.assistant_id = "request".into();
        let right = (false, true, "request");
        assert_eq!(super::lane_signals(&input, true, false), right);
        assert_eq!(super::lane_signals(&input, false, false), off);
        assert_eq!(super::lane_signals(&input, true, true), off);
        input.model_checks = false;
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.model_checks = true;
        input.car.can_timeout = true;
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.car.can_timeout = false;
        assert_eq!(super::lane_signals(&input, true, false), right);
        input.vehicle_fault = true;
        assert_eq!(super::lane_signals(&input, true, false), off);
        input.vehicle_fault = false;
        input.model.desired_curvature = f64::NAN;
        assert_eq!(super::lane_signals(&input, true, false), off);
    }

    #[test]
    fn laneless_smooth_constant_is_005s() {
        assert!((super::LANELESS_SMOOTH_S - 0.05).abs() < 1e-12);
        // One step from 0 to 0.01 with τ=0.05s at dt=0.01s moves faster than τ=0.10s.
        let s005 = super::smooth(0.01, 0., super::LANELESS_SMOOTH_S);
        let s010 = super::smooth(0.01, 0., 0.10);
        assert!(s005 > s010, "s005={s005} should exceed s010={s010}");
    }
}

#[cfg(test)]
mod startup_geometry_tests {
    use super::{geometry_ratio, Inputs, VehicleModel};
    use openpilot_control_policy::{
        lateral_readiness::{Gate, Service, Services},
        vehicle::Physical,
    };

    fn model() -> VehicleModel {
        VehicleModel::new(Physical {
            mass: 1500.,
            inertia: 2500.,
            wheelbase: 3.,
            center_front: 1.2,
            rear_ratio: 0.,
            stiffness_front: 80000.,
            stiffness_rear: 90000.,
            steer_ratio: 15.,
        })
    }

    fn ready_input() -> Inputs {
        let mut input = Inputs::default();
        let ready = Service {
            seen: true,
            checks: true,
            valid: true,
            alive: true,
        };
        input.startup.services = Services {
            boundary: ready,
            model: ready,
            live: ready,
            pose: ready,
            selfdrive: ready,
            events: ready,
        };
        input.startup.pose = [true; 3];
        input.car.can_valid = true;
        input.live.valid = true;
        input.live.sensor_valid = true;
        input.live.posenet_valid = true;
        input.live.ratio = 16.;
        input.live.stiffness = 0.8;
        input.center_to_front_ratio = 0.45;
        input
    }

    fn snapshot(vm: &VehicleModel) -> [f64; 4] {
        [
            vm.physical.center_front,
            vm.c_front,
            vm.c_rear,
            vm.curvature(0.1, 20., 0.).unwrap(),
        ]
    }

    #[test]
    fn unusable_live_parameters_keep_previous_geometry_and_nominal_curvature() {
        for (checks, valid, sensor) in [
            (false, true, true),
            (true, false, true),
            (true, true, false),
        ] {
            let mut input = ready_input();
            input.startup.services.live.checks = checks;
            input.live.valid = valid;
            input.live.sensor_valid = sensor;
            let mut vm = model();
            for previous in [0., 0.48] {
                vm.update_geometry(previous);
                let before = snapshot(&vm);
                let ready = Gate::default().update(input.startup_inputs());
                assert!(!ready);
                let live = input
                    .live
                    .for_inactive(input.startup.services.live, vm.physical.steer_ratio);
                vm.update_geometry(geometry_ratio(&input, ready));
                vm.update(live.stiffness, live.ratio);
                assert_eq!(snapshot(&vm), before);
            }
        }
    }

    #[test]
    fn usable_live_geometry_does_not_wait_for_other_services_or_rearm() {
        let mut input = ready_input();
        let mut gate = Gate::default();
        let mut vm = model();
        input.startup.services.model.checks = false;
        assert!(!gate.update(input.startup_inputs()));
        vm.update_geometry(geometry_ratio(&input, gate.ready));
        assert_eq!(vm.physical.center_front, 3. * 0.45);
        input.startup.services.model.checks = true;
        assert!(gate.update(input.startup_inputs()));
        input.live.valid = false;
        input.center_to_front_ratio = 0.5;
        assert!(gate.update(input.startup_inputs()));
        vm.update_geometry(geometry_ratio(&input, gate.ready));
        assert_eq!(vm.physical.center_front, 1.5);
    }

    #[test]
    fn invalid_ratios_never_replace_a_previous_geometry() {
        let mut input = ready_input();
        let mut vm = model();
        vm.update_geometry(0.48);
        let before = snapshot(&vm);
        for ready in [false, true] {
            for valid in [false, true] {
                input.live.valid = valid;
                for ratio in [0., f64::NAN, -1., 0.3, 0.7, 1.] {
                    input.center_to_front_ratio = ratio;
                    vm.update_geometry(geometry_ratio(&input, ready));
                    assert_eq!(snapshot(&vm), before);
                }
            }
        }
    }
}
