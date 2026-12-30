use crate::{
    carrot::CarrotPlanner,
    gap_recovery::LeadGapState,
    lead_response::LeadResponseState,
    radar::Radar,
    solver::{Acados, Field, Kind},
    types::{MpcSource, Personality, PlannerMode},
    Error,
};
use std::path::Path;

mod clearance;
mod cost;
mod elastic_gap;
mod far_cutout;
mod gaps;
mod lead_jerk;
mod obstacles;
mod reference;
mod safety_gap;
mod stop_gap;
mod trajectory;
mod update;
pub use clearance::{Clearance, Frame};
pub use cost::Weights;
pub use reference::Diagnostics;
pub use trajectory::{desired_distance, safe_distance, stopped_equivalence, TIMES};

#[derive(Clone, Debug, serde::Deserialize)]
pub struct Reference {
    pub x: [f64; 13],
    pub speed: [f64; 13],
    pub acceleration: [f64; 13],
    pub jerk: [f64; 13],
}

pub struct Input<'a> {
    pub carrot: &'a mut CarrotPlanner,
    pub radar: &'a Radar,
    pub reset: bool,
    pub cruise: f64,
    pub reference: Reference,
    pub personality: Personality,
    pub previous_accel_constraint: bool,
    pub change_cost_starting: f64,
    pub response_enabled: bool,
    pub lead_tuning_enabled: bool,
    pub safety_distance: bool,
    pub elastic_ready: bool,
    pub sample_ns: u64,
    pub predecel: bool,
    pub gap_enabled: bool,
    pub track_frames: [u64; 2],
    pub measured_acceleration: f64,
    pub pitch_rad: f64,
    pub cutout_enabled: bool,
    /// carrot's Tesla stop-line endpoint (already less STOP_BUFFER).
    pub tesla_stop_distance: Option<f64>,
}

pub struct LongitudinalMpc {
    solver: Acados,
    weight_cache: cost::WeightCache,
    comfort_states: [crate::braking_gap::LeadComfortState; 2],
    pub mode: PlannerMode,
    /// Separate the reference path from the tracking MPC. Off in the product.
    pub two_layer: bool,
    /// 0 to 1: a followed lead starts to brake hard. Zero without `two_layer`.
    pub(crate) urgent: f64,
    /// How fast the request may get harder, 0 for the usual rate. Zero without `two_layer`.
    pub(crate) jump: f64,
    pub diagnostics: Diagnostics,
    /// Lines for the log. The caller takes them after each update.
    pub notes: Vec<String>,
    accel_forecasts: [reference::AccelForecast; 2],
    far_cutout: far_cutout::FarCutout,
    dt: f64,
    pub source: MpcSource,
    pub x: [[f64; 3]; 13],
    pub u: [[f64; 1]; 12],
    pub parameters: [[f64; 8]; 13],
    pub reference: [[f64; 6]; 13],
    pub initial: [f64; 3],
    pub speed: [f64; 13],
    pub acceleration: [f64; 13],
    pub jerk: [f64; 12],
    pub previous_acceleration: [f64; 13],
    pub following_time: f64,
    pub desired_distance: f64,
    pub base_desired_distances: [f64; 2],
    pub danger_factor: f64,
    pub predicted_danger_margin: f64,
    pub change_cost: f64,
    pub jerk_cost_factor: f64,
    pub response_active: bool,
    pub response_level: i32,
    response_state: LeadResponseState,
    stop_grace: stop_gap::StopGrace,
    highway_following: bool,
    stop_gap: stop_gap::StopGapWeight,
    pub hdp_active: bool,
    pub hdp_level: u8,
    elastic: elastic_gap::ElasticGap,
    elastic_room: Option<[f64; 13]>,
    safety_inverse_decel: Option<f64>,
    cutin_credit: safety_gap::CutinCredit,
    approach: safety_gap::Approach,
    lead_jerk: lead_jerk::LeadJerk,
    solve_failed: bool,
    gap_states: [LeadGapState; 2],
    gap_predicted_speed: [f64; 13],
    pub gap_margins: [[f64; 2]; 13],
    pub status: bool,
    pub crash_count: u64,
    pub solution_status: i32,
    pub times: [f64; 4],
    last_warning: f64,
    pub cruise_minimum_accel: f64,
    pub maximum_accel: f64,
}

impl LongitudinalMpc {
    pub fn gap_elastic(&self) -> f32 {
        if self.hdp_active && self.source != MpcSource::Lead1 && self.elastic.fraction.is_finite() {
            self.elastic.fraction.clamp(0., 1.)
        } else {
            0.
        }
    }

    pub fn solve_failed(&self) -> bool {
        self.solve_failed
    }

    pub fn load(directory: &Path, mode: PlannerMode, dt: f64) -> Result<Self, Error> {
        let mut owner = Self {
            solver: Acados::load(directory, Kind::Longitudinal)?,
            weight_cache: cost::WeightCache::default(),
            comfort_states: std::array::from_fn(|_| {
                crate::braking_gap::LeadComfortState::default()
            }),
            mode,
            two_layer: false,
            urgent: 0.,
            jump: 0.,
            diagnostics: Diagnostics::default(),
            notes: Vec::new(),
            accel_forecasts: Default::default(),
            far_cutout: Default::default(),
            dt,
            source: MpcSource::Cruise,
            x: [[0.; 3]; 13],
            u: [[0.; 1]; 12],
            parameters: [[0.; 8]; 13],
            reference: [[0.; 6]; 13],
            initial: [0.; 3],
            speed: [0.; 13],
            acceleration: [0.; 13],
            jerk: [0.; 12],
            previous_acceleration: [0.; 13],
            following_time: 1.,
            desired_distance: 0.,
            base_desired_distances: [0.; 2],
            danger_factor: 0.8,
            predicted_danger_margin: 1000.,
            change_cost: 200.,
            jerk_cost_factor: 1.,
            response_active: false,
            response_level: 0,
            response_state: LeadResponseState::default(),
            stop_grace: stop_gap::StopGrace::default(),
            highway_following: false,
            stop_gap: stop_gap::StopGapWeight::default(),
            hdp_active: false,
            hdp_level: 0,
            elastic: Default::default(),
            elastic_room: None,
            safety_inverse_decel: None,
            cutin_credit: safety_gap::CutinCredit::default(),
            approach: safety_gap::Approach::default(),
            lead_jerk: lead_jerk::LeadJerk::default(),
            solve_failed: false,
            gap_states: std::array::from_fn(|_| LeadGapState::default()),
            gap_predicted_speed: [0.; 13],
            gap_margins: [[0.; 2]; 13],
            status: false,
            crash_count: 0,
            solution_status: 0,
            times: [0.; 4],
            last_warning: 0.,
            cruise_minimum_accel: 0.,
            maximum_accel: 0.,
        };
        owner.reset()?;
        // Pre-warm the acados QP solver once at startup (before entering the live loop) so first-tick
        // JIT/page-fault initialization does not push tick 0 over the 50 ms real-time budget.
        owner.warmup()?;
        Ok(owner)
    }

    fn warmup(&mut self) -> Result<(), Error> {
        for stage in 0..13 {
            self.parameters[stage] = [-4., 2., 100., 0., 1.45, 0.8, 2.4, 3.5];
            self.solver
                .set(stage, Field::Parameters, &self.parameters[stage])?;
        }
        self.solver.set(0, Field::LowerBound, &self.initial)?;
        self.solver.set(0, Field::UpperBound, &self.initial)?;
        let _ = self.solver.solve();
        self.reset()?;
        self.solve_failed = false;
        self.solution_status = 0;
        self.times = [0.; 4];
        Ok(())
    }

    pub fn reset(&mut self) -> Result<(), Error> {
        self.weight_cache = cost::WeightCache::default();
        self.stop_grace.reset();
        self.accel_forecasts = Default::default();
        self.far_cutout = Default::default();
        self.highway_following = false;
        self.comfort_states =
            std::array::from_fn(|_| crate::braking_gap::LeadComfortState::default());
        self.solver.reset()?;
        self.speed = [0.; 13];
        self.acceleration = [0.; 13];
        self.previous_acceleration = [0.; 13];
        self.jerk = [0.; 12];
        self.reference = [[0.; 6]; 13];
        for stage in 0..12 {
            self.solver
                .set(stage, Field::Reference, &self.reference[stage])?;
        }
        self.solver
            .set(12, Field::Reference, &self.reference[12][..5])?;
        self.x = [[0.; 3]; 13];
        self.u = [[0.; 1]; 12];
        self.parameters = [[0.; 8]; 13];
        for stage in 0..13 {
            self.solver.set(stage, Field::State, &[0.; 3])?;
        }
        self.last_warning = 0.;
        self.status = false;
        self.crash_count = 0;
        self.predicted_danger_margin = 1000.;
        self.solution_status = 0;
        self.response_active = false;
        self.response_level = 0;
        self.response_state = LeadResponseState::default();
        self.stop_gap = stop_gap::StopGapWeight::default();
        self.hdp_active = false;
        self.elastic = Default::default();
        self.elastic_room = None;
        self.safety_inverse_decel = None;
        self.cutin_credit = safety_gap::CutinCredit::default();
        self.approach = safety_gap::Approach::default();
        self.lead_jerk.clear();
        self.gap_states = std::array::from_fn(|_| LeadGapState::default());
        self.gap_margins = [[0.; 2]; 13];
        self.times = [0.; 4];
        self.initial = [0.; 3];
        self.set_weights(Weights::default())
    }

    pub fn current_state(&mut self, speed: f64, acceleration: f64) -> Result<(), Error> {
        let previous = self.initial[1];
        self.initial[1] = speed;
        self.initial[2] = acceleration;
        if (previous - speed).abs() > 2. {
            for stage in 0..13 {
                self.solver.set(stage, Field::State, &self.initial)?;
            }
        }
        Ok(())
    }

    pub fn acceleration_limits(&mut self, minimum: f64, maximum: f64) {
        self.cruise_minimum_accel = minimum;
        self.maximum_accel = maximum;
    }
}
