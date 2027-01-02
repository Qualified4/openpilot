//! Shared acados solver for Autospeed obstacle tracking and the temporary legacy blend.
use crate::{
    lead::Lead,
    radar::Radar,
    solver::{Acados, Field, Kind, Statistic},
    types::{MpcSource, Personality},
    Error,
};
use openpilot_control_policy::math::{clip, interp};
use std::path::Path;

const fn times() -> [f64; 13] {
    let mut values = [0.; 13];
    let mut index = 0;
    while index <= 12 {
        let ratio = index as f64 / 12.;
        values[index] = 10. * (ratio * ratio);
        index += 1;
    }
    values
}
pub const TIMES: [f64; 13] = times();

/// Position, speed, acceleration, change of acceleration and jerk.
const COSTS: [f64; 6] = [0., 0.1, 0.2, 5., 40., 1.];

#[derive(Clone, Debug, serde::Deserialize)]
pub struct Reference {
    pub x: [f64; 13],
    pub speed: [f64; 13],
    pub acceleration: [f64; 13],
    pub jerk: [f64; 13],
}

pub struct Input<'a> {
    pub radar: &'a Radar,
    pub reset: bool,
    pub cruise: f64,
    pub reference: Reference,
    pub personality: Personality,
    pub previous_accel_constraint: bool,
    pub stop_distance: f64,
    pub comfort_brake: f64,
}

pub struct LongitudinalMpc {
    solver: Acados,
    dt: f64,
    /// All six weights distinguish legacy and Autospeed, even at zero change cost.
    written: Option<[f64; 6]>,
    following: Following,
    initial: [f64; 3],
    previous_acceleration: [f64; 13],
    pub source: MpcSource,
    /// The last plan, by ACC or by this solver: position, speed and acceleration.
    pub x: [[f64; 3]; 13],
    pub jerk: [f64; 12],
    pub following_time: f64,
    pub desired_distance: f64,
    pub change_cost: f64,
    crash_count: u64,
    pub solution_status: i32,
    solve_failed: bool,
    pub times: [f64; 4],
    last_warning: f64,
    maximum_accel: f64,
}

/// The following time of this mode. A wider setting comes in slowly, a narrower one waits for the
/// brake to be released.
#[derive(Debug)]
struct Following {
    value: f64,
    base: Option<f64>,
}

impl Following {
    const GAPS: [f64; 4] = [1.1, 1.3, 1.45, 1.6];

    fn update(&mut self, personality: Personality, acceleration: f64) -> f64 {
        let gap = Self::GAPS[personality.index()];
        let target = if acceleration <= -0.2 {
            gap.max(self.base.unwrap_or(gap))
        } else {
            gap
        };
        self.base = Some(target);
        self.value = target.min(self.value + 0.30 * 0.05);
        self.value
    }
}

impl Default for Following {
    fn default() -> Self {
        Self {
            value: 1.5,
            base: None,
        }
    }
}

fn safe_distance(speed: f64, follow: f64, input: &Input<'_>) -> f64 {
    speed.powi(2) / (2. * input.comfort_brake) + follow * speed + input.stop_distance
}

fn stopped_equivalence(speed: f64) -> f64 {
    speed.powi(2) / (2. * 2.5)
}

/// Positions and speeds of a lead at the nodes.
fn lead_path(lead: &Lead, ego_speed: f64) -> [[f64; 2]; 13] {
    let (distance, speed, acceleration, tau) = if lead.status {
        (lead.d_rel, lead.v_lead, lead.a_lead_k, lead.a_lead_tau)
    } else {
        (50., ego_speed + 10., 0., 1.5)
    };
    let nearest = ((ego_speed + speed) / 2.) * (ego_speed - speed) / (4. * 2.);
    let distance = clip(distance, nearest, 1e8);
    let speed = clip(speed, 0., 1e8);
    let acceleration = clip(acceleration, -10., 5.);
    let (mut gained, mut driven, mut previous) = (0., 0., 0.);
    TIMES.map(|time| {
        let dt = time - previous;
        gained += dt * acceleration * (-tau * time.powi(2) / 2.).exp();
        let now = clip(speed + gained, 0., 1e8);
        driven += dt * now;
        previous = time;
        [distance + driven, now]
    })
}

impl LongitudinalMpc {
    #[cfg(test)]
    pub(crate) fn legacy_weights(&self) -> bool {
        self.written == Some(COSTS)
    }

    pub fn solve_failed(&self) -> bool {
        self.solve_failed
    }

    pub fn load(directory: &Path, dt: f64) -> Result<Self, Error> {
        let mut owner = Self {
            solver: Acados::load(directory, Kind::Longitudinal)?,
            dt,
            written: None,
            following: Following::default(),
            initial: [0.; 3],
            previous_acceleration: [0.; 13],
            source: MpcSource::Cruise,
            x: [[0.; 3]; 13],
            jerk: [0.; 12],
            following_time: 1.,
            desired_distance: 0.,
            change_cost: 0.,
            crash_count: 0,
            solution_status: 0,
            solve_failed: false,
            times: [0.; 4],
            last_warning: 0.,
            maximum_accel: 0.,
        };
        owner.reset()?;
        // Pre-warm the acados QP solver once at startup (before entering the live loop) so first-tick
        // JIT/page-fault initialization does not push tick 0 over the 50 ms real-time budget.
        for stage in 0..13 {
            owner.solver.set(
                stage,
                Field::Parameters,
                &[-4., 2., 100., 0., 1.45, 0.8, 2.4, 3.5],
            )?;
        }
        owner.solver.set(0, Field::LowerBound, &owner.initial)?;
        owner.solver.set(0, Field::UpperBound, &owner.initial)?;
        let _ = owner.solver.solve();
        owner.reset()?;
        Ok(owner)
    }

    fn reset(&mut self) -> Result<(), Error> {
        self.solver.reset()?;
        for stage in 0..13 {
            let width = if stage < 12 { 6 } else { 5 };
            self.solver
                .set(stage, Field::Reference, &[0.; 6][..width])?;
            self.solver.set(stage, Field::State, &[0.; 3])?;
        }
        self.x = [[0.; 3]; 13];
        self.jerk = [0.; 12];
        self.previous_acceleration = [0.; 13];
        self.initial = [0.; 3];
        self.crash_count = 0;
        self.last_warning = 0.;
        self.written = None;
        self.write_costs(COSTS[4])
    }

    fn write_costs(&mut self, change: f64) -> Result<(), Error> {
        let mut costs = COSTS;
        costs[4] = change;
        self.write_weights(costs)
    }

    fn write_weights(&mut self, costs: [f64; 6]) -> Result<(), Error> {
        let change = costs[4];
        self.change_cost = change;
        if self.written == Some(costs) {
            return Ok(());
        }
        self.written = None;
        let mut weights = [0.; 36];
        for (i, cost) in costs.into_iter().enumerate() {
            weights[i * 7] = cost;
        }
        for (stage, time) in TIMES[..12].iter().enumerate() {
            weights[28] = change * interp(*time, &[0., 1., 2.], &[1., 1., 0.])?;
            self.solver.set(stage, Field::Weights, &weights)?;
            self.solver
                .set(stage, Field::LowerSlack, &[1e6, 1e6, 1e6, 100.])?;
        }
        let terminal: [f64; 25] = std::array::from_fn(|i| weights[(i / 5) * 6 + i % 5]);
        self.solver.set(12, Field::Weights, &terminal)?;
        self.written = Some(costs);
        Ok(())
    }

    /// Where the next plan starts from.
    pub fn current_state(&mut self, speed: f64, acceleration: f64) -> Result<(), Error> {
        let previous = self.initial[1];
        self.initial = [0., speed, acceleration];
        if (previous - speed).abs() > 2. {
            for stage in 0..13 {
                self.solver.set(stage, Field::State, &self.initial)?;
            }
        }
        Ok(())
    }

    pub fn maximum_acceleration(&mut self, value: f64) {
        self.maximum_accel = value;
    }

    /// Forget the plan and hold this acceleration.
    pub fn hold(&mut self, acceleration: f64) {
        self.previous_acceleration.fill(acceleration);
    }

    /// Takes over a plan that ACC has made.
    pub(crate) fn adopt(&mut self, plan: &crate::idm::Plan, source: MpcSource) {
        for (row, time) in self.x.iter_mut().zip(TIMES) {
            let [speed, acceleration, _] = plan.at(time);
            *row = [0., speed, acceleration];
        }
        for i in 1..13 {
            self.x[i][0] = self.x[i - 1][0]
                + (self.x[i][1] + self.x[i - 1][1]) / 2. * (TIMES[i] - TIMES[i - 1]);
        }
        self.jerk = std::array::from_fn(|i| plan.at(TIMES[i])[2]);
        self.previous_acceleration = self.x.map(|row| row[2]);
        self.source = source;
        self.solve_failed = false;
        self.solution_status = 0;
        self.crash_count = 0;
        self.change_cost = 0.;
    }

    pub fn crashes(&self, threshold: u64) -> bool {
        self.crash_count > threshold
    }

    pub fn update(
        &mut self,
        input: &Input<'_>,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        let [_, speed, acceleration] = self.initial;
        let follow = self.following.update(input.personality, acceleration);
        self.following_time = follow;
        let leads = [&input.radar.lead_one, &input.radar.lead_two];
        let paths = leads.map(|lead| lead_path(lead, speed));
        self.desired_distance = if input.radar.has_lead() {
            let lead = usize::from(!leads[0].status);
            safe_distance(speed, follow, input) - stopped_equivalence(paths[lead][0][1])
        } else {
            0.
        };
        let origin = input.reference.x[0];
        let mut position = origin;
        let mut source = MpcSource::Cruise;
        let mut obstacles = [[0.; 2]; 13];
        self.write_costs(if input.previous_accel_constraint {
            COSTS[4]
        } else {
            0.
        })?;
        for i in 0..13 {
            obstacles[i] = paths.map(|path| path[i][0] + stopped_equivalence(path[i][1]));
            let set = TIMES[i] * clip(input.cruise, speed - 2., 1e3) + origin;
            if i > 0 {
                position += (input.reference.speed[i] + input.reference.speed[i - 1]) / 2.
                    * (TIMES[i] - TIMES[i - 1]);
            }
            if i == 1 && position < set {
                source = MpcSource::E2e;
            }
            let row = [
                0.,
                position.min(set),
                input.reference.speed[i],
                input.reference.acceleration[i],
                0.,
                input.reference.jerk[i],
            ];
            self.solver
                .set(i, Field::Reference, &row[..if i < 12 { 6 } else { 5 }])?;
            let (low, high) = if input.reset {
                (acceleration, acceleration)
            } else {
                (-4., self.maximum_accel)
            };
            self.solver.set(
                i,
                Field::Parameters,
                &[
                    low,
                    high.max(0.),
                    obstacles[i][0].min(obstacles[i][1]),
                    self.previous_acceleration[i],
                    follow,
                    1.,
                    input.comfort_brake,
                    input.stop_distance,
                ],
            )?;
        }
        let warning = self.run(clock)?;
        let close = |lead: usize| {
            (0..13).any(|i| {
                obstacles[i][lead] - safe_distance(self.x[i][1], follow, input) < self.x[i][0]
            })
        };
        if close(0) {
            source = MpcSource::Lead0;
        }
        if close(1) && obstacles[0][1] != obstacles[0][0] {
            source = MpcSource::Lead1;
        }
        self.source = source;
        let crashed = (0..13).any(|i| TIMES[i] < 5. && paths[0][i][0] - self.x[i][0] < 0.25);
        self.crash_count = if crashed && leads[0].model_prob > 0.9 {
            self.crash_count + 1
        } else {
            0
        };
        Ok(warning)
    }

    pub(crate) fn seed_autospeed(&mut self, speed: f64, acceleration: f64) -> Result<(), Error> {
        self.reset()?;
        self.initial = [0., speed, acceleration];
        self.hold(acceleration);
        for stage in 0..13 {
            self.solver.set(stage, Field::State, &self.initial)?;
        }
        Ok(())
    }

    // A non-finite warm start can contaminate the ARM QP workspace even
    // across a native reset. Reject the frame before calling solve().
    fn invalid_autospeed(&mut self, now: f64) -> Result<Option<i32>, Error> {
        let warn = now > self.last_warning + 5.;
        let last = self.last_warning;
        self.reset()?;
        self.last_warning = if warn { now } else { last };
        self.times = [0.; 4];
        self.solve_failed = true;
        self.solution_status = 1; // ACADOS_NAN_DETECTED
        Ok(warn.then_some(self.solution_status))
    }

    pub(crate) fn update_autospeed(
        &mut self,
        radar: &Radar,
        model: &crate::model::Model,
        state: &crate::autospeed::State,
        jerk: f64,
        constrained: bool,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        if !self.initial.iter().all(|x| x.is_finite())
            || !state.follow.is_finite()
            || !state.stop.is_finite()
            || !model.action.desired_acceleration.is_finite()
        {
            return self.invalid_autospeed(clock());
        }
        let speed = self.initial[1];
        self.write_weights([
            3.,
            0.,
            0.,
            0.,
            if constrained { 200. * jerk } else { 0. },
            5. * jerk,
        ])?;
        let paths = [
            process_lead_fused(model.leads_v3.first(), &radar.lead_one, speed)?,
            process_lead_fused(model.leads_v3.get(1), &radar.lead_two, speed)?,
        ];
        self.following_time = state.follow;
        for i in 0..13 {
            let obstacles = paths.each_ref().map(|path| obstacle(path[i]));
            let mut warm = [0.; 4];
            self.solver.get(i, Field::State, &mut warm[..3])?;
            if i < 12 {
                self.solver.get(i, Field::Control, &mut warm[3..])?;
            }
            if !warm.iter().chain(&obstacles).all(|x| x.is_finite())
                || !self.previous_acceleration[i].is_finite()
            {
                return self.invalid_autospeed(clock());
            }
            if i == 0 {
                let closest = usize::from(obstacles[1] < obstacles[0]);
                self.source = if closest == 0 {
                    MpcSource::Lead0
                } else {
                    MpcSource::Lead1
                };
                self.desired_distance = if radar.has_lead() {
                    state.stop
                        + speed * state.follow
                        + (speed.powi(2) - paths[closest][0][1].powi(2)) / 5.
                } else {
                    0.
                };
            }
            self.solver
                .set(i, Field::Reference, &[0.; 6][..if i < 12 { 6 } else { 5 }])?;
            self.solver.set(
                i,
                Field::Parameters,
                &[
                    -3.5,
                    2.,
                    obstacles[0].min(obstacles[1]),
                    self.previous_acceleration[i],
                    state.follow,
                    0.75,
                    2.5,
                    state.stop,
                ],
            )?;
        }
        let warning = self.run(clock)?;
        let crash = radar.lead_one.status
            && radar.lead_one.model_prob > 0.9
            && (0..13).any(|i| TIMES[i] < 5. && paths[0][i][0] - self.x[i][0] < 0.25);
        self.crash_count = if crash { self.crash_count + 1 } else { 0 };
        Ok(warning)
    }

    fn run(&mut self, clock: &mut impl FnMut() -> f64) -> Result<Option<i32>, Error> {
        self.solve_failed = false;
        self.solver.set(0, Field::LowerBound, &self.initial)?;
        self.solver.set(0, Field::UpperBound, &self.initial)?;
        self.solution_status = self.solver.solve();
        self.times = [
            Statistic::TotalTime,
            Statistic::QpTime,
            Statistic::LinearizationTime,
            Statistic::IntegratorTime,
        ]
        .map(|field| self.solver.statistic(field));
        for (stage, row) in self.x.iter_mut().enumerate() {
            self.solver.get(stage, Field::State, row)?;
        }
        for (stage, value) in self.jerk.iter_mut().enumerate() {
            self.solver
                .get(stage, Field::Control, std::slice::from_mut(value))?;
        }
        let accelerations = self.x.map(|row| row[2]);
        for (value, time) in self.previous_acceleration.iter_mut().zip(TIMES) {
            *value = interp(time + self.dt, &TIMES, &accelerations)?;
        }
        let now = clock();
        let mut warning = None;
        if self.solution_status != 0 {
            self.solve_failed = true;
            if now > self.last_warning + 5. {
                self.last_warning = now;
                warning = Some(self.solution_status);
            }
            self.reset()?;
        }
        Ok(warning)
    }
}

fn obstacle([x, v]: [f64; 2]) -> f64 {
    x + v * v / 5.
}

fn integrate(distance: f64, speed: f64, accel: [f64; 13]) -> [[f64; 2]; 13] {
    let (mut x, mut v, mut last) = (distance, speed, 0.);
    std::array::from_fn(|i| {
        let dt = TIMES[i] - last;
        last = TIMES[i];
        v += accel[i] * dt;
        let current = v.clamp(0., 1e8);
        x += current * dt;
        [x, current]
    })
}

fn process_lead_fused(
    model: Option<&crate::model::ModelLead>,
    lead: &Lead,
    ego: f64,
) -> Result<[[f64; 2]; 13], Error> {
    let (x, v, a, tau) = if lead.status {
        (
            lead.d_rel,
            lead.v_lead,
            lead.a_lead_k.clamp(-10., 5.),
            lead.a_lead_tau,
        )
    } else {
        (50., ego + 10., 0., 1.5)
    };
    let x = x.clamp(0.5 * (ego + v) * (ego - v) / 7., 1e8);
    let v = v.clamp(0., 1e8);
    let radar = TIMES.map(|t| a * (-tau * t * t / 2.).exp());
    let path = integrate(x, v, radar);
    let Some(model) = model.filter(|m| {
        lead.status && lead.model_prob > 0.5 && m.a.len() == 6 && m.a.iter().all(|a| a.is_finite())
    }) else {
        return Ok(path);
    };
    let samples: [f64; 6] = std::array::from_fn(|i| model.a[i].clamp(-10., 2.));
    let mut fused = [0.; 13];
    for (i, t) in TIMES.into_iter().enumerate() {
        let predicted = interp(t, &[0., 2., 4., 6., 8., 10.], &samples)?;
        fused[i] = (predicted + (a - samples[0]) * (-t / 2.).exp()).clamp(-10., radar[i].max(2.));
    }
    let mut prediction = integrate(x, v, fused);
    let near = 6. + ego * ego / 7.;
    let far = 6.5 + ego * ego / 5.;
    let w = ((far - (x + v * v / (2. * (-a).max(3.5)))) / (far - near)).clamp(0., 1.);
    for (row, r) in prediction.iter_mut().zip(path) {
        if obstacle(r) < obstacle(*row) {
            for j in 0..2 {
                row[j] += w * (r[j] - row[j]);
            }
        }
    }
    Ok(prediction)
}

#[test]
fn autospeed_fusion_matches_python() -> Result<(), Error> {
    let lead = Lead {
        status: true,
        d_rel: 24.,
        v_lead: 18.,
        a_lead_k: -1.,
        a_lead_tau: 1.5,
        model_prob: 0.9,
        ..Lead::default()
    };
    let model = crate::model::ModelLead {
        a: vec![0., 1., -1., 0., 3., 2.],
        ..Default::default()
    };
    let result = process_lead_fused(Some(&model), &lead, 20.)?;
    assert!((result[12][0] - 201.07640877686111).abs() < 1e-9);
    assert!((result[12][1] - 19.16790215189331).abs() < 1e-9);
    let invalid = crate::model::ModelLead::default();
    assert_eq!(
        process_lead_fused(Some(&invalid), &lead, 20.)?,
        process_lead_fused(None, &lead, 20.)?
    );
    Ok(())
}

#[test]
#[ignore = "requires pinned acados shared libraries"]
fn autospeed_invalid_warm_start_rejects_plan_and_recovers() -> Result<(), Error> {
    let directory = std::env::var_os("PLANNER_ACADOS").expect("set PLANNER_ACADOS");
    let mut mpc = LongitudinalMpc::load(Path::new(&directory), 0.05)?;
    let radar = Radar::default();
    let model = crate::model::Model::default();
    let mut state = crate::autospeed::State::default();
    state.start(0., 15., &radar, Personality::Standard.into(), false);
    mpc.seed_autospeed(15., 0.)?;
    // Inject a broken warm start directly into the solver, not a vehicle input.
    mpc.solver.set(1, Field::State, &[0., f64::NAN, 0.])?;
    mpc.update_autospeed(&radar, &model, &state, 1., true, &mut || 10.)?;
    assert!(mpc.solve_failed());
    mpc.current_state(15., 0.)?;
    mpc.update_autospeed(&radar, &model, &state, 1., true, &mut || 11.)?;
    assert!(!mpc.solve_failed());
    Ok(())
}
