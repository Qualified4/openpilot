use crate::{
    car_state::CarState,
    lane_model_speed::LaneModelSpeedGuard,
    lane_planner::{LanePathInput, LanePlanner},
    lateral_mpc::{LateralInput, LateralMpc},
    model::{Model, Trajectory},
    parameters::Parameters,
    Error,
};
use openpilot_cereal::log_capnp::Desire;
use openpilot_control_policy::math::{clip, divide, interp, maximum};
use std::path::Path;

mod output;
pub use output::Output;

#[derive(Clone, Copy, Debug, serde::Deserialize)]
pub struct Vehicle {
    pub wheelbase: f64,
    pub center_to_front: f64,
    pub mass: f64,
    pub tire_stiffness_front: f64,
    pub tire_stiffness_rear: f64,
}

pub struct Input<'a> {
    pub car: &'a CarState,
    pub model: &'a Model,
    pub curvature: f64,
    pub curve_speed: f64,
    pub atc_active: bool,
    pub center_to_front_ratio: f64,
}

pub struct LateralPlanner {
    geometry: openpilot_control_policy::geometry::LateralGeometry,
    mass: f64,
    factor1: f64,
    factor2: f64,
    last_warning: f64,
    pub invalid_count: u64,
    pub path: [[f64; 3]; 33],
    pub planned_speed: [f64; 33],
    pub ego_speed: f64,
    pub lane: LanePlanner,
    params_countdown: i32,
    path_offset: f64,
    pub yaw: [f64; 33],
    pub yaw_rate: [f64; 33],
    pub times: Vec<f64>,
    pub y: [f64; 33],
    pub mpc: LateralMpc,
    pub(crate) mpc_ok: bool,
    pub initial: [f64; 4],
    pub curve_speed: f64,
    model_speed_guard: LaneModelSpeedGuard,
    laneless_only: bool,
    weights: [f64; 5],
}

fn array(values: &[f64]) -> Result<[f64; 33], Error> {
    values
        .try_into()
        .map_err(|_| Error::Contract("lateral model trajectory dimensions"))
}
fn columns(value: &Trajectory) -> Result<[[f64; 3]; 33], Error> {
    let x = array(&value.x)?;
    let y = array(&value.y)?;
    let z = array(&value.z)?;
    Ok(std::array::from_fn(|i| [x[i], y[i], z[i]]))
}

impl LateralPlanner {
    pub fn load(
        vehicle: Vehicle,
        directory: &Path,
        parameters: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let factor1 = vehicle.wheelbase - vehicle.center_to_front;
        let factor2 = divide(
            vehicle.center_to_front * vehicle.mass,
            vehicle.wheelbase * vehicle.tire_stiffness_rear,
        )?;
        let path_offset = f64::from(parameters.integer("PathOffset")?) * 0.01;
        let mut mpc = LateralMpc::load(directory)?;
        mpc.reset([0.; 4])?;
        Ok(Self {
            geometry: openpilot_control_policy::geometry::LateralGeometry::new(
                vehicle.wheelbase,
                vehicle.center_to_front,
                vehicle.tire_stiffness_front,
                vehicle.tire_stiffness_rear,
            ),
            mass: vehicle.mass,
            factor1,
            factor2,
            last_warning: 0.,
            invalid_count: 0,
            path: [[0.; 3]; 33],
            planned_speed: [0.; 33],
            ego_speed: 1.,
            lane: LanePlanner::default(),
            params_countdown: 0,
            path_offset,
            yaw: [0.; 33],
            yaw_rate: [0.; 33],
            times: (0..33).map(f64::from).collect(),
            y: [0.; 33],
            mpc,
            mpc_ok: false,
            initial: [0.; 4],
            curve_speed: 0.,
            model_speed_guard: LaneModelSpeedGuard::new(20),
            laneless_only: true,
            weights: [1., 0.11, 0., 0.04, 700.],
        })
    }

    pub fn update(
        &mut self,
        input: Input<'_>,
        parameters: &mut impl Parameters,
        clock: &mut impl FnMut() -> f64,
    ) -> Result<bool, Error> {
        if self.geometry.update(input.center_to_front_ratio) {
            self.factor1 = self.geometry.wheelbase - self.geometry.center_to_front;
            self.factor2 = divide(
                self.geometry.center_to_front * self.mass,
                self.geometry.wheelbase * self.geometry.stiffness_rear,
            )?;
        }
        self.params_countdown -= 1;
        if self.params_countdown <= 0 {
            self.params_countdown = 10;
            self.path_offset = f64::from(parameters.integer("PathOffset")?) * 0.01;
            self.weights = [
                parameters.float("LatMpcPathCost")? * 0.01,
                parameters.float("LatMpcMotionCost")? * 0.01,
                parameters.float("LatMpcAccelCost")? * 0.01,
                parameters.float("LatMpcJerkCost")? * 0.01,
                parameters.float("LatMpcSteeringRateCost")?,
            ];
        }
        let speed = maximum(input.car.v_ego, 1.);
        self.ego_speed = speed;
        self.curve_speed = input.curve_speed;
        let model = input.model;
        if model.position.x.len() == 33
            && model.orientation.x.len() == 33
            && model.velocity.x.len() == 33
        {
            self.path = columns(&model.position)?;
            self.times.clone_from(&model.position.t);
            self.yaw = array(&model.orientation.z)?;
            self.yaw_rate = array(&model.orientation_rate.z)?;
            self.planned_speed = columns(&model.velocity)?
                .map(|[x, y, z]| clip((x * x + y * y + z * z).sqrt(), 1., f64::INFINITY));
            self.ego_speed = self.planned_speed[0];
            self.laneless_only = !self.model_speed_guard.update(
                input.car.v_ego,
                model.velocity.x[0],
                model.velocity.x[32],
            );
        } else {
            self.model_speed_guard
                .update(input.car.v_ego, f64::NAN, f64::NAN);
            self.laneless_only = true;
        }
        self.lane.parse_model(model)?;
        self.lane.apply(
            LanePathInput {
                speed,
                times: &self.times,
                curve_speed: self.curve_speed,
                lane_mode: false,
                change_multiplier: if model.meta.desire != Desire::None || input.atc_active {
                    0.
                } else {
                    1.
                },
                side_widths: [model.meta.lane_width_left, model.meta.lane_width_right],
            },
            parameters,
            &mut self.path,
        )?;
        for point in &mut self.path {
            point[1] += self.path_offset;
        }
        self.mpc.set_weights(self.weights)?;
        self.y = self.path.map(|row| row[1]);
        let params = self.planned_speed.map(|speed| {
            [
                speed,
                clip(
                    self.factor1 - (self.factor2 * speed.powi(2)),
                    0.,
                    f64::INFINITY,
                ),
            ]
        });
        self.mpc.run(LateralInput {
            initial: self.initial,
            parameters: &params,
            y: &self.y,
            heading: &self.yaw,
            yaw_rate: &self.yaw_rate,
        })?;
        self.initial[3] = interp(
            0.05,
            self.times
                .get(..33)
                .ok_or(Error::Contract("short lateral time trajectory"))?,
            &self.mpc.x.map(|row| row[3]),
        )?;
        let nan = self.mpc.x.iter().any(|row| row[3].is_nan());
        let status = self.mpc.status;
        let cost = self.mpc.cost;
        finalize_lateral_solve(
            SolveState {
                initial: &mut self.initial,
                invalid_count: &mut self.invalid_count,
                mpc_ok: &mut self.mpc_ok,
                last_warning: &mut self.last_warning,
            },
            self.ego_speed,
            input.curvature,
            clock(),
            nan,
            status,
            cost,
            |initial| self.mpc.reset(initial),
        )
    }
}

struct SolveState<'a> {
    initial: &'a mut [f64; 4],
    invalid_count: &'a mut u64,
    mpc_ok: &'a mut bool,
    last_warning: &'a mut f64,
}

fn finalize_lateral_solve(
    state: SolveState<'_>,
    ego_speed: f64,
    curvature: f64,
    now: f64,
    nan: bool,
    status: i32,
    cost: f64,
    reset: impl FnOnce([f64; 4]) -> Result<(), Error>,
) -> Result<bool, Error> {
    let failed = nan || status != 0 || !cost.is_finite();
    *state.mpc_ok = !failed && cost <= 1e6;
    let mut warning = false;
    if nan || status != 0 {
        *state.initial = [0.; 4];
        reset(*state.initial)?;
        state.initial[3] = curvature * ego_speed;
        if now > *state.last_warning + 5. {
            *state.last_warning = now;
            warning = true;
        }
    }
    *state.invalid_count = record_invalid_count(*state.invalid_count, failed, cost);
    Ok(warning)
}

/// A plan that has only cost too much is still used once.
pub(super) const MAX_INVALID: u64 = 2;

fn record_invalid_count(invalid_count: u64, failed: bool, cost: f64) -> u64 {
    if failed {
        // What reset() leaves is zeros, a straight road: never valid, not even once.
        invalid_count.saturating_add(MAX_INVALID)
    } else if cost > 1e6 {
        invalid_count.saturating_add(1)
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::{finalize_lateral_solve, record_invalid_count, SolveState, MAX_INVALID};
    use capnp::{message::Builder, serialize};
    use openpilot_cereal::log_capnp::event;

    #[test]
    fn a_failed_solve_is_invalid_at_once_and_a_costly_one_on_the_second() {
        let mut count = 0;
        let costly: f64 = 1e6 + 1.;
        for (status, cost, failed, valid) in [
            (4, 0., true, false),
            (0, 1e6, false, true),
            (0, costly, false, true),
            (0, costly, false, false),
            (0, 0., false, true),
            (3, 0., true, false),
            (3, 0., true, false),
            (0, costly, false, false),
            (0, 0., false, true),
        ] {
            let is_failed = status != 0 || !cost.is_finite();
            count = record_invalid_count(count, is_failed, cost);
            assert_eq!((is_failed, count < MAX_INVALID), (failed, valid));
        }
    }

    #[test]
    fn non_finite_cost_or_state_invalidates_immediately() {
        let mut count = 0;
        count = record_invalid_count(count, true, 0.);
        assert_eq!(count, MAX_INVALID);
        count = record_invalid_count(count, !f64::NAN.is_finite(), f64::NAN);
        assert_eq!(count, 2 * MAX_INVALID);
    }

    #[test]
    fn finite_status_4_after_reset_publishes_invalid_first_frame_and_preserves_cost_threshold() {
        let mut initial = [1.0, 2.0, 0.3, 0.4];
        let mut invalid_count = 0;
        let mut mpc_ok = true;
        let mut last_warning = 0.0;
        let mut x: [[f64; 4]; 33] = [[0.25; 4]; 33];
        let mut u: [[f64; 1]; 32] = [[0.1; 1]; 32];
        let mut status = 4;
        let mut cost = 0.0;
        let mut reset_called = false;

        let nan = x.iter().any(|row| row[3].is_nan());
        assert!(!nan);
        let warning = finalize_lateral_solve(
            SolveState {
                initial: &mut initial,
                invalid_count: &mut invalid_count,
                mpc_ok: &mut mpc_ok,
                last_warning: &mut last_warning,
            },
            15.0,
            0.01,
            10.0,
            nan,
            status,
            cost,
            |_| {
                // Mirror LateralMpc::reset clearing x/u/status/cost to zero.
                reset_called = true;
                x = [[0.; 4]; 33];
                u = [[0.; 1]; 32];
                status = 0;
                cost = 0.;
                Ok(())
            },
        )
        .unwrap();

        assert!(warning);
        assert!(reset_called);
        assert_eq!(status, 0);
        assert_eq!(cost, 0.0);
        assert_eq!(x, [[0.; 4]; 33]);
        assert_eq!(u, [[0.; 1]; 32]);
        assert!(!mpc_ok);
        assert_eq!(invalid_count, MAX_INVALID);

        // Verify the published lateralPlan.mpcSolutionValid matches invalid_count < MAX_INVALID.
        let solution_valid = invalid_count < MAX_INVALID;
        assert!(!solution_valid);
        let mut message = Builder::new_default();
        let mut ev = message.init_root::<event::Builder<'_>>();
        ev.reborrow().init_lateral_plan().set_mpc_solution_valid(solution_valid);
        let words = serialize::write_message_to_words(&message);
        let reader = serialize::read_message_from_flat_slice(
            &mut &words[..],
            capnp::message::ReaderOptions::default(),
        )
        .unwrap();
        let event::LateralPlan(plan) = reader
            .get_root::<event::Reader<'_>>()
            .unwrap()
            .which()
            .unwrap()
        else {
            panic!("expected lateralPlan");
        };
        assert!(!plan.unwrap().get_mpc_solution_valid());

        // Recover with a healthy solve, then verify finite high cost still allows 1 frame and invalidates on the 2nd.
        finalize_lateral_solve(
            SolveState {
                initial: &mut initial,
                invalid_count: &mut invalid_count,
                mpc_ok: &mut mpc_ok,
                last_warning: &mut last_warning,
            },
            15.0,
            0.0,
            20.0,
            false,
            0,
            100.0,
            |_| panic!("healthy solve must not reset"),
        )
        .unwrap();
        assert_eq!(invalid_count, 0);
        assert!(invalid_count < MAX_INVALID);

        for (step, expect_valid) in [(1, true), (2, false)] {
            finalize_lateral_solve(
                SolveState {
                    initial: &mut initial,
                    invalid_count: &mut invalid_count,
                    mpc_ok: &mut mpc_ok,
                    last_warning: &mut last_warning,
                },
                15.0,
                0.0,
                20.0 + f64::from(step),
                false,
                0,
                1e6 + 1.0,
                |_| panic!("finite high-cost solve must not reset"),
            )
            .unwrap();
            assert_eq!(invalid_count < MAX_INVALID, expect_valid);
        }
    }
}
