use crate::{state::State, wire, Error};
use openpilot_cereal::{
    car_capnp::car_state,
    custom_capnp::carrot_man,
    log_capnp::{event, radar_state},
};
use openpilot_desire::{
    helper::DesireHelper,
    types::{Config, Indicator},
};
use openpilot_modeld::{
    action::{self, ActionInputs, PlanActionInput},
    calibration::AppliedCalibration,
    derived_wire::{self, PoseTiming},
    model_wire::{self, ModelFrame, ModelTiming},
    prediction::DrivingPrediction,
    publication::PublishState,
};

#[derive(Default)]
pub struct Publication {
    pub desire: DesireHelper,
    publish: PublishState,
}

impl Publication {
    pub fn new(desire: DesireHelper) -> Self {
        Self {
            desire,
            publish: PublishState::default(),
        }
    }
}

pub struct Sources<'a> {
    pub car: car_state::Reader<'a>,
    pub navigation: carrot_man::Reader<'a>,
    pub radar: radar_state::Reader<'a>,
    pub lateral_active: bool,
    pub seed_curvature: Option<f64>,
    pub live_lateral_delay: f64,
    pub yellow_solid: [bool; 2],
    /// Freshness-only observer inputs; `valid` is joined with modelV2 here.
    pub indicator: Indicator,
}

pub struct Output<'a> {
    pub prediction: &'a DrivingPrediction,
    pub timing: ModelTiming,
    pub simulation: bool,
    pub dropped: u32,
    pub raw_predictions: Option<&'a [u8]>,
    pub calibration: Option<AppliedCalibration>,
}

pub struct Messages {
    pub model: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub driving: capnp::message::Builder<capnp::message::HeapAllocator>,
    pub pose: capnp::message::Builder<capnp::message::HeapAllocator>,
}

impl Publication {
    pub fn build(
        &mut self,
        state: &mut State,
        output: Output<'_>,
        sources: Sources<'_>,
        config: impl FnMut() -> Config,
        command: impl FnMut(bool) -> Option<String>,
    ) -> Result<Messages, Error> {
        let (lat_action_t, long_action_t) = state.action_times();
        let velocity = f64::from(sources.car.get_v_ego());
        if !sources.lateral_active {
            if let Some(curvature) = sources.seed_curvature.filter(|value| value.is_finite()) {
                state.previous_action.desired_curvature = curvature;
            }
        }
        let action = action::from_plan(
            PlanActionInput {
                plan: &output.prediction.plan,
                direct_action: output.prediction.direct_action,
            },
            state.previous_action,
            ActionInputs {
                lat_action_t,
                long_action_t,
                v_ego: if velocity < 0.0 { 0.0 } else { velocity },
                lat_smooth_seconds: action::dynamic_lat_smooth_seconds(
                    state.settings.lateral_smooth,
                ),
                v_ego_stopping: state.settings.v_ego_stopping,
            },
        );
        state.complete_action(action, sources.live_lateral_delay);
        let mut model = model_wire::build(
            ModelFrame {
                prediction: output.prediction,
                timing: output.timing,
                action,
                raw_predictions: output.raw_predictions,
                calibration: output.calibration,
            },
            &mut self.publish,
        )?;
        let event = model.get_root_as_reader::<event::Reader>()?;
        let event::ModelV2(data) = event.which()? else {
            return Err(Error::Contract("model output event"));
        };
        let mut indicator = sources.indicator;
        let model_valid = event.get_valid();
        indicator.valid &= model_valid;
        indicator.assistant_valid &= model_valid;
        let input = wire::desire_input(
            sources.car,
            data?,
            sources.navigation,
            sources.radar,
            sources.lateral_active,
            indicator,
            if model_valid {
                sources.yellow_solid
            } else {
                [false; 2]
            },
        )?;
        self.desire.update(&input, config, command)?;
        let event::ModelV2(data) = model.get_root::<event::Builder>()?.which()? else {
            return Err(Error::Contract("model output event"));
        };
        wire::apply_desire(data?, &self.desire)?;
        let driving = derived_wire::driving(
            model.get_root_as_reader::<event::Reader>()?,
            output.timing.log_mono_time,
        )?;
        let pose = derived_wire::pose(
            output.prediction,
            PoseTiming {
                log_mono_time: output.timing.log_mono_time,
                frame_id: output.timing.frame_id,
                dropped_frames: output.dropped,
                timestamp_eof: if output.simulation {
                    crate::clock::timestamp()?
                } else {
                    output.timing.timestamp_eof
                },
                live_calibration_seen: output.timing.valid,
            },
        )?;
        Ok(Messages {
            model,
            driving,
            pose,
        })
    }
}

#[cfg(test)]
mod curvature_seed_tests {
    use super::*;
    use openpilot_desire::types::Config;
    use openpilot_modeld::parse::Normal;

    fn zero_prediction() -> DrivingPrediction {
        DrivingPrediction {
            plan: [[0.0; 15]; 33],
            plan_std: [[0.0; 15]; 33],
            pose: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            wide_euler: Normal {
                mean: [0.0; 3],
                std: [0.0; 3],
            },
            road_transform: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            lanes: Normal {
                mean: [0.0; 264],
                std: [0.0; 264],
            },
            edges: Normal {
                mean: [0.0; 132],
                std: [0.0; 132],
            },
            leads: Normal {
                mean: [0.0; 72],
                std: [0.0; 72],
            },
            lane_prob: [0.0; 8],
            lead_prob: [0.0; 3],
            meta: [0.0; 55],
            desire_state: [0.0; 8],
            desire_prediction: [0.0; 32],
            direct_action: Some([0.0, 0.0]),
        }
    }

    fn build_step(
        state: &mut State,
        v_ego: f32,
        lateral_active: bool,
        seed_curvature: Option<f64>,
    ) -> f32 {
        let mut car_msg = capnp::message::Builder::new_default();
        car_msg.init_root::<car_state::Builder>().set_v_ego(v_ego);
        let mut nav_msg = capnp::message::Builder::new_default();
        nav_msg.init_root::<carrot_man::Builder>();
        let mut radar_msg = capnp::message::Builder::new_default();
        radar_msg.init_root::<radar_state::Builder>();
        let prediction = zero_prediction();
        let mut publication = Publication::default();
        let messages = publication
            .build(
                state,
                Output {
                    prediction: &prediction,
                    timing: ModelTiming {
                        log_mono_time: 1_000_000,
                        frame_id: 1,
                        frame_id_extra: 1,
                        camera_state_frame_id: 1,
                        frame_drop: 0.0,
                        timestamp_eof: 1_000_000,
                        model_execution_time: 0.01,
                        valid: true,
                    },
                    simulation: false,
                    dropped: 0,
                    raw_predictions: None,
                    calibration: None,
                },
                Sources {
                    car: car_msg.get_root_as_reader().unwrap(),
                    navigation: nav_msg.get_root_as_reader().unwrap(),
                    radar: radar_msg.get_root_as_reader().unwrap(),
                    lateral_active,
                    seed_curvature,
                    live_lateral_delay: 0.2,
                    yellow_solid: [false; 2],
                    indicator: Indicator::default(),
                },
                Config::default,
                |_| None,
            )
            .unwrap();
        let event = messages
            .model
            .get_root_as_reader::<event::Reader>()
            .unwrap();
        let event::ModelV2(model) = event.which().unwrap() else {
            panic!("expected modelV2");
        };
        model.unwrap().get_action().unwrap().get_desired_curvature()
    }

    #[test]
    fn seeds_previous_curvature_only_when_lateral_control_is_inactive() {
        let mut state = State::new(crate::state::Settings {
            custom_lateral_delay: 0.2,
            lateral_smooth: 0.2,
            longitudinal_delay: 0.275,
            v_ego_stopping: 0.5,
            camera_yaw_trim: 0,
        });
        state.previous_action.desired_curvature = 0.004;

        // latActive=true must keep existing previous_action.desired_curvature (zero regression).
        let active_curv = build_step(&mut state, 0.0, true, Some(0.02));
        assert!((active_curv - 0.004).abs() < 1e-6);

        // latActive=false with valid seed updates previous_action before smoothing.
        let seeded_curv = build_step(&mut state, 0.0, false, Some(0.02));
        assert!((seeded_curv - 0.02).abs() < 1e-6);

        // latActive=false with None or NaN leaves previous_action intact.
        let unchanged_none = build_step(&mut state, 0.0, false, None);
        assert!((unchanged_none - 0.02).abs() < 1e-6);
        let unchanged_nan = build_step(&mut state, 0.0, false, Some(f64::NAN));
        assert!((unchanged_nan - 0.02).abs() < 1e-6);
    }
}
