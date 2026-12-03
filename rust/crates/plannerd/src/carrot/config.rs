use super::{CarrotPlanner, DrivingMode, GapParameters};
use crate::following::LEAD_DECELS;
use crate::{parameters::Parameters, Error};
use openpilot_control_policy::math::interp;

#[derive(Debug)]
pub struct Config {
    pub automatic_mode: i32,
    pub traffic_light_mode: i32,
    pub gaps: GapParameters,
    pub lead_decel: [f64; 4],
    pub response_base: i32,
    pub vision_lead_decel: bool,
    pub response_overrides: [i32; 4],
    pub lane_change_ratio: f64,
    pub cruise_maximum: [f64; 7],
    pub stop_distance: f64,
    pub eco_over_speed: i32,
    pub navigation_decel: f64,
    pub change_cost_starting: f64,
    pub traffic_stop_adjust: f64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            automatic_mode: 0,
            traffic_light_mode: 2,
            gaps: GapParameters::default(),
            lead_decel: LEAD_DECELS,
            response_base: 0,
            vision_lead_decel: false,
            response_overrides: [-1; 4],
            lane_change_ratio: 1.,
            cruise_maximum: [1.6, 1.6, 1.2, 1., 0.8, 0.7, 0.6],
            stop_distance: 6.,
            eco_over_speed: 2,
            navigation_decel: 1.5,
            change_cost_starting: 10.,
            traffic_stop_adjust: 2.5,
        }
    }
}

impl CarrotPlanner {
    pub(super) fn parameters_update(
        &mut self,
        parameters: &mut impl Parameters,
    ) -> Result<(), Error> {
        self.frame += 1;
        self.params_count += 1;
        if self.params_count.is_multiple_of(10) {
            let selected = DrivingMode::from_setting(parameters.integer("MyDrivingMode")?);
            if selected != self.driving_mode_last {
                self.disable_auto = true;
            }
            self.driving_mode_last = selected;
            self.config.automatic_mode = parameters.integer("MyDrivingModeAuto")?;
            self.driving_mode = if self.config.automatic_mode > 0 && !self.disable_auto {
                self.detector.mode(self.config.automatic_mode)
            } else {
                selected
            };
        }
        match self.params_count {
            10 => self.config.traffic_light_mode = parameters.integer("TrafficLightDetectMode")?,
            20 => {
                for (index, key) in [
                    "LeadDecelGap1",
                    "LeadDecelGap2",
                    "LeadDecelGap3",
                    "LeadDecelGap4",
                ]
                .into_iter()
                .enumerate()
                {
                    self.config.lead_decel[index] =
                        parameters.lead_decel(key, LEAD_DECELS[index])?;
                }
                self.config.response_base = parameters.integer("LeadAccelResponse")?.clamp(0, 5);
                self.config.vision_lead_decel = parameters.integer("LeadVisionDecel")? == 1;
                for (index, key) in [
                    "LeadAccelResponseTF1",
                    "LeadAccelResponseTF2",
                    "LeadAccelResponseTF3",
                    "LeadAccelResponseTF4",
                ]
                .into_iter()
                .enumerate()
                {
                    self.config.response_overrides[index] = parameters.integer(key)?.clamp(-1, 5);
                }
                self.config.lane_change_ratio = parameters.float("DynamicTFollowLC")? / 100.;
                self.config.gaps.decel_boost = parameters.float("TFollowDecelBoost")? / 100.;
            }
            30 => {
                for (index, key) in [
                    "CruiseMaxVals0",
                    "CruiseMaxVals1",
                    "CruiseMaxVals2",
                    "CruiseMaxVals3",
                    "CruiseMaxVals4",
                    "CruiseMaxVals5",
                    "CruiseMaxVals6",
                ]
                .into_iter()
                .enumerate()
                {
                    self.config.cruise_maximum[index] = parameters.float(key)? / 100.;
                }
            }
            40 => {
                self.config.stop_distance = parameters.float("StopDistanceCarrot")? / 100.;
                self.config.eco_over_speed = parameters.integer("CruiseEcoControl")?;
                self.config.navigation_decel =
                    f64::from(parameters.integer("AutoNaviSpeedDecelRate")?) * 0.01;
                self.config.change_cost_starting = parameters.float("AChangeCostStarting")?;
                self.config.traffic_stop_adjust =
                    parameters.float("TrafficStopDistanceAdjust")? / 100.;
            }
            100.. => self.params_count = 0,
            _ => {}
        }
        Ok(())
    }

    pub fn acceleration(&self, speed: f64) -> Result<f64, Error> {
        let factor = if self.driving_mode == DrivingMode::High {
            1.2
        } else {
            self.safe_factor
        };
        Ok(interp(
            speed,
            &[
                0.,
                10. * (1. / 3.6),
                40. * (1. / 3.6),
                60. * (1. / 3.6),
                80. * (1. / 3.6),
                110. * (1. / 3.6),
                140. * (1. / 3.6),
            ],
            &self.config.cruise_maximum,
        )? * factor)
    }
}

#[cfg(all(test, feature = "native-skip-miri"))]
mod tests {
    use super::*;
    use crate::{
        lead::Lead,
        model::{Model, ModelLead},
        native_parameters::RuntimeParameters,
        radar::Radar,
        vision_lead,
    };

    #[test]
    fn stored_vision_lead_toggle_controls_mpc_radar_after_refresh() {
        let key = "LeadVisionDecel";
        assert_eq!(openpilot_params::metadata(key).unwrap().default, Some("0"));
        let root = tempfile::tempdir().unwrap();
        let mut params =
            RuntimeParameters(openpilot_params::Params::open(root.path(), "d").unwrap());
        let mut planner = CarrotPlanner::new(&mut params).unwrap();
        assert!(!planner.config.vision_lead_decel);

        let radar = Radar {
            lead_one: Lead {
                status: true,
                radar: true,
                d_rel: 20.,
                a_lead_k: -0.25,
                a_lead_tau: 1.5,
                ..Lead::default()
            },
            ..Radar::default()
        };
        let model = Model {
            leads_v3: vec![ModelLead {
                prob: 0.9,
                x: vec![20.],
                a: vec![-1.25],
                ..ModelLead::default()
            }],
            ..Model::default()
        };
        for (stored, frames, enabled) in [(b"0", 20, false), (b"1", 100, true), (b"0", 100, false)]
        {
            params.0.put(key, stored).unwrap();
            for _ in 0..frames {
                planner.parameters_update(&mut params).unwrap();
            }
            let adjusted = vision_lead::mpc_radar(planner.config.vision_lead_decel, &radar, &model);
            assert_eq!(adjusted.is_some(), enabled);
            if let Some(output) = adjusted {
                assert_eq!(output.lead_one.a_lead_k, -1.25);
                assert!((output.lead_one.a_lead_tau - 0.4).abs() < 1e-12);
            }
        }
    }
}
