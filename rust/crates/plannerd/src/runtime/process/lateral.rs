use super::super::inputs::Decoded;
use super::super::{views::Views, Output, Planner};
use crate::{lateral_planner, publication};
use crate::{parameters::Parameters, platform::Clock, Error};
use openpilot_control_policy::corner_center::{fresh, PARAM};

impl Planner {
    pub(super) fn lateral_step(
        &mut self,
        views: &Views<'_>,
        parameters: &mut impl Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<[f64; 2], Error> {
        let state = views.0;
        let model_topic = state.topic("modelV2")?;
        let started = clock.monotonic();
        let model_age =
            (started - crate::number::timestamp_seconds(model_topic.log_mono_time)?) * 1000.;
        self.model_frame += 1;
        let decoded = Decoded::read(views)?;
        let measured = f64::from(views.controls()?.get_curvature());
        let warning = self.lateral.update(
            lateral_planner::Input {
                car: &decoded.car,
                model: &decoded.model,
                curvature: measured,
                curve_speed: decoded.curve_speed,
                atc_active: self.carrot.atc_active,
                center_to_front_ratio: match state.topic("liveParameters")?.event()?.which() {
                    Ok(openpilot_cereal::log_capnp::event::LiveParameters(Ok(live))) => {
                        f64::from(live.get_center_to_front_ratio())
                    }
                    _ => 0.,
                },
            },
            parameters,
            &mut || clock.monotonic(),
        )?;
        if warning {
            output.warning("Lateral mpc - nan: True".into())?;
        }
        let now_ns = clock.message_time()?;
        let valid = state.all_checks(&["carState", "controlsState", "modelV2"])?;
        let blend = if self.config.hda1_corner_center {
            parameters.integer(PARAM)?
        } else {
            0
        };
        self.lateral.corner = if blend > 0 {
            let radar = state.topic("radarState")?;
            let traffic = if radar.valid && radar.seen && fresh(now_ns, radar.log_mono_time) {
                crate::corner_center::adjacent_traffic(views.radar()?).ok()
            } else {
                None
            };
            let control = state.topic("carControl")?;
            let delay = state.topic("liveDelay")?;
            let live_delay = if delay.seen && delay.valid && delay.alive {
                Some(f64::from(views.delay()?.get_lateral_delay()))
            } else {
                None
            };
            let position_std = views.model()?.get_position()?.get_y_std()?;
            Some(self.corner.update(&crate::corner_center::Input {
                model: &decoded.model,
                car: &decoded.car,
                time: crate::number::timestamp_seconds(model_topic.log_mono_time)?,
                blend_pct: blend,
                valid: valid && fresh(now_ns, model_topic.log_mono_time),
                active: control.valid
                    && control.seen
                    && fresh(now_ns, control.log_mono_time)
                    && views.control()?.get_lat_active(),
                lane_mode: self.lateral.lanes_active,
                mpc_ok: self.lateral.mpc_ok,
                atc_active: self.carrot.atc_active,
                measured,
                side_traffic: traffic,
                custom_delay: parameters.float("SteerActuatorDelay")? * 0.01,
                smooth: parameters.float("LatSmoothSec")? * 0.01,
                live_delay,
                position_std: if position_std.len() > 10 {
                    f64::from(position_std.get(10))
                } else {
                    0.
                },
                path: &self.lateral.path,
                planned_speed: &self.lateral.planned_speed,
                planned_ego_speed: self.lateral.ego_speed,
            }))
        } else {
            self.corner = Default::default();
            None
        };
        let bytes = publication::lateral(
            &self.lateral,
            &decoded.model.meta,
            now_ns,
            model_topic.log_mono_time,
            valid,
            false,
        )?;
        output.send("lateralPlan", &bytes)?;
        let warning = self.departure.update_model(
            self.model_frame,
            &decoded.model,
            &decoded.car,
            views.control()?.get_lat_active(),
        )?;
        output.send(
            "driverAssistance",
            &publication::assistance(
                warning,
                clock.message_time()?,
                state.all_checks(&["carState", "carControl", "modelV2", "liveParameters"])?,
            ),
        )?;
        Ok([model_age, (clock.monotonic() - started) * 1000.])
    }
}
