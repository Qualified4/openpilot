use super::super::inputs::Decoded;
use super::super::{views::Views, Output, Planner};
use crate::{lateral_planner, publication};
use crate::{parameters::Parameters, platform::Clock, Error};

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
