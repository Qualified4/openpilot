use super::{views::Views, Output, Planner};
use crate::{platform::Clock, radar_decode, types::PlannerMode, Error};
use openpilot_cereal::log_capnp::longitudinal_plan::PlanningTrigger;
use openpilot_logging::{Fields, Number, Value};
use openpilot_messaging::state::State;
use std::time::Duration;
mod lateral;
mod longitudinal;

fn valid_stamp(stamp: u64, now: u64) -> bool {
    stamp != 0 && stamp <= now
}

// Match the subscriber's ten-period liveness window at the producer as well.
// Backlogged messages can otherwise look new for ten more periods on receipt.
fn current_stamp(stamp: u64, now: u64, frequency: f64) -> bool {
    valid_stamp(stamp, now)
        && frequency.is_finite()
        && frequency > 0.
        && Duration::from_nanos(now - stamp).as_secs_f64() < 10. / frequency
}

const LIVE_MAX_AGE: Duration = Duration::from_millis(100);

fn live_stamp_recent(stamp: u64, now: u64) -> bool {
    valid_stamp(stamp, now) && Duration::from_nanos(now - stamp) <= LIVE_MAX_AGE
}

pub struct Tick {
    pub trigger: PlanningTrigger,
    pub model_frame_id: u32,
    pub model_updated: bool,
    pub longitudinal_run: bool,
    pub timings: Vec<(String, Number)>,
}

impl Tick {
    pub fn context(&self) -> Fields {
        [
            (
                "planning_trigger".into(),
                Value::Text(
                    match self.trigger {
                        PlanningTrigger::ModelV2 => "modelV2",
                        PlanningTrigger::LiveTracks => "liveTracks",
                    }
                    .into(),
                ),
            ),
            (
                "model_frame_id".into(),
                Value::Integer(i128::from(self.model_frame_id)),
            ),
        ]
        .into_iter()
        .collect()
    }
}

impl Planner {
    pub fn process(
        &mut self,
        state: &State,
        parameters: &mut impl crate::parameters::Parameters,
        clock: &impl Clock,
        output: &mut impl Output,
    ) -> Result<Tick, Error> {
        let views = Views(state);
        let radar_state = views.radar()?;
        let radar = radar_decode::radar(radar_state)?;
        let radar_topic = state.topic("radarState")?;
        let now = clock.monotonic();
        let now_ns = (now * 1e9).round() as u64;
        let radar_valid = radar_topic.valid
            && radar_topic.alive
            && current_stamp(
                radar_topic.log_mono_time,
                now_ns,
                radar_topic.service.frequency,
            )
            && radar_decode::healthy(radar_state.get_radar_errors()?);
        if radar_topic.updated {
            self.fast
                .observe(&radar, radar_topic.log_mono_time, radar_valid);
        }
        let model_topic = state.topic("modelV2")?;
        let model_ready = model_topic.seen
            && current_stamp(
                model_topic.log_mono_time,
                now_ns,
                model_topic.service.frequency,
            );
        let live = state.topic("liveTracks")?;
        // A delayed frame can have a recent receive time and an old source stamp.
        let recent = live.seen
            && live.valid
            && live.alive
            && (0. ..=LIVE_MAX_AGE.as_secs_f64()).contains(&(now - live.receive_time))
            && live_stamp_recent(live.log_mono_time, now_ns);
        let experimental = views.selfdrive()?.get_experimental_mode();
        let use_live = self.live_tracks
            && model_ready
            && model_topic.valid
            && model_topic.alive
            && !experimental
            && self.carrot.mode == PlannerMode::Acc
            && recent
            && radar_valid
            && self.fast.lead_one_ready(&radar)
            && radar_decode::healthy(views.tracks()?.get_errors()?);
        let trigger_name = if use_live { "liveTracks" } else { "modelV2" };
        let trigger = if use_live {
            PlanningTrigger::LiveTracks
        } else {
            PlanningTrigger::ModelV2
        };
        let topic = state.topic(trigger_name)?;
        let interval_ok = self.last_longitudinal_ns == 0
            || i128::from(topic.log_mono_time) - i128::from(self.last_longitudinal_ns)
                >= 25_000_000;
        let run = topic.updated && interval_ok && model_ready;
        let mut tick = Tick {
            trigger,
            model_frame_id: views.model()?.get_frame_id(),
            model_updated: model_topic.updated,
            longitudinal_run: run,
            timings: Vec::new(),
        };
        if run {
            self.last_longitudinal_ns = topic.log_mono_time;
            let elapsed = self.longitudinal_step(
                &views,
                &radar,
                radar_valid,
                trigger,
                parameters,
                clock,
                output,
            )?;
            tick.timings
                .push(("longitudinal_ms".into(), Number::Float(elapsed)));
        }
        if model_topic.updated {
            let [age, elapsed] = self.lateral_step(&views, parameters, clock, output)?;
            tick.timings
                .push(("model_age_at_lateral_ms".into(), Number::Float(age)));
            tick.timings
                .push(("lateral_and_assistance_ms".into(), Number::Float(elapsed)));
        }
        Ok(tick)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_radar_cannot_extend_the_lifetime_of_an_old_model() {
        let stamp = 1_000_000_000;
        assert!(current_stamp(stamp, stamp + 499_999_999, 20.));
        assert!(!current_stamp(stamp, stamp + 500_000_000, 20.));
        assert!(!current_stamp(stamp, stamp - 1, 20.));
        assert!(!current_stamp(0, stamp, 20.));
        assert!(!current_stamp(stamp, stamp, 0.));
    }

    #[test]
    fn queued_live_tracks_do_not_gain_a_new_lifetime_on_delivery() {
        assert!(!live_stamp_recent(0, 10));
        assert!(live_stamp_recent(1_000_000_000, 1_100_000_000));
        assert!(!live_stamp_recent(1_000_000_000, 1_100_000_001));
    }
}
