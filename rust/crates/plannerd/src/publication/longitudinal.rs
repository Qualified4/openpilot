use super::values;
use crate::{
    carrot::{CarrotPlanner, TrafficState, XState},
    fast_radar::FastReason,
    longitudinal_planner::LongitudinalPlanner,
    number::float32,
    types::MpcSource,
    Error,
};
use capnp::{message::Builder, serialize};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::{
    event,
    longitudinal_plan::{FastLeadReason, LongitudinalPlanSource, PlanningTrigger},
    onroad_event::EventName,
};

#[derive(Clone, Copy)]
pub struct Metadata {
    pub now_ns: u64,
    pub valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub live_ns: u64,
    pub planner_seconds: f64,
    pub fast_seconds: f64,
    pub fast_mask: u8,
    pub fast_id: i32,
    pub trigger: PlanningTrigger,
    pub fast_reason: FastReason,
    pub lead_status: bool,
}

pub struct PlanSnapshot<'a> {
    pub solve_failed: bool,
    pub solver_time: f64,
    pub speed_trajectory: &'a [f64; 17],
    pub accel_trajectory: &'a [f64; 17],
    pub jerk_trajectory: &'a [f64; 17],
    pub source: MpcSource,
    pub fcw: bool,
    pub target_acceleration: f64,
    pub base_acceleration: f64,
    pub lead_preview: f64,
    pub preview_action_time: f64,
    pub preview_acceleration: f64,
    pub change_cost: f64,
    pub target_speed: f64,
    pub target_jerk: f64,
    pub should_stop: bool,
    pub cruise_kph: f64,
    pub coasting_target: f64,
    pub coasting_percent: i32,
    pub following_time: f64,
    pub desired_distance: f64,
}

pub fn longitudinal(
    owner: &LongitudinalPlanner,
    carrot: &CarrotPlanner,
    meta: Metadata,
) -> Result<Vec<u8>, Error> {
    encode_longitudinal(
        &PlanSnapshot {
            solve_failed: owner.mpc.solve_failed(),
            solver_time: owner.mpc.times[0],
            speed_trajectory: &owner.speed_trajectory,
            accel_trajectory: &owner.accel_trajectory,
            jerk_trajectory: &owner.jerk_trajectory,
            source: owner.mpc.source,
            fcw: owner.fcw,
            target_acceleration: owner.target_acceleration,
            base_acceleration: owner.base_acceleration,
            lead_preview: owner.lead_preview,
            preview_action_time: owner.preview_action_time,
            preview_acceleration: owner.preview_acceleration,
            change_cost: owner.mpc.change_cost,
            target_speed: owner.target_speed,
            target_jerk: owner.target_jerk,
            should_stop: owner.should_stop,
            cruise_kph: owner.cruise_kph,
            coasting_target: owner.coasting_target,
            coasting_percent: owner.coasting_percent,
            following_time: owner.mpc.following_time,
            desired_distance: owner.mpc.desired_distance,
        },
        carrot,
        meta,
    )
}

pub(crate) fn encode_longitudinal(
    owner: &PlanSnapshot<'_>,
    carrot: &CarrotPlanner,
    meta: Metadata,
) -> Result<Vec<u8>, Error> {
    let mut message = Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_valid(plan_valid(meta.valid, owner.solve_failed));
    event.set_log_mono_time(meta.now_ns);
    let mut plan = event.init_longitudinal_plan();
    plan.set_model_mono_time(meta.model_ns);
    plan.reborrow()
        .get_deprecated()
        .set_radar_state_mono_time(meta.radar_ns);
    let difference = (i128::from(meta.now_ns) - i128::from(meta.model_ns))
        .to_f64()
        .ok_or(Error::Contract("publication timestamp difference"))?;
    plan.set_processing_delay(float32(difference / 1e9)?);
    plan.set_solver_execution_time(float32(owner.solver_time)?);
    plan.set_planner_execution_time(float32(meta.planner_seconds)?);
    plan.set_live_tracks_mono_time(meta.live_ns);
    plan.set_fast_lead_track_id(meta.fast_id);
    plan.set_fast_lead_mask(meta.fast_mask);
    plan.set_planning_trigger(meta.trigger);
    plan.set_fast_radar_execution_time(float32(meta.fast_seconds)?);
    plan.set_fast_lead_reason(reason(meta.fast_reason));
    values(plan.reborrow().init_speeds(17), owner.speed_trajectory)?;
    values(plan.reborrow().init_accels(17), owner.accel_trajectory)?;
    values(plan.reborrow().init_jerks(17), owner.jerk_trajectory)?;
    plan.set_has_lead(meta.lead_status);
    plan.set_longitudinal_plan_source(source(owner.source));
    plan.set_fcw(owner.fcw);
    plan.set_a_target(float32(owner.target_acceleration)?);
    plan.set_a_target_base(float32(owner.base_acceleration)?);
    plan.set_lead_preview_seconds(float32(owner.lead_preview)?);
    plan.set_lead_preview_action_time(float32(owner.preview_action_time)?);
    plan.set_lead_preview_accel(float32(owner.preview_acceleration)?);
    plan.set_a_change_cost(float32(owner.change_cost)?);
    plan.set_traffic_stop_model_lead_offset(float32(carrot.traffic_stop_model_lead_offset)?);
    plan.set_v_target_now(float32(owner.target_speed)?);
    plan.set_j_target_now(float32(owner.target_jerk)?);
    plan.set_should_stop(owner.should_stop);
    plan.set_allow_brake(true);
    plan.set_allow_throttle(true);
    plan.set_signal_detection_suspended(carrot.signal_detection_suspended);
    plan.set_signal_observation_color(carrot.signal_observation_color);
    plan.set_signal_assist_action(crate::signal::longitudinal::action(
        carrot.start_decision.as_ref().is_some_and(|d| d.hold),
        carrot.prepare_decision.as_ref().is_some_and(|d| d.active),
        carrot.prepare_control_active,
        carrot.signal_green_active,
    ));
    plan.set_x_state(match carrot.x_state {
        XState::Lead => 0,
        XState::Cruise => 1,
        XState::E2eCruise => 2,
        XState::E2eStop => 3,
        XState::E2ePrepare => 4,
        XState::E2eStopped => 5,
        XState::E2eStopPrepare => 6,
    });
    plan.set_traffic_state(match carrot.traffic_state {
        TrafficState::Off => 0,
        TrafficState::Red => 1,
        TrafficState::Green => 2,
    });
    plan.set_cruise_target(float32(owner.cruise_kph)?);
    plan.set_cruise_coasting_target(float32(owner.coasting_target)?);
    plan.set_cruise_coasting_percent(
        u8::try_from(owner.coasting_percent)
            .map_err(|_| Error::Contract("coasting percentage publication"))?,
    );
    plan.set_t_follow(float32(owner.following_time)?);
    plan.set_desired_distance(float32(owner.desired_distance)?);
    let mut events = plan.reborrow().init_events(
        u32::try_from(carrot.events.len()).map_err(|_| Error::Contract("planning event count"))?,
    );
    for (index, name) in carrot.events.iter().enumerate() {
        if !matches!(
            name,
            EventName::AudioRefuse
                | EventName::TrafficStopping
                | EventName::TrafficSignGreen
                | EventName::TrafficSignChanged
        ) {
            return Err(Error::Contract("unrecognized Carrot planner event"));
        }
        let mut event = events
            .reborrow()
            .get(u32::try_from(index).map_err(|_| Error::Contract("planning event index"))?);
        event.set_name(*name);
        event.set_warning(true);
    }
    plan.set_my_driving_mode(i32::from(carrot.driving_mode));
    Ok(serialize::write_message_to_words(&message))
}

fn source(source: MpcSource) -> LongitudinalPlanSource {
    match source {
        MpcSource::Lead0 => LongitudinalPlanSource::Lead0,
        MpcSource::Lead1 => LongitudinalPlanSource::Lead1,
        MpcSource::Cruise => LongitudinalPlanSource::Cruise,
        MpcSource::E2e => LongitudinalPlanSource::E2e,
    }
}

fn reason(reason: FastReason) -> FastLeadReason {
    match reason {
        FastReason::Inactive => FastLeadReason::Inactive,
        FastReason::NotRadarLead => FastLeadReason::NotRadarLead,
        FastReason::SelectionPending => FastLeadReason::SelectionPending,
        FastReason::SelectionUnstable => FastLeadReason::SelectionUnstable,
        FastReason::TrackMissing => FastLeadReason::TrackMissing,
        FastReason::TrackUnmeasured => FastLeadReason::TrackUnmeasured,
        FastReason::NonFinite => FastLeadReason::NonFinite,
        FastReason::InvalidDistance => FastLeadReason::InvalidDistance,
        FastReason::DistanceDiscontinuity => FastLeadReason::DistanceDiscontinuity,
        FastReason::VelocityDiscontinuity => FastLeadReason::VelocityDiscontinuity,
        FastReason::Active => FastLeadReason::Active,
        FastReason::RadarStateInvalid => FastLeadReason::RadarStateInvalid,
        FastReason::LiveTracksInvalid => FastLeadReason::LiveTracksInvalid,
        FastReason::SelectionStale => FastLeadReason::SelectionStale,
    }
}

#[inline]
pub(crate) fn plan_valid(meta_valid: bool, solve_failed: bool) -> bool {
    meta_valid && !solve_failed
}

#[cfg(test)]
mod tests {
    use super::{encode_longitudinal, plan_valid, PlanSnapshot};
    use crate::{
        carrot::CarrotPlanner, fast_radar::FastReason, publication::Metadata, types::MpcSource,
    };
    use capnp::serialize;
    use openpilot_cereal::log_capnp::{event, longitudinal_plan::PlanningTrigger};

    #[test]
    fn solve_failed_clears_published_event_valid_flag() {
        assert!(plan_valid(true, false));
        assert!(!plan_valid(true, true));
        assert!(!plan_valid(false, false));

        struct ZeroParams;
        impl crate::parameters::Parameters for ZeroParams {
            fn integer(&mut self, _key: &'static str) -> Result<i32, crate::Error> {
                Ok(0)
            }
            fn float(&mut self, _key: &'static str) -> Result<f64, crate::Error> {
                Ok(0.)
            }
        }
        let mut params = ZeroParams;
        let carrot = CarrotPlanner::new(&mut params).expect("carrot planner");
        let zeros = [0.; 17];
        let mut snap = PlanSnapshot {
            solve_failed: false,
            solver_time: 0.001,
            speed_trajectory: &zeros,
            accel_trajectory: &zeros,
            jerk_trajectory: &zeros,
            source: MpcSource::Lead0,
            fcw: false,
            target_acceleration: -1.0,
            base_acceleration: -1.0,
            lead_preview: 0.,
            preview_action_time: 0.05,
            preview_acceleration: -1.0,
            change_cost: 200.,
            target_speed: 10.,
            target_jerk: 0.,
            should_stop: false,
            cruise_kph: 60.,
            coasting_target: 0.,
            coasting_percent: 0,
            following_time: 1.0,
            desired_distance: 15.,
        };
        let meta = Metadata {
            now_ns: 1_000_000_000,
            valid: true,
            model_ns: 990_000_000,
            radar_ns: 990_000_000,
            live_ns: 0,
            planner_seconds: 0.001,
            fast_seconds: 0.,
            fast_mask: 0,
            fast_id: -1,
            trigger: PlanningTrigger::LiveTracks,
            fast_reason: FastReason::Inactive,
            lead_status: true,
        };

        // Never returns early: serializes real Cap'n Proto Event bytes unconditionally.
        let ok_bytes = encode_longitudinal(&snap, &carrot, meta).expect("serialize valid");
        let ok_reader = serialize::read_message(ok_bytes.as_slice(), Default::default()).unwrap();
        assert!(ok_reader
            .get_root::<event::Reader<'_>>()
            .unwrap()
            .get_valid());

        snap.solve_failed = true;
        snap.target_acceleration = 0.;
        snap.target_speed = 0.;
        let fail_bytes = encode_longitudinal(&snap, &carrot, meta).expect("serialize failed");
        let fail_reader =
            serialize::read_message(fail_bytes.as_slice(), Default::default()).unwrap();
        assert!(
            !fail_reader
                .get_root::<event::Reader<'_>>()
                .unwrap()
                .get_valid(),
            "solve_failed must publish valid=false so controlsd never consumes zero-reset plan"
        );
    }
}
