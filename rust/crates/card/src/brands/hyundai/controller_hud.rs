use super::{
    cluster_hud::HudInput, controller_control::Command, controller_model::Model,
    controller_settings::Settings, lead, state::State, Error,
};
use openpilot_cereal::car_capnp::{car_control, car_state};

pub fn input(
    input: (car_control::Reader<'_>, &State, &Model),
    context: (&Settings, &Command, u32, i32, (bool, bool)),
) -> Result<HudInput, Error> {
    let (cc, state, model) = input;
    let (settings, command, frame, lane_check, (cluster_display, traffic_background)) = context;
    let candidate = state.config.candidate.as_str();
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    let hud = cc.get_hud_control()?;
    let display = lead::nearest(&model.leads);
    let hda = state
        .inputs
        .captured("lfahda_cluster")?
        .map(|data| super::wire::get(&data, "HDA_CntrlModSta"))
        .transpose()?
        .unwrap_or(0.);
    Ok(HudInput {
        frame,
        dm_alert: hud.get_driver_monitoring_alert(),
        enabled: cc.get_enabled(),
        active: cc.get_lat_active(),
        main_enabled: cs.get_cruise_state()?.get_available(),
        lat_enabled: cs.get_lat_enabled(),
        steering_pressed: cs.get_steering_pressed(),
        nav_active: hud.get_active_carrot() > 1,
        navi_available: cs.get_vehicle_navi_available(),
        hdp_use: super::parameters::setting_int(&state.settings, "HDPuse")?,
        set_speed: command.speed,
        cruise_cluster: f64::from(cs.get_v_cruise_cluster()),
        stock_speed_limit: state
            .inputs
            .captured("ccnc_0x162")?
            .map(|data| super::wire::get(&data, "SPEEDLIMIT"))
            .transpose()?,
        gap: f64::from(hud.get_lead_distance_bars()),
        lead_visible: display.is_some(),
        lead_distance: display.map_or(0., |lead| lead.d_rel.clamp(0.1, 204.5)),
        paddle: state.paddle > 0,
        paddle_mode: settings.paddle,
        hda_mode: hda,
        steering_angle: f64::from(cs.get_steering_angle_deg()),
        soft_hold: u8::try_from(state.soft_hold).map_err(|_| Error::Numeric)?,
        trailer: state.trailer_connected,
        reverse: cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Reverse),
        lane_check,
        lane_lines: [cs.get_left_lane_line(), cs.get_right_lane_line()],
        lane_visible: [hud.get_left_lane_visible(), hud.get_right_lane_visible()],
        lane_depart: [hud.get_left_lane_depart(), hud.get_right_lane_depart()],
        change_available: model.change_available,
        blindspot: [cs.get_left_blindspot(), cs.get_right_blindspot()],
        blinker: [cs.get_left_blinker(), cs.get_right_blinker()],
        desire: model.desire,
        atc_turn: false,
        standstill: cs.get_standstill(),
        accel: f64::from(cs.get_a_ego()),
        drive_mode: (cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Drive))
            .then_some(settings.drive_mode),
        stop_intent: false,
        lane_marking: None,
        lane_marking_now: 0,
        model_lane_changing: false,
        ccnc: super::ccnc_display::CcncInput {
            display: cluster_display,
            traffic_background,
            desired_distance: f64::from(hud.get_desired_distance()),
            alert_type: hud
                .get_alert_type()
                .ok()
                .and_then(|text| text.to_str().ok())
                .unwrap_or_default()
                .to_owned(),
            lat_hud: hud.get_lat_hud_state(),
            lane_probs: model.lane_probs,
            non_dbc_car: super::ccnc_display::non_dbc_car(candidate),
            lane_wip_car: super::ccnc_display::lane_wip_car(candidate),
        },
    })
}

/// Whether the current turn desire is navigation's (carrotMan.atcType), also when
/// the driver's blinker is on: modelV2.meta.autoTurnSignal stays none then. Latched
/// until the desire ends, as atcType may clear first.
#[derive(Debug, Default)]
pub struct AtcTurn {
    desire: u16,
    active: bool,
}

impl AtcTurn {
    pub(super) fn update(&mut self, desire: u16, atc_type: &str) -> bool {
        if desire != self.desire {
            *self = Self {
                desire,
                active: false,
            };
        }
        self.active |= matches!((desire, atc_type), (1, "turn left") | (2, "turn right"));
        self.active
    }
}

pub(super) fn atc_type(subscribers: Option<&openpilot_messaging::state::State>) -> Option<&str> {
    use openpilot_cereal::log_capnp::event::Which;
    let topic = subscribers?.topic("carrotMan").ok()?;
    if !topic.alive || !topic.valid {
        return None;
    }
    match topic.event().ok()?.which().ok()? {
        Which::CarrotMan(Ok(man)) => man.get_atc_type().ok()?.to_str().ok(),
        _ => None,
    }
}

/// The CCNC background follows planner-owned stops (e2eStop/e2eStopped).
pub(super) fn stop_intent(
    subscribers: Option<&openpilot_messaging::state::State>,
    now: u64,
) -> bool {
    use openpilot_cereal::log_capnp::event::Which;
    let Some(topic) = subscribers.and_then(|sm| sm.topic("longitudinalPlan").ok()) else {
        return false;
    };
    if !topic.alive || !topic.valid || topic.log_mono_time > now {
        return false;
    }
    matches!(
        topic.event().ok().and_then(|ev| ev.which().ok()),
        Some(Which::LongitudinalPlan(Ok(plan))) if matches!(plan.get_x_state(), 3 | 5)
    )
}

#[cfg(test)]
#[test]
fn ccnc_stop_intent_reads_planner_state_and_ignores_raw_traffic_color() {
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    let mut state = State::new(&crate::core::SERVICES, Default::default()).unwrap();
    let now = 5_000_000_000;
    assert!(!stop_intent(Some(&state), now));
    for (index, (x_state, traffic, valid, expected)) in [
        (0, 1, true, false),
        (3, 0, true, true),
        (5, 2, true, true),
        (5, 1, false, false),
    ]
    .into_iter()
    .enumerate()
    {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(now);
        event.set_valid(valid);
        let mut plan = event.init_longitudinal_plan();
        plan.set_x_state(x_state);
        plan.set_traffic_state(traffic);
        state
            .update(
                5. + index as f64 * 0.05,
                &[capnp::serialize::write_message_to_words(&message)],
            )
            .unwrap();
        assert_eq!(stop_intent(Some(&state), now), expected);
        assert!(!stop_intent(Some(&state), now - 1));
    }
}

#[cfg(test)]
#[test]
fn atc_turn_covers_the_whole_desire_and_only_navigation_turns() {
    let run = |steps: &[(u16, &str)]| {
        let mut turn = AtcTurn::default();
        steps
            .iter()
            .map(|(desire, kind)| turn.update(*desire, kind))
            .collect::<Vec<_>>()
    };
    for (desire, kind, other, opposite) in [
        (1, "turn left", "turn right", 2),
        (2, "turn right", "turn left", 1),
    ] {
        // atcType leads the desire and may clear before it.
        assert_eq!(
            run(&[
                (0, kind),
                (desire, kind),
                (desire, "none"),
                (0, "none"),
                (desire, "none")
            ]),
            [false, true, true, false, false]
        );
        // The driver's own turn, until navigation takes it over.
        assert_eq!(run(&[(desire, "none"), (desire, kind)]), [false, true]);
        assert_eq!(run(&[(desire, kind), (opposite, "none")]), [true, false]);
        assert_eq!(run(&[(desire, other)]), [false]);
        assert_eq!(run(&[(desire, &format!("{kind} prepare"))]), [false]);
    }
    for kind in ["atc left", "atc right", "fork left", "fork right", ""] {
        assert_eq!(
            run(&[(1, kind), (2, kind), (3, kind), (4, kind)]),
            [false; 4]
        );
    }
}

#[cfg(test)]
#[test]
fn atc_type_needs_a_live_valid_message() {
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    assert_eq!(atc_type(None), None);
    let mut state = State::new(&crate::core::SERVICES, Default::default()).unwrap();
    assert_eq!(atc_type(Some(&state)).unwrap_or_default(), "");
    for (index, (valid, expected)) in [(true, Some("turn left")), (false, None)]
        .into_iter()
        .enumerate()
    {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(5_000_000_000);
        event.set_valid(valid);
        event.init_carrot_man().set_atc_type("turn left");
        state
            .update(
                5. + index as f64 * 0.05,
                &[capnp::serialize::write_message_to_words(&message)],
            )
            .unwrap();
        assert_eq!(atc_type(Some(&state)), expected);
    }
}
