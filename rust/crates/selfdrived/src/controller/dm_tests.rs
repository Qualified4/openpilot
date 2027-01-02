use super::*;
use crate::{
    callbacks::{self, AlertParams},
    car_specific::CarSpecificParams,
    controller::{
        config::{Config, Mode},
        effects::Personality,
    },
};
use openpilot_cereal::car_capnp::car_params;
use openpilot_logging::Fields;
use openpilot_messaging::state::Options;
use openpilot_msgq::VisionStream;

#[derive(Default)]
pub(in crate::controller) struct Params {
    pub(in crate::controller) always_lateral: bool,
    now: f64,
    writes: Vec<(String, bool)>,
    removed: Vec<String>,
    offroad: Vec<String>,
    durable: ImpactStore,
    volatile: ImpactStore,
}
impl AlertParams for Params {
    fn text(&mut self, _: &str) -> Result<Option<String>, callbacks::Error> {
        Ok(None)
    }
    fn integer(&mut self, _: &str) -> Result<i32, callbacks::Error> {
        Ok(2)
    }
    fn boolean(&mut self, _: &str) -> Result<bool, callbacks::Error> {
        Ok(false)
    }
}
impl CarSpecificParams for Params {
    type Error = callbacks::Error;
    fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error> {
        Ok(key == "AlwaysLateral" && self.always_lateral)
    }
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
        self.writes.push((key.into(), value));
        Ok(())
    }
}
impl Effects for Params {
    fn impact_update(
        &mut self,
        impact: &mut openpilot_impact_dashcam::ImpactDashcam,
        now: f64,
        allowed: bool,
        trigger: bool,
        quiet: Option<bool>,
        details: serde_json::Value,
    ) -> Result<(), Error> {
        impact.update(
            now,
            allowed,
            trigger,
            quiet,
            details,
            &mut self.durable,
            &mut self.volatile,
        )?;
        Ok(())
    }
    fn presence(&mut self, _: &str) -> Result<bool, Error> {
        Ok(false)
    }
    fn wide_camera(&mut self) -> Result<bool, Error> {
        Ok(false)
    }
    fn personality(&mut self) -> Result<Personality, Error> {
        Ok(Personality::standard())
    }
    fn remove(&mut self, key: &str) -> Result<(), Error> {
        self.removed.push(key.into());
        Ok(())
    }
    fn offroad(&mut self, key: &str, _: Option<&str>) -> Result<(), Error> {
        self.offroad.push(key.into());
        Ok(())
    }
    fn event(&mut self, _: &str, _: Fields) -> Result<(), Error> {
        Ok(())
    }
    fn monotonic(&mut self) -> f64 {
        self.now
    }
    fn timestamp(&mut self) -> Result<u64, Error> {
        Ok((self.now * 1e9) as u64)
    }
    fn available_streams(&mut self) -> Result<Vec<VisionStream>, Error> {
        Ok(vec![])
    }
}
pub(in crate::controller) fn fixture() -> (Controller, Params, State) {
    fixture_for("tici")
}
fn fixture_for(device_type: &str) -> (Controller, Params, State) {
    let mut cp = capnp::message::Builder::new_default();
    cp.init_root::<car_params::Builder>();
    let config = Config::read(cp.get_root_as_reader().unwrap()).unwrap();
    let mode = Mode {
        replay: false,
        simulation: false,
        testing_closet: false,
        device_type: device_type.into(),
        nvme_present: false,
        branch: "dev-md".into(),
    };
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/ui/translations");
    let language = openpilot_ui_framework::multilang::Multilang::new(&root, Some("en")).unwrap();
    let mut params = Params {
        now: 1.,
        ..Params::default()
    };
    let mut controller = Controller::new(config, (mode, language), &mut params).unwrap();
    controller.events.clear();
    params.removed.clear();
    let state = State::new(
        &["driverMonitoringState"],
        Options {
            ignore_frequency: vec!["driverMonitoringState".into()],
            ..Options::default()
        },
    )
    .unwrap();
    (controller, params, state)
}
fn packet(now: f64, disabled: bool, locked: bool) -> Vec<u8> {
    let mut m = capnp::message::Builder::new_default();
    let mut root = m.init_root::<log_capnp::event::Builder>();
    root.set_valid(true);
    root.set_log_mono_time((now * 1e9) as u64);
    let mut dm = root.init_driver_monitoring_state();
    dm.set_dm2_disabled(disabled);
    dm.set_lockout(locked);
    dm.set_alert_level(log_capnp::driver_monitoring_state::AlertLevel::Two);
    dm.init_vision_policy_state()
        .set_uncertain_offroad_alert_percent(100);
    capnp::serialize::write_message_to_words(&m)
}
#[test]
fn dm_published_mode_overrides_retired_disable_setting_and_persists_lock_and_release() {
    let (mut c, mut effects, mut state) = fixture();
    state.update(1., &[packet(1., false, true)]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(c.events.names().contains(&E::TooDistracted));
    assert_eq!(effects.writes, vec![("DriverTooDistracted".into(), true)]);
    effects.now = 1.05;
    state.update(1.05, &[packet(1.05, false, false)]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert_eq!(
        effects.writes.last(),
        Some(&("DriverTooDistracted".into(), false))
    );
}
#[test]
fn disabling_dm_clears_uncertainty_once_and_suppresses_attention_events() {
    let (mut c, mut effects, mut state) = fixture();
    state.update(1., &[packet(1., false, false)]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(c.dm_uncertain_alerted);
    c.events.clear();
    // Session disable publishes dm2_disabled=true with lockout=false.
    state.update(1.05, &[packet(1.05, true, false)]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(!c.dm_uncertain_alerted);
    assert!(c.events.names().is_empty());
    assert_eq!(effects.removed, vec!["Offroad_DriverMonitoringUncertain"]);
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert_eq!(effects.removed.len(), 1);
}
#[test]
fn stale_dm_lockout_cannot_write_persistent_state() {
    let (mut c, mut effects, mut state) = fixture();
    effects.now = 2.;
    state.update(2., &[packet(1., false, true)]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(effects.writes.is_empty());
}
#[test]
fn driver_camera_is_not_a_controls_readiness_dependency_but_dm_service_is() {
    let (c, _, _) = fixture();
    let (names, options) = c.subscription();
    assert!(!names.contains(&"driverCameraState"));
    assert!(names.contains(&"driverMonitoringState"));
    assert!(!options
        .ignore_alive
        .iter()
        .any(|s| s == "driverMonitoringState"));
    for wide in [false, true] {
        for retired in [0, 1, 2] {
            for simulation in [false, true] {
                assert!(!crate::helpers::camera_packets(wide, retired, simulation)
                    .contains(&"driverCameraState"));
            }
        }
    }
}
#[test]
fn healthy_fallback_excuses_only_the_driver_model_process() {
    let (mut c, mut effects, _) = fixture();
    let mut names = super::super::BASE_TOPICS.to_vec();
    names.push("roadCameraState");
    let ignore: Vec<_> = names
        .iter()
        .filter(|s| **s != "driverMonitoringState")
        .map(|s| s.to_string())
        .collect();
    let mut state = State::new(
        &names,
        Options {
            ignore_alive: ignore.clone(),
            ignore_valid: ignore.clone(),
            ignore_frequency: names.iter().map(|s| s.to_string()).collect(),
            ..Options::default()
        },
    )
    .unwrap();
    let mut dm = capnp::message::Builder::new_default();
    let mut root = dm.init_root::<log_capnp::event::Builder>();
    root.set_valid(true);
    root.set_log_mono_time(1_000_000_000);
    root.init_driver_monitoring_state()
        .set_camera_unavailable(true);
    let mut manager = capnp::message::Builder::new_default();
    let mut root = manager.init_root::<log_capnp::event::Builder>();
    root.set_valid(true);
    let mut p = root.init_manager_state().init_processes(1).get(0);
    p.set_name("dmonitoringmodeld");
    p.set_running(false);
    p.set_should_be_running(true);
    let bytes = vec![
        capnp::serialize::write_message_to_words(&dm),
        capnp::serialize::write_message_to_words(&manager),
    ];
    state.update(1., &bytes).unwrap();
    state.update(1.01, &bytes).unwrap();
    let cs = crate::controller::car_frame::CarFrame::initial().unwrap();
    c.health_events(cs.state().unwrap(), &state, false, &mut effects)
        .unwrap();
    assert!(!c.events.names().contains(&E::ProcessNotRunning));
    c.events.clear();
    let mut root = dm.get_root::<log_capnp::event::Builder>().unwrap();
    root.set_valid(false);
    state
        .update(1.02, &[capnp::serialize::write_message_to_words(&dm)])
        .unwrap();
    c.health_events(cs.state().unwrap(), &state, false, &mut effects)
        .unwrap();
    assert!(c.events.names().contains(&E::ProcessNotRunning));
}
#[test]
fn unhealthy_startup_keeps_ten_second_model_allowance() {
    let (mut controller, mut effects, _) = fixture();
    controller.initialized = false;
    let (names, options) = controller.subscription();
    let names: Vec<String> = names.into_iter().map(str::to_owned).collect();
    let refs: Vec<&str> = names.iter().map(String::as_str).collect();
    let mut state = State::new(&refs, options).unwrap();
    for frame in 0..602 {
        state.update(frame as f64 * 0.01, &[]).unwrap();
    }
    let cs = crate::controller::car_frame::CarFrame::initial().unwrap();
    controller
        .data_sample(cs.state().unwrap(), &mut state, &mut effects)
        .unwrap();
    assert!(
        !controller.initialized,
        "unhealthy model startup must retain the final-source ten-second allowance"
    );
}

#[test]
fn radar_warning_input_is_optional_and_meb_distance_delay_is_separate() {
    let (controller, _, _) = fixture();
    let (names, options) = controller.subscription();
    assert!(names.contains(&"liveTracks"));
    for ignores in [
        &options.ignore_alive,
        &options.ignore_valid,
        &options.ignore_frequency,
    ] {
        assert!(ignores.iter().any(|n| n == "liveTracks"));
    }
    for (brand, flags, delay, expected) in [
        ("volkswagen", 16, 0.8, 0.),
        ("volkswagen", 0, 0.8, 0.8),
        ("hyundai", 16, 0.3, 0.3),
    ] {
        let mut cp = capnp::message::Builder::new_default();
        let mut value = cp.init_root::<car_params::Builder>();
        value.set_brand(brand);
        value.set_flags(flags);
        value.set_radar_delay(delay);
        let config = Config::read(cp.get_root_as_reader().unwrap()).unwrap();
        assert!((config.front_radar_delay - expected).abs() < 1e-7);
    }
}

#[derive(Default)]
struct ImpactStore(std::collections::BTreeMap<String, Vec<u8>>);
impl openpilot_impact_dashcam::Store for ImpactStore {
    fn get(&mut self, key: &str) -> std::io::Result<Option<Vec<u8>>> {
        Ok(self.0.get(key).cloned())
    }
    fn put(&mut self, key: &str, value: &[u8]) -> std::io::Result<()> {
        self.0.insert(key.into(), value.into());
        Ok(())
    }
    fn remove(&mut self, key: &str) -> std::io::Result<()> {
        self.0.remove(key);
        Ok(())
    }
}
#[test]
fn impact_imu_runtime_gate_rejects_invalid_pose_replay_and_stale_sensors() {
    use openpilot_impact_dashcam::ImpactDashcam;
    for blocked in 0..7 {
        let (mut c, mut p, _) = fixture();
        c.initialized = true;
        c.impact = Some(ImpactDashcam::new(&mut p.durable, &mut p.volatile).unwrap());
        match blocked {
            1 => c.mode.replay = true,
            2 => c.mode.simulation = true,
            3 => c.config.not_car = true,
            4 => c.config.passive = true,
            _ => {}
        }
        let names = [
            "accelerometer",
            "livePose",
            "liveCalibration",
            "deviceState",
        ];
        let mut s = State::new(
            &names,
            Options {
                ignore_frequency: names.iter().map(|n| (*n).into()).collect(),
                ..Options::default()
            },
        )
        .unwrap();
        for (now, stamp) in [(1., 1.), (1.01, 1.01)] {
            p.now = now;
            let mut sensor = capnp::message::Builder::new_default();
            let mut e = sensor.init_root::<log_capnp::event::Builder>();
            e.set_valid(true);
            e.set_log_mono_time((now * 1e9) as u64);
            let mut a = e.init_accelerometer();
            a.set_timestamp((if blocked == 6 { stamp - 1. } else { stamp } * 1e9) as i64);
            a.set_source(log_capnp::sensor_event_data::SensorSource::Lsm6ds3);
            let mut v = a.init_acceleration().init_v(3);
            v.set(0, 9.81);
            v.set(1, 0.);
            v.set(2, -16.);
            let mut pose_message = capnp::message::Builder::new_default();
            let mut e = pose_message.init_root::<log_capnp::event::Builder>();
            e.set_valid(true);
            e.set_log_mono_time((now * 1e9) as u64);
            let mut pose = e.init_live_pose();
            pose.set_timestamp((now * 1e9) as u64);
            pose.set_inputs_o_k(true);
            pose.set_sensors_o_k(true);
            pose.set_posenet_o_k(true);
            pose.init_orientation_n_e_d().set_valid(blocked != 5);
            let mut calibration = capnp::message::Builder::new_default();
            let mut e = calibration.init_root::<log_capnp::event::Builder>();
            e.set_valid(true);
            let mut cal = e.init_live_calibration();
            cal.set_cal_status(log_capnp::live_calibration_data::Status::Calibrated);
            cal.init_rpy_calib(3);
            let mut device = capnp::message::Builder::new_default();
            let mut e = device.init_root::<log_capnp::event::Builder>();
            e.set_valid(true);
            e.init_device_state().set_started(true);
            s.update(
                now,
                &[sensor, pose_message, calibration, device]
                    .iter()
                    .map(capnp::serialize::write_message_to_words)
                    .collect::<Vec<_>>(),
            )
            .unwrap();
            let car = crate::controller::car_frame::CarFrame::initial().unwrap();
            c.update_impact(car.state().unwrap(), &s, &mut p).unwrap();
        }
        assert_eq!(
            c.impact.as_ref().unwrap().pending,
            blocked == 0,
            "gate {blocked}"
        );
    }
}

#[test]
fn sleep_warning_event_emits_only_when_updated_enabled_and_alert_level_none() {
    let make_sleep_pkt =
        |now: f64,
         disabled: bool,
         warning: bool,
         level: log_capnp::driver_monitoring_state::AlertLevel| {
            let mut m = capnp::message::Builder::new_default();
            let mut root = m.init_root::<log_capnp::event::Builder>();
            root.set_valid(true);
            root.set_log_mono_time((now * 1e9) as u64);
            let mut dm = root.init_driver_monitoring_state();
            dm.set_dm2_disabled(disabled);
            dm.set_alert_level(level);
            dm.init_vision_policy_state()
                .init_always_on_sleep()
                .set_warning(warning);
            capnp::serialize::write_message_to_words(&m)
        };
    use log_capnp::driver_monitoring_state::AlertLevel;
    let (mut c, mut effects, mut state) = fixture();

    // Updated + warning + AlertLevel::None -> emits SleepWarning.
    state
        .update(1., &[make_sleep_pkt(1., false, true, AlertLevel::None)])
        .unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(c.events.names().contains(&E::SleepWarning));

    // Not updated on next tick -> does not emit SleepWarning again.
    c.events.clear();
    state.update(1.01, &[]).unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(!c.events.names().contains(&E::SleepWarning));

    // AlertLevel::One suppresses SleepWarning.
    c.events.clear();
    state
        .update(1.05, &[make_sleep_pkt(1.05, false, true, AlertLevel::One)])
        .unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(!c.events.names().contains(&E::SleepWarning));

    // Disabled DM suppresses SleepWarning.
    c.events.clear();
    state
        .update(1.10, &[make_sleep_pkt(1.10, true, true, AlertLevel::None)])
        .unwrap();
    c.driver_monitoring(&state, &mut effects).unwrap();
    assert!(!c.events.names().contains(&E::SleepWarning));
}

#[test]
fn stationary_pause_preserves_timed_and_restart_lockout_no_entry() {
    for until_restart in [false, true] {
        let mut m = capnp::message::Builder::new_default();
        let mut root = m.init_root::<log_capnp::event::Builder>();
        root.set_valid(true);
        root.set_log_mono_time(1_000_000_000);
        let mut dm = root.init_driver_monitoring_state();
        dm.set_dm2_disabled(true);
        dm.set_lockout(true);
        dm.set_lockout_until_restart(until_restart);
        if until_restart {
            dm.set_sleep_alert1_count(20);
        } else {
            dm.set_lockout_count(2);
            dm.set_lockout_minutes_remaining(5);
        }
        dm.set_alert_level(log_capnp::driver_monitoring_state::AlertLevel::Two);
        dm.init_vision_policy_state()
            .init_always_on_sleep()
            .set_warning(true);
        let pkt = capnp::serialize::write_message_to_words(&m);

        let (mut c, mut effects, mut state) = fixture();
        state.update(1., &[pkt]).unwrap();
        c.driver_monitoring(&state, &mut effects).unwrap();
        assert!(
            c.events.names().contains(&E::TooDistracted),
            "until_restart={until_restart}"
        );
        assert!(!c.events.names().contains(&E::SleepWarning));
        assert!(!c.events.names().contains(&E::DriverDistracted2));
        assert_eq!(effects.writes, vec![("DriverTooDistracted".into(), true)]);
    }
}

#[test]
fn too_distracted_callback_and_sleep_warning_catalog_entries() {
    use crate::{
        alerts::Priority,
        callbacks::{Context, Snapshot},
        events::{Callback, Catalog},
        state::EventType,
    };
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../openpilot/selfdrive/ui/translations");
    let language = openpilot_ui_framework::multilang::Multilang::new(&root, Some("en")).unwrap();
    let mut params = Params::default();

    for mici in [false, true] {
        let catalog = Catalog::load(mici).unwrap();
        assert!(catalog.get(E::SleepWarning).is_some());
        let too_distracted = catalog.get(E::TooDistracted).unwrap();
        assert!(too_distracted
            .definitions
            .iter()
            .any(|d| d.category == EventType::NoEntry));

        let resolve = |snapshot: &Snapshot, params: &mut Params| {
            let mut ctx = Context {
                snapshot,
                language: &language,
                params,
                metric: true,
                soft_disable_time: 0,
                personality: log_capnp::LongitudinalPersonality::Standard,
                branch: "feat/op10-sleep-dm",
                replay: false,
                mici,
            };
            ctx.resolve(&Callback::TooDistractedAlert).unwrap()
        };

        let alert = resolve(
            &Snapshot {
                dm_lockout: true,
                dm_lockout_until_restart: false,
                dm_lockout_minutes_remaining: 1,
                ..Snapshot::default()
            },
            &mut params,
        );
        assert_eq!(alert.priority, Priority::High);
        if !mici {
            assert_eq!(alert.alert_text_1, "Too Distracted");
            assert_eq!(alert.alert_text_2.as_deref(), Some("1 minute Left"));
        } else {
            assert_eq!(alert.alert_text_1, "1 minute Left");
            assert_eq!(alert.alert_text_2.as_deref(), Some("Too Distracted"));
        }

        let alert = resolve(
            &Snapshot {
                dm_lockout: true,
                dm_lockout_until_restart: false,
                dm_lockout_minutes_remaining: 5,
                ..Snapshot::default()
            },
            &mut params,
        );
        if !mici {
            assert_eq!(alert.alert_text_2.as_deref(), Some("5 minutes Left"));
        } else {
            assert_eq!(alert.alert_text_1, "5 minutes Left");
        }

        let alert = resolve(
            &Snapshot {
                dm_lockout: true,
                dm_lockout_until_restart: true,
                dm_lockout_minutes_remaining: 0,
                ..Snapshot::default()
            },
            &mut params,
        );
        if !mici {
            assert_eq!(alert.alert_text_1, "Too Distracted");
            assert_eq!(
                alert.alert_text_2.as_deref(),
                Some("Unavailable Until Restart")
            );
        } else {
            assert_eq!(alert.alert_text_1, "Unavailable Until Restart");
            assert_eq!(alert.alert_text_2.as_deref(), Some("Too Distracted"));
        }

        let alert = resolve(
            &Snapshot {
                dm_lockout: false,
                ..Snapshot::default()
            },
            &mut params,
        );
        if !mici {
            assert_eq!(alert.alert_text_1, "openpilot Unavailable");
            assert_eq!(
                alert.alert_text_2.as_deref(),
                Some("Pay Attention to Engage")
            );
        } else {
            assert_eq!(alert.alert_text_1, "Pay Attention to Engage");
            assert_eq!(alert.alert_text_2.as_deref(), Some("openpilot Unavailable"));
        }
    }
}

#[derive(Default)]
struct Sink(Vec<u8>);
impl crate::controller::effects::Publications for Sink {
    fn send(&mut self, topic: &str, data: &[u8]) -> Result<(), Error> {
        if topic == "selfdriveState" {
            self.0 = data.to_vec();
        }
        Ok(())
    }
}

#[test]
fn hdp_first_valid_is_silent_and_missing_does_not_mean_off() {
    let (mut c, mut params, state) = fixture();
    c.refresh_hdp(None);
    c.refresh_hdp(Some(false));
    assert!(!c.hdp_changed);
    c.refresh_hdp(Some(true));
    assert!(std::mem::take(&mut c.hdp_changed));
    c.refresh_hdp(None);
    c.refresh_hdp(Some(true));
    assert!(!c.hdp_changed);
    let mut sink = Sink::default();
    c.publish(&state, &mut params, &mut sink).unwrap();
    let message = capnp::serialize::read_message(&sink.0[..], Default::default()).unwrap();
    let event = message.get_root::<log_capnp::event::Reader>().unwrap();
    let log_capnp::event::Which::SelfdriveState(s) = event.which().unwrap() else {
        panic!()
    };
    assert!(s.unwrap().get_hdp_enabled());
    c.refresh_hdp(Some(false));
    assert!(c.hdp_changed);
    for mici in [false, true] {
        assert!(crate::events::Catalog::load(mici)
            .unwrap()
            .get(E::HdpChanged)
            .is_some());
    }
}

/// The selected alert `frames` after the last modelV2.
fn model_stopped(frames: u32, enabled: bool, lat_active: bool, timer: u32) -> Vec<u8> {
    let mut names = super::super::BASE_TOPICS.to_vec();
    names.push("roadCameraState");
    let others: Vec<_> = names
        .iter()
        .filter(|name| **name != "modelV2")
        .map(ToString::to_string)
        .collect();
    let options = Options {
        ignore_alive: others.clone(),
        ignore_valid: others.clone(),
        ignore_frequency: others,
        ..Options::default()
    };
    let (mut c, mut effects, _) = fixture_for("mici");
    c.state_machine.soft_disable_timer = timer;
    (c.enabled, c.initialized, c.model_startup_complete) = (enabled, true, true);
    let mut state = State::new(&names, options).unwrap();
    let packet = |fill: &dyn Fn(log_capnp::event::Builder)| {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<log_capnp::event::Builder>();
        event.set_valid(true);
        fill(event);
        capnp::serialize::write_message_to_words(&message)
    };
    let model = packet(&|event| drop(event.init_model_v2()));
    let control = packet(&|event| event.init_car_control().set_lat_active(lat_active));
    let panda = packet(&|event| drop(event.init_panda_states(0)));
    let radar = packet(&|event| drop(event.init_radar_state()));
    let output = packet(&|event| drop(event.init_car_output()));
    state
        .update(1., &[model, control, panda, radar, output])
        .unwrap();
    for i in 1..=frames {
        state.update(1. + 0.01 * f64::from(i), &[]).unwrap();
    }
    let mut car = capnp::message::Builder::new_default();
    let mut cs = car.init_root::<car_state::Builder>();
    cs.set_can_valid(true);
    cs.set_lat_enabled(true);
    let cs = car.get_root_as_reader().unwrap();
    c.health_events(cs, &state, false, &mut effects).unwrap();
    c.update_alerts(cs, &state, &mut effects).unwrap();
    let mut sink = Sink::default();
    c.publish(&state, &mut effects, &mut sink).unwrap();
    sink.0
}

/// The selected alert `frames` after the last message of `silent`.
fn stopped(silent: &str, frames: u32, enabled: bool, lat_active: bool) -> crate::alerts::Alert {
    stopped_in(silent, frames, enabled, lat_active, |_, _| {})
}

fn stopped_in(
    silent: &str,
    frames: u32,
    enabled: bool,
    lat_active: bool,
    scene: impl FnOnce(&mut Controller, car_state::Builder<'_>),
) -> crate::alerts::Alert {
    let mut names = super::super::BASE_TOPICS.to_vec();
    names.push("roadCameraState");
    let others: Vec<_> = names
        .iter()
        .filter(|name| **name != silent)
        .map(ToString::to_string)
        .collect();
    let options = Options {
        ignore_alive: others.clone(),
        ignore_valid: others.clone(),
        ignore_frequency: others,
        ..Options::default()
    };
    let (mut c, mut effects, _) = fixture_for("mici");
    (c.enabled, c.initialized, c.model_startup_complete) = (enabled, true, true);
    let mut state = State::new(&names, options).unwrap();
    let packet = |fill: &dyn Fn(log_capnp::event::Builder)| {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<log_capnp::event::Builder>();
        event.set_valid(true);
        fill(event);
        capnp::serialize::write_message_to_words(&message)
    };
    let model = packet(&|event| drop(event.init_model_v2()));
    let control = packet(&|event| event.init_car_control().set_lat_active(lat_active));
    let panda = packet(&|event| drop(event.init_panda_states(0)));
    let radar = packet(&|event| drop(event.init_radar_state()));
    let output = packet(&|event| drop(event.init_car_output()));
    state
        .update(1., &[model, control, panda, radar, output])
        .unwrap();
    for i in 1..=frames {
        state.update(1. + 0.01 * f64::from(i), &[]).unwrap();
    }
    let mut car = capnp::message::Builder::new_default();
    let mut cs = car.init_root::<car_state::Builder>();
    cs.set_can_valid(true);
    cs.set_lat_enabled(true);
    scene(&mut c, cs);
    let cs = car.get_root_as_reader().unwrap();
    c.health_events(cs, &state, false, &mut effects).unwrap();
    c.update_alerts(cs, &state, &mut effects).unwrap();
    c.alerts.current().clone()
}

#[test]
fn steering_without_cruise_calls_the_driver_when_the_model_stops() {
    use openpilot_cereal::log_capnp::selfdrive_state::AlertStatus;
    for (frames, enabled, lat_active, timer, warn) in [
        (101, false, true, 0, true),
        (101, false, true, 150, true), // cruise was cancelled during a soft disable
        (15, false, true, 0, false),
        (38, false, true, 0, false),
        (100, false, true, 0, false),
        (101, true, true, 0, false), // cruise has its own soft disable
        (101, false, false, 0, false),
    ] {
        let bytes = model_stopped(frames, enabled, lat_active, timer);
        let message = capnp::serialize::read_message(&bytes[..], Default::default()).unwrap();
        let event = message.get_root::<log_capnp::event::Reader>().unwrap();
        let log_capnp::event::Which::SelfdriveState(ss) = event.which().unwrap() else {
            panic!("expected selfdriveState");
        };
        let ss = ss.unwrap();
        let kind = ss.get_alert_type().unwrap().to_str().unwrap();
        if warn {
            assert_eq!(kind, "commIssue/softDisable");
            assert_eq!(
                ss.get_alert_text1().unwrap().to_str().unwrap(),
                "TAKE CONTROL IMMEDIATELY"
            );
            assert_eq!(ss.get_alert_status().unwrap(), AlertStatus::Critical);
        } else {
            assert_eq!(kind, "");
        }
    }
}

#[test]
fn steering_without_cruise_calls_the_driver_when_nothing_holds_the_wheel() {
    for silent in ["carOutput", "carControl"] {
        let alert = stopped(silent, 11, false, true);
        assert_eq!(alert.alert_type, "commIssue/softDisable", "{silent}");
        for (frames, enabled, lat_active) in
            [(5, false, true), (11, true, true), (11, false, false)]
        {
            let alert = stopped(silent, frames, enabled, lat_active);
            assert_eq!(alert.alert_type, "", "{silent}");
        }
    }
}

#[test]
fn the_call_to_a_driver_whose_wheel_is_let_go_is_neither_hidden_nor_left_over() {
    use log_capnp::onroad_event::EventName;
    use openpilot_cereal::log_capnp::selfdrive_state::AlertStatus;
    type Scene = fn(&mut Controller, car_state::Builder<'_>);
    let scenes: [(Scene, &str); 7] = [
        // BRAKE! stays on the screen.
        (|c, _| c.events.add(EventName::Fcw, false), "fcw/permanent"),
        (
            |c, mut cs| {
                c.events.add(EventName::Fcw, false);
                cs.set_can_valid(false);
            },
            "fcw/permanent",
        ),
        (
            |_, mut cs| cs.set_can_valid(false),
            "canError/immediateDisable",
        ),
        (
            |_, mut cs| cs.set_can_timeout(true),
            "canBusMissing/immediateDisable",
        ),
        // The driver has just ended a cruise that was in its soft disable.
        (
            |c, _| c.state_machine.soft_disable_timer = 250,
            "commIssue/softDisable",
        ),
        (|_, mut cs| cs.set_standstill(true), ""),
        (|_, mut cs| cs.set_lat_enabled(false), ""),
    ];
    for silent in ["carOutput", "carControl"] {
        for (scene, kind) in scenes {
            let alert = stopped_in(silent, 11, false, true, scene);
            assert_eq!(alert.alert_type, kind, "{silent}");
            assert!(kind.is_empty() || alert.alert_status == AlertStatus::Critical);
        }
    }
}
