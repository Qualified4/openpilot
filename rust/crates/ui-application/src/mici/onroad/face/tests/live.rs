//! The driving mode's whole way in: capnp bytes over msgq, the UI's own SubMaster services, `UiState`,
//! `Signals::read`, then the eye colour. Nothing here sets a `Signals` field.
use super::super::{
    director::Director,
    signals::{read, Source},
    targets::{targets, DAY},
};
use crate::{
    params::Read,
    state::{
        messages::{Clock, SERVICES},
        Input, UiState,
    },
    Error,
};
use capnp::message::Builder;
use openpilot_cereal::{
    car_capnp::car_state::GearShifter,
    log_capnp::{event, panda_state::PandaType, selfdrive_state::OpenpilotState},
};
use openpilot_messaging::runtime::{PubMaster, SubMaster};
use std::{
    process::Command,
    time::{Duration, Instant},
};

const MODULE: &str = "mici::onroad::face::tests::live";
const CHILD: &str = "FACE_LIVE_CHILD";

struct NoParams;
impl Read for NoParams {
    fn bytes(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        Ok((key != "CarParamsPersistent").then(|| b"0".to_vec()))
    }
}

fn message(valid: bool, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    message_at(0, valid, fill)
}

fn message_at(mono_ns: u64, valid: bool, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = Builder::new_default();
    let mut root: event::Builder<'_> = message.init_root();
    root.set_valid(valid);
    root.set_log_mono_time(mono_ns);
    fill(root);
    capnp::serialize::write_message_to_words(&message)
}

/// An engaged car steering itself on an open road.
fn engaged() -> Vec<(&'static str, Vec<u8>)> {
    vec![
        (
            "deviceState",
            message(true, |e| e.init_device_state().set_started(true)),
        ),
        (
            "pandaStates",
            message(true, |e| {
                let mut panda = e.init_panda_states(1).get(0);
                panda.set_panda_type(PandaType::RedPanda);
                panda.set_ignition_line(true);
            }),
        ),
        (
            "carState",
            message(true, |e| {
                let mut car = e.init_car_state();
                car.set_gear_shifter(GearShifter::Drive);
                car.set_can_valid(true);
                car.set_v_ego(20.0);
                car.set_v_cruise(80.0);
                car.set_v_cruise_cluster(80.0);
            }),
        ),
        (
            "selfdriveState",
            message(true, |e| {
                let mut state = e.init_selfdrive_state();
                state.set_enabled(true);
                state.set_active(true);
                state.set_state(OpenpilotState::Enabled);
            }),
        ),
        (
            "carControl",
            message(true, |e| {
                let mut control = e.init_car_control();
                control.set_enabled(true);
                control.set_lat_active(true);
                control.set_long_active(true);
            }),
        ),
        (
            "driverMonitoringState",
            message(true, |e| {
                e.init_driver_monitoring_state()
                    .init_vision_policy_state()
                    .set_face_detected(true);
            }),
        ),
    ]
}

fn plan(mode: i32, valid: bool) -> Vec<u8> {
    message(valid, |e| {
        e.init_longitudinal_plan().set_my_driving_mode(mode)
    })
}

#[test]
fn only_the_matching_steering_limit_prompt_yields_to_the_yoke() {
    use super::{super::signals::prompt, FaceView, Raster, Rect, Scene};
    use openpilot_cereal::{
        car_capnp::car_control::h_u_d_control::VisualAlert,
        log_capnp::selfdrive_state::{AlertSize, AlertStatus},
    };
    use openpilot_messaging::state::State;

    let mut state = State::new(&SERVICES, Default::default()).unwrap();
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).unwrap();
    ui.started = true;
    let mut face = FaceView::new();
    let (director, mut now) = super::settled();
    face.player.director = director;
    let rect = Rect {
        width: 536.,
        height: 240.,
        ..Rect::default()
    };
    let mut draw = Raster::new(536, 240);
    let mut base: Vec<_> = engaged().into_iter().map(|(_, bytes)| bytes).collect();
    base.push(message(true, |e| {
        use openpilot_cereal::log_capnp::onroad_event::EventName;
        e.init_onroad_events(1)
            .get(0)
            .set_name(EventName::SteerSaturated);
    }));
    state.update(now, &base).unwrap();
    for (kind, takeover, hidden) in [
        ("steerSaturated/warning", false, true),
        ("resumeRequired/warning", false, false),
        ("locationdTemporaryError/softDisable", true, false),
    ] {
        let alert = message(true, |e| {
            let mut ss = e.init_selfdrive_state();
            ss.set_enabled(true);
            ss.set_alert_type(kind);
            ss.set_alert_text1("title");
            ss.set_alert_text2("reason");
            if takeover {
                ss.set_alert_status(AlertStatus::Normal);
                ss.set_alert_size(AlertSize::Full);
                ss.set_alert_hud_visual(VisualAlert::SteerRequired);
            } else {
                ss.set_alert_status(AlertStatus::UserPrompt);
                ss.set_alert_size(AlertSize::Mid);
            }
        });
        now += super::DT;
        state.update(now, &[alert]).unwrap();
        draw.texts.clear();
        face.render_live(&ui, &state, rect, now, &mut draw).unwrap();
        assert_eq!(face.output.unwrap().scene, Scene::SteerSat);
        for text in ["title", "reason"] {
            assert_eq!(draw.texts.iter().any(|s| s == text), !hidden, "{kind}");
        }
        let lines = ("title", "reason");
        assert_eq!(
            prompt(&ui, &state, true),
            (!hidden).then_some(lines),
            "{kind}"
        );
        assert_eq!(prompt(&ui, &state, false), Some(lines), "{kind}");
    }
}

#[test]
fn face_shows_soft_disable_text_until_critical_or_clear() {
    use super::{FaceView, Raster, Rect, Scene};
    use openpilot_cereal::{
        car_capnp::car_control::h_u_d_control::{AudibleAlert, VisualAlert},
        log_capnp::selfdrive_state::{AlertSize, AlertStatus},
    };
    use openpilot_messaging::state::State;

    const TITLE: &str = "즉시 수동 조작하세요";
    const REASON: &str = "locationd 일시적 오류";
    struct FaceParams;
    impl Read for FaceParams {
        fn bytes(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
            match key {
                "ShowMiciFace" => Ok(Some(b"1".to_vec())),
                _ => NoParams.bytes(key),
            }
        }
    }
    let mut state = State::new(&SERVICES, Default::default()).unwrap();
    let mut ui = UiState::new(&FaceParams, 0.0, Default::default()).unwrap();
    assert!(ui.slow.show_mici_face);
    ui.started = true;
    let mut face = FaceView::new();
    let (director, mut now) = super::settled();
    face.player.director = director;
    let rect = Rect {
        width: 536.,
        height: 240.,
        ..Rect::default()
    };
    let mut draw = Raster::new(536, 240);
    let base: Vec<_> = engaged().into_iter().map(|(_, bytes)| bytes).collect();
    state.update(now, &base).unwrap();
    let mut frame = |status, size, steer_required, visible| {
        now += super::DT;
        let alert = message(true, |e| {
            let mut ss = e.init_selfdrive_state();
            ss.set_enabled(true);
            ss.set_alert_status(status);
            ss.set_alert_size(size);
            ss.set_alert_type("locationdTemporaryError/softDisable");
            ss.set_alert_text1(TITLE);
            ss.set_alert_text2(REASON);
            if steer_required {
                ss.set_alert_hud_visual(VisualAlert::SteerRequired);
                ss.set_alert_sound(AudibleAlert::WarningSoft);
            }
        });
        state.update(now, &[alert]).unwrap();
        draw.texts.clear();
        face.render_live(&ui, &state, rect, now, &mut draw).unwrap();
        for text in [TITLE, REASON] {
            assert_eq!(
                draw.texts.iter().any(|s| s == text),
                visible,
                "{status:?} {size:?} {text}"
            );
        }
        face.output.unwrap().scene
    };
    assert_eq!(
        frame(AlertStatus::Normal, AlertSize::None, false, false),
        Scene::Cruise
    );
    frame(AlertStatus::UserPrompt, AlertSize::Full, true, true);
    assert_eq!(
        frame(AlertStatus::Critical, AlertSize::Full, true, false),
        Scene::Takeover
    );
    frame(AlertStatus::UserPrompt, AlertSize::Mid, false, true);
    frame(AlertStatus::Normal, AlertSize::Small, false, false);
    frame(AlertStatus::Normal, AlertSize::Full, true, true);
    frame(AlertStatus::Normal, AlertSize::Full, false, false);
    frame(AlertStatus::UserPrompt, AlertSize::None, false, false);
}

fn receive_modes() {
    let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
    let base = engaged();
    let mut names: Vec<_> = base.iter().map(|(name, _)| *name).collect();
    names.push("longitudinalPlan");
    let mut publisher = PubMaster::isolated(&names).expect("publish");
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui state");
    let mut lights = Default::default();
    let mut director = Director::new();
    let mut now = 0.0;
    let mut frame = |plan: Option<Vec<u8>>| {
        for (name, bytes) in &base {
            publisher.send(name, bytes).expect("send");
        }
        if let Some(bytes) = plan {
            publisher.send("longitudinalPlan", &bytes).expect("send");
        }
        sub.update(Duration::from_millis(100)).expect("receive");
        now += super::DT;
        let input = Input::from_messages(&sub.state, Clock { now, fps: 20 }).expect("input");
        ui.update(&input, &NoParams, Default::default())
            .expect("ui update");
        let signals = read(&ui, &sub.state, &mut lights);
        // a reader joins each queue at its newest position, so the very first messages may be missed
        assert!(now < 1.0 || (signals.started && signals.enabled && signals.lat_active));
        let out = director.step(now, signals);
        (
            out.scene,
            targets(&out, &DAY).colors[super::super::targets::EYE],
        )
    };

    // past the wake, gear and engage reactions
    for _ in 0..120 {
        frame(Some(plan(3, true)));
    }
    for (mode, colour) in [
        (3, DAY.eye_on),
        (2, DAY.eye_safe),
        (4, DAY.eye_high),
        (1, DAY.eye_eco),
    ] {
        // the first frame that receives the mode already aims at its colour
        for _ in 0..5 {
            let (scene, eye) = frame(Some(plan(mode, true)));
            println!("myDrivingMode={mode} scene={scene:?} eye={eye:?}");
            assert_eq!(scene, super::Scene::Cruise, "mode {mode}");
            assert_eq!(eye, colour, "mode {mode}");
        }
    }
    // an invalid plan still carries the setting; a silent planner falls back to the default
    assert_eq!(frame(Some(plan(4, false))).1, DAY.eye_high);
    std::thread::sleep(Duration::from_millis(600));
    assert_eq!(frame(None).1, DAY.eye_on);
}

/// `carState`, `carrotMan` and `livePose` over msgq until the face bounces.
fn receive_bump() {
    let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
    let mut base = engaged();
    base.retain(|(name, _)| *name != "carState");
    let mut names: Vec<_> = base.iter().map(|(name, _)| *name).collect();
    names.extend(["carState", "carrotMan", "livePose"]);
    let mut publisher = PubMaster::isolated(&names).expect("publish");
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui state");
    let mut lights = Default::default();
    let mut director = Director::new();
    let (mut now, mut mono) = (1.0, 1_000_000_000_u64);
    let mut frame = |acc_z: f32, gyro_y: f32, event_valid: bool, fields_valid: bool| {
        mono += 50_000_000;
        for (name, bytes) in &base {
            publisher.send(name, bytes).expect("send");
        }
        let car = message_at(mono, true, |e| {
            let mut car = e.init_car_state();
            car.set_gear_shifter(GearShifter::Drive);
            car.set_can_valid(true);
            car.set_v_ego(8.0);
            car.set_speed_bump_distance(12.0);
        });
        publisher.send("carState", &car).expect("send");
        let man = message_at(mono, true, |e| {
            e.init_carrot_man().set_desired_source("hda_bump");
        });
        publisher.send("carrotMan", &man).expect("send");
        let pose = message_at(mono, event_valid, |e| {
            let mut pose = e.init_live_pose();
            let mut acceleration = pose.reborrow().init_acceleration_device();
            acceleration.set_z(acc_z);
            acceleration.set_valid(fields_valid);
            let mut angular_velocity = pose.init_angular_velocity_device();
            angular_velocity.set_y(gyro_y);
            angular_velocity.set_valid(fields_valid);
        });
        publisher.send("livePose", &pose).expect("send");
        sub.update(Duration::from_millis(100)).expect("receive");
        now += super::DT;
        let input = Input::from_messages(&sub.state, Clock { now, fps: 20 }).expect("input");
        ui.update(&input, &NoParams, Default::default())
            .expect("ui update");
        let signals = read(&ui, &sub.state, &mut lights);
        let jolt = director.step(now, signals).overlays.bump_jolt;
        (signals, jolt)
    };
    for _ in 0..40 {
        assert_eq!(frame(0.1, 0.01, true, true).1, None);
    }
    let (signals, _) = frame(0.1, 0.01, true, true);
    assert!(signals.bump_guided_ns.is_some() && signals.bump_distance == 12.0);
    let pose = signals.live_pose.expect("pose");
    assert_eq!((pose.acc_z, pose.gyro_y), (0.1, 0.01));
    for (acc_z, event_valid, fields_valid) in [
        (-2.0, false, true),
        (-2.0, true, false),
        (f32::NAN, true, true),
    ] {
        for _ in 0..3 {
            let (signals, jolt) = frame(acc_z, 0.2, event_valid, fields_valid);
            assert_eq!((signals.live_pose, jolt), (None, None));
        }
    }
    assert_eq!(frame(-1.4, 0.09, true, true).1, None);
    assert_eq!(frame(1.6, -0.12, true, true).1, Some(0.0));
}

#[test]
fn corrupt_live_pose_does_not_drop_the_ui_frame() {
    isolated("corrupt_live_pose_does_not_drop_the_ui_frame", || {
        let mut publisher =
            PubMaster::isolated(&["carState", "livePose", "carrotMan"]).expect("publish");
        let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
        let ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui");
        let mut lights = Default::default();
        for i in 1..=5 {
            let ns = i * 50_000_000;
            let car = message_at(ns, true, |e| e.init_car_state().set_v_ego(i as f32));
            let man = message_at(if i == 2 { 0 } else { ns }, true, |e| {
                e.init_carrot_man().set_desired_source("hda_bump");
            });
            let mut pose = message_at(ns, true, |e| {
                let mut pose = e.init_live_pose();
                pose.reborrow().init_acceleration_device().set_valid(true);
                pose.init_angular_velocity_device().set_valid(true);
            });
            match i {
                2 => pose.truncate(3),
                3 => pose.truncate(pose.len() - 8),
                4 => pose.clone_from(&car),
                _ => (),
            }
            publisher.send("livePose", &pose).expect("pose");
            publisher.send("carState", &car).expect("car");
            publisher.send("carrotMan", &man).expect("man");
            sub.update_with_optional(Duration::from_millis(100), &["livePose"])
                .expect("frame");
            Input::from_messages(
                &sub.state,
                Clock {
                    now: ns as f64 / 1e9,
                    fps: 20,
                },
            )
            .expect("input");
            let signals = read(&ui, &sub.state, &mut lights);
            assert_eq!(signals.v_ego, i as f32);
            assert_eq!(signals.source == Source::Bump, i != 2);
            assert_eq!(signals.bump_guided_ns, (i != 2).then_some(ns));
            let valid = i == 1 || i == 5;
            assert_eq!(sub.state.topic("livePose").unwrap().valid, valid);
            assert_eq!(
                signals.live_pose.map(|pose| pose.mono_ns),
                valid.then_some(ns)
            );
        }
        publisher.send("carState", &[1, 2, 3]).expect("bad car");
        assert!(sub
            .update_with_optional(Duration::from_millis(100), &["livePose"])
            .is_err());
    });
}

#[test]
fn hda_school_zone_reaches_the_badge_and_worried_face() {
    isolated("hda_school_zone_reaches_the_badge_and_worried_face", || {
        use super::{p, Scene, F};
        let mut base = engaged();
        base.retain(|(name, _)| *name != "carState");
        let mut names: Vec<_> = base.iter().map(|(name, _)| *name).collect();
        names.extend(["carState", "carrotMan"]);
        let mut publisher = PubMaster::isolated(&names).expect("publish");
        let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
        let mut ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui");
        let mut lights = Default::default();
        let (mut director, mut now) = super::settled();
        for school in [false, true, false] {
            for (name, bytes) in &base {
                publisher.send(name, bytes).unwrap();
            }
            let car = message(true, |e| {
                let mut car = e.init_car_state();
                car.set_gear_shifter(GearShifter::Drive);
                car.set_can_valid(true);
                car.set_v_ego(15.);
                car.set_v_cruise(80.);
                car.set_v_cruise_cluster(80.);
                car.set_speed_limit(30.);
                car.set_speed_limit_distance(50.);
                car.set_school_zone_active(school);
            });
            let man = message(true, |e| {
                let mut man = e.init_carrot_man();
                man.set_desired_source("hda");
                man.set_desired_speed(31);
            });
            publisher.send("carState", &car).unwrap();
            publisher.send("carrotMan", &man).unwrap();
            sub.update(Duration::from_millis(100)).unwrap();
            now += super::DT;
            let input = Input::from_messages(&sub.state, Clock { now, fps: 20 }).unwrap();
            ui.update(&input, &NoParams, Default::default()).unwrap();
            let s = read(&ui, &sub.state, &mut lights);
            let out = director.step(now, s);
            assert_eq!(out.scene, if school { Scene::School } else { Scene::Cam });
            let t = targets(&out, &DAY);
            assert_eq!(t.props[p::I_SCHOOL] > 0., school);
            assert_eq!(t.props[p::I_CAM] > 0., !school);
            assert_eq!((t.limit, t.val), (30, 31));
            if school {
                assert_eq!(t.face[F::LidT as usize], 0.22);
                assert_eq!(t.face[F::Tilt as usize], -0.15);
            }
        }
    });
}

#[test]
fn planner_driving_mode_reaches_the_eyes() {
    isolated("planner_driving_mode_reaches_the_eyes", receive_modes);
}

#[test]
fn a_bump_crossing_reaches_the_face() {
    isolated("a_bump_crossing_reaches_the_face", receive_bump);
}

/// msgq takes its namespace from the environment, so the exchange runs in a child test process.
fn isolated(test: &str, exchange: fn()) {
    if std::env::var_os(CHILD).is_some() {
        return exchange();
    }
    let prefix = format!("rust-probe-face-{}-{}", std::process::id(), test.len());
    let ipc = std::path::PathBuf::from(format!("/dev/shm/msgq_{prefix}"));
    std::fs::create_dir(&ipc).expect("ipc directory");
    let mut child = Command::new(std::env::current_exe().expect("test binary"))
        .args(["--exact", &format!("{MODULE}::{test}"), "--nocapture"])
        .env("OPENPILOT_PREFIX", &prefix)
        .env(CHILD, "1")
        .spawn()
        .expect("child");
    let started = Instant::now();
    let status = loop {
        if let Some(status) = child.try_wait().expect("wait") {
            break Some(status);
        }
        if started.elapsed() > Duration::from_secs(30) {
            child.kill().expect("kill");
            child.wait().expect("reap");
            break None;
        }
        std::thread::sleep(Duration::from_millis(10));
    };
    std::fs::remove_dir_all(&ipc).expect("cleanup");
    assert!(status.is_some_and(|s| s.success()), "child: {status:?}");
}
