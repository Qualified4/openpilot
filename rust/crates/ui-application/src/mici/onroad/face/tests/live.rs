//! The driving mode's whole way in: capnp bytes over msgq, the UI's own SubMaster services, `UiState`,
//! `Signals::read`, then the eye colour. Nothing here sets a `Signals` field.
use super::super::{
    director::Director,
    signals::Signals,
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

const NAME: &str = "mici::onroad::face::tests::live::planner_driving_mode_reaches_the_eyes";
const CHILD: &str = "FACE_LIVE_CHILD";

struct NoParams;
impl Read for NoParams {
    fn bytes(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        Ok((key != "CarParamsPersistent").then(|| b"0".to_vec()))
    }
}

fn message(valid: bool, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = Builder::new_default();
    let mut root: event::Builder<'_> = message.init_root();
    root.set_valid(valid);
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
        let signals = Signals::read(&ui, &sub.state, &mut lights);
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

/// msgq takes its namespace from the environment, so the exchange runs in a child test process.
#[test]
fn planner_driving_mode_reaches_the_eyes() {
    if std::env::var_os(CHILD).is_some() {
        return receive_modes();
    }
    let prefix = format!("rust-probe-face-{}", std::process::id());
    let ipc = std::path::PathBuf::from(format!("/dev/shm/msgq_{prefix}"));
    std::fs::create_dir(&ipc).expect("ipc directory");
    let mut child = Command::new(std::env::current_exe().expect("test binary"))
        .args(["--exact", NAME, "--nocapture"])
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
