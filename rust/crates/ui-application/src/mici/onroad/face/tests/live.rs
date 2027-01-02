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

#[test]
fn manual_steering_alerts_use_the_amber_yoke_and_respect_driver_monitoring() {
    use super::super::{
        scene::Scene,
        targets::{p, EYE, WHEEL},
    };
    use openpilot_cereal::{
        car_capnp::car_control::h_u_d_control::VisualAlert,
        log_capnp::{
            driver_monitoring_state::{AlertLevel, MonitoringPolicy},
            onroad_event::EventName,
            selfdrive_state::{AlertSize, AlertStatus},
        },
    };
    use openpilot_messaging::state::State;

    let mut state = State::new(&SERVICES, Default::default()).unwrap();
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).unwrap();
    let mut light = Default::default();
    ui.started = true;
    let (mut director, mut now) = super::settled();
    let base: Vec<_> = engaged().into_iter().map(|(_, bytes)| bytes).collect();
    state.update(now, &base).unwrap();
    let mut frame = |status, size, visual, kind: &str, level, saturated| {
        now += super::DT;
        let alert = message(true, |e| {
            let mut ss = e.init_selfdrive_state();
            ss.set_enabled(true);
            ss.set_alert_status(status);
            ss.set_alert_size(size);
            ss.set_alert_hud_visual(visual);
            ss.set_alert_type(kind);
        });
        let dm = message(true, |e| {
            let mut dm = e.init_driver_monitoring_state();
            dm.set_active_policy(MonitoringPolicy::Vision);
            dm.set_alert_level(level);
            dm.init_vision_policy_state().set_face_detected(true);
        });
        let events = message(true, |e| {
            let mut events = e.init_onroad_events(u32::from(saturated));
            if saturated {
                events.reborrow().get(0).set_name(EventName::SteerSaturated);
            }
        });
        state.update(now, &[alert, dm, events]).unwrap();
        let out = director.step(now, read(&ui, &state, &mut light, now));
        (out, targets(&out, &DAY))
    };

    let soft = "locationdTemporaryError/softDisable";
    let steer = VisualAlert::SteerRequired;
    for (status, size) in [
        (AlertStatus::UserPrompt, AlertSize::Mid),
        (AlertStatus::Normal, AlertSize::Full),
    ] {
        let (out, draw) = frame(status, size, steer, soft, AlertLevel::None, false);
        assert_eq!(out.scene, Scene::Hands);
        assert_eq!(out.signals.dm_level, 0);
        assert_eq!(draw.yoke_level, 2);
        assert_eq!(draw.colors[WHEEL], DAY.warn);
        assert!(draw.caption.as_str().is_empty());
    }
    let (out, draw) = frame(
        AlertStatus::Critical,
        AlertSize::Full,
        steer,
        soft,
        AlertLevel::None,
        false,
    );
    assert_eq!(out.scene, Scene::Takeover);
    assert_eq!(draw.colors[EYE], DAY.bad);
    assert_eq!(draw.props[p::MARK], 1.0);

    let prompt = AlertStatus::UserPrompt;
    let mid = AlertSize::Mid;
    let none = AlertLevel::None;
    let (_, clear) = frame(prompt, mid, VisualAlert::None, soft, none, false);
    assert_eq!(clear.yoke_level, 0);
    for kind in [
        "driverDistracted2/permanent",
        "driverUnresponsive2/permanent",
    ] {
        let (out, _) = frame(prompt, mid, steer, kind, none, false);
        assert!(!out.signals.steer_required);
    }
    for kind in ["driverDistracted2/permanent", soft] {
        let (out, draw) = frame(prompt, mid, steer, kind, AlertLevel::Two, false);
        assert_eq!(out.scene, Scene::Distracted);
        assert_eq!(draw.colors[EYE], DAY.bad);
        assert_eq!(draw.caption.as_str(), "전방 주시");
        assert_eq!(draw.yoke_level, 0);
    }
    let (out, draw) = frame(prompt, mid, steer, soft, none, true);
    assert_eq!(out.scene, Scene::SteerSat);
    assert_eq!(draw.props[p::I_CURVE], 1.0);
}

fn receive_bump() {
    let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
    let mut base = engaged();
    base.retain(|(name, _)| *name != "carState");
    let mut names: Vec<_> = base.iter().map(|(name, _)| *name).collect();
    names.extend(["carState", "carrotMan", "livePose"]);
    let mut publisher = PubMaster::isolated(&names).expect("publish");
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui state");
    let mut light = Default::default();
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
        let signals = read(&ui, &sub.state, &mut light, now);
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
        let mut light = Default::default();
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
            let signals = read(&ui, &sub.state, &mut light, ns as f64 / 1e9);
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
        let mut light = Default::default();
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
            let s = read(&ui, &sub.state, &mut light, now);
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
fn hda_section_updates_corner_quietly_while_camera_pops_big_number() {
    isolated("hda_section_updates_corner_quietly_while_camera_pops_big_number", || {
        use super::{Scene, F};
        let mut base = engaged();
        base.retain(|(name, _)| *name != "carState");
        let mut names: Vec<_> = base.iter().map(|(name, _)| *name).collect();
        names.extend(["carState", "carrotMan"]);
        let mut publisher = PubMaster::isolated(&names).expect("publish");
        let mut sub = SubMaster::isolated(&SERVICES, Default::default()).expect("subscribe");
        let mut ui = UiState::new(&NoParams, 0.0, Default::default()).expect("ui");
        let mut light = Default::default();
        let (mut director, mut now) = super::settled();
        let mut step = |distance: f32, source: &str, desired: i32, frames: usize| {
            let mut popped = false;
            let mut last_scene = Scene::Cruise;
            let mut last_corner = None;
            for _ in 0..frames {
                for (name, bytes) in &base {
                    publisher.send(name, bytes).unwrap();
                }
                let car = message(true, |e| {
                    let mut car = e.init_car_state();
                    car.set_gear_shifter(GearShifter::Drive);
                    car.set_can_valid(true);
                    car.set_v_ego(28.);
                    car.set_v_cruise(130.);
                    car.set_v_cruise_cluster(130.);
                    car.set_speed_limit(100.);
                    car.set_speed_limit_distance(distance);
                    car.set_vehicle_navi_speed(100.);
                    car.set_vehicle_navi_section_active(true);
                });
                let man = message(true, |e| {
                    let mut man = e.init_carrot_man();
                    man.set_desired_source(source);
                    man.set_desired_speed(desired);
                    man.set_vehicle_navi_speed(105);
                });
                publisher.send("carState", &car).unwrap();
                publisher.send("carrotMan", &man).unwrap();
                sub.update(Duration::from_millis(100)).unwrap();
                now += super::DT;
                let input = Input::from_messages(&sub.state, Clock { now, fps: 20 }).unwrap();
                ui.update(&input, &NoParams, Default::default()).unwrap();
                let mut s = read(&ui, &sub.state, &mut light, now);
                s.local_hour = None;
                let out = director.step(now, s);
                let t = targets(&out, &DAY);
                popped |= t.face[F::Nm as usize] >= 0.5 || out.scene == Scene::Speedup;
                last_scene = out.scene;
                last_corner = t.corner_target;
            }
            (popped, last_scene, last_corner)
        };
        // Settle past startup Wake/Greeting inside the section before checking target steps.
        let _ = step(1., "hda_section", 108, 120);
        // Both section floor (distance = 1 m) and distant camera point (distance = 200 m) with
        // desiredSource == "hda_section" update the corner target quietly without popping the centre.
        for (distance, target) in [(1., 108), (1., 105), (200., 103)] {
            let (popped, scene, corner) = step(distance, "hda_section", target, 25);
            assert!(!popped, "hda_section popped at dist={distance} target={target}");
            assert_eq!(scene, Scene::Cruise);
            assert_eq!(corner, Some(target));
        }
        // Switching to an active camera slowdown (desiredSource == "hda" with distance > 1 m)
        // still announces the big number in the centre.
        let (popped, scene, corner) = step(150., "hda", 84, 25);
        assert!(popped, "camera slowdown must pop the big number");
        assert!(matches!(scene, Scene::Cam | Scene::Speedup), "{scene:?}");
        assert_eq!(corner, Some(84));
    });
}

/// `longitudinalPlan` bytes in, the lit icon out: 0 off, 1 red, 2 green, with the scene.
#[test]
fn planner_light_stop_reaches_the_traffic_light_icon() {
    use super::super::{scene::Scene, signals::LightStop, targets::p};
    use openpilot_messaging::state::State;

    struct Frame {
        x: i32,
        tl: i32,
        v: f32,
        valid: bool,
        suspended: bool,
        soft: i16,
        gear: GearShifter,
        long: bool,
        enabled: bool,
        control_valid: bool,
    }
    const RED: Frame = Frame {
        x: 5,
        tl: 1,
        v: 0.,
        valid: true,
        suspended: false,
        soft: 0,
        gear: GearShifter::Drive,
        long: true,
        enabled: true,
        control_valid: true,
    };

    let drive = |frames: &[(Frame, u32)]| -> Vec<(u8, Scene)> {
        let mut state = State::new(&SERVICES, Default::default()).unwrap();
        let mut ui = UiState::new(&NoParams, 0.0, Default::default()).unwrap();
        ui.started = true;
        let mut light = LightStop::default();
        let (mut director, mut now) = super::settled();
        let mut seen = Vec::new();
        for (f, count) in frames {
            for _ in 0..*count {
                now += super::DT;
                let mut batch: Vec<_> = engaged()
                    .into_iter()
                    .filter(|(name, _)| {
                        !matches!(*name, "carState" | "carControl" | "selfdriveState")
                    })
                    .map(|(_, bytes)| bytes)
                    .collect();
                batch.push(message(f.control_valid, |e| {
                    let mut cc = e.init_car_control();
                    cc.set_enabled(f.enabled);
                    cc.set_lat_active(f.enabled);
                    cc.set_long_active(f.long);
                }));
                batch.push(message(true, |e| {
                    e.init_selfdrive_state().set_enabled(f.enabled)
                }));
                batch.push(message(true, |e| {
                    let mut car = e.init_car_state();
                    car.set_gear_shifter(f.gear);
                    car.set_can_valid(true);
                    car.set_v_ego(f.v);
                    car.set_standstill(f.v == 0.);
                    car.set_soft_hold_active(f.soft);
                }));
                batch.push(message(f.valid, |e| {
                    let mut plan = e.init_longitudinal_plan();
                    plan.set_x_state(f.x);
                    plan.set_traffic_state(f.tl);
                    plan.set_signal_detection_suspended(f.suspended);
                }));
                state.update(now, &batch).unwrap();
                let out = director.step(now, read(&ui, &state, &mut light, now));
                let t = targets(&out, &DAY);
                let lit = match (t.props[p::I_LIGHT] > 0., t.light_green) {
                    (false, _) => 0,
                    (true, green) => 1 + u8::from(green),
                };
                seen.push((lit, out.scene));
            }
        }
        seen
    };
    let last = |frames: &[(Frame, u32)]| drive(frames).last().unwrap().0;

    const GREEN: Frame = Frame { x: 2, tl: 2, ..RED };

    for blocked in [
        Frame {
            gear: GearShifter::Park,
            ..RED
        },
        Frame {
            gear: GearShifter::Neutral,
            ..RED
        },
        Frame {
            gear: GearShifter::Reverse,
            ..RED
        },
        Frame {
            enabled: false,
            long: false,
            ..RED
        },
        Frame { long: false, ..RED },
        Frame {
            control_valid: false,
            ..RED
        },
        Frame {
            suspended: true,
            ..RED
        },
        Frame { soft: 1, ..RED },
    ] {
        let seen = drive(&[(RED, 20), (blocked, 1), (GREEN, 1)]);
        assert_eq!(seen[19].0, 1);
        assert!(seen[20..]
            .iter()
            .all(|&(lit, scene)| lit == 0 && scene != Scene::TrafficLight));
    }
    assert_eq!(
        last(&[
            (RED, 20),
            (
                Frame {
                    long: false,
                    ..GREEN
                },
                1
            )
        ]),
        2
    );
    assert_eq!(last(&[(Frame { long: false, ..RED }, 20), (GREEN, 1)]), 0);

    // cruise, braking for the light, stop, a one-frame gap in the model's reading, green, departure
    let seen = drive(&[
        (
            Frame {
                x: 2,
                tl: 0,
                v: 15.,
                ..RED
            },
            20,
        ),
        (Frame { x: 3, v: 8., ..RED }, 40),
        (RED, 40),
        (Frame { tl: 0, ..RED }, 1),
        (RED, 20),
        (GREEN, 20),
        (Frame { v: 4., ..GREEN }, 60),
    ]);
    let lit: Vec<u8> = seen.iter().map(|f| f.0).collect();
    assert!(lit[..20].iter().all(|l| *l == 0), "{lit:?}");
    assert!(lit[20..121].iter().all(|l| *l == 1), "{lit:?}");
    // 2.5 s from the change, across the departure
    assert!(lit[121..170].iter().all(|l| *l == 2), "{lit:?}");
    assert!(lit[173..].iter().all(|l| *l == 0), "{lit:?}");
    // the approach keeps its driving face, the standing car waits with the light
    assert!(seen[20..60].iter().all(|f| f.1 != Scene::TrafficLight));
    assert!(seen[65..121].iter().all(|f| f.1 == Scene::TrafficLight));

    // green while still braking, then a new red at once
    let seen = drive(&[
        (Frame { x: 3, v: 8., ..RED }, 20),
        (Frame { v: 8., ..GREEN }, 30),
        (Frame { x: 3, v: 8., ..RED }, 5),
        (Frame { v: 8., ..GREEN }, 60),
    ]);
    let lit: Vec<u8> = seen.iter().map(|f| f.0).collect();
    assert!(lit[..20].iter().all(|l| *l == 1), "{lit:?}");
    assert!(lit[20..50].iter().all(|l| *l == 2), "{lit:?}");
    assert!(lit[50..55].iter().all(|l| *l == 1), "{lit:?}");
    assert!(lit[55..104].iter().all(|l| *l == 2), "{lit:?}");
    assert!(lit[107..].iter().all(|l| *l == 0), "{lit:?}");

    // braking and stopping behind a car, then following it away: never a light
    let seen = drive(&[
        (Frame { x: 0, v: 8., ..RED }, 40),
        (Frame { x: 0, ..RED }, 40),
        (Frame { x: 0, tl: 2, ..RED }, 10),
        (
            Frame {
                x: 0,
                tl: 2,
                v: 4.,
                ..RED
            },
            40,
        ),
    ]);
    assert!(seen.iter().all(|f| f.0 == 0), "{seen:?}");
    // braking without a stop for a light
    assert_eq!(last(&[(Frame { x: 2, v: 8., ..RED }, 40)]), 0);

    // green while the planner itself keeps standing (stop-only mode, turn signal)
    assert_eq!(last(&[(RED, 20), (Frame { tl: 2, ..RED }, 5)]), 2);
    // a car ahead: the same red guess, but the planner follows the car
    assert_eq!(last(&[(Frame { x: 0, ..RED }, 20)]), 0);
    assert_eq!(last(&[(RED, 20), (Frame { x: 0, ..RED }, 20)]), 0);
    // green without a light stop before it
    assert_eq!(last(&[(Frame { x: 2, tl: 2, ..RED }, 20)]), 0);
    // soft hold and a manual stop distance use the stopped state without a light
    assert_eq!(last(&[(Frame { soft: 2, ..RED }, 20)]), 0);
    assert_eq!(last(&[(Frame { tl: 0, ..RED }, 20)]), 0);
    // no trust in an invalid plan or while detection is suspended
    assert_eq!(
        last(&[
            (RED, 20),
            (
                Frame {
                    valid: false,
                    ..RED
                },
                20
            )
        ]),
        0
    );
    assert_eq!(
        last(&[
            (RED, 20),
            (
                Frame {
                    suspended: true,
                    ..RED
                },
                20
            )
        ]),
        0
    );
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

#[test]
fn hdp_plan_control_and_selection_must_all_be_current() {
    use openpilot_cereal::log_capnp::LongitudinalPersonality;
    use openpilot_messaging::state::State;
    let mut state = State::new(&SERVICES, Default::default()).unwrap();
    let mut ui = UiState::new(&NoParams, 0., Default::default()).unwrap();
    ui.started = true;
    let mut light = Default::default();
    let (mut director, now) = super::settled();
    let stamp = (now * 1e9).round() as u64;
    let base: Vec<_> = engaged().into_iter().map(|(_, b)| b).collect();
    state.update(now - 0.01, &base).unwrap();
    let ss = message_at(stamp, true, |e| {
        let mut s = e.init_selfdrive_state();
        s.set_enabled(true);
        s.set_active(true);
        s.set_hdp_enabled(true);
        s.set_personality(LongitudinalPersonality::Standard);
    });
    let cc = message_at(stamp, true, |e| {
        let mut c = e.init_car_control();
        c.set_enabled(true);
        c.set_long_active(true);
        c.set_lat_active(true);
        c.init_hud_control().set_hdp_active(true);
    });
    let plan = |valid, n, x| {
        message_at(stamp, valid, |e| {
            let mut p = e.init_longitudinal_plan();
            p.set_hdp_active(true);
            p.set_hdp_gap_level(n);
            p.set_gap_elastic(x);
        })
    };
    state.update(now, &[ss, cc, plan(true, 2, 0.75)]).unwrap();
    let s = read(&ui, &state, &mut light, now);
    assert_eq!((s.hdp_level, s.gap_elastic), (2, 0.75));
    assert_eq!(director.step(now, s).overlays.hdp, Some((2, 0.75)));
    let mut time = now;
    for (valid, n, x, expected) in [
        (true, 3, 0.9, (2, 0.)),
        (true, 2, f32::NAN, (2, 0.)),
        (false, 2, 1., (0, 0.)),
        (true, 2, 1.2, (2, 1.)),
    ] {
        time += 0.01;
        state.update(time, &[plan(valid, n, x)]).unwrap();
        let s = read(&ui, &state, &mut light, time);
        assert_eq!((s.hdp_level, s.gap_elastic), expected);
    }
    for t in [now - 0.001, now + 0.201] {
        assert_eq!(read(&ui, &state, &mut light, t).hdp_level, 0);
    }
}

#[test]
fn model_silence_calls_for_takeover_without_cruise() {
    use super::super::{
        scene::Scene,
        targets::{p, EYE},
    };
    use openpilot_cereal::log_capnp::selfdrive_state::{AlertSize, AlertStatus};
    use openpilot_messaging::state::State;

    let mut state = State::new(&SERVICES, Default::default()).unwrap();
    let mut ui = UiState::new(&NoParams, 0.0, Default::default()).unwrap();
    ui.started = true;
    let (mut director, now) = super::settled();
    let alert = message(true, |e| {
        let mut ss = e.init_selfdrive_state();
        ss.set_enabled(false);
        ss.set_alert_status(AlertStatus::Critical);
        ss.set_alert_size(AlertSize::Full);
        ss.set_alert_type("commIssue/softDisable");
        ss.set_alert_text1("TAKE CONTROL IMMEDIATELY");
    });
    let control = message(true, |e| e.init_car_control().set_lat_active(true));
    state.update(now, &[alert, control]).unwrap();
    let signals = read(&ui, &state, &mut Default::default(), now);
    assert!(signals.critical && !signals.enabled);
    let out = director.step(now, signals);
    assert_eq!(out.scene, Scene::Takeover);
    let draw = targets(&out, &DAY);
    assert_eq!(draw.colors[EYE], DAY.bad);
    assert_eq!(draw.props[p::MARK], 1.0);
}
