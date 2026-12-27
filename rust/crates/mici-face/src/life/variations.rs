//! Drive the real director, slot timer, variation selector and rig at device cadence.
use crate::{
    rig::F,
    scene::Scene,
    signals::{Gear, SeatGaze, Signals},
    targets::{p, targets, DAY},
    variation::{Kind, Variation},
    FacePlayer,
};

const DT: f64 = 0.05;

fn drive(seed: u32) -> Signals {
    Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        enabled: true,
        engageable: true,
        lat_active: true,
        long_active: true,
        gear: Gear::Drive,
        v_ego: 20.,
        v_cruise: 80.,
        set_kph: 80.,
        started_time: f64::from(seed) + 0.5,
        local_hour: Some(12),
        face_detected: true,
        ..Signals::NEUTRAL
    }
}

fn sample(kind: Kind, seed: u32, i: i32) -> Signals {
    let mut s = drive(seed);
    match kind {
        Kind::Lead => {
            s.lead = true;
            s.radar_frame = Some(i.into());
            s.lead_d = 32.;
        }
        Kind::Greeting | Kind::Ready => {
            s.enabled = false;
            s.lat_active = false;
            s.long_active = false;
            if kind == Kind::Greeting {
                s.started = i >= 0;
                s.standstill = true;
                s.v_ego = 0.;
            }
        }
        Kind::Stop | Kind::Hold | Kind::Doze | Kind::Go => {
            s.brake_hold = kind == Kind::Hold;
            s.standstill = kind != Kind::Go || i < 0;
            s.v_ego = if s.standstill {
                0.
            } else {
                0.3 + 0.075 * i as f32
            };
        }
        Kind::Gaze => {
            s.dm_gaze_fresh = true;
            s.dm_driver_gaze = SeatGaze {
                face_prob: 0.95,
                yaw: if i < 0 { 0.9 } else { 0. },
                pitch: 0.,
                pitch_std: 0.05,
                yaw_std: 0.05,
            };
        }
        Kind::Cruise => {}
    }
    s
}

fn warmed(kind: Kind, seed: u32) -> FacePlayer {
    let mut player = FacePlayer::new();
    for i in -90..0 {
        player.step(DT, &sample(kind, seed, i));
    }
    // A normal stop becomes sleep after 20 s. Simulate arriving with one second
    // left on the shared clock, without overriding the choice or the animation.
    if matches!(
        kind,
        Kind::Cruise | Kind::Lead | Kind::Stop | Kind::Hold | Kind::Ready
    ) {
        player.rig.life.gesture_wait = 1.;
    }
    player
}

#[test]
fn every_script_plays_and_releases_the_pose() {
    for kind in [
        Kind::Cruise,
        Kind::Lead,
        Kind::Stop,
        Kind::Hold,
        Kind::Doze,
        Kind::Go,
        Kind::Greeting,
        Kind::Gaze,
        Kind::Ready,
    ] {
        let mut seen = vec![false; kind.picks().len()];
        for seed in 1..=400 {
            let mut player = warmed(kind, seed);
            let mut active = None;
            let mut changed = false;
            let mut returned = 0;
            for i in 0..800 {
                let out = player.step(DT, &sample(kind, seed, i));
                let actual = &player.rig.targets;
                let plain = targets(&out, &DAY);
                let different = actual.face != plain.face
                    || actual.props != plain.props
                    || actual.blink_scale != plain.blink_scale
                    || actual.sleep != plain.sleep;
                if let Some(pick) = actual.variation {
                    assert_eq!(Kind::classify(actual, &out), Some(kind), "{kind:?} {i}");
                    assert_eq!(*active.get_or_insert(pick), pick);
                    changed |= different;
                    assert_eq!(actual.face[F::Nm as usize], plain.face[F::Nm as usize]);
                    assert_eq!(actual.props[p::SPD], plain.props[p::SPD]);
                } else if let Some(pick) = active {
                    assert!(!different, "{kind:?} {pick:?} at {i}");
                    assert_eq!(changed, pick != Variation::Current, "{kind:?} {pick:?}");
                    returned += 1;
                    if returned == 20 {
                        for key in [F::LnR, F::LbL, F::Star] {
                            assert!(player.rig.v(key).abs() < 0.01, "{kind:?} {pick:?} {key:?}");
                        }
                        seen[pick as usize] = true;
                        break;
                    }
                }
            }
            assert_eq!(returned, 20, "{kind:?} seed {seed} {active:?}");
            if seen.iter().all(|s| *s) {
                break;
            }
        }
        assert!(seen.iter().all(|s| *s), "{kind:?} {seen:?}");
    }
}

#[test]
fn one_clock_for_thirty_minutes_driving_and_five_minutes_stopped() {
    for (stopped, seconds) in [(false, 1800), (true, 300)] {
        let mut player = FacePlayer::new();
        let kind = if stopped { Kind::Doze } else { Kind::Cruise };
        let mut starts = Vec::new();
        let mut last = None;
        for i in 0..seconds * 20 {
            let out = player.step(DT, &sample(kind, 42, i));
            let pose = &player.rig.targets;
            if stopped && out.overlays.stopped_secs < 36. {
                continue;
            }
            if !stopped && out.scene != Scene::Cruise {
                continue;
            }
            if let Some(pick) = pose.variation {
                if last.is_none() {
                    starts.push((i, pick));
                }
                if stopped {
                    assert_eq!(pose.sleep.unwrap().closure, 1.);
                    assert!(pose.zzz_age.is_some());
                }
            }
            last = pose.variation;
        }
        assert!(starts.len() >= if stopped { 4 } else { 28 });
        let mut gaps = Vec::new();
        for pair in starts.windows(2) {
            let gap = f64::from(pair[1].0 - pair[0].0) * DT;
            assert!((25.0..=65.0).contains(&gap), "{pair:?}");
            assert_ne!(pair[0].1, pair[1].1);
            gaps.push(gap);
        }
        eprintln!(
            "{kind:?}: {} starts, {:.2}–{:.2}s",
            starts.len(),
            gaps.iter().copied().fold(f64::INFINITY, f64::min),
            gaps.iter().copied().fold(0., f64::max)
        );
    }
}

#[test]
fn warning_or_lane_takes_the_first_frame() {
    for (kind, at) in [
        (Kind::Greeting, 23),
        (Kind::Go, 6),
        (Kind::Gaze, 41),
        (Kind::Doze, 420),
        (Kind::Cruise, 56),
    ] {
        for takeover in [Scene::Fcw, Scene::Takeover, Scene::Lane] {
            // A lane change can only take the moving calm face.
            if takeover == Scene::Lane && kind != Kind::Cruise {
                continue;
            }
            let (mut player, seed) = (1..=64)
                .find_map(|seed| {
                    let mut player = warmed(kind, seed);
                    for i in 0..=at {
                        player.step(DT, &sample(kind, seed, i));
                    }
                    (player.rig.targets.variation == Some(Variation::B)).then_some((player, seed))
                })
                .expect("seed playing B");
            match kind {
                Kind::Greeting => assert!(player.rig.v(F::LnR) > 0.8),
                Kind::Gaze => assert!(player.rig.prop(p::BLUSH) > 0.2),
                Kind::Cruise => assert!(player.rig.v(F::Rot).abs() > 0.05),
                Kind::Doze => assert!(player.rig.targets.sleep.unwrap().closure > 0.3),
                Kind::Go => assert!(
                    player.rig.targets.blink_scale < 1.
                        || player.rig.targets.face[F::Eh as usize] > 90.
                ),
                _ => unreachable!(),
            }
            let s = Signals {
                fcw: takeover == Scene::Fcw,
                critical: takeover == Scene::Takeover,
                lane_change: takeover == Scene::Lane,
                right_blinker: takeover == Scene::Lane,
                ..sample(kind, seed, at + 1)
            };
            for _ in 0..5 {
                let out = player.step(DT, &s);
                assert_eq!(out.scene, takeover, "{kind:?}");
                let rig = &player.rig;
                assert_eq!(rig.targets.variation, None);
                assert_eq!(rig.targets.blink_scale, 1.);
                assert!(rig.targets.sleep.is_none());
                assert_eq!(rig.targets.face, targets(&out, &DAY).face);
                for k in [F::Rot, F::LbL, F::LnR, F::LidB, F::Star] {
                    assert_eq!(rig.v(k), 0., "{kind:?} {takeover:?} {k:?}");
                }
                assert_eq!(rig.prop(p::SPARK), 0.);
                assert_eq!(rig.prop(p::BLUSH), 0.);
            }
        }
    }
}

#[test]
fn switching_during_a_sleepy_nod_blends_from_the_displayed_pose() {
    let mut seen = [false; 4];
    for seed in 1..=64 {
        let mut player = warmed(Kind::Doze, seed);
        for i in 0..=414 {
            player.step(DT, &sample(Kind::Doze, seed, i));
        }
        let mut pose = player.rig.targets.sleep.unwrap();
        let pick = player.rig.targets.variation.unwrap();
        let s = Signals {
            enabled: false,
            lat_active: false,
            long_active: false,
            ..sample(Kind::Doze, seed, 415)
        };
        for _ in 0..7 {
            assert_eq!(player.step(DT, &s).scene, Scene::Disengage);
            let next = player.rig.targets.sleep.unwrap_or_default();
            assert!(
                next.pitch <= pose.pitch && pose.pitch - next.pitch < 0.4,
                "{pick:?}"
            );
            assert!(next.closure <= pose.closure && pose.closure - next.closure < 0.4);
            pose = next;
        }
        assert_eq!(pose.pitch, 0.);
        seen[pick as usize] = true;
        if seen == [true; 4] {
            break;
        }
    }
    assert_eq!(seen, [true; 4]);
}

#[test]
fn drive_fix_warning_cuts_wink_and_decorations() {
    for scene in [
        Scene::LaneBlocked,
        Scene::HardBrake,
        Scene::LeadBrake,
        Scene::Cutin,
        Scene::Ldw,
        Scene::Bsd,
        Scene::ParkProximity,
    ] {
        let mut player = FacePlayer::new();
        let mut out = player.step(0., &sample(Kind::Greeting, 1, 0));
        assert_eq!(out.scene, Scene::Greeting);
        out.t = 1.15;
        for i in 1..=12 {
            player.show_demo(f64::from(i) * DT, &out, Variation::B, out.t);
        }
        assert!(player.rig.v(F::LnR) > 0.8 && player.rig.prop(p::BLUSH) > 0.2);
        out.scene = scene;
        out.t = 0.;
        out.overlays.park_prox_level = 3;
        player.show(13. * DT, &out);
        assert_eq!(player.rig.prop(p::BLUSH), 0., "{scene:?}");
        assert_eq!(player.rig.prop(p::SPARK), 0.);
        assert_eq!(
            player.rig.v(F::LnR),
            player.rig.targets.face[F::LnR as usize]
        );
    }
}

#[test]
fn drive_fix_doze_release_at_zero_then_acceleration_wakes() {
    for (wait, speed) in [(1, 0.6), (6, 0.3)] {
        let mut player = warmed(Kind::Doze, 1);
        let mut s = sample(Kind::Doze, 1, 0);
        for _ in 0..750 {
            player.step(DT, &s);
        }
        s.standstill = false;
        for _ in 0..wait {
            player.step(DT, &s);
        }
        s.v_ego = speed;
        let out = player.step(DT, &s);
        assert_eq!(out.overlays.wake_age, Some(0.), "{speed} {:?}", out.scene);
    }
}

#[test]
fn drive_fix_lane_tracks_a_new_direction_without_a_gap() {
    let mut player = warmed(Kind::Cruise, 1);
    let mut s = Signals {
        lane_change: true,
        right_blinker: true,
        ..drive(1)
    };
    assert_eq!(player.step(DT, &s).overlays.lane_side, 1);
    s.right_blinker = false;
    s.left_blinker = true;
    let out = player.step(DT, &s);
    assert_eq!(out.scene, Scene::Lane);
    assert_eq!(player.rig.targets.chev_side, -1);
    assert_eq!(out.overlays.lane_side, -1);
    assert!(player.rig.targets.face[F::Gx as usize] < 0.);
    s.left_blinker = false;
    assert_eq!(player.step(DT, &s).overlays.lane_side, -1);
}

#[test]
fn drive_fix_greeting_follows_the_time_of_day_duration() {
    for hour in [22, 7, 18, 12] {
        let mut player = FacePlayer::new();
        let mut out = player.step(
            0.,
            &Signals {
                local_hour: Some(hour),
                ..sample(Kind::Greeting, 1, 0)
            },
        );
        assert_eq!(out.scene, Scene::Greeting);
        out.t = out.overlays.greeting.duration() as f32 * 0.7;
        for pick in [Variation::A, Variation::B, Variation::C] {
            player.show_demo(DT, &out, pick, out.t);
            assert!(player.rig.targets.props[p::BLUSH] > 0., "{hour} {pick:?}");
        }
    }
}

#[test]
fn drive_fix_interval_has_no_clipped_upper_tail() {
    let mut life = super::Life::new();
    life.ensure_seed(12);
    let mut capped = 0;
    for _ in 0..2000 {
        life.gesture_wait = 0.;
        assert!(life.gesture_due(0.05, &super::LifeCue::default()));
        capped += usize::from(life.gesture_wait == 64.75);
        assert!((25.0..=64.75).contains(&life.gesture_wait));
    }
    assert!(capped < 2, "{capped} draws at the cap");
}

#[test]
fn drive_fix_morning_gestures_arrive_sooner() {
    let remaining = |hour, initial| {
        let mut life = super::Life::new();
        let cue = super::LifeCue {
            hour: Some(hour),
            started: true,
            calm: true,
            idle: true,
            scene: Scene::Cruise,
            seed: 42,
            ..Default::default()
        };
        life.ensure_seed(cue.seed);
        life.gesture_wait = initial;
        for _ in 0..200 {
            life.step(0.05, &cue, true);
        }
        life.gesture_wait
    };
    assert!((remaining(12, 45.) - remaining(8, 45.) - 2.0).abs() < 0.01);
    assert_eq!(remaining(8, 25.), remaining(12, 25.));
}

#[test]
fn drive_fix_stall_crossing_sleep_entry_selects_once() {
    let mut player = FacePlayer::new();
    let s = sample(Kind::Doze, 1, 0);
    for i in 0..400 {
        player.step_at(f64::from(i) * DT, &s);
    }
    let out = player.step_at(20.4, &s);
    assert!(out.overlays.stopped_secs >= 20.35);
    let pick = player.rig.targets.variation.expect("new doze after stall");
    player.step(DT, &s);
    assert_eq!(player.rig.targets.variation, Some(pick));
}

#[test]
fn drive_fix_interrupted_greeting_does_not_return_after_hazard() {
    for (before, hidden) in [(1, 8), (20, 1)] {
        let mut player = warmed(Kind::Greeting, 1);
        let s = sample(Kind::Greeting, 1, 0);
        for _ in 0..before {
            assert_eq!(player.step(DT, &s).scene, Scene::Greeting);
        }
        let hazard = Signals {
            left_blinker: true,
            right_blinker: true,
            ..s
        };
        for _ in 0..hidden {
            assert_ne!(player.step(DT, &hazard).scene, Scene::Greeting);
        }
        for _ in 0..30 {
            assert_ne!(player.step(DT, &s).scene, Scene::Greeting);
        }
    }
}
