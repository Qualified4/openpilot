mod native;
mod raster;

use super::{
    director::{Badge, Corner, Director, Output, Overlays, React},
    on_tap,
    paint::{Painter, Pen, H, W},
    rig::{Rig, Spring, F},
    scene::Scene,
    signals::{Events, Gear, Signals, Source},
    targets::{p, targets, DAY},
    FaceView, Tap,
};
use openpilot_ui_framework::geometry::Rect;
use raster::Raster;

const DT: f64 = 0.05;

fn driving() -> Signals {
    Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        enabled: true,
        engageable: true,
        lat_active: true,
        long_active: true,
        gear: Gear::Drive,
        v_ego: 20.0,
        v_cruise: 80.0,
        face_detected: true,
        wifi: true,
        ..Signals::NEUTRAL
    }
}

/// Steps the director at 20 fps for `secs`, returning every output.
fn run(d: &mut Director, now: &mut f64, s: Signals, secs: f64) -> Vec<Output> {
    let mut out = Vec::new();
    let end = *now + secs;
    while *now < end - 1e-9 {
        *now += DT;
        out.push(d.step(*now, s));
    }
    out
}

/// A director already settled in plain cruising (wake / engage / D one-shots done).
fn settled() -> (Director, f64) {
    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, driving(), 6.0);
    (d, now)
}

fn last(v: &[Output]) -> Output {
    *v.last().expect("frames")
}

#[test]
fn engagement_four_combinations_plan_a() {
    for (lat, long, eye_on, corner) in [
        (true, true, true, Corner::Speed { slowing: false }),
        (true, false, true, Corner::Dash),
        (false, true, false, Corner::Speed { slowing: false }),
        (false, false, false, Corner::None),
    ] {
        let (mut d, mut now) = settled();
        let s = Signals {
            lat_active: lat,
            long_active: long,
            ..driving()
        };
        let o = last(&run(&mut d, &mut now, s, 1.0));
        assert_eq!(o.scene, Scene::Cruise, "lat={lat} long={long}");
        assert_eq!(o.overlays.eye_on, eye_on, "lat={lat} long={long}");
        assert_eq!(o.overlays.corner, corner, "lat={lat} long={long}");
        let tg = targets(&o, &DAY);
        assert_eq!(tg.colors[0], if lat { DAY.eye_on } else { DAY.eye });
        assert_eq!(tg.spd_dash, corner == Corner::Dash);
    }
    // disengaged: no corner number at all
    let (mut d, mut now) = settled();
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            enabled: false,
            lat_active: false,
            long_active: false,
            ..driving()
        },
        4.0,
    ));
    assert_eq!(o.overlays.corner, Corner::None);
}

#[test]
fn corner_speed_turns_amber_while_slowing_for_a_target() {
    let (mut d, mut now) = settled();
    let s = Signals {
        source: Source::Hda,
        desired_speed: 60.0,
        road_limit: 60,
        ..driving()
    };
    let o = last(&run(&mut d, &mut now, s, 1.0));
    assert_eq!(o.scene, Scene::Limit);
    assert_eq!(o.overlays.corner, Corner::Speed { slowing: true });
}

#[test]
fn priority_fcw_over_hard_brake_over_lead() {
    let lead = Signals {
        lead: true,
        lead_d: 10.0,
        lead_v: -3.0,
        ..driving()
    };
    let brake = Signals {
        a_ego: -3.0,
        ..driving()
    };
    let both = Signals {
        a_ego: -3.0,
        ..lead
    };
    let fcw = Signals { fcw: true, ..both };
    for (s, want) in [
        (lead, Scene::Lead),
        (brake, Scene::HardBrake),
        (both, Scene::LeadBrake),
        (fcw, Scene::Fcw),
    ] {
        let (mut d, mut now) = settled();
        let o = last(&run(&mut d, &mut now, s, 1.0));
        assert_eq!(o.scene, want);
    }
    // FCW event alone also counts, and beats a lead + braking overlap
    let (mut d, mut now) = settled();
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            events: Events(Events::FCW),
            ..both
        },
        1.0,
    ));
    assert_eq!(o.scene, Scene::Fcw);
}

#[test]
fn phew_only_after_fcw_or_aeb() {
    let (mut d, mut now) = settled();
    run(
        &mut d,
        &mut now,
        Signals {
            fcw: true,
            ..driving()
        },
        1.0,
    );
    let after = run(&mut d, &mut now, driving(), 2.5);
    let puff: Vec<_> = after
        .iter()
        .filter(|o| o.scene == Scene::Fcw && targets(o, &DAY).props[p::PUFF] > 0.0)
        .collect();
    assert!(
        puff.len() >= 25,
        "FCW release plays the 1.6 s breath, got {} frames",
        puff.len()
    );
    assert_eq!(last(&after).scene, Scene::Cruise);

    let (mut d, mut now) = settled();
    run(
        &mut d,
        &mut now,
        Signals {
            a_ego: -3.0,
            ..driving()
        },
        1.0,
    );
    let after = run(&mut d, &mut now, driving(), 2.5);
    assert!(
        after.iter().all(|o| targets(o, &DAY).props[p::PUFF] == 0.0),
        "hard braking alone has no 휴~"
    );
    assert!(
        after.iter().all(|o| o.scene != Scene::HardBrake),
        "braking ends on the release frame"
    );
    assert_eq!(last(&after).scene, Scene::Cruise);

    // FCW that turns into plain hard braking keeps the FCW face and breathes out only at the very end
    let (mut d, mut now) = settled();
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            fcw: true,
            a_ego: -3.0,
            ..driving()
        },
        1.0,
    ));
    assert_eq!(o.scene, Scene::Fcw);
}

#[test]
fn cluster_strict_thresholds_and_low_speed() {
    use super::director::Highlight::{Accel, Brake, None};
    for (previous, a, v, want) in [
        (None, 10., 80., None),
        (None, -10., 80., None),
        (None, 10.001, 0., Accel),
        (None, -10.001, 0., Brake),
        (Accel, 5.001, 0., Accel),
        (Accel, 5., 80., None),
        (Brake, -1.001, 1.001, Brake),
        (Brake, -1., 80., None),
        (Brake, -2., 1., None),
        (Brake, -11., 1., Brake),
        (Brake, 11., 30., Accel),
        (Accel, -11., 40., Brake),
    ] {
        assert_eq!(previous.next(a, v), want, "{previous:?} {a} {v}");
    }
}

#[test]
fn motion_edges_are_immediate_and_independent_of_engagement_colour() {
    let (mut d, mut now) = settled();
    let mut s = driving();
    s.lat_active = false;
    for (a, want) in [
        (1.8, Scene::Cruise),
        (2.8, Scene::HardAccel),
        (1.4, Scene::HardAccel),
        (1.38, Scene::Cruise),
        (-2.6, Scene::Cruise),
        (-2.8, Scene::HardBrake),
        (-0.3, Scene::HardBrake),
        (-0.27, Scene::Cruise),
    ] {
        now += DT;
        s.a_ego = a;
        assert_eq!(d.step(now, s).scene, want, "{a}");
    }
    s.a_ego = 3.;
    assert_eq!(d.step(now + DT, s).scene, Scene::HardAccel);
    s.car_fresh = false;
    assert_eq!(d.step(now + 2. * DT, s).scene, Scene::Cruise);
}

#[test]
fn collision_events_override_motion_and_lead() {
    let (mut d, now) = settled();
    let mut s = Signals {
        lead: true,
        lead_d: 8.,
        a_ego: -3.,
        ..driving()
    };
    assert_eq!(d.step(now + DT, s).scene, Scene::LeadBrake);
    s.fcw = true;
    assert_eq!(d.step(now + 2. * DT, s).scene, Scene::Fcw);
    s.events = Events(Events::AEB);
    assert_eq!(d.step(now + 3. * DT, s).scene, Scene::Aeb);
}

fn curve() -> Signals {
    Signals {
        source: Source::Vturn,
        vturn_speed: -65,
        desired_speed: 65.,
        set_kph: 80.,
        binding_cruise: Some(65.),
        ..driving()
    }
}

#[test]
fn curve_requires_a_binding_lower_target_and_can_precede_deceleration() {
    let c = curve();
    assert!(c.curve_braking());
    for s in [
        Signals { set_kph: 65., ..c },
        Signals { set_kph: 64., ..c },
        Signals { set_kph: 255., ..c },
        Signals {
            binding_cruise: None,
            ..c
        },
        Signals {
            binding_cruise: Some(55.),
            ..c
        },
        Signals {
            binding_cruise: Some(80.),
            ..c
        },
        Signals { v_ego: 17., ..c },
        Signals {
            standstill: true,
            ..c
        },
        Signals {
            long_active: false,
            ..c
        },
        Signals {
            car_fresh: false,
            ..c
        },
        Signals {
            vturn_speed: 0,
            ..c
        },
        Signals {
            vturn_speed: i32::MIN,
            ..c
        },
        Signals {
            source: Source::None,
            ..c
        },
    ] {
        assert!(!s.curve_braking(), "{s:?}");
    }
    assert!(Signals {
        cluster_ratio: 0.92,
        v_ego: 17.,
        ..c
    }
    .curve_braking());
}

#[test]
fn observation_must_be_single_fresh_and_confirmed() {
    use super::signals::confirmed_color;
    let red = crate::signal_display::Track {
        id: 1,
        bounds: [600., 200., 640., 210.],
        state: "red".into(),
        confirmed: true,
        held: false,
        age: 0.1,
    };
    let green = crate::signal_display::Track {
        id: 2,
        state: "green".into(),
        ..red.clone()
    };
    for c in [0, 2, 3, 255] {
        assert_eq!(confirmed_color(c, std::slice::from_ref(&red)), 0);
    }
    assert_eq!(confirmed_color(1, &[]), 0);
    assert_eq!(confirmed_color(1, std::slice::from_ref(&red)), 1);
    assert_eq!(confirmed_color(2, std::slice::from_ref(&green)), 2);
    assert_eq!(confirmed_color(1, &[red.clone(), green]), 0);
    use crate::signal_display::Track;
    for track in [
        Track {
            held: true,
            ..red.clone()
        },
        Track {
            confirmed: false,
            ..red.clone()
        },
        Track {
            age: 0.351,
            ..red.clone()
        },
        Track {
            age: f64::NAN,
            ..red
        },
    ] {
        assert_eq!(confirmed_color(1, &[track]), 0);
    }
}

#[test]
fn stopped_lead_allows_confirmed_lights_but_hold_wins() {
    let (mut d, mut now) = settled();
    let mut s = Signals {
        lead: true,
        lead_d: 5.,
        v_ego: 0.,
        standstill: true,
        ..driving()
    };
    for (color, want) in [
        (0, Scene::Stop),
        (1, Scene::TrafficLight),
        (2, Scene::TrafficLight),
        (3, Scene::Stop),
    ] {
        s.traffic = color;
        now += DT;
        let out = d.step(now, s);
        assert_eq!(out.scene, want);
        assert_eq!(targets(&out, &DAY).light_green, color == 2);
    }
    s.traffic = 2;
    s.brake_hold = true;
    assert_eq!(d.step(now + DT, s).scene, Scene::Hold);
}

fn frame(scene: Scene, signals: Signals, t: f32) -> Output {
    Output {
        scene,
        signals,
        t,
        overlays: Overlays::default(),
        speed_dir: 1,
    }
}

#[test]
fn exits_cannot_show_reversed_directions_colours_or_motion() {
    for (scene, prop) in [
        (Scene::Curve, p::I_CURVE),
        (Scene::Atc, p::I_TURN),
        (Scene::TrafficLight, p::I_LIGHT),
        (Scene::HardBrake, p::WIND),
        (Scene::HardAccel, p::WIND),
    ] {
        let mut r = Rig::new();
        let s = Signals {
            turn_dir: -1,
            traffic: 2,
            ..curve()
        };
        r.update(0., 0., targets(&frame(scene, s, 0.5), &DAY));
        assert!(r.prop(prop) > 0.);
        for i in 1..=20 {
            r.update(
                1. / 30.,
                i as f32 / 30.,
                targets(&frame(Scene::Cruise, driving(), 0.), &DAY),
            );
            assert_eq!(r.prop(prop), 0., "{scene:?} frame {i}");
        }
    }
}

#[test]
fn gear_debounce_ignores_passing_r_and_n() {
    let mut d = Director::new();
    let mut now = 0.0;
    let park = Signals {
        enabled: false,
        lat_active: false,
        long_active: false,
        gear: Gear::Park,
        v_ego: 0.0,
        standstill: true,
        ..driving()
    };
    run(&mut d, &mut now, park, 5.0);
    // measured P→D shift: R for 0.08 s, N for 0.1 s, then D
    let mut frames = run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Reverse,
            ..park
        },
        0.08,
    );
    frames.extend(run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Neutral,
            ..park
        },
        0.1,
    ));
    frames.extend(run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Drive,
            ..park
        },
        4.0,
    ));
    assert!(
        frames.iter().all(|o| o.scene != Scene::GearR),
        "passing R must not show reverse"
    );
    let mut d_entries = 0;
    let mut prev = Scene::Boot;
    for o in &frames {
        d_entries += usize::from(o.scene == Scene::GearD && prev != Scene::GearD);
        prev = o.scene;
    }
    assert_eq!(d_entries, 1, "D reacts exactly once");
    let first_d = frames
        .iter()
        .position(|o| o.scene == Scene::GearD)
        .expect("D");
    assert!(first_d as f64 * DT >= 0.18 + 0.3 - 0.06, "D waits 0.3 s");
    // R held: shows from 0.5 s on; N alone never shows anything
    let v = run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Reverse,
            ..park
        },
        0.45,
    );
    assert!(v.iter().all(|o| o.scene != Scene::GearR));
    let v = run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Reverse,
            ..park
        },
        0.2,
    );
    assert_eq!(last(&v).scene, Scene::GearR);
    let v = run(
        &mut d,
        &mut now,
        Signals {
            gear: Gear::Neutral,
            ..park
        },
        3.0,
    );
    assert!(
        v.iter().skip(1).all(|o| o.scene == Scene::GearR),
        "N keeps the last stable gear"
    );
    // R → P: the P one-shot fires once
    let v = run(&mut d, &mut now, park, 3.0);
    assert!(v.iter().any(|o| o.scene == Scene::GearP));
}

#[test]
fn vision_gauge_morph_reverses_and_settles_without_delaying_warnings() {
    let (mut director, mut now) = settled();
    let mut frame = |rig: &mut Rig, dt: f32, awareness, dm_level| {
        now += f64::from(dt);
        let out = director.step(
            now,
            Signals {
                awareness,
                dm_level,
                ..driving()
            },
        );
        rig.update(dt, out.t, targets(&out, &DAY));
        rig.dm_gaps.map(|gap| gap.phase())
    };
    let mut rig = Rig::new();
    assert_eq!(frame(&mut rig, 0.0, 61., 0), [1.; 5]);
    let dt = 1. / 30.;
    let closing = frame(&mut rig, dt, 61., 1);
    assert!(closing.iter().all(|v| (0.0..0.1).contains(v)));
    assert_eq!(rig.targets.dm_col, DAY.amber);
    let joined = frame(&mut rig, dt, 61., 1);
    assert!(joined.iter().all(|v| (-0.18..-0.17).contains(v)));
    assert_eq!(super::paint::gauge_end_kicks(&rig, joined), (4., 4.));
    let kick = super::paint::gauge_kick;
    assert_eq!(kick(joined.into_iter()), 4.);
    assert_eq!(kick([-0.175, 0., 0., 1., 0.].into_iter()), 0.);
    let settling = frame(&mut rig, dt, 61., 1);
    assert!((2.0..2.3).contains(&kick(settling.into_iter())));
    assert!(settling[0] > joined[0] && settling[0] < 0.);
    assert_eq!(frame(&mut rig, dt, 61., 1), [0.; 5]);
    let mut fine = Rig::new();
    assert_eq!(frame(&mut fine, 0.0, 61., 1), [0.; 5]);
    frame(&mut fine, dt / 2., 60., 1);
    let split = frame(&mut rig, dt, 60., 1);
    assert_eq!(frame(&mut fine, dt / 2., 60., 1), split);
    assert!((0.9..1.).contains(&split[0]));
    assert_eq!(frame(&mut rig, 0., 61., 1), split);
    let reversed = frame(&mut rig, dt / 2., 61., 1);
    assert!(reversed[0] > 0. && reversed[0] < split[0]);
    // Tiny changes near the threshold must neither reverse nor retrigger a split.
    assert!(frame(&mut fine, dt, 60.2, 1)[0] > 1.17);
    assert!(frame(&mut fine, dt, 60., 1)[0] < 1.1);
    assert_eq!(frame(&mut fine, dt, 60.2, 1), [1., 0., 0., 0., 0.]);
    for (a, split) in [
        (59., 1),
        (55., 2),
        (51., 3),
        (47., 4),
        (43., 5),
        (38., 5),
        (47., 4),
        (61., 0),
    ] {
        let gaps = frame(&mut rig, 0.25, a, 1);
        assert_eq!(
            gaps,
            std::array::from_fn(|i| if i < split { 1. } else { 0. })
        );
    }
    frame(&mut rig, 0.25, 38., 1);
    for (i, awareness) in [45., 49., 53., 57., 61.].into_iter().enumerate() {
        let boundary = 4 - i;
        frame(&mut rig, dt, awareness, 1);
        let impact = frame(&mut rig, dt, awareness, 1);
        assert!(impact[boundary] < 0.);
        assert_eq!(super::paint::gauge_end_kicks(&rig, impact), (0., 0.));
        assert_eq!(frame(&mut rig, 0.25, awareness, 1)[boundary], 0.);
    }
    frame(&mut rig, 0.25, 38., 1);
    assert!(frame(&mut rig, dt, 38., 2).iter().all(|v| *v < 0.1));
    assert_eq!(rig.targets.dm_col, DAY.bad);
    assert!(rig.dm_gaps.iter().all(|gap| !gap.local_join));
    assert_eq!(frame(&mut rig, 0.25, 38., 2), [0.; 5]);
    // A skipped stage must never force an intermediate warning.
    assert!(frame(&mut rig, dt, 61., 0).iter().all(|v| *v > 0.9));
    assert_eq!(rig.targets.dm_m, 0.);
    assert_eq!(frame(&mut rig, 0.25, 61., 0), [1.; 5]);
    assert_eq!(frame(&mut rig, 0.25, 38., 2), [0.; 5]);
    assert_eq!(frame(&mut rig, 0.25, 55., 1), [1., 1., 0., 0., 0.]);
    assert_eq!(rig.targets.dm_col, DAY.amber);
    rig.update(0., 0., Default::default());
    assert_eq!(rig.dm_gaps.map(|gap| gap.phase()), [1.; 5]);
    assert_eq!(frame(&mut rig, 0.0, 61., 1), [0.; 5]);
}

#[test]
fn vision_gauge_orange_follows_awareness_and_event() {
    let (mut director, mut now) = settled();
    let mut frame = |awareness, dm_level| {
        now += DT;
        let out = director.step(
            now,
            Signals {
                awareness,
                dm_level,
                ..driving()
            },
        );
        let tg = targets(&out, &DAY);
        assert_eq!(tg.dm_m > 0.0, dm_level > 0);
        if dm_level > 0 {
            assert_eq!(tg.dm_n, 6.0);
            assert_eq!(tg.dm_col, if dm_level == 1 { DAY.amber } else { DAY.bad });
        }
        tg.dm_orange
    };
    assert_eq!(frame(61.0, 0), None);
    for (a, cells) in [
        (61.0, 0.0),
        (61.0 - 23.0 / 3.0, 2.0),
        (61.0 - 46.0 / 3.0, 4.0),
        (39.0, 132.0 / 23.0),
        (38.0, 6.0),
    ] {
        assert!((frame(a, 1).unwrap() - cells).abs() < 1e-5);
    }
    assert_eq!(frame(38.0, 2), None);
    let mut previous = 6.0;
    for a in 38..=61 {
        let n = frame(a as f32, 1).unwrap();
        assert!(n <= previous);
        assert_eq!(frame(a as f32, 1), Some(n));
        previous = n;
    }
    assert_eq!(previous, 0.0);
    assert_eq!(frame(38.0, 0), None);
    assert_eq!(frame(99.0, 3), None);
    for a in [-1.0, 101.0, f32::NAN, f32::INFINITY] {
        assert_eq!(frame(a, 1), Some(0.0));
        assert_eq!(frame(a, 2), None);
    }
}

#[test]
fn vision_gauge_boundaries_and_recovery() {
    let (mut director, mut now) = settled();
    let mut frame = |awareness, dm_level, dm_vision| {
        now += DT;
        let o = director.step(
            now,
            Signals {
                awareness,
                dm_level,
                dm_vision,
                ..driving()
            },
        );
        let tg = targets(&o, &DAY);
        assert_eq!(tg.dm_m > 0.0, dm_vision && dm_level > 0);
        (
            tg.props[p::DMG],
            tg.dm_n,
            if tg.dm_m > 0.0 { tg.dm_col } else { DAY.fg },
        )
    };
    assert_eq!(frame(100.0, 0, true), (0.0, 0.0, DAY.fg));
    for i in 1..=6 {
        let edge = 100.0 - i as f32 * 6.5;
        let before = frame(edge + 0.5, 0, true).1;
        assert!(before > i as f32 - 1.0 && before < i as f32);
        assert_eq!(frame(edge, 0, true), (1.0, i as f32, DAY.fg));
    }
    assert_eq!(frame(61.0, 1, true), (1.0, 6.0, DAY.amber));
    assert_eq!(frame(60.0, 1, true), (1.0, 6.0, DAY.amber));
    assert_eq!(frame(90.0, 2, true), (1.0, 6.0, DAY.bad));
    assert_eq!(frame(f32::NAN, 3, true), (1.0, 6.0, DAY.bad));
    assert_eq!(frame(58.0, 0, true), (1.0, 6.0, DAY.fg));
    assert_eq!(frame(74.0, 0, true), (1.0, 4.0, DAY.fg));
    assert_eq!(frame(87.0, 0, true), (1.0, 2.0, DAY.fg));
    for a in [100.0, -1.0, 101.0, f32::NAN, f32::INFINITY] {
        assert_eq!(frame(a, 0, true), (0.0, 0.0, DAY.fg));
    }
    assert_eq!(frame(50.0, 1, false).0, 0.0);
}

#[test]
fn driver_monitoring_gauge_phone_and_lockout() {
    let (mut d, mut now) = settled();
    let phone = Signals {
        dm_phone: true,
        awareness: 80.5,
        ..driving()
    };
    let o = last(&run(&mut d, &mut now, phone, 0.5));
    assert_eq!(o.scene, Scene::Phone);
    let tg = targets(&o, &DAY);
    assert!(!tg.phone_shake, "no head shake before the first warning");
    assert!((tg.dm_n - 3.0).abs() < 1e-4, "6 pills, half drained");
    assert_eq!(tg.dm_m, 0.0);
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            dm_level: 1,
            ..phone
        },
        0.5,
    ));
    let tg = targets(&o, &DAY);
    assert!(tg.phone_shake, "도리도리 from level 1");
    assert_eq!((tg.dm_n, tg.dm_col), (6.0, DAY.amber));
    // vision warning level 2: red, caption
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            dm_level: 2,
            dm_phone: false,
            awareness: 0.0,
            ..driving()
        },
        0.5,
    ));
    assert_eq!(o.scene, Scene::Distracted);
    let tg = targets(&o, &DAY);
    assert_eq!(tg.dm_col, DAY.bad);
    assert_eq!(tg.caption.as_str(), "전방 주시");
    // looking back clears it on the very next frame
    let o = d.step(now + DT, driving());
    now += DT;
    assert_eq!(o.scene, Scene::Cruise);
    // wheel-touch policy shows the yoke instead
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            dm_level: 3,
            dm_vision: false,
            ..driving()
        },
        0.5,
    ));
    assert_eq!(o.scene, Scene::Hands);
    assert_eq!(targets(&o, &DAY).yoke_level, 3);
    // 30-minute lockout counts down from lockoutRecoveryPercent
    for (recovery, text) in [
        (0.0, "활성화 잠김 · 30분"),
        (50.0, "활성화 잠김 · 15분"),
        (99.0, "활성화 잠김 · 1분"),
    ] {
        let o = last(&run(
            &mut d,
            &mut now,
            Signals {
                lockout: true,
                enabled: false,
                lockout_recovery: recovery,
                ..driving()
            },
            0.2,
        ));
        assert_eq!(o.scene, Scene::Lockout);
        assert_eq!(targets(&o, &DAY).caption.as_str(), text);
    }
    // driver lost while engaged for ≥ 1 s
    let (mut d, mut now) = settled();
    let v = run(
        &mut d,
        &mut now,
        Signals {
            face_detected: false,
            ..driving()
        },
        1.5,
    );
    assert!(v.iter().take(15).all(|o| o.scene != Scene::DmLost));
    assert_eq!(last(&v).scene, Scene::DmLost);
}

#[test]
fn curve_and_atc_direction() {
    for (v, want) in [(-65, -1.0), (65, 1.0)] {
        let (mut d, mut now) = settled();
        let o = last(&run(
            &mut d,
            &mut now,
            Signals {
                vturn_speed: v,
                ..curve()
            },
            0.5,
        ));
        assert_eq!(o.scene, Scene::Curve);
        assert_eq!(targets(&o, &DAY).cdir, want, "vTurnSpeed {v}");
    }
    for v in [-250, 250] {
        let (mut d, mut now) = settled();
        let o = last(&run(
            &mut d,
            &mut now,
            Signals {
                vturn_speed: v,
                ..curve()
            },
            0.5,
        ));
        assert_ne!(o.scene, Scene::Curve, "vTurnSpeed {v} is inactive");
    }
    let (mut d, mut now) = settled();
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            source: Source::Atc,
            turn_dir: 1,
            turn_dist: 120,
            ..driving()
        },
        0.5,
    ));
    assert_eq!(o.scene, Scene::Atc);
    let tg = targets(&o, &DAY);
    assert_eq!((tg.cdir, tg.atc_dist), (1.0, 120));
    assert_eq!(tg.props[p::I_TURN], 1.0);
}

#[test]
fn critical_alert_hides_banner_and_face_shows_no_caption() {
    let (mut d, mut now) = settled();
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            critical: true,
            ..driving()
        },
        0.5,
    ));
    assert_eq!(o.scene, Scene::Takeover);
    // owner 2026-12-11: everything as the mockup, which shows no caption on critical alerts
    assert_eq!(targets(&o, &DAY).caption.as_str(), "");
    let o = last(&run(
        &mut d,
        &mut now,
        Signals {
            critical: true,
            fcw: true,
            ..driving()
        },
        0.5,
    ));
    assert_eq!(targets(&o, &DAY).caption.as_str(), "");
}

#[test]
fn tap_toggles_onroad_and_goes_home_offroad() {
    assert_eq!(on_tap(true, true), Tap::Toggle(false));
    assert_eq!(on_tap(false, true), Tap::Toggle(true));
    assert_eq!(on_tap(true, false), Tap::Home);
    assert_eq!(on_tap(false, false), Tap::Home);
}

/// The face is the only renderer in face mode: it never asks for the camera texture (the raster
/// errors on it) and stays far below the draw-call budget in every scene.
#[test]
fn face_renders_alone_within_budget_in_every_scene() {
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };
    for scene in Scene::ALL {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = Raster::new(W as usize, H as usize);
        let s = Signals {
            left_blinker: true,
            left_blindspot: true,
            dm_level: 2,
            ..driving()
        };
        let ov = Overlays {
            bsd_left: true,
            blinker: -1,
            wifi: true,
            corner: Corner::Speed { slowing: false },
            eye_on: true,
            badge: Badge::Active,
            ..Overlays::default()
        };
        for i in 0..40 {
            let t = i as f32 * 0.05;
            let o = Output {
                scene,
                t,
                overlays: ov,
                speed_dir: 1,
                signals: s,
            };
            rig.update(0.05, t, targets(&o, &DAY));
            let mut pen = Pen {
                draw: &mut raster,
                ox: rect.x,
                oy: rect.y,
                s: 1.0,
                calls: 0,
            };
            painter
                .paint(&mut pen, &rig, &DAY, t, None)
                .unwrap_or_else(|e| panic!("{scene:?}: {e:?}"));
            assert!(pen.calls < 200, "{scene:?} used {} draw calls", pen.calls);
        }
    }
}

#[test]
fn nan_inputs_and_huge_gaps_stay_finite() {
    let mut face = FaceView::new();
    let mut raster = Raster::new(W as usize, H as usize);
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };
    let bad = Signals {
        a_ego: f32::NAN,
        v_ego: f32::INFINITY,
        steering_deg: f32::NAN,
        v_cruise: f32::NAN,
        awareness: f32::NAN,
        lead_d: f32::NAN,
        ..driving()
    };
    let mut now = 0.0;
    for i in 0..200 {
        now += if i == 100 { 5.0 } else { DT };
        let t = if i % 37 == 0 { f64::NAN } else { now };
        face.render_signals(bad, rect, t, &mut raster)
            .expect("frame");
        assert!(
            face.rig
                .face
                .iter()
                .all(|s| s.x.is_finite() && s.v.is_finite()),
            "frame {i}"
        );
    }
    // a spring kicked to NaN recovers to its target instead of spreading
    let mut rig = Rig::new();
    rig.face[F::Gx as usize].x = f32::NAN;
    let o = Output {
        scene: Scene::Cruise,
        t: 0.0,
        overlays: Overlays::default(),
        speed_dir: 1,
        signals: driving(),
    };
    rig.update(0.05, 0.0, targets(&o, &DAY));
    rig.update(f32::NAN, 0.1, targets(&o, &DAY));
    rig.update(1.0e9, 0.2, targets(&o, &DAY));
    assert!(rig.face.iter().all(|s| s.x.is_finite()));
}

#[test]
fn spring_is_frame_rate_independent() {
    let settle = |fps: f32| {
        let mut rig = Rig::new();
        let o = Output {
            scene: Scene::Cruise,
            t: 0.0,
            overlays: Overlays::default(),
            speed_dir: 1,
            signals: driving(),
        };
        let mut tg = targets(&o, &DAY);
        rig.update(0.0, 0.0, tg);
        tg.face[F::Gy as usize] = 30.0;
        let mut x = Vec::new();
        for i in 0..(fps as usize) {
            rig.update(1.0 / fps, i as f32 / fps, tg);
            x.push(rig.v(F::Gy));
        }
        *x.last().expect("x")
    };
    assert!((settle(20.0) - settle(60.0)).abs() < 0.5);
    let mut s = Spring::new(0.0, 200.0, 0.5);
    s.t = 1.0;
    assert!(s.x == 0.0);
}

#[test]
fn yoke_mask_is_mirrored_and_filled() {
    let rgba = super::yoke::rasterize();
    let (w, h) = (super::yoke::WIDTH, super::yoke::HEIGHT);
    let alpha = |x: usize, y: usize| rgba[(y * w + x) * 4 + 3];
    let opaque = (0..w * h).filter(|i| rgba[i * 4 + 3] == 255).count();
    let tinted = (0..w * h).filter(|i| rgba[i * 4 + 3] == 82).count();
    assert!(
        opaque > 2000 && tinted > 2000,
        "outline {opaque} body {tinted}"
    );
    let mut diff = 0;
    for y in 0..h {
        for x in 0..w / 2 {
            diff += usize::from(alpha(x, y) != alpha(w - 1 - x, y));
        }
    }
    assert!(diff * 100 < opaque, "mirror mismatch {diff}");
}

/// Renders the review set to `FACE_VISUALS_DIR` (536×240, 2× supersampled) when the variable is set.
#[test]
fn visuals() {
    let Ok(dir) = std::env::var("FACE_VISUALS_DIR") else {
        return;
    };
    let base = driving();
    let lead = Signals {
        lead: true,
        lead_d: 12.0,
        lead_v: -4.0,
        ..base
    };
    let cases: [(&str, Scene, Signals, f32, Overlays); 10] = [
        (
            "01_cruise_lat_long",
            Scene::Cruise,
            base,
            1.5,
            ov(true, Corner::Speed { slowing: false }),
        ),
        (
            "02_cruise_lat_only",
            Scene::Cruise,
            Signals {
                long_active: false,
                ..base
            },
            1.5,
            ov(true, Corner::Dash),
        ),
        (
            "03_cruise_long_only",
            Scene::Cruise,
            Signals {
                lat_active: false,
                ..base
            },
            1.5,
            ov(false, Corner::Speed { slowing: false }),
        ),
        (
            "04_ready_off",
            Scene::Ready,
            Signals {
                enabled: false,
                lat_active: false,
                long_active: false,
                ..base
            },
            1.5,
            ov(false, Corner::None),
        ),
        (
            "05_lead_brake",
            Scene::LeadBrake,
            Signals {
                a_ego: -3.0,
                ..lead
            },
            0.9,
            ov(true, Corner::Speed { slowing: false }),
        ),
        (
            "06_dm_phone_warning",
            Scene::Phone,
            Signals {
                dm_phone: true,
                dm_level: 1,
                awareness: 0.0,
                ..base
            },
            1.2,
            ov(true, Corner::Speed { slowing: false }),
        ),
        (
            "07_dm_distracted_l2",
            Scene::Distracted,
            Signals {
                dm_level: 2,
                awareness: 0.0,
                ..base
            },
            1.2,
            ov(true, Corner::Speed { slowing: false }),
        ),
        (
            "08_hands_yoke_l2",
            Scene::Hands,
            Signals {
                dm_level: 2,
                dm_vision: false,
                ..base
            },
            1.4,
            ov(true, Corner::None),
        ),
        (
            "09_atc_turn_right",
            Scene::Atc,
            Signals {
                source: Source::Atc,
                turn_dir: 1,
                turn_dist: 120,
                desired_speed: 42.0,
                ..base
            },
            1.5,
            ov(true, Corner::Speed { slowing: true }),
        ),
        (
            "10_gear_r",
            Scene::GearR,
            Signals {
                gear: Gear::Reverse,
                enabled: false,
                lat_active: false,
                long_active: false,
                v_ego: 1.0,
                ..base
            },
            1.0,
            ov(false, Corner::None),
        ),
    ];
    std::fs::create_dir_all(&dir).expect("dir");
    for (name, scene, s, at, overlays) in cases {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = Raster::new(2 * W as usize, 2 * H as usize);
        let rgba = super::yoke::rasterize();
        use openpilot_ui_framework::draw::{Draw, PixelBuffer};
        let tex = raster
            .upload_pixels(PixelBuffer {
                dimensions: (super::yoke::WIDTH as i32, super::yoke::HEIGHT as i32),
                rgba: &rgba,
            })
            .expect("upload");
        let yoke = Some((
            tex.id(),
            tex.dimensions().0 as f32,
            tex.dimensions().1 as f32,
        ));
        let steps = (at / 0.05).round() as usize;
        for i in 0..=steps {
            let t = i as f32 * 0.05;
            let o = Output {
                scene,
                t,
                overlays,
                speed_dir: 1,
                signals: s,
            };
            rig.update(0.05, t, targets(&o, &DAY));
        }
        raster.px.iter_mut().for_each(|p| *p = [0.0, 0.0, 0.0, 1.0]);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 2.0,
            calls: 0,
        };
        painter
            .paint(&mut pen, &rig, &DAY, at, yoke)
            .expect("paint");
        let png = raster.downsample().png();
        std::fs::write(format!("{dir}/{name}.png"), png).expect("write");
        std::fs::write(format!("{dir}/{name}.txt"), raster.texts.join("\n")).expect("write");
    }
}

fn ov(eye_on: bool, corner: Corner) -> Overlays {
    Overlays {
        wifi: true,
        eye_on,
        corner,
        badge: Badge::Active,
        ..Overlays::default()
    }
}

/// One control axis switching while engaged plays a short reaction (lateral and longitudinal each);
/// the lead car's closeness follows the real gap.
#[test]
fn per_axis_reactions_and_lead_gap() {
    let mut d = Director::new();
    let mut now = 0.0;
    let base = driving();
    run(&mut d, &mut now, base, 4.0);
    let lat_off = Signals {
        lat_active: false,
        ..base
    };
    let o = last(&run(&mut d, &mut now, lat_off, 0.2));
    assert_eq!(o.overlays.react.map(|r| r.0), Some(React::LatOff));
    let o = last(&run(&mut d, &mut now, lat_off, 1.0));
    assert_eq!(o.overlays.react, None, "the reaction is short");
    let o = last(&run(&mut d, &mut now, base, 0.2));
    assert_eq!(o.overlays.react.map(|r| r.0), Some(React::LatOn));
    run(&mut d, &mut now, base, 1.0);
    let long_off = Signals {
        long_active: false,
        ..base
    };
    let o = last(&run(&mut d, &mut now, long_off, 0.2));
    assert_eq!(o.overlays.react.map(|r| r.0), Some(React::LongOff));
    let gap = |lead_d: f32| {
        let out = Output {
            signals: Signals {
                lead: true,
                lead_d,
                ..base
            },
            ..o
        };
        targets(&out, &DAY).face[F::Lead as usize]
    };
    assert_eq!(gap(60.0), 0.0);
    assert!(gap(20.0) > 0.3 && gap(20.0) < gap(8.0));
    assert_eq!(gap(5.0), 1.0);
}

#[test]
fn body_inertia_and_yoke_transitions() {
    let s = Signals {
        a_ego: -1.0,
        yaw_rate: Some(0.10),
        steering_deg: 80.0,
        ..driving()
    };
    let mut r = Rig::new();
    let step = |r: &mut Rig, scene, signals, t| {
        r.update(1.0 / 30.0, t, targets(&frame(scene, signals, t), &DAY))
    };
    step(&mut r, Scene::Cruise, s, 0.0);
    assert_eq!((r.v(F::BodyY), r.v(F::BodyX)), (1.0, 2.0));
    let accel = Signals {
        a_ego: 1.0,
        yaw_rate: None,
        ..s
    };
    for i in 0..90 {
        step(&mut r, Scene::Cruise, accel, i as f32 / 30.0);
    }
    assert!(r.v(F::BodyY) < -0.99 && r.v(F::BodyX).abs() < 0.001);
    step(&mut r, Scene::HardBrake, s, 0.1);
    for axis in [F::BodyX, F::BodyY] {
        assert_eq!((r.spring(axis).x, r.spring(axis).v), (0.0, 0.0));
    }
    step(&mut r, Scene::SteerSat, s, 0.0);
    assert_eq!(r.grip_time, 0.0);
    for i in 1..130 {
        step(&mut r, Scene::SteerSat, s, i as f32 / 30.0);
    }
    assert_eq!(r.grip_time, 0.9);
    assert!((r.v(F::Wrot).to_degrees() + 20.0).abs() < 0.01);
    for angle in [-400.0, 400.0] {
        for i in 0..60 {
            step(
                &mut r,
                Scene::Hands,
                Signals {
                    steering_deg: angle,
                    ..s
                },
                i as f32 / 30.0,
            );
            assert!(r.v(F::Wrot).to_degrees().abs() <= 40.00001);
            assert_eq!(r.grip_time, 0.9);
        }
    }
    step(&mut r, Scene::Cruise, s, 0.0);
    step(&mut r, Scene::Hands, s, 0.0);
    assert_eq!(r.grip_time, 0.0);
    for scene in Scene::ALL {
        let t = targets(&frame(scene, s, 0.8), &DAY);
        assert_eq!(t.props[p::I_LEAD] > 0.0, scene == Scene::LeadBrake);
    }
}

#[test]
fn stop_landing_and_lead_edges_require_continuity() {
    let (mut d, mut now) = settled();
    let mut s = driving();
    let mut sample = |s: Signals| {
        now += DT;
        d.step(now, s)
    };
    for i in 0..20 {
        s.radar_frame = Some(i);
        sample(s);
    }
    s.lead = true;
    s.lead_track = 22;
    s.lead_d = 16.0;
    let mut blink = false;
    for i in 20..35 {
        s.radar_frame = Some(i);
        blink |= sample(s).overlays.acquire > 0.0;
    }
    assert!(blink);
    s.standstill = true;
    s.v_ego = 0.0;
    let mut landing = 0;
    let mut previous = false;
    for i in 35..90 {
        s.radar_frame = Some(i);
        let o = sample(s);
        let active = o.overlays.settle > 0.0;
        landing += usize::from(active && !previous);
        previous = active;
    }
    assert_eq!(landing, 1);
    s.lead_v = 1.0;
    let mut depart = false;
    for i in 90..100 {
        s.lead_d += 0.15;
        s.radar_frame = Some(i);
        depart |= sample(s).overlays.depart > 0.0;
    }
    assert!(depart);
    s.radar_frame = None;
    assert_eq!(sample(s).overlays.depart, 0.0);
    for i in 100..109 {
        s.radar_frame = Some(i);
        assert_eq!(sample(s).overlays.acquire, 0.0);
    }
}

#[test]
fn attentive_eyes_stay_open_while_following_and_waiting() {
    for distance in [5.0, 20.0, 60.0] {
        for scene in [
            Scene::Cruise,
            Scene::Lead,
            Scene::StatLead,
            Scene::Cutin,
            Scene::Stop,
        ] {
            let out = Output {
                scene,
                t: 3.2,
                speed_dir: 1,
                overlays: Overlays {
                    focus: true,
                    ..Overlays::default()
                },
                signals: Signals {
                    lead: true,
                    lead_d: distance,
                    ..driving()
                },
            };
            let t = targets(&out, &DAY);
            assert!(t.face[F::LidT as usize] <= if scene == Scene::Stop { 0.18 } else { 0.10 });
            if matches!(scene, Scene::Cruise | Scene::Lead) {
                assert_eq!(t.face[F::Ew as usize], 66.0 * 0.96);
                assert_eq!(t.face[F::Gx as usize], 0.0);
                assert!(t.face[F::Gy as usize] < 0.0);
            }
        }
    }
}

#[test]
fn following_keeps_shorter_glances_and_longer_rests() {
    fn sample(t: f32, distance: Option<f32>) -> f32 {
        let out = Output {
            scene: Scene::Cruise,
            t,
            speed_dir: 1,
            signals: Signals {
                lead: distance.is_some(),
                lead_d: distance.unwrap_or(0.0),
                ..driving()
            },
            overlays: Overlays {
                focus: distance.is_some(),
                ..Overlays::default()
            },
        };
        targets(&out, &DAY).face[F::Gx as usize]
    }
    let first = |gap| {
        (0..400)
            .find(|i| sample(*i as f32 * 0.05, gap).abs() > 0.0)
            .unwrap() as f32
            * 0.05
    };
    let plain = first(None);
    let following = first(Some(50.0));
    assert!((following - plain * 1.5).abs() < 0.1);
    let amplitude = sample(plain + 0.3, None);
    assert!(amplitude.abs() > 1.0);
    assert!((sample(following + 0.3, Some(50.0)) / amplitude - 0.5).abs() < 0.001);
    assert!((sample(following + 0.3, Some(5.0)) / amplitude - 0.3).abs() < 0.001);
    assert_eq!(sample(following + 3.0, Some(50.0)), 0.0);
}

#[test]
fn rendered_eye_matches_selected_panel_body_and_glow() {
    for (active, body, glow) in [
        (true, [194, 255, 239], [40, 85, 53]),
        (false, [255, 239, 199], [87, 72, 54]),
    ] {
        let out = Output {
            scene: Scene::Cruise,
            t: 1.5,
            speed_dir: 1,
            signals: driving(),
            overlays: ov(active, Corner::None),
        };
        let mut rig = Rig::new();
        rig.update(0.0, 1.5, targets(&out, &DAY));
        let mut raster = Raster::new(1072, 480);
        Painter::new()
            .paint(
                &mut Pen {
                    draw: &mut raster,
                    ox: 0.0,
                    oy: 0.0,
                    s: 2.0,
                    calls: 0,
                },
                &rig,
                &DAY,
                1.5,
                None,
            )
            .expect("render eye");
        let image = raster.downsample();
        for (x, expected, tolerance) in [(204, body, 8.0), (163, glow, 20.0)] {
            let actual = image.px[112 * 536 + x];
            for (v, reference) in actual.iter().zip(expected) {
                assert!((v - reference as f32).abs() < tolerance, "{x}: {actual:?}");
            }
        }
    }
}

#[test]
fn speed_roll_tracks_previous_target_and_delays_higher_places() {
    for (from, to) in [(40, 45), (45, 50), (50, 45), (99, 100)] {
        let mut rig = Rig::new();
        let mut s = super::targets::Targets {
            val: from,
            ..Default::default()
        };
        rig.update(0.0, 0.0, s);
        s.val = to;
        rig.update(0.04, 0.04, s);
        for (i, div) in [1, 10, 100].into_iter().enumerate() {
            let digit = rig.digits[i];
            let old = (from >= div).then_some((from / div % 10) as u8);
            let new = (to >= div).then_some((to / div % 10) as u8);
            assert_eq!(digit.current, new);
            if old != new {
                assert_eq!(digit.previous, old);
                assert_eq!(digit.direction, if to > from { 1.0 } else { -1.0 });
                assert!((digit.age - (0.04 - i as f32 * 0.08)).abs() < 1e-5);
            }
        }
        s.val = from;
        rig.update(0.0, 0.04, s);
        assert_eq!(rig.digits[0].previous, Some((to % 10) as u8));
        assert_eq!(rig.digits[0].age, 0.0);
    }
}

#[test]
fn continuous_speed_holds_number_then_morphs_back_and_corner_fades() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    let mut s = Signals {
        source: Source::Hda,
        desired_speed: 80.0,
        ..driving()
    };
    let mut frame = |rig: &mut Rig, s| {
        now += 0.05;
        let out = d.step(now, s);
        rig.update(0.05, now as f32, targets(&out, &DAY));
        out
    };
    frame(&mut rig, s);
    for (k, value) in (60..80).rev().chain(61..=80).enumerate() {
        s.desired_speed = value as f32;
        let out = frame(&mut rig, s);
        assert_eq!(out.scene, Scene::Speedup);
        assert_eq!(rig.targets.val, value);
        if k == 0 {
            assert!(rig.v(F::Nm) > 0.0 && rig.v(F::Nm) < 1.0);
        } else {
            assert!(rig.v(F::Nm) > 0.9);
        }
        for _ in 0..6 {
            frame(&mut rig, s);
        }
    }
    let mut returning = false;
    for _ in 0..100 {
        frame(&mut rig, s);
        returning |= rig.targets.face[F::Nm as usize] == 0.0 && (0.1..0.9).contains(&rig.v(F::Nm));
    }
    assert!(returning && rig.v(F::Nm) < 0.02);
    let mut corner = Rig::new();
    let mut target = super::targets::Targets::default();
    corner.update(0.0, 0.0, target);
    target.props[p::SPD] = 1.0;
    corner.update(0.08, 0.08, target);
    assert!((0.01..0.99).contains(&corner.prop(p::SPD)));
    for _ in 0..30 {
        corner.update(0.05, 0.2, target);
    }
    target.props[p::SPD] = 0.0;
    corner.update(0.08, 2.0, target);
    assert!((0.01..0.99).contains(&corner.prop(p::SPD)));
}

#[test]
fn dm_look_holds_visible_pose_from_first_selection_only() {
    let (mut d, _) = settled();
    let look = Signals {
        dm_pose: true,
        pose_yaw: 0.35,
        pose_pitch: -0.1,
        steering_deg: 7.,
        ..driving()
    };
    let first = d.step(7., look);
    assert_eq!(first.scene, Scene::DmLook);
    let eyes = targets(&first, &DAY);
    for (at, input) in [(7.03, driving()), (7.7, look), (7.999, driving())] {
        let out = d.step(at, input);
        assert_eq!(out.scene, Scene::DmLook);
        let pose = targets(&out, &DAY);
        for f in [F::Gx, F::Gy, F::LidT, F::LidB, F::Tilt] {
            assert_eq!(pose.face[f as usize], eyes.face[f as usize]);
        }
    }
    assert_eq!(d.step(8., driving()).scene, Scene::Cruise);
    for at in [9., 9.9, 10.2] {
        assert_eq!(d.step(at, look).scene, Scene::DmLook);
    }
    assert_eq!(d.step(10.21, driving()).scene, Scene::Cruise);
}

#[test]
fn dm_extension_yields_and_never_reappears() {
    let look = Signals {
        dm_pose: true,
        ..driving()
    };
    for (event, scene) in [
        (
            Signals {
                dm_level: 1,
                ..driving()
            },
            Scene::Distracted,
        ),
        (
            Signals {
                left_blinker: true,
                ..driving()
            },
            Scene::BlinkOnly,
        ),
        (
            Signals {
                left_blindspot: true,
                ..driving()
            },
            Scene::Bsd,
        ),
        (
            Signals {
                critical: true,
                ..driving()
            },
            Scene::Takeover,
        ),
        (
            Signals {
                lat_active: false,
                ..driving()
            },
            Scene::Cruise,
        ),
    ] {
        let (mut d, _) = settled();
        assert_eq!(d.step(7., look).scene, Scene::DmLook);
        assert_eq!(d.step(7.1, driving()).scene, Scene::DmLook);
        assert_eq!(d.step(7.2, event).scene, scene);
        assert_eq!(d.step(7.3, driving()).scene, Scene::Cruise);
    }
    let (mut d, _) = settled();
    assert_eq!(
        d.step(
            7.,
            Signals {
                critical: true,
                ..look
            }
        )
        .scene,
        Scene::Takeover
    );
    assert_eq!(d.step(7.5, look).scene, Scene::DmLook);
    assert_eq!(d.step(8.4, driving()).scene, Scene::DmLook);
    assert_eq!(d.step(8.5, driving()).scene, Scene::Cruise);
}

#[test]
fn dm_extension_resets_with_clock_or_mode() {
    for time in [6.9, 8.1, f64::NAN] {
        let (mut d, _) = settled();
        d.step(
            7.,
            Signals {
                dm_pose: true,
                ..driving()
            },
        );
        assert_eq!(d.step(time, driving()).scene, Scene::Cruise);
    }
    for exit in [
        Signals {
            enabled: false,
            ..driving()
        },
        Signals {
            started: false,
            ..driving()
        },
    ] {
        let (mut d, _) = settled();
        d.step(
            7.,
            Signals {
                dm_pose: true,
                ..driving()
            },
        );
        assert_ne!(d.step(7.1, exit).scene, Scene::DmLook);
        assert_ne!(d.step(7.2, driving()).scene, Scene::DmLook);
    }
}

#[test]
fn cruising_eyes_vary_while_tracking_but_not_on_close_lead() {
    for (t, width, lower) in [
        (1., 66. * 0.96, 0.10),
        (5., 66. * 0.96, 0.),
        (13., 60., 0.),
        (20., 78., 0.),
    ] {
        for scene in [Scene::Cruise, Scene::Lead] {
            let out = Output {
                scene,
                t,
                speed_dir: 1,
                signals: driving(),
                overlays: Overlays {
                    focus: true,
                    ..Default::default()
                },
            };
            let eyes = targets(&out, &DAY);
            assert!(eyes.face[F::Gy as usize] < 0.);
            assert_eq!(
                eyes.face[F::Ew as usize],
                if scene == Scene::Cruise {
                    width
                } else {
                    66. * 0.96
                }
            );
            assert_eq!(
                eyes.face[F::LidB as usize],
                if scene == Scene::Cruise { lower } else { 0. }
            );
        }
    }
}
