mod bump;
mod corner;
mod host;
mod hud;
mod live;
mod native;

use super::{
    director::{Badge, BsdLook, Corner, Director, Output, Overlays, PassInfo, React},
    on_tap,
    paint::{Painter, Pen, H, W},
    pass::{
        interp_spec, lift_curve, pass_curve, pass_duration, sample_pass_pose, PassMode, PassObs,
        PassObsList, Turn, ANCHORS,
    },
    rig::{Rig, Spring, F},
    scene::Scene,
    signals::{
        read_camera_limit, resolve_valid_road_limit, DriveMode, Events, Gear, Signals, Source, Wifi,
    },
    targets::{p, targets, wake_yaw, DAY},
    FaceView, Tap,
};
use host::Raster;
use openpilot_ui_framework::geometry::Rect;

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
        wifi: Wifi::Linked,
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
        set_kph: 80.,
        ..driving()
    };
    let o = last(&run(&mut d, &mut now, s, 1.0));
    assert_eq!(o.scene, Scene::Cam);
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

/// Drives `secs` of `s`, slowing at its own `a_ego`, then holds the speed for 4 s.
/// Returns the braking frames and the frames after it.
fn brake_then_settle(mut s: Signals, fcw_secs: f64, secs: f64) -> (Vec<Output>, Vec<Output>) {
    let (mut d, mut now) = settled();
    let mut step = |s: Signals| {
        now += DT;
        d.step(now, s)
    };
    let mut during = Vec::new();
    for i in 0..(secs / DT).round() as usize {
        s.v_ego = (s.v_ego + s.a_ego * DT as f32).max(0.0);
        s.fcw = (i as f64) * DT < fcw_secs;
        during.push(step(s));
    }
    s.fcw = false;
    s.a_ego = 0.0;
    let after = (0..(4.0 / DT) as usize).map(|_| step(s)).collect();
    (during, after)
}

fn breathes(o: &Output) -> bool {
    targets(o, &DAY).props[p::PUFF] > 0.0
}

/// The breath plays once, whole, starting 0.7 s after the braking ended.
fn assert_one_relief(during: &[Output], after: &[Output], what: &str) {
    assert!(!during.iter().any(breathes), "{what}: breath while braking");
    let first = after.iter().position(breathes);
    let first = first.unwrap_or_else(|| panic!("{what}: no breath"));
    let start = first as f64 * DT;
    assert!((0.6..=0.8).contains(&start), "{what}: starts at {start}");
    let frames = after.iter().filter(|o| breathes(o)).count();
    assert!(
        (frames as f64 * DT - 1.6).abs() < 0.11,
        "{what}: {frames} frames"
    );
    assert!(
        after[first..first + frames]
            .iter()
            .all(|o| o.scene == Scene::BrakeRelief),
        "{what}: one unbroken scene"
    );
}

fn hard_braking(lead: bool) -> Signals {
    Signals {
        a_ego: -5.0,
        v_ego: 25.0,
        lead,
        lead_d: if lead { 40.0 } else { 0.0 },
        ..driving()
    }
}

#[test]
fn hard_braking_breathes_out_only_behind_a_car() {
    let (during, after) = brake_then_settle(hard_braking(true), 0.0, 1.5);
    assert_eq!(last(&during).scene, Scene::HardBrake);
    assert_one_relief(&during, &after, "lead");

    let (during, after) = brake_then_settle(hard_braking(false), 0.0, 1.5);
    assert_eq!(last(&during).scene, Scene::HardBrake);
    assert!(
        !during.iter().chain(&after).any(breathes),
        "no car ahead, no breath"
    );
    assert!(after.iter().all(|o| o.scene != Scene::BrakeRelief));
}

#[test]
fn relief_needs_a_hard_long_and_deep_enough_braking() {
    for (a_ego, secs, what) in [
        (-3.4, 2.0, "too gentle"),
        (-12.0, 0.4, "too short"),
        (-4.0, 0.9, "too little speed lost"),
    ] {
        let s = Signals {
            a_ego,
            ..hard_braking(true)
        };
        let (during, after) = brake_then_settle(s, 0.0, secs);
        assert!(!during.iter().chain(&after).any(breathes), "{what}");
    }
}

#[test]
fn fcw_breath_waits_for_the_braking_that_outlasts_it() {
    // With or without a car on the radar, and with the braking ending first or last.
    for lead in [true, false] {
        for (fcw, secs) in [(1.0, 1.0), (0.5, 2.0), (2.0, 2.0)] {
            let (during, after) = brake_then_settle(hard_braking(lead), fcw, secs);
            assert_one_relief(&during, &after, &format!("fcw {fcw} s of {secs} s"));
        }
    }
    // Slowing under the hard-braking threshold still belongs to the alarm.
    let s = Signals {
        a_ego: -2.0,
        ..hard_braking(false)
    };
    let (during, after) = brake_then_settle(s, 0.5, 3.0);
    assert_one_relief(&during, &after, "mild braking after fcw");
}

#[test]
fn relief_gives_way_to_a_warning() {
    let (mut d, mut now) = settled();
    let mut s = hard_braking(true);
    for _ in 0..(1.5 / DT) as usize {
        s.v_ego += s.a_ego * DT as f32;
        now += DT;
        d.step(now, s);
    }
    s.a_ego = 0.0;
    assert_eq!(
        last(&run(&mut d, &mut now, s, 1.0)).scene,
        Scene::BrakeRelief
    );
    s.critical = true;
    assert_eq!(last(&run(&mut d, &mut now, s, DT)).scene, Scene::Takeover);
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
        ..driving()
    }
}

#[test]
fn curve_needs_a_lower_target_and_a_direction_whatever_the_car_does() {
    let c = curve();
    assert!(c.curve_braking());
    for s in [
        Signals { set_kph: 65., ..c },
        Signals { set_kph: 64., ..c },
        Signals { set_kph: 255., ..c },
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
    assert!(Signals { v_ego: 17., ..c }.curve_braking());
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
        variety: 0,
        pass: None,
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
fn arrow_glow_profiles_follow_the_body_and_clear() {
    let mut painter = Painter::new();
    let mut raster = Raster::new(536, 240);
    let mut rig = Rig::new();
    let mut render = |rig: &Rig, clock: f32, (x, y, dx, dy): (i32, i32, i32, i32)| {
        raster.calls = 0;
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.,
            oy: 0.,
            s: 1.,
            calls: 0,
        };
        painter.paint(&mut pen, rig, &DAY, clock, None).unwrap();
        let samples = [0, 6, 10, 15].map(|d| {
            let pixel = raster.px[(y + dy * d) as usize * raster.w + (x + dx * d) as usize];
            pixel[0].max(pixel[1]).round() as u8
        });
        (samples, raster.calls)
    };
    let (_, base) = render(&rig, 0., (0, 0, 0, 0));
    for (icon, gear, probe) in [
        (p::I_GEAR, b'D', (268, 186, 0, -1)),
        (p::I_GEAR, b'R', (268, 204, 0, 1)),
        (p::I_UP, 0, (268, 23, 0, -1)),
        (p::I_DOWN, 0, (268, 36, 0, 1)),
        (p::I_CURVE, 0, (259, 45, 0, 1)),
        (p::I_TURN, 0, (262, 30, -1, 0)),
        // 4 px further out at the height of its glide
        (p::CHEV, 0, (21, 120, -1, 0)),
        (p::HZ, 0, (22, 120, -1, 0)),
    ] {
        rig.targets.gear = gear;
        rig.targets.d_t = Some(0.5);
        rig.targets.r_t = Some(0.39);
        rig.targets.chev_side = -1;
        rig.targets.props[icon] = 1.;
        rig.props[icon].x = 1.;
        rig.cues.step(&rig.targets, 0., true);
        let signal = icon == p::HZ || icon == p::CHEV;
        if signal {
            render(&rig, 0., probe);
        }
        let (samples, calls) = render(
            &rig,
            if icon == p::HZ {
                0.4
            } else if signal {
                0.6
            } else {
                0.
            },
            probe,
        );
        eprintln!(
            "icon {icon}, gear {gear}, profile {samples:?}, calls +{}",
            calls - base
        );
        let [body, near, mid, far] = samples;
        assert_eq!(body, 255);
        assert!(near > mid && near < 100 && near > 10);
        // The turn sign has a separate border 13 px to the left of the shaft.
        if icon != p::I_TURN {
            assert!(mid > far && far < 10);
        }
        assert!(calls <= base + 32);
        if signal || gear != 0 {
            rig.props[icon].x = 0.5;
            let (dim, _) = render(&rig, if icon == p::HZ { 0.6 } else { 1.15 }, probe);
            eprintln!("dim {dim:?}");
            assert!(dim[0] > 0 && dim[0] < body && dim[1] < near);
        }
        rig.props[icon].x = 0.;
        rig.targets.props[icon] = 0.;
        rig.cues.step(&rig.targets, 0., true);
        assert_eq!(render(&rig, 1.5, probe).0, [0; 4]);
    }
}

#[test]
fn reverse_chevrons_pass_through_the_bottom_edge() {
    let mut painter = Painter::new();
    let mut rig = Rig::new();
    let signals = Signals {
        gear: Gear::Reverse,
        ..driving()
    };
    // Track the first tip as it approaches, crosses and leaves the bottom row.
    for (t, at_edge) in [(0.93, false), (1.05, true), (1.20, false)] {
        let output = frame(Scene::GearR, signals, t);
        rig.update(0.0, t, targets(&output, &DAY));
        let mut raster = Raster::new(W as usize, H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
        let bright = |y: usize| raster.px[y * raster.w + raster.w / 2][0] > 80.0;
        assert!((208..240).any(bright), "missing reverse stream at {t}");
        assert_eq!(bright(raster.h - 1), at_edge, "bottom crossing at {t}");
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
            atc_active: true,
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
fn tap_routes_to_face_onroad_and_goes_home_offroad() {
    assert_eq!(on_tap(true, true), Tap::Face);
    assert_eq!(on_tap(false, true), Tap::Ignore);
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
            wifi: Wifi::Linked,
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
                variety: 0,
                pass: None,
                signals: s,
            };
            rig.update(0.05, t, targets(&o, &DAY));
            let mut pen = Pen {
                draw: &mut *raster,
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
            face.player
                .rig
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
        variety: 0,
        pass: None,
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
            variety: 0,
            pass: None,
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
    let cases: [(&str, Scene, Signals, f32, Overlays); 12] = [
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
        (
            "11_drive_mode_safe",
            Scene::Cruise,
            Signals {
                drive_mode: DriveMode::Safe,
                ..base
            },
            1.5,
            ov(true, Corner::Speed { slowing: false }),
        ),
        (
            "12_drive_mode_high",
            Scene::Cruise,
            Signals {
                drive_mode: DriveMode::High,
                ..base
            },
            1.5,
            ov(true, Corner::Speed { slowing: false }),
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
                variety: 0,
                pass: None,
                signals: s,
            };
            rig.update(0.05, t, targets(&o, &DAY));
        }
        raster.px.iter_mut().for_each(|p| *p = [0.0, 0.0, 0.0, 1.0]);
        let mut pen = Pen {
            draw: &mut *raster,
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
        wifi: Wifi::Linked,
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
                variety: 0,
                pass: None,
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
            variety: 0,
            pass: None,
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
            variety: 0,
            pass: None,
            signals: driving(),
            overlays: ov(active, Corner::None),
        };
        let mut rig = Rig::new();
        rig.update(0.0, 1.5, targets(&out, &DAY));
        // the reference pixels were taken at the old fixed 3.4 s breath, 1.5 s in
        rig.life.breath = (1.5 * std::f32::consts::TAU / 3.4).sin();
        let mut raster = Raster::new(1072, 480);
        Painter::new()
            .paint(
                &mut Pen {
                    draw: &mut *raster,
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
fn slow_targets_show_one_number_then_morph_back_and_corner_fades() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    let mut s = Signals {
        source: Source::Hda,
        desired_speed: 80.0,
        set_kph: 80.0,
        v_ego: 25.0,
        ..driving()
    };
    let mut frame = |rig: &mut Rig, s| {
        now += 0.05;
        let out = d.step(now, s);
        rig.update(0.05, now as f32, targets(&out, &DAY));
        out
    };
    frame(&mut rig, s);
    let mut returning = false;
    for value in (60..80).rev() {
        s.desired_speed = value as f32;
        for i in 0..7 {
            let out = frame(&mut rig, s);
            assert_eq!(out.scene, Scene::Speedup, "{value} {i}");
            assert_eq!(rig.targets.val, value);
            assert!(rig.targets.face[F::Nm as usize] > 0.0);
        }
    }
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

/// The first frame of a look that has lasted long enough to count.
fn look_at(d: &mut Director, at: f64, look: Signals) -> Output {
    d.step(at - 0.3, look);
    d.step(at, look)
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
    let first = look_at(&mut d, 7., look);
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
    assert_eq!(look_at(&mut d, 9., look).scene, Scene::DmLook);
    for at in [9.9, 10.2] {
        assert_eq!(d.step(at, look).scene, Scene::DmLook);
    }
    // It leaves once the driver has looked ahead for 0.7 s.
    assert_eq!(d.step(10.21, driving()).scene, Scene::DmLook);
    assert_eq!(d.step(10.89, driving()).scene, Scene::DmLook);
    assert_eq!(d.step(10.9, driving()).scene, Scene::Cruise);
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
        assert_eq!(look_at(&mut d, 7., look).scene, Scene::DmLook);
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
    assert_eq!(look_at(&mut d, 7.5, look).scene, Scene::DmLook);
    assert_eq!(d.step(8.4, driving()).scene, Scene::DmLook);
    assert_eq!(d.step(8.5, driving()).scene, Scene::Cruise);
}

/// 4c0 06:50:08: the look and a car in the blind spot took turns 21 times in 3.2 s.
#[test]
fn a_flickering_look_neither_shows_nor_leaves_for_the_blind_spot() {
    let bsd = Signals {
        left_blindspot: true,
        ..driving()
    };
    let look = Signals {
        dm_pose: true,
        ..bsd
    };
    let (mut d, mut now) = settled();
    for _ in 0..20 {
        for (s, secs) in [(look, 0.2), (bsd, 0.1)] {
            let out = run(&mut d, &mut now, s, secs);
            assert!(out.iter().all(|o| o.scene == Scene::Bsd));
        }
    }
    run(&mut d, &mut now, look, 1.5);
    for _ in 0..10 {
        for (s, secs) in [(bsd, 0.1), (look, 0.5)] {
            let out = run(&mut d, &mut now, s, secs);
            assert!(out.iter().all(|o| o.scene == Scene::DmLook));
        }
    }
    let out = run(&mut d, &mut now, bsd, 2.);
    let left = out.iter().position(|o| o.scene == Scene::Bsd);
    assert!(left.is_some_and(|i| (12..=14).contains(&i)), "{left:?}");
    assert!(out[14..].iter().all(|o| o.scene == Scene::Bsd));
    // A warning does not wait for the filter.
    let warn = Signals {
        dm_level: 1,
        ..look
    };
    assert_eq!(d.step(now + DT, warn).scene, Scene::Distracted);
}

/// 4bd 05:40: the phone flag came and went 29 times in 15 s.
#[test]
fn a_flickering_phone_shows_steadily_and_a_warning_at_once() {
    let phone = Signals {
        dm_phone: true,
        ..driving()
    };
    let (mut d, mut now) = settled();
    assert!(run(&mut d, &mut now, phone, 0.25)
        .iter()
        .all(|o| o.scene == Scene::Cruise));
    assert!(run(&mut d, &mut now, driving(), 1.)
        .iter()
        .all(|o| o.scene == Scene::Cruise));
    run(&mut d, &mut now, phone, 0.5);
    for _ in 0..10 {
        for (s, secs) in [(driving(), 0.5), (phone, 0.1)] {
            let out = run(&mut d, &mut now, s, secs);
            assert!(out.iter().all(|o| o.scene == Scene::Phone));
        }
    }
    assert_eq!(
        last(&run(&mut d, &mut now, driving(), 1.)).scene,
        Scene::Cruise
    );
    let warn = Signals {
        dm_level: 1,
        ..phone
    };
    assert_eq!(d.step(now + DT, warn).scene, Scene::Phone);
    let eyes_back = Signals {
        dm_phone: false,
        ..warn
    };
    assert_eq!(d.step(now + 2. * DT, eyes_back).scene, Scene::Distracted);
}

/// The phone that is no longer seen covers nothing that matters, and does not come back after it.
#[test]
fn a_lingering_phone_gives_way_to_every_warning() {
    let phone = Signals {
        dm_phone: true,
        ..driving()
    };
    let event = |bit| Signals {
        events: Events(bit),
        ..driving()
    };
    for (s, scene) in [
        (event(Events::LDW), Scene::Ldw),
        (event(Events::CUTIN), Scene::Cutin),
        (event(Events::LANE_BLOCKED), Scene::LaneBlocked),
        (event(Events::RESUME), Scene::Resume),
        (
            Signals {
                a_ego: -3.,
                ..driving()
            },
            Scene::HardBrake,
        ),
        (
            Signals {
                left_blinker: true,
                right_blinker: true,
                ..driving()
            },
            Scene::Hazard,
        ),
    ] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, phone, 1.);
        now += DT;
        assert_eq!(d.step(now, driving()).scene, Scene::Phone);
        now += DT;
        assert_eq!(d.step(now, s).scene, scene);
        let after = run(&mut d, &mut now, driving(), 4.);
        assert!(after.iter().all(|o| o.scene != Scene::Phone), "{scene:?}");
    }
}

/// The brake hold lets go 0.05 to 0.25 s before the car rolls, and the radar jumps between two cars.
#[test]
fn the_hold_leads_straight_into_go_and_the_lead_survives_a_radar_jump() {
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, stopped(true), 5.);
    let out = run(&mut d, &mut now, stopped(false), 0.25);
    assert!(out.iter().all(|o| o.scene == Scene::Hold));
    assert_eq!(d.step(now + DT, driving()).scene, Scene::Go);
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, stopped(true), 5.);
    let out = run(&mut d, &mut now, stopped(false), 0.5);
    assert_eq!(last(&out).scene, Scene::Stop);

    let near = Signals {
        lead: true,
        lead_d: 14.,
        ..driving()
    };
    let far = Signals {
        lead_d: 30.,
        ..near
    };
    let (mut d, mut now) = settled();
    assert_eq!(d.step(now + DT, near).scene, Scene::Lead);
    now += DT;
    for _ in 0..5 {
        for s in [far, near] {
            let out = run(&mut d, &mut now, s, 0.2);
            assert!(out.iter().all(|o| o.scene == Scene::Lead));
        }
    }
    assert_eq!(last(&run(&mut d, &mut now, far, 0.5)).scene, Scene::Cruise);
}

#[test]
fn dm_extension_resets_with_clock_or_mode() {
    for time in [6.9, 8.1, f64::NAN] {
        let (mut d, _) = settled();
        look_at(
            &mut d,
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
        look_at(
            &mut d,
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
    // the styles run in a seeded order (item #823); over a minute the tracked cruise shows several,
    // the close lead always the same open look
    let (mut widths, mut lowers) = (Vec::new(), Vec::new());
    for i in 0..1200 {
        let t = i as f32 * 0.05;
        for scene in [Scene::Cruise, Scene::Lead] {
            let out = Output {
                scene,
                t,
                speed_dir: 1,
                variety: 0,
                pass: None,
                signals: driving(),
                overlays: Overlays {
                    focus: true,
                    ..Default::default()
                },
            };
            let eyes = targets(&out, &DAY);
            assert!(eyes.face[F::Gy as usize] < 0.);
            let (width, lower) = (eyes.face[F::Ew as usize], eyes.face[F::LidB as usize]);
            if scene == Scene::Cruise {
                if !widths.contains(&width) {
                    widths.push(width);
                }
                if !lowers.contains(&lower) {
                    lowers.push(lower);
                }
            } else {
                assert_eq!(width, 66. * 0.96);
                assert_eq!(lower, 0.);
            }
        }
    }
    assert!(widths.len() >= 3, "{widths:?}");
    assert!(lowers.contains(&0.10), "{lowers:?}");
}

fn stopped(hold: bool) -> Signals {
    Signals {
        standstill: true,
        v_ego: 0.,
        brake_hold: hold,
        ..driving()
    }
}

#[test]
fn stop_closes_smoothly_from_twenty_seconds_even_across_hold() {
    for hold in [false, true] {
        let (mut d, mut now) = settled();
        let mut rig = Rig::new();
        for i in 0..=500 {
            now += DT;
            let out = d.step(now, stopped(hold ^ (200..420).contains(&i)));
            assert!(matches!(out.scene, Scene::Stop | Scene::Hold));
            let t = targets(&out, &DAY);
            assert!(t.resting && t.wake_age.is_none());
            rig.update(DT as f32, out.t, t);
            assert_eq!(rig.v(F::LidT), 0.);
            if i < 400 {
                assert_eq!(t.sleep, None);
            } else {
                let pose = t.sleep.expect("dozing");
                let expected = match i {
                    400 => Some(0.0),
                    408 | 433 | 490.. => Some(1.0),
                    420 => Some(0.24),
                    450 => Some(0.56),
                    _ => None,
                };
                if let Some(k) = expected {
                    assert!((pose.closure - k).abs() < 1e-5);
                }
                if i <= 490 {
                    assert_eq!(pose.pitch, 0.0);
                }
            }
            assert_eq!(rig.prop(p::EXCL), 0.);
        }
    }
}

fn eye_bounds(painter: &mut Painter, rig: &Rig, clock: f32) -> [(f32, usize); 2] {
    let mut image = Raster::new(536, 240);
    painter
        .paint(
            &mut Pen {
                draw: &mut *image,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            },
            rig,
            &DAY,
            clock,
            None,
        )
        .expect("paint eyes");
    // The right eye's sleep letters end above row 110, outside the closed eyelid.
    [(156, 280), (285, 414)].map(|(left, right)| {
        let start = if left == 285 && rig.targets.zzz_age.is_some() {
            110
        } else {
            40
        };
        let mut rows =
            (start..190).filter(|y| (left..right).any(|x| image.px[y * 536 + x][1] > 180.0));
        let top = rows.next().expect("visible eye");
        let bottom = rows.next_back().expect("visible closed line");
        ((top + bottom) as f32 * 0.5, bottom - top)
    })
}

#[test]
fn blinks_keep_each_visible_eye_centered() {
    for scene in [Scene::Stop, Scene::Hold, Scene::Cruise] {
        let out = Output {
            scene,
            t: 1.0,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: driving(),
            overlays: Overlays::default(),
        };
        let mut rig = Rig::new();
        let mut pose = targets(&out, &DAY);
        pose.face[F::LidT as usize] = 0.34;
        pose.face[F::Gx as usize] = 12.0;
        pose.face[F::Gy as usize] = 6.0;
        if scene == Scene::Cruise {
            pose.face[F::LidB as usize] = 0.24;
            pose.face[F::Asym as usize] = 0.6;
            pose.face[F::Tilt as usize] = -0.3;
        }
        rig.update(0.0, out.t, pose);
        // life's blink scheduler drives the lids: sample a closing, a deep and a shut frame
        for phase in [0.45, 0.2, 0.0] {
            let mut bounds = |inhibit| {
                rig.targets.acquiring = inhibit;
                rig.life.openness = phase;
                eye_bounds(&mut Painter::new(), &rig, 1.0)
            };
            for ((mid, h), (open_mid, open_h)) in bounds(false).into_iter().zip(bounds(true)) {
                assert!(
                    (mid - open_mid).abs() <= 1.0,
                    "{scene:?} {phase}: {mid} vs {open_mid}"
                );
                assert!(h + 6 < open_h, "{scene:?} {phase}: {h} vs {open_h}");
            }
        }
    }
}

#[test]
fn stop_sleep_continues_an_interrupted_double_blink() {
    let (mut d, now) = settled();
    let mut out = d.step(now + DT, stopped(true));
    let mut rig = Rig::new();
    let mut painter = Painter::new();
    let mut previous = None;
    let mut center = 0.0;
    for i in -1..=364 {
        let dt = i as f32 / 20.0;
        out.overlays.stopped_secs = 20.0 + dt;
        rig.update(0.05, out.t, targets(&out, &DAY));
        if i == -1 {
            // the second dip of a double blink, as life draws it
            rig.life.openness = 0.45;
        }
        let [left, right] = eye_bounds(&mut painter, &rig, 6.87 * 1.7 + dt);
        let mid = (left.0 + right.0) * 0.5;
        let height = left.1;
        let pose = rig.targets.sleep.unwrap_or_default();
        let delta = 128.0 * (1.0 - 0.045 * pose.pitch) * pose.roll.sin();
        // The outer tips of the mirrored arcs have opposite slopes. After roll,
        // the bounding boxes can differ by the tip rise plus one raster row.
        assert!((right.0 - left.0 - delta).abs() <= 1.0 + 1.5 * pose.pitch);
        if i == -1 {
            center = mid;
            assert!((17..70).contains(&height));
        }
        if i <= 90 {
            assert!((mid - center).abs() <= 1.0);
        }
        match i {
            0 => assert_eq!(previous, Some(height)),
            8 | 33 => assert!((11..=15).contains(&height)),
            20 => assert!((55..=72).contains(&height)),
            50 => assert!((35..=49).contains(&height)),
            51..=90 => assert!(height <= previous.unwrap() + 1),
            _ => {}
        }
        if i >= 90 {
            for h in [left.1, right.1] {
                assert!(
                    (10..=16 + (30.0 * pose.roll).ceil() as usize).contains(&h),
                    "{dt}: {h}"
                );
            }
            let mid = mid - pose.breath;
            match i - 90 {
                22 | 94 => assert!((5.0..=9.0).contains(&(mid - center))),
                27..=34 | 99..=106 => assert!((19.0..=23.0).contains(&(mid - center))),
                0 | 55..=72 | 127..=144 => assert!((mid - center).abs() <= 1.0),
                169 => assert!((9.0..=13.0).contains(&(mid - center))),
                194.. => {
                    assert!((19.0..=23.0).contains(&(mid - center)));
                    assert!((6.0..=10.0).contains(&(right.0 - left.0)));
                }
                _ => {}
            }
        }
        previous = Some(height);
    }
}

#[test]
fn stop_time_survives_hold_and_temporary_light() {
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, stopped(false), 3.);
    run(&mut d, &mut now, stopped(true), 4.);
    let light = Signals {
        traffic: 1,
        ..stopped(false)
    };
    let o = last(&run(&mut d, &mut now, light, 2.));
    assert_eq!(o.scene, Scene::TrafficLight);
    assert!(!targets(&o, &DAY).resting);
    let o = d.step(now + DT, stopped(false));
    assert_eq!(o.overlays.stopped_secs, 9.);
    for traffic in [1, 2] {
        let o = last(&run(&mut d, &mut now, Signals { traffic, ..light }, 16.));
        let t = targets(&o, &DAY);
        assert_eq!(t.sleep.unwrap().closure, 1.0);
        assert_eq!(t.light_green, traffic == 2);
        assert_eq!(t.props[p::I_LIGHT], 1.);
    }
    run(&mut d, &mut now, stopped(true), 0.5);
    let green = d.step(
        now + DT,
        Signals {
            traffic: 2,
            ..light
        },
    );
    let t = targets(&green, &DAY);
    assert!(t.light_green && t.psc.is_none());
    assert_eq!(t.sleep.unwrap().closure, 1.);
}

#[test]
fn stop_timer_restarts_on_missing_car_offroad_and_clock_discontinuity() {
    for (s, delta) in [
        (
            Signals {
                car_fresh: false,
                ..stopped(false)
            },
            DT,
        ),
        (
            Signals {
                started: false,
                ..stopped(false)
            },
            DT,
        ),
        (driving(), DT),
        (stopped(false), -0.1),
        (stopped(false), 2.),
    ] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, stopped(false), 10.);
        assert_eq!(d.step(now + delta, s).overlays.stopped_secs, 0.);
        assert!(
            d.step(now + delta + DT, stopped(true))
                .overlays
                .stopped_secs
                <= 0.051
        );
    }
}

#[test]
fn stop_wakes_once_per_forward_launch() {
    for hz in [20, 30] {
        let dt = 1.0 / hz as f64;
        for secs in [
            20.25, 21.7, 23.55, 25.95, 26.8, 29.3, 30.3, 32.95, 34.2, 90.0,
        ] {
            let (mut d, now) = settled();
            let mut rig = Rig::new();
            let mut painter = Painter::new();
            let mut low = f32::MAX;
            let mut high = f32::MIN;
            let frames = (secs / dt).round() as usize;
            for i in 0..=frames {
                let out = d.step(now + i as f64 * dt, stopped(i > hz * 5));
                rig.update(dt as f32, out.t, targets(&out, &DAY));
                if i >= hz * 342 / 10 {
                    let pose = rig.targets.sleep.unwrap();
                    assert_eq!((pose.closure, pose.pitch), (1.0, 1.0));
                    assert!((pose.roll.to_degrees() - 3.5).abs() < 0.001);
                    low = low.min(pose.breath);
                    high = high.max(pose.breath);
                }
            }
            if secs == 90.0 {
                assert!((high - low - 3.6).abs() < 0.01);
            }
            let pose = rig.targets.sleep.unwrap();
            let before = eye_bounds(&mut painter, &rig, 10.);
            let mut previous = pose.closure;
            for i in 0..hz * 2 {
                let out = d.step(now + (frames + 1 + i) as f64 * dt, driving());
                rig.update(dt as f32, out.t, targets(&out, &DAY));
                let waking = i < hz * 3 / 5;
                assert_eq!(rig.targets.wake_age.is_some(), waking);
                assert_eq!(rig.prop(p::EXCL) > 0., i > 0 && waking);
                let current = rig.targets.sleep.unwrap_or_default();
                assert!(current.closure <= previous);
                previous = current.closure;
                if i == 0 {
                    assert_eq!(current, pose);
                    assert_eq!(eye_bounds(&mut painter, &rig, 10. + dt as f32), before);
                    assert_eq!(rig.v(F::Eh), 76.);
                } else if i == hz / 10 {
                    assert!((current.closure - pose.closure * 0.5).abs() < 1e-5);
                    assert!((rig.v(F::Eh) - 85.).abs() < 0.01);
                    assert!(current.pitch >= 0.85 * pose.pitch);
                } else if i == hz / 5 {
                    assert_eq!(current.closure, 0.);
                    assert_eq!(rig.v(F::Eh), 94.);
                    assert_eq!(rig.prop(p::EXCL), 1.);
                } else if i == hz * 3 / 10 && pose.pitch > 0. {
                    assert!(current.pitch < 0. && current.pitch > -0.13);
                } else if !waking {
                    assert!(rig.targets.sleep.is_none());
                }
            }
        }
    }
}

#[test]
fn stop_wake_requires_fresh_motion_and_yields_to_warnings() {
    for (secs, s) in [
        (19.95, driving()),
        (
            21.,
            Signals {
                car_fresh: false,
                ..driving()
            },
        ),
        (
            21.,
            Signals {
                gear: Gear::Reverse,
                ..driving()
            },
        ),
        (
            21.,
            Signals {
                v_ego: 0.,
                ..driving()
            },
        ),
        (
            25.95,
            Signals {
                fcw: true,
                ..driving()
            },
        ),
        (
            21.,
            Signals {
                dm_level: 2,
                ..driving()
            },
        ),
    ] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, stopped(false), secs);
        let out = d.step(now + DT, s);
        assert!(targets(&out, &DAY).wake_age.is_none());
        if s.fcw {
            assert_eq!(out.scene, Scene::Fcw);
        } else if s.dm_level == 2 {
            assert_eq!(out.scene, Scene::Distracted);
        }
        assert!(d.step(now + 2. * DT, driving()).overlays.wake_age.is_none());
    }
}

#[test]
fn stop_lead_departure_does_not_wake_or_interrupt_nods() {
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, stopped(false), 24.5);
    let mut departed = false;
    for i in 0..45 {
        now += DT;
        let out = d.step(
            now,
            Signals {
                lead: true,
                lead_d: 6. + i as f32 * 0.1,
                lead_v: 2.,
                radar_frame: Some(i),
                lead_track: 3,
                ..stopped(false)
            },
        );
        let t = targets(&out, &DAY);
        assert_eq!(t.props[p::EXCL], 0.);
        departed |= out.overlays.depart > 0.;
        assert_eq!(t.sleep.unwrap().closure, 1.0);
        assert_eq!(t.face[F::Eh as usize], 76.);
        if i == 28 {
            assert_eq!(t.sleep.unwrap().pitch, 1.0);
        }
    }
    assert!(departed);
}

fn camera() -> Signals {
    Signals {
        source: Source::Hda,
        desired_speed: 60.,
        set_kph: 80.,
        camera_limit: 50,
        road_limit: 70,
        ..driving()
    }
}

#[test]
fn camera_needs_a_limit_under_the_set_speed_and_control_of_the_car() {
    let c = camera();
    for s in [
        Signals {
            source: Source::None,
            ..c
        },
        Signals {
            source: Source::Bump,
            ..c
        },
        Signals {
            source: Source::School,
            ..c
        },
        Signals { set_kph: 60., ..c },
        Signals {
            car_fresh: false,
            ..c
        },
        Signals {
            standstill: true,
            ..c
        },
        Signals {
            enabled: false,
            ..c
        },
        Signals {
            long_active: false,
            ..c
        },
        Signals {
            started: false,
            ..c
        },
    ] {
        let (mut d, now) = settled();
        let o = d.step(now + DT, s);
        assert_ne!(o.scene, Scene::Cam);
        for out in [o, frame(Scene::Speedup, s, 1.)] {
            assert_eq!(targets(&out, &DAY).props[p::I_CAM], 0.);
        }
    }
}

#[test]
fn camera_stays_visible_across_rolling_targets_and_return_to_eyes() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    let mut c = camera();
    for i in 0..110 {
        if i == 6 || i == 16 {
            c.desired_speed -= 1.;
        }
        now += DT;
        let o = d.step(now, c);
        let t = targets(&o, &DAY);
        assert_eq!(t.props[p::I_CAM], 1., "{i} {:?}", o.scene);
        assert_eq!(t.props[p::LIMIT], 1.);
        assert_eq!(t.limit, 50);
        assert_eq!(t.props[p::I_DOWN] + t.props[p::I_UP], 0.);
        if i == 16 {
            assert_eq!(o.scene, Scene::Cam);
            assert_eq!(t.val, 58);
        }
        if i == 109 {
            assert_eq!(o.scene, Scene::Cam);
            assert_eq!(t.face[F::Nm as usize], 0.);
        }
        rig.update(DT as f32, now as f32, t);
    }
    let o = d.step(now + DT, driving());
    rig.update(DT as f32, now as f32, targets(&o, &DAY));
    assert_eq!(rig.prop(p::I_CAM), 0.);
}

#[test]
fn camera_yields_to_fcw_and_replaces_old_arrow_without_overlap() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    rig.update(0., 0., targets(&frame(Scene::Speedup, driving(), 1.), &DAY));
    assert_eq!(rig.prop(p::I_UP), 1.);
    let out = last(&run(&mut d, &mut now, camera(), 0.5));
    rig.update(0.1, 0.1, targets(&out, &DAY));
    assert_eq!(rig.prop(p::I_UP), 0.);
    assert!(rig.prop(p::I_CAM) > 0.);
    let out = d.step(
        now + DT,
        Signals {
            fcw: true,
            ..camera()
        },
    );
    assert_eq!(out.scene, Scene::Fcw);
    rig.update(0.05, 0.15, targets(&out, &DAY));
    assert_eq!(rig.prop(p::I_CAM), 0.);
}
#[test]
fn sustained_blind_spot_owns_gaze_through_turns_side_changes_and_release() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    for (left, right, want, secs) in [
        (true, false, -30., 11.),
        (false, true, 30., 11.),
        (true, true, 0., 1.5),
        (true, false, -30., 1.5),
        (false, false, 0., 1.5),
    ] {
        let s = Signals {
            left_blindspot: left,
            right_blindspot: right,
            steering_deg: if left || right { want * 6. } else { 0. },
            ..driving()
        };
        let prev = rig.v(F::Gx);
        for (i, o) in run(&mut d, &mut now, s, secs).iter().enumerate() {
            assert_eq!(
                o.scene,
                if left || right {
                    Scene::Bsd
                } else {
                    Scene::Cruise
                }
            );
            let t = targets(o, &DAY);
            let gx = t.face[F::Gx as usize];
            // Checking ahead between glances, or looking left and right for cars on both sides, moves
            // the gaze. It never points away from the only car.
            if left != right {
                let ahead = o.overlays.bsd_look == BsdLook::Glance
                    && (0.85..1.55).contains(&(o.overlays.bsd_age % 4.));
                assert!(if ahead { gx == 0. } else { gx * want >= 15. * 30. });
            } else if !left {
                assert_eq!(gx, 0.);
            }
            rig.update(DT as f32, o.t, t);
            if i == 0 && prev != 0. {
                assert!((rig.v(F::Gx) - prev).abs() < 15.);
            }
        }
        let want = if left == right { 0. } else { rig.targets.face[F::Gx as usize] };
        // released, plain cruising adds life's sub-pixel fixation drift (item #823); taken, the gaze may
        // still be settling after a glance
        let tolerance = 0.7;
        assert!((rig.v(F::Gx) - want).abs() < tolerance, "{}", rig.v(F::Gx));
    }
}

#[test]
fn blind_spot_overrides_ordinary_lead_gaze_but_yields_to_dm_and_fcw() {
    let b = Signals {
        left_blindspot: true,
        ..driving()
    };
    for (s, scene) in [
        (
            Signals {
                lead: true,
                lead_d: 8.,
                lead_v: -2.,
                ..b
            },
            Scene::Lead,
        ),
        (Signals { dm_pose: true, ..b }, Scene::DmLook),
        (Signals { fcw: true, ..b }, Scene::Fcw),
    ] {
        let (mut d, mut now) = settled();
        let o = last(&run(&mut d, &mut now, s, 1.));
        assert_eq!(o.scene, scene);
        let gx = targets(&o, &DAY).face[F::Gx as usize];
        if scene == Scene::Lead {
            // The same look as on a free road.
            let free = last(&run(&mut settled().0, &mut settled().1, b, 1.));
            let mut want = targets(&free, &DAY).face;
            want[F::Lead as usize] = targets(&o, &DAY).face[F::Lead as usize];
            assert_eq!(targets(&o, &DAY).face, want);
            assert_eq!(o.overlays.bsd_age, free.overlays.bsd_age);
        } else {
            let mut control = o;
            control.overlays.bsd_left = false;
            control.signals.left_blindspot = false;
            assert_eq!(gx, targets(&control, &DAY).face[F::Gx as usize]);
        }
    }
}

/// Every car beside gets another look than the last one, whole from the first frame, on a free road and
/// behind a car. A signal that only blinks is the same car, and a car nobody saw the face watch
/// (hidden by a warning) uses up no look.
#[test]
fn each_new_blind_spot_car_gets_the_next_look_at_once() {
    use BsdLook::{Doubt, Glance, Watch};
    let lead = Signals {
        lead: true,
        lead_d: 18.,
        ..driving()
    };
    for base in [driving(), lead] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, base, 3.);
        let left = Signals {
            left_blindspot: true,
            ..base
        };
        let right = Signals {
            right_blindspot: true,
            ..base
        };
        let both = Signals {
            right_blindspot: true,
            ..left
        };
        let mut visit = |s: Signals, secs: f64, gap: f64| {
            let seen = run(&mut d, &mut now, s, secs);
            run(&mut d, &mut now, base, gap);
            seen
        };
        for (s, side, want) in [
            (left, -1., Watch),
            (left, -1., Glance),
            (left, -1., Doubt),
            (right, 1., Watch),
            (left, -1., Glance),
            (right, 1., Doubt),
        ] {
            let seen = visit(s, 5., 1.5);
            assert!(seen.iter().all(|o| o.overlays.bsd_look == want));
            let first = targets(&seen[0], &DAY);
            let pose = [F::LidT, F::Gx, F::Sx].map(|k| first.face[k as usize]);
            assert_eq!(
                (pose, first.bsd_mood.question),
                match want {
                    Watch => ([0.3, 30. * side, 0.], false),
                    Glance => ([0., 16. * side, 20. * side], false),
                    Doubt => ([0., 15. * side, 24. * side], true),
                }
            );
            if want == Doubt {
                let held = |o: &Output| targets(o, &DAY).bsd_mood == first.bsd_mood;
                assert!(seen.iter().all(held), "no wait and no second phase");
            }
        }
        let looks = |seen: &[Output]| seen[0].overlays.bsd_look;
        assert_eq!(looks(&visit(left, 2., 0.3)), Watch);
        assert_eq!(looks(&visit(left, 2., 1.5)), Watch, "it only blinked");
        let fcw = Signals { fcw: true, ..left };
        visit(fcw, 1., 4.);
        let sweat = last(&visit(both, 3., 1.5));
        assert!(targets(&sweat, &DAY).bsd_mood.drop);
        assert_eq!(looks(&visit(right, 2., 1.5)), Glance, "none was spent unseen");
    }
}

mod extra_cues {
    use super::*;

    fn bump(speed: f32) -> Signals {
        Signals {
            source: Source::Bump,
            desired_speed: speed,
            v_cruise: 50.,
            set_kph: 50.,
            road_limit: 70,
            v_ego: 16.,
            ..driving()
        }
    }

    fn settled_at_fifty() -> (Director, f64) {
        let mut d = Director::new();
        let mut now = 0.;
        run(
            &mut d,
            &mut now,
            Signals {
                source: Source::None,
                ..bump(50.)
            },
            6.,
        );
        (d, now)
    }

    #[test]
    fn bump_candidates_never_raise_display_and_do_not_change_road_limit_or_ego() {
        let (mut d, mut now) = settled_at_fifty();
        let mut rig = Rig::new();
        let mut slowed = 50.;
        for speed in [70., 50., 49., 25., 70., 25., 50.] {
            let s = bump(speed);
            let returning = std::mem::replace(&mut slowed, speed) < 50. && speed >= 50.;
            if returning {
                // The bump still stands in for a gap this short.
                let held = run(&mut d, &mut now, s, 0.3);
                assert!(held.iter().all(|o| o.scene == Scene::Bump));
            }
            for o in run(&mut d, &mut now, s, 0.4) {
                let active = speed < 50.;
                assert_eq!(o.scene == Scene::Bump, active);
                assert_eq!(o.overlays.corner, Corner::Speed { slowing: active });
                assert_eq!(o.signals.v_ego, 16.);
                let t = targets(&o, &DAY);
                assert_eq!(t.limit, 70);
                assert_eq!(t.val, speed.min(50.) as i32);
                assert_eq!(t.props[p::I_BUMP] > 0., active);
                assert_eq!(t.face[F::Nm as usize] > 0., active);
                rig.update(DT as f32, o.t, t);
                if !active {
                    assert_eq!(rig.prop(p::I_BUMP), 0.);
                }
            }
        }
    }

    #[test]
    fn bump_needs_a_valid_set_speed_and_control_of_the_car() {
        let b = bump(25.);
        for s in [
            Signals { set_kph: 0., ..b },
            Signals { set_kph: 255., ..b },
            Signals {
                set_kph: f32::NAN,
                ..b
            },
            Signals {
                long_active: false,
                ..b
            },
            Signals {
                standstill: true,
                ..b
            },
            Signals {
                car_fresh: false,
                ..b
            },
            bump(0.),
        ] {
            assert!(!s.bump_braking());
            let (mut d, now) = settled_at_fifty();
            let o = d.step(now + DT, s);
            assert_ne!(o.scene, Scene::Bump);
            // Stopped under the bump's target, the target and set speed stay in the corner.
            let pair = Corner::Speed { slowing: true };
            assert_eq!(o.overlays.corner == pair, s.standstill, "{s:?}");
        }
    }

    #[test]
    fn camera_and_bump_swap_without_an_intermediate_set_speed_or_shared_icon() {
        let (mut d, mut now) = settled_at_fifty();
        let mut rig = Rig::new();
        for (source, speed) in [
            (Source::Hda, 45.),
            (Source::Hda, 40.),
            (Source::Bump, 25.),
            (Source::Hda, 35.),
        ] {
            let s = Signals {
                source,
                camera_limit: 30,
                ..bump(speed)
            };
            for o in run(&mut d, &mut now, s, 0.4) {
                rig.update(DT as f32, o.t, targets(&o, &DAY));
                assert_eq!(rig.targets.val, speed as i32);
                assert_eq!(rig.prop(p::I_CAM) > 0., source == Source::Hda);
                assert_eq!(rig.prop(p::I_BUMP) > 0., source == Source::Bump);
                assert_eq!(rig.prop(p::I_UP), 0.);
                assert_eq!(rig.prop(p::LIMIT), rig.prop(p::I_CAM));
            }
        }
    }

    #[test]
    fn hazards_blinker_reversal_release_and_lane_tail() {
        let (mut d, mut now) = settled();
        let mut rig = Rig::new();
        for (l, r, lane, side) in [
            (true, false, false, -1),
            (false, true, false, 1),
            (false, false, false, 0),
            (false, true, false, 1),
            (true, true, false, 0),
            (false, false, false, 0),
            (false, true, true, 1),
            (false, false, true, 0),
        ] {
            let s = Signals {
                left_blinker: l,
                right_blinker: r,
                left_blindspot: true,
                lane_change: lane,
                ..driving()
            };
            for o in run(&mut d, &mut now, s, 0.4) {
                rig.update(DT as f32, o.t, targets(&o, &DAY));
                assert_eq!(rig.targets.chev_side, side);
                assert_eq!(rig.prop(p::CHEV) > 0., side != 0);
                assert_eq!(rig.prop(p::HZ) > 0., l && r);
                assert!(rig.targets.bsd.0);
                if l && r {
                    assert_eq!(o.scene, Scene::Hazard);
                }
                if !lane && l != r {
                    assert_eq!(rig.targets.face[F::Gx as usize], -30.);
                }
            }
        }
    }

    #[test]
    fn hazards_render_both_sides_and_clear_without_a_ghost() {
        let (director, _) = settled();
        let mut face = FaceView::new();
        face.player.director = director;
        let mut raster = Raster::new(W as usize, H as usize);
        let rect = Rect {
            x: 0.,
            y: 0.,
            width: W,
            height: H,
        };
        // Measure inward from each edge. The last lit column tracks the arrow even
        // when the tip has left the viewport. Exclude the eyes and the set speed.
        let amber = |r: &Raster, right: bool| {
            let (mut pixels, mut peak) = (0, 0_f32);
            // Count even faint residual light, but measure geometry on the stroke itself.
            let mut columns = [0_f32; 96];
            let mut rows = [0_f32; 61];
            for y in 60..180_usize {
                for (inset, column) in columns.iter_mut().enumerate() {
                    let x = if right { r.w - 1 - inset } else { inset };
                    let [red, green, blue, _] = r.px[y * r.w + x];
                    if red > 15. && green > 0.53 * red && green < 0.88 * red && blue < 0.47 * red {
                        pixels += 1;
                        peak = peak.max(red);
                        *column = column.max(red);
                        let line = y.abs_diff(120);
                        rows[line] = rows[line].max(red);
                    }
                }
            }
            // The software raster includes both triangles on a shared edge.
            // Even two 28% halo samples stay below 60% of the lit stroke.
            let body = |v: &f32| *v > 0.6 * peak;
            let edge = columns.iter().rposition(body).unwrap_or(0);
            let height = rows.iter().rposition(body).unwrap_or(0);
            (pixels, peak, edge, height)
        };
        let mut frame = 0;
        face.player.clock = 11.6;
        let mut draw = |left, right, fcw| {
            let s = Signals {
                left_blinker: left,
                right_blinker: right,
                fcw,
                ..driving()
            };
            raster.px.fill([0., 0., 0., 1.]);
            raster.calls = 0;
            raster.texts.clear();
            face.render_signals(s, rect, 6. + frame as f64 * DT, &mut raster)
                .expect("blinkers");
            frame += 1;
            [amber(&raster, false), amber(&raster, true)]
        };
        for _ in 0..8 {
            draw(false, false, false);
        }
        for sides in [[true, true], [true, false], [false, true]] {
            let mut last = [(0, 0., 0, 0); 2];
            let (mut bright, mut dim) = (false, false);
            for i in 0..39 {
                let bands = draw(sides[0], sides[1], false);
                if sides == [true, true] {
                    assert_eq!(bands[0].2, bands[1].2);
                    // Interpolated light is blended in floating point. Compare display bytes.
                    assert_eq!(bands[0].1.round(), bands[1].1.round());
                }
                for (active, (pixels, peak, edge, height)) in sides.into_iter().zip(bands) {
                    if !active {
                        assert_eq!(pixels, 0);
                    } else if i == 0 {
                        assert!(pixels > 0 && height < 16);
                        assert!(edge.abs_diff(if sides[0] && sides[1] { 45 } else { 88 }) <= 1);
                    } else if i == 4 {
                        assert!(height > if sides[0] && sides[1] { 30 } else { 42 });
                    } else if i >= 7 {
                        assert!(pixels > 200);
                        // Hazards stand still; a lane change glides up to 4 px outwards per sweep.
                        let band = if sides[0] && sides[1] {
                            45..=47
                        } else {
                            82..=88
                        };
                        assert!(band.contains(&edge), "{edge}");
                        // The round caps extend 4.5 px past the 24 / 26 px centreline.
                        assert!(
                            height.abs_diff(if sides[0] && sides[1] { 28 } else { 30 }) <= 1,
                            "{sides:?} {i} {bands:?}"
                        );
                        bright |= peak > 200.;
                        dim |= peak < 80.;
                    }
                }
                last = bands;
            }
            assert!(bright && dim);
            for i in 1..=9 {
                let bands = draw(false, false, false);
                for ((active, before), (pixels, peak, edge, _)) in
                    sides.into_iter().zip(last).zip(bands)
                {
                    if active && i < 4 {
                        assert!(pixels > 0 && edge < before.2);
                        assert!(peak <= before.1 + 1.);
                        if i == 3 {
                            assert!(peak < before.1);
                        }
                    } else {
                        assert_eq!(pixels, 0, "ghost after {i} frames");
                    }
                }
                last = bands;
            }
        }
        // Release in the dim phase just before the next bright pulse.
        for _ in 0..16 {
            draw(true, true, false);
        }
        for _ in 0..3 {
            let bands = draw(false, false, false);
            assert!(bands.iter().all(|b| b.0 > 0 && b.1 < 80.));
        }
        // Re-activation reverses the exit. Switching replaces the old group immediately.
        for _ in 0..8 {
            draw(true, true, false);
        }
        for (left, right) in [(true, false), (false, true), (true, true), (false, true)] {
            for _ in 0..8 {
                let [l, r] = draw(left, right, false);
                assert_eq!((l.0 > 0, r.0 > 0), (left, right));
            }
        }
        let [_, r] = draw(false, false, false);
        assert!(r.0 > 0);
        let [_, r] = draw(false, false, true);
        assert_eq!(r.0, 0);
    }
}

/// `driving()` with the given axes; `enabled` follows either axis.
fn axes(lat: bool, long: bool, events: u32) -> Signals {
    Signals {
        enabled: lat || long,
        lat_active: lat,
        long_active: long,
        events: Events(events),
        ..driving()
    }
}

#[test]
fn steering_override_turns_the_eyes_warm_at_once_and_release_follows_the_lateral_axis() {
    for (lat, long) in [(true, true), (true, false), (false, true), (false, false)] {
        let (mut d, mut now) = settled();
        let before = last(&run(&mut d, &mut now, axes(lat, long, 0), 4.0));
        let auto = if lat { DAY.eye_on } else { DAY.eye };
        assert_eq!(targets(&before, &DAY).colors[0], auto);

        // every frame from the first one: no alternation however long the driver holds the wheel
        for o in run(
            &mut d,
            &mut now,
            axes(lat, long, Events::STEER_OVERRIDE),
            6.0,
        ) {
            // Driving by hand has no control to override.
            let want = if lat || long {
                Scene::SteerOverride
            } else {
                Scene::Ready
            };
            assert_eq!(o.scene, want);
            assert_eq!(
                targets(&o, &DAY).colors[0],
                DAY.eye,
                "lat={lat} long={long}"
            );
        }
        let released = d.step(now + DT, axes(lat, long, 0));
        assert_eq!(
            targets(&released, &DAY).colors[0],
            auto,
            "lat={lat} long={long}"
        );
    }

    // lateral control ended during the override: release must not bring the automatic colour back
    let (mut d, mut now) = settled();
    run(
        &mut d,
        &mut now,
        axes(true, true, Events::STEER_OVERRIDE),
        1.0,
    );
    let o = last(&run(&mut d, &mut now, axes(false, true, 0), 1.0));
    assert_eq!(targets(&o, &DAY).colors[0], DAY.eye);
}

#[test]
fn gas_override_expression_needs_engagement() {
    // the pedal drops longActive while engagement holds, so both values must keep the expression
    for (lat, long) in [(true, true), (true, false), (false, true), (false, false)] {
        let (mut d, mut now) = settled();
        let s = Signals {
            enabled: true,
            ..axes(lat, long, Events::GAS_OVERRIDE)
        };
        let o = last(&run(&mut d, &mut now, s, 4.0));
        assert_eq!(o.scene, Scene::GasOverride, "lat={lat} long={long}");
        assert_eq!(targets(&o, &DAY).face[F::LidB as usize], 0.35);
    }

    // disengaged: frame for frame the same face as without the pedal
    let play = |events| {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, axes(false, false, events), 8.0)
            .iter()
            .map(|o| (o.scene, targets(o, &DAY)))
            .collect::<Vec<_>>()
    };
    let pedal = play(Events::GAS_OVERRIDE);
    assert_eq!(pedal.last().map(|(scene, _)| *scene), Some(Scene::Ready));
    assert!(pedal == play(0));
}

#[test]
fn overrides_together_and_under_higher_priority_scenes() {
    let both = Events::GAS_OVERRIDE | Events::STEER_OVERRIDE;
    let settle = |s: Signals| {
        let (mut d, mut now) = settled();
        let o = last(&run(&mut d, &mut now, s, 4.0));
        (o.scene, targets(&o, &DAY).colors[0])
    };
    assert_eq!(
        settle(axes(true, false, both)),
        (Scene::GasOverride, DAY.eye)
    );
    assert_eq!(settle(axes(false, false, both)), (Scene::Ready, DAY.eye));

    let base = axes(true, true, 0);
    for (scene, s) in [
        (
            Scene::Aeb,
            Signals {
                events: Events(Events::AEB),
                ..base
            },
        ),
        (Scene::Fcw, Signals { fcw: true, ..base }),
        (
            Scene::Takeover,
            Signals {
                critical: true,
                ..base
            },
        ),
        (
            Scene::SteerSat,
            Signals {
                events: Events(Events::STEER_SAT),
                ..base
            },
        ),
        (
            Scene::Distracted,
            Signals {
                dm_vision: true,
                dm_level: 2,
                ..base
            },
        ),
        (
            Scene::HardBrake,
            Signals {
                a_ego: -4.0,
                ..base
            },
        ),
    ] {
        let (plain, colour) = settle(s);
        assert_eq!(plain, scene);
        let (overridden, held) = settle(Signals {
            events: Events(s.events.0 | both),
            ..s
        });
        assert_eq!(overridden, scene);
        // a warning keeps its own colour; only the automatic-steering mint gives way
        let want = if colour == DAY.eye_on {
            DAY.eye
        } else {
            colour
        };
        assert_eq!(held, want, "{scene:?}");
    }
}

const MODES: [(DriveMode, [f32; 3]); 4] = [
    (DriveMode::Normal, DAY.eye_on),
    (DriveMode::Safe, DAY.eye_safe),
    (DriveMode::High, DAY.eye_high),
    (DriveMode::Eco, DAY.eye_eco),
];

#[test]
fn driving_mode_follows_the_planner_numbering_and_falls_back_to_normal() {
    // plannerd::driving_mode: 1 Eco, 2 Safe, 3 Normal, 4 High; 0 is an unset field
    for (value, mode) in [
        (2, DriveMode::Safe),
        (3, DriveMode::Normal),
        (4, DriveMode::High),
        (1, DriveMode::Eco),
        (0, DriveMode::Normal),
        (5, DriveMode::Normal),
        (-1, DriveMode::Normal),
    ] {
        assert_eq!(DriveMode::from_plan(value), mode, "{value}");
    }
    assert_eq!(Signals::NEUTRAL.drive_mode, DriveMode::Normal);
}

#[test]
fn driving_mode_colours_only_the_automatic_steering_eyes() {
    let base = driving();
    let atc = Signals {
        source: Source::Atc,
        atc_active: true,
        turn_dir: 1,
        ..base
    };
    let lead = Signals {
        lead: true,
        lead_d: 12.0,
        ..base
    };
    let stop = Signals {
        standstill: true,
        v_ego: 0.0,
        ..base
    };
    let gas = axes(true, false, Events::GAS_OVERRIDE);
    let off = axes(false, false, 0);
    let long_only = axes(false, true, 0);
    let held = axes(true, true, Events::STEER_OVERRIDE);
    let phone = Signals {
        dm_vision: true,
        dm_phone: true,
        dm_level: 1,
        ..base
    };
    let distracted = Signals {
        dm_vision: true,
        dm_level: 2,
        ..base
    };
    // None: the mode colour; Some: the same colour in every mode
    for (s, fixed) in [
        (base, None),
        (atc, None),
        (lead, None),
        (stop, None),
        (gas, None),
        (off, Some(DAY.eye)),
        (long_only, Some(DAY.eye)),
        (held, Some(DAY.eye)),
        (phone, Some(DAY.amber)),
        (distracted, Some(DAY.bad)),
    ] {
        let play = |drive_mode| {
            let (mut d, mut now) = settled();
            let o = last(&run(&mut d, &mut now, Signals { drive_mode, ..s }, 4.0));
            (o.scene, targets(&o, &DAY))
        };
        let (scene, normal) = play(DriveMode::Normal);
        for (mode, colour) in MODES {
            let (same, mut tg) = play(mode);
            assert_eq!(same, scene);
            assert_eq!(tg.colors[0], fixed.unwrap_or(colour), "{scene:?} {mode:?}");
            // expression, gauges and the corner speed do not depend on the mode
            tg.colors[0] = normal.colors[0];
            assert_eq!(tg, normal, "{scene:?} {mode:?}");
        }
    }
}

#[test]
fn driving_mode_change_fades_at_once_and_override_release_uses_the_current_mode() {
    let with = |drive_mode, s| Signals { drive_mode, ..s };
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    let mut show = |d: &mut Director, s: Signals, secs: f64| {
        let mut eyes = Vec::new();
        for o in run(d, &mut now, s, secs) {
            rig.update(DT as f32, o.t, targets(&o, &DAY));
            eyes.push(rig.colors[0]);
        }
        eyes
    };
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1.0);
    let mut from = DAY.eye_on;
    show(&mut d, driving(), 1.0);
    for (mode, to) in [MODES[1], MODES[2], MODES[3], MODES[0]] {
        let eyes = show(&mut d, with(mode, driving()), 1.0);
        assert!(!near(eyes[0], from) && !near(eyes[0], to), "{mode:?} fades");
        assert!(near(eyes[eyes.len() - 1], to), "{mode:?}");
        from = to;
    }

    let held = axes(true, true, Events::STEER_OVERRIDE);
    show(&mut d, with(DriveMode::Safe, driving()), 1.0);
    for mode in [DriveMode::Safe, DriveMode::High] {
        let eyes = show(&mut d, with(mode, held), 1.0);
        assert!(near(eyes[eyes.len() - 1], DAY.eye), "{mode:?}");
    }
    let eyes = show(&mut d, with(DriveMode::High, driving()), 1.0);
    assert!(near(eyes[eyes.len() - 1], DAY.eye_high));
}

#[test]
fn rendered_driving_mode_eyes_keep_distinct_bodies_and_glows() {
    let pixels = |name: &str, signals: Signals, scene, expected| {
        let out = Output {
            scene,
            t: 1.5,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals,
            overlays: ov(signals.lat_active, Corner::None),
        };
        let mut rig = Rig::new();
        rig.update(0.0, 1.5, targets(&out, &DAY));
        let mut raster = Raster::new(1072, 480);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 2.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, &rig, &DAY, 1.5, None)
            .expect("render eye");
        let image = raster.downsample();
        assert_eq!(rig.colors[0], expected, "{name}");
        if let Ok(dir) = std::env::var("FACE_VISUALS_DIR") {
            std::fs::write(format!("{dir}/{name}.png"), image.png()).expect("write");
        }
        let samples = [204, 176, 163].map(|x| image.px[112 * 536 + x]);
        println!("{name} centre, edge, glow {samples:?}");
        samples
    };
    let auto = |name, drive_mode, expected| {
        pixels(
            name,
            Signals {
                drive_mode,
                ..driving()
            },
            Scene::Cruise,
            expected,
        )
    };
    let normal = auto("normal", DriveMode::Normal, [134., 242., 214.]);
    let eco = auto("eco", DriveMode::Eco, [120., 203., 255.]);
    let safe = auto("safe", DriveMode::Safe, [128., 237., 114.]);
    let high = auto("high", DriveMode::High, [255., 234., 69.]);
    let high_mode = |s| Signals {
        drive_mode: DriveMode::High,
        ..s
    };
    let off = high_mode(axes(false, false, 0));
    let held = high_mode(axes(true, true, Events::STEER_OVERRIDE));
    let warm = pixels("inactive", off, Scene::Cruise, DAY.eye);
    assert_eq!(warm, pixels("override", held, Scene::Cruise, DAY.eye));
    let warning = pixels("fcw", Signals { fcw: true, ..held }, Scene::Fcw, DAY.bad);
    assert!(warning[0][0] > 2.0 * warning[0][1]);
    for (v, reference) in normal[0].iter().zip([194.0, 255.0, 239.0]) {
        assert!((v - reference).abs() < 8.0, "{normal:?}");
    }
    for [r, g, b, _] in eco {
        assert!(b > g && g > r, "ice blue {r} {g} {b}");
    }
    for [r, g, b, _] in safe {
        assert!(g > r * 1.4 && g > b * 1.5, "lime {r} {g} {b}");
    }
    let [centre, edge, [r, g, b, _]] = high;
    assert!(centre[2] > edge[2] + 40.0 && centre[2] > 165.0);
    assert!(r > 0.0 && g > r * 0.94 && b < r * 0.26, "lemon {r} {g} {b}");
}

#[test]
fn camera_warning_render_trace() {
    use super::targets::{EYE, SPD};
    let (director, _) = settled();
    let mut face = FaceView::new();
    face.player.director = director;
    let mut raster = Raster::new(W as usize, H as usize);
    let rect = Rect {
        x: 0.,
        y: 0.,
        width: W,
        height: H,
    };
    let mut returns = 0;
    let mut previous_nm = 0.;
    let mut up = false;
    for i in 0..=270 {
        let target = if i < 54 { 60. } else { 50. };
        let s = if (20..170).contains(&i) {
            Signals {
                desired_speed: target,
                fcw: (44..64).contains(&i),
                ..camera()
            }
        } else {
            driving()
        };
        raster.calls = 0;
        raster.texts.clear();
        face.render_signals(s, rect, 6. + i as f64 * DT, &mut raster)
            .unwrap();
        let r = &face.player.rig;
        let t = &r.targets;
        let nm = r.v(F::Nm);
        let cam = r.prop(p::I_CAM);
        let sign = r.prop(p::LIMIT);
        let next = t.props[p::I_UP] > 0.;
        returns += usize::from(next && !up);
        up = next;
        if matches!(
            i,
            20 | 43 | 44 | 54 | 64 | 96 | 97 | 169 | 170 | 235 | 236 | 270
        ) {
            println!("camera frame={i} val={} nm={nm:.3} cam={cam:.3} sign={sign} limit={} up={up} puff={}", t.val, t.limit, t.props[p::PUFF]);
        }
        assert_eq!(sign, cam);
        if (20..170).contains(&i) {
            if cam > 0. {
                assert_eq!(t.limit, 50);
            }
            assert_eq!(t.val, target as i32);
            assert_eq!(t.colors[SPD], DAY.down);
            assert_eq!(t.props[p::SPD], 1.);
        }
        if i == 43 {
            assert!(nm > 0.99 && cam > 0.99);
        }
        if (44..170).contains(&i) {
            assert!(nm <= previous_nm || nm <= 0.02, "restarted at frame {i}");
            match i {
                44 => assert!(nm > 0.9 && nm < 1.0),
                50 => assert!((0.3..0.7).contains(&nm)),
                57.. => assert!(nm <= 0.2),
                _ => {}
            }
            assert!(r.confirm_time > 0.5);
            assert_eq!(r.prop(p::I_UP) + r.prop(p::I_DOWN), 0.);
        }
        previous_nm = nm;
        if (44..64).contains(&i) {
            assert_eq!(cam, 0.);
            assert!(r.prop(p::BORDER) > 0.);
            assert_eq!(r.colors[EYE], DAY.bad);
            for x in [204, 332] {
                let rows = match i {
                    44..=51 => 198..199,
                    52..=55 => 112..199,
                    _ => 112..113,
                };
                assert!(
                    rows.into_iter().any(|y| {
                        let [red, green, blue, _] = raster.px[y * raster.w + x];
                        red > green * 2. && red > blue * 2.
                    }),
                    "missing red eye {i} {x}"
                );
            }
        }
        // The warning ends at 64; the breath follows once the car has settled.
        let breath = (77..110).contains(&i);
        assert_eq!(t.props[p::PUFF] > 0., breath, "frame {i}");
        if (111..170).contains(&i) {
            assert!(cam > 0.);
        }
        if i >= 170 {
            assert_eq!(cam, 0.);
            assert_eq!(t.val, 80);
        }
        if i >= 170 {
            assert!(!up && nm < 0.02, "the set speed stays in the corner");
        }
    }
    assert_eq!(returns, 0);
}

#[test]
fn a_camera_ending_under_a_warning_never_brings_a_number_back() {
    for cancel in [
        None,
        Some(axes(true, false, 0)),
        Some(axes(false, false, 0)),
        Some(Signals {
            car_fresh: false,
            ..driving()
        }),
    ] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, camera(), 0.8);
        let aeb = Signals {
            events: Events(Events::AEB),
            ..camera()
        };
        let o = last(&run(&mut d, &mut now, aeb, DT));
        assert_eq!(o.scene, Scene::Aeb);
        assert_eq!(targets(&o, &DAY).val, 60);
        let release = Signals {
            fcw: true,
            ..driving()
        };
        for s in [
            release,
            Signals {
                fcw: true,
                ..cancel.unwrap_or(release)
            },
            release,
        ] {
            let o = last(&run(&mut d, &mut now, s, DT));
            assert_eq!(o.scene, Scene::Fcw);
            assert_eq!(o.overlays.rolling_speed, None);
        }
        let after = run(&mut d, &mut now, driving(), 7.6);
        assert!(after.iter().any(|o| o.scene == Scene::BrakeRelief));
        assert!(after.iter().all(|o| o.overlays.rolling_speed.is_none()));
    }
}

#[test]
fn interrupted_camera_roll_does_not_restart_and_new_camera_gets_its_own_cue() {
    let (mut d, mut now) = settled();
    let mut r = Rig::new();
    let mut step = |s: Signals, r: &mut Rig| {
        now += DT;
        let o = d.step(now, s);
        r.update(DT as f32, o.t, targets(&o, &DAY));
        o.scene
    };
    step(camera(), &mut r);
    let c = Signals {
        desired_speed: 55.,
        ..camera()
    };
    assert_eq!(step(c, &mut r), Scene::Speedup);
    assert!(r.v(F::Nm) > 0.);
    assert_eq!(
        step(
            Signals {
                events: Events(Events::AEB),
                ..c
            },
            &mut r
        ),
        Scene::Aeb
    );
    // The warning owns the eyes and border immediately, but the number
    // starts its trip to the corner here (frame 44 at 20 Hz).
    let mut previous = r.v(F::Nm);
    assert!(r.warning_glide && previous > 0.9 && previous < 1.);
    assert_eq!(r.colors[super::targets::EYE], DAY.bad);
    assert_eq!(r.prop(p::BORDER), 1.);
    assert_eq!(r.targets.val, 55);
    assert_eq!(r.targets.face[F::Nm as usize], 0.);
    for frame in 45..=134 {
        // Change the target mid-glide and again once the number has settled.
        let mut s = if (54..64).contains(&frame) || frame >= 125 {
            camera()
        } else {
            c
        };
        if frame < 65 {
            s.events = Events(Events::AEB);
        }
        step(s, &mut r);
        assert_eq!(r.targets.val, s.desired_speed as i32);
        if frame >= 125 {
            // The warning and its breath are over: a target that moves now is shown again.
            assert_eq!(r.targets.face[F::Nm as usize], 1.);
            continue;
        }
        assert_eq!(r.targets.face[F::Nm as usize], 0.);
        assert!(r.confirm_time > 0.5);
        let nm = r.v(F::Nm);
        assert!(
            nm <= previous && previous - nm < 0.12,
            "frame {frame}: {previous} -> {nm}"
        );
        // The painter finishes shrinking at Nm = 0.2, before the spring settles.
        if frame < 57 {
            assert!(r.warning_glide && nm > 0.2 && nm < previous);
        } else {
            assert!(nm <= 0.2);
        }
        previous = nm;
    }
    for _ in 0..200 {
        step(camera(), &mut r);
    }
    assert!(r.v(F::Nm).abs() < 1e-6);
    assert_eq!(step(driving(), &mut r), Scene::Cruise);
    assert_eq!(step(c, &mut r), Scene::Cam);
    assert_eq!(r.targets.val, 55);
    assert_eq!(r.targets.face[F::Nm as usize], 1.);
    assert_eq!(r.prop(p::I_UP), 0.);
    assert!(r.digits.iter().all(|d| d.previous.is_none()));
    let released = Signals {
        long_active: false,
        ..c
    };
    assert_eq!(step(released, &mut r), Scene::Cruise);
    assert_eq!(r.v(F::Nm), 0.);
    assert_eq!(r.targets.val, 80);
    assert!(r.confirm_time > 0.5);
}

#[test]
fn camera_sign_uses_only_the_current_stock_camera_limit() {
    let mut msg = capnp::message::Builder::new_default();
    let mut car = msg.init_root::<openpilot_cereal::car_capnp::car_state::Builder>();
    let mut s = camera();
    for (limit, distance, fresh, expected) in [
        (50., 250., true, 50),
        (50., 0., true, 0),
        (50., f32::NAN, true, 0),
        (50., 250., false, 0),
        (f32::NAN, 250., true, 0),
        (255., 250., true, 0),
        (50.5, 250., true, 0),
        (40., 100., true, 40),
        (0., 100., true, 0),
    ] {
        car.set_speed_limit(limit);
        car.set_speed_limit_distance(distance);
        s.car_fresh = fresh;
        read_camera_limit(&mut s, car.reborrow_as_reader());
        assert_eq!(s.camera_limit, expected);
        let t = targets(&frame(Scene::Speedup, s, 1.), &DAY);
        assert_eq!(t.props[p::LIMIT] > 0., expected > 0);
        if fresh {
            assert_eq!(t.val, 60);
            assert_eq!(t.limit, expected);
            assert_eq!(t.props[p::I_CAM], 1.);
        }
    }
    for scene in [
        Scene::Atc,
        Scene::Bump,
        Scene::Aeb,
        Scene::Takeover,
        Scene::Ready,
    ] {
        let t = targets(&frame(scene, camera(), 1.), &DAY);
        assert_eq!(t.props[p::I_CAM] + t.props[p::LIMIT], 0.);
    }
}

#[test]
fn camera_sign_renders_beside_the_camera_and_clears_after_its_exit() {
    let (director, start) = settled();
    let mut face = FaceView::new();
    face.player.director = director;
    let mut raster = Raster::new(W as usize, H as usize);
    let rect = Rect {
        x: 0.,
        y: 0.,
        width: W,
        height: H,
    };
    for i in 0..=146 {
        let s = match i {
            70..=71 => Signals {
                fcw: true,
                ..camera()
            },
            134 => Signals {
                camera_limit: 0,
                ..camera()
            },
            // A turn ahead leaves the camera alone.
            136 => Signals {
                atc_active: true,
                ..camera()
            },
            138.. => driving(),
            _ => camera(),
        };
        raster.texts.clear();
        raster.font_trace = Some(Vec::new());
        raster.image_trace = Some(Vec::new());
        raster.calls = 0;
        face.render_signals(s, rect, start + i as f64 * DT, &mut raster)
            .unwrap();
        let r = &face.player.rig;
        let cam = r.prop(p::I_CAM);
        let sign = r.prop(p::LIMIT);
        // The sign is one text draw, never a second copy from the digit atlas.
        assert!(!raster
            .image_trace
            .as_ref()
            .unwrap()
            .iter()
            .any(|(_, dst)| dst.x > 450.0 && dst.y < 80.0));
        let mut labels = raster
            .font_trace
            .as_ref()
            .unwrap()
            .iter()
            .filter(|(text, _)| text == "50");
        let font = labels.next().map(|(_, font)| *font);
        let label = font.is_some();
        assert_eq!(
            font,
            (r.cues.sign.key.is_some() && r.cues.sign.sign().scale > 0.02)
                .then_some(openpilot_mici_face::canvas::Font::PretendardRaw),
            "frame {i}"
        );
        match i {
            70..=71 | 143.. => assert!(!label, "frame {i}"),
            20..=69 | 124..=136 => assert!(label, "frame {i}"),
            _ => {}
        }
        assert!(labels.next().is_none(), "duplicate sign at frame {i}");
        assert!(!raster.texts.iter().any(|text| text == "70"));
        if matches!(i, 20 | 53 | 70 | 119 | 133..=138) {
            println!(
                "sign frame={i} val={} nm={:.3} cam={cam:.3} sign={sign:.3} label50={label}",
                r.targets.val,
                r.v(F::Nm)
            );
        }
        if matches!(i, 70..=71 | 87..=116 | 138..) {
            assert_eq!((cam, sign), (0., 0.), "frame {i}");
        } else if i == 134 {
            assert!(cam > 0.99 && sign == 0.);
        } else if i == 136 {
            assert!(cam > 0.99 && sign > 0.);
        } else if i < 70 || (119..134).contains(&i) {
            assert!(cam > 0. && cam == sign);
            assert_eq!((r.targets.val, r.targets.limit), (60, 50));
        }
        if matches!(i, 20 | 53 | 133) {
            // Raster represents each text glyph as a solid cell. Check the
            // camera, ring, both cells and the white gap at the sign centre.
            let pixel = |x: usize, y: usize| raster.px[y * raster.w + x];
            assert!(pixel(257, 30)[1] > 150.);
            let [red, green, _, _] = pixel(519, 46);
            assert!(red > 200. && green < 60.);
            assert!((475..491).any(|x| pixel(x, 46)[0] < 80.));
            assert!((493..510).any(|x| pixel(x, 46)[0] < 80.));
            assert!(pixel(492, 46)[0] > 220.);
        }
    }
}

#[test]
fn green_one_frame_before_rest_keeps_eyes_visible() {
    let mut continuous = true;
    for hz in [20, 30] {
        let (director, start) = settled();
        let mut face = FaceView::new();
        face.player.director = director;
        let mut raster = Raster::new(W as usize, H as usize);
        let rect = Rect {
            x: 0.,
            y: 0.,
            width: W,
            height: H,
        };
        let mut previous: Option<[(usize, f32, f32, bool); 2]> = None;
        for i in 0..=20 * hz + hz / 5 {
            let elapsed = i as f64 / hz as f64;
            let light = i >= 20 * hz - 1;
            let s = Signals {
                traffic: if light { 2 } else { 0 },
                ..stopped(false)
            };
            raster.px.fill([0.; 4]);
            raster.texts.clear();
            raster.calls = 0;
            face.render_signals(s, rect, start + elapsed, &mut raster)
                .unwrap();
            if i < 20 * hz - hz / 10 {
                continue;
            }
            let t = &face.player.rig.targets;
            assert_eq!(t.light_green, light);
            assert_eq!(t.resting, !light);
            assert_eq!(t.sleep.is_some(), i >= 20 * hz);
            let eyes = [(156, 280), (285, 414)].map(|(l, r)| {
                let mut bounds = (r, l, 190usize, 0usize);
                for y in 40..190 {
                    for x in l..r {
                        if raster.px[y * 536 + x][1] > 180. {
                            bounds = (
                                bounds.0.min(x),
                                bounds.1.max(x),
                                bounds.2.min(y),
                                bounds.3.max(y),
                            );
                        }
                    }
                }
                let (x0, x1, y0, y1) = bounds;
                (
                    y1.saturating_sub(y0),
                    (x0 + x1) as f32 / 2.,
                    (y0 + y1) as f32 / 2.,
                    y1 >= y0,
                )
            });
            println!(
                "{hz} {elapsed:.5} green={light} psc={:?} L/R(h,x,y,visible)={eyes:?}",
                t.psc
            );
            if let Some(prev) = previous {
                for ((h, x, y, v), (ph, px, py, _)) in eyes.into_iter().zip(prev) {
                    continuous &=
                        v && h.abs_diff(ph) <= 20 && (x - px).abs() <= 3. && (y - py).abs() <= 3.;
                }
            }
            previous = Some(eyes);
        }
    }
    assert!(continuous);
}

#[test]
fn sleep_letters_round_caps_and_bends_fade_evenly() {
    // At 3.75 s the oldest Z is almost gone. Inspect its upper stroke at 8×.
    let mut rig = Rig::new();
    rig.targets.zzz_age = Some(3.75);
    rig.colors[0] = DAY.eye_on;
    let mut image = Raster::new(200, 64);
    Painter::new()
        .paint(
            &mut Pen {
                draw: &mut *image,
                ox: -376.0 * 8.0,
                oy: -26.0 * 8.0,
                s: 8.0,
                calls: 0,
            },
            &rig,
            &DAY,
            0.0,
            None,
        )
        .unwrap();
    let green = |x: usize, y: usize| image.px[y * 200 + x][1];
    let line = green(96, 26);
    assert!(line > 0.0);
    for (x, outside) in [(38, 22), (165, 181)] {
        assert_eq!(green(x, 26), line);
        let rim = green(outside, 20);
        assert!(rim > 0.0 && rim < line);
    }
    assert!(image.px.iter().all(|p| p[1] <= line + 0.01));
}

#[test]
fn sleep_letters_start_after_third_nod_and_clear_on_exit() {
    for hold in [false, true] {
        for next in [
            driving(),
            Signals {
                fcw: true,
                ..stopped(hold)
            },
            Signals {
                dm_level: 2,
                ..stopped(hold)
            },
            Signals {
                started: false,
                ..stopped(hold)
            },
        ] {
            let (mut d, now) = settled();
            for i in 0..=760 {
                let out = d.step(now + i as f64 * DT, stopped(hold));
                let t = targets(&out, &DAY);
                assert_eq!(t.zzz_age.is_some(), i >= 684);
                if let Some(age) = t.zzz_age {
                    assert!((age - (i - 684) as f32 * 0.05).abs() < 0.001);
                    assert_eq!(t.sleep.unwrap().pitch, 1.);
                }
            }
            let out = d.step(now + 761. * DT, next);
            assert!(targets(&out, &DAY).zzz_age.is_none());
        }
    }
}

fn school() -> Signals {
    Signals {
        source: Source::School,
        desired_speed: 30.,
        camera_limit: 0,
        ..camera()
    }
}

#[test]
fn school_needs_a_lower_target_and_control_of_the_car() {
    let s = school();
    for candidate in [
        Signals { set_kph: 30., ..s },
        Signals {
            car_fresh: false,
            ..s
        },
        Signals {
            long_active: false,
            ..s
        },
        Signals {
            standstill: true,
            ..s
        },
        Signals {
            source: Source::None,
            ..s
        },
    ] {
        let (mut d, now) = settled();
        let out = d.step(now + DT, candidate);
        assert_ne!(out.scene, Scene::School);
        // Stopped under the school's target, the target and set speed stay in the corner.
        let pair = Corner::Speed { slowing: true };
        assert_eq!(out.overlays.corner == pair, candidate.standstill);
        let t = targets(&out, &DAY);
        assert_eq!(t.props[p::I_SCHOOL] + t.props[p::LIMIT], 0.);
    }
}

#[test]
fn school_sign_tracks_the_braking_source_and_clears_immediately() {
    let (mut d, mut now) = settled();
    let mut rig = Rig::new();
    let mut msg = capnp::message::Builder::new_default();
    let mut car = msg.init_root::<openpilot_cereal::car_capnp::car_state::Builder>();
    car.set_school_zone_active(true);
    car.set_speed_limit(50.);
    let bump = Signals {
        source: Source::Bump,
        desired_speed: 25.,
        ..camera()
    };
    for (mut s, distance, scene, sign, frames) in [
        (camera(), 100., Scene::Cam, 50, 10),
        (school(), 0., Scene::School, 30, 65),
        (bump, 100., Scene::Bump, 0, 10),
        (school(), 100., Scene::School, 30, 10),
        (camera(), 0., Scene::Cam, 0, 10),
        (school(), 0., Scene::School, 30, 10),
        (driving(), 0., Scene::Cruise, 0, 1),
        (school(), 0., Scene::School, 30, 10),
        (
            Signals {
                fcw: true,
                ..school()
            },
            0.,
            Scene::Fcw,
            0,
            1,
        ),
    ] {
        car.set_speed_limit_distance(distance);
        read_camera_limit(&mut s, car.reborrow_as_reader());
        for _ in 0..frames {
            now += DT;
            let out = d.step(now, s);
            assert_eq!(out.scene, scene);
            rig.update(DT as f32, out.t, targets(&out, &DAY));
            assert_eq!(rig.prop(p::I_CAM) > 0., scene == Scene::Cam);
            assert_eq!(rig.prop(p::I_SCHOOL) > 0., scene == Scene::School);
            assert_eq!(rig.prop(p::I_BUMP) > 0., scene == Scene::Bump);
            assert_eq!(rig.prop(p::LIMIT) > 0., sign > 0);
            if sign > 0 {
                assert_eq!(rig.targets.limit, sign);
            }
            if matches!(scene, Scene::Cam | Scene::School | Scene::Bump) {
                assert_eq!(rig.targets.val, s.desired_speed as i32);
                let shown = if scene == Scene::Cam { 3.3 } else { 2.4 };
                assert_eq!(rig.targets.face[F::Nm as usize] > 0., out.t < shown);
            }
        }
    }
}

#[test]
fn face_font_covers_mixed_labels_and_preserves_atlas_size() {
    use super::{
        glyph_data::{JUA, LABEL, NUNITO},
        glyphs,
        signals::{DEVICE_REASONS, NO_ENTRY_REASONS},
    };
    let (w, h, mask, _) = glyphs::rasterize();
    assert_eq!((w, h), (2048, 488));
    let mut seen = std::collections::BTreeSet::new();
    for &(ch, _, _) in NUNITO.iter().chain(&LABEL).chain(&JUA) {
        assert!(seen.insert(ch), "duplicate {ch}");
        let (face, cell) = glyphs::find(ch).unwrap();
        let (x, y) = (cell.x as usize, cell.y as usize);
        let (right, bottom) = (x + cell.width as usize, y + face.cell_height() as usize);
        assert!(right <= w && bottom <= h);
        if ch != ' ' {
            assert!(
                (y..bottom).any(|row| (x..right).any(|col| mask[(row * w + col) * 4 + 3] > 0)),
                "empty {ch}"
            );
        }
    }
    for line in DEVICE_REASONS.into_iter().chain(NO_ENTRY_REASONS).chain([
        "활성화 잠김 · 30분",
        "주행 성향 · 민첩",
        "주행 성향 · 표준",
        "주행 성향 · 편안",
        "다시 보정 중 100%",
        "보정 실패 · 장착 확인",
        "오토홀드 중 · 켤 수 없음",
        "기기 점검",
        "어린이",
        "내장",
        "eGPU 준비 100%",
        "eGPU 오류",
        "?",
        "0123456789",
        "system booting",
        "openpilot can't start",
        "check alerts",
        "start the car to",
        "use openpilot",
    ]) {
        let width: f32 = line
            .chars()
            .map(|ch| {
                glyphs::find(ch)
                    .unwrap_or_else(|| panic!("missing {ch} in {line}"))
                    .1
                    .advance
            })
            .sum();
        assert!(width * 32.0 <= W - 40.0, "{line}");
    }
}

#[test]
fn face_font_falls_back_only_for_the_unknown_character() {
    use openpilot_ui_framework::draw::{Draw, PixelBuffer};
    let mut raster = Raster::new(W as usize, H as usize);
    let mut painter = Painter::new();
    let (w, h, mask, _) = super::glyphs::rasterize();
    let texture = raster
        .upload_pixels(PixelBuffer {
            dimensions: (w as i32, h as i32),
            rgba: &mask,
        })
        .unwrap();
    painter.glyphs = Some(super::paint::Glyphs {
        mask: texture.id(),
        over: texture.id(),
    });
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };
    raster.image_trace = Some(Vec::new());
    painter
        .offroad_label(&mut *raster, super::face_rect(rect), "기X7%")
        .unwrap();
    assert_eq!(raster.texts, ["X"]);
    assert_eq!(raster.image_trace.as_ref().unwrap().len(), 3);
}

fn obs_with(
    track_id: u64,
    side: i8,
    d_rel: f32,
    y_rel: f32,
    v_rel: f32,
    v_lat: f32,
) -> PassObsList {
    let mut arr = PassObsList::default();
    arr[0] = PassObs {
        valid: true,
        track_id,
        side,
        d_rel,
        y_rel,
        v_rel,
        v_lat,
        from_radar_state: true,
    };
    arr
}

#[allow(clippy::too_many_arguments)]
fn feed_pass(
    d: &mut Director,
    now: &mut f64,
    base: Signals,
    track_id: u64,
    side: i8,
    v_rel_kph: f32,
    v_lat: f32,
    start_d: f32,
    frames: usize,
) -> Vec<Output> {
    let v_rel = v_rel_kph / 3.6;
    let y0 = if side < 0 { 3.3 } else { -3.3 };
    let mut out = Vec::new();
    for i in 0..frames {
        *now += DT;
        let t = i as f32 * DT as f32;
        let d_rel = start_d + v_rel * t;
        let y_rel = y0 + v_lat * t;
        let s = Signals {
            pass_obs: obs_with(track_id, side, d_rel, y_rel, v_rel, v_lat),
            ..base
        };
        out.push(d.step(*now, s));
    }
    out
}

#[test]
fn pass_anchors_and_continuous_interpolation() {
    let expected = [
        (10.0, 0.58, 0.64, 0.11, -0.0085),
        (20.0, 0.43, 1.13, 0.24, -0.0335),
        (30.0, 0.32, 1.58, 0.37, -0.0590),
        (50.0, 0.21, 2.03, 0.49, -0.0850),
    ];
    for (pct, t_turn, hold, yaw, pitch) in expected {
        let s = interp_spec(pct);
        assert!((s.t_turn - t_turn).abs() < 1e-5, "pct={pct}");
        assert!((s.hold - hold).abs() < 1e-5, "pct={pct}");
        assert!((s.yaw_look - yaw).abs() < 1e-5, "pct={pct}");
        assert!((s.pitch_look - pitch).abs() < 1e-5, "pct={pct}");
    }
    // Midpoint interpolation (+15% halfway between +10% and +20%)
    let mid = interp_spec(15.0);
    assert!((mid.t_turn - 0.505).abs() < 1e-4);
    assert!((mid.hold - 0.885).abs() < 1e-4);
    // Monotonic unimodal pass_curve (zero mid-stop / zero pullback)
    let mut prev = -1.0_f32;
    for i in 0..=100 {
        let p = i as f32 / 100.0;
        let u = pass_curve(p);
        assert!(u >= prev - 1e-6, "non-monotonic at p={p}: {u} < {prev}");
        prev = u;
    }
    assert!((pass_curve(0.0)).abs() < 1e-6);
    assert!((pass_curve(1.0) - 1.0).abs() < 1e-6);
    // Lift curve is strictly 0 for p <= 0.38 and rises smoothly to 1 at p = 1.0
    assert_eq!(lift_curve(0.0), 0.0);
    assert_eq!(lift_curve(0.38), 0.0);
    assert!(lift_curve(0.69) > 0.45 && lift_curve(0.69) < 0.55);
    assert!((lift_curve(1.0) - 1.0).abs() < 1e-6);
}

#[test]
fn pass_normal_gate_calm_10s_and_cooldown_30s() {
    let base = Signals {
        v_ego: 100.0 / 3.6,
        ..driving()
    };
    let (mut d, mut now) = settled();
    // Reset calm timer with a brief steering turn, then run up to 9.95s of calm straight -> must NOT trigger
    run(
        &mut d,
        &mut now,
        Signals {
            steering_deg: 25.0,
            ..base
        },
        0.5,
    );
    let t0 = now + DT;
    d.step(t0, base);
    now = t0;
    run(&mut d, &mut now, base, 9.35);
    let early = feed_pass(&mut d, &mut now, base, 101, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        (now - t0) < 10.0 - 1e-3,
        "early boundary probe must finish under 10.0s (elapsed={})",
        now - t0
    );
    assert!(
        early.iter().all(|o| o.scene != Scene::PassLook),
        "must not trigger before 10s calm straight"
    );

    // Cross exact 10.0s calm straight boundary -> LF +30% triggers
    let trig = feed_pass(&mut d, &mut now, base, 102, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        (now - t0) >= 10.0,
        "trigger probe must reach >= 10.0s (elapsed={})",
        now - t0
    );
    let hit = trig
        .iter()
        .find(|o| o.scene == Scene::PassLook)
        .expect("LF +30% should trigger at >= 10s calm straight");
    let info = hit.pass.expect("pass info");
    assert_eq!(info.dir, -1);
    match info.mode {
        PassMode::Normal { pct } => assert!((pct - 30.0).abs() < 2.0, "pct={pct}"),
        other => panic!("expected Normal, got {other:?}"),
    }

    // Finish lookback, then test 30s cooldown: 10s later must NOT retrigger
    run(&mut d, &mut now, base, 10.0);
    let blocked = feed_pass(&mut d, &mut now, base, 103, 1, 50.0, 0.0, 6.0, 12);
    assert!(
        blocked.iter().all(|o| o.scene != Scene::PassLook),
        "must respect 30s cooldown"
    );

    // After 30s total since first trigger -> RF +50% triggers
    run(&mut d, &mut now, base, 21.0);
    let second = feed_pass(&mut d, &mut now, base, 104, 1, 50.0, 0.0, 6.0, 12);
    let hit2 = second
        .iter()
        .find(|o| o.scene == Scene::PassLook)
        .expect("RF +50% should trigger after 30s cooldown");
    assert_eq!(hit2.pass.expect("pass info").dir, 1);
}

#[test]
fn pass_road_limit_guard_and_low_speed_standstill_exception() {
    // Initial 30 residual with activeCarrot=0 and no vehicleNavi -> suppressed (0.0)
    assert_eq!(
        resolve_valid_road_limit(true, 0, 30, -1, 0, 0, false, 0, "", -1),
        0.0
    );
    // Stale topic -> suppressed
    assert_eq!(
        resolve_valid_road_limit(false, 2, 30, -1, 0, 0, true, 30, "naver", 100),
        0.0
    );
    // Camera-mixed road limit -> suppressed
    assert_eq!(
        resolve_valid_road_limit(true, 2, 30, 0, 30, 150, false, 0, "naver", 100),
        0.0
    );
    // Stale naviOwnerAgeMs -> suppressed
    assert_eq!(
        resolve_valid_road_limit(true, 2, 30, -1, 0, 0, false, 0, "naver", 9000),
        0.0
    );
    // Fresh activeCarrot=2 without camera mixing -> valid 30
    assert_eq!(
        resolve_valid_road_limit(true, 2, 30, -1, 0, 0, false, 0, "naver", 500),
        30.0
    );
    // Fresh vehicleNaviActive -> valid, takes conservative max if both present
    assert_eq!(
        resolve_valid_road_limit(true, 2, 30, -1, 0, 0, true, 50, "naver", 500),
        50.0
    );

    // Standstill with unknown road limit (0.0) -> suppressed
    let stop_unknown = Signals {
        standstill: true,
        v_ego: 0.0,
        valid_road_limit_kph: 0.0,
        ..driving()
    };
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, stop_unknown, 2.0);
    let out = feed_pass(&mut d, &mut now, stop_unknown, 201, -1, 60.0, 0.0, 5.0, 12);
    assert!(out.iter().all(|o| o.scene != Scene::PassLook));

    // Expire track 201 while road limit is still unknown, then switch to valid limit 30
    run(&mut d, &mut now, stop_unknown, 0.5);
    let stop_30 = Signals {
        valid_road_limit_kph: 30.0,
        ..stop_unknown
    };
    let out44 = feed_pass(&mut d, &mut now, stop_30, 202, -1, 44.0, 0.0, 5.0, 12);
    assert!(out44.iter().all(|o| o.scene != Scene::PassLook));

    // Standstill with valid limit 30, side car 45 km/h (== 1.5x) -> immediate LowAwake (no 15s wait)
    let out45 = feed_pass(&mut d, &mut now, stop_30, 203, -1, 45.0, 0.0, 5.0, 12);
    let hit = out45
        .iter()
        .find(|o| o.scene == Scene::PassLook)
        .expect("standstill 1.5x should trigger immediately");
    assert_eq!(hit.pass.expect("pass").mode, PassMode::LowAwake);
}

#[test]
fn pass_suppresses_bsd_only_crossing_and_preempts_on_warn_dm_go() {
    let base = Signals {
        v_ego: 100.0 / 3.6,
        ..driving()
    };
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, base, 16.0);

    // 0x162 blindspot alone must NEVER trigger PassLook
    let bsd_only = Signals {
        left_blindspot: true,
        ..base
    };
    let out_bsd = run(&mut d, &mut now, bsd_only, 1.5);
    assert!(out_bsd.iter().all(|o| o.scene != Scene::PassLook));

    // Crossing vehicle (high v_lat = 2.5 m/s) must be suppressed
    let out_cross = feed_pass(&mut d, &mut now, base, 301, -1, 30.0, 2.5, 6.0, 12);
    assert!(out_cross.iter().all(|o| o.scene != Scene::PassLook));

    // Trigger valid pass, then preempt immediately with FCW
    let trig = feed_pass(&mut d, &mut now, base, 302, 1, 30.0, 0.0, 6.0, 12);
    assert!(trig.iter().any(|o| o.scene == Scene::PassLook));
    let fcw = d.step(now + DT, Signals { fcw: true, ..base });
    assert_eq!(fcw.scene, Scene::Fcw);

    // Preempt SleepStartle on standstill departure (Scene::Go)
    let stop_30 = Signals {
        standstill: true,
        v_ego: 0.0,
        valid_road_limit_kph: 30.0,
        ..driving()
    };
    let (mut d2, mut now2) = settled();
    run(&mut d2, &mut now2, stop_30, 36.0); // asleep since 34.2 s
    let trig2 = feed_pass(&mut d2, &mut now2, stop_30, 303, -1, 45.0, 0.0, 5.0, 12);
    let hit2 = trig2
        .iter()
        .find(|o| o.scene == Scene::PassLook)
        .expect("sleep startle should trigger");
    assert_eq!(hit2.pass.expect("pass").mode, PassMode::SleepStartle);

    // Departure (!standstill) preempts immediately with Scene::Go
    let dep = d2.step(
        now2 + DT,
        Signals {
            standstill: false,
            v_ego: 2.0,
            ..stop_30
        },
    );
    assert_eq!(dep.scene, Scene::Go);
}

#[test]
fn pass_sleep_startle_opens_the_eyes_then_dozes_off_again() {
    let stop_30 = Signals {
        standstill: true,
        v_ego: 0.0,
        valid_road_limit_kph: 30.0,
        ..driving()
    };
    let (mut d, mut now) = settled();
    let before = targets(&last(&run(&mut d, &mut now, stop_30, 38.0)), &DAY);
    let asleep = before.sleep.expect("asleep at 38 s");
    assert!(asleep.closure > 0.99 && before.zzz_age.is_some());

    let trig = feed_pass(&mut d, &mut now, stop_30, 401, 1, 45.0, 0.0, 5.0, 5);
    let first = last(&trig);
    assert_eq!(first.pass.expect("pass").mode, PassMode::SleepStartle);
    let at_start = targets(&first, &DAY).sleep.expect("doze at trigger");
    assert!(
        (at_start.roll - asleep.roll).abs() < 1e-3,
        "no jump into the look"
    );

    let awake = targets(&last(&run(&mut d, &mut now, stop_30, 1.5)), &DAY);
    let doze = awake.sleep.expect("doze stays tracked");
    assert_eq!((doze.closure, doze.roll), (0.0, 0.0));
    assert!(awake.zzz_age.is_none());
    assert!(awake.pass_pose.expect("pose").turn.yaw > 0.48);

    // The handoff back to Stop continues the same doze; its glyphs start over.
    let mut previous: Option<f32> = None;
    let mut glyphs = 0.0;
    for o in run(&mut d, &mut now, stop_30, 5.0) {
        let tg = targets(&o, &DAY);
        let doze = tg.sleep.expect("doze");
        if let Some(previous) = previous {
            assert!((doze.closure - previous).abs() < 0.2, "eyelid jump");
        }
        previous = Some(doze.closure);
        glyphs = tg.zzz_age.unwrap_or(0.0);
    }
    assert!(previous.expect("frames") > 0.99);
    assert!(glyphs > 0.5 && glyphs < 3.0, "zzz age {glyphs}");
}

#[test]
fn pass_gate_and_turn_edges() {
    // +10 km/h is not +10 %: 120 km/h needs 12.
    for (ego, diff, side, expect) in [
        (120.0, 11.0, -1, false),
        (120.0, 12.5, 1, true),
        (60.0, 9.5, -1, false),
        (60.0, 10.5, -1, true),
        (49.0, 40.0, -1, false),
    ] {
        let base = Signals {
            v_ego: ego / 3.6,
            ..driving()
        };
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, base, 16.0);
        let out = feed_pass(&mut d, &mut now, base, 7, side, diff, 0.0, 6.0, 24);
        assert_eq!(
            out.iter().any(|o| o.scene == Scene::PassLook),
            expect,
            "{ego} +{diff}"
        );
    }
    assert_eq!(Turn::default().apply(123.0, 45.0), (123.0, 45.0));
    for (pct, reach) in [(10.0, 0.58), (20.0, 0.43), (30.0, 0.32), (50.0, 0.21)] {
        for dir in [-1.0, 1.0] {
            let mode = PassMode::Normal { pct };
            let full = sample_pass_pose(mode, reach, dir).turn;
            assert!((full.yaw - dir * interp_spec(pct).yaw_look).abs() < 1e-4);
            assert!(sample_pass_pose(mode, reach - 0.05, dir).turn.yaw.abs() < full.yaw.abs());
            let end = sample_pass_pose(mode, pass_duration(mode) as f32, dir).turn;
            assert!(end.yaw.abs() < 1e-4 && end.shift.abs() < 1e-3);
        }
    }
}

#[test]
fn pass_render_moves_with_direction_speed_and_lift() {
    let dump = std::env::var("MICI_PASS_DUMP_DIR").ok();
    let mut raster = Raster::new(W as usize, H as usize);
    let mut render = |name: &str, mode: PassMode, dir: i8, at: f32, stopped: f32| {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let o = Output {
            scene: Scene::PassLook,
            t: at,
            overlays: Overlays {
                eye_on: true,
                stopped_secs: stopped,
                ..Overlays::default()
            },
            speed_dir: 1,
            variety: 0,
            pass: Some(PassInfo { dir, mode }),
            signals: driving(),
        };
        for _ in 0..80 {
            rig.update(0.05, at, targets(&o, &DAY));
        }
        raster
            .px
            .iter_mut()
            .for_each(|px| *px = [0.0, 0.0, 0.0, 1.0]);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter
            .paint(&mut pen, &rig, &DAY, 1.0, None)
            .expect("paint");
        if let Some(dir) = &dump {
            std::fs::create_dir_all(dir).expect("dir");
            std::fs::write(format!("{dir}/{name}.png"), raster.png()).expect("png");
        }
        let (mut x, mut y, mut n) = (0.0_f64, 0.0_f64, 0.0_f64);
        for (i, px) in raster.px.iter().enumerate() {
            if px[1] > 80.0 {
                x += (i % raster.w) as f64;
                y += (i / raster.w) as f64;
                n += 1.0;
            }
        }
        assert!(n > 500.0, "{name}: {n} px");
        (x / n, y / n)
    };
    let (x0, y0) = render("neutral", PassMode::Normal { pct: 10.0 }, -1, 0.0, 0.0);
    let (mut reach, mut lift) = (0.0, -0.5);
    for anchor in ANCHORS {
        let mode = PassMode::Normal { pct: anchor.pct };
        let at = anchor.t_turn + 0.5 * anchor.hold;
        let left = render(&format!("pass_{}_lf", anchor.pct), mode, -1, at, 0.0);
        let right = render(&format!("pass_{}_rf", anchor.pct), mode, 1, at, 0.0);
        assert!((left.0 + right.0 - 2.0 * x0).abs() < 2.0, "symmetry");
        assert!(right.0 - x0 > reach && x0 - left.0 > reach);
        assert!(y0 - left.1 > lift && (left.1 - right.1).abs() < 1.5);
        (reach, lift) = (right.0 - x0, y0 - left.1);
    }
    assert!((7.0..14.0).contains(&lift), "+50 % lift {lift}");
    let low = render("low_awake_lf", PassMode::LowAwake, -1, 1.4, 0.0);
    assert!(x0 - low.0 > 50.0);
    let startled = render("startle_hold_lf", PassMode::SleepStartle, -1, 1.6, 40.6);
    assert!(x0 - startled.0 > 50.0);
    render("startle_resleep", PassMode::SleepStartle, -1, 5.5, 44.5);
}

#[test]
fn pass_short_dm_look_grace_and_boundaries() {
    let base = Signals {
        v_ego: 100.0 / 3.6,
        ..driving()
    };
    let dm = Signals {
        dm_pose: true,
        pose_yaw: 0.35,
        ..base
    };
    let reset_calm = |d: &mut Director, now: &mut f64| {
        run(
            d,
            now,
            Signals {
                steering_deg: 25.0,
                ..base
            },
            0.3,
        );
    };

    // 1. Repeated short DmLook (< 0.5s each) preserves calm accumulation across 10s
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    run(&mut d, &mut now, dm, 0.2);
    run(&mut d, &mut now, base, 2.0);
    run(&mut d, &mut now, dm, 0.3);
    run(&mut d, &mut now, base, 2.0);
    let trig = feed_pass(&mut d, &mut now, base, 501, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        trig.iter().any(|o| o.scene == Scene::PassLook),
        "repeated short DmLook (<0.5s each) must preserve 10s calm"
    );

    // 2a. Exact 0.499s DmLook ending frame preserves calm
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    let t_dm = now + 0.35;
    d.step(t_dm - 0.3, dm);
    assert_eq!(d.step(t_dm, dm).scene, Scene::DmLook);
    assert_eq!(d.step(t_dm + 0.45, dm).scene, Scene::DmLook);
    now = t_dm + 0.499;
    d.step(now, base);
    run(&mut d, &mut now, base, 4.0);
    let trig499 = feed_pass(&mut d, &mut now, base, 502, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        trig499.iter().any(|o| o.scene == Scene::PassLook),
        "0.499s DmLook must preserve calm"
    );

    // 2b. Exact 0.500s ending frame boundary resets calm (even if last DmLook frame was 0.48s)
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    let t_dm = now + 0.35;
    d.step(t_dm - 0.3, dm);
    assert_eq!(d.step(t_dm, dm).scene, Scene::DmLook);
    assert_eq!(d.step(t_dm + 0.48, dm).scene, Scene::DmLook);
    now = t_dm + 0.500;
    d.step(now, base);
    run(&mut d, &mut now, base, 4.0);
    let blk500 = feed_pass(&mut d, &mut now, base, 503, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        blk500.iter().all(|o| o.scene != Scene::PassLook),
        "0.500s DmLook ending frame must reset calm"
    );

    // 2c. > 0.500s continuous DmLook resets calm
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    run(&mut d, &mut now, dm, 0.9);
    run(&mut d, &mut now, base, 4.0);
    let blk600 = feed_pass(&mut d, &mut now, base, 504, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        blk600.iter().all(|o| o.scene != Scene::PassLook),
        ">0.5s DmLook must reset calm"
    );

    // 3. No PassLook display during short DmLook, then triggers once DmLook ends;
    //    and active PassLook is still preempted by DmLook.
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, base, 11.0);
    run(&mut d, &mut now, dm, 0.3);
    let during_dm = feed_pass(&mut d, &mut now, dm, 505, -1, 30.0, 0.0, 6.0, 7);
    assert!(
        during_dm.iter().all(|o| o.scene == Scene::DmLook),
        "PassLook must not display during DmLook"
    );
    let after_dm = feed_pass(&mut d, &mut now, base, 506, 1, 30.0, 0.0, 6.0, 12);
    assert!(
        after_dm.iter().any(|o| o.scene == Scene::PassLook),
        "calm must stay ready after <0.5s DmLook ends"
    );
    run(&mut d, &mut now, dm, 0.3);
    let preempted = d.step(now + DT, dm);
    assert_eq!(preempted.scene, Scene::DmLook);

    // 4. Overlap with another reset reason (a_ego >= 1.2) during short DmLook resets calm
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    run(&mut d, &mut now, dm, 0.1);
    run(&mut d, &mut now, Signals { a_ego: 1.5, ..dm }, 0.1);
    run(&mut d, &mut now, base, 4.0);
    let blk_overlap = feed_pass(&mut d, &mut now, base, 507, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        blk_overlap.iter().all(|o| o.scene != Scene::PassLook),
        "overlap with a_ego >= 1.2 during short DmLook must reset calm"
    );

    // 5. Warning preemption (Distracted / FCW) during short DmLook resets calm
    let (mut d, mut now) = settled();
    reset_calm(&mut d, &mut now);
    run(&mut d, &mut now, base, 6.0);
    run(&mut d, &mut now, dm, 0.1);
    let warn = d.step(
        now + DT,
        Signals {
            dm_vision: true,
            dm_level: 1,
            ..dm
        },
    );
    assert_eq!(warn.scene, Scene::Distracted);
    now += DT;
    run(&mut d, &mut now, base, 4.0);
    let blk_warn = feed_pass(&mut d, &mut now, base, 508, -1, 30.0, 0.0, 6.0, 12);
    assert!(
        blk_warn.iter().all(|o| o.scene != Scene::PassLook),
        "DM warning during short DmLook must reset calm"
    );
}

#[test]
fn reverse_gear_standstill_departure_keeps_gear_r_without_go_scene() {
    let (mut d, mut now) = settled();
    let reverse_stopped = Signals {
        gear: Gear::Reverse,
        standstill: true,
        v_ego: 0.0,
        enabled: false,
        long_active: false,
        left_blinker: true,
        right_blinker: true,
        ..driving()
    };
    let settled_r = run(&mut d, &mut now, reverse_stopped, 3.5);
    assert_eq!(last(&settled_r).scene, Scene::GearR);

    let reverse_moving = Signals {
        standstill: false,
        v_ego: 2.0,
        ..reverse_stopped
    };
    let frames = run(&mut d, &mut now, reverse_moving, 1.5);
    assert!(
        frames.iter().all(|o| o.scene == Scene::GearR),
        "reverse standstill 1->0 must stay on GearR and never fire Scene::Go"
    );

    // Non-reverse (Drive) standstill 1->0 still fires Scene::Go as before.
    let drive_stopped = Signals {
        gear: Gear::Drive,
        standstill: true,
        v_ego: 0.0,
        enabled: false,
        long_active: false,
        ..driving()
    };
    run(&mut d, &mut now, drive_stopped, 3.0);
    let drive_go = d.step(
        now + DT,
        Signals {
            standstill: false,
            v_ego: 2.0,
            ..drive_stopped
        },
    );
    assert_eq!(drive_go.scene, Scene::Go);
}

#[test]
fn park_entry_plays_every_time_and_only_chatter_and_the_question_wait() {
    use super::director::{ParkMood, PARK_COOLDOWN, PARK_REPLAY_SECS};
    use super::targets::{p as prop, ParkExpr};

    let park = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Park,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let drive_stop = Signals {
        gear: Gear::Drive,
        ..park
    };

    // 1. Initial Park on startup must NOT fire `> <` (Happy).
    let mut d = Director::new();
    let mut now = 0.0;
    let init_frames = run(&mut d, &mut now, park, 1.0);
    assert!(
        init_frames
            .iter()
            .all(|o| o.overlays.park_mood != ParkMood::Happy),
        "initial Park must not fire > <"
    );

    // 2. Shift to D then back to P -> actual P transition fires `> <` (Happy).
    run(&mut d, &mut now, drive_stop, 1.0);
    let p1 = run(&mut d, &mut now, park, 1.5);
    let happy = p1
        .iter()
        .find(|o| o.scene == Scene::GearP && o.overlays.park_mood == ParkMood::Happy)
        .expect("actual D->P must fire ParkMood::Happy");
    let tg_happy = targets(happy, &DAY);
    assert!(tg_happy.park_in.is_some());
    assert_eq!(tg_happy.props[prop::SPARK], 0.0);

    // 3. Within 60 s, P -> D fires `? ?` (Question) once.
    let d1 = run(&mut d, &mut now, drive_stop, 1.5);
    let question = d1
        .iter()
        .find(|o| o.scene == Scene::GearD && o.overlays.park_mood == ParkMood::Question)
        .expect("P->D within 60 s must fire ParkMood::Question");
    let tg_q = targets(question, &DAY);
    assert!(matches!(tg_q.park_expr, ParkExpr::Question(_)));

    // 4. D -> P again within 60 s plays the P motion in full.
    let p2 = run(&mut d, &mut now, park, 1.0);
    assert!(p2.iter().any(|o| targets(o, &DAY).park_in.is_some()));

    // 5. Second P -> D within same 60 s window must NOT repeat `? ?`.
    let d2 = run(&mut d, &mut now, drive_stop, 1.5);
    assert!(
        d2.iter()
            .all(|o| o.overlays.park_mood != ParkMood::Question),
        "? ? must fire at most once per 60 s cycle"
    );

    // 6. A lever that comes back to P within the chatter time gets a mild smile, not a restart.
    run(&mut d, &mut now, drive_stop, PARK_COOLDOWN + 1.0);
    let p3 = run(&mut d, &mut now, park, 0.5);
    assert!(p3.iter().any(|o| o.overlays.park_mood == ParkMood::Happy));
    run(&mut d, &mut now, drive_stop, 0.6);
    let p4 = run(&mut d, &mut now, park, PARK_REPLAY_SECS - 1.2);
    let mild = p4
        .iter()
        .find(|o| o.scene == Scene::GearP)
        .expect("P still shows");
    assert_eq!(mild.overlays.park_mood, ParkMood::MildSmile);
    assert!(p4.iter().all(|o| targets(o, &DAY).park_in.is_none()));
}

#[test]
fn park_30s_sleep_separates_from_d_stop_and_wakes_with_priority() {
    let park = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Park,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let drive_stop = Signals {
        gear: Gear::Drive,
        ..park
    };
    let reverse = Signals {
        gear: Gear::Reverse,
        ..park
    };

    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, drive_stop, 0.5);
    run(&mut d, &mut now, park, 25.0);

    // At 25 s in Park, must NOT enter D-stop sleep (20 s) or Park sleep (30 s).
    let at_25 = d.step(now + DT, park);
    now += DT;
    assert_eq!(at_25.overlays.stopped_secs, 0.0);
    assert_eq!(at_25.overlays.park_sleep_secs, None);
    assert!(targets(&at_25, &DAY).sleep.is_none());

    // Gear dropout resets Park timer cleanly.
    let drop_sig = Signals {
        gear: Gear::Other,
        ..park
    };
    run(&mut d, &mut now, drop_sig, 0.5);
    run(&mut d, &mut now, park, 29.0);
    let at_29 = d.step(now + DT, park);
    now += DT;
    assert_eq!(at_29.overlays.park_sleep_secs, None);

    // Crossing 30 s enters Park sleep, but zzz stays hidden until after the two nods settle
    // (Doze::CLOSED + Doze::THIRD + Doze::SETTLE = 14.2 s, matching D-stop sleep).
    run(&mut d, &mut now, park, 7.0);
    let nodding = d.step(now + DT, park);
    now += DT;
    assert!(nodding.overlays.park_sleep_secs.is_some());
    let tg_nodding = targets(&nodding, &DAY);
    assert!(tg_nodding.sleep.is_some());
    assert_eq!(
        tg_nodding.zzz_age, None,
        "zzz must stay None before Doze::CLOSED + Doze::THIRD + Doze::SETTLE"
    );

    // Past Doze::CLOSED + Doze::THIRD + Doze::SETTLE (14.2 s after Park sleep entry), zzz appears.
    run(&mut d, &mut now, park, 9.0);
    let asleep = d.step(now + DT, park);
    now += DT;
    assert!(asleep.overlays.park_sleep_secs.is_some());
    let tg_asleep = targets(&asleep, &DAY);
    assert!(tg_asleep.sleep.is_some());
    assert!(
        tg_asleep.zzz_age.is_some(),
        "zzz must appear after Doze::CLOSED + Doze::THIRD + Doze::SETTLE"
    );

    // Shifting P -> D while asleep triggers ParkWake (pop particles -> groggy -> head shake -> recover).
    let wake_frames = run(&mut d, &mut now, drive_stop, 2.8);
    let wake_early = wake_frames
        .iter()
        .find(|o| o.scene == Scene::ParkWake && o.t < 0.6)
        .expect("ParkWake must start on P->D from Park sleep");
    assert_eq!(
        targets(wake_early, &DAY).wake_pops.map(|(_, b)| b),
        Some(false)
    );
    let wake_shake = wake_frames
        .iter()
        .find(|o| o.scene == Scene::ParkWake && o.t > 0.8 && o.t < 1.5)
        .expect("ParkWake must include head-shake phase");
    assert!(targets(wake_shake, &DAY).face[F::LidT as usize] > 0.85);

    // P-sleep -> R at standstill: plays ParkWake AND shows Reverse R/chevrons from frame 0.
    run(&mut d, &mut now, park, 62.0);
    let rev_frames = run(&mut d, &mut now, reverse, 3.3);
    let rev_wake_first = rev_frames
        .iter()
        .find(|o| o.scene == Scene::ParkWake)
        .expect("P-sleep -> R must trigger ParkWake");
    let tg_rev_first = targets(rev_wake_first, &DAY);
    assert_eq!(tg_rev_first.gear, b'R');
    assert!(tg_rev_first.r_t.is_some());
    assert_eq!(tg_rev_first.props[super::targets::p::I_GEAR], 1.0);
    assert_eq!(tg_rev_first.wake_pops.map(|(_, b)| b), Some(false));
    assert!(
        rev_frames
            .iter()
            .any(|o| o.scene == Scene::ParkWake && o.t > 0.8 && o.t < 1.5),
        "P-sleep -> R ParkWake must include head-shake phase"
    );
    assert_eq!(
        last(&rev_frames).scene,
        Scene::GearR,
        "after ParkWake finishes in R, scene settles into GearR"
    );

    // Priority check: actual movement (!standstill) or P0 warning immediately preempts ParkWake in R.
    run(&mut d, &mut now, park, 62.0);
    let rev_move_start = run(&mut d, &mut now, reverse, 0.7);
    assert_eq!(last(&rev_move_start).scene, Scene::ParkWake);
    let moving_rev = Signals {
        standstill: false,
        v_ego: 1.5,
        ..reverse
    };
    let moved = d.step(now + DT, moving_rev);
    now += DT;
    assert_eq!(
        moved.scene,
        Scene::GearR,
        "actual movement in R must immediately preempt ParkWake"
    );

    // P-sleep -> sustained Neutral (>= GEAR_D_HOLD) wakes and clears Park timer.
    run(&mut d, &mut now, park, 62.0);
    let neutral = Signals {
        gear: Gear::Neutral,
        ..park
    };
    let n_frames = run(&mut d, &mut now, neutral, 0.8);
    assert!(
        n_frames.iter().any(|o| o.scene == Scene::ParkWake),
        "sustained P-sleep -> N must trigger ParkWake"
    );
    assert_eq!(last(&n_frames).overlays.park_sleep_secs, None);

    // Signal dropout while in D followed by recovery in P must NOT falsely fire `> <` (Happy).
    run(&mut d, &mut now, drive_stop, 62.0);
    let stale_d = Signals {
        car_fresh: false,
        ..drive_stop
    };
    run(&mut d, &mut now, stale_d, 0.5);
    let recovered_p = run(&mut d, &mut now, park, 1.5);
    assert!(
        recovered_p
            .iter()
            .all(|o| o.overlays.park_mood != super::director::ParkMood::Happy),
        "signal dropout recovery in P must not falsely fire > <"
    );
}

#[test]
fn touch_wake_from_stop_and_park_sleep_restarts_timer_and_prevents_spam() {
    let drive_stop = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Drive,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..drive_stop
    };

    // 1. D-stop sleep -> tap wakes with radial pop burst, clears zzz, restarts timer, blocks spam.
    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, drive_stop, 36.0);
    let asleep = d.step(now + DT, drive_stop);
    now += DT;
    assert!(targets(&asleep, &DAY).zzz_age.is_some());

    assert!(
        d.on_tap(now),
        "tap during D-stop sleep must trigger TouchWake"
    );
    assert!(!d.on_tap(now + 0.05), "rapid second tap must be ignored");

    let woke = d.step(now + DT, drive_stop);
    now += DT;
    assert_eq!(woke.scene, Scene::TouchWake);
    let tg_woke = targets(&woke, &DAY);
    assert_eq!(tg_woke.zzz_age, None);
    assert_eq!(tg_woke.wake_pops.map(|(_, b)| b), Some(true));
    assert_eq!(woke.signals.dm_level, 0);

    // After TouchWake finishes (2.1 s), sleep timer restarts from 0 at return-to-normal:
    // still awake at +19 s after return (21.1 s after tap), dozes again at +21 s after return.
    run(&mut d, &mut now, drive_stop, 2.2);
    assert_ne!(d.step(now + DT, drive_stop).scene, Scene::TouchWake);
    now += DT;
    run(&mut d, &mut now, drive_stop, 18.5);
    let awake = d.step(now + DT, drive_stop);
    now += DT;
    assert!(targets(&awake, &DAY).sleep.is_none());
    assert!(targets(&awake, &DAY).zzz_age.is_none());
    assert!(!d.on_tap(now), "tap while awake must be ignored");
    run(&mut d, &mut now, drive_stop, 2.5);
    let redoze = d.step(now + DT, drive_stop);
    now += DT;
    assert!(
        targets(&redoze, &DAY).sleep.is_some(),
        "D-stop must re-enter doze 20 s after returning to normal"
    );

    // 2. Park 30 s sleep -> tap wakes and restarts 30 s timer from 0 at return-to-normal.
    run(&mut d, &mut now, park, 46.0);
    let p_asleep = d.step(now + DT, park);
    now += DT;
    assert!(targets(&p_asleep, &DAY).zzz_age.is_some());
    assert!(
        d.on_tap(now),
        "tap during Park sleep must trigger TouchWake"
    );
    let p_woke = d.step(now + DT, park);
    now += DT;
    assert_eq!(p_woke.scene, Scene::TouchWake);
    assert_eq!(p_woke.overlays.park_sleep_secs, None);
    run(&mut d, &mut now, park, 2.2);
    run(&mut d, &mut now, park, 28.5);
    let p_still_awake = d.step(now + DT, park);
    now += DT;
    assert_eq!(p_still_awake.overlays.park_sleep_secs, None);
    run(&mut d, &mut now, park, 2.5);
    let p_resleep = d.step(now + DT, park);
    assert!(
        p_resleep.overlays.park_sleep_secs.is_some(),
        "Park must re-enter sleep 30 s after returning to normal"
    );
}

/// Lit column runs of the eyes: `(left, right, centre y, height)`, from the painted pixels.
fn eye_boxes(raster: &Raster) -> Vec<(f32, f32, f32, f32)> {
    let mut out: Vec<(usize, usize, usize, usize)> = Vec::new();
    let mut open = false;
    for x in 0..raster.w {
        let lit = (0..raster.h).filter(|&y| raster.px[y * raster.w + x][0] > 150.0);
        let (top, bottom) = lit.fold((raster.h, 0), |(a, b), y| (a.min(y), b.max(y)));
        if top > bottom {
            open = false;
            continue;
        }
        match out.last_mut() {
            Some(run) if open => *run = (run.0, x, run.2.min(top), run.3.max(bottom)),
            _ => out.push((x, x, top, bottom)),
        }
        open = true;
    }
    out.iter()
        .map(|&(l, r, a, b)| {
            let (l, r, a, b) = (l as f32, r as f32, a as f32, b as f32);
            (l / 2.0, r / 2.0, (a + b) / 4.0, (b - a) / 2.0)
        })
        .collect()
}

/// Park wake shakes the head by yaw alone: painted closed eyes swing left and right, narrow on the
/// far side, stay level, and face front again before they open. `FACE_VISUALS_DIR` keeps the frames.
#[test]
fn park_wake_shakes_by_yaw_and_settles_before_opening() {
    let dir = std::env::var("FACE_VISUALS_DIR").ok();
    let mut csv = String::from("t,yaw,lid_t,rot,doze_roll,l_x,l_w,r_x,r_w,dy\n");
    let park = Signals {
        gear: Gear::Park,
        v_ego: 0.0,
        standstill: true,
        enabled: false,
        lat_active: false,
        long_active: false,
        ..driving()
    };
    let mut rig = Rig::new();
    let mut painter = Painter::new();
    let at = |scene, t, secs, signals| {
        let overlays = Overlays {
            park_sleep_secs: secs,
            ..Overlays::default()
        };
        targets(
            &Output {
                scene,
                t,
                overlays,
                speed_dir: 1,
                variety: 0,
                pass: None,
                signals,
            },
            &DAY,
        )
    };
    let drive = Signals {
        gear: Gear::Drive,
        ..park
    };
    let frame = 1.0 / 30.0;
    // The breath clock stays away from a hop so the resting height is comparable.
    for i in 0..60 {
        let t = i as f32 * frame;
        rig.update(frame, t, at(Scene::Stop, t, Some(20.0 + t), park));
    }
    let asleep = rig.targets.sleep.expect("asleep");
    assert!(asleep.roll > 0.05);
    let mut swings: Vec<f32> = Vec::new();
    for i in 0..78 {
        let t = i as f32 * frame;
        rig.update(frame, 2.0 + t, at(Scene::ParkWake, t, None, drive));
        let roll = rig.targets.sleep.map_or(0.0, |doze| doze.roll);
        if i == 0 {
            assert!((roll - asleep.roll).abs() < 0.01, "no snap out of the lean");
        }
        let mut raster = Raster::new(2 * W as usize, 2 * H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 2.0,
            calls: 0,
        };
        painter
            .paint(&mut pen, &rig, &DAY, 2.0 + t, None)
            .expect("paint");
        let yaw = wake_yaw(t);
        assert_eq!(rig.v(F::Rot), 0.0, "roll spring at {t}");
        if t > 0.75 {
            assert_eq!(roll, 0.0, "sleeping lean left at {t}");
            let eyes = eye_boxes(&raster);
            let [l, r] = eyes[..] else {
                panic!("two separate eyes at {t}: {eyes:?}")
            };
            let (lw, rw) = (l.1 - l.0, r.1 - r.0);
            assert!((l.2 - r.2).abs() <= 1.0, "level at {t}: {eyes:?}");
            csv += &format!(
                "{t:.3},{yaw:.3},{:.3},{:.3},{roll:.3},{:.1},{lw:.1},{:.1},{rw:.1},{:.1}\n",
                rig.v(F::LidT),
                rig.v(F::Rot),
                (l.0 + l.1) / 2.0,
                (r.0 + r.1) / 2.0,
                l.2 - r.2
            );
            let centre = (l.0 + l.1 + r.0 + r.1) / 4.0 - 268.0;
            if yaw.abs() > 0.06 {
                assert!(rig.v(F::LidT) > 0.8, "eyes stay shut at {t}");
                assert!(centre * yaw > 0.0 && centre.abs() > 4.0, "{t}: {centre}");
                // The eye on the side the head turns to is the foreshortened one.
                assert!((lw - rw) * yaw > 0.0, "{t}: {lw} {rw}");
                match swings.last_mut() {
                    Some(peak) if *peak * yaw > 0.0 => {
                        if yaw.abs() > peak.abs() {
                            *peak = yaw;
                        }
                    }
                    _ => swings.push(yaw),
                }
            }
            if yaw == 0.0 && t > 1.35 {
                assert!(centre.abs() < 1.5 && (lw - rw).abs() < 1.5, "front at {t}");
            }
            if t > 1.58 {
                assert!(rig.v(F::LidT) < 0.5, "opens right after shake at {t}");
            }
        }
        if let Some(dir) = &dir {
            std::fs::create_dir_all(dir).expect("dir");
            std::fs::write(format!("{dir}/wake_{i:02}.png"), raster.downsample().png())
                .expect("write");
        }
    }
    if let Some(dir) = &dir {
        std::fs::write(format!("{dir}/wake.csv"), &csv).expect("write");
    }
    assert_eq!(swings.len(), 6, "three left-right cycles: {swings:?}");
    assert!(
        (0.28..=0.36).contains(&swings[0].abs()),
        "first peak near 0.32 rad: {swings:?}"
    );
    assert!(swings
        .windows(2)
        .all(|w| w[0] * w[1] < 0.0 && w[1].abs() < w[0].abs()));
    assert!(rig.v(F::LidT) < 0.1, "wide awake at the end");
}

#[test]
fn fast_shift_to_reverse_clears_gear_p_and_gear_d_shots_immediately() {
    let base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        standstill: true,
        v_ego: 0.0,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..base
    };
    let drive = Signals {
        gear: Gear::Drive,
        ..base
    };
    let reverse = Signals {
        gear: Gear::Reverse,
        ..base
    };

    let mut d = Director::new();
    let mut now = 0.0;
    let mut painter = Painter::new();
    let mut rig = Rig::new();
    // 1. D -> P (fires GearP Happy shot) -> fast R before GearP finishes.
    run(&mut d, &mut now, drive, 0.8);
    let p_frames = run(&mut d, &mut now, park, 0.5);
    assert_eq!(last(&p_frames).scene, Scene::GearP);
    let r_from_p = run(&mut d, &mut now, reverse, 0.55);
    let first_r = last(&r_from_p);
    let t_r = targets(&first_r, &DAY);
    assert_eq!(
        first_r.scene,
        Scene::GearR,
        "confirmed R during GearP Happy must immediately switch to GearR"
    );
    assert_eq!(t_r.gear, b'R', "no P residual on first confirmed R frame");

    // 2. P -> D (fires GearD Question shot) -> fast R before GearD finishes.
    run(&mut d, &mut now, park, 0.5);
    let d_frames = run(&mut d, &mut now, drive, 0.5);
    assert_eq!(last(&d_frames).scene, Scene::GearD);
    let r_from_d = run(&mut d, &mut now, reverse, 0.55);
    let first_r2 = last(&r_from_d);
    let t_r2 = targets(&first_r2, &DAY);
    assert_eq!(
        first_r2.scene,
        Scene::GearR,
        "confirmed R during GearD Question must immediately switch to GearR"
    );
    assert_eq!(t_r2.gear, b'R', "no D residual on first confirmed R frame");

    // Actual render check on first confirmed R frame: amber reverse chevron visible, no green D / dim P residual.
    rig.update(0.0, now as f32, t_r2);
    let mut raster = Raster::new(W as usize, H as usize);
    let mut pen = Pen {
        draw: &mut *raster,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter
        .paint(&mut pen, &rig, &DAY, now as f32, None)
        .unwrap();
    let amber_chevron = (168..210).any(|y| {
        let px = raster.px[y * raster.w + raster.w / 2];
        px[0] > 40.0 && px[0] > px[1] * 0.9 && px[0] > px[2] * 1.5
    });
    assert!(
        amber_chevron,
        "first confirmed R frame must render amber reverse chevron"
    );

    // 3. Re-entry P (MildSmile GearP shot within 60s) -> fast R.
    let p2_frames = run(&mut d, &mut now, park, 0.5);
    assert_eq!(last(&p2_frames).scene, Scene::GearP);
    let r_from_p2 = run(&mut d, &mut now, reverse, 0.55);
    let first_r3 = last(&r_from_p2);
    let t_r3 = targets(&first_r3, &DAY);
    assert_eq!(
        first_r3.scene,
        Scene::GearR,
        "confirmed R during re-entry GearP MildSmile must immediately switch to GearR"
    );
    assert_eq!(t_r3.gear, b'R', "no P residual on re-entry P->R");

    // 4. TouchWake from Park sleep -> fast R clears TouchWake immediately to GearR.
    run(&mut d, &mut now, park, 62.0);
    d.on_tap(now);
    let tw = d.step(now + DT, park);
    now += DT;
    assert_eq!(tw.scene, Scene::TouchWake);
    let r_from_tw = run(&mut d, &mut now, reverse, 0.55);
    let first_r4 = last(&r_from_tw);
    assert_eq!(first_r4.scene, Scene::GearR);

    // 5. Higher-priority FCW warning still preempts GearR while keeping R gear badge.
    let mut reverse_fcw = reverse;
    reverse_fcw.events = Events(Events::FCW);
    let fcw_frame = d.step(now + DT, reverse_fcw);
    let t_fcw = targets(&fcw_frame, &DAY);
    assert_eq!(fcw_frame.scene, Scene::Fcw);
    assert_eq!(t_fcw.gear, b'R');
}

#[test]
fn park_wake_reverse_first_frame_renders_chevron_at_t0() {
    let mut painter = Painter::new();
    let mut rig = Rig::new();
    let reverse = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        standstill: true,
        gear: Gear::Reverse,
        ..Signals::NEUTRAL
    };
    let output = frame(Scene::ParkWake, reverse, 0.0);
    let tg = targets(&output, &DAY);
    assert_eq!(tg.gear, b'R');
    assert_eq!(tg.r_t, Some(0.0));
    // Snap prop I_GEAR to target so first-frame paint exercises the exact t=0 chevron branch.
    rig.update(0.0, 0.0, tg);
    let mut raster = Raster::new(W as usize, H as usize);
    let mut pen = Pen {
        draw: &mut *raster,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter.paint(&mut pen, &rig, &DAY, 0.0, None).unwrap();
    let amber_chevron = (168..205).any(|y| {
        let px = raster.px[y * raster.w + raster.w / 2];
        px[0] > 40.0 && px[0] > px[2] * 1.5
    });
    assert!(
        amber_chevron,
        "ParkWake in Reverse at t=0 must render at least one visible amber reverse chevron"
    );
}

#[test]
fn signal_loss_invalidates_park_shots_and_cycle_history_without_blocking_warnings() {
    use super::director::ParkMood;
    let base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..base
    };
    let drive = Signals {
        gear: Gear::Drive,
        ..base
    };
    let stale = Signals {
        car_fresh: false,
        gear: Gear::Other,
        ..base
    };

    let mut d = Director::new();
    let mut now = 0.0;
    // Enter P -> fires GearP Happy shot, then immediately lose signal.
    run(&mut d, &mut now, drive, 0.8);
    let p1 = run(&mut d, &mut now, park, 0.4);
    assert_eq!(last(&p1).scene, Scene::GearP);

    let lost = run(&mut d, &mut now, stale, 0.1);
    assert_ne!(
        last(&lost).scene,
        Scene::GearP,
        "signal loss must invalidate in-progress GearP shot"
    );
    assert_eq!(last(&lost).overlays.park_mood, ParkMood::Normal);

    // Recover into D -> must NOT fire Question (previous park cycle history invalidated).
    let rec_d = run(&mut d, &mut now, drive, 0.6);
    assert!(
        rec_d
            .iter()
            .all(|o| o.overlays.park_mood != ParkMood::Question),
        "signal recovery to D must not fire Question from invalidated park cycle"
    );

    // Then enter P after signal loss + D: cycle was invalidated, must NOT fire MildSmile.
    // (Either normal Happy or no fake MildSmile from old cycle.)
    let mut d2 = Director::new();
    let mut now2 = 0.0;
    run(&mut d2, &mut now2, drive, 0.8);
    run(&mut d2, &mut now2, park, 0.5);
    run(&mut d2, &mut now2, drive, 0.5); // sets park_d_seen = true
                                         // Lose signal before re-entering P
    run(&mut d2, &mut now2, stale, 0.5);
    let rec_p = run(&mut d2, &mut now2, park, 0.5);
    assert!(
        rec_p
            .iter()
            .all(|o| o.overlays.park_mood != ParkMood::MildSmile),
        "signal recovery to P must not fire MildSmile from invalidated park cycle"
    );

    // Unrelated FCW warning still takes priority during signal loss.
    let mut stale_fcw = stale;
    stale_fcw.events = Events(Events::FCW);
    let fcw = d2.step(now2 + DT, stale_fcw);
    assert_eq!(fcw.scene, Scene::Fcw);
}

#[test]
fn unconfirmed_reverse_tick_does_not_paint_reverse_arrow_over_gear_p_or_d() {
    let base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..base
    };
    let drive = Signals {
        gear: Gear::Drive,
        ..base
    };
    let reverse = Signals {
        gear: Gear::Reverse,
        ..base
    };

    let has_amber_chevron = |raster: &Raster| {
        (168..210).any(|y| {
            let px = raster.px[y * raster.w + raster.w / 2];
            px[0] > 40.0 && px[0] > px[1] * 0.9 && px[0] > px[2] * 1.5
        })
    };

    let mut d = Director::new();
    let mut now = 0.0;
    let mut rig = Rig::new();
    let mut painter = Painter::new();

    // 1. Confirmed D -> P (GearP active) -> 1-tick unconfirmed R.
    for out in run(&mut d, &mut now, drive, 0.8) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
    }
    for out in run(&mut d, &mut now, park, 0.5) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
    }
    now += DT;
    let glitch_p = d.step(now, reverse);
    assert_eq!(glitch_p.scene, Scene::GearP);
    assert_eq!(glitch_p.signals.gear, Gear::Park);
    let tg_p = targets(&glitch_p, &DAY);
    assert_eq!(
        tg_p.gear, b'P',
        "unconfirmed 1-tick R must not overwrite GearP badge"
    );
    assert!(tg_p.r_t.is_none());
    rig.update(DT as f32, now as f32, tg_p);
    let mut raster = Raster::new(W as usize, H as usize);
    let mut pen = Pen {
        draw: &mut *raster,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter
        .paint(&mut pen, &rig, &DAY, now as f32, None)
        .unwrap();
    assert!(
        !has_amber_chevron(&raster),
        "unconfirmed 1-tick R must not paint amber reverse arrow over GearP"
    );

    // 2. Confirmed P -> D (GearD active) -> 1-tick unconfirmed R.
    for out in run(&mut d, &mut now, park, 0.4) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
    }
    for out in run(&mut d, &mut now, drive, 0.5) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
    }
    now += DT;
    let glitch_d = d.step(now, reverse);
    assert_eq!(glitch_d.scene, Scene::GearD);
    assert_eq!(glitch_d.signals.gear, Gear::Drive);
    let tg_d = targets(&glitch_d, &DAY);
    assert_eq!(
        tg_d.gear, b'D',
        "unconfirmed 1-tick R must not overwrite GearD badge"
    );
    assert!(tg_d.r_t.is_none());
    rig.update(DT as f32, now as f32, tg_d);
    let mut raster2 = Raster::new(W as usize, H as usize);
    let mut pen2 = Pen {
        draw: &mut *raster2,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter
        .paint(&mut pen2, &rig, &DAY, now as f32, None)
        .unwrap();
    assert!(
        !has_amber_chevron(&raster2),
        "unconfirmed 1-tick R must not paint amber reverse arrow over GearD"
    );

    // 3. Confirmed R + FCW (gear == b'R', r_t == None): even with I_GEAR fading, no phantom chevron.
    for out in run(&mut d, &mut now, reverse, 0.6) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
    }
    let mut reverse_fcw = reverse;
    reverse_fcw.events = Events(Events::FCW);
    now += DT;
    let fcw = d.step(now, reverse_fcw);
    assert_eq!(fcw.scene, Scene::Fcw);
    let tg_fcw = targets(&fcw, &DAY);
    assert_eq!(tg_fcw.gear, b'R');
    assert!(tg_fcw.r_t.is_none());
    rig.update(DT as f32, now as f32, tg_fcw);
    let mut raster3 = Raster::new(W as usize, H as usize);
    let mut pen3 = Pen {
        draw: &mut *raster3,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter
        .paint(&mut pen3, &rig, &DAY, now as f32, None)
        .unwrap();
    assert!(
        !has_amber_chevron(&raster3),
        "r_t == None must not paint phantom reverse chevrons while I_GEAR fades"
    );
}

#[test]
fn stale_car_fresh_false_with_residual_drive_does_not_retrigger_gear_d() {
    let base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        standstill: true,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..base
    };
    let drive = Signals {
        gear: Gear::Drive,
        ..base
    };
    let stale_drive = Signals {
        car_fresh: false,
        gear: Gear::Drive,
        ..base
    };

    // Case A: In Park, D held just short of debounce, then car_fresh drops with residual D.
    let mut d = Director::new();
    let mut now = 0.0;
    let mut rig = Rig::new();
    for out in run(&mut d, &mut now, park, 0.8) {
        rig.update(DT as f32, now as f32, targets(&out, &DAY));
    }
    for out in run(&mut d, &mut now, drive, 0.25) {
        rig.update(DT as f32, now as f32, targets(&out, &DAY));
    }
    for out in run(&mut d, &mut now, stale_drive, 0.6) {
        let tg = targets(&out, &DAY);
        rig.update(DT as f32, now as f32, tg);
        assert_ne!(
            out.scene,
            Scene::GearD,
            "car_fresh=false with residual D must never trigger GearD"
        );
        assert_ne!(tg.gear, b'D', "car_fresh=false must not emit D gear badge");
    }

    // Case B: Active GearD shot cleared by car_fresh=false with residual D on the same tick.
    let mut d2 = Director::new();
    let mut now2 = 0.0;
    let mut rig2 = Rig::new();
    for out in run(&mut d2, &mut now2, park, 0.8) {
        rig2.update(DT as f32, now2 as f32, targets(&out, &DAY));
    }
    let d_frames = run(&mut d2, &mut now2, drive, 0.5);
    assert_eq!(last(&d_frames).scene, Scene::GearD);
    for out in d_frames {
        rig2.update(DT as f32, now2 as f32, targets(&out, &DAY));
    }
    now2 += DT;
    let stale_out = d2.step(now2, stale_drive);
    let tg_stale = targets(&stale_out, &DAY);
    rig2.update(DT as f32, now2 as f32, tg_stale);
    assert_ne!(
        stale_out.scene,
        Scene::GearD,
        "car_fresh=false with residual D must clear GearD and not regenerate it in the same tick"
    );
    assert_ne!(tg_stale.gear, b'D');
}

#[test]
fn tunnel_day_entry_and_exit_follow_approved_motion_and_glare_squint() {
    let outdoor_day = Signals {
        light_sensor: 99.5, // real-car daytime outdoor (0.5% exposureValPercent)
        navi_tunnel: false,
        ..driving()
    };
    let portal_entry = Signals {
        light_sensor: 96.3, // portal darkening right at 0->1 edge (00000487--18)
        navi_tunnel: true,
        ..driving()
    };
    let inside_tunnel = Signals {
        light_sensor: 81.5, // real-car daytime inside tunnel (18.5% exposureValPercent)
        navi_tunnel: true,
        ..driving()
    };
    let exit_day = Signals {
        light_sensor: 98.0, // real-car daytime exit (2.0% exposureValPercent)
        navi_tunnel: false,
        ..driving()
    };

    let mut d = Director::new();
    let mut now = 0.0;
    let mut rig = Rig::new();
    let mut painter = Painter::new();

    // Establish outdoor daytime baseline.
    for out in run(&mut d, &mut now, outdoor_day, 2.0) {
        rig.update(DT as f32, now as f32, targets(&out, &DAY));
    }

    // Enter tunnel: debounces 0.25s, then plays 3.0s daytime TunnelEntry.
    let entry_frames = run(&mut d, &mut now, portal_entry, 1.0);
    let peak_entry = entry_frames
        .iter()
        .find(|o| o.scene == Scene::TunnelEntry && o.t >= 0.65)
        .expect("daytime TunnelEntry must trigger and reach peak");
    assert!(peak_entry.overlays.tunnel_day);
    let tg_entry = targets(peak_entry, &DAY);
    assert!(tg_entry.face[F::Ew as usize] > 70.0);
    assert!(tg_entry.face[F::Eh as usize] > 87.0);
    assert!(tg_entry.face[F::Er as usize] > 34.5);
    assert!(tg_entry.sep_delta > 2.0);
    assert!(tg_entry.face[F::Gy as usize] < -3.0);
    assert_eq!(tg_entry.squint_b, 0.0);
    assert!(tg_entry.suppress_blink);

    // Settle inside tunnel after 3.0s entry animation completes.
    let inside_frames = run(&mut d, &mut now, inside_tunnel, 3.0);
    assert_eq!(
        last(&inside_frames).scene,
        Scene::Cruise,
        "inside tunnel must settle back to calm Cruise"
    );

    // Exit tunnel into bright daytime sun: debounces 0.25s, then plays 3.0s daytime TunnelExit.
    let exit_frames = run(&mut d, &mut now, exit_day, 1.4);
    let peak_exit = exit_frames
        .iter()
        .find(|o| o.scene == Scene::TunnelExit && o.t >= 0.85)
        .expect("daytime TunnelExit must trigger and reach glare peak");
    assert!(peak_exit.overlays.tunnel_day);
    let tg_exit = targets(peak_exit, &DAY);
    assert!(tg_exit.face[F::LidT as usize] > 0.30);
    assert!(tg_exit.squint_b > 0.18);
    assert!(tg_exit.face[F::Tilt as usize] > 0.12);
    assert!(tg_exit.sep_delta < -3.5);
    assert!(tg_exit.face[F::Eh as usize] < 71.0);
    assert!(tg_exit.face[F::Gy as usize] > 3.5);
    assert!(tg_exit.face[F::Rot as usize] > 0.015);
    assert!(tg_exit.suppress_blink);

    // Render through Rig + Painter to confirm clean emerald glare-squint rendering.
    rig.update(DT as f32, now as f32, tg_exit);
    let mut raster = Raster::new(W as usize, H as usize);
    let mut pen = Pen {
        draw: &mut *raster,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    painter
        .paint(&mut pen, &rig, &DAY, now as f32, None)
        .unwrap();
    let emerald_px = raster
        .px
        .iter()
        .filter(|px| px[1] > 100.0 && px[1] > px[0])
        .count();
    assert!(
        emerald_px > 500,
        "TunnelExit must paint visible emerald eyes"
    );

    // Settle back to Cruise after 3.0s exit animation completes.
    let after_exit = run(&mut d, &mut now, exit_day, 3.0);
    assert_eq!(last(&after_exit).scene, Scene::Cruise);
}

#[test]
fn tunnel_night_entry_is_minimal_and_exit_has_zero_glare_squint() {
    // Real-car nighttime outdoor light_sensor (~95.1%, 4.9% exposureValPercent from 0000044a/0000044b).
    let outdoor_night = Signals {
        light_sensor: 95.1,
        navi_tunnel: false,
        ..driving()
    };
    let inside_night = Signals {
        light_sensor: 90.0,
        navi_tunnel: true,
        ..driving()
    };

    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, outdoor_night, 2.0);

    let entry = run(&mut d, &mut now, inside_night, 1.0);
    let peak_entry = entry
        .iter()
        .find(|o| o.scene == Scene::TunnelEntry && o.t >= 0.55)
        .expect("nighttime TunnelEntry must trigger");
    assert!(!peak_entry.overlays.tunnel_day);
    let tg_entry = targets(peak_entry, &DAY);
    assert!(tg_entry.face[F::Eh as usize] > 78.5 && tg_entry.face[F::Eh as usize] < 80.5);
    assert!(tg_entry.face[F::Er as usize] < 32.0);
    assert!(
        (0.089..=0.095).contains(&tg_entry.face[F::LidT as usize]),
        "night entry upper lid must follow approved 0.12->0.09 curve, got {}",
        tg_entry.face[F::LidT as usize]
    );
    assert_eq!(tg_entry.sep_delta, 0.0);
    assert_eq!(tg_entry.squint_b, 0.0);

    run(&mut d, &mut now, inside_night, 2.5);
    let exit = run(&mut d, &mut now, outdoor_night, 1.2);
    let peak_exit = exit
        .iter()
        .find(|o| o.scene == Scene::TunnelExit && o.t >= 0.60)
        .expect("nighttime TunnelExit must trigger");
    assert!(!peak_exit.overlays.tunnel_day);
    let tg_exit = targets(peak_exit, &DAY);
    assert_eq!(
        tg_exit.squint_b, 0.0,
        "nighttime exit must have zero lower-lid squint"
    );
    assert_eq!(
        tg_exit.face[F::Tilt as usize],
        0.0,
        "nighttime exit must have zero tilt"
    );
    assert_eq!(
        tg_exit.sep_delta, 0.0,
        "nighttime exit must not narrow eye spacing"
    );
    assert_eq!(tg_exit.face[F::Rot as usize], 0.0);
    assert!(tg_exit.face[F::LidT as usize] <= 0.011);
}

#[test]
fn tunnel_false_trigger_prevention_and_high_priority_non_interference() {
    let day_out = Signals {
        light_sensor: 99.5,
        navi_tunnel: false,
        ..driving()
    };
    let day_dark_no_tunnel = Signals {
        light_sensor: 81.5,
        navi_tunnel: false,
        ..driving()
    };
    let day_in = Signals {
        light_sensor: 81.5,
        navi_tunnel: true,
        ..driving()
    };

    // 1. Brightness drop alone (underpass/shadow/night rain) without navi_tunnel never triggers.
    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, day_out, 1.5);
    let shadow = run(&mut d, &mut now, day_dark_no_tunnel, 2.0);
    let bright_again = run(&mut d, &mut now, day_out, 2.0);
    assert!(shadow
        .iter()
        .chain(bright_again.iter())
        .all(|o| !matches!(o.scene, Scene::TunnelEntry | Scene::TunnelExit)));

    // 2. Short CAN glitch (< 0.25s debounce) never triggers.
    let glitch = run(&mut d, &mut now, day_in, 0.15);
    let recover = run(&mut d, &mut now, day_out, 0.5);
    assert!(glitch
        .iter()
        .chain(recover.iter())
        .all(|o| !matches!(o.scene, Scene::TunnelEntry | Scene::TunnelExit)));

    // 3. Starting already inside a tunnel never fires a spurious entry.
    let mut d_in = Director::new();
    let mut now_in = 0.0;
    let booted_in = run(&mut d_in, &mut now_in, day_in, 1.0);
    assert!(booted_in.iter().all(|o| o.scene != Scene::TunnelEntry));

    // 4. Standstill / Park / Reverse / stale car_fresh never triggers.
    let mut d_stop = Director::new();
    let mut now_stop = 0.0;
    let stopped = Signals {
        v_ego: 0.0,
        standstill: true,
        light_sensor: 99.5,
        ..driving()
    };
    run(&mut d_stop, &mut now_stop, stopped, 1.0);
    let stop_in = run(
        &mut d_stop,
        &mut now_stop,
        Signals {
            navi_tunnel: true,
            ..stopped
        },
        0.8,
    );
    assert!(stop_in.iter().all(|o| o.scene != Scene::TunnelEntry));

    // 5. High-priority scenes (FCW, Lane change, Reverse, Speedup) always preempt TunnelEntry.
    let mut d_hi = Director::new();
    let mut now_hi = 0.0;
    run(&mut d_hi, &mut now_hi, day_out, 1.5);
    let entered = run(&mut d_hi, &mut now_hi, day_in, 0.5);
    assert_eq!(last(&entered).scene, Scene::TunnelEntry);

    // Lane change preempts TunnelEntry.
    let mut lane = day_in;
    lane.left_blinker = true;
    lane.lane_change = true;
    now_hi += DT;
    assert_eq!(d_hi.step(now_hi, lane).scene, Scene::Lane);

    // Confirmed Reverse preempts TunnelEntry.
    let mut d_rev = Director::new();
    let mut now_rev = 0.0;
    run(&mut d_rev, &mut now_rev, day_out, 1.5);
    assert_eq!(
        last(&run(&mut d_rev, &mut now_rev, day_in, 0.5)).scene,
        Scene::TunnelEntry
    );
    let rev = Signals {
        gear: Gear::Reverse,
        v_ego: 0.0,
        standstill: true,
        ..day_in
    };
    let rev_frames = run(&mut d_rev, &mut now_rev, rev, 0.6);
    assert_eq!(last(&rev_frames).scene, Scene::GearR);

    // FCW preempts TunnelEntry.
    let mut fcw = day_in;
    fcw.events = Events(Events::FCW);
    now_hi += DT;
    assert_eq!(d_hi.step(now_hi, fcw).scene, Scene::Fcw);
}

#[test]
fn tunnel_does_not_cover_close_lead_or_combined_lead_and_lane_change() {
    let day_out = Signals {
        light_sensor: 99.5,
        navi_tunnel: false,
        ..driving()
    };
    let close_lead_in = Signals {
        light_sensor: 81.5,
        navi_tunnel: true,
        lead: true,
        lead_d: 12.0,
        lead_v: 15.0,
        ..driving()
    };
    let close_lead_and_lane_in = Signals {
        left_blinker: true,
        lane_change: true,
        ..close_lead_in
    };

    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, day_out, 1.5);

    // Close lead alone must never be covered by TunnelEntry.
    let lead_frames = run(&mut d, &mut now, close_lead_in, 1.0);
    assert!(
        lead_frames.iter().all(|o| o.scene == Scene::Lead),
        "close lead must not be covered by TunnelEntry"
    );

    // Combined close lead + lane change must also never be covered by TunnelEntry.
    let combo_frames = run(&mut d, &mut now, close_lead_and_lane_in, 1.0);
    assert!(
        combo_frames
            .iter()
            .all(|o| !matches!(o.scene, Scene::TunnelEntry | Scene::TunnelExit)),
        "combined close lead + lane change must never be covered by tunnel scenes"
    );
}

#[test]
fn tunnel_light_sensor_nan_is_ignored_and_missing_baseline_expires() {
    let day_out = Signals {
        light_sensor: 99.5,
        navi_tunnel: false,
        ..driving()
    };
    let nan_out = Signals {
        light_sensor: f32::NAN,
        navi_tunnel: false,
        ..driving()
    };
    let missing_out = Signals {
        light_sensor: -1.0,
        navi_tunnel: false,
        ..driving()
    };
    let missing_in = Signals {
        light_sensor: -1.0,
        navi_tunnel: true,
        ..driving()
    };

    // 1. Brief NaN/Inf spike does not corrupt a fresh daytime baseline.
    let mut d1 = Director::new();
    let mut now1 = 0.0;
    run(&mut d1, &mut now1, day_out, 2.0);
    run(&mut d1, &mut now1, nan_out, 0.5);
    let entry1 = run(&mut d1, &mut now1, missing_in, 0.8);
    let seen1 = entry1
        .iter()
        .find(|o| o.scene == Scene::TunnelEntry)
        .expect("TunnelEntry after brief NaN");
    assert!(
        seen1.overlays.tunnel_day,
        "brief NaN must be ignored without corrupting fresh daytime baseline"
    );

    // 2. Sustained missing light_sensor (>= 30s) expires the old daytime baseline -> night/calm.
    let mut d2 = Director::new();
    let mut now2 = 0.0;
    run(&mut d2, &mut now2, day_out, 2.0);
    run(&mut d2, &mut now2, missing_out, 31.0);
    let entry2 = run(&mut d2, &mut now2, missing_in, 0.8);
    let seen2 = entry2
        .iter()
        .find(|o| o.scene == Scene::TunnelEntry)
        .expect("TunnelEntry after expired light_sensor");
    assert!(
        !seen2.overlays.tunnel_day,
        "expired light_sensor (>=30s) must not reuse stale daytime baseline"
    );
}

#[test]
fn tunnel_exit_needs_a_recent_rise_and_accepts_late_sunlight() {
    for (inside, outside, delay, expected) in [
        (94., 96., 0, true),
        (94.1, 96., 0, false),
        (90., 72., 0, false),
        (97., 97., 0, false),
        (90., 95.9, 0, false),
        (90., 96., 16, true),
        (90., 96., 17, false),
    ] {
        let mut d = Director::new();
        let mut now = 0.;
        run(
            &mut d,
            &mut now,
            Signals {
                navi_tunnel: true,
                light_sensor: inside,
                ..driving()
            },
            4.,
        );
        for i in 0..=25 {
            now += DT;
            let light_sensor = if i < 5 + delay { inside } else { outside };
            let o = d.step(
                now,
                Signals {
                    light_sensor,
                    ..driving()
                },
            );
            if i >= 5 {
                assert_eq!(o.scene, Scene::TunnelExit);
                assert_eq!(
                    o.overlays.tunnel_day,
                    expected && i >= 5 + delay,
                    "{inside} {outside} {delay} {i}"
                );
                assert!((o.t - (i - 5) as f32 * DT as f32).abs() < 0.001);
            }
        }
    }
}

#[test]
fn delayed_tunnel_sunlight_eases_in_without_restarting_the_exit() {
    for delay in [8, 12, 16] {
        let mut d = Director::new();
        let mut now = 0.;
        let mut s = Signals {
            navi_tunnel: true,
            light_sensor: 90.,
            ..driving()
        };
        run(&mut d, &mut now, s, 4.);
        s.navi_tunnel = false;
        let dim = run(&mut d, &mut now, s, (5 + delay) as f64 * DT);
        let mut prev = targets(&last(&dim), &DAY);
        assert_eq!((prev.squint_b, prev.sep_delta), (0., 0.));
        s.light_sensor = 96.;
        for i in 0..=8 {
            now += DT;
            let o = d.step(now, s);
            assert_eq!(o.scene, Scene::TunnelExit);
            assert!(o.overlays.tunnel_day);
            assert!((o.t - (delay + i) as f32 * DT as f32).abs() < 0.001);
            let tg = targets(&o, &DAY);
            if i == 0 {
                assert_eq!((tg.squint_b, tg.sep_delta), (0., 0.));
            } else if i <= 5 {
                assert!(tg.squint_b > prev.squint_b && tg.sep_delta < prev.sep_delta);
            }
            assert!((tg.squint_b - prev.squint_b).abs() < 0.08);
            assert!((tg.sep_delta - prev.sep_delta).abs() < 1.5);
            prev = tg;
        }
        assert_eq!((prev.squint_b, prev.sep_delta), (0.21, -4.));
    }
}

#[test]
fn tunnel_exit_uses_only_the_last_two_seconds_of_rises() {
    for (frames, day) in [(45, true), (46, false)] {
        let mut d = Director::new();
        let mut now = 0.;
        let mut s = Signals {
            navi_tunnel: true,
            light_sensor: 90.,
            ..driving()
        };
        run(&mut d, &mut now, s, 4.);
        s.light_sensor = 96.;
        // A step at frame 0 qualifies through frame 9. Confirmation is five frames after exit.
        run(&mut d, &mut now, s, (frames - 1) as f64 * DT);
        s.navi_tunnel = false;
        let exit = run(&mut d, &mut now, s, 6. * DT);
        assert_eq!(last(&exit).scene, Scene::TunnelExit);
        assert_eq!(last(&exit).overlays.tunnel_day, day);
    }
}

#[test]
fn tunnel_rlog_replay_transitions_cleanly() {
    // Default synthetic profile matching 00000487--261543f518--18--rlog.zst (60s daytime tunnel),
    // or full 1200-frame real rlog TSV when `MICI_TUNNEL_RLOG_TSV` is provided.
    let mut d = Director::new();
    let mut entries = 0usize;
    let mut exits = 0usize;
    let mut day_entries = 0usize;
    let mut day_exits = 0usize;
    let mut prev = Scene::Boot;
    let mut feed = |t: f64, tun: bool, ls: f32, v_ego: f32, standstill: bool| {
        let s = Signals {
            navi_tunnel: tun,
            light_sensor: ls,
            v_ego,
            standstill,
            ..driving()
        };
        let out = d.step(t, s);
        if out.scene == Scene::TunnelEntry && prev != Scene::TunnelEntry {
            entries += 1;
            if out.overlays.tunnel_day {
                day_entries += 1;
            }
        }
        if out.scene == Scene::TunnelExit && prev != Scene::TunnelExit {
            exits += 1;
            if out.overlays.tunnel_day {
                day_exits += 1;
            }
        }
        prev = out.scene;
    };
    if let Ok(path) = std::env::var("MICI_TUNNEL_RLOG_TSV") {
        let text = std::fs::read_to_string(&path).expect("read MICI_TUNNEL_RLOG_TSV");
        for line in text.lines() {
            let mut cols = line.split('\t');
            let t: f64 = cols.next().unwrap().parse().unwrap();
            let tun = cols.next().unwrap() == "1";
            let ls: f32 = cols.next().unwrap().parse().unwrap();
            let v_ego: f32 = cols.next().unwrap().parse().unwrap();
            let standstill = cols.next().unwrap() == "1";
            feed(t, tun, ls, v_ego, standstill);
        }
    } else {
        for i in 0..1200 {
            let t = i as f64 * DT;
            let tun = (9.9..19.5).contains(&t);
            let ls = if tun {
                if t < 10.2 {
                    96.3
                } else {
                    81.5
                }
            } else if (19.5..19.8).contains(&t) {
                98.0
            } else {
                99.5
            };
            feed(t, tun, ls, 22.0, false);
        }
    }
    assert_eq!(entries, 1, "expected exactly 1 TunnelEntry across segment");
    assert_eq!(exits, 1, "expected exactly 1 TunnelExit across segment");
    assert_eq!(day_entries, 1, "expected daytime classification on entry");
    assert_eq!(day_exits, 1, "expected daytime classification on exit");
}

#[test]
fn single_tap_random_reactions_tickle_and_priority_blocks() {
    use super::director::TapReactKind;

    let mut d = Director::new();
    let mut now = 0.0;
    let cruise = driving();
    run(&mut d, &mut now, cruise, 4.0);
    assert_eq!(d.step(now + DT, cruise).scene, Scene::Cruise);
    now += DT;

    // Consecutive single taps (> 2s apart) pick non-repeating reactions and return to Cruise.
    let mut prev_kind: Option<TapReactKind> = None;
    for _ in 0..8 {
        assert!(d.on_tap(now), "single tap in calm Cruise must fire");
        let out = d.step(now + DT, cruise);
        now += DT;
        assert_eq!(out.scene, Scene::TapReact);
        assert_ne!(
            Some(out.overlays.tap_react),
            prev_kind,
            "consecutive single taps must not repeat the same reaction"
        );
        prev_kind = Some(out.overlays.tap_react);
        run(&mut d, &mut now, cruise, 2.2);
        assert_eq!(
            d.step(now + DT, cruise).scene,
            Scene::Cruise,
            "single tap reaction must return to Cruise"
        );
        now += DT;
    }

    // 3 taps within 2.0 s trigger Tickle (> <), ignoring a 4th tap while active.
    assert!(d.on_tap(now));
    now += 0.3;
    d.step(now, cruise);
    assert!(d.on_tap(now));
    now += 0.3;
    d.step(now, cruise);
    assert!(d.on_tap(now));
    let tickle = d.step(now + DT, cruise);
    now += DT;
    assert_eq!(tickle.scene, Scene::Tickle);
    let tg_tickle = targets(&tickle, &DAY);
    assert_eq!(tg_tickle.face[F::Ln as usize], 1.0);
    assert_eq!(tg_tickle.props[p::BLUSH], 1.0);
    assert!(
        !d.on_tap(now + 0.1),
        "additional taps during Tickle must be ignored"
    );
    run(&mut d, &mut now, cruise, 2.7);
    assert_eq!(d.step(now + DT, cruise).scene, Scene::Cruise);
    now += DT;

    // Blocked during warning, lane change, and reverse.
    let warn = Signals {
        critical: true,
        ..cruise
    };
    d.step(now + DT, warn);
    now += DT;
    assert!(!d.on_tap(now), "tap during warning must be blocked");

    let lane = Signals {
        lane_change: true,
        left_blinker: true,
        ..cruise
    };
    d.step(now + DT, lane);
    now += DT;
    assert!(!d.on_tap(now), "tap during lane change must be blocked");

    let rev = Signals {
        gear: Gear::Reverse,
        standstill: true,
        v_ego: 0.0,
        enabled: false,
        ..cruise
    };
    run(&mut d, &mut now, rev, 0.8);
    assert!(!d.on_tap(now), "tap in Reverse must be blocked");
}

#[test]
fn long_press_petting_does_not_collide_with_horizontal_swipe() {
    use super::{FaceTouch, PET_HOLD_SECS, PET_MAX_MOVE_PX};
    use openpilot_ui_framework::geometry::Point;

    let mut face = FaceView::new();
    let mut touch = FaceTouch::default();
    let mut raster = Raster::new(536, 240);
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    let cruise = driving();
    let mut now = 0.0;
    for _ in 0..80 {
        now += DT;
        face.render_signals(cruise, rect, now, &mut raster).unwrap();
    }

    // 1. Horizontal swipe (>= 18 px) cancels before 0.5 s and fires neither Pet nor Tap.
    touch.on_press(Point { x: 100.0, y: 120.0 }, now, &mut face);
    touch.on_move(
        Point {
            x: 100.0 + PET_MAX_MOVE_PX + 2.0,
            y: 120.0,
        },
        now + 0.1,
        &mut face,
    );
    touch.update(true, true, now + PET_HOLD_SECS + 0.1, &mut face);
    assert!(!touch.on_release(now + PET_HOLD_SECS + 0.15, &mut face));
    now += PET_HOLD_SECS + 0.2;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Cruise);

    // 2. Stationary hold >= 0.5 s activates Pet; releasing glides back without firing Tap.
    touch.on_press(Point { x: 200.0, y: 120.0 }, now, &mut face);
    touch.on_move(Point { x: 205.0, y: 123.0 }, now + 0.2, &mut face);
    touch.update(true, true, now + PET_HOLD_SECS + 0.05, &mut face);
    now += PET_HOLD_SECS + 0.05;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    let pet_out = face.output.unwrap();
    assert_eq!(pet_out.scene, Scene::Pet);
    assert!(pet_out.overlays.pet_active);
    let tg_pet = targets(&pet_out, &DAY);
    assert_eq!(tg_pet.face[F::Ln as usize], 1.0);
    assert_eq!(tg_pet.props[p::BLUSH], 1.0);

    // Scroller swipe interruption (interaction_gate = false) cancels petting immediately.
    touch.update(true, false, now + 0.1, &mut face);
    now += 0.15;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Cruise);
}

#[test]
fn startup_greeting_covers_all_four_time_periods_and_yields_to_warnings() {
    use super::director::GreetingKind;

    for (hour, expected) in [
        (7, GreetingKind::Morning),
        (13, GreetingKind::Noon),
        (19, GreetingKind::Evening),
        (23, GreetingKind::Night),
        (3, GreetingKind::Night),
    ] {
        let mut d = Director::new();
        let off = Signals {
            car_seen: true,
            car_fresh: true,
            started: false,
            local_hour: Some(hour),
            ..Signals::NEUTRAL
        };
        d.step(0.0, off);
        let on = Signals {
            started: true,
            gear: Gear::Park,
            standstill: true,
            ..off
        };
        let out = d.step(0.1, on);
        assert_eq!(
            out.scene,
            Scene::Greeting,
            "hour {hour} must start Greeting"
        );
        assert_eq!(out.overlays.greeting, expected);

        // Warning immediately preempts greeting.
        let warn = Signals {
            critical: true,
            ..on
        };
        assert_eq!(d.step(0.2, warn).scene, Scene::Takeover);
    }
}

fn greeting_ignition(hour: u8) -> (Signals, Signals) {
    let off = Signals {
        car_seen: true,
        car_fresh: true,
        started: false,
        local_hour: Some(hour),
        ..Signals::NEUTRAL
    };
    let on = Signals {
        started: true,
        started_time: 100.0,
        gear: Gear::Park,
        standstill: true,
        ..off
    };
    (off, on)
}

/// Scenes over `secs` from `now`, stepping every `DT`.
fn scenes(d: &mut Director, now: &mut f64, s: Signals, secs: f64) -> Vec<Scene> {
    run(d, now, s, secs).iter().map(|o| o.scene).collect()
}

#[test]
fn startup_greeting_plays_over_driver_search_then_returns_to_it() {
    use super::director::GreetingKind;
    let (off, on) = greeting_ignition(8);
    let on = Signals {
        face_detected: false,
        ..on
    };
    let mut d = Director::new();
    d.step(0.0, off);
    let mut now = 0.0;
    let seen = scenes(&mut d, &mut now, on, GreetingKind::Morning.duration() - 0.1);
    assert!(seen.iter().all(|s| *s == Scene::Greeting), "{seen:?}");
    let after = scenes(&mut d, &mut now, on, 0.5);
    let back = after.iter().position(|s| *s != Scene::Greeting).unwrap();
    assert!(
        after[back..].iter().all(|s| *s == Scene::DmSearch),
        "{after:?}"
    );
}

#[test]
fn startup_greeting_plays_over_parking_ultrasonic_then_returns_to_it() {
    let (off, on) = greeting_ignition(13);
    let on = Signals {
        parking_proximity: 2,
        face_detected: true,
        ..on
    };
    let mut d = Director::new();
    d.step(0.0, off);
    let first = d.step(0.05, on);
    assert_eq!(first.scene, Scene::Greeting);
    assert_eq!(first.overlays.park_prox_level, 0);
    let mut now = 0.05;
    let later = run(&mut d, &mut now, on, 3.0);
    let last = later.last().unwrap();
    assert_eq!(last.scene, Scene::ParkProximity);
    assert_eq!(last.overlays.park_prox_level, 2);
}

#[test]
fn startup_greeting_yields_to_hazards_during_proximity() {
    let (off, on) = greeting_ignition(13);
    let mut d = Director::new();
    d.step(0.0, off);
    let parked = Signals {
        parking_proximity: 2,
        face_detected: true,
        ..on
    };
    assert_eq!(d.step(DT, parked).scene, Scene::Greeting);
    let hazard = Signals {
        left_blinker: true,
        right_blinker: true,
        ..parked
    };
    let out = d.step(2.0 * DT, hazard);
    assert_eq!(out.scene, Scene::ParkProximity);
    assert_eq!(out.overlays.park_prox_level, 2);
    assert_eq!(d.step(3.0 * DT, parked).scene, Scene::Greeting);
}

#[test]
fn startup_greeting_preserves_reverse_chevrons_when_the_sensors_clear() {
    let (off, on) = greeting_ignition(13);
    let mut d = Director::new();
    d.step(0.0, off);
    let reverse = Signals {
        gear: Gear::Reverse,
        parking_proximity: 3,
        ..on
    };
    let mut now = 0.0;
    let seen = scenes(&mut d, &mut now, reverse, 1.0);
    assert!(!seen.contains(&Scene::Greeting));
    assert_eq!(seen.last(), Some(&Scene::ParkProximity));
    let clear = Signals {
        parking_proximity: 5,
        ..reverse
    };
    let clearing = scenes(&mut d, &mut now, clear, 0.75);
    assert!(!clearing.contains(&Scene::Greeting));
    let out = d.step(now + DT, clear);
    assert_eq!(out.scene, Scene::GearR);
    assert!(targets(&out, &DAY).r_t.is_some());
}

#[test]
fn startup_greeting_plays_once_when_the_face_first_appears_already_started() {
    let (_, on) = greeting_ignition(19);
    let on = Signals {
        face_detected: false,
        ..on
    };
    let mut d = Director::new();
    // Hidden at ignition: only the background sync runs.
    d.sync_background(5.0, true, 100.0, false);
    d.sync_background(6.0, true, 100.0, false);
    let mut now = 10.0;
    assert_eq!(d.step(now, on).scene, Scene::Greeting);
    let seen = scenes(&mut d, &mut now, on, 6.0);
    let count = seen
        .windows(2)
        .filter(|w| w[0] != Scene::Greeting && w[1] == Scene::Greeting)
        .count();
    assert_eq!(count, 0, "no replay in the same drive: {seen:?}");
    assert_eq!(seen.last(), Some(&Scene::DmSearch));
    // Hiding and showing the face again in the same drive does not replay it.
    d.sync_background(now + 5.0, true, 100.0, false);
    now += 10.0;
    let again = scenes(&mut d, &mut now, on, 3.0);
    assert!(!again.contains(&Scene::Greeting), "{again:?}");
}

#[test]
fn startup_greeting_waits_for_a_warning_and_never_covers_it() {
    let (off, on) = greeting_ignition(13);
    let warn = Signals {
        critical: true,
        ..on
    };
    let mut d = Director::new();
    d.step(0.0, off);
    let mut now = 0.0;
    let seen = scenes(&mut d, &mut now, warn, 1.0);
    assert!(seen.iter().all(|s| *s == Scene::Takeover), "{seen:?}");
    // The greeting it held back plays once the warning is gone.
    assert_eq!(d.step(now + DT, on).scene, Scene::Greeting);
    now += DT;
    // A warning in the middle of the greeting takes the face at once.
    assert_eq!(d.step(now + DT, warn).scene, Scene::Takeover);
    let fcw = Signals { fcw: true, ..on };
    assert_eq!(d.step(now + 2.0 * DT, fcw).scene, Scene::Fcw);
}

#[test]
fn startup_greeting_returns_to_ready_and_is_dropped_if_it_never_finds_room() {
    use super::director::{GreetingKind, GREETING_WAIT_SECS};
    let (off, on) = greeting_ignition(13);
    let mut d = Director::new();
    d.step(0.0, off);
    let mut now = 0.0;
    let seen = scenes(&mut d, &mut now, on, GreetingKind::Noon.duration() + 0.5);
    assert_eq!(seen[0], Scene::Greeting);
    let last = *seen.last().unwrap();
    assert_ne!(last, Scene::Greeting);
    assert!(
        matches!(last, Scene::Ready | Scene::GearP | Scene::Stop),
        "{last:?}"
    );

    // Held back longer than the wait: the greeting is dropped, not played mid-drive.
    let mut d = Director::new();
    d.step(0.0, off);
    let warn = Signals {
        critical: true,
        ..on
    };
    let mut now = 0.0;
    let seen = scenes(&mut d, &mut now, warn, GREETING_WAIT_SECS + 1.0);
    assert!(!seen.contains(&Scene::Greeting), "{seen:?}");
    let back = scenes(&mut d, &mut now, on, 2.0);
    assert!(!back.contains(&Scene::Greeting), "{back:?}");
}

#[test]
fn drive_break_fires_every_30_minutes_with_hour_minute_captions_and_glyphs() {
    use super::targets::{format_drive_break_caption, Caption};

    for (mins, expected) in [
        (30, "30분 주행 중"),
        (60, "1시간 주행 중"),
        (90, "1시간 30분 주행 중"),
        (120, "2시간 주행 중"),
    ] {
        let mut cap = Caption::default();
        format_drive_break_caption(&mut cap, mins);
        assert_eq!(cap.as_str(), expected);
        // Verify every character is present in the embedded Jua / Nunito glyph tables.
        for ch in expected.chars() {
            let found = super::glyph_data::JUA.iter().any(|g| g.0 == ch)
                || super::glyph_data::NUNITO.iter().any(|g| g.0 == ch)
                || super::glyph_data::LABEL.iter().any(|g| g.0 == ch);
            assert!(found, "missing embedded glyph for '{ch}' in '{expected}'");
        }
    }

    // Advance 30 minutes (1800 s) in calm Cruise -> fires DriveBreak with "30분 주행 중".
    let mut d = Director::new();
    let cruise = driving();
    let mut now = 0.0;
    let mut fired_mins = Vec::new();
    for _ in 0..3700 {
        now += 0.5;
        let out = d.step(now, cruise);
        if out.scene == Scene::DriveBreak
            && fired_mins.last() != Some(&out.overlays.drive_break_mins)
        {
            fired_mins.push(out.overlays.drive_break_mins);
        }
    }
    assert_eq!(fired_mins, vec![30]);
}

#[test]
fn parking_ultrasonic_levels_flicker_hold_clear_and_warning_priority() {
    let mut d = Director::new();
    let mut now = 0.0;
    let rev_base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Reverse,
        standstill: true,
        v_ego: 0.0,
        ..Signals::NEUTRAL
    };
    run(&mut d, &mut now, rev_base, 1.0);
    assert_eq!(d.step(now + DT, rev_base).scene, Scene::GearR);
    now += DT;

    // Every level: the everyday eyes, moved and tinted by the ultrasonics alone. No sweat, no jitter.
    let lv1 = Signals {
        parking_proximity: 1,
        ..rev_base
    };
    let o1 = d.step(now + DT, lv1);
    now += DT;
    assert_eq!(o1.scene, Scene::ParkProximity);
    assert_eq!(o1.overlays.park_prox_level, 1);
    let t1 = targets(&o1, &DAY);
    assert_eq!(t1.sweat_count, 0);
    assert_eq!(t1.face[F::Jx as usize], 0.0);

    let lv2 = Signals {
        parking_proximity: 2,
        ..rev_base
    };
    let o2 = d.step(now + DT, lv2);
    now += DT;
    assert_eq!(o2.scene, Scene::ParkProximity);
    let t2 = targets(&o2, &DAY);
    assert_eq!(t2.sweat_count, 0);
    assert_eq!(t2.ultra.level, 2);
    assert_eq!(t2.face[F::Jx as usize], 0.0);

    let lv3 = Signals {
        parking_proximity: 3,
        ..rev_base
    };
    let o3 = d.step(now + DT, lv3);
    now += DT;
    assert_eq!(o3.scene, Scene::ParkProximity);
    let t3 = targets(&o3, &DAY);
    assert_ne!(t3.colors[super::targets::EYE], DAY.bad);
    assert_eq!(t3.sweat_count, 0);
    assert_eq!(t3.face, t1.face);
    assert!(t3.face[F::Eh as usize] >= 60.0, "no flat squashing in lv3");
    assert_eq!(t3.face[F::Halo as usize], 0.0, "no pulsing halo in lv3");

    // 3 <-> 5 flicker shorter than 0.55 s holds level 3.
    let clear = Signals {
        parking_proximity: 5,
        ..rev_base
    };
    run(&mut d, &mut now, clear, 0.4);
    assert_eq!(d.step(now + DT, clear).scene, Scene::ParkProximity);
    now += DT;

    // Sustained 5 lets go without any relief expression.
    let cleared = run(&mut d, &mut now, clear, 3.0);
    assert!(cleared.iter().all(|o| o.scene != Scene::ParkClear));
    assert_eq!(cleared.last().unwrap().scene, Scene::GearR);

    // Level 3 -> 0 (sensor off / timeout) clears IMMEDIATELY with NO relief.
    d.step(now + DT, lv3);
    now += DT;
    let off = Signals {
        parking_proximity: 0,
        ..rev_base
    };
    assert_eq!(d.step(now + DT, off).scene, Scene::GearR);

    // One zone at a time, straight from the message: the closest one leads, a blink holds it.
    let zones = |levels: [u32; 10]| Signals {
        parking_zones: (0..10).map(|i| levels[i] << (3 * i)).sum(),
        ..rev_base
    };
    d.step(now + DT, zones([5, 5, 5, 5, 3, 5, 5, 5, 2, 5]));
    let blink = d.step(now + 2.0 * DT, zones([5, 5, 5, 5, 5, 5, 5, 5, 2, 5]));
    now += 2.0 * DT;
    assert_eq!(blink.overlays.park_zones, [0, 0, 0, 0, 3, 0, 0, 0, 2, 0]);
    assert_eq!(blink.overlays.park_prox_level, 3);

    // Emergency warning always beats ultrasonic.
    let warn = Signals {
        critical: true,
        parking_proximity: 3,
        ..rev_base
    };
    let out = d.step(now + DT, warn);
    assert_eq!(out.scene, Scene::Takeover);
    assert_eq!(targets(&out, &DAY).ultra.level, 0);
}

/// A warning over the P motion ends it for good: the everyday face comes back behind the warning.
#[test]
fn a_warning_over_the_park_motion_is_not_followed_by_the_rest_of_it() {
    let base = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Drive,
        standstill: true,
        face_detected: true,
        ..Signals::NEUTRAL
    };
    let park = Signals {
        gear: Gear::Park,
        ..base
    };
    let mut d = Director::new();
    let mut now = 0.0;
    run(&mut d, &mut now, base, 1.0);
    let p = run(&mut d, &mut now, park, 0.9);
    assert_eq!(p.last().unwrap().scene, Scene::GearP);
    let warn = Signals {
        critical: true,
        ..park
    };
    assert_eq!(d.step(now + DT, warn).scene, Scene::Takeover);
    now += DT;
    let after = run(&mut d, &mut now, park, 3.0);
    assert!(after.iter().all(|o| o.scene != Scene::GearP), "{after:?}");
}

/// Owner 2026-12-14: meeting the eyes also works while stopped, as long as the face is not dozing.
#[test]
fn gaze_matches_while_stopped_until_the_face_dozes() {
    use super::{
        director::{PARK_SLEEP_AFTER, REST_AFTER},
        signals::SeatGaze,
    };
    let looking = SeatGaze {
        face_prob: 0.95,
        pitch: 0.02,
        yaw: 0.05,
        pitch_std: 0.08,
        yaw_std: 0.08,
    };
    let stopped = |gear, brake_hold| Signals {
        v_ego: 0.0,
        standstill: true,
        gear,
        brake_hold,
        dm_gaze_fresh: true,
        ..driving()
    };
    let look = |s| Signals {
        dm_driver_gaze: looking,
        ..s
    };
    let matched = |out: &[Output]| out.iter().any(|o| o.scene == Scene::GazeMatch);
    let rest = f64::from(REST_AFTER);

    for (hold, calm) in [(false, Scene::Stop), (true, Scene::Hold)] {
        let s = stopped(Gear::Drive, hold);
        // awake: the eyes answer, then the stop goes on and touch stays as blocked as before
        let (mut d, mut now) = settled();
        assert_eq!(last(&run(&mut d, &mut now, s, 3.0)).scene, calm);
        let out = run(&mut d, &mut now, look(s), 1.0);
        assert_eq!(last(&out).scene, Scene::GazeMatch, "{calm:?}");
        assert!(!d.on_tap(now) && !d.hold_pet(now), "{calm:?}");
        assert_eq!(last(&run(&mut d, &mut now, look(s), 4.0)).scene, calm);

        // dozing: no answer
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, s, rest + 1.0);
        let out = run(&mut d, &mut now, look(s), 3.0);
        assert!(!matched(&out), "{calm:?}");
        assert!(targets(&last(&out), &DAY).sleep.is_some(), "{calm:?}");

        // dozing off in the middle of it ends it
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, s, rest - 1.5);
        assert!(matched(&run(&mut d, &mut now, look(s), 1.2)), "{calm:?}");
        assert_eq!(last(&run(&mut d, &mut now, look(s), 0.5)).scene, calm);
    }

    // Park: awake, then asleep
    let s = stopped(Gear::Park, false);
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, s, 6.0);
    assert!(matched(&run(&mut d, &mut now, look(s), 1.2)));
    let (mut d, mut now) = settled();
    run(&mut d, &mut now, s, PARK_SLEEP_AFTER + 2.0);
    assert!(!matched(&run(&mut d, &mut now, look(s), 3.0)));

    // the other blocks still hold in a stop
    let s = stopped(Gear::Drive, false);
    for blocked in [
        Signals {
            left_blinker: true,
            ..look(s)
        },
        Signals {
            steering_deg: 35.0,
            ..look(s)
        },
        Signals {
            dm_gaze_fresh: false,
            ..look(s)
        },
    ] {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, s, 3.0);
        assert!(!matched(&run(&mut d, &mut now, blocked, 2.0)));
    }
}

/// Owner 2026-12-14: following a lead calmly does not stop the eyes from answering.
#[test]
fn gaze_matches_behind_a_steady_lead_but_not_while_closing_in() {
    use super::signals::SeatGaze;
    let follow = Signals {
        lead: true,
        lead_d: 14.0,
        lead_v: 0.0,
        dm_gaze_fresh: true,
        ..driving()
    };
    let look = |s| Signals {
        dm_driver_gaze: SeatGaze {
            face_prob: 0.95,
            pitch: 0.02,
            yaw: 0.05,
            pitch_std: 0.08,
            yaw_std: 0.08,
        },
        ..s
    };
    let matched = |out: &[Output]| out.iter().filter(|o| o.scene == Scene::GazeMatch).count();
    let following = || {
        let (mut d, mut now) = settled();
        assert_eq!(last(&run(&mut d, &mut now, follow, 2.0)).scene, Scene::Lead);
        (d, now)
    };

    // the whole reaction plays, not one frame of it, and the lead comes back
    let (mut d, mut now) = following();
    let out = run(&mut d, &mut now, look(follow), 5.0);
    assert!(matched(&out) as f64 * DT > 1.5, "{}", matched(&out));
    assert_eq!(last(&out).scene, Scene::Lead);

    let closing = Signals {
        lead_v: -6.0,
        ..follow
    };
    let braking = Signals {
        a_ego: -4.0,
        ..follow
    };
    for s in [
        closing,
        braking,
        Signals {
            lane_change: true,
            ..follow
        },
        Signals {
            steering_deg: 35.0,
            ..follow
        },
        Signals {
            source: Source::Hda,
            desired_speed: 60.0,
            set_kph: 80.0,
            ..follow
        },
        Signals {
            dm_level: 1,
            ..follow
        },
    ] {
        let (mut d, mut now) = following();
        assert_eq!(matched(&run(&mut d, &mut now, look(s), 1.5)), 0, "{s:?}");
    }
    // running up to the lead ends a reaction at once
    for s in [closing, braking] {
        let (mut d, mut now) = following();
        assert!(matched(&run(&mut d, &mut now, look(follow), 1.2)) > 0);
        assert_eq!(matched(&run(&mut d, &mut now, look(s), 0.5)[1..]), 0);
    }
}

#[test]
fn dm_gaze_matching_thresholds_cooldowns_edge_trigger_and_blocks() {
    use super::director::GazeReactKind;
    use super::signals::SeatGaze;

    let looking = SeatGaze {
        face_prob: 0.95,
        pitch: 0.02,
        yaw: 0.05,
        pitch_std: 0.08,
        yaw_std: 0.08,
    };
    let away = SeatGaze {
        face_prob: 0.95,
        pitch: 0.0,
        yaw: 0.45,
        pitch_std: 0.08,
        yaw_std: 0.08,
    };
    assert!(looking.looking_at_device());
    assert!(!away.looking_at_device());

    let mut d = Director::new();
    let mut now = 0.0;
    let base = Signals {
        dm_gaze_fresh: true,
        dm_driver_gaze: away,
        dm_passenger_gaze: away,
        ..driving()
    };
    run(&mut d, &mut now, base, 4.0);

    // Brief 0.4 s glance must NOT trigger.
    let driver_look = Signals {
        dm_driver_gaze: looking,
        ..base
    };
    run(&mut d, &mut now, driver_look, 0.4);
    assert_eq!(d.step(now + DT, driver_look).scene, Scene::Cruise);
    now += DT;

    // Sustained >= 0.8 s triggers Driver gaze match.
    run(&mut d, &mut now, driver_look, 0.5);
    let out = d.step(now + DT, driver_look);
    now += DT;
    assert_eq!(out.scene, Scene::GazeMatch);
    assert!(matches!(out.overlays.gaze_react, GazeReactKind::Driver(_)));

    // dm_level > 0 immediately aborts GazeMatch.
    let dm_warn = Signals {
        dm_level: 1,
        ..driver_look
    };
    assert_eq!(d.step(now + DT, dm_warn).scene, Scene::Distracted);
    now += DT;

    // Passenger gaze triggers independently with 25 s cooldown; requires look-away >= 0.5 s to re-arm.
    run(&mut d, &mut now, base, 2.5);
    let pass_look = Signals {
        dm_passenger_gaze: looking,
        ..base
    };
    run(&mut d, &mut now, pass_look, 0.9);
    let out_p = d.step(now + DT, pass_look);
    now += DT;
    assert_eq!(out_p.scene, Scene::GazeMatch);
    let first_p = match out_p.overlays.gaze_react {
        GazeReactKind::Passenger(v) => v,
        other => panic!("expected Passenger gaze react, got {other:?}"),
    };

    // Continuing to stare without looking away must NOT re-trigger even after 26 s.
    for _ in 0..56 {
        now += 0.5;
        let o = d.step(now, pass_look);
        if now > 36.0 {
            assert_ne!(o.scene, Scene::GazeMatch);
        }
    }
    // Look away >= 0.5 s, then stare >= 0.8 s -> re-triggers with a non-repeating variant!
    run(&mut d, &mut now, base, 0.7);
    run(&mut d, &mut now, pass_look, 0.9);
    let out_p2 = d.step(now + DT, pass_look);
    assert_eq!(out_p2.scene, Scene::GazeMatch);
    match out_p2.overlays.gaze_react {
        GazeReactKind::Passenger(v) => assert_ne!(
            v, first_p,
            "consecutive single-seat gaze reactions must not repeat the same variant"
        ),
        other => panic!("expected Passenger gaze react, got {other:?}"),
    }

    // Curve (|steering_deg| > 25) blocks gaze match.
    run(&mut d, &mut now, base, 2.5);
    let curve_look = Signals {
        steering_deg: 35.0,
        dm_passenger_gaze: looking,
        ..base
    };
    run(&mut d, &mut now, curve_look, 1.0);
    assert_ne!(d.step(now + DT, curve_look).scene, Scene::GazeMatch);
}

#[test]
fn ultrasonic_respects_driving_cues_and_preserves_reverse_r_and_hazard_render() {
    use super::signals::Source;

    let mut d = Director::new();
    let mut now = 0.0;
    let cruise = driving();
    run(&mut d, &mut now, cruise, 2.0);

    // Auto-deceleration (Cam), Curve, and LaneChange must NEVER be preempted by ultrasonic or ParkClear.
    let cam_prox = Signals {
        source: Source::Hda,
        set_kph: 80.0,
        v_cruise: 80.0,
        desired_speed: 60.0,
        v_ego: 75.0 / 3.6,
        parking_proximity: 3,
        ..cruise
    };
    assert_eq!(d.step(now + DT, cam_prox).scene, Scene::Cam);
    now += DT;

    let lane_prox = Signals {
        lane_change: true,
        left_blinker: true,
        parking_proximity: 3,
        ..cruise
    };
    // The slowdown ends in the corner, so the lane change has the face from the first frame.
    let lane = run(&mut d, &mut now, lane_prox, 4.0);
    assert!(lane.iter().all(|o| o.scene == Scene::Lane));

    // Reverse + ultrasonic lv3 + hazard lights: real Rig + Painter render keeps R chevrons & hazard arrows.
    let mut face = FaceView::new();
    let mut raster = Raster::new(536, 240);
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    let rev_hz_prox = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Reverse,
        standstill: true,
        v_ego: 0.0,
        left_blinker: true,
        right_blinker: true,
        parking_proximity: 3,
        ..Signals::NEUTRAL
    };
    // Render to t=1.8 s (1.8 % 0.8 = 0.2 s, inside the ON half of the 0.8 s hazard blink).
    let mut t = 0.0;
    for _ in 0..36 {
        t += DT;
        face.render_signals(rev_hz_prox, rect, t, &mut raster)
            .unwrap();
    }
    let out = face.output.unwrap();
    assert_eq!(out.scene, Scene::ParkProximity);
    let tg = targets(&out, &DAY);
    assert_eq!(tg.gear, b'R');
    assert!(tg.r_t.is_some());
    assert_eq!(tg.props[p::I_GEAR], 1.0);
    assert_eq!(tg.props[p::HZ], 1.0);

    // Check visible amber pixels in bottom R-chevron band (y: 175..238, x: 245..291)
    // and left/right edge hazard arrow regions (x: 10..48, y: 90..150).
    let mut r_amber = 0usize;
    for y in 175..238 {
        for x in 245..291 {
            let [r, g, b, _] = raster.px[y * raster.w + x];
            if r > 120.0 && g > 70.0 && b < 110.0 {
                r_amber += 1;
            }
        }
    }
    assert!(
        r_amber > 20,
        "Reverse R chevrons must remain visibly painted during ParkProximity (amber px={r_amber})"
    );
    let mut hz_amber = 0usize;
    for y in 90..150 {
        for x in 10..48 {
            let [r, g, b, _] = raster.px[y * raster.w + x];
            if r > 120.0 && g > 70.0 && b < 110.0 {
                hz_amber += 1;
            }
        }
    }
    assert!(
        hz_amber > 10,
        "Hazard edge arrows must remain visibly painted during ParkProximity (amber px={hz_amber})"
    );
}

#[test]
fn lost_pointer_up_cannot_stick_pet_held_across_new_press_or_hide() {
    use super::{FaceTouch, PET_HOLD_SECS};
    use openpilot_ui_framework::geometry::Point;

    let mut face = FaceView::new();
    let mut touch = FaceTouch::default();
    let mut raster = Raster::new(536, 240);
    let rect = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    let cruise = driving();
    let mut now = 0.0;
    for _ in 0..60 {
        now += DT;
        face.render_signals(cruise, rect, now, &mut raster).unwrap();
    }

    // Enter Pet state via 0.5 s hold.
    touch.on_press(Point { x: 220.0, y: 120.0 }, now, &mut face);
    touch.update(true, true, now + PET_HOLD_SECS + 0.05, &mut face);
    now += PET_HOLD_SECS + 0.05;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Pet);

    // Simulate lost pointer UP followed directly by a fresh pointer DOWN: must clear pet_held immediately.
    touch.on_press(Point { x: 240.0, y: 120.0 }, now + 0.1, &mut face);
    now += 0.15;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(
        face.output.unwrap().scene,
        Scene::Cruise,
        "fresh pointer DOWN after lost UP must never stay stuck in Pet"
    );

    // 1. Stuck widget.pressed (lost UP) auto-releases once PET_MAX_HOLD_SECS (8.0 s) elapses.
    use super::PET_MAX_HOLD_SECS;
    let hold_start = now;
    touch.on_press(Point { x: 240.0, y: 120.0 }, hold_start, &mut face);
    touch.update(true, true, hold_start + PET_HOLD_SECS + 0.1, &mut face);
    now = hold_start + PET_HOLD_SECS + 0.1;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Pet);
    assert!(face.output.unwrap().overlays.pet_active);

    // Still pressed past 8.0 s cap -> auto-releases and returns to Cruise.
    touch.update(true, true, hold_start + PET_MAX_HOLD_SECS + 0.05, &mut face);
    now = hold_start + PET_MAX_HOLD_SECS + 0.45;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(
        face.output.unwrap().scene,
        Scene::Cruise,
        "petting must auto-release past PET_MAX_HOLD_SECS even if widget.pressed stays true"
    );

    // 2. Normal pointer UP preserves the 0.35 s smooth release tail on the following update(false, true).
    touch.on_release(now, &mut face);
    let t2 = now + 0.1;
    touch.on_press(Point { x: 220.0, y: 120.0 }, t2, &mut face);
    touch.update(true, true, t2 + PET_HOLD_SECS + 0.1, &mut face);
    now = t2 + PET_HOLD_SECS + 0.1;
    face.render_signals(cruise, rect, now, &mut raster).unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Pet);
    assert!(!touch.on_release(now + 0.05, &mut face));
    // Next frame update(false, true) must NOT cancel the 0.35 s release tail!
    touch.update(false, true, now + 0.10, &mut face);
    face.render_signals(cruise, rect, now + 0.10, &mut raster)
        .unwrap();
    let tail = face.output.unwrap();
    assert_eq!(
        tail.scene,
        Scene::Pet,
        "0.35 s release tail must play after normal UP"
    );
    assert!(!tail.overlays.pet_active);
    face.render_signals(cruise, rect, now + 0.45, &mut raster)
        .unwrap();
    assert_eq!(face.output.unwrap().scene, Scene::Cruise);
}

#[test]
fn offscreen_ignition_off_and_park_time_excluded_from_30min_timer() {
    use super::director::GreetingKind;

    let mut d = Director::new();
    let mut now = 0.0;

    // 1. Park idle for 35 minutes must NOT accumulate toward the 30-min driving refresher.
    let park = Signals {
        started: true,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Park,
        standstill: true,
        v_ego: 0.0,
        ..Signals::NEUTRAL
    };
    for _ in 0..4200 {
        now += 0.5;
        let out = d.step(now, park);
        assert_ne!(
            out.scene,
            Scene::DriveBreak,
            "Park time must never trigger 30-min driving refresher"
        );
    }

    // 2. Offscreen ignition OFF (sync_background) resets state so next ignition ON fires fresh Greeting.
    now += 1.0;
    d.sync_background(now, false, 0.0, false);
    let next_on = Signals {
        started: true,
        started_time: now + 1.0,
        car_seen: true,
        car_fresh: true,
        gear: Gear::Park,
        standstill: true,
        local_hour: Some(8),
        face_detected: true,
        ..Signals::NEUTRAL
    };
    let out = d.step(now + 1.0, next_on);
    assert_eq!(out.scene, Scene::Greeting);
    assert_eq!(out.overlays.greeting, GreetingKind::Morning);
}

#[test]
fn clock_regression_clears_shots_and_greeting_yields_to_dm_search_and_wink_is_natural() {
    let mut d = Director::new();
    let mut now = 10.0;
    let cruise = driving();
    run(&mut d, &mut now, cruise, 2.0);
    assert!(d.on_tap(now));
    assert_eq!(d.step(now + DT, cruise).scene, Scene::TapReact);

    // Backwards clock jump clears active shot cleanly.
    let regressed = d.step(now - 5.0, cruise);
    assert_eq!(regressed.scene, Scene::Cruise);

    // The startup greeting plays over the driver search, which shows once it ends.
    let mut d2 = Director::new();
    let off = Signals {
        car_seen: true,
        car_fresh: true,
        started: false,
        face_detected: false,
        local_hour: Some(13),
        ..Signals::NEUTRAL
    };
    d2.step(0.0, off);
    let on_no_face = Signals {
        started: true,
        gear: Gear::Park,
        standstill: true,
        face_detected: false,
        ..off
    };
    assert_eq!(d2.step(0.1, on_no_face).scene, Scene::Greeting);
    assert_eq!(d2.step(2.6, on_no_face).scene, Scene::DmSearch);

    // Natural Wink (continuous eye_shape morph): right eye closes via LnR=1 (no Cv), open eye Eh=60, Er=29, LbL=0.2.
    let ov = Overlays {
        tap_react: super::director::TapReactKind::Wink,
        ..Overlays::default()
    };
    let out_wink = Output {
        scene: Scene::TapReact,
        t: 0.5,
        overlays: ov,
        speed_dir: 1,
        variety: 0,
        pass: None,
        signals: cruise,
    };
    let tg_wink = targets(&out_wink, &DAY);
    assert_eq!(tg_wink.face[F::LnR as usize], 1.0);
    assert_eq!(tg_wink.face[F::LnL as usize], 0.0);
    assert_eq!(tg_wink.face[F::Cv as usize], 0.0);
    assert_eq!(tg_wink.face[F::Ew as usize], 70.0);
    assert_eq!(tg_wink.face[F::Eh as usize], 60.0);
    assert_eq!(tg_wink.face[F::Er as usize], 29.0);
    assert_eq!(tg_wink.face[F::LbL as usize], 0.2);

    // Head Tilt (approved mockup): zero asym, rot=0.184, gx=0.
    let ov_tilt = Overlays {
        tap_react: super::director::TapReactKind::Tilt,
        ..Overlays::default()
    };
    let tg_tilt = targets(
        &Output {
            scene: Scene::TapReact,
            t: 0.5,
            overlays: ov_tilt,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: cruise,
        },
        &DAY,
    );
    assert_eq!(tg_tilt.face[F::Asym as usize], 0.0);
    assert_eq!(tg_tilt.face[F::Rot as usize], 0.184);
    assert_eq!(tg_tilt.face[F::Gx as usize], 0.0);
}

#[test]
fn evening_greeting_keeps_base_color_and_pdw_relief_no_final_smile() {
    use super::director::{GreetingKind, Output, Overlays};
    use super::rig::F;
    use super::targets::{p, targets, DAY, EYE};

    let cruise = Signals {
        started: true,
        enabled: true,
        lat_active: true,
        long_active: true,
        gear: Gear::Drive,
        ..Signals::default()
    };

    // Evening greeting: keeps default eye colour (no sunset tint), soft relief close -> cozy smile + blush + slow nod.
    let ev_ov = Overlays {
        eye_on: true,
        greeting: GreetingKind::Evening,
        ..Overlays::default()
    };
    let tg_close = targets(
        &Output {
            scene: Scene::Greeting,
            t: 0.4,
            overlays: ev_ov,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: cruise,
        },
        &DAY,
    );
    assert_eq!(tg_close.face[F::Ln as usize], 1.0);
    assert_eq!(
        tg_close.colors[EYE], DAY.eye_on,
        "evening greeting must keep default eye colour during close"
    );

    let tg_smile = targets(
        &Output {
            scene: Scene::Greeting,
            t: 1.45,
            overlays: ev_ov,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: cruise,
        },
        &DAY,
    );
    assert!(tg_smile.face[F::LidB as usize] >= 0.9);
    assert_eq!(tg_smile.props[p::BLUSH], 1.0);
    assert!(tg_smile.face[F::Gy as usize] > 10.0, "slow comforting nod");
    assert_eq!(
        tg_smile.colors[EYE], DAY.eye_on,
        "evening greeting must keep default eye colour during smile"
    );

    let tg_end = targets(
        &Output {
            scene: Scene::Greeting,
            t: 2.99,
            overlays: ev_ov,
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: cruise,
        },
        &DAY,
    );
    assert_eq!(
        tg_end.colors[EYE], DAY.eye_on,
        "evening greeting must keep default eye colour at end"
    );

    // Offroad / disengaged evening greeting also keeps default idle eye colour.
    let tg_off = targets(
        &Output {
            scene: Scene::Greeting,
            t: 1.45,
            overlays: Overlays {
                eye_on: false,
                greeting: GreetingKind::Evening,
                ..Overlays::default()
            },
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: Signals {
                started: true,
                gear: Gear::Park,
                ..Signals::default()
            },
        },
        &DAY,
    );
    assert_eq!(
        tg_off.colors[EYE], DAY.eye,
        "disengaged evening greeting must keep default idle eye colour"
    );

    // PDW relief (ParkClear): calm color + short soft eye close then reopen, NO final smile or blush.
    let rev = Signals {
        started: true,
        gear: Gear::Reverse,
        parking_proximity: 5,
        ..Signals::default()
    };
    let relief_close = targets(
        &Output {
            scene: Scene::ParkClear,
            t: 0.35,
            overlays: Overlays::default(),
            speed_dir: 1,
            variety: 0,
            pass: None,
            signals: rev,
        },
        &DAY,
    );
    assert_eq!(relief_close.face[F::Ln as usize], 1.0);
    assert_eq!(relief_close.face[F::LidB as usize], 0.0);
    assert_eq!(relief_close.props[p::BLUSH], 0.0);

    for t in [0.9, 1.3, 1.8] {
        let relief_open = targets(
            &Output {
                scene: Scene::ParkClear,
                t,
                overlays: Overlays::default(),
                speed_dir: 1,
                variety: 0,
                pass: None,
                signals: rev,
            },
            &DAY,
        );
        assert_eq!(
            relief_open.face[F::LidB as usize],
            0.0,
            "no final smile at t={t}"
        );
        assert_eq!(relief_open.props[p::BLUSH], 0.0, "no final blush at t={t}");
        assert_eq!(relief_open.colors[EYE], DAY.eye, "calm base color at t={t}");
    }
}

#[test]
fn normal_driving_eyes_and_smile_transitions_have_no_top_step() {
    use super::targets::EYE;
    let dump_dir = std::env::var("DUMP_EYE_PNG_DIR").ok();
    if let Some(dir) = &dump_dir {
        std::fs::create_dir_all(dir).expect("create dump dir");
    }

    let render_eye = |name: &str, ew: f32, eh: f32, er: f32, lid_t: f32, lid_b: f32| -> Raster {
        let mut rig = Rig::new();
        rig.face[F::Ew as usize].x = ew;
        rig.face[F::Eh as usize].x = eh;
        rig.face[F::Er as usize].x = er;
        rig.face[F::LidT as usize].x = lid_t;
        rig.face[F::LidB as usize].x = lid_b;
        rig.face[F::Ln as usize].x = 0.0;
        rig.face[F::Tilt as usize].x = 0.0;
        rig.face[F::Bend as usize].x = 0.0;
        rig.face[F::Star as usize].x = 0.0;
        rig.face[F::Swirl as usize].x = 0.0;
        rig.face[F::Gx as usize].x = 0.0;
        rig.face[F::Gy as usize].x = 0.0;
        rig.face[F::Rot as usize].x = 0.0;
        rig.face[F::Hop as usize].x = 0.0;
        rig.colors[EYE] = DAY.eye_on;
        rig.targets.colors[EYE] = DAY.eye_on;
        rig.targets.body_active = true;
        rig.targets.suppress_blink = true;
        rig.targets.props = [0.0; openpilot_mici_face::targets::PROPS];
        let mut painter = Painter::new();
        let mut raster = Raster::new(536, 240);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter
            .paint(&mut pen, &rig, &DAY, 0.5, None)
            .expect("paint face");
        if let Some(dir) = &dump_dir {
            std::fs::write(format!("{dir}/{name}.png"), raster.png()).expect("write png");
        }
        raster
    };

    let check_top_monotonic = |name: &str, raster: &Raster| {
        // Left eye sits in x in [100..260], y in [40..200]. Find opaque body columns (luma > 180).
        let mut top_y: Vec<(usize, usize)> = Vec::new();
        for x in 100..260 {
            if let Some(y) = (40..200).find(|&y| {
                let px = raster.px[y * raster.w + x];
                px[0].max(px[1]).max(px[2]) > 180.0
            }) {
                top_y.push((x, y));
            }
        }
        assert!(
            top_y.len() >= 30,
            "{name}: expected wide eye body, got {} columns",
            top_y.len()
        );
        // Top profile must be unimodal: monotonically non-increasing from left to highest point (min y),
        // then monotonically non-decreasing from highest point to right. Allow 1px raster tolerance.
        let min_y = top_y.iter().map(|&(_, y)| y).min().unwrap();
        let first_min = top_y.iter().position(|&(_, y)| y == min_y).unwrap();
        let last_min = top_y.iter().rposition(|&(_, y)| y == min_y).unwrap();
        let mut worst_left_dip = 0i32;
        let mut cur_min = top_y[0].1 as i32;
        for &(_, y) in &top_y[..=first_min] {
            let yi = y as i32;
            if yi < cur_min {
                cur_min = yi;
            }
            worst_left_dip = worst_left_dip.max(yi - cur_min);
        }
        let mut worst_right_dip = 0i32;
        let mut cur_min = top_y[top_y.len() - 1].1 as i32;
        for &(_, y) in top_y[last_min..].iter().rev() {
            let yi = y as i32;
            if yi < cur_min {
                cur_min = yi;
            }
            worst_right_dip = worst_right_dip.max(yi - cur_min);
        }
        assert!(
            worst_left_dip <= 1 && worst_right_dip <= 1,
            "{name}: top outline step/notch detected (left_dip={worst_left_dip}px, right_dip={worst_right_dip}px, min_y={min_y}, span={}..{})",
            top_y.first().unwrap().0,
            top_y.last().unwrap().0,
        );
    };

    let cases = [
        ("idle_0", 68.0, 78.0, 31.0, 0.12, 0.00),
        ("idle_1", 60.0, 94.0, 27.0, 0.00, 0.00),
        ("idle_2_cruise", 68.0, 78.0, 31.0, 0.22, 0.10),
        ("idle_2_squint", 68.0, 78.0, 31.0, 0.36, 0.14),
        ("idle_3", 78.0, 64.0, 24.0, 0.06, 0.00),
        ("trans_036_025", 68.0, 78.0, 31.0, 0.36, 0.25),
        ("trans_012_035", 68.0, 78.0, 31.0, 0.12, 0.35),
        ("trans_000_038", 68.0, 78.0, 31.0, 0.00, 0.38),
        ("trans_000_040", 68.0, 78.0, 31.0, 0.00, 0.40),
        ("trans_000_042", 68.0, 78.0, 31.0, 0.00, 0.42),
        ("mild_045", 68.0, 78.0, 31.0, 0.00, 0.45),
        ("mild_050", 68.0, 78.0, 31.0, 0.08, 0.50),
        ("full_smile_100", 68.0, 78.0, 31.0, 0.00, 1.00),
    ];
    for (name, ew, eh, er, lid_t, lid_b) in cases {
        let raster = render_eye(name, ew, eh, er, lid_t, lid_b);
        check_top_monotonic(name, &raster);
    }
}

mod slow_deceleration {
    use super::super::paint::{Painter, Pen};
    use super::*;

    /// Frames on which the big number starts over, and every value the corner went through.
    fn watch(frames: &[Output]) -> (usize, Vec<i32>) {
        let (mut pops, mut up, mut seen) = (0, false, Vec::new());
        for (i, out) in frames.iter().enumerate() {
            let t = targets(out, &DAY);
            let number = t.face[F::Nm as usize] > 0.;
            pops += usize::from(number && !up);
            up = number;
            if seen.last() != Some(&t.val) {
                seen.push(t.val);
            }
            let s = &out.signals;
            assert_eq!(
                out.overlays.corner,
                Corner::Speed { slowing: true },
                "frame {i}: {:?} {} {}",
                s.source,
                s.desired_speed,
                s.v_ego
            );
            assert_eq!(t.colors[super::super::targets::SPD], DAY.down);
        }
        (pops, seen)
    }

    /// Every source that can slow the car, at `kph` under a set speed of 80.
    fn slowing(source: Source, kph: f32) -> Signals {
        Signals {
            source,
            desired_speed: kph,
            vturn_speed: -60,
            turn_dir: 1,
            turn_dist: 120,
            ..camera()
        }
    }

    #[test]
    fn slow_approach_shows_every_step_and_the_corner_steps_down() {
        for source in [Source::Hda, Source::Bump, Source::School] {
            let (mut d, mut now) = settled();
            let mut out = Vec::new();
            for i in 0..=400 {
                // 0.25 km/h per second for 20 s, in the whole km/h `desiredSpeed` carries.
                let ramp = |i: i32| (79.8 - 0.25 * i as f32 * DT as f32).floor();
                let mut s = slowing(source, ramp(i));
                // As logged: the car settles around the target.
                s.v_ego = (s.desired_speed + if i % 40 < 20 { 2. } else { -2. }) / 3.6;
                out.extend(run(&mut d, &mut now, s, DT));
            }
            let (pops, seen) = watch(&out);
            assert!((2..=seen.len()).contains(&pops), "{source:?}: {pops}");
            // Each step is shown in the centre, in the slowdown's own scene.
            for w in out.windows(2) {
                let (a, b) = (targets(&w[0], &DAY), targets(&w[1], &DAY));
                assert!(a.val == b.val || b.face[F::Nm as usize] > 0., "{source:?}");
            }
            assert!(out.iter().all(|o| o.scene != Scene::Speedup));
            assert_eq!(seen, [79, 78, 77, 76, 75, 74], "{source:?}");
        }
    }

    #[test]
    fn rounding_edges_do_not_flicker_or_replay_the_number() {
        for (low, high) in [(59.49, 59.51), (59., 60.)] {
            let (mut d, mut now) = settled();
            let mut out = run(&mut d, &mut now, slowing(Source::Hda, high), 1.);
            for i in 0..400 {
                let kph = if i / 3 % 2 == 0 { low } else { high };
                out.extend(run(&mut d, &mut now, slowing(Source::Hda, kph), DT));
            }
            let (pops, seen) = watch(&out);
            assert_eq!(pops, 1);
            assert!(seen.len() <= 2, "{low} {high}: {seen:?}");
            assert!(out.iter().all(|o| o.scene == Scene::Cam));
        }
        // The set speed has the same edge.
        let (mut d, mut now) = settled();
        let mut out = Vec::new();
        for i in 0..200 {
            let s = Signals {
                v_cruise: if i % 2 == 0 { 80.49 } else { 80.51 },
                ..driving()
            };
            out.extend(run(&mut d, &mut now, s, DT));
        }
        assert!(out
            .iter()
            .all(|o| o.scene == Scene::Cruise && targets(o, &DAY).val == 80));
    }

    /// The owner's video: target 105 under a set speed of 130, the car already at 105.
    #[test]
    fn holding_the_camera_speed_never_falls_back_to_the_set_speed() {
        let at = |kph: f32| Signals {
            source: Source::Hda,
            v_cruise: 130.,
            set_kph: 130.,
            desired_speed: 105.,
            camera_limit: 100,
            v_ego: kph / 3.6,
            ..driving()
        };
        let (mut d, mut now) = settled();
        let set = Signals {
            source: Source::None,
            ..at(107.)
        };
        run(&mut d, &mut now, set, 5.);
        let mut out = run(&mut d, &mut now, at(107.), 0.2);
        for i in 0..200 {
            let kph = if i / 6 % 2 == 0 { 104.6 } else { 105.4 };
            out.extend(run(&mut d, &mut now, at(kph), DT));
        }
        let (pops, seen) = watch(&out);
        assert_eq!((pops, seen), (1, vec![105]));
        assert!(out
            .iter()
            .all(|o| targets(o, &DAY).props[p::LIMIT] == 1. && o.scene == Scene::Cam));
        // The limit ends: back to the set speed, once.
        run(&mut d, &mut now, set, 0.3);
        let out = run(&mut d, &mut now, set, 5.);
        assert!(out.iter().all(|o| targets(o, &DAY).val == 130));
        assert_eq!(last(&out).overlays.corner, Corner::Speed { slowing: false });
    }

    #[test]
    fn every_slowdown_shows_its_target_and_returns_to_the_set_speed() {
        for (source, scene) in [
            (Source::Vturn, Scene::Curve),
            (Source::Atc, Scene::Atc),
            (Source::Hda, Scene::Cam),
            (Source::Bump, Scene::Bump),
            (Source::School, Scene::School),
        ] {
            let (mut d, mut now) = settled();
            let out = run(&mut d, &mut now, slowing(source, 60.), 5.);
            assert!(out.iter().all(|o| o.scene == scene), "{source:?}");
            assert_eq!(watch(&out).1, [60], "{source:?}");
            let out = last(&run(&mut d, &mut now, driving(), 5.));
            assert_eq!(out.overlays.corner, Corner::Speed { slowing: false });
            assert_eq!(targets(&out, &DAY).val, 80, "{source:?}");
        }
    }

    #[test]
    fn camera_bump_and_school_outrank_the_turn_notice() {
        let atc = Signals {
            atc_active: true,
            turn_dir: 1,
            turn_dist: 300,
            ..driving()
        };
        for (source, scene, icon) in [
            (Source::Hda, Scene::Cam, p::I_CAM),
            (Source::Bump, Scene::Bump, p::I_BUMP),
            (Source::School, Scene::School, p::I_SCHOOL),
        ] {
            let (mut d, mut now) = settled();
            let before = last(&run(&mut d, &mut now, atc, 1.));
            assert_eq!(before.scene, Scene::Atc);
            let braking = Signals {
                atc_active: true,
                ..slowing(source, 60.)
            };
            for out in run(&mut d, &mut now, braking, 5.) {
                assert_eq!(out.scene, scene);
                let t = targets(&out, &DAY);
                assert_eq!((t.props[icon], t.props[p::I_TURN], t.val), (1., 0., 60));
            }
            // The notice is back once nothing holds the speed, and while ATC itself slows the car.
            let after = last(&run(&mut d, &mut now, atc, 5.));
            assert_eq!(after.scene, Scene::Atc, "{source:?}");
            let turning = Signals {
                atc_active: true,
                ..slowing(Source::Atc, 60.)
            };
            assert_eq!(last(&run(&mut d, &mut now, turning, 1.)).scene, Scene::Atc);
        }
    }

    /// Anything that is not a warning, starting with, during or just before a speed change.
    #[test]
    fn no_notice_cuts_a_speed_change_short() {
        let event = |bit| {
            move |s: Signals| Signals {
                events: Events(bit),
                ..s
            }
        };
        let notices: [(&str, &dyn Fn(Signals) -> Signals); 8] = [
            ("atc", &|s| Signals {
                atc_active: true,
                turn_dir: 1,
                ..s
            }),
            ("lane change", &|s| Signals {
                lane_change: true,
                left_blinker: true,
                ..s
            }),
            ("blinker", &|s| Signals {
                right_blinker: true,
                ..s
            }),
            ("lead", &|s| Signals {
                lead: true,
                lead_d: 12.,
                ..s
            }),
            ("blind spot", &|s| Signals {
                left_blindspot: true,
                ..s
            }),
            ("personality", &event(Events::PERSONALITY)),
            ("bookmark", &event(Events::BOOKMARK)),
            ("gas", &event(Events::GAS_OVERRIDE)),
        ];
        let set_100 = Signals {
            v_cruise: 100.,
            set_kph: 100.,
            ..driving()
        };
        for (name, notice) in notices {
            for (change, calm, value) in [
                (set_100, driving(), 100),
                (slowing(Source::Hda, 60.), driving(), 60),
                (slowing(Source::Bump, 30.), driving(), 30),
                (slowing(Source::School, 30.), driving(), 30),
            ] {
                let plain = {
                    let (mut d, mut now) = settled();
                    run(&mut d, &mut now, calm, 5.);
                    let out = run(&mut d, &mut now, change, 4.);
                    out.iter()
                        .take_while(|o| targets(o, &DAY).face[F::Nm as usize] > 0.)
                        .count()
                };
                assert!(plain >= 45, "{name} {value}: {plain}");
                for at in [0, 1, 20] {
                    let (mut d, mut now) = settled();
                    run(&mut d, &mut now, calm, 5.);
                    if at == 0 {
                        // Already there when the speed changes.
                        run(&mut d, &mut now, notice(calm), DT);
                    }
                    for i in 0..plain {
                        let s = if i + 1 >= at { notice(change) } else { change };
                        let out = last(&run(&mut d, &mut now, s, DT));
                        let t = targets(&out, &DAY);
                        assert!(
                            t.face[F::Nm as usize] > 0. && t.val == value,
                            "{name} over {value} from {at}: frame {i} {:?}",
                            out.scene
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn reverse_and_hazard_lights_cut_a_running_number_at_once() {
        let set_100 = Signals {
            v_cruise: 100.,
            set_kph: 100.,
            ..driving()
        };
        let camera_started = slowing(Source::Hda, 60.);
        let waiting = slowing(Source::Hda, 80.);
        for (before, change, up) in [
            (driving(), set_100, Scene::Speedup),
            (waiting, camera_started, Scene::Speedup),
            (driving(), camera_started, Scene::Cam),
        ] {
            let hazard = Signals {
                left_blinker: true,
                right_blinker: true,
                ..change
            };
            let reverse = Signals {
                gear: Gear::Reverse,
                ..change
            };
            for (s, scene) in [(hazard, Scene::Hazard), (reverse, Scene::GearR)] {
                let (mut d, mut now) = settled();
                let mut rig = Rig::new();
                run(&mut d, &mut now, before, 1.);
                for out in run(&mut d, &mut now, change, 1.) {
                    assert_eq!(out.scene, up);
                    rig.update(DT as f32, out.t, targets(&out, &DAY));
                }
                assert!(rig.v(F::Nm) > 0.9);
                // Reverse counts once the gear filter has confirmed it.
                let mut waited = 0;
                let out = loop {
                    now += DT;
                    let out = d.step(now, s);
                    if out.scene != up {
                        break out;
                    }
                    waited += 1;
                    assert!(scene == Scene::GearR && waited < 12, "{scene:?} {waited}");
                };
                assert_eq!(out.scene, scene);
                let t = targets(&out, &DAY);
                assert_eq!(t.face[F::Nm as usize], 0.);
                assert!(t.cut_speed);
                // It does not come back while the lights flash or the car backs up.
                assert!(run(&mut d, &mut now, s, 5.)
                    .iter()
                    .all(|o| o.scene == scene));
            }
        }
    }

    #[test]
    fn warnings_still_cut_a_speed_change_at_once() {
        let event = |bit| Events(bit);
        for base in [
            slowing(Source::Hda, 60.),
            Signals {
                v_cruise: 100.,
                set_kph: 100.,
                ..driving()
            },
        ] {
            for (s, scene) in [
                (
                    Signals {
                        events: event(Events::AEB),
                        ..base
                    },
                    Scene::Aeb,
                ),
                (Signals { fcw: true, ..base }, Scene::Fcw),
                (
                    Signals {
                        events: event(Events::STEER_SAT),
                        ..base
                    },
                    Scene::SteerSat,
                ),
                (
                    Signals {
                        dm_level: 2,
                        dm_vision: false,
                        ..base
                    },
                    Scene::Hands,
                ),
                (
                    Signals {
                        dm_level: 1,
                        ..base
                    },
                    Scene::Distracted,
                ),
                (
                    Signals {
                        events: event(Events::LDW),
                        ..base
                    },
                    Scene::Ldw,
                ),
                (
                    Signals {
                        events: event(Events::CUTIN),
                        ..base
                    },
                    Scene::Cutin,
                ),
                (
                    Signals {
                        events: event(Events::LANE_BLOCKED),
                        ..base
                    },
                    Scene::LaneBlocked,
                ),
                (
                    Signals {
                        events: event(Events::IMPACT),
                        ..base
                    },
                    Scene::Impact,
                ),
            ] {
                let (mut d, mut now) = settled();
                let up = last(&run(&mut d, &mut now, base, 1.));
                assert!(targets(&up, &DAY).face[F::Nm as usize] > 0.);
                let out = d.step(now + DT, s);
                assert_eq!(out.scene, scene);
                assert_eq!(targets(&out, &DAY).face[F::Nm as usize], 0., "{scene:?}");
            }
        }
        // Reverse and the hazard lights keep the face too.
        for s in [
            Signals {
                gear: Gear::Reverse,
                ..slowing(Source::Hda, 60.)
            },
            Signals {
                left_blinker: true,
                right_blinker: true,
                ..slowing(Source::Hda, 60.)
            },
        ] {
            let (mut d, mut now) = settled();
            let out = last(&run(&mut d, &mut now, s, 2.));
            assert!(
                matches!(out.scene, Scene::GearR | Scene::Hazard),
                "{:?}",
                out.scene
            );
        }
    }

    #[test]
    fn a_new_target_shows_again_and_a_car_held_lower_by_a_lead_keeps_it() {
        let (mut d, mut now) = settled();
        run(&mut d, &mut now, slowing(Source::Hda, 60.), 5.);
        let out = run(&mut d, &mut now, slowing(Source::Hda, 50.), 5.);
        assert_eq!(watch(&out).0, 1);
        let behind_lead = Signals {
            v_ego: 40. / 3.6,
            lead: true,
            lead_d: 15.,
            ..slowing(Source::Hda, 50.)
        };
        let out = run(&mut d, &mut now, behind_lead, 5.);
        assert_eq!(watch(&out), (0, vec![50]));
    }

    /// What the painter puts in the bottom-left corner, through every scene that can cover a camera.
    #[test]
    fn the_painted_corner_is_the_camera_target_whatever_scene_is_up() {
        let cam = Signals {
            v_cruise: 130.,
            set_kph: 130.,
            desired_speed: 105.,
            camera_limit: 100,
            v_ego: 107. / 3.6,
            ..camera()
        };
        for (name, scene, s) in [
            ("camera", Scene::Cam, cam),
            (
                "atc",
                Scene::Cam,
                Signals {
                    atc_active: true,
                    ..cam
                },
            ),
            (
                "distracted",
                Scene::Distracted,
                Signals { dm_level: 1, ..cam },
            ),
            ("fcw", Scene::Fcw, Signals { fcw: true, ..cam }),
            (
                "behind a lead",
                Scene::Cam,
                Signals {
                    lead: true,
                    lead_d: 40.,
                    ..cam
                },
            ),
            (
                "just under the target",
                Scene::Cam,
                Signals {
                    v_ego: 103. / 3.6,
                    ..cam
                },
            ),
        ] {
            let (mut d, mut now) = settled();
            let mut rig = Rig::new();
            let mut shown = None;
            for (i, s) in std::iter::repeat_n(cam, 98)
                .chain(std::iter::repeat_n(s, 60))
                .enumerate()
            {
                now += DT;
                let out = d.step(now, s);
                rig.update(DT as f32, out.t, targets(&out, &DAY));
                shown = Some(out.scene);
                if i < 83 || i % 5 != 0 {
                    continue;
                }
                let mut raster = Raster::new(W as usize, H as usize);
                let mut pen = Pen {
                    draw: &mut *raster,
                    ox: 0.,
                    oy: 0.,
                    s: 1.,
                    calls: 0,
                };
                // Without the font atlas the painter leaves its text readable.
                Painter::new()
                    .paint(&mut pen, &rig, &DAY, out.t, None)
                    .unwrap();
                // The corner and the big number are drawn digit by digit, the sign in one piece.
                let digits: String = raster
                    .texts
                    .iter()
                    .filter(|t| t.len() == 1 && t.as_bytes()[0].is_ascii_digit())
                    .map(String::as_str)
                    .collect();
                assert_eq!(digits, "105031", "{name} frame {i}");
            }
            assert_eq!(shown, Some(scene), "{name}");
        }
    }
}

/// 4ce: stopped at a light with a turn 757 m ahead, the face waits with the light, not the turn.
#[test]
fn a_turn_ahead_waits_while_the_car_is_stopped() {
    let turn = |standstill: bool, atc_active: bool, traffic: u8| Signals {
        source: Source::Atc,
        desired_speed: 41.,
        set_kph: 80.,
        atc_active,
        turn_dir: 1,
        turn_dist: 757,
        v_ego: if standstill { 0. } else { 12. },
        standstill,
        traffic,
        ..driving()
    };
    for (s, want) in [
        (turn(true, false, 1), Scene::TrafficLight),
        (turn(true, true, 1), Scene::TrafficLight),
        (turn(true, true, 2), Scene::TrafficLight),
        (turn(true, true, 0), Scene::Stop),
        (turn(false, false, 0), Scene::Atc),
        (turn(false, true, 0), Scene::Atc),
        (
            Signals {
                source: Source::None,
                ..turn(false, true, 0)
            },
            Scene::Atc,
        ),
    ] {
        let (mut d, mut now) = settled();
        let scene = last(&run(&mut d, &mut now, s, 0.5)).scene;
        assert_eq!(scene, want, "stopped {} atc {}", s.standstill, s.atc_active);
    }
}

#[test]
fn egpu_indicator_replays_on_press_only_when_active() {
    use super::FaceTouch;
    use openpilot_ui_framework::geometry::Point;

    let mut face = FaceView::new();
    let mut touch = FaceTouch::default();
    let mut now = 0.0;
    let press = |touch: &mut FaceTouch, face: &mut FaceView, now| {
        touch.on_press(Point { x: 420.0, y: 120.0 }, now, face);
    };
    let mut signals = driving();
    face.player.step_at(now, &signals);
    press(&mut touch, &mut face, now);
    face.player.step_at(now, &signals);
    assert_eq!(face.player.rig.cues.badge.key, None);

    signals.egpu_present = true;
    signals.egpu_active = true;
    for (frames, gap, expected_age) in [
        (20, DT, 0.60),
        (58, DT, 0.60),  // another press 2.9 s into the renewed hold
        (63, DT, -0.16), // shrinking: the pull finishes before the icon grows again
        (310, DT, 0.0),
        (610, DT, 0.0),
        (680, 32.0, 0.0),
    ] {
        for _ in 0..frames {
            now += DT;
            face.player.step_at(now, &signals);
        }
        press(&mut touch, &mut face, now);
        now += gap;
        face.player.step_at(now, &signals);
        let badge = face.player.rig.cues.badge;
        assert_eq!(badge.key, Some(Badge::Active));
        assert!((badge.age - expected_age).abs() < 1e-3, "{}", badge.age);
    }
    signals.egpu_failed = true;
    face.player.step_at(now + DT, &signals);
    press(&mut touch, &mut face, now + DT);
    face.player.step_at(now + 2.0 * DT, &signals);
    assert_eq!(face.player.rig.cues.badge.key, Some(Badge::Error));
}
