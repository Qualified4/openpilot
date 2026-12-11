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
        after.iter().take(8).any(|o| o.scene == Scene::HardBrake),
        "short rebound after braking"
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
fn hard_accel_and_brake_thresholds_with_hysteresis() {
    let at = |a: f32, secs: f64| {
        let (mut d, mut now) = settled();
        let v = run(
            &mut d,
            &mut now,
            Signals {
                a_ego: a,
                ..driving()
            },
            secs,
        );
        v.iter()
            .any(|o| matches!(o.scene, Scene::HardAccel | Scene::HardBrake))
    };
    assert!(!at(1.5, 3.0), "+1.5 is below the +1.6 entry");
    assert!(!at(1.6, 0.45), "+1.6 must hold 0.5 s");
    assert!(at(1.6, 0.55));
    assert!(!at(-2.4, 3.0), "-2.4 is above the -2.5 entry");
    assert!(!at(-2.5, 0.25), "-2.5 must hold 0.3 s");
    assert!(at(-2.5, 0.35));
    // stays on inside the hysteresis band, leaves past it
    let (mut d, mut now) = settled();
    run(
        &mut d,
        &mut now,
        Signals {
            a_ego: 2.0,
            ..driving()
        },
        1.0,
    );
    assert_eq!(
        last(&run(
            &mut d,
            &mut now,
            Signals {
                a_ego: 1.1,
                ..driving()
            },
            1.0
        ))
        .scene,
        Scene::HardAccel
    );
    let v = run(
        &mut d,
        &mut now,
        Signals {
            a_ego: 0.9,
            ..driving()
        },
        2.0,
    );
    assert_eq!(last(&v).scene, Scene::Cruise);
    // a 1 Hz saw-tooth through the band never re-enters more than once per tooth
    let (mut d, mut now) = settled();
    let mut entries = 0;
    let mut was = false;
    for i in 0..200 {
        let a = if (i / 10) % 2 == 0 { -2.6 } else { -1.4 };
        now += DT;
        let on = d
            .step(
                now,
                Signals {
                    a_ego: a,
                    ..driving()
                },
            )
            .scene
            == Scene::HardBrake;
        entries += usize::from(on && !was);
        was = on;
    }
    assert!(entries <= 10, "entries {entries}");
    // below 1 m/s nothing fires (parking manoeuvres)
    let (mut d, mut now) = settled();
    let v = run(
        &mut d,
        &mut now,
        Signals {
            a_ego: -4.0,
            v_ego: 0.5,
            ..driving()
        },
        2.0,
    );
    assert!(v.iter().all(|o| o.scene != Scene::HardBrake));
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
fn driver_monitoring_gauge_phone_and_lockout() {
    let (mut d, mut now) = settled();
    let phone = Signals {
        dm_phone: true,
        awareness: 50.0,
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
    assert_eq!((tg.dm_m, tg.dm_col), (1.0, DAY.amber));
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
                source: Source::Vturn,
                vturn_speed: v,
                ..driving()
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
                source: Source::Vturn,
                vturn_speed: v,
                ..driving()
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
    let frame = |scene, signals, t| Output {
        scene,
        signals,
        t,
        overlays: Overlays::default(),
        speed_dir: 1,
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
