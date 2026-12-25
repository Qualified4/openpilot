use openpilot_mici_face::{
    cue::Icon,
    director::{Director, GreetingKind},
    mood::DriveMood,
    scene::Scene,
    signals::{Gear, Signals, Source},
    FacePlayer,
};

const DT: f64 = 0.05;

fn cruise(started_time: f64) -> Signals {
    Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        started_time,
        gear: Gear::Drive,
        enabled: true,
        lat_active: true,
        long_active: true,
        standstill: false,
        v_ego: 22.0,
        v_cruise: 80.0,
        set_kph: 80.0,
        face_detected: true,
        ..Signals::NEUTRAL
    }
}

#[test]
fn toll_icon_rises_once_for_3s_and_yields_to_camera_and_warnings() {
    let mut player = FacePlayer::new();
    let base = cruise(10.0);
    for _ in 0..40 {
        player.step(DT, &base);
    }

    // 1. Rising edge 0 -> 1 shows Icon::Toll once for ~3.0s, then disappears during a 2-min jam.
    let mut toll = base;
    toll.navi_toll = true;
    let mut shown_frames = 0usize;
    let mut saw_icon = false;
    for _ in 0..2600 {
        let out = player.step(DT, &toll);
        if out.overlays.toll_icon {
            shown_frames += 1;
        }
        if player.rig.cues.icon.key == Some(Icon::Toll) && !player.rig.cues.icon.leaving {
            saw_icon = true;
        }
    }
    assert!(saw_icon, "top-centre Icon::Toll must appear on rising edge");
    assert!(
        (58..=62).contains(&shown_frames),
        "expected ~3.0s (60 frames at 20 Hz), got {shown_frames}"
    );

    // 2. Drops to 0, then rises while camera/bump/school braking is active: those win first,
    // toll waits and appears once they clear while navi_toll is still 1.
    for (src, expected_scene) in [
        (Source::Hda, Scene::Cam),
        (Source::Bump, Scene::Bump),
        (Source::School, Scene::School),
    ] {
        for _ in 0..20 {
            player.step(DT, &base);
        }
        let mut blocked = toll;
        blocked.source = src;
        blocked.camera_limit = 70;
        blocked.desired_speed = 65.0;
        blocked.navi_target = 65;
        let mut saw_scene = false;
        for _ in 0..80 {
            let out = player.step(DT, &blocked);
            if out.scene == expected_scene {
                saw_scene = true;
            }
            assert!(
                !out.overlays.toll_icon,
                "toll must defer while {expected_scene:?} is active (scene={:?})",
                out.scene
            );
        }
        assert!(saw_scene, "fixture must enter {expected_scene:?}");
        // Sign clears while navi_toll is still 1 -> toll appears now for ~3.0s.
        let mut deferred_frames = 0usize;
        for _ in 0..100 {
            let out = player.step(DT, &toll);
            if out.overlays.toll_icon {
                deferred_frames += 1;
            }
        }
        assert!(
            (58..=62).contains(&deferred_frames),
            "deferred toll after {expected_scene:?} must show ~3.0s, got {deferred_frames}"
        );
    }

    // 3. Safety warning (FCW) immediately overrides toll icon.
    for _ in 0..20 {
        player.step(DT, &base);
    }
    let out = player.step(DT, &toll);
    assert!(out.overlays.toll_icon);
    let mut fcw = toll;
    fcw.fcw = true;
    let out = player.step(DT, &fcw);
    assert_eq!(out.scene, Scene::Fcw);
    assert!(!out.overlays.toll_icon, "FCW must suppress toll icon");
}

#[test]
fn arrival_mood_short_drive_and_op_braking() {
    // Drive 1: 100s calm (< 2 min) -> Normal on arrival.
    let mut d = Director::new();
    let mut now = 10.0;
    let mut s = cruise(10.0);
    s.navi_route = 2;
    d.step(now, s);
    for _ in 0..2000 {
        now += DT;
        d.step(now, s);
    }
    s.navi_route = 1;
    s.v_ego = 0.0;
    s.standstill = true;
    now += DT;
    d.step(now, s);
    s.gear = Gear::Park;
    now += DT;
    let out = d.step(now, s);
    assert_eq!(out.scene, Scene::Greeting);
    assert_eq!(out.overlays.greeting, GreetingKind::Arrival);
    assert_eq!(out.overlays.arrival_mood, DriveMood::Normal);

    // Drive 2: > 2 min with 2 hard brakes while long_active=true -> Rough on arrival.
    let mut off = s;
    off.started = false;
    now += DT;
    d.step(now, off);

    let mut s2 = cruise(now + DT);
    s2.navi_route = 2;
    s2.long_active = true;
    now += DT;
    d.step(now, s2);
    for _ in 0..2600 {
        now += DT;
        d.step(now, s2);
    }
    for _ in 0..2 {
        let mut brk = s2;
        brk.a_ego = -4.5;
        for _ in 0..30 {
            now += DT;
            d.step(now, brk);
        }
        for _ in 0..100 {
            now += DT;
            d.step(now, s2);
        }
    }
    s2.navi_route = 1;
    s2.v_ego = 0.0;
    s2.standstill = true;
    now += DT;
    d.step(now, s2);
    s2.gear = Gear::Park;
    now += DT;
    let out = d.step(now, s2);
    assert_eq!(out.scene, Scene::Greeting);
    assert_eq!(out.overlays.greeting, GreetingKind::Arrival);
    assert_eq!(out.overlays.arrival_mood, DriveMood::Rough);
}

#[test]
fn replay_real_routes_mood_from_scratch_when_present() {
    let path = "/tmp/orca-scratch-toll-mood/mood_replay.tsv";
    let Ok(content) = std::fs::read_to_string(path) else {
        return;
    };
    let mut routes: Vec<(String, String, f64, Vec<(f64, f32, f32, f32, bool)>)> = Vec::new();
    for line in content.lines() {
        if let Some(rest) = line.strip_prefix("#ROUTE\t") {
            let p: Vec<&str> = rest.split('\t').collect();
            routes.push((
                p[0].to_string(),
                p[1].to_string(),
                p[2].parse().unwrap_or(0.0),
                Vec::new(),
            ));
        } else if let Some(cur) = routes.last_mut() {
            let p: Vec<&str> = line.split('\t').collect();
            if p.len() == 5 {
                cur.3.push((
                    p[0].parse().unwrap(),
                    p[1].parse().unwrap(),
                    p[2].parse().unwrap(),
                    p[3].parse().unwrap(),
                    p[4] == "1",
                ));
            }
        }
    }
    assert!(routes.len() >= 12, "expected >= 12 routes, got {}", routes.len());
    let mut checked = 0usize;
    for (short, expected_ko, moving_s_csv, samples) in &routes {
        let mut d = Director::new();
        let mut base = Signals {
            car_seen: true,
            car_fresh: true,
            started: true,
            started_time: 100.0,
            gear: Gear::Drive,
            face_detected: true,
            navi_route: 2,
            ..Signals::NEUTRAL
        };
        let mut last_t = 0.0;
        for &(t, v, ae, yr, still) in samples {
            base.v_ego = v;
            base.a_ego = ae;
            base.pose_yaw_rate = Some(yr);
            base.standstill = still;
            d.step(t, base);
            last_t = t;
        }
        // Trigger arrival at end of route
        base.v_ego = 0.0;
        base.a_ego = 0.0;
        base.standstill = true;
        base.navi_route = 1;
        d.step(last_t + DT, base);
        base.gear = Gear::Park;
        base.arrived = true;
        let out = d.step(last_t + 2.0 * DT, base);
        assert_eq!(out.scene, Scene::Greeting, "{short}");
        assert_eq!(out.overlays.greeting, GreetingKind::Arrival, "{short}");
        let expected = if *moving_s_csv < 120.0 {
            DriveMood::Normal
        } else {
            match expected_ko.as_str() {
                "얌전함" => DriveMood::Calm,
                "보통" => DriveMood::Normal,
                "신남" => DriveMood::Live,
                "거침" => DriveMood::Rough,
                other => panic!("unexpected mood {other}"),
            }
        };
        assert_eq!(
            out.overlays.arrival_mood, expected,
            "route {short} (moving_s={moving_s_csv:.1}s, report={expected_ko})"
        );
        checked += 1;
    }
    eprintln!("Verified {checked} real routes against routes_mood.csv (100% match)");
}

#[test]
fn park_proximity_level2_and_swirl_scenes_use_round_eyes() {
    use openpilot_mici_face::{
        director::{Output, Overlays},
        rig::F,
        targets::{targets, DAY},
    };
    let s = cruise(10.0);
    let make = |scene, t, ov| {
        targets(
            &Output {
                scene,
                t,
                overlays: ov,
                speed_dir: 0,
                pass: None,
                signals: s,
                variety: 0,
            },
            &DAY,
        )
    };
    let mut ov2 = Overlays::default();
    ov2.park_prox_level = 2;
    assert_eq!(make(Scene::ParkProximity, 1.0, ov2).face[F::Square as usize], 0.0);
    let mut ov1 = Overlays::default();
    ov1.park_prox_level = 1;
    assert_eq!(make(Scene::ParkProximity, 1.0, ov1).face[F::Square as usize], 1.0);
    assert_eq!(make(Scene::Fault, 1.0, Overlays::default()).face[F::Square as usize], 0.0);
    assert_eq!(make(Scene::Impact, 1.0, Overlays::default()).face[F::Square as usize], 0.0);
}

#[cfg(feature = "raster")]
#[test]
fn toll_and_four_arrival_moods_stay_within_draw_call_budget() {
    use openpilot_mici_face::{
        canvas::Rect,
        director::{Output, Overlays},
        paint::{Painter, Pen},
        raster::Raster,
        rig::Rig,
        targets::{targets, DAY},
    };
    let mut s = cruise(10.0);
    let mut rig = Rig::new();
    let mut painter = Painter::new();
    let mut raster = Raster::new(536, 240);
    let mut max_toll_calls = 0usize;
    let ov_toll = Overlays {
        toll_icon: true,
        ..Overlays::default()
    };
    for i in 0..30 {
        let t = i as f32 * 0.05;
        let tg = targets(
            &Output {
                scene: Scene::Cruise,
                t,
                overlays: ov_toll,
                speed_dir: 0,
                pass: None,
                signals: s,
                variety: 0,
            },
            &DAY,
        );
        rig.update(if i == 0 { 0.0 } else { 0.05 }, t, tg);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
        max_toll_calls = max_toll_calls.max(pen.calls);
    }
    assert!(
        max_toll_calls <= 80,
        "toll icon draw calls exceeded budget: {max_toll_calls}"
    );

    s.enabled = false;
    s.lat_active = false;
    s.long_active = false;
    s.v_ego = 0.0;
    s.standstill = true;
    s.gear = Gear::Park;
    let mut max_mood_calls = 0usize;
    for mood in DriveMood::ALL {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let ov = Overlays {
            greeting: GreetingKind::Arrival,
            arrival_mood: mood,
            ..Overlays::default()
        };
        for i in 0..84 {
            let t = i as f32 * 0.05;
            let tg = targets(
                &Output {
                    scene: Scene::Greeting,
                    t,
                    overlays: ov,
                    speed_dir: 0,
                    pass: None,
                    signals: s,
                    variety: 0,
                },
                &DAY,
            );
            rig.update(if i == 0 { 0.0 } else { 0.05 }, t, tg);
            let mut pen = Pen {
                draw: &mut raster,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
            max_mood_calls = max_mood_calls.max(pen.calls);
        }
    }
    let _ = Rect {
        x: 0.0,
        y: 0.0,
        width: 536.0,
        height: 240.0,
    };
    eprintln!("draw_calls: max_toll={max_toll_calls}, max_arrival_mood={max_mood_calls}");
    assert!(
        max_mood_calls <= 120,
        "arrival mood draw calls exceeded budget: {max_mood_calls}"
    );
}

#[cfg(feature = "raster")]
#[test]
#[ignore = "exports rendered frames for tollgate, 4 arrival moods, ParkProximity(2), Fault, Impact to TOLL_MOOD_EXPORT_DIR"]
fn export_toll_mood_visuals() {
    use openpilot_mici_face::{
        director::{Output, Overlays},
        paint::{Painter, Pen},
        raster::Raster,
        rig::Rig,
        targets::{targets, DAY},
    };
    let dir = std::env::var("TOLL_MOOD_EXPORT_DIR")
        .unwrap_or_else(|_| "/tmp/orca-scratch-toll-mood/export".to_string());
    std::fs::create_dir_all(&dir).unwrap();

    let only = std::env::var("TOLL_MOOD_ONLY").ok();
    // 1. Tollgate icon settled frame
    if only.is_none() || only.as_deref() == Some("toll") {
        let s = cruise(10.0);
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let ov = Overlays {
            toll_icon: true,
            ..Overlays::default()
        };
        for i in 0..30 {
            let t = i as f32 * 0.05;
            let tg = targets(
                &Output {
                    scene: Scene::Cruise,
                    t,
                    overlays: ov,
                    speed_dir: 0,
                    pass: None,
                    signals: s,
                    variety: 0,
                },
                &DAY,
            );
            rig.update(if i == 0 { 0.0 } else { 0.05 }, t, tg);
            if i == 29 {
                let mut raster = Raster::new(536, 240);
                let mut pen = Pen {
                    draw: &mut raster,
                    ox: 0.0,
                    oy: 0.0,
                    s: 1.0,
                    calls: 0,
                };
                painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
                std::fs::write(format!("{dir}/tollgate_icon.png"), raster.png()).unwrap();
            }
        }
    }

    // 2. Four arrival moods: 30fps frames (0.0..4.2s = 126 frames)
    let mut s_park = cruise(10.0);
    s_park.enabled = false;
    s_park.lat_active = false;
    s_park.long_active = false;
    s_park.v_ego = 0.0;
    s_park.standstill = true;
    s_park.gear = Gear::Park;
    for (name, mood) in [
        ("calm", DriveMood::Calm),
        ("normal", DriveMood::Normal),
        ("live", DriveMood::Live),
        ("rough", DriveMood::Rough),
    ] {
        if only.is_some() && only.as_deref() != Some(name) {
            continue;
        }
        let fdir = format!("{dir}/frames_{name}");
        std::fs::create_dir_all(&fdir).unwrap();
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let ov = Overlays {
            greeting: GreetingKind::Arrival,
            arrival_mood: mood,
            ..Overlays::default()
        };
        let dt = 1.0_f32 / 30.0;
        for i in 0..126 {
            let t = i as f32 * dt;
            let tg = targets(
                &Output {
                    scene: Scene::Greeting,
                    t,
                    overlays: ov,
                    speed_dir: 0,
                    pass: None,
                    signals: s_park,
                    variety: 0,
                },
                &DAY,
            );
            rig.update(if i == 0 { 0.0 } else { dt }, t, tg);
            let mut raster = Raster::new(536, 240);
            let mut pen = Pen {
                draw: &mut raster,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
            std::fs::write(format!("{fdir}/{i:04}.png"), raster.png()).unwrap();
        }
    }

    // 3. Round-eye fixes: ParkProximity level 2, Fault swirl, Impact swirl
    if only.is_none() || only.as_deref() == Some("round") {
    let mut s_rev = s_park;
    s_rev.gear = Gear::Reverse;
    for (fname, scene, sig, ov, t_val) in [
        (
            "park_proximity_lv2.png",
            Scene::ParkProximity,
            s_rev,
            Overlays {
                park_prox_level: 2,
                ..Overlays::default()
            },
            1.2_f32,
        ),
        (
            "fault_swirl.png",
            Scene::Fault,
            cruise(10.0),
            Overlays::default(),
            1.2_f32,
        ),
        (
            "impact_swirl.png",
            Scene::Impact,
            cruise(10.0),
            Overlays::default(),
            1.2_f32,
        ),
    ] {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let tg = targets(
            &Output {
                scene,
                t: t_val,
                overlays: ov,
                speed_dir: 0,
                pass: None,
                signals: sig,
                variety: 0,
            },
            &DAY,
        );
        rig.update(0.0, t_val, tg);
        let mut raster = Raster::new(536, 240);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t_val, None).unwrap();
        std::fs::write(format!("{dir}/{fname}"), raster.png()).unwrap();
    }
    }
}

#[test]
fn every_face_caption_char_exists_in_embedded_glyph_atlas() {
    use openpilot_mici_face::{
        director::{Output, Overlays},
        glyphs,
        signals::{DEVICE_REASONS, NO_ENTRY_REASONS},
        targets::{format_drive_break_caption, targets, Caption, DAY},
    };
    let check = |label: &str, text: &str| {
        for ch in text.chars() {
            assert!(
                glyphs::find(ch).is_some(),
                "missing glyph {ch:?} (U+{:04X}) in {label}: {text:?}",
                ch as u32
            );
        }
    };

    // 1. All 4 arrival mood captions
    for mood in DriveMood::ALL {
        check("DriveMood::caption", mood.caption());
    }
    // 2. All refusal & device reason tables
    for s in NO_ENTRY_REASONS {
        check("NO_ENTRY_REASONS", s);
    }
    for s in DEVICE_REASONS {
        check("DEVICE_REASONS", s);
    }
    // 3. Drive break captions (minutes, exact hours, hours + minutes)
    for mins in [30_u16, 60, 90, 120, 150, 180] {
        let mut cap = Caption::default();
        format_drive_break_caption(&mut cap, mins);
        check("drive_break", cap.as_str());
    }
    // 4. Every scene's targets() caption across representative times & overlays
    let base = cruise(10.0);
    for scene in Scene::ALL {
        for &t in &[0.2_f32, 1.0, 2.0] {
            let tg = targets(
                &Output {
                    scene,
                    t,
                    overlays: Overlays::default(),
                    speed_dir: 0,
                    pass: None,
                    signals: base,
                    variety: 0,
                },
                &DAY,
            );
            check(scene.id(), tg.caption.as_str());
        }
    }
}

#[cfg(feature = "raster")]
#[test]
fn rough_arrival_3_0_to_3_6s_at_50fps_has_no_stray_line_and_captions_use_jua() {
    use openpilot_mici_face::{
        director::{Output, Overlays},
        paint::Pen,
        raster::Raster,
        rig::Rig,
        targets::{targets, DAY},
    };
    let mut s_park = cruise(10.0);
    s_park.enabled = false;
    s_park.lat_active = false;
    s_park.long_active = false;
    s_park.v_ego = 0.0;
    s_park.standstill = true;
    s_park.gear = Gear::Park;

    let mut player = FacePlayer::new();
    let mut raster = Raster::new(536, 240);
    player.prepare(&mut raster);
    let painter = &mut player.painter;

    // 1. Verify all 4 arrival captions render via embedded Jua atlas with zero Pretendard fallback.
    for mood in DriveMood::ALL {
        let mut rig = Rig::new();
        let ov = Overlays {
            greeting: GreetingKind::Arrival,
            arrival_mood: mood,
            ..Overlays::default()
        };
        let tg = targets(
            &Output {
                scene: Scene::Greeting,
                t: 3.10,
                overlays: ov,
                speed_dir: 0,
                pass: None,
                signals: s_park,
                variety: 0,
            },
            &DAY,
        );
        rig.update(0.0, 3.10, tg);
        raster.px.fill([0.0, 0.0, 0.0, 1.0]);
        raster.font_trace = Some(Vec::new());
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, 3.10, None).unwrap();
        let fallback_texts = raster.font_trace.take().unwrap_or_default();
        assert!(
            fallback_texts.is_empty(),
            "arrival mood {mood:?} fell back to non-atlas font: {fallback_texts:?}"
        );
    }

    // 2. Sweep Rough arrival 3.00..=3.60s at 50fps: verify no stray horizontal line between or outside eyes.
    let mut rig = Rig::new();
    let ov = Overlays {
        greeting: GreetingKind::Arrival,
        arrival_mood: DriveMood::Rough,
        ..Overlays::default()
    };
    // Warm up rig to t = 3.00s at 50fps
    for i in 0..=150 {
        let t = i as f32 * 0.02;
        let tg = targets(
            &Output {
                scene: Scene::Greeting,
                t,
                overlays: ov,
                speed_dir: 0,
                pass: None,
                signals: s_park,
                variety: 0,
            },
            &DAY,
        );
        rig.update(if i == 0 { 0.0 } else { 0.02 }, t, tg);
    }
    for i in 150..=180 {
        let t = i as f32 * 0.02;
        let tg = targets(
            &Output {
                scene: Scene::Greeting,
                t,
                overlays: ov,
                speed_dir: 0,
                pass: None,
                signals: s_park,
                variety: 0,
            },
            &DAY,
        );
        if i > 150 {
            rig.update(0.02, t, tg);
        }
        raster.px.fill([0.0, 0.0, 0.0, 1.0]);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
        // Check far-left (x < 120) and gap between eyes (x in 258..278) across eye band (y in 50..160):
        // no stray bright horizontal spike (> 40/255) should shoot out from eyelid corners.
        for y in 50..160 {
            for x in (0..120).chain(258..278) {
                let p = raster.px[y * 536 + x];
                let lum = p[0].max(p[1]).max(p[2]);
                assert!(
                    lum < 40.0,
                    "stray pixel at t={t:.2}s ({x},{y}) lum={lum:.1}"
                );
            }
        }
    }
}

#[cfg(feature = "raster")]
#[test]
#[ignore = "exports actual Jua-atlas arrival captions and all-scene audit frames"]
fn export_jua_captions_and_scene_audit() {
    use openpilot_mici_face::{
        director::{Output, Overlays},
        paint::Pen,
        raster::Raster,
        rig::Rig,
        targets::{targets, DAY},
    };
    let dir = std::env::var("CAPTION_EXPORT_DIR")
        .unwrap_or_else(|_| "/tmp/orca-scratch-toll-mood/jua_export".to_string());
    std::fs::create_dir_all(&dir).unwrap();

    let mut s_park = cruise(10.0);
    s_park.enabled = false;
    s_park.lat_active = false;
    s_park.long_active = false;
    s_park.v_ego = 0.0;
    s_park.standstill = true;
    s_park.gear = Gear::Park;

    let mut player = FacePlayer::new();
    let mut raster = Raster::new(536, 240);
    player.prepare(&mut raster);
    let painter = &mut player.painter;

    for (name, mood, t_val) in [
        ("calm", DriveMood::Calm, 3.30_f32),
        ("normal", DriveMood::Normal, 3.10),
        ("live", DriveMood::Live, 3.07),
        ("rough", DriveMood::Rough, 3.24),
    ] {
        let mut rig = Rig::new();
        let ov = Overlays {
            greeting: GreetingKind::Arrival,
            arrival_mood: mood,
            ..Overlays::default()
        };
        for i in 0..=(t_val / 0.02).round() as usize {
            let t = i as f32 * 0.02;
            let tg = targets(
                &Output {
                    scene: Scene::Greeting,
                    t,
                    overlays: ov,
                    speed_dir: 0,
                    pass: None,
                    signals: s_park,
                    variety: 0,
                },
                &DAY,
            );
            rig.update(if i == 0 { 0.0 } else { 0.02 }, t, tg);
        }
        raster.px.fill([0.0, 0.0, 0.0, 1.0]);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t_val, None).unwrap();
        std::fs::write(format!("{dir}/jua_{name}.png"), raster.png()).unwrap();
    }

    if let Ok(sdir) = std::env::var("SCENE_AUDIT_DIR") {
        std::fs::create_dir_all(&sdir).unwrap();
        let base = cruise(10.0);
        for scene in Scene::ALL {
            let mut rig = Rig::new();
            let tg = targets(
                &Output {
                    scene,
                    t: 1.0,
                    overlays: Overlays::default(),
                    speed_dir: 0,
                    pass: None,
                    signals: base,
                    variety: 0,
                },
                &DAY,
            );
            rig.update(0.0, 1.0, tg);
            raster.px.fill([0.0, 0.0, 0.0, 1.0]);
            let mut pen = Pen {
                draw: &mut raster,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            painter.paint(&mut pen, &rig, &DAY, 1.0, None).unwrap();
            std::fs::write(format!("{sdir}/{}.png", scene.id()), raster.png()).unwrap();
        }
    }
}
