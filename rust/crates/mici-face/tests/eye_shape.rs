use openpilot_mici_face::{
    director::{GapBandGate, GreetingKind, Output, Overlays, ParkMood, TapReactKind},
    paint::hud::arrival_eye_pose,
    rig::{Rig, F},
    scene::{Layer, Scene},
    signals::{Gear, Signals},
    targets::{targets, DAY},
};

fn driving_signals() -> Signals {
    Signals {
        car_seen: true,
        started: true,
        enabled: true,
        engageable: true,
        lat_active: true,
        long_active: true,
        gear: Gear::Drive,
        v_ego: 22.0,
        v_cruise: 25.0,
        car_fresh: true,
        ..Signals::default()
    }
}

fn frame(scene: Scene, signals: Signals, overlays: Overlays, t: f32) -> Output {
    Output {
        scene,
        t,
        signals,
        overlays,
        pass: None,
        speed_dir: 0,
        variety: 0,
    }
}

#[test]
fn cruise_only_lowers_the_upper_lid_for_the_relaxed_style() {
    let mut seen = [false; 4];
    for slot in 0..64 {
        let t = 6.5 * slot as f32;
        let out = frame(Scene::Cruise, driving_signals(), Overlays::default(), t);
        let face = targets(&out, &DAY).face;
        let style = match (face[F::Ew as usize], face[F::LidB as usize]) {
            (66.0, 0.0) => 0,
            (60.0, 0.0) => 1,
            (66.0, 0.1) => 2,
            (78.0, 0.0) => 3,
            pose => panic!("unexpected cruise pose {pose:?}"),
        };
        seen[style] = true;
        assert_eq!(face[F::LidT as usize], if style == 2 { 0.22 } else { 0.0 });
        let focus = Overlays { focus: true, ..Overlays::default() };
        let focused = targets(&frame(Scene::Cruise, driving_signals(), focus, t), &DAY);
        assert_eq!(focused.face[F::LidT as usize], 0.0);
    }
    assert_eq!(seen, [true; 4]);
}

#[test]
fn ordinary_driving_keeps_eyes_open_at_night() {
    for scene in [Scene::Cruise, Scene::Lead, Scene::Limit, Scene::Lane, Scene::BlinkOnly, Scene::BlinkTurn] {
        let lead = scene == Scene::Lead;
        let signals = Signals {
            local_hour: Some(23),
            lead,
            lead_d: 12.0,
            left_blinker: matches!(scene, Scene::Lane | Scene::BlinkOnly | Scene::BlinkTurn),
            ..driving_signals()
        };
        let overlays = Overlays { focus: lead, ..Overlays::default() };
        let mut rig = Rig::new();
        for i in 0..=40 {
            let t = i as f32 * 0.05;
            let tg = targets(&frame(scene, signals, overlays, t), &DAY);
            assert_eq!(tg.face[F::LidT as usize], 0.0, "{scene:?} at {t}");
            rig.update(0.05, t, tg);
        }
        assert!(rig.v(F::LidT).abs() < 1e-4, "{scene:?}");
    }
}

#[test]
fn square_spring_transitions_smoothly_in_about_160ms() {
    let mut rig = Rig::new();
    let base = driving_signals();
    // Initialize settled in Cruise (square = 1.0)
    let tg_sq = targets(&frame(Scene::Cruise, base, Overlays::default(), 1.0), &DAY);
    rig.update(0.0, 0.0, tg_sq);
    assert!((rig.v(F::Square) - 1.0).abs() < 1e-4);

    // Switch to GapBand (square = 0.0) and step at 60 Hz
    let tg_rd = targets(&frame(Scene::GapBand, base, Overlays::default(), 0.2), &DAY);
    let mut prev = rig.v(F::Square);
    let mut val_80ms = 1.0;
    let mut val_160ms = 1.0;
    for i in 1..=24 {
        let dt = 1.0 / 60.0;
        rig.update(dt, i as f32 * dt, tg_rd);
        let cur = rig.v(F::Square);
        // Smooth monotonic-ish descent with no sudden snap or wild overshoot
        assert!(cur >= -0.05 && cur <= 1.02, "step {i}: square={cur}");
        assert!((cur - prev).abs() < 0.25, "step {i}: jump from {prev} to {cur}");
        prev = cur;
        if i == 5 {
            val_80ms = cur;
        }
        if i == 10 {
            val_160ms = cur;
        }
    }
    assert!(val_80ms > 0.25 && val_80ms < 0.75, "at 83ms expected mid-transition, got {val_80ms}");
    assert!(val_160ms < 0.15, "at 167ms expected near-settled (<0.15), got {val_160ms}");
    assert!(rig.v(F::Square).abs() < 0.02, "at 400ms expected ~0.0, got {}", rig.v(F::Square));
}

#[test]
fn surprise_scenes_use_76x90_r38_round_eyes_and_keep_safety_priority() {
    let s = driving_signals();
    // P0 safety warnings keep P0 layer and urgent=true
    assert_eq!(Scene::Fcw.layer(), Layer::P0);
    assert_eq!(Scene::Takeover.layer(), Layer::P0);
    assert_eq!(Scene::Impact.layer(), Layer::P0);
    assert_eq!(Scene::Aeb.layer(), Layer::P0);

    for (scene, t, ov) in [
        (Scene::Cutin, 0.2, Overlays::default()),
        (Scene::Fcw, 0.5, Overlays::default()),
        (Scene::Takeover, 0.5, Overlays::default()),
        (Scene::Impact, 0.2, Overlays::default()),
        (Scene::StatLead, 0.5, Overlays::default()),
        (Scene::TouchWake, 0.2, Overlays::default()),
        (
            Scene::TapReact,
            0.3,
            Overlays {
                tap_react: TapReactKind::Wow,
                ..Overlays::default()
            },
        ),
    ] {
        let tg = targets(&frame(scene, s, ov, t), &DAY);
        assert_eq!(tg.face[F::Square as usize], 0.0, "{scene:?} should be round");
        assert_eq!(tg.face[F::Ew as usize], 76.0, "{scene:?} ew");
        assert_eq!(tg.face[F::Eh as usize], 90.0, "{scene:?} eh");
        assert_eq!(tg.face[F::Er as usize], 38.0, "{scene:?} er");
        if matches!(scene, Scene::Fcw | Scene::Takeover | Scene::Impact) {
            assert!(tg.urgent, "{scene:?} must remain urgent");
        }
    }
}

#[test]
fn lead_departure_uses_71x83_r35_round_eyes_with_10px_bounce() {
    let mut s = driving_signals();
    s.standstill = true;
    s.v_ego = 0.0;

    // 1. Stop/Hold with lead departure overlay
    let ov = Overlays {
        depart: 1.0,
        depart_age: Some(0.20),
        stopped_secs: 2.0,
        ..Overlays::default()
    };
    let tg = targets(&frame(Scene::Stop, s, ov, 2.0), &DAY);
    assert_eq!(tg.face[F::Square as usize], 0.0);
    assert_eq!(tg.face[F::Ew as usize], 71.0);
    assert_eq!(tg.face[F::Eh as usize], 83.0);
    assert_eq!(tg.face[F::Er as usize], 35.0);
    assert!((tg.eye_bounce_y + 10.0).abs() < 1e-3, "expected -10px peak, got {}", tg.eye_bounce_y);

    // After 0.4s bounce settles to 0 while round eyes hold
    let ov_after = Overlays {
        depart: 0.9,
        depart_age: Some(0.60),
        stopped_secs: 2.4,
        ..Overlays::default()
    };
    let tg_after = targets(&frame(Scene::Stop, s, ov_after, 2.4), &DAY);
    assert_eq!(tg_after.face[F::Square as usize], 0.0);
    assert_eq!(tg_after.eye_bounce_y, 0.0);

    // 2. Scene::Go without prior lead departure keeps normal square eyes and 0 bounce.
    let tg_go_nolead = targets(&frame(Scene::Go, driving_signals(), Overlays::default(), 0.20), &DAY);
    assert_eq!(tg_go_nolead.face[F::Square as usize], 1.0);
    assert_eq!(tg_go_nolead.face[F::Ew as usize], 66.0);
    assert_eq!(tg_go_nolead.face[F::Eh as usize], 78.0);
    assert_eq!(tg_go_nolead.eye_bounce_y, 0.0);

    // Scene::Go continuing a lead departure detected during Stop keeps round eyes without re-bouncing.
    let ov_go_cont = Overlays {
        depart: 0.9,
        depart_age: Some(0.60),
        ..Overlays::default()
    };
    let tg_go_cont = targets(&frame(Scene::Go, driving_signals(), ov_go_cont, 0.20), &DAY);
    assert_eq!(tg_go_cont.face[F::Square as usize], 0.0);
    assert_eq!(tg_go_cont.face[F::Ew as usize], 71.0);
    assert_eq!(tg_go_cont.face[F::Eh as usize], 83.0);
    assert_eq!(tg_go_cont.eye_bounce_y, 0.0, "must not start a second bounce in Scene::Go");

    // 3. Scene::Resume
    let tg_resume = targets(&frame(Scene::Resume, driving_signals(), Overlays::default(), 0.20), &DAY);
    assert_eq!(tg_resume.face[F::Square as usize], 0.0);
    assert_eq!(tg_resume.face[F::Ew as usize], 71.0);
    assert_eq!(tg_resume.face[F::Eh as usize], 83.0);
    assert_eq!(tg_resume.face[F::Er as usize], 35.0);
    assert!((tg_resume.eye_bounce_y + 10.0).abs() < 1e-3);
}

#[test]
fn lead_departure_regressions_no_false_go_no_double_bounce_no_1_7s_height_snap() {
    use openpilot_mici_face::director::Director;
    let dt = 1.0 / 60.0;

    // Regression 1a: Stop 6s with NO lead -> Go must stay square with 0 bounce.
    {
        let mut d = Director::new();
        let mut rig = Rig::new();
        let mut s = driving_signals();
        s.started_time = 10.0;
        s.face_detected = true;
        s.standstill = true;
        s.v_ego = 0.0;
        s.lead = false;
        let mut now = 10.0;
        for i in 0..360 {
            now += dt;
            let out = d.step(now, s);
            rig.update(if i == 0 { 0.0 } else { dt as f32 }, now as f32, targets(&out, &DAY));
        }
        s.standstill = false;
        s.v_ego = 2.0;
        let mut saw_go = false;
        for _ in 0..90 {
            now += dt;
            let out = d.step(now, s);
            if out.scene == Scene::Go {
                saw_go = true;
            }
            let tg = targets(&out, &DAY);
            assert_eq!(tg.eye_bounce_y, 0.0, "no-lead Go must never bounce");
            assert_eq!(tg.face[F::Square as usize], 1.0, "no-lead Go must stay square");
        }
        assert!(saw_go, "fixture must enter Scene::Go");
    }

    // Regression 1b: Lead departs while stopped, ego follows at 0.3s -> only ONE bounce peak.
    {
        let mut d = Director::new();
        let mut s = driving_signals();
        s.started_time = 10.0;
        s.face_detected = true;
        s.standstill = true;
        s.v_ego = 0.0;
        s.lead = true;
        s.lead_track = 7;
        s.lead_d = 5.0;
        s.lead_v = 0.0;
        let mut now = 10.0;
        let mut rf = 1i64;
        for _ in 0..180 {
            now += dt;
            rf += 1;
            s.radar_frame = Some(rf);
            d.step(now, s);
        }
        // Lead pulls away (3+ frames rising lead_d)
        let mut bounce_entries = 0usize;
        let mut was_bouncing = false;
        let mut saw_go = false;
        for i in 0..120 {
            now += dt;
            rf += 1;
            s.radar_frame = Some(rf);
            s.lead_d += 0.12;
            s.lead_v = 3.0;
            if i == 20 {
                // Ego starts moving ~0.3s after lead departure
                s.standstill = false;
                s.v_ego = 1.5;
            }
            let out = d.step(now, s);
            if out.scene == Scene::Go {
                saw_go = true;
            }
            let tg = targets(&out, &DAY);
            let bouncing = tg.eye_bounce_y < -0.5;
            if bouncing && !was_bouncing {
                bounce_entries += 1;
            }
            was_bouncing = bouncing;
        }
        assert!(saw_go, "fixture must enter Scene::Go");
        assert_eq!(bounce_entries, 1, "must bounce exactly once across Stop->Go");
    }

    // Regression 2: Lead departs while ego stays stopped past 1.7s -> no 7px single-frame Eh snap.
    {
        let mut d = Director::new();
        let mut rig = Rig::new();
        let mut s = driving_signals();
        s.started_time = 10.0;
        s.face_detected = true;
        s.standstill = true;
        s.v_ego = 0.0;
        s.lead = true;
        s.lead_track = 9;
        s.lead_d = 5.0;
        s.lead_v = 0.0;
        let mut now = 10.0;
        let mut rf = 1i64;
        for i in 0..180 {
            now += dt;
            rf += 1;
            s.radar_frame = Some(rf);
            let out = d.step(now, s);
            rig.update(if i == 0 { 0.0 } else { dt as f32 }, now as f32, targets(&out, &DAY));
        }
        let mut prev_eh = rig.v(F::Eh);
        let mut max_eh_step = 0.0_f32;
        let mut saw_depart = false;
        for _ in 0..180 {
            now += dt;
            rf += 1;
            s.radar_frame = Some(rf);
            s.lead_d += 0.12;
            s.lead_v = 3.0;
            let out = d.step(now, s);
            if out.overlays.depart_age.is_some() {
                saw_depart = true;
            }
            let tg = targets(&out, &DAY);
            rig.update(dt as f32, now as f32, tg);
            let eh = rig.v(F::Eh);
            max_eh_step = max_eh_step.max((eh - prev_eh).abs());
            prev_eh = eh;
        }
        assert!(saw_depart, "fixture must trigger lead departure in Stop");
        assert!(
            max_eh_step < 2.0,
            "Eh must ease smoothly into resting Stop at 1.7s, got max frame step {max_eh_step:.2}px"
        );
    }
}

#[test]
fn gap_band_gate_debounces_1s_on_and_immediate_off() {
    let mut gate = GapBandGate::default();
    assert!(!gate.step(0.0, false));
    // Brief 0.8s flutter must not turn on
    assert!(!gate.step(1.0, true));
    assert!(!gate.step(1.8, true));
    assert!(!gate.step(1.9, false));
    // Continuous >= 1.0s turns on
    assert!(!gate.step(2.0, true));
    assert!(!gate.step(2.95, true));
    assert!(gate.step(3.05, true));
    // Turns off immediately on first false sample
    assert!(!gate.step(3.10, false));
}

#[test]
fn gap_band_scene_uses_normal_size_round_eyes_and_clamped_13px_gaze() {
    let s = driving_signals();
    let ov_pos = Overlays {
        gap_band_lead_lat: 0.75,
        ..Overlays::default()
    };
    let tg = targets(&frame(Scene::GapBand, s, ov_pos, 1.0), &DAY);
    assert_eq!(tg.face[F::Square as usize], 0.0);
    assert_eq!(tg.face[F::Ew as usize], 66.0);
    assert_eq!(tg.face[F::Eh as usize], 78.0);
    assert_eq!(tg.face[F::Er as usize], 31.0);
    assert!((tg.face[F::Gx as usize] - 9.75).abs() < 1e-3);

    // Clamped to ±13 px
    let ov_max = Overlays {
        gap_band_lead_lat: -2.5,
        ..Overlays::default()
    };
    let tg_max = targets(&frame(Scene::GapBand, s, ov_max, 1.0), &DAY);
    assert!((tg_max.face[F::Gx as usize] + 13.0).abs() < 1e-3);
}

#[test]
fn everyday_parking_and_side_look_scenes_keep_new_square_eyes() {
    let s = driving_signals();
    for scene in [
        Scene::Cruise,
        Scene::Ready,
        Scene::Boot,
        Scene::GearP,
        Scene::GearD,
        Scene::GearR,
        Scene::Lane,
        Scene::BlinkOnly,
        Scene::Lead,
        Scene::ParkProximity,
    ] {
        let tg = targets(&frame(scene, s, Overlays::default(), 1.5), &DAY);
        assert_eq!(tg.face[F::Square as usize], 1.0, "{scene:?} should keep square=1.0");
    }
}

#[test]
fn arrival_pin_starts_and_ends_with_new_square_eye() {
    use openpilot_mici_face::mood::DriveMood;
    assert!((arrival_eye_pose(0.2, DriveMood::Normal).square - 1.0).abs() < 1e-4);
    assert!(arrival_eye_pose(0.90, DriveMood::Normal).square < 0.05);
    assert!(arrival_eye_pose(2.10, DriveMood::Normal).square < 0.05);
    assert!((arrival_eye_pose(2.40, DriveMood::Normal).square - 1.0).abs() < 1e-4);
    assert!((arrival_eye_pose(3.00, DriveMood::Normal).square - 1.0).abs() < 1e-4);
}

#[cfg(feature = "raster")]
#[test]
fn zero_extra_draw_calls_on_square_eyes() {
    use openpilot_mici_face::{
        paint::{Painter, Pen},
        raster::Raster,
    };
    let s = driving_signals();
    let mut rig = Rig::new();
    let mut painter = Painter::new();
    let mut raster = Raster::new(536, 240);
    for i in 0..30 {
        let t = i as f32 * 0.05;
        let tg = targets(&frame(Scene::Cruise, s, Overlays::default(), t), &DAY);
        rig.update(if i == 0 { 0.0 } else { 0.05 }, t, tg);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
        assert!(pen.calls <= 16, "frame {i} draw calls {} exceeded budget", pen.calls);
    }
}

/// Renders all scenes (before vs after) and 3 reaction animations when `EYE_SHAPE_EXPORT_DIR` is set.
#[cfg(feature = "raster")]
#[test]
#[ignore = "exports before/after frames and reaction videos to EYE_SHAPE_EXPORT_DIR"]
fn export_eye_shape_visuals() {
    use openpilot_mici_face::{
        paint::{Painter, Pen},
        raster::Raster,
    };
    let dir = std::env::var("EYE_SHAPE_EXPORT_DIR").expect("set EYE_SHAPE_EXPORT_DIR");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(format!("{dir}/scenes_before")).unwrap();
    std::fs::create_dir_all(format!("{dir}/scenes_after")).unwrap();

    let render_one = |tg: openpilot_mici_face::targets::Targets, t: f32, path: &str| {
        let mut rig = Rig::new();
        rig.update(0.0, t, tg);
        let mut painter = Painter::new();
        let mut raster = Raster::new(536, 240);
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
        std::fs::write(path, raster.png()).unwrap();
    };

    // Representative sample time and signals for every Scene::ALL
    for scene in Scene::ALL {
        let mut s = driving_signals();
        let mut ov = Overlays::default();
        let mut t = 1.0_f32;
        match scene {
            Scene::Sleep | Scene::Update | Scene::Wake | Scene::Boot | Scene::Ready | Scene::GearP => {
                s.enabled = false;
                s.lat_active = false;
                s.long_active = false;
                s.v_ego = 0.0;
                s.standstill = true;
                s.gear = Gear::Park;
                if scene == Scene::GearP {
                    ov.park_mood = ParkMood::MildSmile;
                    t = 0.8;
                } else if scene == Scene::Wake {
                    t = 2.8;
                } else if scene == Scene::Boot {
                    t = 3.8;
                }
            }
            Scene::Cutin | Scene::Impact | Scene::TouchWake => t = 0.25,
            Scene::Fcw | Scene::Aeb | Scene::HardBrake | Scene::LeadBrake => t = 0.6,
            Scene::Go | Scene::Resume => t = 0.20,
            Scene::Stop | Scene::Hold => {
                s.standstill = true;
                s.v_ego = 0.0;
                t = 1.0;
            }
            Scene::TapReact => {
                ov.tap_react = TapReactKind::Wow;
                t = 0.35;
            }
            Scene::Greeting => {
                s.enabled = false;
                s.lat_active = false;
                s.long_active = false;
                s.gear = Gear::Park;
                ov.greeting = GreetingKind::Arrival;
                t = 2.60;
            }
            Scene::GapBand => {
                ov.gap_band_lead_lat = 0.85;
                t = 1.5;
            }
            Scene::ParkProximity => {
                s.gear = Gear::Reverse;
                s.enabled = false;
                s.lat_active = false;
                ov.park_prox_level = 2;
                t = 0.5;
            }
            Scene::Lane | Scene::BlinkOnly | Scene::BlinkTurn => {
                s.left_blinker = true;
                ov.lane_side = -1;
                t = 1.6;
            }
            Scene::TrafficLight => {
                s.traffic = 2;
                t = 0.3;
            }
            Scene::EgpuOn => t = 1.2,
            Scene::Engage => t = 1.7,
            Scene::Disengage => t = 1.8,
            _ => {}
        }

        let tg_after = targets(&frame(scene, s, ov, t), &DAY);
        let mut tg_before = tg_after;
        // "Before" baseline: all scenes used rounded capsule (square=0.0) and original sizes
        tg_before.face[F::Square as usize] = 0.0;
        if matches!(
            scene,
            Scene::Cutin | Scene::Fcw | Scene::Takeover | Scene::Impact | Scene::StatLead | Scene::TouchWake
        ) || (scene == Scene::TapReact && ov.tap_react == TapReactKind::Wow)
        {
            tg_before.face[F::Ew as usize] = 66.0;
            tg_before.face[F::Eh as usize] = 90.0;
            tg_before.face[F::Er as usize] = 31.0;
        }
        if matches!(scene, Scene::Go | Scene::Resume) {
            tg_before.face[F::Ew as usize] = 66.0;
            tg_before.face[F::Eh as usize] = 78.0;
            tg_before.face[F::Er as usize] = 31.0;
            tg_before.eye_bounce_y = 0.0;
        }
        if scene == Scene::GapBand {
            tg_before.face[F::Gx as usize] = 0.0;
        }

        render_one(tg_before, t, &format!("{dir}/scenes_before/{}.png", scene.id()));
        render_one(tg_after, t, &format!("{dir}/scenes_after/{}.png", scene.id()));
    }

    // Also render Stop + Lead Departure (ov.depart) explicitly
    {
        let mut s = driving_signals();
        s.standstill = true;
        s.v_ego = 0.0;
        let ov_after = Overlays {
            depart: 1.0,
            depart_age: Some(0.20),
            stopped_secs: 2.0,
            ..Overlays::default()
        };
        let tg_after = targets(&frame(Scene::Stop, s, ov_after, 2.0), &DAY);
        let mut tg_before = targets(&frame(Scene::Stop, s, Overlays::default(), 2.0), &DAY);
        tg_before.face[F::Square as usize] = 0.0;
        tg_before.face[F::Eh as usize] = 86.0;
        tg_before.face[F::Gy as usize] = -5.0;
        render_one(tg_before, 2.0, &format!("{dir}/scenes_before/stop_depart.png"));
        render_one(tg_after, 2.0, &format!("{dir}/scenes_after/stop_depart.png"));
    }

    // Export 3 reaction animations (30 fps, 4.0 s = 120 frames each)
    let fps = 30;
    let total_frames = 120;
    let dt = 1.0 / fps as f32;

    // 1. Surprise (Cruise -> Cutin at 0.8s..2.0s -> Cruise)
    std::fs::create_dir_all(format!("{dir}/frames_surprise")).unwrap();
    {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = Raster::new(536, 240);
        let s = driving_signals();
        for i in 0..total_frames {
            let t = i as f32 * dt;
            let out = if (0.8..2.0).contains(&t) {
                // Keep startled pose active during 0.8..2.0s
                frame(Scene::Cutin, s, Overlays::default(), (t - 0.8).min(0.4))
            } else {
                frame(Scene::Cruise, s, Overlays::default(), t)
            };
            let tg = targets(&out, &DAY);
            rig.update(if i == 0 { 0.0 } else { dt }, t, tg);
            let mut pen = Pen { draw: &mut raster, ox: 0.0, oy: 0.0, s: 1.0, calls: 0 };
            painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
            std::fs::write(format!("{dir}/frames_surprise/{i:04}.png"), raster.png()).unwrap();
        }
    }

    // 2. Lead departure (Stop -> depart at 0.8s..2.5s -> Stop)
    std::fs::create_dir_all(format!("{dir}/frames_lead_depart")).unwrap();
    {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = Raster::new(536, 240);
        let mut s = driving_signals();
        s.standstill = true;
        s.v_ego = 0.0;
        for i in 0..total_frames {
            let t = i as f32 * dt;
            let ov = if (0.8..2.5).contains(&t) {
                Overlays {
                    depart: 1.0,
                    depart_age: Some(t - 0.8),
                    stopped_secs: 1.0 + t,
                    ..Overlays::default()
                }
            } else {
                Overlays {
                    stopped_secs: 1.0 + t,
                    ..Overlays::default()
                }
            };
            let tg = targets(&frame(Scene::Stop, s, ov, t), &DAY);
            rig.update(if i == 0 { 0.0 } else { dt }, t, tg);
            let mut pen = Pen { draw: &mut raster, ox: 0.0, oy: 0.0, s: 1.0, calls: 0 };
            painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
            std::fs::write(format!("{dir}/frames_lead_depart/{i:04}.png"), raster.png()).unwrap();
        }
    }

    // 3. Gap band (Cruise -> GapBandGate 1s debounce -> GapBand tracking lead ±13px -> immediate Cruise)
    std::fs::create_dir_all(format!("{dir}/frames_gap_band")).unwrap();
    {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = Raster::new(536, 240);
        let mut gate = GapBandGate::default();
        let s = driving_signals();
        for i in 0..180 {
            let t = i as f32 * dt;
            let want = (0.3..4.6).contains(&t);
            let active = gate.step(f64::from(t), want);
            let out = if active {
                let lat = ((t - 1.3) * 1.9).sin() * 0.9;
                frame(
                    Scene::GapBand,
                    s,
                    Overlays {
                        gap_band_lead_lat: lat,
                        ..Overlays::default()
                    },
                    t - 1.3,
                )
            } else {
                frame(Scene::Cruise, s, Overlays::default(), t)
            };
            let tg = targets(&out, &DAY);
            rig.update(if i == 0 { 0.0 } else { dt }, t, tg);
            let mut pen = Pen { draw: &mut raster, ox: 0.0, oy: 0.0, s: 1.0, calls: 0 };
            painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
            std::fs::write(format!("{dir}/frames_gap_band/{i:04}.png"), raster.png()).unwrap();
        }
    }

    // 4. Arrival pin sequence key frames (0.3s, 0.85s, 2.15s, 2.55s, 3.30s)
    std::fs::create_dir_all(format!("{dir}/arrival")).unwrap();
    {
        let mut s = driving_signals();
        s.enabled = false;
        s.lat_active = false;
        s.long_active = false;
        s.v_ego = 0.0;
        s.standstill = true;
        s.gear = Gear::Park;
        let ov = Overlays {
            greeting: GreetingKind::Arrival,
            ..Overlays::default()
        };
        for (label, age) in [
            ("01_start", 0.30_f32),
            ("02_flatten", 0.82),
            ("03_popup", 2.25),
            ("04_new_eye", 2.60),
            ("05_smile", 3.35),
        ] {
            let tg = targets(&frame(Scene::Greeting, s, ov, age), &DAY);
            render_one(tg, age, &format!("{dir}/arrival/{label}.png"));
        }
    }
}
