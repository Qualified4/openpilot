use openpilot_mici_face::{
    rig::F,
    scene::Scene,
    signals::{Gear, Signals},
    targets::p,
    wind::{
        accel_factors, flow_rate, length_scale, overspeed_t, speed_strength, Perspective, VANISH_Z,
    },
    FacePlayer,
};

const DT: f64 = 0.05;

fn cruise_at(kph: f32) -> Signals {
    Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        enabled: true,
        engageable: true,
        lat_active: true,
        long_active: true,
        gear: Gear::Drive,
        v_ego: kph / 3.6,
        v_ego_cluster: kph / 3.6,
        v_cruise: kph.max(80.0),
        set_kph: kph.max(80.0),
        face_detected: true,
        ..Signals::NEUTRAL
    }
}

fn settle(s: &Signals, secs: f64) -> FacePlayer {
    let mut face = FacePlayer::new();
    face.step(0.0, s);
    for _ in 0..(secs / DT).round() as usize {
        face.step(DT, s);
    }
    face
}

fn assert_rel_1pct(actual: f32, expected: f32, label: &str) {
    if expected.abs() < 1e-6 {
        assert!(
            actual.abs() < 1e-4,
            "{label}: actual={actual} expected={expected}"
        );
    } else {
        let rel = (actual - expected).abs() / expected.abs();
        assert!(
            rel <= 0.01,
            "{label}: actual={actual} expected={expected} rel={rel}"
        );
    }
}

#[test]
fn cluster_speed_is_preferred_over_v_ego_with_fallback() {
    // Cluster shows 110 km/h while raw v_ego is 70 km/h -> wind follows cluster speed (110).
    let s = Signals {
        v_ego: 70.0 / 3.6,
        v_ego_cluster: 110.0 / 3.6,
        ..cruise_at(110.0)
    };
    let face = settle(&s, 2.0);
    assert_rel_1pct(face.rig.cabin_wind.frame().kn, 1.0, "cluster kn");

    // Cluster unavailable (0.0) -> falls back to v_ego (110).
    let fallback = Signals {
        v_ego: 110.0 / 3.6,
        v_ego_cluster: 0.0,
        ..cruise_at(110.0)
    };
    let face_fb = settle(&fallback, 2.0);
    assert_rel_1pct(face_fb.rig.cabin_wind.frame().kn, 1.0, "fallback kn");
}

#[test]
fn straight_speeds_match_prototype_within_1_percent() {
    for v in [80.0_f32, 84.0, 90.0, 110.0, 140.0] {
        let face = settle(&cruise_at(v), 2.5);
        let wf = face.rig.cabin_wind.frame();
        assert_rel_1pct(wf.kn, speed_strength(v), &format!("kn@{v}"));
        assert_rel_1pct(wf.k, speed_strength(v), &format!("k@{v}"));
        assert_rel_1pct(wf.t, overspeed_t(v), &format!("t@{v}"));
        assert_rel_1pct(
            wf.len_k,
            length_scale(overspeed_t(v), 0.0, 0.0),
            &format!("len_k@{v}"),
        );
        assert_rel_1pct(
            wf.flow,
            flow_rate(speed_strength(v), overspeed_t(v), 0.0, 0.0),
            &format!("flow@{v}"),
        );
        assert_eq!(wf.perspective.m, 0.0);
        assert_eq!(wf.perspective.vanish_dx, 0.0);
    }
}

#[test]
fn accel_and_decel_match_prototype_within_1_percent() {
    for (label, a_mps2) in [("accel", 4.0 / 3.6), ("decel", -6.0 / 3.6)] {
        let s = Signals {
            a_ego: a_mps2,
            ..cruise_at(110.0)
        };
        let face = settle(&s, 2.5);
        let wf = face.rig.cabin_wind.frame();
        let (ac, de) = accel_factors(a_mps2 * 3.6);
        assert_rel_1pct(wf.ac, ac, &format!("{label}.ac"));
        assert_rel_1pct(wf.de, de, &format!("{label}.de"));
        assert_rel_1pct(
            wf.len_k,
            length_scale(0.0, ac, de),
            &format!("{label}.len_k"),
        );
        assert_rel_1pct(
            wf.flow,
            flow_rate(1.0, 0.0, ac, de),
            &format!("{label}.flow"),
        );
    }
}

#[test]
fn left_and_right_curves_shift_vanishing_point_opposite_to_face() {
    let v = 110.0_f32;
    let v_mps = v / 3.6;

    // Left curve: openpilot lateral = v_ego * yaw_rate = +1.0 m/s^2
    // -> face shifts RIGHT (BodyX > 0), vanishing point shifts LEFT (vanish_dx < 0)
    let left_sig = Signals {
        yaw_rate: Some(1.0 / v_mps),
        ..cruise_at(v)
    };
    let left_face = settle(&left_sig, 3.0);
    let left_wf = left_face.rig.cabin_wind.frame();
    let expected_left = Perspective::from_openpilot_lateral(1.0, VANISH_Z);
    assert!(
        left_face.rig.v(F::BodyX) > 0.9,
        "left curve BodyX should be positive (face right), got {}",
        left_face.rig.v(F::BodyX)
    );
    assert!(
        left_wf.perspective.vanish_dx < -70.0,
        "left curve vanishing point should be left (<0), got {}",
        left_wf.perspective.vanish_dx
    );
    assert_rel_1pct(left_wf.perspective.m, expected_left.m, "left.m");
    assert_rel_1pct(
        left_wf.perspective.vanish_dx,
        expected_left.vanish_dx,
        "left.vanish_dx",
    );

    // Right curve: openpilot lateral = -1.0 m/s^2
    // -> face shifts LEFT (BodyX < 0), vanishing point shifts RIGHT (vanish_dx > 0)
    let right_sig = Signals {
        yaw_rate: Some(-1.0 / v_mps),
        ..cruise_at(v)
    };
    let right_face = settle(&right_sig, 3.0);
    let right_wf = right_face.rig.cabin_wind.frame();
    let expected_right = Perspective::from_openpilot_lateral(-1.0, VANISH_Z);
    assert!(
        right_face.rig.v(F::BodyX) < -0.9,
        "right curve BodyX should be negative (face left), got {}",
        right_face.rig.v(F::BodyX)
    );
    assert!(
        right_wf.perspective.vanish_dx > 70.0,
        "right curve vanishing point should be right (>0), got {}",
        right_wf.perspective.vanish_dx
    );
    assert_rel_1pct(right_wf.perspective.m, expected_right.m, "right.m");
    assert_rel_1pct(
        right_wf.perspective.vanish_dx,
        expected_right.vanish_dx,
        "right.vanish_dx",
    );
}

#[test]
fn wind_is_absent_in_warnings_sleep_stop_reverse_and_invalid_signals() {
    let cases: [(&str, Signals); 7] = [
        (
            "P0 takeover",
            Signals {
                critical: true,
                ..cruise_at(120.0)
            },
        ),
        (
            "P1 distracted",
            Signals {
                dm_level: 2,
                ..cruise_at(120.0)
            },
        ),
        (
            "sleep/offroad",
            Signals {
                started: false,
                ..cruise_at(120.0)
            },
        ),
        (
            "standstill",
            Signals {
                standstill: true,
                ..cruise_at(120.0)
            },
        ),
        (
            "reverse",
            Signals {
                gear: Gear::Reverse,
                ..cruise_at(120.0)
            },
        ),
        (
            "stale car",
            Signals {
                car_fresh: false,
                ..cruise_at(120.0)
            },
        ),
        (
            "nan speed",
            Signals {
                v_ego: f32::NAN,
                v_ego_cluster: f32::NAN,
                ..cruise_at(120.0)
            },
        ),
    ];
    for (name, sig) in cases {
        let face = settle(&sig, 1.0);
        assert_eq!(
            face.rig.cabin_wind.frame().k,
            0.0,
            "{name}: expected zero wind"
        );
    }
}

#[test]
fn hard_accel_smoothly_yields_cabin_wind_while_keeping_speed_streaks() {
    let base = cruise_at(110.0);
    let mut face = settle(&base, 2.0);
    assert!(face.rig.cabin_wind.frame().k > 0.99);

    let hard = Signals {
        a_ego: 3.2,
        ..base
    };
    let mut saw_blend = false;
    for _ in 0..10 {
        let out = face.step(DT, &hard);
        if out.scene == Scene::HardAccel {
            let wf = face.rig.cabin_wind.frame();
            if wf.hard_suppress > 0.1 && wf.hard_suppress < 0.9 && face.rig.prop(p::WIND) > 0.1 {
                saw_blend = true;
            }
        }
    }
    assert!(
        saw_blend,
        "expected smooth yield during HardAccel transition"
    );
    assert!(
        face.rig.cabin_wind.frame().k < 0.15,
        "cabin wind should yield under HardAccel"
    );
    assert!(
        face.rig.prop(p::WIND) > 0.8,
        "existing HardAccel speed streaks should stay active"
    );
}

#[cfg(feature = "raster")]
#[test]
fn export_comparison_frames_and_benchmark_when_requested() {
    use openpilot_mici_face::{
        canvas::Rect,
        paint::{H, W},
        raster::Raster,
    };
    const RECT: Rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };
    let Ok(dir) = std::env::var("CAVIN_WIND_EXPORT") else {
        return;
    };
    std::fs::create_dir_all(&dir).expect("mkdir");

    let render_case = |name: &str, mut face: FacePlayer| {
        let mut raster = Raster::transparent(W as usize, H as usize);
        face.render(&mut raster, RECT, false).expect("render");
        std::fs::write(format!("{dir}/{name}.png"), raster.png()).expect("write png");
    };

    for (name, v) in [
        ("straight_84", 84.0),
        ("straight_90", 90.0),
        ("straight_110", 110.0),
        ("straight_140", 140.0),
    ] {
        render_case(name, settle(&cruise_at(v), 2.5));
    }

    let v_mps = 110.0_f32 / 3.6;
    render_case(
        "curve_left_1.0",
        settle(
            &Signals {
                yaw_rate: Some(1.0 / v_mps),
                ..cruise_at(110.0)
            },
            3.0,
        ),
    );
    render_case(
        "curve_right_1.0",
        settle(
            &Signals {
                yaw_rate: Some(-1.0 / v_mps),
                ..cruise_at(110.0)
            },
            3.0,
        ),
    );
    render_case(
        "accel",
        settle(
            &Signals {
                a_ego: 4.0 / 3.6,
                ..cruise_at(110.0)
            },
            2.5,
        ),
    );
    render_case(
        "decel",
        settle(
            &Signals {
                a_ego: -6.0 / 3.6,
                ..cruise_at(110.0)
            },
            2.5,
        ),
    );

    // HardAccel transition mid-blend (~0.15 s after onset)
    let mut hard_face = settle(&cruise_at(110.0), 2.5);
    let hard_sig = Signals {
        a_ego: 3.2,
        ..cruise_at(110.0)
    };
    for _ in 0..3 {
        hard_face.step(DT, &hard_sig);
    }
    render_case("hardaccel_transition", hard_face);

    // Measure frame draw time: no wind (60 km/h) vs max wind (140 km/h + curve 1.0)
    use openpilot_mici_face::canvas::{
        Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Ring, RoundedOutline, TextDraw,
        TextureResource,
    };
    struct NullTex(u32, (i32, i32));
    impl TextureResource for NullTex {
        fn id(&self) -> u32 {
            self.0
        }
        fn dimensions(&self) -> (i32, i32) {
            self.1
        }
    }
    struct NullDraw(u32);
    impl Measure for NullDraw {
        fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
            Point {
                x: text.chars().count() as f32 * size * 0.6,
                y: size,
            }
        }
    }
    impl Draw for NullDraw {
        fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
            Ok(())
        }
        fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn rounded_outline(&mut self, _: Rect, _: RoundedOutline) -> Result<(), Error> {
            Ok(())
        }
        fn circle(&mut self, _: Point, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn line(&mut self, _: Point, _: Point, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn ring(&mut self, _: Ring) -> Result<(), Error> {
            Ok(())
        }
        fn triangle_strip(&mut self, _: &[Point], _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn colored_triangles(&mut self, _: &[Point], _: &[u32]) -> Result<(), Error> {
            Ok(())
        }
        fn upload_pixels(&mut self, p: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
            self.0 += 1;
            Ok(Box::new(NullTex(self.0, p.dimensions)))
        }
        fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
            Ok(())
        }
    }

    let no_wind_sig = Signals {
        set_kph: 140.0,
        v_cruise: 140.0,
        ..cruise_at(60.0)
    };
    let mut no_wind = settle(&no_wind_sig, 2.5);
    let mut max_wind = settle(
        &Signals {
            yaw_rate: Some(1.0 / (140.0 / 3.6)),
            ..cruise_at(140.0)
        },
        3.0,
    );
    let mut null = NullDraw(0);
    no_wind.prepare(&mut null);
    max_wind.prepare(&mut null);
    const ITERS: usize = 200;
    let t0 = std::time::Instant::now();
    let mut calls_no = 0;
    for _ in 0..ITERS {
        calls_no = no_wind.render(&mut null, RECT, false).expect("bench");
    }
    let no_wind_us = t0.elapsed().as_secs_f64() * 1e6 / ITERS as f64;

    let t1 = std::time::Instant::now();
    let mut calls_max = 0;
    for _ in 0..ITERS {
        calls_max = max_wind.render(&mut null, RECT, false).expect("bench");
    }
    let max_wind_us = t1.elapsed().as_secs_f64() * 1e6 / ITERS as f64;

    let mut r_no = Raster::transparent(W as usize, H as usize);
    let mut r_max = Raster::transparent(W as usize, H as usize);
    let mut no_wind_r = settle(&cruise_at(60.0), 2.5);
    let mut max_wind_r = settle(
        &Signals {
            yaw_rate: Some(1.0 / (140.0 / 3.6)),
            ..cruise_at(140.0)
        },
        3.0,
    );
    no_wind_r.prepare(&mut r_no);
    max_wind_r.prepare(&mut r_max);
    let tr0 = std::time::Instant::now();
    for _ in 0..20 {
        r_no.px.fill([0.0; 4]);
        no_wind_r.render(&mut r_no, RECT, false).expect("raster");
    }
    let raster_no_ms = tr0.elapsed().as_secs_f64() * 1e3 / 20.0;
    let tr1 = std::time::Instant::now();
    for _ in 0..20 {
        r_max.px.fill([0.0; 4]);
        max_wind_r.render(&mut r_max, RECT, false).expect("raster");
    }
    let raster_max_ms = tr1.elapsed().as_secs_f64() * 1e3 / 20.0;

    let report = format!(
        "null_no_wind_us={no_wind_us:.1} calls={calls_no}\nnull_max_wind_us={max_wind_us:.1} calls={calls_max}\nraster_no_wind_ms={raster_no_ms:.2}\nraster_max_wind_ms={raster_max_ms:.2}\n"
    );
    std::fs::write(format!("{dir}/bench.txt"), report).expect("write bench");
}
