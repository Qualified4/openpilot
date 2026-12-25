use openpilot_mici_face::{
    rig::F,
    scene::Scene,
    signals::{Gear, Signals},
    targets::p,
    wind::{Perspective, VANISH_Z},
    FacePlayer,
};

const DT: f64 = 0.05;

fn drive(kph: f32, in_tunnel: bool) -> Signals {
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
        v_cruise: kph.max(90.0),
        set_kph: kph.max(90.0),
        face_detected: true,
        navi_tunnel: in_tunnel,
        ..Signals::NEUTRAL
    }
}

fn step_secs(face: &mut FacePlayer, s: &Signals, secs: f64) {
    let n = (secs / DT).round() as usize;
    for _ in 0..n {
        face.step(DT, s);
    }
}

#[test]
fn tunnel_fades_over_1_8s_crossfades_wind_and_keeps_tunnel_eye_scenes() {
    let outside = drive(110.0, false);
    let inside = drive(110.0, true);

    let mut face = FacePlayer::new();
    face.step(0.0, &outside);
    step_secs(&mut face, &outside, 2.0);
    assert_eq!(face.rig.cabin_tunnel.frame().k, 0.0);
    assert!(face.rig.cabin_wind.frame().k > 0.99);

    // Trigger naviTunnel -> 0.25 s debounce -> TunnelEntry + 1.8 s fade in
    let mut saw_tunnel_entry = false;
    for _ in 0..10 {
        let out = face.step(DT, &inside);
        if out.scene == Scene::TunnelEntry {
            saw_tunnel_entry = true;
        }
    }
    assert!(saw_tunnel_entry, "existing TunnelEntry scene must remain");

    // Mid-entry (~0.72 s after debounce): K around 0.4, wind crossfading down
    step_secs(&mut face, &inside, 0.5);
    let mid_t = face.rig.cabin_tunnel.frame();
    let mid_w = face.rig.cabin_wind.frame();
    assert!(
        mid_t.fade_raw > 0.25 && mid_t.fade_raw < 0.75,
        "mid fade_raw={}",
        mid_t.fade_raw
    );
    assert!(
        (mid_w.k - (1.0 - mid_t.k)).abs() < 0.05,
        "wind should crossfade opposite tunnel: wind={} tunnel={}",
        mid_w.k,
        mid_t.k
    );

    // Fully inside after > 1.8 s: tunnel at 1.0, wind at 0.0
    step_secs(&mut face, &inside, 2.0);
    assert!((face.rig.cabin_tunnel.frame().k - 1.0).abs() < 1e-4);
    assert!(face.rig.cabin_wind.frame().k < 1e-4);

    // Exit tunnel -> TunnelExit scene + 0.8 s fade out, wind returns along the same curve
    let mut saw_tunnel_exit = false;
    for _ in 0..12 {
        let out = face.step(DT, &outside);
        if out.scene == Scene::TunnelExit {
            saw_tunnel_exit = true;
        }
    }
    assert!(saw_tunnel_exit, "existing TunnelExit scene must remain");
    // 0.6 s after leaving (0.25 s debounce + 0.35 s fade): mid-exit (~0.56 raw) and wind returning
    let exit_t = face.rig.cabin_tunnel.frame();
    let exit_w = face.rig.cabin_wind.frame();
    assert!(
        exit_t.fade_raw > 0.35 && exit_t.fade_raw < 0.75,
        "mid-exit fade_raw={}",
        exit_t.fade_raw
    );
    assert!(
        (exit_w.k - (1.0 - exit_t.k)).abs() < 0.05,
        "wind should return along same 0.8s curve: wind={} tunnel={}",
        exit_w.k,
        exit_t.k
    );
    // Remaining 0.5 s completes the 0.8 s fade out
    step_secs(&mut face, &outside, 0.55);
    assert_eq!(face.rig.cabin_tunnel.frame().k, 0.0);
    assert!(face.rig.cabin_wind.frame().k > 0.99);
}

#[test]
fn partial_entry_exits_from_current_brightness_without_jumping() {
    let outside = drive(90.0, false);
    let inside = drive(90.0, true);
    let mut face = FacePlayer::new();
    face.step(0.0, &outside);
    step_secs(&mut face, &outside, 1.0);

    // 0.25 s debounce + ~0.72 s fade -> fade_raw ~ 0.4
    step_secs(&mut face, &inside, 1.0);
    let peak = face.rig.cabin_tunnel.frame().fade_raw;
    assert!(peak > 0.3 && peak < 0.55, "peak={peak}");

    // Leave tunnel -> after 0.25 s debounce, fade_raw decreases smoothly from peak (never hits 1.0)
    step_secs(&mut face, &outside, 0.45);
    let after = face.rig.cabin_tunnel.frame().fade_raw;
    assert!(
        after < peak + 0.16 && after < 0.7,
        "peak={peak} after={after}"
    );
    step_secs(&mut face, &outside, 0.6);
    assert_eq!(face.rig.cabin_tunnel.frame().fade_raw, 0.0);
}

#[test]
fn tunnel_speed_matches_1_08s_span_at_90_and_freezes_at_standstill() {
    let measure_span = |kph: f32| -> f32 {
        let s = drive(kph, true);
        let mut face = FacePlayer::new();
        face.step(0.0, &s);
        step_secs(&mut face, &s, 0.5);
        let mut total = 0.0_f32;
        let mut prev = face.rig.cabin_tunnel.frame().dot_frac;
        let steps = (1.08_f64 / 0.02).round() as usize;
        for _ in 0..steps {
            face.step(0.02, &s);
            let cur = face.rig.cabin_tunnel.frame().dot_frac;
            let mut d = cur - prev;
            if d < 0.0 {
                d += 1.0;
            }
            total += d;
            prev = cur;
        }
        total
    };

    let s90 = measure_span(90.0);
    let s60 = measure_span(60.0);
    let s120 = measure_span(120.0);
    assert!((s90 - 1.0).abs() < 0.015, "90 km/h span={s90}");
    assert!((s60 / s90 - 60.0 / 90.0).abs() < 0.01, "60/90={}", s60 / s90);
    assert!(
        (s120 / s90 - 120.0 / 90.0).abs() < 0.01,
        "120/90={}",
        s120 / s90
    );

    // Standstill inside tunnel: stays visible (k == 1.0) and depth freezes
    let mut face = FacePlayer::new();
    let moving = drive(90.0, true);
    face.step(0.0, &moving);
    step_secs(&mut face, &moving, 0.5);
    let stopped = Signals {
        standstill: true,
        v_ego: 0.0,
        v_ego_cluster: 0.0,
        ..moving
    };
    face.step(DT, &stopped);
    let before = face.rig.cabin_tunnel.frame();
    step_secs(&mut face, &stopped, 1.0);
    let after = face.rig.cabin_tunnel.frame();
    assert!((after.k - 1.0).abs() < 1e-4, "tunnel must stay visible at stop");
    assert_eq!(before.lamp_frac, after.lamp_frac);
    assert_eq!(before.dot_frac, after.dot_frac);
}

#[test]
fn tunnel_curve_warnings_signal_loss_and_hard_accel_rules() {
    let v_mps = 90.0_f32 / 3.6;

    // Left curve: lateral +1.0 -> BodyX > 0 (face right), vanish_dx < 0 (left)
    let mut left_face = FacePlayer::new();
    let left_sig = Signals {
        yaw_rate: Some(1.0 / v_mps),
        ..drive(90.0, true)
    };
    left_face.step(0.0, &left_sig);
    step_secs(&mut left_face, &left_sig, 3.0);
    let expected_left = Perspective::from_openpilot_lateral(1.0, VANISH_Z);
    assert!(left_face.rig.v(F::BodyX) > 0.9);
    assert!((left_face.rig.cabin_tunnel.frame().perspective.vanish_dx - expected_left.vanish_dx).abs() < 1.0);

    // Right curve: lateral -1.0 -> BodyX < 0 (face left), vanish_dx > 0 (right)
    let mut right_face = FacePlayer::new();
    let right_sig = Signals {
        yaw_rate: Some(-1.0 / v_mps),
        ..drive(90.0, true)
    };
    right_face.step(0.0, &right_sig);
    step_secs(&mut right_face, &right_sig, 3.0);
    assert!(right_face.rig.v(F::BodyX) < -0.9);
    assert!(right_face.rig.cabin_tunnel.frame().perspective.vanish_dx > 70.0);

    // P0, P1, sleep, reverse hide tunnel immediately
    for (name, sig) in [
        ("P0", Signals { critical: true, ..drive(90.0, true) }),
        ("P1", Signals { dm_level: 2, ..drive(90.0, true) }),
        ("sleep", Signals { started: false, ..drive(90.0, true) }),
        (
            "reverse",
            Signals {
                enabled: false,
                lat_active: false,
                long_active: false,
                gear: Gear::Reverse,
                ..drive(5.0, true)
            },
        ),
    ] {
        let mut f = FacePlayer::new();
        f.step(0.0, &drive(90.0, true));
        step_secs(&mut f, &sig, 1.0);
        assert_eq!(f.rig.cabin_tunnel.frame().k, 0.0, "{name} must hide tunnel");
    }

    // Signal drop (!car_fresh) turns tunnel off instead of staying stuck on
    let mut f = FacePlayer::new();
    f.step(0.0, &drive(90.0, true));
    step_secs(&mut f, &drive(90.0, true), 0.5);
    assert!(f.rig.cabin_tunnel.frame().k > 0.99);
    let stale = Signals {
        car_fresh: false,
        ..drive(90.0, true)
    };
    step_secs(&mut f, &stale, 2.2);
    assert_eq!(f.rig.cabin_tunnel.frame().k, 0.0);

    // HardAccel inside tunnel keeps p::WIND speed streaks active over the tunnel
    let mut f = FacePlayer::new();
    let base = drive(90.0, true);
    f.step(0.0, &base);
    step_secs(&mut f, &base, 1.0);
    let hard = Signals { a_ego: 3.2, ..base };
    step_secs(&mut f, &hard, 0.3);
    assert!(f.rig.cabin_tunnel.frame().k > 0.99);
    assert!(f.rig.prop(p::WIND) > 0.7);
}

#[cfg(feature = "raster")]
#[test]
fn export_tunnel_comparison_and_benchmark_when_requested() {
    use openpilot_mici_face::{
        canvas::{
            Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Rect, Ring, RoundedOutline,
            TextDraw, TextureResource,
        },
        paint::{H, W},
        raster::Raster,
    };
    const RECT: Rect = Rect {
        x: 0.0,
        y: 0.0,
        width: W,
        height: H,
    };
    let Ok(dir) = std::env::var("CAVIN_TUNNEL_EXPORT") else {
        return;
    };
    std::fs::create_dir_all(&dir).expect("mkdir");

    let render_case = |name: &str, mut face: FacePlayer| {
        let mut raster = Raster::transparent(W as usize, H as usize);
        face.render(&mut raster, RECT, false).expect("render");
        std::fs::write(format!("{dir}/{name}.png"), raster.png()).expect("write png");
    };

    // 1. Entering (K ≈ 0.4): outside -> inside for 0.25s debounce + 0.72s fade
    {
        let mut f = FacePlayer::new();
        let out = drive(90.0, false);
        let ins = drive(90.0, true);
        f.step(0.0, &out);
        step_secs(&mut f, &out, 1.0);
        step_secs(&mut f, &ins, 0.97);
        render_case("entering_0.4", f);
    }
    // 2. Inside straight (90 km/h)
    {
        let mut f = FacePlayer::new();
        let ins = drive(90.0, true);
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 2.0);
        render_case("inside_straight", f);
    }
    // 3. Inside left curve (lat +1.0)
    {
        let mut f = FacePlayer::new();
        let ins = Signals {
            yaw_rate: Some(1.0 / (90.0 / 3.6)),
            ..drive(90.0, true)
        };
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 3.0);
        render_case("inside_left", f);
    }
    // 4. Inside right curve (lat -1.0)
    {
        let mut f = FacePlayer::new();
        let ins = Signals {
            yaw_rate: Some(-1.0 / (90.0 / 3.6)),
            ..drive(90.0, true)
        };
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 3.0);
        render_case("inside_right", f);
    }
    // 5. Exiting (K ≈ 0.5: 0.25 s debounce + 0.40 s of 0.8 s fade-out)
    {
        let mut f = FacePlayer::new();
        let ins = drive(90.0, true);
        let out = drive(90.0, false);
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 1.0);
        step_secs(&mut f, &out, 0.65);
        render_case("exiting", f);
    }
    // 6. Standstill inside tunnel (frozen at speed 0)
    {
        let mut f = FacePlayer::new();
        let ins = drive(90.0, true);
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 1.0);
        let stop = Signals {
            standstill: true,
            v_ego: 0.0,
            v_ego_cluster: 0.0,
            ..ins
        };
        step_secs(&mut f, &stop, 1.0);
        render_case("standstill", f);
    }
    // 7. Warning inside tunnel (P0 Takeover -> no tunnel lighting)
    {
        let mut f = FacePlayer::new();
        let ins = drive(90.0, true);
        f.step(0.0, &ins);
        step_secs(&mut f, &ins, 1.0);
        let warn = Signals {
            critical: true,
            ..ins
        };
        step_secs(&mut f, &warn, 0.5);
        render_case("warning_in_tunnel", f);
    }

    // Benchmark: no wind vs max wind vs max tunnel (matched 3-digit corner speed 140)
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

    let make_settled = |s: Signals| {
        let mut f = FacePlayer::new();
        f.step(0.0, &s);
        step_secs(&mut f, &s, 3.0);
        f
    };
    let s_none = Signals {
        set_kph: 140.0,
        v_cruise: 140.0,
        ..drive(60.0, false)
    };
    let s_wind = Signals {
        yaw_rate: Some(1.0 / (140.0 / 3.6)),
        set_kph: 140.0,
        v_cruise: 140.0,
        ..drive(140.0, false)
    };
    let s_tunnel = Signals {
        yaw_rate: Some(1.0 / (110.0 / 3.6)),
        set_kph: 140.0,
        v_cruise: 140.0,
        ..drive(110.0, true)
    };

    let mut out = String::new();
    for (label, sig) in [
        ("no_wind", s_none),
        ("max_wind", s_wind),
        ("max_tunnel", s_tunnel),
    ] {
        let mut f = make_settled(sig);
        let mut null = NullDraw(0);
        f.prepare(&mut null);
        let t0 = std::time::Instant::now();
        let mut calls = 0;
        for _ in 0..200 {
            calls = f.render(&mut null, RECT, false).expect("bench");
        }
        let us = t0.elapsed().as_secs_f64() * 1e6 / 200.0;

        let mut fr = make_settled(sig);
        let mut raster = Raster::transparent(W as usize, H as usize);
        fr.prepare(&mut raster);
        let tr0 = std::time::Instant::now();
        for _ in 0..20 {
            raster.px.fill([0.0; 4]);
            fr.render(&mut raster, RECT, false).expect("raster");
        }
        let ms = tr0.elapsed().as_secs_f64() * 1e3 / 20.0;
        out.push_str(&format!("{label}: cpu_us={us:.1} calls={calls} raster_ms={ms:.2}\n"));
    }
    std::fs::write(format!("{dir}/tunnel_bench.txt"), out).expect("write bench");
}
