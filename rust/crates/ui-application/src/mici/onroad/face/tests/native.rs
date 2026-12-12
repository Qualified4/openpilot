//! Review renders through the real raylib renderer (fonts, textures, the device's draw path), one PNG
//! per scene at the same scene time as the mockup reference (`mockup.html?s=<id>&at=<t>`).
//! Runs only when `FACE_NATIVE_DIR` and an X display (e.g. `xvfb-run`) are set.
use super::super::{
    director::{Badge, Corner, Output, Overlays},
    paint::{Painter, Pen},
    rig::Rig,
    scene::Scene,
    signals::{Gear, Signals, Source},
    targets::{targets, DAY},
    yoke,
};
use super::driving;
use openpilot_startup_ui::{config::Config, draw::Draw, renderer::Renderer};
use openpilot_ui_framework::{canvas::Canvas, draw::PixelBuffer};
use std::path::Path;

/// (file name, scene, signals, overlays, scene time) — mirrors the mockup_ref set 01–16.
pub fn cases() -> Vec<(&'static str, Scene, Signals, Overlays, f32)> {
    let base = Signals {
        v_cruise: 60.0,
        car_fresh: true,
        ..driving()
    };
    let ov = |eye_on: bool, corner: Corner| Overlays {
        wifi: true,
        eye_on,
        corner,
        badge: Badge::Active,
        ..Overlays::default()
    };
    let plain = ov(false, Corner::None);
    let spd = Corner::Speed { slowing: false };
    let lead = Signals {
        lead: true,
        lead_d: 8.0,
        lead_v: -6.0,
        a_ego: -4.0,
        ..base
    };
    vec![
        ("01_cruise", Scene::Cruise, base, ov(true, spd), 1.5),
        (
            "02_lat_only",
            Scene::Cruise,
            Signals {
                long_active: false,
                ..base
            },
            ov(true, Corner::Dash),
            1.5,
        ),
        (
            "03_long_only",
            Scene::Cruise,
            Signals {
                lat_active: false,
                ..base
            },
            ov(false, spd),
            1.5,
        ),
        (
            "09_wake_a",
            Scene::Wake,
            base,
            ov(false, Corner::None),
            0.95,
        ),
        ("09_wake_b", Scene::Wake, base, ov(false, Corner::None), 1.1),
        (
            "09_wake_c",
            Scene::Wake,
            base,
            ov(false, Corner::None),
            2.55,
        ),
        (
            "09_wake_d",
            Scene::Wake,
            base,
            ov(false, Corner::None),
            2.62,
        ),
        ("09_wake_e", Scene::Wake, base, ov(false, Corner::None), 2.7),
        ("09_wake_f", Scene::Wake, base, ov(false, Corner::None), 2.8),
        ("09_wake_0900ms", Scene::Wake, base, plain, 0.9),
        ("09_wake_0925ms", Scene::Wake, base, plain, 0.925),
        ("09_wake_0975ms", Scene::Wake, base, plain, 0.975),
        ("09_wake_1000ms", Scene::Wake, base, plain, 1.0),
        ("09_wake_1025ms", Scene::Wake, base, plain, 1.025),
        ("09_wake_1050ms", Scene::Wake, base, plain, 1.05),
        ("09_wake_1075ms", Scene::Wake, base, plain, 1.075),
        ("21_takeover", Scene::Takeover, base, plain, 1.5),
        ("22_unresp", Scene::Unresp, base, plain, 1.4),
        ("23_egpu_on_smile", Scene::EgpuOn, base, plain, 1.8),
        ("24_disengage_x", Scene::Disengage, base, plain, 2.0),
        ("25_fault_swirl", Scene::Fault, base, plain, 1.5),
        ("26_gear_d", Scene::GearD, base, plain, 1.7),
        (
            "03b_engage_star_a",
            Scene::Engage,
            base,
            ov(true, spd),
            1.75,
        ),
        (
            "03c_engage_star_b",
            Scene::Engage,
            base,
            ov(true, spd),
            1.95,
        ),
        (
            "04_off",
            Scene::Ready,
            Signals {
                enabled: false,
                lat_active: false,
                long_active: false,
                ..base
            },
            ov(false, Corner::None),
            1.5,
        ),
        (
            "05_curve_left",
            Scene::Curve,
            Signals {
                source: Source::Vturn,
                vturn_speed: -65,
                steering_deg: 70.0,
                ..base
            },
            ov(true, spd),
            2.5,
        ),
        (
            "06_curve_right",
            Scene::Curve,
            Signals {
                source: Source::Vturn,
                vturn_speed: 65,
                steering_deg: -70.0,
                ..base
            },
            ov(true, spd),
            2.5,
        ),
        (
            "07_atc_right",
            Scene::Atc,
            Signals {
                source: Source::Atc,
                turn_dir: 1,
                turn_dist: 140,
                steering_deg: -70.0,
                ..base
            },
            ov(true, spd),
            2.5,
        ),
        ("08_brake_lead", Scene::LeadBrake, lead, ov(true, spd), 0.9),
        ("09_fcw", Scene::Fcw, lead, ov(true, spd), 1.2),
        ("10_relief", Scene::Fcw, lead, ov(true, spd), 3.0),
        (
            "11_dm_ok",
            Scene::Distracted,
            Signals {
                dm_level: 0,
                awareness: 50.0,
                ..base
            },
            ov(true, spd),
            1.5,
        ),
        (
            "12_dm_amber",
            Scene::Distracted,
            Signals {
                dm_level: 1,
                awareness: 0.0,
                ..base
            },
            ov(true, spd),
            4.0,
        ),
        (
            "13_dm_red",
            Scene::Distracted,
            Signals {
                dm_level: 2,
                awareness: 0.0,
                ..base
            },
            ov(true, spd),
            6.0,
        ),
        (
            "14_dm_phone",
            Scene::Phone,
            Signals {
                dm_phone: true,
                dm_level: 1,
                awareness: 0.0,
                ..base
            },
            ov(true, spd),
            4.0,
        ),
        (
            "15_hands",
            Scene::Hands,
            Signals {
                dm_level: 2,
                dm_vision: false,
                ..base
            },
            ov(true, Corner::None),
            1.4,
        ),
        (
            "16_gear_r",
            Scene::GearR,
            Signals {
                gear: Gear::Reverse,
                enabled: false,
                lat_active: false,
                long_active: false,
                v_ego: 0.0,
                ..base
            },
            ov(false, Corner::None),
            1.0,
        ),
        (
            "17_yoke_straight",
            Scene::SteerSat,
            base,
            ov(true, Corner::None),
            2.0,
        ),
        (
            "18_yoke_left_curve",
            Scene::SteerSat,
            Signals {
                yaw_rate: Some(0.10),
                ..base
            },
            ov(true, Corner::None),
            2.0,
        ),
        (
            "19_follow_braking",
            Scene::Lead,
            Signals {
                lead: true,
                lead_d: 9.0,
                a_ego: -1.4,
                ..base
            },
            Overlays {
                focus: true,
                ..ov(true, spd)
            },
            2.0,
        ),
        (
            "20_stopped",
            Scene::Stop,
            Signals {
                standstill: true,
                v_ego: 0.0,
                ..base
            },
            ov(true, Corner::None),
            2.0,
        ),
    ]
}

/// The mockup simulates the steering angle per scene (`T.steer`); feed the same profile.
fn mockup_steer(name: &str, t: f32) -> f32 {
    use super::super::math::{clamp, ease, sin};
    let curve = |p: f32, d: f32| {
        70.0 * d * (ease(clamp((p - 1.2) / 1.2, 0.0, 1.0)) - ease(clamp((p - 4.6) / 1.2, 0.0, 1.0)))
    };
    match name {
        "01_cruise" | "02_lat_only" | "03_long_only" => sin(t * 0.7) * 6.0,
        "17_yoke_straight" | "18_yoke_left_curve" => 80.0,
        "05_curve_left" => curve(t, 1.0),
        "06_curve_right" | "07_atc_right" => curve(t, -1.0),
        _ => 0.0,
    }
}

#[test]
fn native_visuals() {
    let Ok(dir) = std::env::var("FACE_NATIVE_DIR") else {
        return;
    };
    if std::env::var_os("DISPLAY").is_none() {
        return;
    }
    std::env::set_var("OFFSCREEN", "1");
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
    let r = Renderer::new(
        Config {
            big: false,
            large_viewport: false,
            pc: true,
            scale: 1.0,
        },
        &assets,
        false,
        "ko",
    )
    .expect("renderer");
    let mut r = Canvas::new(r, &assets);
    let rgba = yoke::rasterize();
    let tex = r
        .upload_pixels(PixelBuffer {
            dimensions: (yoke::WIDTH as i32, yoke::HEIGHT as i32),
            rgba: &rgba,
        })
        .expect("yoke upload");
    let yoke_tex = Some((
        tex.id(),
        tex.dimensions().0 as f32,
        tex.dimensions().1 as f32,
    ));
    let (gw, gh, gmask, gover) = super::super::glyphs::rasterize();
    let gup = |r: &mut Canvas, rgba: &[u8]| {
        r.upload_pixels(PixelBuffer {
            dimensions: (gw as i32, gh as i32),
            rgba,
        })
        .expect("glyph upload")
    };
    let glyph_tex = (gup(&mut r, &gmask), gup(&mut r, &gover));
    std::fs::create_dir_all(&dir).expect("dir");
    for (name, scene, s, overlays, at) in cases() {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        painter.glyphs = Some(super::super::paint::Glyphs {
            mask: glyph_tex.0.id(),
            over: glyph_tex.1.id(),
        });
        let steps = (at / 0.025).round() as usize;
        for i in 0..=steps {
            let t = i as f32 * 0.025;
            let o = Output {
                scene,
                t,
                overlays,
                speed_dir: 1,
                signals: Signals {
                    steering_deg: mockup_steer(name, t),
                    ..s
                },
            };
            rig.update(if i == 0 { 0.0 } else { 0.025 }, t, targets(&o, &DAY));
        }
        // draw twice so the second frame is the one read back (first frame primes the batch)
        for _ in 0..2 {
            r.renderer.begin();
            let mut pen = Pen {
                draw: &mut r,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            painter
                .paint(&mut pen, &rig, &DAY, at, yoke_tex)
                .expect("paint");
            r.renderer
                .screen_screenshot(Path::new(&format!("{dir}/{name}.png")))
                .expect("screenshot");
            r.renderer.end();
        }
    }
}

/// The same review set through the software rasterizer (no X display), 2× supersampled, to
/// `FACE_RASTER_DIR`. The software renderer uses the same badge and speed glyph atlases as the device.
#[test]
fn raster_visuals() {
    let Ok(dir) = std::env::var("FACE_RASTER_DIR") else {
        return;
    };
    std::fs::create_dir_all(&dir).expect("dir");
    for (name, scene, s, overlays, at) in cases() {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let steps = (at / 0.025).round() as usize;
        for i in 0..=steps {
            let t = i as f32 * 0.025;
            let o = Output {
                scene,
                t,
                overlays,
                speed_dir: 1,
                signals: Signals {
                    steering_deg: mockup_steer(name, t),
                    ..s
                },
            };
            rig.update(if i == 0 { 0.0 } else { 0.025 }, t, targets(&o, &DAY));
        }
        let mut raster = super::raster::Raster::new(1072, 480);
        raster.px.iter_mut().for_each(|p| *p = [0.0, 0.0, 0.0, 1.0]);
        upload_glyphs(&mut painter, &mut raster);
        let yoke_tex = if rig.v(super::super::rig::F::Wh) > 0.01 {
            let texture = raster
                .upload_pixels(PixelBuffer {
                    dimensions: (yoke::WIDTH as i32, yoke::HEIGHT as i32),
                    rgba: &yoke::rasterize(),
                })
                .expect("software yoke texture");
            Some((texture.id(), yoke::WIDTH as f32, yoke::HEIGHT as f32))
        } else {
            None
        };
        let mut pen = Pen {
            draw: &mut raster,
            ox: 0.0,
            oy: 0.0,
            s: 2.0,
            calls: 0,
        };
        painter
            .paint(&mut pen, &rig, &DAY, at, yoke_tex)
            .expect("paint");
        std::fs::write(format!("{dir}/{name}.png"), raster.downsample().png()).expect("write");
    }
}

fn upload_glyphs(painter: &mut Painter, raster: &mut super::raster::Raster) {
    let (gw, gh, mask, over) = super::super::glyphs::rasterize();
    let mut upload = |rgba: &[u8]| {
        raster
            .upload_pixels(PixelBuffer {
                dimensions: (gw as i32, gh as i32),
                rgba,
            })
            .expect("software glyph atlas")
            .id()
    };
    painter.glyphs = Some(super::super::paint::Glyphs {
        mask: upload(&mask),
        over: upload(&over),
    });
}

#[test]
fn speed_frames() {
    let Ok(dir) = std::env::var("FACE_SPEED_DIR") else {
        return;
    };
    std::fs::create_dir_all(&dir).unwrap();
    for (name, base) in [("40_45", 40), ("45_50", 45), ("camera", 80)] {
        let mut rig = Rig::new();
        let mut painter = Painter::new();
        let mut raster = super::raster::Raster::new(1072, 480);
        upload_glyphs(&mut painter, &mut raster);
        for frame in 0..=192 {
            let t = frame as f32 / 120.0;
            let value = if frame < 60 {
                base
            } else if name == "camera" {
                80 - 1 - (frame - 60) / 48
            } else {
                base + 5
            };
            let o = Output {
                scene: Scene::Speedup,
                t,
                overlays: super::ov(true, Corner::Speed { slowing: false }),
                speed_dir: if name == "camera" { -1 } else { 1 },
                signals: Signals {
                    v_cruise: value as f32,
                    ..driving()
                },
            };
            rig.update(
                if frame == 0 { 0.0 } else { 1.0 / 120.0 },
                t,
                targets(&o, &DAY),
            );
            if frame >= 60 && (frame - 60) % 12 == 0 {
                let mut pen = Pen {
                    draw: &mut raster,
                    ox: 0.0,
                    oy: 0.0,
                    s: 2.0,
                    calls: 0,
                };
                painter.paint(&mut pen, &rig, &DAY, t, None).unwrap();
                let index = (frame - 60) / 12;
                std::fs::write(
                    format!("{dir}/{name}_{index:02}.png"),
                    raster.downsample().png(),
                )
                .unwrap();
            }
        }
    }
}

/// Optional host review. Pick a start time for each real draw instead of
/// overriding the selector, the director or the eye renderer.
#[test]
fn motion_response_native() {
    use super::super::{reactions::LOOKS, FaceView};
    use openpilot_ui_framework::geometry::Rect;
    let Ok(dir) = std::env::var("FACE_RESPONSE_DIR") else {
        return;
    };
    std::env::set_var("OFFSCREEN", "1");
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
    let r = Renderer::new(
        Config {
            big: false,
            large_viewport: false,
            pc: true,
            scale: 1.,
        },
        &assets,
        false,
        "ko",
    )
    .unwrap();
    let mut canvas = Canvas::new(r, &assets);
    let rect = Rect {
        x: 0.,
        y: 0.,
        width: 536.,
        height: 240.,
    };
    for (id, look) in LOOKS.into_iter().flatten().enumerate() {
        let mut face = FaceView::new();
        let (director, t) = super::settled();
        face.director = director;
        let cue = if id < 4 {
            Scene::HardAccel
        } else {
            Scene::HardBrake
        };
        let edge = (0..10000)
            .map(|n| t + 1.5 + f64::from(n) * 0.00001)
            .find(|&time| face.reactions.clone().choose(cue, time) == Some(look))
            .unwrap();
        for i in -28..=32 {
            let mut s = driving();
            if (-18..0).contains(&i) {
                s.a_ego = if id < 4 { 3.2 } else { -3.2 };
            }
            canvas.renderer.begin();
            face.render_signals(s, rect, edge + f64::from(i) * super::DT, &mut canvas)
                .unwrap();
            assert!(face.supersample.is_some());
            let out = face.output.unwrap();
            assert_eq!(
                out.scene,
                if (-18..0).contains(&i) {
                    cue
                } else {
                    Scene::Cruise
                }
            );
            assert_eq!(face.painter.response.is_some(), (0..22).contains(&i));
            if let Some(pose) = face.painter.response {
                use super::super::rig::F;
                let expected = look.pose(i as f32 * 0.05);
                for k in [F::Gx, F::Gy, F::Eh, F::Tilt, F::LidT, F::LidB, F::Asym] {
                    assert!((pose.value(k, 0.) - expected.value(k, 0.)).abs() < 0.001);
                }
            }
            if i >= -24 {
                // Desktop GL lacks the GLES viewport query in offscreen_end.
                // Present the same 2x texture again at the host window size.
                canvas.renderer.viewport([0, 0, 536, 240]);
                face.supersample
                    .as_ref()
                    .unwrap()
                    .draw(&mut canvas.renderer, rect)
                    .unwrap();
                canvas
                    .renderer
                    .screen_screenshot(Path::new(&format!("{dir}/{id}-{}.png", i + 24)))
                    .unwrap();
            }
            canvas.renderer.end();
        }
    }
}

#[test]
fn decel_native() {
    use super::super::FaceView;
    use openpilot_ui_framework::geometry::Rect;
    let Ok(dir) = std::env::var("FACE_DECEL_DIR") else {
        return;
    };
    std::env::set_var("OFFSCREEN", "1");
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
    let renderer = Renderer::new(
        Config {
            big: false,
            large_viewport: false,
            pc: true,
            scale: 1.,
        },
        &assets,
        false,
        "ko",
    )
    .unwrap();
    let mut canvas = Canvas::new(renderer, &assets);
    let rect = Rect {
        x: 0.,
        y: 0.,
        width: 536.,
        height: 240.,
    };
    let (director, mut now) = super::settled();
    let mut face = FaceView::new();
    face.director = director;
    let mut msg = capnp::message::Builder::new_default();
    let mut car = msg.init_root::<openpilot_cereal::car_capnp::car_state::Builder>();
    car.set_school_zone_active(true);
    car.set_speed_limit(50.);
    let bump = Signals {
        source: Source::Bump,
        desired_speed: 25.,
        binding_cruise: Some(25.),
        ..super::camera()
    };
    let slow = Signals {
        v_ego: 7.,
        ..super::school()
    };
    for (name, mut s, distance, count) in [
        ("slow", slow, 0., 20),
        ("hda", super::camera(), 100., 24),
        ("bump", bump, 100., 24),
        ("school", super::school(), 0., 68),
        ("clear", driving(), 0., 20),
        ("again", super::school(), 0., 20),
        (
            "fcw",
            Signals {
                fcw: true,
                ..super::school()
            },
            0.,
            12,
        ),
    ] {
        car.set_speed_limit_distance(distance);
        s.read_camera_limit(car.reborrow_as_reader());
        for i in 0..count {
            now += super::DT;
            canvas.renderer.begin();
            face.render_signals(s, rect, now, &mut canvas).unwrap();
            canvas.renderer.viewport([0, 0, 536, 240]);
            face.supersample
                .as_ref()
                .unwrap()
                .draw(&mut canvas.renderer, rect)
                .unwrap();
            canvas
                .renderer
                .screen_screenshot(Path::new(&format!("{dir}/{name}-{i}.png")))
                .unwrap();
            canvas.renderer.end();
        }
        println!("{name}: {:?}, {count} frames", face.output.unwrap().scene);
    }
}
