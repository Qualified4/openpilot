//! Motion of the HUD graphics, and every offroad demo through the real face pipeline.
use super::{
    super::{
        bump::{JoltPose, JOLT_SECS},
        cue::{pop, Icon, ICON_EXIT, ICON_IN, ICON_SQUASH, SIGN_EXIT, SIGN_IN},
        demo::{DemoAction, DemoTransition, FaceDemo},
        device::{Device, Scratch},
        director::{Badge, Corner, GreetingKind, Output, Overlays, SeatGazeVariant},
        paint::{Painter, Pen, H, W},
        rig::{Rig, F},
        scene::{Layer, Scene},
        signals::{read_wifi, Signals, Source, Wifi},
        targets::{p, targets, CaptionMotion, Targets, DAY, EYE},
        FaceView,
    },
    driving, frame,
    host::{Host, Raster},
};
use counting::ALLOCATIONS;
use openpilot_mici_face::canvas::{
    self, Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Ring, RoundedOutline,
    TextDraw, TextureResource,
};
use openpilot_ui_framework::{draw::Draw as DeviceDraw, geometry::Rect};
use std::time::{SystemTime, UNIX_EPOCH};

const DT: f32 = 1.0 / 60.0;
const RECT: Rect = Rect {
    x: 0.0,
    y: 0.0,
    width: W,
    height: H,
};
/// Every demo button (the Carrot Web test checks `DemoAction::parse` against the page).
const DEMOS: [&str; 117] = [
    "greet_morning",
    "greet_day",
    "greet_evening",
    "greet_night",
    "arrive_calm",
    "arrive_normal",
    "arrive_live",
    "arrive_rough",
    "tap_wink",
    "tap_smile",
    "tap_surprise",
    "tap_tilt",
    "tap_blink2",
    "tap_shy",
    "pet_hold",
    "tickle",
    "drive_30m",
    "drive_90m",
    "pdw_1",
    "pdw_2",
    "pdw_3",
    "pdw_relief",
    "pdw_around",
    "pdw_boxed",
    "pdw_park",
    "eye_driver",
    "eye_passenger",
    "eye_both_alt",
    "eye_both_shy",
    "eye_both_blink2",
    "tunnel_day_in",
    "tunnel_day_out",
    "tunnel_night_in",
    "tunnel_night_out",
    "park_sleep_wake",
    "cam_slow",
    "bump_slow",
    "bump_jolt",
    "school_slow",
    "curve_slow",
    "limit_change",
    "speed_up",
    "speed_down",
    "engage",
    "disengage",
    "drive_calm",
    "lane_left",
    "lane_right",
    "pass_look",
    "bsd_left",
    "bsd_right",
    "bsd_both",
    "lead_close",
    "hands_warn",
    "eyes_warn",
    "reverse_r",
    "drive_yawn",
    "drive_cheer",
    "wifi_on",
    "wifi_search",
    "egpu_on",
    "egpu_off",
    "drive_stop",
    "stop_engage",
    "stop_doze",
    "touch_wake",
    "doze_go",
    "go",
    "traffic_light",
    "hold",
    "hold_refuse",
    "resume",
    "dm_gauge_drop",
    "dm_search",
    "dm_found",
    "dm_look",
    "dm_lost",
    "phone",
    "unresp",
    "lockout",
    "takeover",
    "fault",
    "aeb",
    "fcw",
    "impact",
    "steer_sat",
    "ldw",
    "calib_fail",
    "device",
    "lead",
    "stat_lead",
    "cutin",
    "lane_blocked",
    "blink_only",
    "blink_turn",
    "atc",
    "setspeed_return",
    "hard_accel",
    "hard_brake",
    "gas_override",
    "steer_override",
    "personality",
    "bookmark",
    "no_engage",
    "gear_p",
    "gear_d",
    "hazard",
    "p_egpu",
    "boot",
    "sleep",
    "wake",
    "update",
    "reboot_req",
    "calib",
    "recalib",
    "egpu_loading",
    "egpu_fail",
];

/// A face playing demo commands from its own command file.
struct Player {
    dir: tempfile::TempDir,
    face: FaceView,
    now: f64,
    seq: u64,
}

impl Player {
    fn new() -> Self {
        let dir = tempfile::tempdir().expect("tempdir");
        let mut face = FaceView::new();
        face.demo = FaceDemo::with_path(dir.path().join("demo.json"));
        Self {
            dir,
            face,
            now: 100.0,
            seq: 0,
        }
    }

    fn press(&mut self, action: &str) {
        self.seq += 1;
        self.now += 0.2;
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("clock")
            .as_millis();
        std::fs::write(
            self.dir.path().join("demo.json"),
            format!(r#"{{"action":"{action}","seq":{},"ts":{ts}}}"#, self.seq),
        )
        .expect("command");
        let transition = self
            .face
            .sync_background(self.now, false, false, 0.0, false);
        assert_eq!(transition, DemoTransition::Activate, "{action}");
    }

    fn draw(&mut self, dt: f64, draw: &mut dyn DeviceDraw) -> Targets {
        self.now += dt;
        self.face
            .render_signals(Signals::default(), RECT, self.now, draw)
            .expect("frame");
        self.face.player.rig.targets
    }
}

fn shown(scene: Scene, signals: Signals, t: f32) -> Targets {
    targets(&frame(scene, signals, t), &DAY)
}

#[test]
fn pop_overshoots_once_and_settles_at_full_size() {
    for (from, over, secs) in [(0.7, 1.08, 0.28), (0.88, 1.03, 0.35), (0.85, 1.06, 0.32)] {
        assert_eq!(pop(0.0, from, over, secs), from);
        let peak = (0..=100)
            .map(|i| pop(secs * i as f32 / 100.0, from, over, secs))
            .fold(0.0, f32::max);
        assert!((peak - over).abs() < 0.002, "{peak}");
        assert_eq!(pop(secs, from, over, secs), 1.0);
        assert_eq!(pop(1e4, from, over, secs), 1.0);
    }
}

/// A new number nudges the sign, a new picture enters anew.
#[test]
fn bursts_overshoot_turn_back_and_tell_a_new_number_from_a_new_picture() {
    let mut rig = Rig::new();
    rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
    let limit = |road_limit| {
        let signals = Signals {
            road_limit,
            ..driving()
        };
        shown(Scene::Limit, signals, 1.0)
    };
    let mut play = |tg: Targets| {
        let frames = (SIGN_IN / DT).ceil() as usize + 1;
        let mut bursts = Vec::new();
        for _ in 0..frames {
            rig.update(DT, 0.0, tg);
            bursts.push(rig.cues.sign.sign());
        }
        let peak = bursts.iter().map(|b| b.scale).fold(0.0, f32::max);
        let end = bursts[frames - 1];
        assert_eq!((end.scale, end.opacity, end.turn), (1.0, 1.0, 0.0));
        (bursts[0], peak)
    };
    let (first, peak) = play(limit(60));
    assert_eq!((first.scale, first.turn), (0.0, -0.2));
    assert!((peak - 1.12).abs() < 0.01, "{peak}");
    let (first, peak) = play(limit(80));
    assert_eq!((first.scale, first.opacity, first.turn), (1.0, 1.0, -0.07));
    assert!((peak - 1.08).abs() < 0.01, "{peak}");

    let mut rig = Rig::new();
    rig.update(0.0, 0.0, shown(Scene::Cam, driving(), 1.0));
    rig.update(DT, 0.0, shown(Scene::Bump, driving(), 1.0));
    assert!(rig.cues.icon.previous.is_some());
    let pose = rig.cues.icon.icon();
    assert_eq!((pose.sx, pose.sy), (0.0, 0.0));
}

/// Arrows come in along their own direction, upright like every other icon.
#[test]
fn speed_arrows_slide_in_the_way_they_point() {
    for (speed_dir, icon, from) in [(1, Icon::Up, 10.0), (-1, Icon::Down, -10.0)] {
        let mut rig = Rig::new();
        rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
        let out = Output {
            speed_dir,
            ..frame(Scene::Speedup, driving(), 1.0)
        };
        let tg = targets(&out, &DAY);
        rig.update(DT, 0.0, tg);
        assert_eq!(rig.cues.icon.key, Some(icon));
        let mut last = rig.cues.icon.icon().dy;
        assert_eq!(last, from);
        for _ in 0..(ICON_IN / DT).ceil() as usize {
            rig.update(DT, 0.0, tg);
            let dy = rig.cues.icon.icon().dy;
            assert!(dy.abs() < last.abs() && dy * from >= 0.0, "{icon:?} {dy}");
            last = dy;
            if dy == 0.0 {
                break;
            }
        }
        assert_eq!(last, 0.0);
    }
}

/// Once it has arrived nothing glows, spreads or pulses: every later frame is the same.
#[test]
fn held_top_icons_and_the_sign_stand_still() {
    for (scene, source) in [
        (Scene::Cam, Source::Hda),
        (Scene::Bump, Source::Bump),
        (Scene::School, Source::School),
        (Scene::Curve, Source::Vturn),
        (Scene::Atc, Source::Atc),
        (Scene::Speedup, Source::None),
        (Scene::Limit, Source::None),
    ] {
        let signals = Signals {
            source,
            road_limit: 60,
            camera_limit: 60,
            vturn_speed: -40,
            turn_dir: 1,
            turn_dist: 120,
            desired_speed: 40.0,
            set_kph: 80.0,
            ..driving()
        };
        let tg = shown(
            scene,
            signals,
            if scene == Scene::Speedup { 1.0 } else { 3.5 },
        );
        let mut rig = Rig::new();
        rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
        let mut frame = |frames: usize| {
            for _ in 0..frames {
                // the painter's clock is held still; hold life still with it (the checked strip
                // reaches the top of the eye glow, which life's drift and blinks would move)
                rig.life = openpilot_mici_face::life::Life::new();
                rig.update(DT, 0.0, tg);
            }
            let mut raster = Raster::new(W as usize, H as usize);
            let mut pen = Pen {
                draw: &mut *raster,
                ox: 0.0,
                oy: 0.0,
                s: 1.0,
                calls: 0,
            };
            Painter::new()
                .paint(&mut pen, &rig, &DAY, 0.0, None)
                .expect("paint");
            let hud = |x: usize, y: usize| y < 52 && (200..336).contains(&x) || x > 450 && y < 90;
            (0..raster.px.len())
                .filter(|i| hud(i % raster.w, i / raster.w))
                .map(|i| raster.px[i])
                .collect::<Vec<_>>()
        };
        // The slow gaze of a turn creeps for over 3 s, and the eye glow in the strip creeps with it.
        let held = frame(240);
        assert!(held.iter().any(|px| px[1] > 150.0), "{scene:?} is drawn");
        for _ in 0..8 {
            assert!(frame(13) == held, "{scene:?} moves while it is held");
        }
    }
}

/// The big number takes its time to arrive, from any scene and on every press, and still flies to the
/// corner when a set speed rests there.
#[test]
fn big_number_pops_in_and_flies_to_the_corner_or_fades_without_one() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    for action in [
        "speed_up",
        "cam_slow",
        "cam_slow",
        "bump_slow",
        "speed_down",
    ] {
        player.press(action);
        let mut ages = Vec::new();
        for _ in 0..10 {
            player.draw(0.05, &mut null);
            ages.push(player.face.player.rig.number_age);
        }
        let entering = ages.iter().filter(|a| (0.01..0.24).contains(*a)).count();
        assert!(ages[0] <= 0.02, "{action} starts from the eyes: {ages:?}");
        assert!(entering >= 4, "{action}: {ages:?}");
    }

    // Lit box of the number: (left, right, top, bottom, brightest).
    let lit = |rig: &Rig| {
        let mut raster = Raster::new(W as usize, H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, rig, &DAY, 0.0, None)
            .expect("paint");
        let mut found = (W as usize, 0, H as usize, 0, 0.0_f32);
        for (i, px) in raster.px.iter().enumerate() {
            let (x, y) = (i % raster.w, i / raster.w);
            // below the top icon
            if y > 52 && px[1] > 20.0 {
                found = (
                    found.0.min(x),
                    found.1.max(x),
                    found.2.min(y),
                    found.3.max(y),
                    found.4.max(px[1]),
                );
            }
        }
        found
    };
    let number = |corner| {
        let signals = Signals {
            v_cruise: 80.0,
            ..driving()
        };
        Output {
            overlays: Overlays {
                corner,
                ..Overlays::default()
            },
            speed_dir: 1,
            variety: 0,
            ..frame(Scene::Speedup, signals, 1.0)
        }
    };
    for (corner, lands) in [
        (Corner::Speed { slowing: false }, true),
        (Corner::None, false),
    ] {
        let mut rig = Rig::new();
        rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
        let up = targets(&number(corner), &DAY);
        for _ in 0..60 {
            rig.update(DT, 0.0, up);
        }
        let held = lit(&rig);
        let mut calm = number(corner);
        calm.scene = Scene::Cruise;
        let calm = targets(&calm, &DAY);
        let mut far = held;
        while rig.v(F::Nm) > 0.3 {
            rig.update(DT, 0.0, calm);
            assert_eq!(rig.number_age, 0.0);
            if rig.v(F::Nm) > 0.45 {
                // measure the number without the sparkle around it
                rig.confirm_time = 9.0;
                far = lit(&rig);
            }
        }
        if lands {
            assert!(far.0 + 60 < held.0, "{far:?} flies left from {held:?}");
        } else {
            assert!(
                far.0 >= held.0 && far.1 <= held.1,
                "{far:?} stays in {held:?}"
            );
            assert!(far.1 - far.0 < held.1 - held.0 && far.4 < held.4);
        }
        // A warning takes the face from the number on its first frame.
        rig.update(DT, 0.0, up);
        rig.update(DT, 0.0, shown(Scene::Fcw, driving(), 0.0));
        assert_eq!((rig.number_age, rig.v(F::Nm)), (0.0, 0.0));
    }
}

#[test]
fn icon_pops_in_and_leaves_in_its_own_direction_unless_a_warning_takes_over() {
    let left = Signals {
        vturn_speed: -60,
        ..driving()
    };
    let mut rig = Rig::new();
    let calm = shown(Scene::Cruise, driving(), 0.0);
    rig.update(0.0, 0.0, calm);
    let curve = shown(Scene::Curve, left, 0.0);
    rig.update(DT, 0.0, curve);
    assert_eq!(rig.cues.icon.key, Some(Icon::Curve { left: true }));
    let pose = |rig: &Rig| rig.cues.icon.icon();
    assert_eq!(
        (pose(&rig).sx, pose(&rig).sy, pose(&rig).opacity),
        (0.0, 0.0, 0.0)
    );
    let mut peak = 0.0_f32;
    for _ in 0..(ICON_IN / DT).ceil() as usize + 1 {
        rig.update(DT, 0.0, curve);
        let p = pose(&rig);
        assert_eq!(p.sx, p.sy);
        peak = peak.max(p.sx);
    }
    assert!((peak - 1.12).abs() < 0.01, "{peak}");
    let held = pose(&rig);
    assert_eq!((held.sx, held.sy, held.opacity), (1.0, 1.0, 1.0));

    // The observation ended: the prop is gone at once, the picture squashes wide and tucks in.
    rig.update(DT, 0.0, calm);
    assert_eq!(rig.prop(p::I_CURVE), 0.0);
    assert_eq!((pose(&rig).sx, pose(&rig).sy), (1.0, 1.0));
    let mut leaving = vec![pose(&rig)];
    for _ in 0..(ICON_EXIT / DT).ceil() as usize + 1 {
        rig.update(DT, 0.0, calm);
        if rig.cues.icon.key.is_none() {
            break;
        }
        assert_eq!(rig.cues.icon.key, Some(Icon::Curve { left: true }));
        leaving.push(pose(&rig));
    }
    assert_eq!(rig.cues.icon.key, None);
    // Phase 1 (0..ICON_SQUASH): horizontal squash (sx -> 1.20, sy -> 0.82).
    let squash_idx = (ICON_SQUASH / DT).round() as usize;
    let peak_sx = leaving[..=squash_idx]
        .iter()
        .map(|f| f.sx)
        .fold(0.0, f32::max);
    let min_sy = leaving[..=squash_idx]
        .iter()
        .map(|f| f.sy)
        .fold(f32::MAX, f32::min);
    assert!((1.15..=1.201).contains(&peak_sx), "{leaving:?}");
    assert!((0.819..=0.86).contains(&min_sy), "{leaving:?}");
    // Phase 2 (ICON_SQUASH..ICON_EXIT): vertical stretch rebound (sy > sx) while tucking to 0.
    let tail = &leaving[squash_idx + 1..];
    assert!(tail.iter().any(|f| f.sy > f.sx * 1.2), "{leaving:?}");
    assert!(
        tail.windows(2).all(|f| f[1].sx < f[0].sx),
        "sx shrinks monotonically after squash: {leaving:?}"
    );
    let last = tail.last().expect("tail");
    assert!(last.sx < 0.2 && last.sy < 0.3, "{leaving:?}");

    // A warning clears a leaving icon immediately.
    rig.update(DT, 0.0, curve);
    for _ in 0..squash_idx {
        rig.update(DT, 0.0, calm);
    }
    assert!(rig.cues.icon.leaving);
    rig.update(DT, 0.0, shown(Scene::Fcw, driving(), 0.0));
    assert_eq!(rig.cues.icon.key, None);
    rig.update(DT, 0.0, calm);

    rig.update(DT, 0.0, curve);
    rig.update(DT, 0.0, shown(Scene::Fcw, driving(), 0.0));
    assert_eq!(rig.cues.icon.key, None, "nothing lingers under a warning");
}

#[test]
fn warning_captions_are_steady_after_a_quick_pop_and_the_driving_time_fades_both_ways() {
    let warn = Signals {
        dm_level: 2,
        ..driving()
    };
    let mut rig = Rig::new();
    rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
    let caption = |rig: &Rig, t: f32| {
        let mut raster = Raster::new(W as usize, H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, rig, &DAY, t, None)
            .expect("paint");
        let rows = 198..H as usize;
        rows.flat_map(|y| (90..446).map(move |x| (x, y)))
            .map(|(x, y)| raster.px[y * raster.w + x])
            .collect::<Vec<_>>()
    };
    rig.update(DT, 0.0, shown(Scene::Distracted, warn, 0.0));
    let light = |px: &[[f32; 4]]| px.iter().map(|c| c[0] + c[1] + c[2]).sum::<f32>();
    assert!(
        light(&caption(&rig, 0.0)) > 0.0,
        "readable on its first frame"
    );
    for _ in 0..10 {
        rig.update(DT, 0.0, shown(Scene::Distracted, warn, 0.0));
    }
    assert!(rig.cues.notice.age > 0.15);
    let held = caption(&rig, 0.3);
    for t in [0.7, 1.1, 2.9] {
        assert!(caption(&rig, t) == held, "a warning must not float");
    }

    let drive = |t: f32| {
        let out = Output {
            overlays: Overlays {
                drive_break_mins: 90,
                ..Overlays::default()
            },
            ..frame(Scene::DriveBreak, driving(), t)
        };
        let mut rig = Rig::new();
        rig.update(0.0, t, targets(&out, &DAY));
        assert!(matches!(
            rig.targets.caption_motion,
            Some(CaptionMotion::DriveTime { .. })
        ));
        light(&caption(&rig, t))
    };
    let full = drive(1.5);
    assert_eq!(drive(0.0), 0.0);
    assert!(drive(0.1) < full * 0.7);
    assert!(drive(3.25) < full * 0.7);
    assert!(drive(3.395) < full * 0.05);
}

#[test]
fn limit_sign_rolls_between_speeds_and_is_gone_after_its_exit_or_at_once_under_a_warning() {
    let sign = |limit| {
        shown(
            Scene::Limit,
            Signals {
                road_limit: limit,
                ..driving()
            },
            1.0,
        )
    };
    let mut rig = Rig::new();
    rig.update(0.0, 0.0, shown(Scene::Cruise, driving(), 0.0));
    rig.update(DT, 0.0, sign(60));
    assert_eq!(
        (rig.cues.sign.key, rig.cues.sign.previous),
        (Some(60), None)
    );
    let texts = |rig: &Rig| {
        let mut raster = Raster::new(W as usize, H as usize);
        raster.font_trace = Some(Vec::new());
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, rig, &DAY, 0.0, None)
            .expect("paint");
        let trace = raster.font_trace.take().expect("trace");
        trace
            .into_iter()
            .filter(|(_, font)| *font == Font::PretendardRaw)
            .map(|(text, _)| text)
            .collect::<Vec<_>>()
    };
    rig.update(DT, 0.0, sign(80));
    for _ in 0..6 {
        rig.update(DT, 0.0, sign(80));
    }
    assert_eq!(texts(&rig), ["60", "80"], "both roll past each other");
    for _ in 0..30 {
        rig.update(DT, 0.0, sign(80));
    }
    assert_eq!(texts(&rig), ["80"]);
    let calm = shown(Scene::Cruise, driving(), 0.0);
    rig.update(DT, 0.0, calm);
    assert_eq!(texts(&rig), ["80"], "it leaves with its own number");
    for _ in 0..(SIGN_EXIT / DT).ceil() as usize {
        rig.update(DT, 0.0, calm);
    }
    assert_eq!(rig.cues.sign.key, None);
    assert!(texts(&rig).is_empty());

    rig.update(DT, 0.0, sign(80));
    for leaving in [false, true] {
        if leaving {
            rig.update(DT, 0.0, calm);
        }
        let mut warned = rig.cues;
        warned.step(&shown(Scene::Fcw, driving(), 0.0), DT, false);
        assert_eq!(warned.sign.key, None, "nothing lingers under a warning");
    }
}

fn greeting(kind: GreetingKind, t: f32) -> Output {
    Output {
        overlays: Overlays {
            greeting: kind,
            ..Overlays::default()
        },
        ..frame(Scene::Greeting, Signals::default(), t)
    }
}

/// Summed colour of the top-right corner.
fn corner(tg: Targets, t: f32) -> [f32; 3] {
    let mut rig = Rig::new();
    rig.update(0.0, t, tg);
    let mut raster = Raster::new(W as usize, H as usize);
    let mut pen = Pen {
        draw: &mut *raster,
        ox: 0.0,
        oy: 0.0,
        s: 1.0,
        calls: 0,
    };
    Painter::new()
        .paint(&mut pen, &rig, &DAY, t, None)
        .expect("paint");
    let mut sum = [0.0; 3];
    for y in 0..96 {
        for x in 440..W as usize {
            for (total, v) in sum.iter_mut().zip(raster.px[y * raster.w + x]) {
                *total += v;
            }
        }
    }
    sum
}

#[test]
fn each_greeting_shows_its_own_moving_picture_top_right() {
    let mut seen = Vec::new();
    for kind in [
        GreetingKind::Morning,
        GreetingKind::Noon,
        GreetingKind::Evening,
        GreetingKind::Night,
    ] {
        let at = |t: f32| corner(targets(&greeting(kind, t), &DAY), t);
        let end = kind.duration() as f32;
        let full = at(1.2);
        let light = |c: [f32; 3]| c.iter().sum::<f32>();
        assert!(light(full) > 30_000.0, "{kind:?} {full:?}");
        assert!(at(1.2) != at(1.6), "{kind:?} moves");
        assert_eq!(light(at(0.0)), 0.0);
        let fading = light(at(end - 0.15));
        assert!(fading > 0.0 && fading < light(full) * 0.6, "{kind:?}");
        assert!(light(at(end - 0.005)) < light(full) * 0.02);
        // Gold in the evening, silver-blue at night.
        match kind {
            GreetingKind::Evening => assert!(full[0] > full[2] * 1.5),
            GreetingKind::Night => assert!(full[2] > full[0]),
            _ => {}
        }
        // Whatever cuts the greeting short takes the picture with it.
        for scene in [Scene::Fcw, Scene::Cruise, Scene::GearR] {
            assert!(shown(scene, driving(), 0.0).greeting.is_none());
        }
        assert!(!seen.contains(&full.map(f32::to_bits)));
        seen.push(full.map(f32::to_bits));
    }
}

#[test]
fn the_limit_sign_wins_the_corner_over_the_greeting_picture() {
    let mut both = targets(&greeting(GreetingKind::Noon, 1.2), &DAY);
    both.props[p::LIMIT] = 1.0;
    both.limit = 50;
    let mut alone = both;
    alone.greeting = None;
    assert_eq!(corner(both, 1.2), corner(alone, 1.2));
}

#[test]
fn wifi_searches_only_when_the_device_is_offline() {
    use openpilot_cereal::log_capnp::device_state::{NetworkStrength as S, NetworkType as N};
    for (kind, strength, want) in [
        (Some(N::Wifi), Some(S::Good), Wifi::Linked),
        (Some(N::Wifi), Some(S::Poor), Wifi::Weak),
        (Some(N::Wifi), None, Wifi::Linked),
        (Some(N::None), Some(S::Unknown), Wifi::Searching),
        (Some(N::Ethernet), Some(S::Great), Wifi::Hidden),
        (None, None, Wifi::Hidden),
    ] {
        assert_eq!(read_wifi(kind, strength), want);
    }
}

#[test]
fn wifi_lights_up_outwards_and_searches_in_soft_red() {
    let tg = |wifi| {
        let out = Output {
            overlays: Overlays {
                wifi,
                ..Overlays::default()
            },
            ..frame(Scene::Cruise, driving(), 0.0)
        };
        targets(&out, &DAY)
    };
    // Dot, inner arc and outer arc, straight above each other.
    let pixels = |rig: &Rig| {
        let mut raster = Raster::new(W as usize, H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, rig, &DAY, 0.0, None)
            .expect("paint");
        [226, 218, 211].map(|y| raster.px[y * raster.w + 509])
    };
    let levels = |rig: &Rig| pixels(rig).map(|px| px[1]);
    let mut rig = Rig::new();
    rig.update(0.0, 0.0, tg(Wifi::Hidden));
    assert_eq!(levels(&rig), [0.0; 3]);
    rig.update(DT, 0.0, tg(Wifi::Linked));
    for _ in 0..9 {
        rig.update(DT, 0.0, tg(Wifi::Linked));
    }
    let [dot, inner, outer] = levels(&rig);
    assert!(dot > inner && inner > outer, "{dot} {inner} {outer}");
    for _ in 0..60 {
        rig.update(DT, 0.0, tg(Wifi::Linked));
    }
    assert!(levels(&rig).iter().all(|v| *v > 180.0));
    rig.update(DT, 0.0, tg(Wifi::Weak));
    assert!(levels(&rig)[2] < 150.0 && levels(&rig)[0] > 180.0);
    assert!(
        rig.cues.wifi.age > 1.0,
        "a weaker signal does not restart it"
    );

    let mut low = f32::MAX;
    let mut high = 0.0_f32;
    for i in 0..200 {
        rig.update(DT, 0.0, tg(Wifi::Searching));
        if i > 40 {
            let [v, green, blue, _] = pixels(&rig)[1];
            assert!(v > 2.0 * green && v > 2.0 * blue, "{v} {green} {blue}");
            (low, high) = (low.min(v), high.max(v));
        }
    }
    assert!(
        low > 50.0 && high < 180.0 && high > low * 1.5,
        "{low} {high}"
    );
}

#[test]
fn every_demo_plays_moves_and_returns_to_the_calm_face() {
    let mut player = Player::new();
    let mut raster = Raster::new(W as usize, H as usize);
    for action in DEMOS {
        player.press(action);
        raster.px.fill([0.0, 0.0, 0.0, 1.0]);
        player.draw(0.05, &mut raster);
        let first = raster.px.clone();
        let mut moved = false;
        for _ in 0..8 {
            player.draw(0.2, &mut raster);
            moved |= raster.px != first;
            if moved {
                break;
            }
        }
        assert!(moved, "{action}");
        for _ in 0..((demo_secs(action) + 2.0) * 10.0) as usize {
            player.draw(0.1, &mut Host::over(Null));
        }
        let scene = player.face.output.expect("output").scene;
        assert!(matches!(scene, Scene::Cruise | Scene::Ready), "{action}");
        let cues = player.face.player.rig.cues;
        assert!(
            cues.icon.key.is_none() && cues.sign.key.is_none(),
            "{action}"
        );
    }
}

fn demo_secs(action: &str) -> f64 {
    DemoAction::parse(action)
        .expect("demo id")
        .duration(SeatGazeVariant::Smile)
}

/// Count only frames displayed during playback, never the idle face after the timer.
#[test]
fn every_scene_is_reached_by_an_offroad_demo() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    let mut seen = std::collections::HashSet::new();
    for action in DEMOS {
        player.press(action);
        for _ in 0..(demo_secs(action) * 20.0) as usize - 1 {
            player.draw(0.05, &mut null);
            seen.insert(player.face.output.expect("frame").scene);
        }
    }
    let missing: Vec<_> = Scene::ALL
        .into_iter()
        .filter(|s| !seen.contains(s))
        .collect();
    // No signal starts `GapBand` yet, so it has no demo. Drop it here once it gets one.
    assert_eq!(missing, [Scene::ParkClear, Scene::GapBand], "scenes without an offroad demo");
}

#[test]
fn hard_brake_demo_breathes_out_after_the_braking() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    player.press("hard_brake");
    let mut scenes = Vec::new();
    for _ in 0..(demo_secs("hard_brake") * 20.0) as usize - 1 {
        player.draw(0.05, &mut null);
        let out = player.face.output.expect("frame");
        if out.scene == Scene::HardBrake {
            assert!(out.signals.lead);
        }
        if scenes.last() != Some(&out.scene) {
            scenes.push(out.scene);
        }
    }
    let order: Vec<_> = scenes
        .into_iter()
        .filter(|s| matches!(s, Scene::HardBrake | Scene::BrakeRelief))
        .collect();
    assert_eq!(order, [Scene::HardBrake, Scene::BrakeRelief]);
}

#[test]
fn starting_a_drive_or_blocking_demos_interrupts_every_button_immediately() {
    let mut player = Player::new();
    for action in DEMOS {
        for started in [true, false] {
            player.press(action);
            player.draw(0.05, &mut Host::over(Null));
            // Even before the next 100 ms file poll.
            player
                .face
                .sync_background(player.now, started, !started, 0.0, false);
            assert!(!player.face.demo_active(), "{action}");
            assert!(player.face.output.is_none(), "{action}");
        }
    }
}

/// The pixels a button leaves on the screen, from the command file to the painter: the `?` beside the
/// watched eye on every third press, at once, and the bead of sweat with cars on both sides.
#[test]
fn blind_spot_demos_draw_the_question_mark_and_the_sweat() {
    let lit = |raster: &Raster, xs: std::ops::Range<usize>| {
        (50..190)
            .flat_map(|y| xs.clone().map(move |x| (x, y)))
            .filter(|(x, y)| raster.px[y * raster.w + x][1] > 120.0)
            .count()
    };
    let mut player = Player::new();
    let mut raster = Raster::new(W as usize, H as usize);
    let mut played = |action: &str, secs: f64, beside: std::ops::Range<usize>| {
        player.press(action);
        for _ in 0..(secs * 20.0) as usize {
            raster.px.fill([0.0, 0.0, 0.0, 1.0]);
            player.draw(0.05, &mut raster);
        }
        lit(&raster, beside)
    };
    for (action, beside) in [("bsd_left", 55..100), ("bsd_right", 436..481)] {
        let presses = [(); 3].map(|()| played(action, 0.8, beside.clone()));
        assert!(
            presses[..2] == [0, 0] && presses[2] > 100,
            "{action}: {presses:?}"
        );
        for _ in 0..2 {
            played(action, 0.1, beside.clone());
        }
        let end = played(action, demo_secs(action) - 0.1, beside);
        assert!(end > 100, "{action} keeps it to the end: {end}");
    }
    let sweat = [0.5, 3.0].map(|secs| played("bsd_both", secs, 378..408));
    assert!(sweat[0] == 0 && sweat[1] > 100, "{sweat:?}");
}

#[test]
fn stop_demos_use_real_standstill_doze_and_distinct_wake_edges() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    let mut advance = |player: &mut Player, frames| {
        for _ in 0..frames {
            player.draw(0.05, &mut null);
        }
        (player.face.output.unwrap(), player.face.player.rig.targets)
    };
    player.press("drive_stop");
    assert!(!advance(&mut player, 6).0.signals.standstill);
    let (stop, tg) = advance(&mut player, 9);
    assert_eq!(stop.scene, Scene::Stop);
    assert!(stop.signals.standstill && stop.signals.v_ego == 0.0 && tg.resting);
    player.press("stop_engage");
    for (frames, scene, enabled) in [
        (6, Scene::Stop, false),
        (12, Scene::Engage, true),
        (40, Scene::Stop, true),
    ] {
        let (out, _) = advance(&mut player, frames);
        assert!(out.signals.standstill && out.signals.v_ego == 0.0);
        assert_eq!(
            (out.scene, out.signals.enabled, out.overlays.eye_on),
            (scene, enabled, enabled)
        );
    }
    player.press("stop_doze");
    assert!(advance(&mut player, 5).1.sleep.is_none());
    assert!(advance(&mut player, 12).1.sleep.unwrap().closure > 0.8);
    let (out, tg) = advance(&mut player, 290);
    assert_eq!(out.scene, Scene::Stop);
    assert!(tg.zzz_age.is_some() && tg.sleep.unwrap().closure == 1.0);

    for action in ["touch_wake", "doze_go", "go"] {
        player.press(action);
        let (stop, tg) = advance(&mut player, 35);
        assert_eq!(stop.scene, Scene::Stop);
        assert_eq!(tg.zzz_age.is_some(), action != "go");
        let (out, tg) = advance(&mut player, 10);
        if action == "touch_wake" {
            assert_eq!(out.scene, Scene::TouchWake);
            assert!(out.signals.standstill && tg.wake_pops.is_some() && tg.zzz_age.is_none());
            let (out, tg) = advance(&mut player, 46);
            assert_eq!(out.scene, Scene::Stop);
            assert!(out.overlays.stopped_secs < 1.0 && tg.sleep.is_none());
        } else {
            assert_eq!(out.scene, Scene::Go);
            assert!(!out.signals.standstill && out.signals.v_ego > 0.0);
            assert_eq!(out.overlays.from_rest, action == "doze_go");
            assert_eq!(tg.wake_age.is_some(), action == "doze_go");
            assert_eq!(tg.props[p::EXCL] > 0.0, action == "doze_go");
            let (_, tg) = advance(&mut player, 12);
            assert!(tg.wake_age.is_none() && tg.sleep.is_none());
        }
    }
}

#[test]
fn vision_gauge_demo_fills_warns_and_recovers_before_the_demo_ends() {
    let mut player = Player::new();
    player.press("dm_gauge_drop");
    let mut advance = |frames| {
        for _ in 0..frames {
            player.draw(0.05, &mut Host::over(Null));
        }
        player.face.player.rig.targets
    };
    let initial = advance(15);
    assert!(initial.dm_n > 0.0 && initial.dm_n < 6.0 && initial.dm_m == 0.0);
    let amber = advance(25);
    assert!(amber.dm_orange.is_some_and(|n| n > 0.0 && n < 6.0));
    assert_eq!(amber.dm_col, DAY.amber);
    let red = advance(20);
    assert_eq!((red.dm_col, red.caption.as_str()), (DAY.bad, "전방 주시"));
    let recovery = advance(40);
    assert!(recovery.dm_m == 0.0 && recovery.dm_n > 0.0 && recovery.dm_n < 6.0);
    assert_eq!(advance(12).props[p::DMG], 0.0);
}

#[test]
fn tunnel_demos_fade_the_moving_ceiling_lamps_in_and_out() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    for (action, exit_scene) in [
        ("tunnel_day_in", None),
        ("tunnel_night_in", None),
        ("tunnel_day_out", Some(Scene::TunnelExit)),
        ("tunnel_night_out", Some(Scene::TunnelExit)),
    ] {
        // Each one starts from the calm face with the lamps off.
        player.face.stop_demo();
        player.press(action);
        let mut frames = Vec::new();
        for _ in 0..((demo_secs(action) + 1.5) / 0.05) as usize {
            player.draw(0.05, &mut null);
            let out = player.face.output.expect("frame");
            let lamps = player.face.player.rig.cabin_tunnel.frame();
            frames.push((out.scene, out.overlays.in_tunnel, lamps));
        }
        assert!(frames[0].2.k < 0.05, "{action} fades in");
        let full = frames.iter().filter(|f| f.2.k > 0.99).count();
        let want = if exit_scene.is_some() { 12 } else { 60 };
        assert!(full >= want, "{action}: {full} frames at full light");
        assert!(frames.last().expect("frames").2.k < 0.003, "{action}");
        for pair in frames.windows(2) {
            let ((_, inside, a), (_, _, b)) = (pair[0], pair[1]);
            assert!(
                !inside || b.k >= a.k || !pair[1].1,
                "{action} only rises inside"
            );
            if a.k > 0.003 && b.k > 0.003 {
                assert_ne!(a.lamp_frac, b.lamp_frac, "{action}: lamps stand still");
            }
        }
        let first = frames[0].0;
        if let Some(scene) = exit_scene {
            assert_eq!(first, Scene::Cruise, "{action}");
            let at = frames.iter().position(|f| f.0 == scene).expect("exit");
            assert!((48..=51).contains(&at), "{action} exits at frame {at}");
            assert!(!frames[at].1 && frames[at].2.k > 0.9, "{action}");
            assert!(frames[at + 17].2.k < 0.003, "{action} is dark after 0.8 s");
        } else {
            assert_eq!(first, Scene::TunnelEntry, "{action}");
        }
    }
}

#[test]
fn arrival_demos_play_their_own_mood_and_caption() {
    use openpilot_mici_face::mood::DriveMood;
    let mut player = Player::new();
    let mut raster = Raster::new(W as usize, H as usize);
    let mut captions: Vec<Vec<[f32; 4]>> = Vec::new();
    for (action, mood, caption) in [
        ("arrive_calm", DriveMood::Calm, "편안하게 도착했어요"),
        ("arrive_normal", DriveMood::Normal, "도착했어요"),
        ("arrive_live", DriveMood::Live, "신나게 달려왔어요"),
        ("arrive_rough", DriveMood::Rough, "휴, 무사히 도착했어요"),
    ] {
        assert_eq!(mood.caption(), caption);
        player.press(action);
        for i in 1..(demo_secs(action) * 20.0) as usize {
            raster.px.fill([0.0, 0.0, 0.0, 1.0]);
            let tg = player.draw(0.05, &mut raster);
            let out = player.face.output.expect("frame");
            assert_eq!(out.scene, Scene::Greeting, "{action}");
            assert_eq!(out.overlays.greeting, GreetingKind::Arrival, "{action}");
            assert_eq!(tg.arrival_mood, mood, "{action}");
            // The caption row, before the pin lands and while the smile is held.
            let row = &raster.px[200 * raster.w..232 * raster.w];
            let lit = row.iter().filter(|px| px[1] > 100.0).count();
            if i == 4 {
                assert_eq!(lit, 0, "{action} has no caption yet");
            } else if i == 66 {
                assert!(lit > 200, "{action}: {lit} caption pixels");
                assert!(
                    !captions.iter().any(|c| c == row),
                    "{action} has its own caption"
                );
                captions.push(row.to_vec());
            }
        }
    }
}

#[test]
fn set_speed_demo_returns_the_pair_to_one_number_and_pops_once() {
    let mut player = Player::new();
    player.press("setspeed_return");
    let mut peak = 0.0_f32;
    let mut split = false;
    for _ in 0..285 {
        player.draw(f64::from(DT), &mut Host::over(Null));
        let pair = player.face.player.rig.pair;
        split |= pair.limit == 60 && pair.split.x > 0.95;
        peak = peak.max(pair.pop);
    }
    let pair = player.face.player.rig.pair;
    assert!(split && peak > 0.98, "split {split} peak {peak}");
    assert!(pair.has_set && pair.split.x < 0.01 && pair.pop == 0.0);
}

#[test]
fn hud_demos_show_what_their_buttons_say() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    let mut at = |action: &str, secs: f64| {
        player.press(action);
        let mut last = Targets::default();
        for _ in 0..(secs / 0.05).round() as usize {
            last = player.draw(0.05, &mut null);
        }
        let face = &player.face;
        (last, face.player.rig.cues, face.output.expect("output"))
    };
    for (action, icon, limit) in [
        ("cam_slow", Icon::Camera, Some(80)),
        ("bump_slow", Icon::Bump, None),
        ("school_slow", Icon::School, Some(30)),
        ("curve_slow", Icon::Curve { left: true }, None),
    ] {
        let (tg, cues, _) = at(action, 1.0);
        assert_eq!(
            (cues.icon.key, cues.sign.key),
            (Some(icon), limit),
            "{action}"
        );
        assert_eq!(tg.props[p::SPD], 1.0);
    }
    // The speed stays with the car until the limit makes it brake; then both numbers show it.
    for (secs, limit, speed) in [(1.0, 60, 80), (2.5, 80, 80), (4.5, 50, 50)] {
        let (tg, cues, _) = at("limit_change", secs);
        assert_eq!((cues.sign.key, tg.val), (Some(limit), speed));
        assert_eq!(tg.props[p::SPD], 1.0);
        assert_eq!(tg.face[F::Nm as usize] > 0.0, limit == 50);
        assert_eq!(cues.icon.key, (limit == 50).then_some(Icon::Down));
    }
    for (action, speeds, icon, dir) in [
        ("speed_up", [88, 89, 90, 91], Icon::Up, 1),
        ("speed_down", [91, 90, 89, 88], Icon::Down, -1),
    ] {
        for (secs, speed) in [0.45, 1.05, 1.65, 2.8].into_iter().zip(speeds) {
            let (tg, cues, out) = at(action, secs);
            assert_eq!((out.scene, out.speed_dir), (Scene::Speedup, dir));
            assert_eq!(
                (tg.val, cues.icon.key),
                (speed, Some(icon)),
                "{action} {secs}"
            );
            assert_eq!(tg.face[F::Nm as usize], 1.0, "the number has the face");
        }
        let (tg, cues, out) = at(action, 4.0);
        assert_eq!(
            (out.scene, tg.val, cues.icon.key),
            (Scene::Cruise, speeds[3], None)
        );
        assert!(tg.props[p::SPD] == 1.0 && tg.face[F::Nm as usize] == 0.0);
    }
    for (action, switch, before, after) in [
        ("engage", Scene::Engage, Scene::Ready, Scene::Cruise),
        ("disengage", Scene::Disengage, Scene::Cruise, Scene::Ready),
    ] {
        for (secs, scene) in [(0.4, before), (1.2, switch), (2.9, after), (6.0, after)] {
            let (tg, _, out) = at(action, secs);
            let lit = if scene == switch { after } else { scene } == Scene::Cruise;
            assert_eq!(out.scene, scene, "{action} {secs}");
            let eye = if lit { DAY.eye_on } else { DAY.eye };
            assert_eq!(tg.colors[EYE], eye, "{action} {secs}");
        }
    }
    assert!(at("bump_jolt", 0.5).0.jolt == JoltPose::default());
    assert!(at("bump_jolt", 0.85).0.jolt.y < -5.0, "the front wheels");
    assert!(at("bump_jolt", 1.2).0.jolt.tilt < -0.01, "the rear wheels");
    let (tg, cues, out) = at("bump_jolt", 1.0);
    assert_eq!((out.scene, cues.icon.key), (Scene::Bump, Some(Icon::Bump)));
    assert_eq!(
        tg.face[F::Nm as usize],
        0.0,
        "the eyes bounce, not a number"
    );
    assert!(at("bump_jolt", 1.9).0.jolt == JoltPose::default());
    for (action, side) in [("lane_left", -1), ("lane_right", 1)] {
        assert_eq!(at(action, 1.0).0.chev_side, side);
    }
    assert_eq!(at("pass_look", 1.0).2.pass.map(|p| p.dir), Some(-1));
    assert_eq!(at("pass_look", 3.4).2.pass.map(|p| p.dir), Some(1));
    assert_eq!(at("bsd_left", 1.0).0.bsd, (true, false));
    assert_eq!(at("bsd_right", 1.0).0.bsd, (false, true));
    // Presses 1 and 2 were the two above; every press shows the next look from its first frame.
    for (n, action, side) in [
        (2, "bsd_left", -1.0),
        (0, "bsd_left", -1.0),
        (1, "bsd_left", -1.0),
        (2, "bsd_right", 1.0),
        (0, "bsd_both", 0.0),
        (0, "bsd_right", 1.0),
    ] {
        let tg = at(action, 0.05).0;
        let (lid, slide) = (tg.face[F::LidT as usize], tg.face[F::Sx as usize]);
        let got = (lid, slide, tg.bsd_mood.question);
        let want = match (side == 0.0, n) {
            (true, _) => (0.0, 0.0, false),
            (_, 0) => (0.3, 0.0, false),
            (_, 1) => (0.0, 20.0 * side, false),
            _ => (0.0, 24.0 * side, true),
        };
        assert_eq!(got, want, "{action} {n}");
    }
    let both = at("bsd_both", 3.0).0;
    assert!(both.bsd == (true, true) && both.bsd_mood.drop);
    assert!(at("lead_close", 1.0).0.props[p::I_LEAD] > 0.0);
    assert_eq!(at("hands_warn", 3.0).0.yoke_level, 2);
    assert_eq!(at("eyes_warn", 4.0).0.caption.as_str(), "전방 주시");
    let (reverse, ..) = at("reverse_r", 1.0);
    assert!(reverse.gear == b'R' && reverse.props[p::HZ] > 0.0);
    for action in ["drive_yawn", "drive_cheer"] {
        assert_eq!(at(action, 1.0).0.caption.as_str(), "1시간 주행 중");
    }
    assert_eq!(at("wifi_on", 0.6).0.wifi, Wifi::Searching);
    assert_eq!(at("wifi_on", 2.0).0.wifi, Wifi::Linked);
    assert_eq!(at("wifi_search", 2.0).0.wifi, Wifi::Searching);
    assert_eq!(at("egpu_on", 1.0).1.badge.key, Some(Badge::Loading));
    assert_eq!(at("egpu_on", 3.0).1.badge.key, Some(Badge::Active));
    assert_eq!(at("egpu_off", 1.0).1.badge.key, Some(Badge::Error));
    assert_eq!(at("egpu_off", 4.0).1.badge.key, Some(Badge::Error));
    assert_eq!(at("boot", 1.0).2.scene, Scene::Boot);
    assert_eq!(at("boot", 5.0).2.scene, Scene::Wake);
    let (_, cues, loading) = at("egpu_loading", 2.0);
    assert_eq!(loading.scene, Scene::EgpuLoading);
    assert_eq!(cues.badge.key, Some(Badge::Loading));
    assert_eq!(loading.signals.egpu_progress, Some(40));
    let (park, cues, out) = at("p_egpu", 2.0);
    assert_eq!((out.scene, park.gear), (Scene::PEgpu, b'P'));
    assert_eq!(cues.badge.key, Some(Badge::Loading));
    assert_eq!(at("egpu_fail", 0.6).2.scene, Scene::EgpuLoading);
    let (_, cues, failed) = at("egpu_fail", 2.0);
    assert_eq!(failed.scene, Scene::EgpuFail);
    assert_eq!(cues.badge.key, Some(Badge::Error));
    for action in ["greet_morning", "greet_day", "greet_evening", "greet_night"] {
        assert!(at(action, 1.0).0.greeting.is_some(), "{action}");
    }
    // Pressing the same button again plays the entrance again.
    at("cam_slow", 1.0);
    assert!(at("cam_slow", 0.1).1.icon.age < 0.1);
}

#[allow(unsafe_code)]
pub(super) mod counting {
    use std::{
        alloc::{GlobalAlloc, Layout, System},
        cell::Cell,
    };
    thread_local! {
        pub static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
    }
    struct Counting;
    // SAFETY: every call is passed to the system allocator unchanged.
    unsafe impl GlobalAlloc for Counting {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
            unsafe { System.alloc(layout) }
        }
        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            unsafe { System.dealloc(ptr, layout) }
        }
    }
    #[global_allocator]
    static COUNTING: Counting = Counting;
}

/// Accepts every draw call and keeps nothing, but insists on the winding the device draws: its
/// renderer drops strips that face away, which the software raster does not notice. (It draws
/// vertex-coloured meshes from either side.)
pub(super) struct Null;
fn area(t: &[Point]) -> f32 {
    (t[1].x - t[0].x) * (t[2].y - t[0].y) - (t[2].x - t[0].x) * (t[1].y - t[0].y)
}
struct NullTexture;
impl TextureResource for NullTexture {
    fn id(&self) -> u32 {
        1
    }
    fn dimensions(&self) -> (i32, i32) {
        (64, 64)
    }
}
impl Measure for Null {
    fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
        Point {
            x: text.chars().count() as f32 * size * 0.6,
            y: size,
        }
    }
}
impl Draw for Null {
    fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
        Ok(())
    }
    fn rounded(&mut self, _: canvas::Rect, _: f32, _: u32) -> Result<(), Error> {
        Ok(())
    }
    fn rounded_outline(&mut self, _: canvas::Rect, _: RoundedOutline) -> Result<(), Error> {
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
    fn triangle_strip(&mut self, points: &[Point], _: u32) -> Result<(), Error> {
        let area: f32 = points
            .windows(3)
            .enumerate()
            .map(|(i, t)| if i % 2 == 0 { area(t) } else { -area(t) })
            .sum();
        assert!(area < 0.5, "strip faces away: {area}");
        Ok(())
    }
    fn colored_triangles(&mut self, _: &[Point], _: &[u32]) -> Result<(), Error> {
        Ok(())
    }
    fn upload_pixels(&mut self, _: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
        Ok(Box::new(NullTexture))
    }
    fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
        Ok(())
    }
}

#[test]
fn morning_mug_and_steam_allocate_nothing_from_the_first_frame() {
    check_morning_allocations(&mut Null);
}

fn check_morning_allocations(draw: &mut dyn Draw) {
    let mut rig = Rig::new();
    for i in 1..=30 {
        let t = i as f32 * DT;
        rig.update(DT, t, targets(&greeting(GreetingKind::Morning, t), &DAY));
        let mut pen = Pen {
            draw,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        let before = ALLOCATIONS.get();
        super::super::paint::hud::greeting(&mut pen, &rig, t).expect("coffee");
        assert_eq!(ALLOCATIONS.get() - before, 0);
        assert_eq!(pen.calls, 5);
    }
}

/// Item #823: the face's own life (aperiodic blinks, breath, mood, gestures, squash, follow-through)
/// runs on fixed state. Two minutes of calm driving with a stop and a start, past the first gestures,
/// allocate nothing once the meshes have grown.
#[test]
fn a_long_calm_drive_with_life_allocates_nothing() {
    let mut face = FaceView::new();
    let mut null = Host::over(Null);
    let mut now = 100.0;
    for i in 0..(150.0 / 0.05) as usize {
        let stopped = (1400..1700).contains(&i);
        let s = Signals {
            standstill: stopped,
            v_ego: if stopped { 0.0 } else { 20.0 },
            a_ego: if (1700..1760).contains(&i) { 1.2 } else { 0.0 },
            ..driving()
        };
        now += 0.05;
        let before = ALLOCATIONS.get();
        face.render_signals(s, RECT, now, &mut null).expect("frame");
        let made = ALLOCATIONS.get() - before;
        assert!(i < 200 || made == 0, "frame {i}: {made}");
    }
}

#[test]
fn a_frame_allocates_nothing_and_stays_within_the_draw_budget() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    // One pass uploads the textures and grows the reused mesh buffers.
    for measured in [false, true] {
        for action in DEMOS {
            player.press(action);
            for i in 0..110 {
                let before = ALLOCATIONS.get();
                player.now += 0.05;
                let calls = player
                    .face
                    .render_signals(Signals::default(), RECT, player.now, &mut null)
                    .expect("frame");
                let made = ALLOCATIONS.get() - before;
                assert!(!measured || made == 0, "{action} frame {i}: {made}");
                assert!(calls < 200, "{action} frame {i}: {calls} draw calls");
            }
        }
    }
}

/// Every scene, the crash and fault swirls included, drawn straight from its targets.
#[test]
fn no_scene_allocates_per_frame() {
    let mut painter = Painter::new();
    let mut null = Null;
    let mut swirls = Vec::with_capacity(Scene::ALL.len());
    for measured in [false, true] {
        for (scene, jolting) in Scene::ALL.into_iter().flat_map(|s| [(s, false), (s, true)]) {
            let mut rig = Rig::new();
            let mut swirled = false;
            for i in 0..150 {
                let t = i as f32 * DT;
                let mut out = frame(scene, driving(), t);
                out.overlays.bump_jolt = jolting.then_some(t % JOLT_SECS);
                let before = ALLOCATIONS.get();
                rig.update(DT, t, targets(&out, &DAY));
                let mut pen = Pen {
                    draw: &mut null,
                    ox: 0.0,
                    oy: 0.0,
                    s: 1.0,
                    calls: 0,
                };
                painter.paint(&mut pen, &rig, &DAY, t, None).expect("paint");
                let made = ALLOCATIONS.get() - before;
                assert!(
                    !measured || made == 0,
                    "{scene:?} jolt {jolting} frame {i}: {made}"
                );
                swirled |= rig.v(F::Swirl) > 0.5;
            }
            if measured && swirled {
                swirls.push(scene);
            }
        }
    }
    assert!(swirls.contains(&Scene::Impact) && swirls.contains(&Scene::Fault));
}

#[test]
fn a_warning_does_not_restart_the_active_dot() {
    let tg = |scene| {
        let out = Output {
            overlays: Overlays {
                badge: Badge::Active,
                ..Overlays::default()
            },
            ..frame(scene, driving(), 1.0)
        };
        targets(&out, &DAY)
    };
    let urgent = |scene: &Scene| scene.layer() <= Layer::P1;
    assert_eq!(Scene::ALL.iter().filter(|s| urgent(s)).count(), 14);
    for scene in Scene::ALL.into_iter().filter(urgent) {
        let mut rig = Rig::new();
        for _ in 0..60 {
            rig.update(DT, 1.0, tg(Scene::Cruise));
        }
        assert_eq!(rig.cues.badge.key, Some(Badge::Active));
        for i in 0..30 {
            rig.update(DT, 1.0, tg(scene));
            assert_eq!(
                rig.cues.badge.key,
                Some(Badge::Active),
                "{scene:?} frame {i}"
            );
        }
        rig.update(DT, 1.0, tg(Scene::Cruise));
        assert_eq!(rig.cues.badge.key, Some(Badge::Active), "after {scene:?}");
        assert!(rig.cues.badge.age > 0.56);
    }
}

/// `HUD_NATIVE_DIR=<dir> xvfb-run …`: frames of each new motion through the real renderer.
#[test]
fn hud_native() {
    use openpilot_startup_ui::{config::Config, renderer::Renderer};
    use openpilot_ui_framework::canvas::Canvas;
    use std::path::Path;
    let Ok(dir) = std::env::var("HUD_NATIVE_DIR") else {
        return;
    };
    std::env::set_var("OFFSCREEN", "1");
    let assets = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/selfdrive/assets");
    let config = Config {
        big: false,
        large_viewport: false,
        pc: true,
        scale: 1.,
    };
    let renderer = Renderer::new(config, &assets, false, "ko").expect("renderer");
    let mut canvas = Canvas::new(renderer, &assets);
    canvas.renderer.begin();
    check_morning_allocations(&mut Device::new(&mut canvas, &mut Scratch::default()));
    canvas.renderer.end();
    let only = std::env::var("HUD_NATIVE_ONLY").unwrap_or_default();
    for action in DEMOS
        .iter()
        .filter(|a| only.is_empty() || only.contains(*a))
    {
        let mut player = Player::new();
        player.press(action);
        for i in 0..336 {
            player.now += f64::from(DT);
            canvas.renderer.begin();
            player
                .face
                .render_signals(Signals::default(), RECT, player.now, &mut canvas)
                .expect("frame");
            if i % 6 == 0 {
                canvas.renderer.viewport([0, 0, W as i32, H as i32]);
                let target = player.face.supersample.as_ref().expect("target");
                target.draw(&mut canvas.renderer, RECT).expect("draw");
                let file = format!("{dir}/{action}-{i:03}.png");
                canvas
                    .renderer
                    .screen_screenshot(Path::new(&file))
                    .expect("shot");
            }
            canvas.renderer.end();
        }
    }
}

/// The ones turn over at every change of the speed buttons, the tens at 89 <-> 90.
#[test]
fn speed_demos_roll_the_ones_and_the_tens() {
    let mut player = Player::new();
    let mut null = Host::over(Null);
    for (action, ones, tens) in [
        ("speed_up", [(8, 9), (9, 0), (0, 1)], (8, 9)),
        ("speed_down", [(1, 0), (0, 9), (9, 8)], (9, 8)),
    ] {
        player.press(action);
        let mut rolls = [Vec::new(), Vec::new()];
        let mut cells = None;
        for _ in 0..120 {
            player.draw(1.0 / 60.0, &mut null);
            let digits = player.face.player.rig.digits;
            if let Some(before) = cells.replace(digits.map(|d| d.current)) {
                for place in 0..2 {
                    let digit = digits[place];
                    if digit.current != before[place] {
                        assert_eq!(digit.previous, before[place]);
                        assert!(digit.age < 0.05, "{action}: it rolls from the start");
                        rolls[place].push((
                            digit.previous.expect("old digit"),
                            digit.current.expect("new digit"),
                        ));
                    }
                }
            }
        }
        assert_eq!(rolls, [ones.to_vec(), vec![tens]], "{action}");
    }
}

/// `SHUT_EYE_DIR=<dir>` writes frames of closed and opening eyes and of a leaving icon, for a look by eye.
#[test]
fn shut_eye_frames() {
    let Some(dir) = std::env::var_os("SHUT_EYE_DIR") else {
        return;
    };
    let dir = std::path::Path::new(&dir);
    let save = |name: String, rig: &Rig, t: f32| {
        const S: f32 = 2.0;
        let mut raster = Raster::new((W * S) as usize, (H * S) as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: S,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, rig, &DAY, t, None)
            .expect("paint");
        std::fs::write(dir.join(format!("{name}.png")), raster.png()).expect("png");
    };
    for (scene, times) in [
        (Scene::Sleep, &[3.0][..]),
        (Scene::Wake, &[0.5, 1.0, 1.4, 1.8, 2.3, 2.6, 2.7]),
        (
            Scene::Disengage,
            &[
                1.117, 1.133, 1.15, 1.167, 1.183, 1.2, 1.217, 1.233, 1.25, 1.3, 1.4, 2.5, 2.6, 2.7,
                2.8, 2.85,
            ],
        ),
        (Scene::Boot, &[1.0, 2.0, 2.6]),
        (Scene::DmFound, &[1.0, 1.3]),
    ] {
        let mut rig = Rig::new();
        for i in 0..=180 {
            let t = i as f32 * DT;
            rig.update(DT, t, shown(scene, driving(), t));
            if times.iter().any(|at| (at - t).abs() < DT * 0.5) {
                save(format!("{scene:?}-{t:.2}"), &rig, t);
            }
        }
    }
    for (name, scene) in [("cam", Scene::Cam), ("bump", Scene::Bump)] {
        let mut rig = Rig::new();
        rig.update(0.0, 0.0, shown(scene, driving(), 3.5));
        for i in 0..=16 {
            rig.update(DT, 0.0, shown(Scene::Cruise, driving(), 0.0));
            save(format!("icon-{name}-{i:02}"), &rig, 0.0);
        }
    }
    let mut player = Player::new();
    player.press("park_sleep_wake");
    let mut null = Host::over(Null);
    let mut last = (Scene::Cruise, 0);
    for i in 0..400 {
        player.draw(0.05, &mut null);
        let scene = player.face.output.map_or(Scene::Cruise, |out| out.scene);
        last = if scene == last.0 {
            (scene, last.1 + 1)
        } else {
            (scene, 0)
        };
        if scene == Scene::ParkWake && last.1 < 36 && last.1 % 2 == 0 {
            save(
                format!("park-{i:03}"),
                &player.face.player.rig,
                i as f32 * 0.05,
            );
        }
    }
    for action in [
        "greet_evening",
        "greet_night",
        "tunnel_night_in",
        "disengage",
    ] {
        player.press(action);
        for i in 0..60 {
            player.draw(0.05, &mut null);
            if i % 8 == 4 {
                save(
                    format!("{action}-{i:02}"),
                    &player.face.player.rig,
                    i as f32 * 0.05,
                );
            }
        }
    }
}

#[test]
fn egpu_progress_only_drives_the_ring() {
    for scene in [Scene::EgpuLoading, Scene::PEgpu, Scene::Cruise] {
        for pct in [None, Some(0), Some(64), Some(100), Some(250)] {
            let s = Signals {
                egpu_progress: pct,
                ..driving()
            };
            let tg = targets(&frame(scene, s, 1.0), &DAY);
            assert_eq!(
                tg.gpu_progress,
                f32::from(pct.unwrap_or(0).min(100)) / 100.0
            );
            assert_eq!((tg.props[p::HORIZON], tg.props[p::TXT]), (0.0, 0.0));
            assert_eq!(tg.caption.as_str(), "");
        }
    }
}

#[test]
fn a_rising_egpu_percent_allocates_nothing_per_frame() {
    let mut painter = Painter::new();
    let mut null = Null;
    for measured in [false, true] {
        for scene in [Scene::EgpuLoading, Scene::PEgpu] {
            let mut rig = Rig::new();
            for i in 0..=200u8 {
                let t = f32::from(i) * DT;
                let signals = Signals {
                    egpu_progress: Some(i / 2),
                    ..driving()
                };
                let mut out = frame(scene, signals, t);
                out.overlays.badge = Badge::Loading;
                let before = ALLOCATIONS.get();
                rig.update(DT, t, targets(&out, &DAY));
                let mut pen = Pen {
                    draw: &mut null,
                    ox: 0.0,
                    oy: 0.0,
                    s: 1.0,
                    calls: 0,
                };
                painter.paint(&mut pen, &rig, &DAY, t, None).expect("paint");
                let made = ALLOCATIONS.get() - before;
                assert!(!measured || made == 0, "{scene:?} frame {i}: {made}");
            }
        }
    }
}

/// Blind-spot lines on both edges, the right one opening and closing on its own clock, allocate
/// nothing.
#[test]
fn blind_spot_lines_allocate_nothing() {
    let mut face = FaceView::new();
    let mut null = Host::over(Null);
    let mut now = 100.0;
    for i in 0..400 {
        let s = Signals {
            left_blindspot: true,
            right_blindspot: (100..250).contains(&i),
            left_blinker: (150..300).contains(&i),
            ..driving()
        };
        now += 0.05;
        let before = ALLOCATIONS.get();
        face.render_signals(s, RECT, now, &mut null).expect("frame");
        let made = ALLOCATIONS.get() - before;
        assert!(i < 200 || made == 0, "frame {i}: {made}");
    }
}

#[test]
fn repeat_presses_cycle_each_calm_demo_and_keep_switches_unchanged() {
    use openpilot_mici_face::variation::Variation;
    let mut player = Player::new();
    let mut advance = |action: &str, seconds: f64| {
        player.press(action);
        for _ in 0..(seconds * 20.).round() as usize {
            player.draw(0.05, &mut Host::over(Null));
        }
        (
            player.face.output.expect("demo"),
            player.face.player.rig.targets,
        )
    };
    for pick in Variation::ALL.into_iter().chain([Variation::Current]) {
        for (action, secs, scene) in [
            ("drive_calm", 1.8, Scene::Cruise),
            ("lead", 1.8, Scene::Lead),
            ("drive_stop", 2.5, Scene::Stop),
            ("hold", 1.8, Scene::Hold),
            ("stop_doze", 2.5, Scene::Stop),
            ("go", 2.5, Scene::Go),
            ("greet_morning", 1., Scene::Greeting),
            ("greet_day", 1., Scene::Greeting),
            ("greet_evening", 1., Scene::Greeting),
            ("greet_night", 5., Scene::Ready),
            ("eye_driver", 1., Scene::GazeMatch),
            ("eye_passenger", 1., Scene::GazeMatch),
        ] {
            let (out, pose) = advance(action, secs);
            assert_eq!(out.scene, scene, "{action}");
            assert_eq!(pose.variation, Some(pick), "{action}");
        }
        for (action, key) in [("engage", F::Star), ("disengage", F::Xx)] {
            let (_, pose) = advance(action, 1.3);
            assert_eq!(pose.variation, None);
            assert_eq!(pose.face[key as usize], 1.);
        }
    }
}
