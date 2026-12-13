//! Motion of the HUD graphics, and every offroad demo through the real face pipeline.
use super::{
    super::{
        cue::{pop, Icon, ICON_EXIT},
        demo::{DemoTransition, FaceDemo},
        director::{Badge, GreetingKind, Output, Overlays},
        paint::{Painter, Pen, H, W},
        rig::{Rig, F},
        scene::{Layer, Scene},
        signals::{Signals, Wifi},
        targets::{p, targets, CaptionMotion, Targets, DAY},
        FaceView,
    },
    driving, frame,
    raster::Raster,
};
use counting::ALLOCATIONS;
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, Ring, RoundedOutline, TextDraw, TextureResource},
    geometry::{Point, Rect},
    text::{Font, Measure},
    Error,
};
use std::time::{SystemTime, UNIX_EPOCH};

const DT: f32 = 1.0 / 60.0;
const RECT: Rect = Rect {
    x: 0.0,
    y: 0.0,
    width: W,
    height: H,
};
/// Every demo button (the Carrot Web test checks this list against the server and the page).
const DEMOS: [&str; 49] = [
    "greet_morning",
    "greet_day",
    "greet_evening",
    "greet_night",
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
    "school_slow",
    "curve_slow",
    "limit_change",
    "drive_calm",
    "lane_left",
    "lane_right",
    "pass_look",
    "bsd_left",
    "bsd_right",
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

    fn draw(&mut self, dt: f64, draw: &mut dyn Draw) -> Targets {
        self.now += dt;
        self.face
            .render_signals(Signals::default(), RECT, self.now, draw)
            .expect("frame");
        self.face.rig.targets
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
    assert_eq!(rig.cues.icon.pose(ICON_EXIT), (0.7, 0.0));
    for _ in 0..30 {
        rig.update(DT, 0.0, curve);
    }
    assert_eq!(rig.cues.icon.pose(ICON_EXIT), (1.0, 1.0));

    // The observation ended: the prop is gone at once, the picture fades with its direction.
    rig.update(DT, 0.0, calm);
    assert_eq!(rig.prop(p::I_CURVE), 0.0);
    let mut last = rig.cues.icon.pose(ICON_EXIT);
    for _ in 0..5 {
        rig.update(DT, 0.0, calm);
        assert_eq!(rig.cues.icon.key, Some(Icon::Curve { left: true }));
        let next = rig.cues.icon.pose(ICON_EXIT);
        assert!(next.0 < last.0 && next.1 < last.1);
        last = next;
    }
    for _ in 0..6 {
        rig.update(DT, 0.0, calm);
    }
    assert_eq!(rig.cues.icon.key, None);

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
            draw: &mut raster,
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
fn limit_sign_rolls_between_speeds_and_never_lingers() {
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
            draw: &mut raster,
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
    rig.update(DT, 0.0, shown(Scene::Cruise, driving(), 0.0));
    assert!(texts(&rig).is_empty());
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
        draw: &mut raster,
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
        assert_eq!(Wifi::read(kind, strength), want);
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
            draw: &mut raster,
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
        for _ in 0..70 {
            player.draw(0.1, &mut Null);
        }
        let scene = player.face.output.expect("output").scene;
        assert!(matches!(scene, Scene::Cruise | Scene::Ready), "{action}");
        let cues = player.face.rig.cues;
        assert!(
            cues.icon.key.is_none() && cues.sign.key.is_none(),
            "{action}"
        );
    }
}

#[test]
fn hud_demos_show_what_their_buttons_say() {
    let mut player = Player::new();
    let mut null = Null;
    let mut at = |action: &str, secs: f64| {
        player.press(action);
        let mut last = Targets::default();
        for _ in 0..(secs / 0.05).round() as usize {
            last = player.draw(0.05, &mut null);
        }
        let face = &player.face;
        (last, face.rig.cues, face.output.expect("output"))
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
    for (secs, limit) in [(1.0, 60), (2.5, 80), (4.5, 50)] {
        let (_, cues, _) = at("limit_change", secs);
        assert_eq!(cues.sign.key, Some(limit));
        assert_eq!(cues.icon.key, (limit == 50).then_some(Icon::Down));
    }
    for (action, side) in [("lane_left", -1), ("lane_right", 1)] {
        assert_eq!(at(action, 1.0).0.chev_side, side);
    }
    assert_eq!(at("pass_look", 1.0).2.pass.map(|p| p.dir), Some(-1));
    assert_eq!(at("pass_look", 3.4).2.pass.map(|p| p.dir), Some(1));
    assert_eq!(at("bsd_left", 1.0).0.bsd, (true, false));
    assert_eq!(at("bsd_right", 1.0).0.bsd, (false, true));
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
    assert_eq!(at("egpu_off", 4.0).1.badge.key, Some(Badge::Internal));
    for action in ["greet_morning", "greet_day", "greet_evening", "greet_night"] {
        assert!(at(action, 1.0).0.greeting.is_some(), "{action}");
    }
    // Pressing the same button again plays the entrance again.
    at("cam_slow", 1.0);
    assert!(at("cam_slow", 0.1).1.icon.age < 0.1);
}

#[allow(unsafe_code)]
mod counting {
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
struct Null;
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
    fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        Ok(())
    }
    fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
        Ok(())
    }
    fn rounded_outline(&mut self, _: Rect, _: RoundedOutline) -> Result<(), Error> {
        Ok(())
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        Ok(())
    }
    fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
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
fn a_frame_allocates_nothing_and_stays_within_the_draw_budget() {
    let mut player = Player::new();
    let mut null = Null;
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
        for scene in Scene::ALL {
            let mut rig = Rig::new();
            let mut swirled = false;
            for i in 0..150 {
                let t = i as f32 * DT;
                let out = frame(scene, driving(), t);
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
fn a_warning_hides_the_egpu_badge_on_its_first_frame() {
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
            assert_eq!(rig.cues.badge.key, None, "{scene:?} frame {i}");
        }
        rig.update(DT, 1.0, tg(Scene::Cruise));
        assert_eq!(rig.cues.badge.key, Some(Badge::Active), "after {scene:?}");
        assert!(rig.cues.badge.age < 0.1, "it pops in afresh");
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
