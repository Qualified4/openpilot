//! The bottom-left corner while something slows the car: `[limit] [set speed]`, its six moves, and
//! the drives of 2026-12-14 on which the limit was hidden or flickered.
use super::{
    super::{
        paint::{Glyphs, Painter, Pen, H, W},
        rig::{Digit, Rig, F},
        targets::{p, targets, SPD},
    },
    *,
};

/// `limit_drives.txt`: 20 Hz samples of the cluster speed (`vEgo / vCluRatio`) in km/h, one line per
/// `<set> <desiredSpeed> <desiredSource> <enabled><longActive>`.
fn drive(name: &str) -> Vec<Signals> {
    let mut out = Vec::new();
    let mut wanted = false;
    for line in include_str!("limit_drives.txt").lines() {
        if let Some(title) = line.strip_prefix("# ") {
            wanted = title == name;
            continue;
        }
        if !wanted {
            continue;
        }
        let (head, speeds) = line.split_once(": ").expect("key: samples");
        let key: Vec<&str> = head.split(' ').collect();
        let set: f32 = key[0].parse().expect("set speed");
        let source = match key[2] {
            "hda" | "hda_section" => Source::Hda,
            "vturn" => Source::Vturn,
            _ => Source::None,
        };
        out.extend(speeds.split(' ').map(|v| Signals {
            v_cruise: set,
            set_kph: set,
            desired_speed: key[1].parse().expect("desired speed"),
            source,
            vturn_speed: 120,
            camera_limit: 100,
            enabled: key[3].starts_with('1'),
            long_active: key[3].ends_with('1'),
            v_ego: v.parse::<f32>().expect("speed") / 3.6,
            ..driving()
        }));
    }
    assert!(!out.is_empty(), "{name}");
    out
}

/// Settled at the first set speed, then one output per sample.
fn replay(samples: &[Signals]) -> Vec<Output> {
    let mut d = Director::new();
    let mut now = 0.;
    let before = Signals {
        source: Source::None,
        ..samples[0]
    };
    run(&mut d, &mut now, before, 6.);
    samples
        .iter()
        .flat_map(|&s| run(&mut d, &mut now, s, DT))
        .collect()
}

fn slowing(o: &Output) -> bool {
    o.overlays.corner == Corner::Speed { slowing: true }
}

#[test]
fn a_car_hovering_around_the_limit_never_flickers() {
    let samples = drive("4bd");
    let over = |s: &Signals| s.v_ego * 3.6 > s.desired_speed;
    let crossings = samples
        .windows(2)
        .filter(|w| over(&w[0]) != over(&w[1]))
        .count();
    assert!(samples.len() >= 1200 && crossings >= 10, "{crossings}");
    let out = replay(&samples);
    let flips = out
        .windows(2)
        .filter(|w| slowing(&w[0]) != slowing(&w[1]))
        .count();
    println!(
        "4bd: {} samples, {crossings} crossings, {flips} flips",
        samples.len()
    );
    assert_eq!(flips, 0);
    for o in &out {
        let t = targets(o, &DAY);
        assert_eq!((t.corner_target, t.corner_set), (Some(105), Some(130)));
        assert_eq!(t.colors[SPD], DAY.down);
    }
}

#[test]
fn a_car_slower_than_the_limit_still_shows_it() {
    for name in ["4c0a", "4c0b"] {
        let samples = drive(name);
        let out = replay(&samples);
        let (mut due, mut shown) = (0, 0);
        for (s, o) in samples.iter().zip(&out) {
            let t = targets(o, &DAY);
            if s.desired_speed < s.set_kph {
                due += 1;
                shown += usize::from(
                    t.corner_target
                        .is_some_and(|v| (v as f32 - s.desired_speed).abs() <= 1.)
                        && t.corner_set == Some(130),
                );
            }
        }
        println!("{name}: limit due on {due} frames, shown on {shown}");
        assert!(due >= 500 && shown == due, "{name}: {shown}/{due}");
        let edges = out
            .windows(2)
            .filter(|w| slowing(&w[0]) != slowing(&w[1]))
            .count();
        assert_eq!(edges, 2, "{name}: on once, off once");
    }
    // Past the camera the source stays `hda` with a limit above the set speed.
    let out = replay(&drive("4c0a"));
    let end = out.iter().rposition(slowing).expect("slowed") + 1;
    let back = &out[end + 1];
    assert_eq!(back.scene, Scene::Speedup);
    let t = targets(back, &DAY);
    assert_eq!((t.val, t.corner_target), (130, None));
    assert!(t.face[F::Nm as usize] > 0.);
}

/// 05:55:20: the set speed is raised from 109 to 130 with a camera target of 116 already there.
#[test]
fn raising_the_set_speed_over_a_waiting_limit_splits_without_the_big_number() {
    let samples = drive("4bd-resume");
    let raise = samples
        .windows(2)
        .position(|w| w[0].set_kph == 109. && w[1].set_kph == 130.)
        .expect("raised")
        + 1;
    let out = replay(&samples);
    for o in &out[raise + 1..] {
        let t = targets(o, &DAY);
        assert!(t.corner_target.is_some() && t.corner_set == Some(130));
        assert_eq!(t.face[F::Nm as usize], 0.);
    }
}

#[test]
fn a_limit_dithering_at_the_set_speed_is_one_slowdown() {
    let (mut d, mut now) = settled();
    let at = |kph: f32| Signals {
        source: Source::Vturn,
        vturn_speed: 80,
        desired_speed: kph,
        ..camera()
    };
    let mut out = Vec::new();
    for i in 0..200 {
        out.extend(run(
            &mut d,
            &mut now,
            at(if i % 6 < 3 { 79. } else { 80. }),
            DT,
        ));
    }
    assert!(out.iter().all(slowing));
    // It does end once the limit stays out of the way.
    assert!(!slowing(&last(&run(&mut d, &mut now, at(80.), 1.2))));
}

struct Stage {
    d: Director,
    now: f64,
    rig: Rig,
    painter: Painter,
    out: Option<Output>,
}

fn digits(cells: &[Digit; 3]) -> i32 {
    cells
        .iter()
        .rev()
        .filter_map(|c| c.current)
        .fold(0, |n, d| n * 10 + i32::from(d))
}

impl Stage {
    fn new(set: f32) -> Self {
        let mut stage = Self {
            d: Director::new(),
            now: 0.,
            rig: Rig::new(),
            painter: Painter::new(),
            out: None,
        };
        for _ in 0..160 {
            stage.step(open(set));
        }
        stage
    }
    fn step(&mut self, s: Signals) -> &Rig {
        self.now += DT;
        let out = self.d.step(self.now, s);
        self.rig
            .update(DT as f32, self.now as f32, targets(&out, &DAY));
        self.out = Some(out);
        &self.rig
    }
    fn big(&self) -> bool {
        self.rig.targets.face[F::Nm as usize] > 0.
    }
    fn split(&self) -> f32 {
        self.rig.pair.split.x
    }
    fn rolling(&self) -> bool {
        self.rig
            .pair
            .set
            .iter()
            .any(|c| c.previous.is_some() && c.age < 0.34)
    }
    fn frame(&mut self, raster: &mut Raster, s: f32) {
        let mut pen = Pen {
            draw: raster,
            ox: 0.,
            oy: 0.,
            s,
            calls: 0,
        };
        self.painter
            .paint(&mut pen, &self.rig, &DAY, self.now as f32, None)
            .unwrap();
    }
}

/// Nothing ahead.
fn open(set: f32) -> Signals {
    Signals {
        v_cruise: set,
        set_kph: set,
        v_ego: 95. / 3.6,
        ..driving()
    }
}

/// A camera that asks for 105.
fn limited(set: f32) -> Signals {
    Signals {
        source: Source::Hda,
        desired_speed: 105.,
        camera_limit: 100,
        ..open(set)
    }
}

/// 1 and 2: the set speed waits in the corner, then makes room as the big limit flies in.
#[test]
fn the_set_speed_steps_aside_for_the_landing_limit() {
    let mut st = Stage::new(130.);
    assert_eq!((st.split(), digits(&st.rig.pair.set)), (0., 130));
    assert_eq!(st.rig.targets.corner_target, None);
    let (mut big, mut landed) = (0, None);
    let mut aside = 0.;
    for i in 0..120 {
        st.step(limited(130.));
        assert_eq!(digits(&st.rig.pair.set), 130);
        assert_eq!(st.rig.pair.opacity, 1.);
        if st.big() {
            big += 1;
            assert_eq!((st.rig.targets.val, st.split()), (105, 0.), "frame {i}");
        } else {
            assert!(st.split() >= aside - 0.08, "frame {i}");
            aside = st.split();
            if landed.is_none() && st.rig.v(F::Nm) <= 0.02 {
                landed = Some((i, st.split()));
            }
        }
    }
    assert!((40..=52).contains(&big), "{big}");
    let (at, split) = landed.expect("landed");
    // The flight hands over to the corner at full size: no step.
    assert!(at < 90 && (split - 1.).abs() < 0.06, "{at} {split}");
    assert!((st.split() - 1.).abs() < 0.01);
    assert_eq!(st.rig.pair.limit, 105);
}

fn paired() -> Stage {
    let mut st = Stage::new(130.);
    for _ in 0..120 {
        st.step(limited(130.));
    }
    st
}

/// 3: only the set speed rolls; the limit and the layout stay.
#[test]
fn changing_the_set_speed_under_a_limit_rolls_only_its_own_digits() {
    for set in [135., 120., 110.] {
        let mut st = paired();
        let mut rolled = false;
        for _ in 0..60 {
            st.step(limited(set));
            rolled |= st.rolling();
            assert!(!st.big() && st.rig.v(F::Nm) <= 0.02);
            assert!((st.split() - 1.).abs() < 0.01);
            assert_eq!(st.rig.pair.limit, 105);
        }
        assert!(rolled);
        assert_eq!(digits(&st.rig.pair.set), set as i32);
    }
}

/// 4 and 5: at or under the limit the set speed takes its place, over it they part again.
#[test]
fn the_set_speed_absorbs_the_limit_and_gives_it_back() {
    for low in [105., 100., 95.] {
        let mut st = paired();
        let mut seen = Vec::new();
        for _ in 0..60 {
            st.step(limited(low));
            assert!(!st.big(), "{low}");
            seen.push(st.split());
        }
        assert!(seen[2] < 1. && seen.iter().any(|q| (0.2..0.8).contains(q)));
        assert!(st.split().abs() < 0.01);
        assert_eq!(digits(&st.rig.pair.set), low as i32);
        assert!(st.rig.colors[SPD]
            .iter()
            .zip(DAY.mint)
            .all(|(a, b)| (a - b).abs() < 0.02));
        // Still under the limit: another step also stays in the corner.
        for _ in 0..30 {
            st.step(limited(low - 5.));
            assert!(!st.big() && st.split().abs() < 0.01);
        }
        let mut peak = 0_f32;
        let mut rolled = false;
        for _ in 0..100 {
            st.step(limited(115.));
            assert!(!st.big() && st.rig.v(F::Nm) <= 0.02);
            peak = peak.max(st.split());
            rolled |= st.rolling();
        }
        assert!(rolled && peak > 1.03, "springs into place: {peak}");
        assert!((st.split() - 1.).abs() < 0.01);
        assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (105, 115));
    }
}

/// 6: both clear out, the set speed shows in the centre and comes home alone.
#[test]
fn the_set_speed_returns_through_the_centre_when_the_limit_ends() {
    let passed = Signals {
        desired_speed: 169.,
        ..limited(130.)
    };
    let bump = Signals {
        source: Source::Bump,
        ..limited(130.)
    };
    for (limit, after) in [
        (limited(130.), open(130.)),
        (limited(130.), passed),
        (bump, open(130.)),
    ] {
        let mut st = Stage::new(130.);
        for _ in 0..120 {
            st.step(limit);
        }
        let mut big = 0;
        let mut faded = false;
        for i in 0..120 {
            st.step(after);
            big += usize::from(st.big());
            if i == 0 {
                assert!(st.big());
            }
            if st.big() {
                assert_eq!(st.rig.targets.val, 130);
                faded |= st.rig.pair.limit == 105 && (0.01..0.99).contains(&st.rig.pair.opacity);
                assert!(i < 5 || st.rig.pair.opacity == 0.);
            }
        }
        assert!(faded && (50..=70).contains(&big), "{big}");
        assert_eq!((st.split(), st.rig.pair.opacity), (0., 1.));
        assert_eq!(digits(&st.rig.pair.set), 130);
    }
}

#[test]
fn turning_back_halfway_never_jumps() {
    let mut st = paired();
    let mut before = st.split();
    for i in 0..200 {
        st.step(limited(if i / 4 % 2 == 0 { 100. } else { 130. }));
        assert!((st.split() - before).abs() < 0.45, "frame {i}");
        assert!((-0.4..1.4).contains(&st.split()) && !st.big());
        before = st.split();
    }
}

/// The numbers the painter draws, left to right, and that they never touch.
#[test]
fn the_painted_pair_is_ordered_and_apart() {
    let mut st = paired();
    let mut raster = Raster::new(W as usize, H as usize);
    st.frame(&mut raster, 1.);
    let shown: String = raster
        .texts
        .iter()
        .filter(|t| t.len() == 1 && t.as_bytes()[0].is_ascii_digit())
        .map(String::as_str)
        .collect();
    // Places run from the ones up.
    assert_eq!(shown, "105031");
}

#[test]
fn dropping_from_three_to_two_digits_never_overlaps_the_limit() {
    use openpilot_ui_framework::{
        draw::{Draw, ImageDraw, PixelBuffer, Ring, RoundedOutline, TextDraw, TextureResource},
        geometry::{Point, Rect},
        text::{Font, Measure},
        Error,
    };
    struct DigitBoxes(Vec<(u8, f32, f32)>);
    impl Measure for DigitBoxes {
        fn measure(&self, font: Font, text: &str, size: f32, spacing: f32) -> Point {
            super::hud::Null.measure(font, text, size, spacing)
        }
    }
    impl Draw for DigitBoxes {
        fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
            let b = text.text.as_bytes();
            if b.len() == 1 && b[0].is_ascii_digit() {
                let w = self
                    .measure(text.font, text.text, text.size, text.spacing)
                    .x;
                self.0.push((b[0], text.position.x, text.position.x + w));
            }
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
        fn triangle_strip(&mut self, _: &[Point], _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn colored_triangles(&mut self, _: &[Point], _: &[u32]) -> Result<(), Error> {
            Ok(())
        }
        fn upload_pixels(&mut self, p: PixelBuffer<'_>) -> Result<Box<dyn TextureResource>, Error> {
            super::hud::Null.upload_pixels(p)
        }
        fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
            Ok(())
        }
    }

    let mut st = paired();
    let mut overlap_checked = 0;
    for frame in 0..60 {
        st.step(limited(95.));
        let mut boxes = DigitBoxes(Vec::new());
        let mut pen = Pen {
            draw: &mut boxes,
            ox: 0.,
            oy: 0.,
            s: 1.,
            calls: 0,
        };
        st.painter
            .paint(&mut pen, &st.rig, &DAY, st.now as f32, None)
            .unwrap();
        if st.split() > 0.02 {
            assert_eq!(
                &boxes.0[..3].iter().map(|d| d.0).collect::<Vec<_>>(),
                b"105",
                "frame {frame}: limit 105 must be drawn first"
            );
            let limit_right = boxes.0[2].2;
            let set_digits = &boxes.0[3..];
            assert!(!set_digits.is_empty(), "frame {frame}: set speed missing");
            for &(digit, left, _right) in set_digits {
                assert!(
                    left > limit_right,
                    "frame {frame}: set digit '{}' left ({left:.2}) overlaps limit '5' right ({limit_right:.2}) (q={:.3}, set_len={:.3})",
                    digit as char,
                    st.split(),
                    st.rig.pair.set_len,
                );
            }
            if set_digits.last().is_some_and(|d| d.0 == b'1') {
                overlap_checked += 1;
            }
        }
    }
    assert!(
        overlap_checked >= 3,
        "expected exiting hundreds digit '1' alongside limit 105, got {overlap_checked} frames"
    );
    assert!(
        (st.rig.pair.set_len - 2.0).abs() < 0.05,
        "set_len should ease to 2.0 after exit, got {:.3}",
        st.rig.pair.set_len
    );
}

#[test]
fn the_six_moves_allocate_nothing() {
    use super::hud::counting::ALLOCATIONS;
    let mut st = paired();
    let mut raster = Raster::new(W as usize, H as usize);
    // Grows the painter's reused buffers, which every later frame keeps.
    st.frame(&mut raster, 1.);
    let moves = [
        limited(135.),
        limited(100.),
        limited(115.),
        open(115.),
        limited(115.),
    ];
    for s in moves {
        for i in 0..90 {
            let before = ALLOCATIONS.get();
            st.step(s);
            assert_eq!(ALLOCATIONS.get() - before, 0, "update, frame {i}");
            let mut null = super::hud::Null;
            let mut pen = Pen {
                draw: &mut null,
                ox: 0.,
                oy: 0.,
                s: 1.,
                calls: 0,
            };
            let before = ALLOCATIONS.get();
            st.painter
                .paint(&mut pen, &st.rig, &DAY, st.now as f32, None)
                .unwrap();
            assert_eq!(ALLOCATIONS.get() - before, 0, "paint, frame {i}");
        }
    }
}

/// `CORNER_DIR=<dir>`: the six moves as frames of the software renderer.
#[test]
fn corner_frames() {
    let Ok(dir) = std::env::var("CORNER_DIR") else {
        return;
    };
    std::fs::create_dir_all(&dir).unwrap();
    let mut st = Stage::new(130.);
    let mut raster = Raster::new(1072, 480);
    let (w, h, mask, over) = super::super::glyphs::rasterize();
    let mut upload = |rgba: &[u8]| {
        use openpilot_ui_framework::draw::{Draw, PixelBuffer};
        raster
            .upload_pixels(PixelBuffer {
                dimensions: (w as i32, h as i32),
                rgba,
            })
            .unwrap()
            .id()
    };
    st.painter.glyphs = Some(Glyphs {
        mask: upload(&mask),
        over: upload(&over),
    });
    let curve = Signals {
        source: Source::Vturn,
        vturn_speed: -80,
        desired_speed: 80.,
        ..open(130.)
    };
    for (name, s, frames, every) in [
        ("1-cruise", open(130.), 1, 1),
        ("2-start", limited(130.), 90, 3),
        ("3-set135", limited(135.), 12, 1),
        ("4-absorb100", limited(100.), 20, 1),
        ("5-split115", limited(115.), 20, 1),
        ("6-end", open(115.), 90, 3),
        ("7-curve", curve, 20, 1),
    ] {
        for i in 0..frames {
            st.step(s);
            if i % every == 0 {
                st.frame(&mut raster, 2.);
                std::fs::write(
                    format!("{dir}/{name}-{i:03}.png"),
                    raster.downsample().png(),
                )
                .unwrap();
            }
        }
    }
    assert!(st.rig.prop(p::SPD) > 0.);
}
