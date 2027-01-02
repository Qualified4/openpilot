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
            // Past the first camera of 4c0a the next one, a lower one, is already in sight.
            camera_limit: if name == "4c0a" && key[1] >= "163" {
                80
            } else {
                100
            },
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
                        .is_some_and(|v| (v as f32 - s.desired_speed).abs() < 5.)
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
    // Past the camera the source stays `hda` with a limit above the set speed. The number stays
    // away, with or without a lower camera in sight.
    let mut samples = drive("4c0a");
    let out = replay(&samples);
    let end = out.iter().rposition(slowing).expect("slowed") + 1;
    assert!(out[end..].iter().all(|o| o.scene != Scene::Speedup));
    for s in samples.iter_mut().filter(|s| s.camera_limit == 80) {
        s.camera_limit = 0;
    }
    let out = replay(&samples);
    let end = out.iter().rposition(slowing).expect("slowed") + 1;
    assert!(out[end..].iter().all(|o| o.scene != Scene::Speedup));
    let t = targets(&out[end + 1], &DAY);
    assert_eq!((t.corner_set, t.corner_target), (Some(130), None));
}

/// 05:55:20: the driver resumes at 130 (from 109) with a camera target of 116 already there. The
/// engagement has the face and the pair splits; after that every step of the camera's countdown
/// takes the centre.
#[test]
fn resuming_over_a_waiting_limit_splits_and_shows_the_countdown() {
    let samples = drive("4bd-resume");
    let raise = samples
        .windows(2)
        .position(|w| w[0].set_kph == 109. && w[1].set_kph == 130.)
        .expect("raised")
        + 1;
    let out = replay(&samples);
    let mut big = 0;
    for o in &out[raise + 1..] {
        let t = targets(o, &DAY);
        assert!(t.corner_target.is_some() && t.corner_set == Some(130));
        if t.face[F::Nm as usize] > 0. {
            big += 1;
            assert_eq!(Some(t.val), t.corner_target);
        }
    }
    assert!(big > 0);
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
            draw: &mut **raster,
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
    assert!((66..=67).contains(&big), "{big}");
    let (at, split) = landed.expect("landed");
    // The flight hands over to the corner at full size: no step.
    assert!(at < 108 && (split - 1.).abs() < 0.06, "{at} {split}");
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

/// 3: the corner updates on the first frame and never launches a flight.
#[test]
fn changing_the_set_speed_under_a_limit_updates_only_the_corner() {
    for set in [135., 120., 110.] {
        let mut st = paired();
        for i in 0..120 {
            st.step(limited(set));
            assert!(!st.big() && st.rig.v(F::Nm) <= 0.02, "{set} {i}");
            assert_eq!(
                (st.rig.pair.limit, digits(&st.rig.pair.set)),
                (105, set as i32)
            );
            assert!((st.split() - 1.).abs() < 0.01);
        }
    }
}

/// 4 and 5: at or under the limit the set speed takes its place, over it they part again.
#[test]
fn the_set_speed_absorbs_the_limit_and_gives_it_back() {
    fn turn(st: &mut Stage, set: f32, frames: usize) {
        for i in 0..frames {
            st.step(limited(set));
            if st.big() {
                assert_eq!(st.rig.targets.val, set as i32, "{set} {i}");
            }
        }
        assert!(!st.big() && st.rig.v(F::Nm) <= 0.02, "{set} landed");
    }
    for low in [105., 100., 95.] {
        let mut st = paired();
        let mut faded = false;
        for _ in 0..10 {
            st.step(limited(low));
            // The pair clears out as it stood while the set speed has the centre.
            assert!(st.big() && (st.rig.pair.opacity == 0. || (st.split() - 1.).abs() < 0.01));
            faded |= (0.01..0.99).contains(&st.rig.pair.opacity);
        }
        assert!(faded);
        turn(&mut st, low, 110);
        assert!(st.split().abs() < 0.01);
        assert_eq!(digits(&st.rig.pair.set), low as i32);
        assert!(st.rig.colors[SPD]
            .iter()
            .zip(DAY.mint)
            .all(|(a, b)| (a - b).abs() < 0.02));
        // Still under the limit: another step stays absorbed.
        turn(&mut st, low - 5., 120);
        assert!(st.split().abs() < 0.01);
        // Over the limit again: the set speed lands back beside it.
        turn(&mut st, 115., 120);
        assert!((st.split() - 1.).abs() < 0.01);
        assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (105, 115));
    }
}

/// The limit at the end of a slowdown: over, passed, or not a camera at all.
fn endings() -> [(Signals, Signals); 3] {
    let passed = Signals {
        desired_speed: 169.,
        camera_limit: 0,
        ..limited(130.)
    };
    let bump = Signals {
        source: Source::Bump,
        ..limited(130.)
    };
    [
        (limited(130.), open(130.)),
        (limited(130.), passed),
        (bump, open(130.)),
    ]
}

/// Splits a frame's digits into the limit's and the set speed's by colour.
fn by_colour(st: &mut Stage) -> (Vec<DrawnDigit>, Vec<DrawnDigit>) {
    DigitBoxes::paint(st)
        .0
        .into_iter()
        .filter(|d| d.rgba[3] > 0)
        .partition(|d| d.rgba[0] > d.rgba[1])
}

/// The set speed as drawn: left edge of its row, digit size and the row's right edge.
fn row(set: &[DrawnDigit]) -> (f32, f32, f32) {
    set.iter()
        .fold((f32::INFINITY, 0., 0.), |(left, size, right), d| {
            (d.left.min(left), d.size.max(size), d.right.max(right))
        })
}

/// 6: the limit fades in the corner, the set speed slides into its place, grows to twice its size
/// on the way and settles. Nothing shows in the centre.
#[test]
fn the_set_speed_slides_home_and_grows_when_the_limit_ends() {
    const REST: f32 = 37.2;
    for (limit, after) in endings() {
        let mut st = Stage::new(130.);
        for _ in 0..120 {
            st.step(limit);
        }
        let (yellow, set) = by_colour(&mut st);
        assert_eq!((yellow.len(), set.len()), (3, 3));
        let (start, mut size, _) = row(&set);
        let mut left = start;
        let mut alpha = yellow.iter().map(|d| d.rgba[3]).max().unwrap();
        let mut sizes = Vec::new();
        for i in 0..40 {
            st.step(after);
            assert!(!st.big() && st.rig.v(F::Nm) <= 0.02, "{i}");
            assert_ne!(st.out.unwrap().scene, Scene::Speedup, "{i}");
            let (yellow, set) = by_colour(&mut st);
            assert_eq!(set.len(), 3, "{i}: the set speed is always there, once");
            for d in yellow.iter().chain(&set) {
                assert!(d.left >= 0. && d.right <= W, "{i}: {d:?}");
                assert!(d.baseline + 0.02 * d.size <= H, "{i}: {d:?}");
                assert!(d.baseline - 0.8 * d.size >= 0., "{i}: {d:?}");
            }
            let shown = yellow.iter().map(|d| d.rgba[3]).max().unwrap_or(0);
            assert!(shown <= alpha, "{i}: the limit only fades");
            alpha = shown;
            let (now_left, now_size, _) = row(&set);
            assert!(now_left <= left + 0.8, "{i}: {left} → {now_left}");
            assert!((now_size - size).abs() < 17., "{i}: {size} → {now_size}");
            (left, size) = (now_left, now_size);
            // A gap this short could still be the same limit.
            if i < 5 {
                assert!(alpha > 0 && (left - start).abs() < 0.5, "{i}");
            } else {
                sizes.push(size);
            }
            assert!(i < 10 || alpha == 0, "{i}: the limit is gone");
        }
        let peak = sizes.iter().copied().fold(0., f32::max);
        assert!((peak / REST - 2.).abs() < 0.01, "peak {peak}");
        let at = sizes.iter().position(|&s| s == peak).unwrap();
        assert!((5..=8).contains(&at), "peak at frame {at}");
        assert!(
            sizes[..at].windows(2).all(|w| w[1] >= w[0] - 0.05),
            "{sizes:?}"
        );
        assert!(
            sizes[at..].windows(2).all(|w| w[1] <= w[0] + 0.05),
            "{sizes:?}"
        );
        assert!((size - REST).abs() < 0.1, "back to {size}");
        assert!((start - left) > 75. && left >= 20., "{start} → {left}");
        assert!(st.split().abs() < 0.01);
        assert_eq!(digits(&st.rig.pair.set), 130);
    }
}

/// A limit that ends while its number is still up, or on its way down, fades as itself: the set
/// speed never takes over its place in the centre.
#[test]
fn a_limit_ending_while_its_number_is_up_fades_without_the_set_speed() {
    for (limit, after) in endings() {
        for frames in [3, 12, 40, 62, 66, 70, 74, 78, 85] {
            let mut st = Stage::new(130.);
            for _ in 0..frames {
                st.step(limit);
            }
            let mut last = None;
            for i in 0..60 {
                st.step(after);
                // A gap this short could still be the same limit.
                if i < 6 {
                    continue;
                }
                assert!(!st.big(), "{frames} {i}");
                let (yellow, set) = by_colour(&mut st);
                let places: String = set.iter().map(|d| char::from(d.digit)).collect();
                assert_eq!(
                    places, "031",
                    "{frames} {i}: the set speed once, in the corner"
                );
                let (left, size, right) = row(&set);
                assert!(size <= 74.5 && left >= 0. && right < 180., "{frames} {i}");
                if let Some((was_left, was_size)) = last {
                    assert!(left <= was_left + 1.5, "{frames} {i}: {was_left} → {left}");
                    assert!(f32::abs(size - was_size) < 17., "{frames} {i}");
                }
                last = Some((left, size));
                assert!(yellow.iter().all(|d| b"105".contains(&d.digit)));
                assert!(i < 25 || yellow.is_empty(), "{frames} {i}: {yellow:?}");
            }
            assert!((last.unwrap().1 - 37.2).abs() < 0.1);
        }
    }
}

/// Another limit, the driver or the end of cruise can come at any moment of the return.
#[test]
fn interrupting_the_return_never_jumps_or_leaves_anything_behind() {
    let off = Signals {
        enabled: false,
        long_active: false,
        lat_active: false,
        ..open(130.)
    };
    let curve = Signals {
        source: Source::Vturn,
        vturn_speed: -80,
        ..limited(130.)
    };
    for frames in 6..28 {
        for next in [limited(130.), curve, open(135.), off] {
            let mut st = paired();
            for _ in 0..frames {
                st.step(open(130.));
            }
            let mut size = st.rig.pair.pop;
            for i in 0..160 {
                st.step(next);
                let pop = st.rig.pair.pop;
                // Cruise going off fades the whole corner; it starts over once nothing is drawn.
                let drawn = st.rig.prop(p::SPD) > 0.01;
                assert!(
                    !drawn || (pop - size).abs() < 0.5,
                    "{frames} {i}: {size} → {pop}"
                );
                assert!(i < 12 || pop < 0.01, "{frames} {i}: {pop}");
                size = pop;
                for d in DigitBoxes::paint(&mut st).0 {
                    assert!(d.left >= 0. && d.right <= W, "{frames} {i}: {d:?}");
                    assert!(d.baseline + 0.02 * d.size <= H, "{frames} {i}: {d:?}");
                }
            }
            let (yellow, set) = by_colour(&mut st);
            let slowing = next.limited_by_target();
            assert_eq!(yellow.len(), if slowing { 3 } else { 0 }, "{frames}");
            assert_eq!(set.len(), if next.enabled { 3 } else { 0 }, "{frames}");
            assert!((st.split() - f32::from(u8::from(slowing))).abs() < 0.01);
            if slowing {
                // The next limit stands at full strength and lets go in the same way.
                assert_eq!(st.rig.pair.limit_fade, 1.);
                for _ in 0..13 {
                    st.step(open(130.));
                }
                assert!(st.rig.pair.pop > 0.99, "{frames}");
            }
        }
    }
}

/// With nothing slowing the car, turning the set speed still shows it in the centre.
#[test]
fn turning_the_set_speed_while_cruising_keeps_the_big_number() {
    for set in [135., 125.] {
        let mut st = Stage::new(130.);
        let mut big = 0;
        for _ in 0..120 {
            st.step(open(set));
            big += usize::from(st.big());
            assert!(!st.big() || st.rig.targets.val == set as i32);
            assert_eq!(
                st.rig.pair.pop, 0.,
                "only the end of a limit grows the corner"
            );
        }
        assert!((60..=72).contains(&big), "{big}");
    }
}

#[test]
fn turning_back_halfway_never_jumps() {
    let mut st = paired();
    let mut before = st.split();
    for i in 0..200 {
        let shown = st.rig.pair.opacity > 0.;
        st.step(limited(if i / 4 % 2 == 0 { 100. } else { 130. }));
        // The pair may settle while it is cleared out for the number in the centre.
        if shown && st.rig.pair.opacity > 0. {
            assert!((st.split() - before).abs() < 0.45, "frame {i}");
        }
        assert!((-0.4..1.4).contains(&st.split()));
        // Only the turn below the limit can take the centre.
        assert!(!st.big() || st.rig.targets.val == 100);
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

/// One digit the painter drew: which, where, how large and in what colour.
#[derive(Clone, Copy, Debug)]
struct DrawnDigit {
    digit: u8,
    left: f32,
    right: f32,
    baseline: f32,
    size: f32,
    rgba: [u8; 4],
}

/// Records every single-digit text the painter draws, in order.
struct DigitBoxes(Vec<DrawnDigit>);

impl DigitBoxes {
    fn paint(st: &mut Stage) -> Self {
        let mut boxes = Self(Vec::new());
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
        boxes
    }
}

/// Drive 4f4 on 2026-12-22, 20 Hz seconds from 17.38: a curve target rises to the set speed of 80
/// and lets go. Returns the frames of the two seconds after the release.
fn curve_release(hz: f64, until: f64, source: Source) -> (Stage, Vec<Vec<DrawnDigit>>) {
    let mut st = Stage::new(80.);
    let curve = |kph: f32| Signals {
        source,
        atc_active: source == Source::Atc,
        vturn_speed: kph as i32,
        desired_speed: kph,
        ..open(80.)
    };
    let mut released = Vec::new();
    let mut step = |s: Signals| {
        st.now += 1. / hz;
        let out = st.d.step(st.now, s);
        st.rig
            .update(1. / hz as f32, st.now as f32, targets(&out, &DAY));
        st.out = Some(out);
        if st.rig.targets.corner_target.is_none() {
            released.push(speeds(&mut st));
        }
    };
    let frames = |secs: f64| (secs * hz).round() as usize;
    for _ in 0..frames(5.) {
        step(curve(60.));
    }
    for i in 0..frames(until) {
        let kph = (68. + i as f64 / hz / 0.15).min(79.).floor();
        step(curve(kph as f32));
    }
    for _ in 0..frames(2.) {
        step(curve(84.));
    }
    (st, released)
}

/// The big number and the corner as drawn, without the digits on the curve sign.
fn speeds(st: &mut Stage) -> Vec<DrawnDigit> {
    let mut drawn = DigitBoxes::paint(st).0;
    drawn.retain(|d| d.rgba[3] > 0 && (d.size > 30. || d.baseline > 200.));
    drawn
}

/// Digits above the corner, whose baseline is 228.
fn in_centre(d: &DrawnDigit) -> bool {
    d.baseline < 215.
}

#[test]
fn the_number_of_a_curve_bursts_in_place_and_leaves_the_set_speed_alone() {
    // Last visible samples at 250, 267 and 283 ms, before the 30 pt cutoff at 300 ms.
    for (hz, last_size) in [(20., 74.), (30., 57.5), (60., 39.)] {
        let (st, released) = curve_release(hz, 2.25, Source::Vturn);
        let mut smallest = 124_f32;
        let mut largest = 124_f32;
        let mut gone = None;
        for (i, f) in released.iter().enumerate() {
            let (number, set): (Vec<&DrawnDigit>, Vec<&DrawnDigit>) =
                f.iter().partition(|d| in_centre(d));
            assert_eq!(set.iter().map(|d| d.digit).collect::<Vec<_>>(), b"08");
            for d in set {
                assert!((d.size - 37.2).abs() < 0.1 && d.left < 60., "{i}: {d:?}");
                assert_eq!(d.rgba[3], 255, "{i}");
            }
            if number.is_empty() {
                gone.get_or_insert(i);
                continue;
            }
            assert!(gone.is_none(), "back at {i}");
            let size = number[0].size;
            smallest = smallest.min(size);
            largest = largest.max(size);
            assert!((30.0..140.0).contains(&size), "{hz} Hz, {i}: {size}");
            let middle = (number[0].left + number[1].right) / 2.;
            assert!((middle - W / 2.).abs() < 6., "{i}: {middle}");
        }
        assert_eq!(gone, Some((0.30 * hz).round() as usize), "{hz} Hz");
        assert!(largest > 136., "{hz} Hz: {largest}");
        assert!((smallest - last_size).abs() < 1., "{hz} Hz: {smallest}");
        assert_eq!(st.rig.pair.pop, 0.);
        // The eyes come back into the space it left.
        assert!(st.rig.v(F::Nm) < 0.02);
    }
}

// Segment 4f7/6: carState clears the school zone one sample before carrotMan
// releases its HDA target. The 31 already landed beside 60 seconds ago.
#[test]
fn a_stale_school_target_does_not_relaunch_as_a_camera() {
    let mut st = Stage::new(60.);
    let school = Signals {
        source: Source::School,
        desired_speed: 31.,
        camera_limit: 30,
        navi_posted: 30,
        navi_bare: true,
        ..open(60.)
    };
    for _ in 0..100 {
        st.step(school);
    }
    assert_eq!(st.rig.targets.corner_target, Some(31));
    let tail = Signals {
        source: Source::Hda,
        camera_limit: 0,
        navi_posted: 0,
        navi_bare: false,
        ..school
    };
    let released = Signals {
        source: Source::Bump,
        desired_speed: 98.,
        ..tail
    };
    for frame in 0..40 {
        st.step(if frame == 0 { tail } else { released });
        assert!(!st.big() && st.rig.v(F::Nm) < 0.02, "frame {frame}");
        assert_eq!(st.rig.targets.corner_set, Some(60));
    }
    assert_eq!(st.rig.targets.corner_target, None);
}

#[test]
fn a_camera_released_in_the_centre_fades_clear_of_the_setting() {
    for hz in [20, 30, 60] {
        let mut st = Stage::new(60.);
        let dt = 1. / f64::from(hz);
        let mut fading = false;
        for frame in 0..2 * hz {
            let s = if frame < hz {
                Signals {
                    source: Source::Hda,
                    desired_speed: 31.,
                    camera_limit: 30,
                    ..open(60.)
                }
            } else {
                open(60.)
            };
            st.now += dt;
            let out = st.d.step(st.now, s);
            st.rig.update(dt as f32, st.now as f32, targets(&out, &DAY));
            if st.rig.limit_exit != openpilot_mici_face::rig::LimitExit::Fading {
                continue;
            }
            let (target, set) = by_colour(&mut st);
            fading |= !target.is_empty();
            assert_eq!(set.len(), 2);
            for a in &target {
                for b in &set {
                    assert!(
                        a.left > b.right || a.baseline < b.baseline - 0.72 * b.size,
                        "{hz} Hz, frame {frame}: {a:?} {b:?}"
                    );
                }
            }
            assert_eq!(st.rig.pair.pop, 0.);
        }
        assert!(fading, "{hz} Hz");
    }
}

// 4f7 segment 6: the school target 31 lands beside the unchanged setting 60.
#[test]
fn the_landing_school_target_clears_the_set_speed() {
    for hz in [20, 30, 60] {
        let mut st = Stage::new(60.);
        let mut landing = 0;
        for frame in 0..5 * hz {
            let stopped = frame < hz;
            let s = Signals {
                standstill: stopped,
                v_ego: if stopped { 0. } else { 5. },
                source: Source::School,
                camera_limit: 30,
                desired_speed: 31.,
                ..open(60.)
            };
            let dt = 1. / f64::from(hz);
            st.now += dt;
            let out = st.d.step(st.now, s);
            st.rig.update(dt as f32, st.now as f32, targets(&out, &DAY));
            if st.big() || st.rig.v(F::Nm) <= 0.02 {
                continue;
            }
            let (target, set) = by_colour(&mut st);
            for a in &target {
                for b in &set {
                    if a.baseline > b.baseline - 0.72 * b.size {
                        landing += 1;
                        assert!(a.right < b.left, "{hz} Hz, frame {frame}: {a:?} {b:?}");
                    }
                }
            }
        }
        assert!(landing > 0, "{hz} Hz");
    }
}

/// Whenever the curve lets go, also on the way to the corner, the two numbers never touch.
#[test]
fn a_released_curve_never_touches_the_set_speed() {
    for (hz, every) in [(20., 5), (30., 5), (60., 1)] {
        for tenth in (1..70).step_by(every) {
            let until = f64::from(tenth) * 0.1;
            let (_, released) = curve_release(hz, until, Source::Vturn);
            // The digits of one number share their size, those of two numbers do not.
            let touch = |a: &DrawnDigit, b: &DrawnDigit| {
                (a.size - b.size).abs() > 0.5
                    && a.left < b.right
                    && b.left < a.right
                    && a.baseline - 0.72 * a.size < b.baseline
                    && b.baseline - 0.72 * b.size < a.baseline
            };
            let touching = released
                .iter()
                .filter(|f| f.iter().any(|a| f.iter().any(|b| touch(a, b))))
                .count();
            assert_eq!(touching, 0, "{hz} Hz, released at {until:.1} s");
        }
    }
}

mod digit_boxes {
    use super::super::hud::Null;
    use super::{DigitBoxes, DrawnDigit};
    use openpilot_mici_face::canvas::{
        Draw, Error, Font, ImageDraw, Measure, PixelBuffer, Point, Rect, Ring, RoundedOutline,
        TextDraw, TextureResource,
    };

    impl Measure for DigitBoxes {
        fn measure(&self, font: Font, text: &str, size: f32, spacing: f32) -> Point {
            Null.measure(font, text, size, spacing)
        }
    }
    impl Draw for DigitBoxes {
        fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
            let b = text.text.as_bytes();
            if b.len() == 1 && b[0].is_ascii_digit() {
                let w = self
                    .measure(text.font, text.text, text.size, text.spacing)
                    .x;
                self.0.push(DrawnDigit {
                    digit: b[0],
                    left: text.position.x,
                    right: text.position.x + w,
                    baseline: text.position.y + 0.8 * text.size,
                    size: text.size,
                    rgba: text.color.to_le_bytes(),
                });
            }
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
            Null.upload_pixels(p)
        }
        fn image(&mut self, _: ImageDraw) -> Result<(), Error> {
            Ok(())
        }
    }
}

#[test]
fn dropping_from_three_to_two_digits_never_overlaps_the_limit() {
    /// The limit is drawn at 37.2 and the set speed at 24.8; the big number is far larger.
    const CORNER_DIGIT_MAX: f32 = 40.;
    let mut st = paired();
    let mut overlap_checked = 0;
    for frame in 0..120 {
        st.step(limited(95.));
        let mut boxes = DigitBoxes::paint(&mut st);
        // The big number above draws its own, larger digits.
        boxes.0.retain(|d| d.size <= CORNER_DIGIT_MAX);
        if st.split() > 0.02 {
            assert_eq!(
                &boxes.0[..3].iter().map(|d| d.digit).collect::<Vec<_>>(),
                b"105",
                "frame {frame}: limit 105 must be drawn first"
            );
            let limit_right = boxes.0[2].right;
            let set_digits = &boxes.0[3..];
            assert!(!set_digits.is_empty(), "frame {frame}: set speed missing");
            for &DrawnDigit { digit, left, .. } in set_digits {
                assert!(
                    left > limit_right,
                    "frame {frame}: set digit '{}' left ({left:.2}) overlaps limit '5' right ({limit_right:.2}) (q={:.3}, set_len={:.3})",
                    digit as char,
                    st.split(),
                    st.rig.pair.set_len,
                );
            }
            if set_digits.last().is_some_and(|d| d.digit == b'1') {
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

/// Drive 4c3 on 2026-12-14, 07:36:27.5 to 07:38:13: a section entry camera of 100 under a set speed
/// of 130, then the section itself. Every change as logged: seconds, `desiredSpeed`,
/// `carrotMan.vehicleNaviSpeed`, `speedLimitDistance` and `vehicleNaviSectionActive`.
const SECTION_DRIVE: [(f64, f32, i32, f32, bool); 37] = [
    (0.0, 131., 105, 756., false),
    (0.72, 130., 105, 736., false),
    (1.42, 129., 105, 716., false),
    (2.12, 128., 105, 695., false),
    (2.77, 127., 105, 676., false),
    (3.47, 126., 105, 655., false),
    (4.12, 125., 105, 635., false),
    (4.77, 124., 105, 616., false),
    (5.42, 123., 105, 597., false),
    (6.02, 122., 105, 579., false),
    (6.67, 121., 105, 560., false),
    (7.32, 120., 105, 541., false),
    (7.97, 119., 105, 523., false),
    (8.62, 118., 105, 504., false),
    (9.27, 117., 105, 486., false),
    (9.97, 116., 105, 467., false),
    (10.62, 115., 105, 449., false),
    (11.27, 114., 105, 431., false),
    (11.87, 113., 105, 414., false),
    (12.52, 112., 105, 397., false),
    (13.17, 111., 105, 379., false),
    (13.77, 110., 105, 362., false),
    (14.42, 109., 105, 344., false),
    (15.02, 108., 105, 327., false),
    (15.62, 107., 105, 310., false),
    (16.17, 106., 105, 295., false),
    (16.77, 105., 105, 278., false),
    (26.47, 105., 100, 12., true),
    (26.92, 105., 100, 1., true),
    (26.97, 126., 105, 1., true),
    (31.47, 123., 105, 1., true),
    (35.02, 105., 105, 1., true),
    (38.57, 100., 105, 1., true),
    (59.18, 105., 105, 1., true),
    (60.72, 100., 105, 1., true),
    (85.87, 105., 105, 1., true),
    (89.92, 100., 105, 1., true),
];
const SECTION_DRIVE_SECS: f64 = 105.5;
/// When the section's own target moves (the average speed correction).
const SECTION_MOVES: [f64; 8] = [26.97, 31.47, 35.02, 38.57, 59.18, 60.72, 85.87, 89.92];

fn section_drive(at: f64) -> Signals {
    let &(_, desired_speed, navi_target, distance, section) = SECTION_DRIVE
        .iter()
        .rev()
        .find(|row| row.0 <= at)
        .expect("before the drive");
    Signals {
        source: Source::Hda,
        desired_speed,
        camera_limit: 100,
        navi_posted: 100,
        navi_target,
        // The two frames with a listed camera are the ones without the factor.
        navi_bare: navi_target == 100,
        section_hold: section && distance <= 1.,
        ..open(130.)
    }
}

/// A camera ahead, as the stock navigation and carrot-man (factor 105 %) report it.
fn camera_at(posted: i32, desired: f32) -> Signals {
    Signals {
        source: Source::Hda,
        desired_speed: desired,
        camera_limit: posted,
        navi_posted: posted,
        navi_target: posted * 105 / 100,
        ..open(130.)
    }
}

#[test]
fn the_section_drive_counts_down_then_shows_every_section_target_and_frees_the_face() {
    use super::hud::counting::ALLOCATIONS;
    for lead in [false, true] {
        let mut st = Stage::new(130.);
        let (mut pops, mut up, mut big) = (0, false, 0);
        let (mut corner, mut held, mut section_pops) = (Vec::new(), 0, 0);
        let mut moves_seen = [false; SECTION_MOVES.len()];
        let mut previous = 130;
        let mut landed = false;
        for i in 0..(SECTION_DRIVE_SECS / DT) as usize {
            let at = i as f64 * DT;
            let s = Signals {
                lead,
                lead_d: 18.,
                ..section_drive(at)
            };
            let before = ALLOCATIONS.get();
            st.step(s);
            let mut null = super::hud::Null;
            let mut pen = Pen {
                draw: &mut null,
                ox: 0.,
                oy: 0.,
                s: 1.,
                calls: 0,
            };
            st.painter
                .paint(&mut pen, &st.rig, &DAY, st.now as f32, None)
                .unwrap();
            // Warm up the painter before the first camera step.
            assert!(
                at < 1.42 || ALLOCATIONS.get() == before,
                "allocated at {at}"
            );

            let t = st.rig.targets;
            let scene = st.out.unwrap().scene;
            let popped = st.big() && !up;
            pops += usize::from(popped);
            section_pops += usize::from(popped && s.section_hold);
            up = st.big();
            if up {
                big += 1;
                assert_eq!(t.val, s.desired_speed as i32, "{at}");
                assert_eq!(digits(&st.rig.digits), t.val);
                // The approach counts down one km/h at a time.
                if at < 20. && t.val != previous {
                    assert_eq!(t.val, previous - 1);
                    if previous < 130 {
                        for (place, div) in [1, 10].into_iter().enumerate() {
                            if previous / div != t.val / div {
                                let slot = st.rig.digits[place];
                                assert_eq!(slot.previous, Some((previous / div % 10) as u8));
                                assert!(slot.direction < 0. && slot.age < 0.1);
                            }
                        }
                    }
                    previous = t.val;
                }
            }
            if (1.45..18.77).contains(&at) {
                assert!(up, "interrupted at {at}");
                if at >= 2.1 {
                    assert!(st.rig.v(F::Nm) > 0.98, "re-entered at {at}");
                }
            }
            // Section target changes stay in the corner without popping the centre number.
            for (m, seen) in SECTION_MOVES.iter().zip(&mut moves_seen) {
                *seen |= up && (m + 0.04..m + 1.2).contains(&at);
            }
            if (20.0..26.0).contains(&at) {
                assert!(!up && st.rig.v(F::Nm) < 0.02 && st.split() > 0.98);
                assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (105, 130));
                landed = true;
            }
            if !s.slowing_for_target() {
                continue;
            }
            assert_eq!(t.corner_set, Some(130), "{at}");
            if corner.last() != t.corner_target.as_ref() {
                corner.push(t.corner_target.unwrap());
            }
            if s.section_hold {
                held += 1;
                // Section target changes keep the calm face and update only the corner.
                let calm = if lead { Scene::Lead } else { Scene::Cruise };
                assert!(!up && scene != Scene::Speedup, "{at}");
                assert_eq!(scene, calm, "{at}");
                assert!((t.face[F::Tilt as usize] + 0.15).abs() > 0.01, "{at}");
                assert_eq!(t.props[p::I_CAM] + t.props[p::LIMIT], 0., "{at}");
            } else {
                assert!(
                    matches!(scene, Scene::Speedup | Scene::Cam),
                    "{at} {scene:?}"
                );
            }
        }
        println!("4c3 lead={lead}: pops {pops}, big {big} frames, corner {corner:?}, held {held}");
        // Only the camera approach pops the big number; the section target updates stay in the corner.
        assert_eq!((pops, section_pops, previous, landed), (1, 0, 105, true));
        assert!((340..=390).contains(&big), "{big}");
        assert!(moves_seen.iter().all(|&seen| !seen), "{moves_seen:?}");
        let expected: Vec<_> = (105..=129)
            .rev()
            .chain([126, 123, 105, 100, 105, 100, 105, 100])
            .collect();
        assert_eq!(corner, expected);
        assert!(held > 1500);
        assert!((st.split() - 1.).abs() < 0.01);
    }
}

/// Every move of a camera or section target is shown and lands; a braking curve to a camera keeps
/// one number up all the way down.
#[test]
fn every_target_move_is_announced_and_lands() {
    let hold = |kph| Signals {
        section_hold: true,
        ..camera_at(100, kph)
    };
    let mut st = Stage::new(130.);
    let mut count = |s: Signals, frames: usize| {
        let mut big = 0;
        for _ in 0..frames {
            st.step(s);
            big += usize::from(st.big());
        }
        (
            big,
            st.rig.targets.val,
            st.out.unwrap().scene,
            st.rig.targets.corner_target,
        )
    };
    assert!(count(camera_at(100, 129.), 160).0 > 40);
    for (s, val, scene, pops) in [
        (hold(126.), 126, Scene::Cruise, false),
        // The camera at the end of the section.
        (camera_at(100, 120.), 120, Scene::Cam, true),
        (hold(100.), 100, Scene::Cruise, false),
    ] {
        let (big, shown, last, corner) = count(s, 120);
        if pops {
            assert!((60..=70).contains(&big), "{val}: {big}");
        } else {
            assert_eq!(big, 0, "{val}: {big}");
        }
        assert_eq!((shown, last, corner), (val, scene, Some(val)));
    }
    // A lower one ahead, from the section and while already slowing for a camera. Inside a section
    // the navigation keeps naming the section's own limit.
    let inside = Signals {
        navi_posted: 100,
        navi_target: 100,
        navi_bare: true,
        ..camera_at(80, 99.)
    };
    let (big, val, scene, _) = count(inside, 160);
    assert!((66..=70).contains(&big), "{big}");
    assert_eq!((val, scene), (99, Scene::Cam));
    let (big, val, _, _) = count(camera_at(60, 83.), 160);
    assert!((66..=70).contains(&big) && val == 83, "{big} {val}");
    // The braking curve running down to it keeps the number up.
    for kph in 63..=82 {
        assert_eq!(count(camera_at(60, (145 - kph) as f32), 8).0, 8);
    }
    // A camera after an open road is a new slowdown.
    count(open(130.), 160);
    assert!(count(camera_at(100, 129.), 160).0 > 40);
}

#[test]
fn a_section_holds_only_while_no_camera_is_ahead() {
    let mut msg = capnp::message::Builder::new_default();
    let mut car = msg.init_root::<openpilot_cereal::car_capnp::car_state::Builder>();
    car.set_speed_limit(100.);
    car.set_vehicle_navi_speed(100.);
    let mut s = camera_at(100, 105.);
    for (section, distance, fresh, hold) in [
        (true, 1., true, true),
        (true, 0., true, true),
        (true, 12., true, false),
        (true, f32::NAN, true, false),
        (false, 1., true, false),
        (true, 1., false, false),
    ] {
        car.set_vehicle_navi_section_active(section);
        car.set_speed_limit_distance(distance);
        s.car_fresh = fresh;
        read_camera_limit(&mut s, car.reborrow_as_reader());
        assert_eq!((s.section_hold, s.navi_posted), (hold, 100));
        assert_eq!(s.camera_braking(), fresh && !hold);
        assert_eq!(s.slowing_for_target(), fresh);
    }
    // carrot-man leaves the factor out for a listed camera inside a section and in a school zone.
    assert!(!s.navi_bare);
    car.reborrow().init_vehicle_navi_camera_points(1);
    read_camera_limit(&mut s, car.reborrow_as_reader());
    assert!(s.navi_bare);
    car.set_vehicle_navi_section_active(false);
    read_camera_limit(&mut s, car.reborrow_as_reader());
    assert!(!s.navi_bare);
    car.set_school_zone_active(true);
    read_camera_limit(&mut s, car.reborrow_as_reader());
    assert!(s.navi_bare);
}

/// `desiredSpeed` may skip the set speed on its way down.
#[test]
fn a_camera_number_stays_as_long_whichever_way_it_starts() {
    for last in [131., 130.] {
        let mut st = Stage::new(130.);
        for _ in 0..40 {
            st.step(camera_at(100, last));
        }
        for i in 0..160 {
            st.step(camera_at(100, 129. - (i / 13) as f32));
            assert_eq!(st.out.unwrap().scene, Scene::Speedup, "{last} {i}");
            assert!(st.big());
            assert_eq!(st.rig.targets.val, 129 - i / 13);
        }
    }
}

#[test]
fn countdown_ignores_short_rebounds_and_keeps_the_centre_from_a_turn_at_the_same_time() {
    let mut st = Stage::new(130.);
    for kph in (125..=129).rev() {
        for i in 0..30 {
            let noise = if (10..18).contains(&i) { 1. } else { 0. };
            st.step(camera_at(100, kph as f32 + noise));
            assert!(st.big());
            assert_eq!(st.rig.targets.val, kph);
        }
    }
    // Turned in the same frame as the target moves on: the target keeps the centre.
    let turn = Signals {
        set_kph: 135.,
        v_cruise: 135.,
        ..camera_at(100, 124.)
    };
    assert_eq!(numbers(&mut st, &[(turn, 5.)]), [(124, 40)]);
    assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (124, 135));
    // Turned alone, the set speed stays in the corner.
    let alone = Signals {
        set_kph: 140.,
        v_cruise: 140.,
        ..turn
    };
    assert_eq!(numbers(&mut st, &[(alone, 5.)]), []);
    assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (124, 140));
}

#[test]
fn a_low_limit_does_not_blur_the_target_of_a_higher_one() {
    let low = Signals {
        desired_speed: 200.,
        ..camera_at(30, 200.)
    };
    let bare = |posted| Signals {
        navi_target: posted,
        navi_bare: true,
        ..camera_at(posted, 129.)
    };
    assert_eq!(low.navi_target, 31);
    let after = |before: &[Signals], s: Signals| {
        let mut st = Stage::new(130.);
        for &b in before {
            for _ in 0..40 {
                st.step(b);
            }
        }
        for i in 0..60 {
            st.step(s);
            assert_eq!(
                st.out.unwrap().overlays.target_kph,
                Some(s.camera_limit * 105 / 100),
                "frame {i}"
            );
            assert_eq!(st.rig.targets.val, 129);
            assert!(st.big());
        }
    };
    // From the first frame, with and without carrot-man's number for the new limit yet.
    after(&[low], camera_at(100, 129.));
    after(
        &[low],
        Signals {
            navi_target: 31,
            ..camera_at(100, 129.)
        },
    );
    // Inside a section only the bare limit is given.
    after(&[low], bare(100));
    after(&[], bare(100));
    after(&[camera_at(100, 200.), low], bare(110));
}

/// Other factors than the usual one, and a change of it while driving.
#[test]
fn the_target_follows_the_drivers_own_factor() {
    let mut st = Stage::new(150.);
    for percent in [100, 110, 103, 105] {
        let at = |posted: i32, desired| Signals {
            navi_target: posted * percent / 100,
            ..Signals {
                v_cruise: 150.,
                set_kph: 150.,
                ..camera_at(posted, desired)
            }
        };
        for _ in 0..40 {
            st.step(at(100, 200.));
        }
        for _ in 0..80 {
            st.step(at(100, 149.));
        }
        assert_eq!(st.out.unwrap().overlays.target_kph, Some(percent));
        assert_eq!(st.rig.targets.corner_target, Some(149));
        for _ in 0..80 {
            st.step(Signals {
                navi_target: 100,
                navi_posted: 100,
                navi_bare: true,
                ..at(80, 140.)
            });
        }
        assert_eq!(
            st.out.unwrap().overlays.target_kph,
            Some(80 * percent / 100)
        );
        assert_eq!(st.rig.targets.corner_target, Some(140));
    }
}

/// carState changes a frame or two before carrotMan: the old target must not pass as the new one.
#[test]
fn a_new_limit_never_borrows_the_old_target() {
    let mut st = Stage::new(130.);
    for _ in 0..100 {
        st.step(camera_at(100, 120.));
    }
    let late = Signals {
        navi_target: 105,
        ..camera_at(90, 104.)
    };
    for (i, s) in std::iter::repeat_n(late, 2)
        .chain(std::iter::repeat_n(camera_at(90, 104.), 40))
        .enumerate()
    {
        st.step(s);
        // The number is the countdown moving to 104, never the old limit's target.
        assert_eq!((st.big(), st.rig.targets.val), (true, 104), "{i}");
        // The lower limit counts once it has stood for 0.1 s.
        if i >= 2 {
            assert_eq!(st.out.unwrap().overlays.target_kph, Some(94));
            assert_eq!(st.rig.targets.corner_target, Some(104));
        }
    }
}

/// The section begins while the number is still up: it lands in the corner, it does not vanish.
#[test]
fn a_section_entered_early_lets_the_number_land() {
    let mut st = Stage::new(130.);
    for _ in 0..30 {
        st.step(camera_at(100, 105.));
    }
    assert!(st.big());
    let mut flight = 0;
    let mut before = st.rig.v(F::Nm);
    for _ in 0..40 {
        st.step(Signals {
            section_hold: true,
            ..camera_at(100, 105.)
        });
        let nm = st.rig.v(F::Nm);
        assert!(!st.big() && before - nm < 0.2);
        flight += usize::from((0.1..0.9).contains(&nm));
        before = nm;
    }
    assert!(flight >= 5 && before < 0.02, "{flight} {before}");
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

/// The frames on which the big number is up and what it says, over `(signals, seconds)`.
fn numbers(st: &mut Stage, play: &[(Signals, f64)]) -> Vec<(i32, usize)> {
    let mut out: Vec<(i32, usize)> = Vec::new();
    let mut up = false;
    for &(s, secs) in play {
        for _ in 0..(secs / DT).round() as usize {
            st.step(s);
            let val = st.rig.targets.val;
            match out.last_mut().filter(|last| up && last.0 == val) {
                Some(last) if st.big() => last.1 += 1,
                _ if st.big() => out.push((val, 1)),
                _ => {}
            }
            up = st.big();
        }
    }
    out
}

/// 4bd 05:51:32: the target appears at 125, without ever passing the set speed.
#[test]
fn a_camera_appearing_below_the_set_speed_is_announced_once() {
    let jump = camera_at(100, 125.);
    let mut st = Stage::new(130.);
    assert_eq!(numbers(&mut st, &[(jump, 5.)]), [(125, 66)]);
    // The driver's foot overrides the same camera and lets go again.
    let pedal = Signals {
        long_active: false,
        events: Events(Events::GAS_OVERRIDE),
        ..jump
    };
    assert_eq!(numbers(&mut st, &[(pedal, 5.), (jump, 5.)]), []);
    assert_eq!(st.out.unwrap().scene, Scene::Cam);
    // So it stays when the target is gone for a while under the pedal, and late after it.
    let gone = |s| Signals {
        source: Source::None,
        desired_speed: 200.,
        ..s
    };
    let play = [
        (pedal, 1.),
        (gone(pedal), 4.),
        (gone(jump), 0.5),
        (jump, 5.),
    ];
    assert_eq!(numbers(&mut st, &play), []);
    // A lower one met under the pedal is news.
    let lower = camera_at(80, 120.);
    assert_eq!(numbers(&mut st, &[(pedal, 1.), (lower, 5.)]), [(120, 66)]);
}

/// The posted limit flips between two cameras: the lower one is announced once.
#[test]
fn a_limit_flipping_back_never_restarts_the_number() {
    let (high, low) = (camera_at(100, 88.), camera_at(80, 88.));
    for back in [0.05, 0.1, 0.2, 0.5] {
        let mut st = Stage::new(130.);
        numbers(&mut st, &[(camera_at(100, 120.), 5.)]);
        let mut ups = 0;
        let mut up = false;
        for _ in 0..40 {
            for (s, secs) in [(low, 0.15), (high, back)] {
                for _ in 0..(secs / DT).round() as usize {
                    st.step(s);
                    ups += usize::from(st.big() && !up);
                    up = st.big();
                }
            }
        }
        assert_eq!((ups, up), (1, false), "{back}");
    }
    // Two limits taking turns never stand long enough to count: only the target moving from 120
    // to 88 is shown, once.
    let mut st = Stage::new(130.);
    numbers(&mut st, &[(camera_at(100, 120.), 5.)]);
    let turns = [(camera_at(80, 88.), DT), (camera_at(90, 88.), DT)].repeat(40);
    assert_eq!(numbers(&mut st, &turns), [(88, 66)]);
}

/// 4c3 07:30:20: 115, nothing for 0.2 s, 134 and 133 with the same camera in sight, 115 again.
#[test]
fn a_gap_at_the_end_of_a_section_is_not_a_return() {
    let gone = Signals {
        desired_speed: 200.,
        ..open(120.)
    };
    let cam = |kph| Signals {
        v_cruise: 120.,
        set_kph: 120.,
        ..camera_at(110, kph)
    };
    let mut st = Stage::new(120.);
    assert_eq!(numbers(&mut st, &[(cam(115.), 5.)]), [(115, 66)]);
    let gap = [
        (gone, 0.2),
        (cam(134.), 0.6),
        (cam(133.), 0.2),
        (cam(115.), 5.),
    ];
    assert_eq!(numbers(&mut st, &gap), []);
    assert_eq!(st.out.unwrap().scene, Scene::Cam);
    // The real end leaves the centre alone too.
    assert_eq!(numbers(&mut st, &[(gone, 6.)]), []);
    // A camera met much later is a new one.
    assert_eq!(numbers(&mut st, &[(cam(119.), 5.)]), [(119, 66)]);
}

/// 4c0 07:06:43 and 4c3 07:30:14: the driver turns the set speed while a number is up.
#[test]
fn a_number_that_is_up_rolls_with_the_set_speed_and_lands() {
    let mut st = Stage::new(130.);
    let down = |set: f32| Signals {
        v_cruise: set,
        set_kph: set,
        ..camera_at(110, 128.)
    };
    let seen = numbers(
        &mut st,
        &[(down(130.), 1.), (down(125.), 0.2), (down(120.), 5.)],
    );
    assert_eq!(seen, [(128, 20), (125, 4), (120, 66)]);
    assert!(!st.big() && digits(&st.rig.pair.set) == 120);

    let hold = |set: f32| Signals {
        section_hold: true,
        camera_limit: 110,
        desired_speed: 115.,
        navi_posted: 110,
        navi_target: 115,
        v_cruise: set,
        set_kph: set,
        ..camera_at(110, 115.)
    };
    let mut st = Stage::new(110.);
    let seen = numbers(&mut st, &[(hold(115.), 0.5), (hold(120.), 5.)]);
    assert_eq!(seen, [(115, 10)]);
    assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (115, 120));
    // The section stays paired even after the centre clears.
    assert_eq!(numbers(&mut st, &[(hold(125.), 5.)]), []);
}

/// 4bd 05:47:12: 73, 71, 73, 71 within a second each.
#[test]
fn a_curve_target_wavering_by_a_few_kph_holds_still() {
    let curve = |kph| Signals {
        source: Source::Vturn,
        vturn_speed: 71,
        desired_speed: kph,
        ..open(130.)
    };
    let mut st = Stage::new(130.);
    let mut shown = Vec::new();
    for (kph, secs) in [
        (75., 1.),
        (71., 0.6),
        (73., 0.6),
        (71., 0.6),
        (75., 0.6),
        (71., 0.6),
        (76., 0.6),
        (74., 1.5),
    ] {
        for _ in 0..(secs / DT).round() as usize {
            st.step(curve(kph));
            let at = st.rig.targets.corner_target.unwrap();
            if shown.last() != Some(&at) {
                shown.push(at);
            }
        }
    }
    // 5 km/h is a real change and passes at once, a small one that stays passes after a second.
    assert_eq!(shown, [75, 71, 76, 74]);
}

/// 4cc--1, 16:46:25.10 onwards. The driver raises the setting through a falling target. Both move,
/// so the target has the centre; it lands in the corner afterwards and does not vanish.
#[test]
fn a_falling_target_keeps_the_centre_from_a_rising_setting_and_lands() {
    let mut st = Stage::new(110.);
    for kph in [85., 90., 95., 100., 105., 110.] {
        for _ in 0..8 {
            st.step(open(kph));
        }
    }
    let mut flying = 0;
    let mut after = Vec::new();
    for i in 0..260 {
        let set = match i {
            0..=3 => 115.,
            4..=12 => 120.,
            13..=16 => 125.,
            _ => 130.,
        };
        let desired = 113
            - [14, 31, 47, 63, 91, 107, 124, 139]
                .into_iter()
                .filter(|&at| i >= at)
                .count() as i32;
        st.step(Signals {
            v_cruise: set,
            set_kph: set,
            ..camera_at(100, desired as f32)
        });
        let t = st.rig.targets;
        assert_eq!(t.corner_target, Some(desired));
        if st.big() {
            // The camera arrives with the first turn and keeps the centre while it counts down.
            assert_eq!(t.val, desired, "{i}");
        } else if st.rig.v(F::Nm) > 0.02 {
            flying += 1;
            assert_eq!(digits(&st.rig.digits), t.val);
        }
        if !st.big() && after.last() != Some(&st.rig.pair.limit) {
            after.push(st.rig.pair.limit);
        }
        if i == 4 || i == 83 {
            let mut raster = Raster::new(W as usize, H as usize);
            st.frame(&mut raster, 1.);
            let shown: String = raster
                .texts
                .iter()
                .filter(|t| t.len() == 1 && t.as_bytes()[0].is_ascii_digit())
                .map(String::as_str)
                .collect();
            // The big number draws its digits ones first.
            let ones_first: String = desired.to_string().chars().rev().collect();
            assert!(
                shown.contains(&desired.to_string()) || shown.contains(&ones_first),
                "{i} {shown}"
            );
        }
    }
    assert!(flying > 0);
    assert_eq!(after, [105]);
}

/// A section's average speed correction steps 112, 111, 110: each step updates only the corner
/// without popping the centre number and leaves the calm face, behind a lead as well.
#[test]
fn a_section_target_step_is_shown_lands_and_frees_the_face() {
    for (lead, calm) in [(false, Scene::Cruise), (true, Scene::Lead)] {
        let hold = |kph: f32| Signals {
            section_hold: true,
            lead,
            lead_d: 18.,
            ..camera_at(100, kph)
        };
        let mut st = Stage::new(130.);
        assert_eq!(numbers(&mut st, &[(hold(112.), 10.)]), []);
        assert_eq!(st.out.unwrap().scene, calm);
        for kph in [111, 110] {
            assert_eq!(numbers(&mut st, &[(hold(kph as f32), 5.)]), []);
            assert_eq!(st.out.unwrap().scene, calm);
            assert_eq!(st.rig.targets.corner_target, Some(kph));
            assert!(st.rig.v(F::Nm) <= 0.02 && (st.split() - 1.).abs() < 0.01);
            assert_eq!(digits(&st.rig.pair.set), 130);
        }
    }
}

fn turn_ahead(source: Source, set: f32, kph: f32) -> Signals {
    Signals {
        source,
        vturn_speed: 70,
        atc_active: source == Source::Atc,
        turn_dir: 1,
        turn_dist: 120,
        desired_speed: kph,
        v_cruise: set,
        set_kph: set,
        ..open(set)
    }
}

/// A curve or a turn lowers its target from 80 to 70: the new target takes the centre and lands.
#[test]
fn a_curve_or_turn_target_change_is_shown() {
    for source in [Source::Vturn, Source::Atc] {
        let mut st = Stage::new(130.);
        // Its first target belongs to the curve's own face.
        assert_eq!(numbers(&mut st, &[(turn_ahead(source, 130., 80.), 5.)]), []);
        let seen = numbers(&mut st, &[(turn_ahead(source, 130., 70.), 5.)]);
        assert_eq!(seen, [(70, 66)], "{source:?}");
        assert_eq!(st.rig.targets.corner_target, Some(70));
        assert_eq!(st.out.unwrap().signals.source, source);
    }
}

/// The set speed and the target move in the same frame: the target has the centre. A later turn
/// of the set speed alone stays in the corner.
#[test]
fn a_target_moving_with_the_set_speed_has_the_centre() {
    let mut st = Stage::new(130.);
    numbers(&mut st, &[(turn_ahead(Source::Vturn, 130., 80.), 5.)]);
    let both = turn_ahead(Source::Vturn, 120., 70.);
    assert_eq!(numbers(&mut st, &[(both, 5.)]), [(70, 66)]);
    assert_eq!(
        (st.rig.targets.corner_target, digits(&st.rig.pair.set)),
        (Some(70), 120)
    );
    let alone = turn_ahead(Source::Vturn, 110., 70.);
    assert_eq!(numbers(&mut st, &[(alone, 5.)]), []);
    assert_eq!(
        (st.rig.targets.corner_target, digits(&st.rig.pair.set)),
        (Some(70), 110)
    );
}

/// Under a limit that stays, a turn of the set speed alone leaves the centre clear.
#[test]
fn a_set_speed_turned_under_a_steady_target_stays_paired() {
    for source in [Source::Vturn, Source::Atc, Source::Hda] {
        let mut st = Stage::new(130.);
        numbers(&mut st, &[(turn_ahead(source, 130., 80.), 5.)]);
        let seen = numbers(&mut st, &[(turn_ahead(source, 125., 80.), 5.)]);
        assert_eq!(seen, [], "{source:?}");
        assert_eq!(
            (st.rig.targets.corner_target, digits(&st.rig.pair.set)),
            (Some(80), 125),
            "{source:?}"
        );
    }
}

/// Turning the set speed must not replay the sign.
#[test]
fn a_set_speed_turned_over_a_bump_or_school_sign_keeps_its_value() {
    for (source, scene) in [(Source::Bump, Scene::Bump), (Source::School, Scene::School)] {
        let sign = |set: f32| Signals {
            source,
            desired_speed: 30.,
            v_cruise: set,
            set_kph: set,
            ..open(set)
        };
        let mut st = Stage::new(90.);
        assert_eq!(
            numbers(&mut st, &[(sign(90.), 5.)]),
            [(30, 48)],
            "{source:?}"
        );
        assert_eq!(numbers(&mut st, &[(sign(95.), 10.)]), []);
        assert_eq!(st.out.unwrap().scene, scene);
        assert_eq!(digits(&st.rig.pair.set), 95);
    }
}

#[test]
fn a_limit_interrupts_a_set_speed_popup_or_flight() {
    for frames in [10, 69] {
        let mut st = Stage::new(130.);
        for _ in 0..frames {
            st.step(open(125.));
        }
        assert!(st.rig.v(F::Nm) > 0.02);
        assert_eq!(st.big(), frames == 10);
        for _ in 0..100 {
            st.step(turn_ahead(Source::Vturn, 125., 80.));
            assert!(!st.big() && st.rig.v(F::Nm) <= 0.02);
            assert_eq!((st.rig.pair.limit, digits(&st.rig.pair.set)), (80, 125));
            assert!(!DigitBoxes::paint(&mut st).0.is_empty());
        }
    }
}

/// On the same curve the set speed and the target move together, (130, 130) -> (125, 80): the
/// target has the centre on every frame.
#[test]
fn a_target_arriving_with_a_turn_on_the_same_source_has_the_centre() {
    let mut st = Stage::new(130.);
    assert_eq!(
        numbers(&mut st, &[(turn_ahead(Source::Vturn, 130., 130.), 2.)]),
        []
    );
    let both = turn_ahead(Source::Vturn, 125., 80.);
    assert_eq!(numbers(&mut st, &[(both, 5.)]), [(80, 66)]);
    assert_eq!(
        (st.rig.targets.corner_target, digits(&st.rig.pair.set)),
        (Some(80), 125)
    );
}

/// Stopped under a turn's 41 with the set speed at 80: both numbers stay in the corner.
#[test]
fn a_target_stays_in_the_corner_while_stopped() {
    let mut st = Stage::new(80.);
    let moving = turn_ahead(Source::Atc, 80., 41.);
    for _ in 0..100 {
        st.step(moving);
    }
    let stopped = Signals {
        v_ego: 0.,
        standstill: true,
        traffic: 1,
        ..moving
    };
    for i in 0..100 {
        st.step(stopped);
        let t = &st.rig.targets;
        assert_eq!(
            (t.corner_target, t.corner_set),
            (Some(41), Some(80)),
            "frame {i}"
        );
    }
    assert_eq!(st.out.unwrap().scene, Scene::TrafficLight);
}

#[test]
fn a_stopped_pair_updates_in_place_then_equality_restores_the_popup() {
    let mut st = paired();
    let stopped = Signals {
        standstill: true,
        v_ego: 0.,
        ..limited(135.)
    };
    assert_eq!(numbers(&mut st, &[(stopped, 5.)]), []);
    assert_eq!(digits(&st.rig.pair.set), 135);
    assert_eq!(numbers(&mut st, &[(limited(105.), 5.)]), [(105, 66)]);
    assert_eq!(st.rig.targets.corner_target, None);
    assert_eq!(numbers(&mut st, &[(open(110.), 5.)]), [(110, 66)]);
    assert_eq!(digits(&st.rig.pair.set), 110);
}

/// Cruise held, one slowdown without a break, only its target moves: 80 gives way to 60.
fn slowed_to(kph: i32) -> Signals {
    Signals {
        desired_speed: kph as f32,
        camera_limit: kph,
        ..limited(100.)
    }
}

/// (a) While the new target is up in the centre the old one fades from the corner and the set speed
/// slides back to the edge at its own size, without the growth of a real release. It steps aside
/// again as the new target lands.
#[test]
fn a_target_moving_while_paired_clears_the_corner_until_it_lands() {
    const CORNER_DIGIT_MAX: f32 = 40.;
    let text = |row: &[DrawnDigit]| row.iter().map(|d| d.digit).collect::<Vec<_>>();
    let mut st = Stage::new(100.);
    for _ in 0..140 {
        st.step(slowed_to(80));
    }
    let (limit, set) = by_colour(&mut st);
    assert_eq!(
        (text(&limit), text(&set)),
        (b"80".to_vec(), b"001".to_vec())
    );
    let (beside, ..) = row(&set);
    let (mut up, mut landing) = (0, 0);
    let (mut fade, mut split) = (f32::INFINITY, f32::INFINITY);
    let mut aside = 0.;
    for i in 0..160 {
        st.step(slowed_to(60));
        assert_eq!(st.rig.pair.pop, 0., "frame {i}");
        let (mut limit, set) = by_colour(&mut st);
        assert_eq!(text(&set), b"001", "frame {i}");
        let (left, size, _) = row(&set);
        assert!(size < 37.3, "frame {i}: {size}");
        if st.big() {
            up += 1;
            limit.retain(|d| d.size < CORNER_DIGIT_MAX);
            assert!(limit.is_empty() || text(&limit) == b"80", "frame {i}");
            assert!(st.rig.pair.limit_fade <= fade && st.split() <= split, "{i}");
            (fade, split) = (st.rig.pair.limit_fade, st.split());
            if up > 5 {
                assert!(limit.is_empty(), "frame {i}: {limit:?}");
            }
            if up > 12 {
                assert!(
                    (size - 37.2).abs() < 0.5 && (left - 20.).abs() < 2.,
                    "frame {i}: {left} {size}"
                );
            }
        } else if st.rig.v(F::Nm) > 0.02 {
            landing += 1;
            assert_eq!(text(&limit), b"60", "frame {i}: only the one in flight");
            assert!(st.split() >= aside - 0.08, "frame {i}");
            aside = st.split();
        }
    }
    assert!(up > 20 && landing > 5, "{up} {landing}");
    let (limit, set) = by_colour(&mut st);
    assert_eq!(
        (text(&limit), text(&set)),
        (b"60".to_vec(), b"001".to_vec())
    );
    assert!((row(&set).0 - beside).abs() < 1.);
}

/// The target may move at any moment of the first number: up, taking off, in flight or landed.
/// The old limit never lights up again in the corner and the new one always lands there.
#[test]
fn a_target_moving_at_any_moment_never_relights_the_old_one() {
    for before in 1..120 {
        let mut st = Stage::new(100.);
        for _ in 0..before {
            st.step(slowed_to(80));
        }
        let shown = |st: &mut Stage| {
            by_colour(st)
                .0
                .iter()
                .filter(|d| d.size < 40.)
                .map(|d| d.rgba[3])
                .max()
                .unwrap_or(0)
        };
        let mut last = shown(&mut st);
        for i in 0..200 {
            st.step(slowed_to(60));
            assert_eq!(st.rig.pair.pop, 0., "{before} {i}");
            if st.big() {
                let now = shown(&mut st);
                assert!(now <= last, "{before} {i}: {last} → {now}");
                last = now;
            }
        }
        assert!((st.split() - 1.).abs() < 0.01, "{before}");
        assert_eq!((st.rig.pair.limit, st.rig.pair.limit_fade), (60, 1.));
    }
}

/// (b) Through the real `director.step(limited(set))` path, turning the set speed while slowing
/// lifts it to full limit scale (`SC = 0.30`, `37.2 px`) and full alpha (`1.0`), stays inside the
/// bottom/right edges without overlapping the limit, and smoothly settles back after stopping.
#[test]
fn a_set_speed_turned_beside_a_limit_grows_then_settles() {
    const CORNER_DIGIT_MAX: f32 = 40.;
    let mut st = paired();
    let rest = DigitBoxes::paint(&mut st).0;
    let side = rest[3].size;
    let rest_alpha = rest[3].rgba[3];
    assert!((side - 24.8).abs() < 0.1, "{side}");
    // SIDE_ALPHA (0.62) * 255 * BLOOM (1.22) ≈ 193, strictly below full alpha (255).
    assert!((190..=196).contains(&rest_alpha), "{rest_alpha}");

    let mut landed = false;
    let (mut peak_size, mut peak_alpha) = (0_f32, 0_u8);
    let mut last_size = side;
    let mut settle_frames = 0;

    // Turn 131..=135 via real director.step, then hold 135 until it settles.
    for frame in 0..220 {
        let set = if frame < 20 {
            131. + (frame / 4) as f32
        } else {
            135.
        };
        st.step(limited(set));
        let nm = st.rig.v(F::Nm);
        let mut boxes = DigitBoxes::paint(&mut st).0;
        boxes.retain(|d| d.size <= CORNER_DIGIT_MAX);

        assert!(!st.big() && nm <= 0.02, "frame {frame}");
        assert!(boxes.len() > 3, "frame {frame}: missing set speed");

        if frame >= 20 && !st.big() && nm <= 0.02 {
            assert!(
                boxes.len() >= 6,
                "frame {frame}: expected limit + set speed"
            );
            let limit_right = boxes[2].right;
            let set_digits = &boxes[3..];
            let size = set_digits.iter().map(|d| d.size).fold(0., f32::max);
            let alpha = set_digits.iter().map(|d| d.rgba[3]).max().unwrap_or(0);
            for d in set_digits {
                assert!(
                    d.left > limit_right,
                    "frame {frame}: {d:?} overlaps limit at {limit_right}"
                );
                assert!(d.right <= W, "frame {frame}: right clip {d:?}");
                // Nunito Black Face::Num baseline is CY0=228 with 0.1 em descent.
                assert!(228. + d.size * 0.1 <= H, "frame {frame}: bottom clip {d:?}");
            }
            if !landed {
                landed = true;
                last_size = size;
            } else {
                assert!(
                    (size - last_size).abs() < 3.5,
                    "frame {frame}: abrupt size jump {last_size} → {size}"
                );
                last_size = size;
            }
            peak_size = peak_size.max(size);
            peak_alpha = peak_alpha.max(alpha);
            settle_frames += 1;
        }
    }

    assert!(
        landed && settle_frames > 60,
        "settle_frames={settle_frames}"
    );
    // Full lifted scale = 124 * 0.30 = 37.2, alpha = 255 (1.0).
    assert!((37.0..=37.4).contains(&peak_size), "peak_size={peak_size}");
    assert_eq!(peak_alpha, 255, "peak_alpha={peak_alpha}");
    // After stopping, settles smoothly back to rest size (24.8) and rest alpha (~158).
    let end = DigitBoxes::paint(&mut st).0;
    let end_size = end[3..].iter().map(|d| d.size).fold(0., f32::max);
    let end_alpha = end[3..].iter().map(|d| d.rgba[3]).max().unwrap_or(0);
    assert!((end_size - side).abs() < 0.3, "end_size={end_size}");
    assert!(
        (i16::from(end_alpha) - i16::from(rest_alpha)).abs() <= 3,
        "end_alpha={end_alpha}"
    );
}

/// (c) Rapidly tapping set speed while slowing produces zero `alpha == 0` blank frames in the
/// corner, under changing and steady targets.
#[test]
fn rapid_tapping_set_speed_while_slowing_never_blanks() {
    const CORNER_DIGIT_MAX: f32 = 40.;

    // 1. Target counts down while driver rapidly taps set speed every frame: target holds the
    //    centre so the corner set speed updates in place on every single frame.
    let mut st = paired();
    let mut blank_frames = 0;
    let (mut peak_size, mut peak_alpha) = (0_f32, 0_u8);
    for i in 0..30 {
        let s = Signals {
            desired_speed: 104. - (i / 3) as f32,
            ..limited(131. + i as f32)
        };
        st.step(s);
        let mut boxes = DigitBoxes::paint(&mut st).0;
        boxes.retain(|d| d.size <= CORNER_DIGIT_MAX);
        // Limit is 2-3 digits; set speed digits follow it.
        let limit_len = if st.rig.pair.limit >= 100 { 3 } else { 2 };
        let set_digits = &boxes[limit_len..];
        let visible_alpha = set_digits.iter().map(|d| d.rgba[3]).max().unwrap_or(0);
        if set_digits.is_empty() || visible_alpha == 0 {
            blank_frames += 1;
        }
        for d in set_digits {
            assert!(d.rgba[3] > 0, "frame {i}: drew alpha==0 digit {d:?}");
            peak_size = peak_size.max(d.size);
            peak_alpha = peak_alpha.max(d.rgba[3]);
        }
    }
    assert_eq!(blank_frames, 0, "in-place rapid tap had blank frames");
    assert!(peak_size > 36.0, "expected corner lift, got {peak_size}");
    assert!(peak_alpha >= 250, "expected alpha 1.0, got {peak_alpha}");

    // 2. Under a steady limit, every tap stays in the corner.
    let mut st = paired();
    for i in 0..40 {
        st.step(limited(131. + (i / 2) as f32));
        let boxes = DigitBoxes::paint(&mut st).0;
        let has_big = boxes
            .iter()
            .any(|d| d.size > CORNER_DIGIT_MAX && d.rgba[3] > 0);
        let corner_set = boxes
            .iter()
            .filter(|d| d.size <= CORNER_DIGIT_MAX)
            .skip(3)
            .any(|d| d.rgba[3] > 0);
        assert!(!has_big && corner_set, "frame {i}");
    }
}

#[test]
fn audit_landing_digits_glide_the_set_speed_aside_smoothly() {
    for (limit, set) in [(52., 60.), (31., 50.), (31., 60.), (70., 80.), (105., 130.)] {
        let mut st = Stage::new(set);
        let count = if limit >= 100. { 3 } else { 2 };
        let mut flights = 0;
        let mut last: Option<f32> = None;
        let mut steps = Vec::new();
        for _ in 0..120 {
            st.step(Signals {
                desired_speed: limit,
                camera_limit: (limit / 1.05_f32).round() as i32,
                ..limited(set)
            });
            if st.big() || st.rig.v(F::Nm) <= 0.02 {
                last = None;
                continue;
            }
            let digits = DigitBoxes::paint(&mut st).0;
            assert_eq!(digits.len(), count * 2);
            let left = digits[count..]
                .iter()
                .map(|d| d.left)
                .fold(f32::INFINITY, f32::min);
            if let Some(prev) = last {
                steps.push(left - prev);
            }
            last = Some(left);
            flights += 1;
        }
        // The row eases out and back once, with no late kick on landing.
        let moves: Vec<f32> = steps.into_iter().filter(|d| d.abs() > 0.5).collect();
        let turns = moves
            .windows(2)
            .filter(|w| w[0].signum() != w[1].signum())
            .count();
        assert!(turns <= 1, "{limit}/{set}: {moves:?}");
        assert!(flights > 5, "{limit}/{set}: {flights}");
    }
}

#[test]
fn audit_speedup_crossfades_without_blanking() {
    let mut st = Stage::new(50.);
    let mut blended = false;
    for _ in 0..45 {
        st.step(open(55.));
        let drawn = DigitBoxes::paint(&mut st).0;
        let alpha = |big| {
            drawn
                .iter()
                .filter(|d| (d.size > 50.) == big)
                .map(|d| d.rgba[3])
                .max()
                .unwrap_or(0)
        };
        assert!(alpha(false).saturating_add(alpha(true)) >= 245, "{drawn:?}");
        blended |= alpha(false) > 0 && alpha(true) > 0;
    }
    assert!(blended);
}

#[test]
fn audit_corner_digits_stay_inside_the_display() {
    let mut st = Stage::new(50.);
    let mut fading = false;
    for enabled in [false, true] {
        for _ in 0..30 {
            st.step(Signals {
                enabled,
                long_active: enabled,
                ..open(50.)
            });
            for d in DigitBoxes::paint(&mut st).0 {
                fading |= d.rgba[3] < 250;
                assert!(d.baseline + 0.02 * d.size <= H, "{d:?}");
            }
        }
    }
    assert!(fading);
    // Include the extra vertical travel of both incoming and outgoing digits.
    let mut rolled = false;
    let mut st = paired();
    for (limit, set) in [(104., 135.), (102., 130.)] {
        for _ in 0..8 {
            st.step(Signals {
                desired_speed: limit,
                ..limited(set)
            });
            rolled |= st.rolling();
            for d in DigitBoxes::paint(&mut st).0 {
                assert!(d.baseline + 0.02 * d.size <= H, "{d:?}");
            }
        }
    }
    assert!(rolled);
}

/// A warning, the pedal, hazard lights or reverse may break into a slowdown at any moment. When it
/// comes back with its number in the centre, the corner holds the set speed alone at full size, as
/// on the first time: nothing of the earlier pair stays behind or comes back.
#[test]
fn a_slowdown_back_after_an_interruption_leaves_no_small_numbers_in_the_corner() {
    const CORNER_DIGIT_MAX: f32 = 80.;
    let with = |bits: u32| Signals {
        events: Events(bits),
        ..limited(130.)
    };
    let dropped = Signals {
        long_active: false,
        ..with(Events::GAS_OVERRIDE)
    };
    let interruptions = [
        ("pedal", dropped, 4, 0),
        ("pedal, then open road", dropped, 4, 3),
        (
            "warning without cruise",
            Signals {
                enabled: false,
                long_active: false,
                lat_active: false,
                ..with(Events::FCW)
            },
            4,
            0,
        ),
        ("warning, then open road", with(Events::STEER_SAT), 40, 12),
        (
            "hazard lights",
            Signals {
                left_blinker: true,
                right_blinker: true,
                ..limited(130.)
            },
            4,
            12,
        ),
        (
            "reverse",
            Signals {
                gear: Gear::Reverse,
                ..limited(130.)
            },
            40,
            12,
        ),
    ];
    let mut centred = 0;
    for (name, by, hold, gap) in interruptions {
        // Before, during and after the flight of the first number.
        for before in [40, 68, 74, 120] {
            let mut st = Stage::new(130.);
            for (s, frames) in [(limited(130.), before), (by, hold), (open(130.), gap)] {
                for _ in 0..frames {
                    st.step(s);
                }
            }
            let (mut up, mut fade) = (0, f32::INFINITY);
            for i in 0..200 {
                st.step(limited(130.));
                if !st.big() {
                    continue;
                }
                up += 1;
                let (mut limit, set) = by_colour(&mut st);
                limit.retain(|d| d.size < CORNER_DIGIT_MAX);
                let left = st.rig.pair.limit_fade;
                assert!(left <= fade, "{name} {before} {i}: {fade} → {left}");
                fade = left;
                if up > 5 {
                    assert!(limit.is_empty(), "{name} {before} {i}: {limit:?}");
                }
                if up > 12 {
                    let (left, size, _) = row(&set);
                    assert!(
                        (size - 37.2).abs() < 0.5 && (left - 20.).abs() < 2.,
                        "{name} {before} {i}: {left} {size}"
                    );
                }
            }
            centred += usize::from(up > 40);
            // It lands as the usual pair.
            assert!((st.split() - 1.).abs() < 0.01, "{name} {before}");
            assert_eq!((st.rig.pair.limit, st.rig.pair.limit_fade), (105, 1.));
            let (limit, set) = by_colour(&mut st);
            assert_eq!((limit.len(), set.len()), (3, 3), "{name} {before}");
        }
    }
    assert!(centred >= 16, "the number came back {centred} times");
}
