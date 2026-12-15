//! Going over a speed bump: when the face bounces, when it must not, and what the bounce looks like.
use super::{
    super::{
        bump::{JoltPose, PoseSample, JOLT_SECS},
        scene::Layer,
    },
    *,
};

const CALM: (f32, f32) = (0.1, 0.01);
const HIT: (f32, f32) = (1.6, -0.12);

/// A car over a bump it was told about, with both clocks at 20 Hz.
struct Car {
    d: Director,
    now: f64,
    mono_ms: u64,
    s: Signals,
}

impl Car {
    fn new() -> Self {
        let (d, now) = settled();
        Self {
            d,
            now,
            mono_ms: 1_000_000,
            s: Signals {
                v_ego: 8.0,
                bump_guided_ns: Some((now * 1e9) as u64),
                bump_distance: 12.0,
                ..driving()
            },
        }
    }

    /// One UI frame `frame_ms` later, with a pose `pose_ms` newer than the last.
    fn step(&mut self, (acc_z, gyro_y): (f32, f32), pose_ms: u64) -> Option<f32> {
        self.mono_ms += pose_ms;
        self.s.live_pose = Some(PoseSample {
            mono_ns: self.mono_ms * 1_000_000,
            acc_z,
            gyro_y,
        });
        self.frame().overlays.bump_jolt
    }

    fn frame(&mut self) -> Output {
        self.now += DT;
        if self.s.bump_guided_ns.is_some() {
            self.s.bump_guided_ns = Some((self.now * 1e9).round() as u64);
        }
        self.d.step(self.now, self.s)
    }

    fn calm(&mut self, secs: f64) {
        for _ in 0..(secs / DT).round() as usize {
            self.step(CALM, 50);
        }
    }

    /// Whether two hits in a row make the face bounce now.
    fn bounces(&mut self) -> bool {
        self.step(CALM, 50);
        self.step(HIT, 50);
        self.step(HIT, 50).is_some()
    }
}

#[test]
fn two_consecutive_hits_bounce_once() {
    let mut car = Car::new();
    car.calm(0.5);
    assert_eq!(car.step(HIT, 50), None, "one hit is not a bump");
    assert_eq!(car.step(HIT, 50), Some(0.0));
    let mut frames = 1;
    while car.step(HIT, 50).is_some() {
        frames += 1;
    }
    assert_eq!(frames, 18, "0.9 s at 20 fps");
}

#[test]
fn single_weak_or_spread_hits_do_not_bounce() {
    for weak in [
        CALM,
        (1.29, 0.2),
        (2.0, 0.079),
        (f32::NAN, 0.2),
        (2.0, f32::INFINITY),
    ] {
        let mut car = Car::new();
        for sample in [HIT, weak, HIT, weak, weak, weak] {
            assert_eq!(car.step(sample, 50), None, "{weak:?}");
        }
    }
    let mut car = Car::new();
    assert!(car.step((1.3, 0.08), 50).is_none());
    assert!(
        car.step((-1.3, -0.08), 50).is_some(),
        "exactly at the limits"
    );

    for (gap, bounce) in [(79, true), (80, false), (100, false)] {
        let mut car = Car::new();
        car.calm(0.2);
        car.step(HIT, 50);
        assert_eq!(car.step(HIT, gap).is_some(), bounce, "{gap} ms apart");
    }
    // the same sample seen by two UI frames is still one hit, and does not break the pair
    let mut car = Car::new();
    assert_eq!(car.step(HIT, 50), None);
    assert_eq!(car.step(HIT, 0), None);
    assert_eq!(car.step(HIT, 50), Some(0.0));
    // a pair needs the sample in between
    let mut car = Car::new();
    car.step(HIT, 50);
    car.s.live_pose = None;
    car.frame();
    assert_eq!(car.step(HIT, 50), None);
}

#[test]
fn only_an_announced_bump_close_ahead_is_listened_for() {
    for (guided, distance, speed, bounce) in [
        (true, 15.0, 8.0, true),
        (true, 15.1, 8.0, false),
        (true, 0.0, 8.0, false),
        (true, f32::NAN, 8.0, false),
        (false, 12.0, 8.0, false),
        (true, 12.0, 2.0, false),
        (true, 12.0, 2.1, true),
    ] {
        let mut car = Car::new();
        car.s.bump_guided_ns = guided.then_some((car.now * 1e9) as u64);
        car.s.bump_distance = distance;
        car.s.v_ego = speed;
        assert_eq!(car.bounces(), bounce, "{guided} {distance} {speed}");
    }
}

#[test]
fn listening_outlasts_the_guidance_and_the_distance_only_for_so_long() {
    // the guidance may end up to 10 s before the bump is close
    for (secs, bounce) in [(9.5, true), (10.2, false)] {
        let mut car = Car::new();
        car.s.bump_distance = 60.0;
        car.calm(0.5);
        car.s.bump_guided_ns = None;
        car.calm(secs);
        car.s.bump_distance = 14.0;
        assert_eq!(car.bounces(), bounce, "{secs} s after the guidance");
    }
    // and the distance reads 0 up to 1.5 s before the wheels are on it
    for (secs, bounce) in [(1.3, true), (1.5, false)] {
        let mut car = Car::new();
        car.calm(0.5);
        car.s.bump_guided_ns = None;
        car.s.bump_distance = 0.0;
        car.calm(secs);
        assert_eq!(car.bounces(), bounce, "{secs} s after the distance");
    }
}

#[test]
fn cached_guidance_expires_even_with_the_distance_latch_armed() {
    for (stamp, end, bounce) in [
        (1_000_000_000, 10.999, true),
        (1_000_000_000, 11.0, true),
        (1_000_000_000, 11.000_000_001, false),
        (0, 2.0, false),
    ] {
        let mut watch = super::super::bump::BumpWatch::new();
        let mut s = Car::new().s;
        s.bump_guided_ns = Some(stamp);
        for (i, now) in [1.0, end - 0.05, end].into_iter().enumerate() {
            s.live_pose = Some(PoseSample {
                mono_ns: (now * 1e9) as u64,
                acc_z: HIT.0,
                gyro_y: HIT.1,
            });
            assert_eq!(
                watch.step(now, &s, false).is_some(),
                i == 2 && bounce,
                "{stamp} {end}"
            );
        }
    }
}

#[test]
fn the_next_bounce_waits_two_seconds() {
    let mut car = Car::new();
    assert!(car.bounces());
    for _ in 0..39 {
        assert_ne!(car.step(HIT, 50), Some(0.0));
    }
    assert_eq!(car.step(HIT, 50), Some(0.0));
}

#[test]
fn clocks_that_go_back_start_over_safely() {
    // the pose clock: the bump must be announced again, which this car keeps doing
    let mut car = Car::new();
    car.step(HIT, 50);
    car.mono_ms -= 500;
    assert_eq!(car.step(HIT, 50), None);
    assert_eq!(
        car.step(HIT, 50),
        None,
        "the sample that went back is no first hit"
    );
    assert_eq!(car.step(HIT, 50), Some(0.0));
    // a bounce already playing ends
    car.mono_ms -= 500;
    assert_eq!(car.step(CALM, 50), None);
    assert_eq!(car.step(CALM, 50), None);

    // the UI clock: no bounce carries over and the cooldown does not stick in the future
    let mut car = Car::new();
    assert!(car.bounces());
    car.now -= 4.0;
    assert_eq!(car.step(CALM, 50), None);
    car.calm(2.0);
    assert!(car.bounces());
}

#[test]
fn warnings_prevent_and_end_the_bounce() {
    let phone = Signals {
        dm_level: 1,
        dm_phone: true,
        ..driving()
    };
    let cases = [
        Signals {
            events: Events(Events::FCW),
            ..driving()
        },
        Signals {
            events: Events(Events::AEB),
            ..driving()
        },
        Signals {
            critical: true,
            ..driving()
        },
        phone,
    ];
    for warning in cases {
        let warned = |car: &Car| Signals {
            v_ego: car.s.v_ego,
            bump_guided_ns: car.s.bump_guided_ns,
            bump_distance: 12.0,
            ..warning
        };
        let mut car = Car::new();
        let calm = car.s;
        car.s = warned(&car);
        for _ in 0..10 {
            assert_eq!(car.step(HIT, 50), None, "during {warning:?}");
        }
        assert!(car.d.step(car.now + 0.01, car.s).scene.layer() <= Layer::P1);

        let mut car = Car::new();
        assert!(car.bounces());
        assert!(car.step(CALM, 50).is_some());
        car.s = warned(&car);
        let out = car.frame();
        assert_eq!(out.overlays.bump_jolt, None, "on the first frame");
        assert_eq!(targets(&out, &DAY).jolt, JoltPose::default());
        car.s = calm;
        assert_eq!(car.step(CALM, 50), None, "never resumed");
    }
    // the pose refuses it as well, whatever the director says
    for scene in Scene::ALL {
        let (mut d, now) = settled();
        let mut out = d.step(now + DT, driving());
        out.scene = scene;
        out.overlays.bump_jolt = Some(0.16);
        let still = targets(&out, &DAY).jolt == JoltPose::default();
        assert_eq!(still, scene.layer() <= Layer::P1, "{scene:?}");
    }
}

#[test]
fn losing_the_car_ends_everything() {
    for lost in [
        |s: &mut Signals| s.car_fresh = false,
        |s: &mut Signals| s.started = false,
    ] {
        let mut car = Car::new();
        assert!(car.bounces());
        lost(&mut car.s);
        assert_eq!(car.step(HIT, 50), None);
    }
}

#[test]
fn the_bounce_is_two_hops_leaning_both_ways_that_come_to_rest() {
    let at = |ms: i32| JoltPose::at(ms as f32 / 1000.0);
    let (front, rear) = (at(160), at(500));
    assert!(front.y < -9.0 && rear.y < -5.0 && rear.y > front.y);
    assert!(front.tilt > 0.02 && rear.tilt < -0.015);
    assert!(
        front.open > 0.08 && at(320).open < -0.08,
        "wide, then a wince"
    );
    for rest in [at(0), at(320), at(680), at(900)] {
        assert!(rest.y.abs() < 0.01 && rest.tilt.abs() < 0.001, "{rest:?}");
    }
    assert_eq!(at(900), JoltPose::default());
    assert_eq!(JoltPose::at(f32::NAN), JoltPose::default());
    for ms in 1..(JOLT_SECS * 1000.0) as i32 + 5 {
        let (a, b) = (at(ms - 1), at(ms));
        assert!((a.y - b.y).abs() < 0.12 && (a.tilt - b.tilt).abs() < 0.0005);
        assert!((a.open - b.open).abs() < 0.004, "{ms} ms");
    }
}

/// The drawn eyes move with the bounce, stay on screen under the bump icon and end where they were.
#[test]
fn the_drawn_eyes_hop_and_come_back() {
    let out = |age: Option<f32>| {
        let (mut d, now) = settled();
        let mut out = d.step(now + DT, driving());
        (out.scene, out.t) = (Scene::Bump, 3.5);
        out.overlays.bump_jolt = age;
        out
    };
    let height = |age: Option<f32>| {
        let mut rig = Rig::new();
        let out = out(age);
        rig.update(0.05, out.t, targets(&out, &DAY));
        let mut raster = Raster::new(W as usize, H as usize);
        let mut pen = Pen {
            draw: &mut *raster,
            ox: 0.0,
            oy: 0.0,
            s: 1.0,
            calls: 0,
        };
        Painter::new()
            .paint(&mut pen, &rig, &DAY, 1.0, None)
            .expect("paint");
        // Under the icon, between the corner HUD: only the eyes.
        let rows = (54..210).filter(|y| (160..376).any(|x| raster.px[y * raster.w + x][1] > 120.0));
        let (first, last) = rows.fold((H as usize, 0), |(a, b), y| (a.min(y), b.max(y)));
        assert!(first > 54 && first < last, "{age:?}: {first}..{last}");
        (first + last) as f32 / 2.0
    };
    let rest = height(None);
    assert_eq!(height(Some(0.0)), rest);
    assert!(height(Some(0.16)) < rest - 6.0, "the front wheels lift it");
    let rear = height(Some(0.5));
    assert!(
        rear < rest - 3.0 && rear > height(Some(0.16)),
        "the rear wheels less"
    );
    assert_eq!(height(Some(JOLT_SECS)), rest);
}

/// A bump the navigation never announced, as hard as the six of 4ce.
const STRONG: (f32, f32) = (2.0, -0.2);

fn unguided() -> Car {
    let mut car = Car::new();
    car.s.bump_guided_ns = None;
    car.s.bump_distance = 0.0;
    car
}

#[test]
fn an_unannounced_bump_needs_two_hard_hits_in_a_row() {
    let mut car = unguided();
    car.calm(0.5);
    assert_eq!(car.step(STRONG, 50), None, "one hit is not a bump");
    assert_eq!(car.step(STRONG, 50), Some(0.0));

    for weak in [
        HIT,
        (1.59, 0.3),
        (3.0, 0.179),
        (f32::NAN, 0.3),
        (3.0, f32::NAN),
    ] {
        let mut car = unguided();
        for sample in [STRONG, weak, STRONG, weak, weak, weak] {
            assert_eq!(car.step(sample, 50), None, "{weak:?}");
        }
    }
    let mut car = unguided();
    assert!(car.step((1.6, 0.18), 50).is_none());
    assert!(
        car.step((-1.6, -0.18), 50).is_some(),
        "exactly at the limits"
    );

    for (gap, bounce) in [(79, true), (80, false)] {
        let mut car = unguided();
        car.step(STRONG, 50);
        assert_eq!(car.step(STRONG, gap).is_some(), bounce, "{gap} ms apart");
    }
    for speed in [0.0, 2.0] {
        let mut car = unguided();
        car.s.v_ego = speed;
        car.step(STRONG, 50);
        assert_eq!(car.step(STRONG, 50), None, "{speed} m/s");
    }
}

#[test]
fn a_guided_hit_and_an_unguided_hit_are_no_pair() {
    let pose = |ms: u64, (acc_z, gyro_y): (f32, f32)| PoseSample {
        mono_ns: ms * 1_000_000,
        acc_z,
        gyro_y,
    };
    let mut watch = super::super::bump::BumpWatch::new();
    let mut s = Car::new().s;
    s.bump_guided_ns = Some(1_000_000_000);
    s.live_pose = Some(pose(1_000, STRONG));
    assert_eq!(watch.step(1.0, &s, false), None, "a guided hit");
    // The guidance runs out between two samples 50 ms apart.
    s.live_pose = Some(pose(1_050, STRONG));
    assert_eq!(
        watch.step(11.1, &s, false),
        None,
        "an unguided hit, not its pair"
    );
    s.live_pose = Some(pose(1_100, STRONG));
    assert_eq!(watch.step(11.15, &s, false), Some(0.0));
}

#[test]
fn an_unannounced_bump_keeps_every_guard() {
    // warnings
    let mut watch = super::super::bump::BumpWatch::new();
    let mut s = unguided().s;
    for (i, ms) in [1_000u64, 1_050, 1_100].into_iter().enumerate() {
        s.live_pose = Some(PoseSample {
            mono_ns: ms * 1_000_000,
            acc_z: STRONG.0,
            gyro_y: STRONG.1,
        });
        assert_eq!(watch.step(1.0 + i as f64 * 0.05, &s, true), None);
    }
    // the cooldown
    let mut car = unguided();
    car.step(STRONG, 50);
    assert_eq!(car.step(STRONG, 50), Some(0.0));
    for _ in 0..39 {
        assert_ne!(car.step(STRONG, 50), Some(0.0));
    }
    assert_eq!(car.step(STRONG, 50), Some(0.0));
    // the pose clock going back
    let mut car = unguided();
    car.step(STRONG, 50);
    car.mono_ms -= 500;
    assert_eq!(car.step(STRONG, 50), None);
    assert_eq!(
        car.step(STRONG, 50),
        None,
        "the sample that went back is no first hit"
    );
    assert_eq!(car.step(STRONG, 50), Some(0.0));
    // losing the car
    let mut car = unguided();
    car.step(STRONG, 50);
    car.s.car_fresh = false;
    assert_eq!(car.step(STRONG, 50), None);
}

/// The announced path keeps its softer limits next to the new one.
#[test]
fn an_announced_bump_still_bounces_on_soft_hits() {
    let mut car = Car::new();
    assert!(car.bounces());
    let mut car = unguided();
    assert!(
        !car.bounces(),
        "HIT alone is too soft without the announcement"
    );
}
