use openpilot_mici_face::{
    director::{Director, GreetingKind},
    scene::Scene,
    signals::{Gear, Signals},
    FacePlayer,
};

const DT: f64 = 0.05;

fn parked(started_time: f64) -> Signals {
    Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        started_time,
        gear: Gear::Park,
        standstill: true,
        face_detected: true,
        ..Signals::NEUTRAL
    }
}

fn settle_parked(d: &mut Director, now: &mut f64, base: Signals, secs: f64) {
    let steps = (secs / DT).round() as usize;
    for _ in 0..steps {
        *now += DT;
        d.step(*now, base);
    }
}

#[test]
fn arrival_plays_once_per_drive_and_resets_on_new_drive() {
    let mut d = Director::new();
    let mut now = 10.0;
    let base = parked(10.0);
    d.step(now, base);
    settle_parked(&mut d, &mut now, base, 2.0);

    // Rising edge triggers GreetingKind::Arrival.
    let mut arrived = base;
    arrived.arrived = true;
    now += DT;
    let first = d.step(now, arrived);
    assert_eq!(first.scene, Scene::Greeting);
    assert_eq!(first.overlays.greeting, GreetingKind::Arrival);

    // Runs for ~4.2s then returns to Ready.
    let mut stayed_arrival = 1usize;
    let mut returned = false;
    for _ in 0..100 {
        now += DT;
        let out = d.step(now, arrived);
        if out.scene == Scene::Greeting && out.overlays.greeting == GreetingKind::Arrival {
            stayed_arrival += 1;
        } else {
            returned = true;
            break;
        }
    }
    assert!(returned, "arrival must finish after its duration");
    assert!(
        (80..=88).contains(&stayed_arrival),
        "expected ~4.2s (84 frames at 20 Hz), got {stayed_arrival}"
    );

    // Toggling arrived off and back on in the same drive must not replay.
    now += DT;
    d.step(now, base);
    for _ in 0..10 {
        now += DT;
        let out = d.step(now, arrived);
        assert_ne!(out.scene, Scene::Greeting, "must not replay in same drive");
    }

    // New drive (started=false -> started=true) allows one playback again.
    let mut off = base;
    off.started = false;
    now += DT;
    d.step(now, off);
    let next_drive = parked(now + DT);
    now += DT;
    d.step(now, next_drive);
    settle_parked(&mut d, &mut now, next_drive, 1.5);
    let mut next_arrived = next_drive;
    next_arrived.arrived = true;
    now += DT;
    let again = d.step(now, next_arrived);
    assert_eq!(again.scene, Scene::Greeting);
    assert_eq!(again.overlays.greeting, GreetingKind::Arrival);
}

#[test]
fn arrival_yields_to_warnings_and_cuts_immediately() {
    let mut d = Director::new();
    let mut now = 10.0;
    let base = parked(10.0);
    d.step(now, base);
    settle_parked(&mut d, &mut now, base, 2.0);

    // Start arrival and advance to t = 1.2s (pin is big on screen).
    let mut arrived = base;
    arrived.arrived = true;
    for _ in 0..24 {
        now += DT;
        let out = d.step(now, arrived);
        assert_eq!(out.scene, Scene::Greeting);
        assert_eq!(out.overlays.greeting, GreetingKind::Arrival);
    }

    // FCW cuts arrival on the very first frame and never resumes.
    let mut fcw = arrived;
    fcw.fcw = true;
    now += DT;
    let cut = d.step(now, fcw);
    assert_eq!(cut.scene, Scene::Fcw);

    // Clearing FCW must not bring back the cut arrival.
    for _ in 0..20 {
        now += DT;
        let out = d.step(now, arrived);
        assert_ne!(out.scene, Scene::Greeting);
    }

    // Also verify arrival cannot start while a warning, hazard, or passing car is active.
    for make_blocker in [
        |s: &mut Signals| s.fcw = true,
        |s: &mut Signals| {
            s.left_blinker = true;
            s.right_blinker = true;
        },
        |s: &mut Signals| {
            s.steer_required = true;
            s.enabled = true;
        },
        |s: &mut Signals| {
            s.dm_level = 2;
        },
        |s: &mut Signals| {
            s.critical = true;
        },
    ] {
        let mut d2 = Director::new();
        let mut t = 10.0;
        let mut b = parked(10.0);
        d2.step(t, b);
        settle_parked(&mut d2, &mut t, b, 1.0);
        make_blocker(&mut b);
        t += DT;
        d2.step(t, b);
        b.arrived = true;
        t += DT;
        let out = d2.step(t, b);
        assert_ne!(out.scene, Scene::Greeting, "blocked scene must win");
    }
}

#[test]
fn arrival_stops_immediately_on_drive_or_reverse() {
    for next_gear in [Gear::Drive, Gear::Reverse, Gear::Neutral] {
        let mut d = Director::new();
        let mut now = 10.0;
        let base = parked(10.0);
        d.step(now, base);
        settle_parked(&mut d, &mut now, base, 2.0);

        let mut arrived = base;
        arrived.arrived = true;
        for _ in 0..24 {
            now += DT;
            let out = d.step(now, arrived);
            assert_eq!(out.scene, Scene::Greeting);
            assert_eq!(out.overlays.greeting, GreetingKind::Arrival);
        }

        // Shifting out of Park cancels arrival immediately on the same tick.
        let mut shifted = arrived;
        shifted.gear = next_gear;
        now += DT;
        let out = d.step(now, shifted);
        assert_ne!(
            out.scene,
            Scene::Greeting,
            "shifting to {next_gear:?} must cut arrival at once"
        );

        // Returning to Park does not resume the cancelled arrival.
        now += DT;
        let back = d.step(now, arrived);
        assert_ne!(back.scene, Scene::Greeting);
    }
}

#[test]
fn arrival_does_not_overlap_startup_greeting() {
    let mut d = Director::new();
    let mut now = 10.0;
    let mut s = parked(10.0);
    s.local_hour = Some(9); // Morning startup greeting (3.0s)

    let first = d.step(now, s);
    assert_eq!(first.scene, Scene::Greeting);
    assert_eq!(first.overlays.greeting, GreetingKind::Morning);

    // Rising arrived mid-startup-greeting must not interrupt or replace it.
    s.arrived = true;
    for _ in 0..10 {
        now += DT;
        let out = d.step(now, s);
        assert_eq!(out.scene, Scene::Greeting);
        assert_eq!(out.overlays.greeting, GreetingKind::Morning);
    }
}

#[test]
fn arrival_preserves_30s_park_sleep_and_stops_on_drive_end() {
    let mut d = Director::new();
    let mut now = 10.0;
    let base = parked(10.0);
    d.step(now, base);

    // Play arrival at t = 1s in Park.
    settle_parked(&mut d, &mut now, base, 1.0);
    let mut arrived = base;
    arrived.arrived = true;
    now += DT;
    let out = d.step(now, arrived);
    assert_eq!(out.scene, Scene::Greeting);
    assert_eq!(out.overlays.greeting, GreetingKind::Arrival);

    // Stay in Park past 30s; 30s Park sleep must still activate on schedule.
    let mut slept = false;
    for _ in 0..640 {
        now += DT;
        if d.step(now, arrived).overlays.park_sleep_secs.is_some() {
            slept = true;
            break;
        }
    }
    assert!(slept, "30s Park sleep must still trigger after arrival");

    // Drive end mid-arrival cancels cleanly.
    let mut face = FacePlayer::new();
    let base2 = parked(50.0);
    face.step(0.0, &base2);
    for _ in 0..20 {
        face.step(DT, &base2);
    }
    let mut arr2 = base2;
    arr2.arrived = true;
    for _ in 0..20 {
        assert_eq!(face.step(DT, &arr2).scene, Scene::Greeting);
    }
    let mut off = arr2;
    off.started = false;
    let ended = face.step(DT, &off);
    assert_ne!(ended.scene, Scene::Greeting);
}
