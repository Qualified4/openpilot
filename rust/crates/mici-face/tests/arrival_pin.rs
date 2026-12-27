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

    // Runs for ~4.8s then returns to Ready.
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
        (92..=100).contains(&stayed_arrival),
        "expected ~4.8s (96 frames at 20 Hz), got {stayed_arrival}"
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

#[test]
fn b2_300_latch_rule_boundaries_and_stale_safety() {
    let drive_sig = |started_time: f64, gear: Gear, v_ego: f32, navi_route: u8| Signals {
        car_seen: true,
        car_fresh: true,
        started: true,
        started_time,
        gear,
        standstill: v_ego < 0.1,
        v_ego,
        face_detected: true,
        navi_route,
        ..Signals::NEUTRAL
    };

    // 1. Distance < 200 m (e.g. 150 m) must NOT trigger even with route 2 -> 1 -> P.
    {
        let mut d = Director::new();
        let mut now = 10.0;
        let s_drive = drive_sig(10.0, Gear::Drive, 10.0, 2);
        d.step(now, s_drive);
        // 15 s * 10 m/s = 150 m (< 200 m)
        for _ in 0..300 {
            now += DT;
            d.step(now, s_drive);
        }
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 1));
        now += DT;
        let out = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 1));
        assert_ne!(out.scene, Scene::Greeting, "<200m must not trigger");
    }

    // 2. route=0 (unknown/stale) must NOT count as leaving guidance.
    {
        let mut d = Director::new();
        let mut now = 10.0;
        let s_drive = drive_sig(10.0, Gear::Drive, 10.0, 2);
        d.step(now, s_drive);
        for _ in 0..500 {
            now += DT;
            d.step(now, s_drive); // 250 m
        }
        for _ in 0..40 {
            now += DT;
            d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 0)); // stale only, never 1 or 3
        }
        now += DT;
        let out = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 0));
        assert_ne!(out.scene, Scene::Greeting, "route=0 alone must not leave guidance");
    }

    // 3. Left guidance (route=3), becomes stale (0) mid-wait, P at +283s triggers immediately;
    //    parking readjustment (P -> R -> P) must not trigger a second time.
    {
        let mut d = Director::new();
        let mut now = 10.0;
        let s_drive = drive_sig(10.0, Gear::Drive, 10.0, 2);
        d.step(now, s_drive);
        for _ in 0..500 {
            now += DT;
            d.step(now, s_drive); // 250 m
        }
        // Leave guidance via recalculating (3)
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 1.0, 3));
        // Advance 282.9 s with route=0 (stale continues timer)
        for _ in 0..5658 {
            now += DT;
            d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 0));
        }
        // Shift into Park at ~283 s -> immediate trigger on the same tick!
        now += DT;
        let p1 = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 0));
        assert_eq!(p1.scene, Scene::Greeting);
        assert_eq!(p1.overlays.greeting, GreetingKind::Arrival);

        // Parking readjustment: R then back to P -> must NOT replay!
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Reverse, 0.5, 0));
        now += DT;
        let p2 = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 0));
        assert_ne!(p2.scene, Scene::Greeting, "readjustment P must not replay");
    }

    // 4. Returning to guiding (2) cancels and resets the 300 s window; >300 s does not trigger.
    {
        let mut d = Director::new();
        let mut now = 10.0;
        let s_drive = drive_sig(10.0, Gear::Drive, 10.0, 2);
        d.step(now, s_drive);
        for _ in 0..500 {
            now += DT;
            d.step(now, s_drive); // 250 m
        }
        // Leave guidance, wait 250 s, then return to guiding (2) -> resets timer.
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 1.0, 1));
        for _ in 0..5000 {
            now += DT;
            d.step(now, drive_sig(10.0, Gear::Drive, 1.0, 1));
        }
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 1.0, 2)); // back to guiding
        // Leave again and wait 301 s (> 300 s) -> must NOT trigger.
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 1.0, 1));
        for _ in 0..6020 {
            now += DT;
            d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 1));
        }
        now += DT;
        let out = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 1));
        assert_ne!(out.scene, Scene::Greeting, ">300s must not trigger");
    }

    // 5. Screen-off gap (> MAX_GAP) while already in Park must not trigger on stale state;
    //    ignition OFF mid-greeting never resumes on next ignition.
    {
        let mut d = Director::new();
        let mut now = 10.0;
        let s_drive = drive_sig(10.0, Gear::Drive, 10.0, 2);
        d.step(now, s_drive);
        for _ in 0..500 {
            now += DT;
            d.step(now, s_drive);
        }
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 1));
        // Screen off for 10 s (> MAX_GAP) and wakes up already in Park -> must not fire.
        now += 10.0;
        let wake_p = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 1));
        assert_ne!(wake_p.scene, Scene::Greeting, "gap wake in P must not fire");

        // Now shift D -> P cleanly to start greeting, cut ignition mid-greeting, restart ignition.
        now += DT;
        d.step(now, drive_sig(10.0, Gear::Drive, 0.0, 1));
        now += DT;
        let started = d.step(now, drive_sig(10.0, Gear::Park, 0.0, 1));
        assert_eq!(started.scene, Scene::Greeting);
        assert_eq!(started.overlays.greeting, GreetingKind::Arrival);

        let mut off = drive_sig(10.0, Gear::Park, 0.0, 1);
        off.started = false;
        now += DT;
        d.step(now, off);
        now += DT;
        let next_ign = d.step(now, drive_sig(now, Gear::Park, 0.0, 1));
        assert_ne!(next_ign.scene, Scene::Greeting, "cut greeting must not resume on next ignition");
    }
}

#[test]
#[ignore = "replays 6 real rlog routes exported by card through Director"]
fn replay_six_real_routes_through_director() {
    use std::path::Path;
    let dir = Path::new("/tmp/orca-scratch-cavin-arrival/replays");
    let cases = [
        ("000004a6", 1usize),
        ("000004b3", 1),
        ("000004b7", 1),
        ("000004ec", 1),
        ("000004bc", 1),
        ("000004aa", 0),
    ];
    for (tag, expected_triggers) in cases {
        let text = std::fs::read_to_string(dir.join(format!("{tag}.tsv")))
            .unwrap_or_else(|e| panic!("missing {tag}.tsv: {e}"));
        let mut d = Director::new();
        let mut triggers = Vec::new();
        let mut in_arrival = false;
        for line in text.lines() {
            let mut cols = line.split('\t');
            let secs: f64 = cols.next().unwrap().parse().unwrap();
            let gear_u8: u8 = cols.next().unwrap().parse().unwrap();
            let v_ego: f32 = cols.next().unwrap().parse().unwrap();
            let navi_route: u8 = cols.next().unwrap().parse().unwrap();
            let gear = match gear_u8 {
                1 => Gear::Park,
                2 => Gear::Drive,
                3 => Gear::Reverse,
                4 => Gear::Neutral,
                _ => Gear::Other,
            };
            let s = Signals {
                car_seen: true,
                car_fresh: true,
                started: true,
                started_time: 10.0,
                gear,
                standstill: v_ego.abs() < 0.1,
                v_ego,
                face_detected: true,
                navi_route,
                ..Signals::NEUTRAL
            };
            let out = d.step(10.0 + secs, s);
            let now_arr =
                out.scene == Scene::Greeting && out.overlays.greeting == GreetingKind::Arrival;
            if now_arr && !in_arrival {
                triggers.push(secs);
            }
            in_arrival = now_arr;
        }
        eprintln!("Director replay {tag}: triggers={} at {triggers:?}", triggers.len());
        assert_eq!(
            triggers.len(),
            expected_triggers,
            "{tag}: expected {expected_triggers} arrival triggers, got {:?}",
            triggers
        );
    }
}
