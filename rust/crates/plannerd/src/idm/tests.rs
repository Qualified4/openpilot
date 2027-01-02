//! The engine with a simple car: dead time, one lag, no other controller.
use super::*;
use std::collections::VecDeque;

const DT: f64 = 0.05;
const FAST: f64 = 0.30;
const USUAL: f64 = 0.46;
const SLOW: f64 = 0.82;

struct Scene {
    level: usize,
    /// Dead time and lag together, s.
    response: f64,
    gap: f64,
    speed: f64,
    cruise: f64,
    seconds: f64,
}

#[derive(Clone, Copy, Debug)]
struct Row {
    time: f64,
    gap: f64,
    speed: f64,
    accel: f64,
    lead: f64,
    plan: Plan,
}

fn lead_at(gap: f64, speed: f64, accel: f64, ego: f64) -> Lead {
    Lead {
        status: true,
        radar: true,
        radar_track_id: 1,
        d_rel: gap,
        v_lead: speed,
        v_rel: speed - ego,
        a_lead_k: accel,
        ..Lead::default()
    }
}

fn frame<'a>(leads: [&'a Lead; 2], speed: f64, accel: f64, level: usize, cruise: f64) -> Input<'a> {
    Input {
        leads,
        fresh: true,
        speed,
        measured_accel: accel,
        driver: false,
        level,
        hdp: false,
        cap: SpeedCap {
            speed: cruise,
            ahead: None,
            floor: -1.,
            accel_max: 1.5,
        },
        stop_line: None,
        credit: [0.; NODES],
        lane_change: false,
        curvature: 0.,
    }
}

/// `lead`: speed of the lead over time. radard sees its acceleration 0.2 s late.
fn drive(scene: &Scene, lead: impl Fn(f64) -> f64) -> Vec<Row> {
    let mut engine = Engine::new(DT);
    let none = Lead::default();
    let (dead, lag) = (scene.response * 0.6, scene.response * 0.4);
    let mut sent = VecDeque::from(vec![0.; (dead / DT).round() as usize + 1]);
    let (mut gap, mut v, mut a, mut seen) = (scene.gap, scene.speed, 0., 0.);
    let steps = (scene.seconds / DT) as usize;
    (0..steps)
        .map(|i| {
            let time = i as f64 * DT;
            let u = lead(time);
            seen += ((lead(time + DT) - u) / DT - seen) * DT / 0.2;
            let first = lead_at(gap, u, seen, v);
            let plan = engine.update(&frame([&first, &none], v, a, scene.level, scene.cruise));
            // StopReq holds the car below 0.18 m/s, as in card.
            let held = plan.stop && v < 0.18;
            sent.push_back(if held { -0.5 } else { plan.request });
            let request = sent.pop_front().unwrap();
            a += (request - a) * (1. - (-DT / lag).exp());
            let next = (v + a * DT).max(0.);
            if next == 0. {
                a = a.max(0.);
            }
            let row = Row {
                time,
                gap,
                speed: v,
                accel: a,
                lead: u,
                plan,
            };
            gap += (lead(time) + lead(time + DT)) / 2. * DT - (v + next) / 2. * DT;
            v = next;
            row
        })
        .collect()
}

/// Seconds from the last time at `speed` until the car stands.
fn below(rows: &[Row], speed: f64, of: impl Fn(&Row) -> f64) -> f64 {
    let stand = rows.iter().position(|r| of(r) < 0.05).expect("stands");
    let from = rows[..stand]
        .iter()
        .rposition(|r| of(r) >= speed)
        .expect("fast before");
    (stand - from) as f64 * DT
}

fn least_gap(rows: &[Row]) -> f64 {
    rows.iter().map(|r| r.gap).fold(f64::INFINITY, f64::min)
}

const KPH: f64 = 1. / 3.6;

#[test]
fn the_gap_settles_on_the_curve_of_every_level() {
    for level in 0..4 {
        for kph in [30., 60., 80., 110.] {
            let want = spacing::gap(level, kph * KPH);
            let rows = drive(
                &Scene {
                    level,
                    response: USUAL,
                    gap: want + 3.,
                    speed: kph * KPH,
                    cruise: 50.,
                    seconds: 60.,
                },
                |_| kph * KPH,
            );
            let last = &rows[rows.len() - 200..];
            let mean = last.iter().map(|r| r.gap).sum::<f64>() / 200.;
            assert!((mean - want).abs() < 0.5, "{level} {kph}: {mean} {want}");
        }
    }
}

#[test]
fn a_standing_car_100_m_ahead_is_not_crept_up_to() {
    for kph in [30., 50.] {
        let rows = drive(
            &Scene {
                level: 0,
                response: USUAL,
                gap: 100.,
                speed: kph * KPH,
                cruise: kph * KPH,
                seconds: 60.,
            },
            |_| 0.,
        );
        let creep = below(&rows, 10. * KPH, |r| r.speed);
        let gap = rows[rows.len() - 1].gap;
        println!("standing lead from {kph} km/h: {creep:.2} s, gap {gap:.2} m");
        assert!(creep <= 5.5, "{kph}: {creep}");
        assert!((2.8..=4.2).contains(&gap), "{kph}: {gap}");
    }
}

#[test]
fn a_stop_behind_a_moving_lead_takes_no_longer_than_its_own() {
    for seconds in [3., 6., 15.] {
        let slow = 10. * KPH;
        // 27 km/h, down to 10 km/h at 1 m/s2, then to a stand in the given time.
        let first = (27. * KPH - slow) / 1.;
        let lead = |t: f64| {
            let t = t - 5.;
            if t < first {
                (27. * KPH - t.max(0.)).max(slow)
            } else {
                (slow * (1. - (t - first) / seconds)).max(0.)
            }
        };
        let rows = drive(
            &Scene {
                level: 0,
                response: USUAL,
                gap: 10.,
                speed: 30. * KPH,
                cruise: 60. * KPH,
                seconds: 50.,
            },
            lead,
        );
        let (own, of_lead) = (
            below(&rows, slow, |r| r.speed),
            below(&rows, slow, |r| r.lead),
        );
        println!(
            "lead stands in {seconds} s: lead {of_lead:.2} s, car {own:.2} s, least gap {:.2} m",
            least_gap(&rows)
        );
        assert!(own <= of_lead + 1. + DT, "{seconds}: {own} {of_lead}");
        assert!(least_gap(&rows) > 2., "{seconds}");
    }
}

#[test]
fn no_response_time_makes_the_car_rock() {
    for response in [FAST, USUAL, SLOW] {
        for level in 0..4 {
            let speed = 60. * KPH;
            let rows = drive(
                &Scene {
                    level,
                    response,
                    gap: spacing::gap(level, speed) + 4.,
                    speed: speed - 1.5,
                    cruise: 120. * KPH,
                    seconds: 60.,
                },
                |_| speed,
            );
            let end = &rows[400..];
            let swing = end
                .iter()
                .map(|r| r.accel)
                .fold(f64::NEG_INFINITY, f64::max)
                - end.iter().map(|r| r.accel).fold(f64::INFINITY, f64::min);
            let signs: Vec<f64> = rows
                .iter()
                .map(|r| r.plan.request)
                .filter(|r| r.abs() > 0.03)
                .map(f64::signum)
                .collect();
            let turns = signs.windows(2).filter(|w| w[0] != w[1]).count();
            println!(
                "response {response} level {level}: turns {turns}, swing after 20 s {swing:.3}"
            );
            assert!(
                turns <= 3 && swing < 0.1,
                "{response} {level}: {turns} {swing}"
            );
        }
    }
}

#[test]
fn a_lead_that_brakes_at_3_is_never_touched() {
    for (kph, gap) in [(72., 17.), (85., 22.8), (50., spacing::gap(0, 50. * KPH))] {
        for response in [USUAL, SLOW] {
            let rows = drive(
                &Scene {
                    level: 0,
                    response,
                    gap,
                    speed: kph * KPH,
                    cruise: 90. * KPH,
                    seconds: 20.,
                },
                |t| (kph * KPH - 3. * (t - 2.).max(0.)).max(0.),
            );
            println!(
                "lead -3 from {kph} km/h, response {response}: {:.2} m",
                least_gap(&rows)
            );
            assert!(
                least_gap(&rows) > 0.3,
                "{kph} {response}: {}",
                least_gap(&rows)
            );
        }
    }
}

#[test]
fn a_start_follows_the_lead_at_once() {
    let rows = drive(
        &Scene {
            level: 0,
            response: USUAL,
            gap: 3.5,
            speed: 0.,
            cruise: 60. * KPH,
            seconds: 20.,
        },
        |t| (t - 3.).clamp(0., 8.),
    );
    let at = |is: &dyn Fn(&Row) -> bool| rows.iter().find(|r| is(r)).unwrap().time;
    let leaves = at(&|r| r.lead > 0.3);
    let released = rows
        .iter()
        .find(|r| r.time > 3. && !r.plan.stop)
        .unwrap()
        .time
        - leaves;
    let moves = at(&|r| r.time > 3. && r.speed > 0.1) - leaves;
    println!("released after {released:.2} s, moves after {moves:.2} s");
    assert!(released <= 0.3 && moves <= 1.2);
    let again = rows
        .iter()
        .filter(|r| r.time > leaves + 0.5)
        .any(|r| r.plan.stop);
    assert!(!again, "must not stop again");
}

fn follow(engine: &mut Engine, frames: usize, input: &Input<'_>) -> Plan {
    (0..frames).map(|_| engine.update(input)).last().unwrap()
}

#[test]
fn a_lost_lead_delays_the_acceleration_once() {
    let (near, none) = (lead_at(spacing::gap(0, 15.), 15., 0., 15.), Lead::default());
    let mut engine = Engine::new(DT);
    follow(&mut engine, 60, &frame([&near, &none], 15., 0., 0, 30.));
    let open = frame([&none, &none], 15., 0., 0, 30.);
    for _ in 0..19 {
        let plan = engine.update(&open);
        assert!(
            plan.request < 0.01 && plan.log.hold == Hold::LeadLost,
            "{:?}",
            plan.log
        );
    }
    assert!(follow(&mut engine, 20, &open).request > 0.2);

    // Cars that take turns as a far lead do not start the pause over and over.
    let mut engine = Engine::new(DT);
    let far = [lead_at(45., 15., 0., 15.), lead_at(60., 15., 0., 15.)];
    let last = (0..60)
        .map(|i| engine.update(&frame([&far[i / 5 % 2], &none], 15., 0., 0, 30.)))
        .last()
        .unwrap();
    assert!(last.request > 0.2);
}

#[test]
fn a_followed_second_lead_takes_over_without_a_pause() {
    let none = Lead::default();
    let (one, two) = (
        lead_at(spacing::gap(0, 15.), 15., 0., 15.),
        lead_at(32., 15., 0., 15.),
    );
    let mut engine = Engine::new(DT);
    follow(&mut engine, 60, &frame([&one, &two], 15., 0., 0, 30.));
    let plan = follow(&mut engine, 5, &frame([&two, &none], 15., 0., 0, 30.));
    assert!(!matches!(plan.log.hold, Hold::LeadLost | Hold::Curve));
}

#[test]
fn a_lead_lost_in_a_bend_waits_for_the_end_of_the_bend() {
    let (near, none) = (lead_at(spacing::gap(0, 15.), 15., 0., 15.), Lead::default());
    let mut engine = Engine::new(DT);
    follow(&mut engine, 60, &frame([&near, &none], 15., 0., 0, 30.));
    let bend = Input {
        curvature: 0.01,
        ..frame([&none, &none], 15., 0., 0, 30.)
    };
    assert_eq!(follow(&mut engine, 50, &bend).log.hold, Hold::Curve);
    assert_ne!(follow(&mut engine, 15, &bend).log.hold, Hold::Curve);
}

#[test]
fn missing_input_is_carried_on_then_slowed_down() {
    let none = Lead::default();
    let near = lead_at(30., 15., 0., 15.);
    let mut engine = Engine::new(DT);
    let seen = frame([&near, &none], 15., 0., 0, 30.);
    follow(&mut engine, 60, &seen);
    let blind = Input {
        fresh: false,
        leads: [&none, &none],
        ..seen
    };
    assert_eq!(follow(&mut engine, 6, &blind).log.status, Status::Held);
    let plan = follow(&mut engine, 12, &blind);
    assert!(plan.log.status == Status::Lost && plan.request <= 0.);
    assert!(!plan.warning, "no alarm before the car slows down");
    let plan = follow(&mut engine, 30, &blind);
    assert!((plan.request + 0.5).abs() < 0.2 && plan.warning);
    assert!(!follow(&mut engine, 1, &seen).warning);
    let driver = Input {
        driver: true,
        ..blind
    };
    assert!(!follow(&mut engine, 60, &driver).warning);
}

#[test]
fn broken_numbers_never_reach_the_request() {
    let none = Lead::default();
    let near = lead_at(30., 15., 0., 15.);
    let mut engine = Engine::new(DT);
    let good = frame([&near, &none], 15., 0., 0, 30.);
    follow(&mut engine, 40, &good);
    let broken = Lead {
        v_lead: f64::NAN,
        ..near
    };
    for input in [
        Input {
            speed: f64::NAN,
            ..frame([&near, &none], 15., 0., 0, 30.)
        },
        frame([&broken, &none], 15., 0., 0, 30.),
        Input {
            stop_line: Some(f64::NAN),
            ..frame([&near, &none], 15., 0., 0, 30.)
        },
        frame([&near, &none], 15., f64::NAN, 0, f64::NAN),
    ] {
        for _ in 0..40 {
            let plan = engine.update(&input);
            assert!(plan.request.is_finite() && plan.speed.is_finite() && plan.request <= 1.5);
        }
        assert!(follow(&mut engine, 20, &good).request.abs() < 1.);
    }
}

#[test]
fn a_wider_setting_opens_the_gap_without_the_brake() {
    let speed = 22.;
    let mut engine = Engine::new(DT);
    let none = Lead::default();
    let (mut gap, mut v) = (spacing::gap(0, speed), speed);
    let mut least = 0_f64;
    for i in 0..1200 {
        let lead = lead_at(gap, speed, 0., v);
        let level = if i < 100 { 0 } else { 3 };
        let plan = engine.update(&frame([&lead, &none], v, 0., level, 30.));
        least = least.min(plan.request);
        v += plan.request * DT;
        gap += (speed - v) * DT;
    }
    assert!(least > -0.3, "{least}");
    assert!(gap > spacing::gap(1, speed), "{gap}");
}

#[test]
fn a_released_pedal_goes_on_from_the_car() {
    let none = Lead::default();
    let near = lead_at(25., 15., 0., 15.);
    let mut engine = Engine::new(DT);
    let pressed = Input {
        driver: true,
        ..frame([&near, &none], 15., -1.2, 0, 30.)
    };
    assert_eq!(follow(&mut engine, 20, &pressed).request, -1.2);
    let first = engine.update(&frame([&near, &none], 15., -1.2, 0, 30.));
    assert!((first.request + 1.2).abs() <= 0.25 + 1e-9);
}

#[test]
fn a_red_light_is_left_to_the_driver() {
    let none = Lead::default();
    let mut engine = Engine::new(DT);
    let (mut v, mut left) = (12., 90.);
    for _ in 0..1200 {
        let plan = engine.update(&Input {
            stop_line: Some(left),
            ..frame([&none, &none], v, 0., 0, 14.)
        });
        v = f64::max(
            v + if plan.stop && v < 0.18 {
                -0.5
            } else {
                plan.request
            } * DT,
            0.,
        );
        left -= v * DT;
    }
    assert!(v == 0. && left.abs() < 1., "{left}");
    let far = Input {
        stop_line: Some(left + 6.),
        ..frame([&none, &none], 0., 0., 0, 14.)
    };
    assert!(follow(&mut engine, 40, &far).stop);
    assert!(!follow(&mut engine, 2, &frame([&none, &none], 0., 0., 0, 14.)).stop);
}

/// Prints the time of one update: `cargo test --release -- --nocapture --ignored idm_time`.
#[test]
#[ignore = "measures time"]
fn idm_time() {
    let mut engine = Engine::new(DT);
    let mut spent: Vec<f64> = (0..60_000)
        .map(|i| {
            let wave = (f64::from(i) * 0.01).sin();
            let leads = [
                lead_at(20. + wave, 15. + wave, wave, 15.),
                lead_at(40., 16., 0., 15.),
            ];
            let input = Input {
                stop_line: Some(80. + wave),
                ..frame([&leads[0], &leads[1]], 15., 0., 0, 30.)
            };
            let start = std::time::Instant::now();
            std::hint::black_box(engine.update(&input));
            start.elapsed().as_secs_f64() * 1e6
        })
        .collect();
    spent.sort_by(f64::total_cmp);
    let mean = spent.iter().sum::<f64>() / spent.len() as f64;
    println!(
        "mean {mean:.1} us, p99 {:.1} us, max {:.1} us",
        spent[59_400], spent[59_999]
    );
}

/// Requests and speeds on the way to a curve that navigation announces `seen` metres ahead. The
/// answer of the car is the usual one.
fn approach(speed: f64, curve: f64, seen: f64) -> Vec<[f64; 3]> {
    let mut engine = Engine::new(DT);
    let none = Lead::default();
    let mut sent = VecDeque::from(vec![0.; 6]);
    let (mut x, mut v, mut a) = (0., speed, 0.);
    let mut rows = Vec::new();
    while x < seen {
        let mut input = frame([&none, &none], v, a, 0, speed);
        input.cap.ahead = Some(SpeedAhead {
            distance: seen - x,
            speed: curve,
        });
        sent.push_back(engine.update(&input).request);
        let request = sent.pop_front().unwrap();
        a += (request - a) * (1. - (-DT / 0.18).exp());
        rows.push([x, v, *sent.back().unwrap()]);
        x += v * DT;
        v += a * DT;
    }
    rows
}

#[test]
fn a_curve_on_the_route_is_reached_gently_and_with_the_braking_done() {
    for (from, to) in [(80., 60.), (76., 59.), (60., 38.), (90., 72.)] {
        let rows = approach(from * KPH, to * KPH, 250.);
        let [_, v, request] = *rows.last().unwrap();
        let least = rows.iter().map(|r| r[2]).fold(0., f64::min);
        assert!((v / KPH - to).abs() < 2., "{from} {to}: {}", v / KPH);
        assert!(request > -0.2, "{from} {to}: {request} at the curve");
        assert!(least > -0.65, "{from} {to}: {least}");
    }
    // Far from the curve nothing happens yet.
    assert!(approach(60. * KPH, 38. * KPH, 250.)[0][2].abs() < 0.05);
}

#[test]
fn a_curve_seen_late_is_never_braked_for_harder_than_1() {
    // 80 to 60 km/h over the 65 m that are left before the last second would need 1.65 m/s2.
    let rows = approach(80. * KPH, 60. * KPH, 82.);
    let least = rows.iter().map(|r| r[2]).fold(0., f64::min);
    assert!((-1.1..-0.9).contains(&least), "{least}");
    assert!(rows.last().unwrap()[1] < 69. * KPH);
    // The curve of the other branch, seen at the fork.
    let least = approach(100. * KPH, 40. * KPH, 60.)
        .iter()
        .map(|r| r[2])
        .fold(0., f64::min);
    assert!(least > -1.1, "{least}");
    // carrot-man lowers the set speed for the same curve. That way must not brake harder either.
    let least = |announced: bool| {
        let none = Lead::default();
        let mut input = frame([&none, &none], 100. * KPH, 0., 0, 50. * KPH);
        input.cap.floor = SpeedCap::floor(true, announced);
        input.cap.ahead = Some(SpeedAhead {
            distance: 60.,
            speed: 40. * KPH,
        });
        let mut engine = Engine::new(DT);
        (0..40)
            .map(|_| engine.update(&input).request)
            .fold(0., f64::min)
    };
    assert!(least(true) > -1.1, "{}", least(true));
    assert!(least(false) < -1.5, "{}", least(false));
}

#[test]
fn a_speed_cap_without_a_place_works_as_before() {
    let cap = |ahead| {
        let none = Lead::default();
        let mut input = frame([&none, &none], 20., 0., 0, 15.);
        input.cap.ahead = ahead;
        Engine::new(DT).update(&input).request
    };
    let far = SpeedAhead {
        distance: 250.,
        speed: 14.,
    };
    assert_eq!(cap(None), cap(Some(far)));
}

/// Seconds until the brake is off, and until the car drives, once the road is `lead` and 90 km/h are
/// set. Before, something else than a lead has made the engine brake.
fn release(engine: &mut Engine, speed: f64, brake: f64, lead: &Lead) -> [f64; 2] {
    let none = Lead::default();
    let mut sent = VecDeque::from(vec![brake; 6]);
    let (mut v, mut a) = (speed, brake);
    let rows: Vec<f64> = (0..100)
        .map(|_| {
            let input = frame([lead, &none], v, a, 0, 90. * KPH);
            let request = engine.update(&input).request;
            sent.push_back(request);
            a += (sent.pop_front().unwrap() - a) * (1. - (-DT / 0.18).exp());
            v += a * DT;
            request
        })
        .collect();
    let first = |at: f64| rows.iter().position(|r| *r >= at).unwrap() as f64 * DT;
    [first(0.), first(0.01)]
}

#[test]
fn a_brake_without_a_lead_is_let_go_of_within_a_second() {
    let speed = 35. * KPH;
    let none = Lead::default();
    // The experimental mode has braked.
    let after_blended = |lead: &Lead| {
        let mut engine = Engine::new(DT);
        engine.restart(-2.5);
        release(&mut engine, speed, -2.5, lead)
    };
    // This engine has braked for a red light that is gone. The plan names that `e2e`, too.
    let after_line = |lead: &Lead| {
        let mut engine = Engine::new(DT);
        let line = Input {
            stop_line: Some(16.),
            ..frame([lead, &none], speed, 0., 0, 90. * KPH)
        };
        let brake = follow(&mut engine, 12, &line).request;
        assert!(brake < -2., "{brake}");
        release(&mut engine, speed, brake, lead)
    };
    let far = lead_at(40., 15., 0., speed);
    let seen = [
        after_blended(&none),
        after_blended(&far),
        after_line(&none),
        after_line(&far),
    ];
    println!("brake off and drive after, s: {seen:.2?}");
    for [off, drive] in seen {
        assert!(off <= 1. && drive <= off + ONE_FRAME, "{off} {drive}");
    }
}

/// The release ends at zero, and the next frame drives. With room for rounding, s.
const ONE_FRAME: f64 = DT + 1e-9;

/// The rate limit around zero holds behind a lead, but not once more than 1 m/s2 is needed.
#[test]
fn the_engine_brakes_at_once_when_it_must() {
    let steepest = |gap: f64, lead_speed: f64| {
        let mut engine = Engine::new(DT);
        let far = lead_at(200., 20., 0., 20.);
        let none = Lead::default();
        follow(&mut engine, 60, &frame([&far, &none], 20., 0., 0, 20.));
        let near = lead_at(gap, lead_speed, 0., 20.);
        let input = frame([&near, &none], 20., 0., 0, 20.);
        let mut last = engine.shaper.request;
        let (mut need, mut rate) = (0., 0_f64);
        for _ in 0..4 {
            let plan = engine.update(&input);
            need = plan.log.need;
            rate = rate.max((last - plan.request) / DT);
            last = plan.request;
        }
        (need, rate)
    };
    let (need, rate) = steepest(30., 18.);
    assert!(
        need < 1. && rate > 0.1 && rate <= 0.55 + 1e-9,
        "{need} {rate}"
    );
    let (need, rate) = steepest(35., 10.);
    assert!(need > 1. && rate > 1., "{need} {rate}");
}

#[test]
fn an_opening_gap_does_not_lose_drive_as_launch_speed_rises() {
    for kph in [15., 25., 40., 60.] {
        let speed = kph * KPH;
        let rows = drive(
            &Scene {
                level: 0,
                response: USUAL,
                gap: spacing::gap(0, speed),
                speed,
                cruise: 100. * KPH,
                seconds: 14.,
            },
            |t| speed + (1.8 * (t - 2.)).clamp(0., 7.2),
        );
        let at = |seconds: f64| rows[(seconds / DT) as usize];
        let peak = rows.iter().map(|r| r.gap).fold(0., f64::max);
        println!(
            "{kph} km/h: {:.2} at 4 s, {:.2} at 5 s, peak gap {peak:.2} m",
            at(4.).plan.request,
            at(5.).plan.request
        );
        assert!(at(5.).plan.request > 1., "{kph}: {:?}", at(5.));
        assert!(rows.iter().all(|r| r.plan.request <= 1.5 && !r.plan.stop));
    }
}

#[test]
fn a_lead_that_changes_its_mind_on_launch_still_has_room_to_stop() {
    for response in [FAST, USUAL, SLOW] {
        for pull_time in [0.5, 1., 2., 3.] {
            let rows = drive(
                &Scene {
                    level: 0,
                    response,
                    gap: 3.1,
                    speed: 0.,
                    cruise: 60. * KPH,
                    seconds: 15.,
                },
                |t| {
                    let elapsed = (t - 2.).max(0.);
                    (2. * elapsed.min(pull_time) - 4. * (elapsed - pull_time).max(0.)).max(0.)
                },
            );
            assert!(
                least_gap(&rows) > 1.,
                "{response} {pull_time}: {}",
                least_gap(&rows)
            );
            let last = rows.last().unwrap();
            assert!(last.plan.stop && last.speed == 0., "{last:?}");
        }
    }
}

#[test]
fn a_launch_picks_up_drive_without_weakening_a_rolling_sign_change() {
    let mut shaper = Shaper::default();
    shaper.restart(0.);
    let first = shaper.step(1., 0., true, Motion::Launch, DT);
    let next = shaper.step(1., 0., true, Motion::Launch, DT);
    assert!(first <= 2.5 * DT && next > 0.2);
    assert_eq!(shaper.step(1., -3., true, Motion::Launch, DT), -3.);
    shaper.restart(0.);
    let calm = shaper.step(1., 0., true, Motion::Calm, DT);
    assert!((calm - 0.55 * DT).abs() < 1e-9);
}

#[test]
fn an_accelerating_lead_beyond_twice_the_gap_can_be_matched_within_the_cap() {
    let none = Lead::default();
    let speed = 10.;
    let gap = 2.5 * spacing::gap(0, speed + 2.);
    let run = |accel, cap| {
        let lead = lead_at(gap, speed + 2., accel, speed);
        let input = frame([&lead, &none], speed, 0., 0, cap);
        follow(&mut Engine::new(DT), 60, &input).request
    };
    let rolling = run(0., 25.);
    let pulling = run(0.8, 25.);
    assert!(pulling > rolling + 0.3, "{pulling} vs {rolling}");
    assert!(run(0.8, speed) <= 0.01);
    assert!(run(-1., 25.) <= rolling + 0.01);
}

#[test]
fn a_wider_setting_replaces_hdp_credit_instead_of_stacking_it() {
    let none = Lead::default();
    let mut input = frame([&none, &none], 20., 0., 1, 30.);
    input.hdp = true;
    let lead = Target {
        gap: 23.,
        speed: 19.,
        radar: true,
        track: 1,
        ..Target::default()
    };
    let mut spacing = spacing::Spacing::default();
    let mut step = |input: &Input<'_>, lead: Option<&Target>, change| {
        spacing.update(input, change, lead, 20., DT);
        (
            spacing.adjustment.behind(input.level, 20.),
            spacing.fraction,
        )
    };
    step(&input, Some(&lead), Change::New);
    let (gap, fraction) = step(&input, Some(&lead), Change::Same);
    assert!(fraction > 0. && gap < spacing::gap(1, 20.));
    input.level = 2;
    let near = Target { speed: 20., ..lead };
    assert_eq!(step(&input, Some(&near), Change::Same), (near.gap, 0.));
    let (recovering, fraction) = step(&input, Some(&near), Change::Same);
    assert!((recovering - near.gap - 0.5 * DT).abs() < 1e-9);
    assert_eq!(fraction, 0.);
    assert_eq!(step(&input, None, Change::Lost), (spacing::gap(2, 20.), 0.));
}
