use super::*;

fn lead(d_rel: f64, v_lead: f64, a_lead_k: f64) -> Lead {
    Lead {
        status: true,
        radar: true,
        radar_track_id: 7,
        d_rel,
        v_lead,
        a_lead_k,
        model_prob: 1.,
        ..Lead::default()
    }
}

fn input<'a>(leads: [&'a Lead; 2], v: f64, plan: f64) -> Input<'a> {
    Input {
        leads,
        ego_speed: v,
        ego_accel: 0.,
        following_time: crate::longitudinal_mpc::steady_following_time(0, v),
        shortest_gap: true,
        stop: 3.5,
        dt: 0.05,
        plan,
        gas: false,
        plan_stops: false,
        pitch: 0.,
    }
}

/// Closed loop on a point mass: lead and ego from `gap` with the lead doing `lead_accel(t)`.
fn follow(gap: f64, v: f64, lead_accel: impl Fn(f64) -> f64, seconds: f64) -> (f64, f64) {
    let mut gc = GapControl::default();
    gc.reset(0.);
    let none = Lead::default();
    let (mut x_lead, mut v_lead, mut x, mut ve, mut a) = (gap, v, 0., v, 0.);
    let mut min_gap = f64::INFINITY;
    let mut min_accel: f64 = 0.;
    for k in 0..(seconds / 0.05) as usize {
        let t = k as f64 * 0.05;
        let al = if v_lead > 0. { lead_accel(t) } else { 0. };
        let l = lead(x_lead - x, v_lead, al);
        let out = gc.update(&input([&l, &none], ve, 1.)).unwrap();
        a += (out.accel - a) * 0.05 / 0.3;
        min_accel = min_accel.min(out.accel);
        ve = (ve + a * 0.05).max(0.);
        x += ve * 0.05;
        v_lead = (v_lead + al * 0.05).max(0.);
        x_lead += v_lead * 0.05;
        min_gap = min_gap.min(x_lead - x);
    }
    (min_gap, min_accel)
}

#[test]
fn no_lead_returns_none_and_follows_plan() {
    let mut gc = GapControl::default();
    let none = Lead::default();
    assert!(gc.update(&input([&none, &none], 20., 0.7)).is_none());
    gc.sync(0.5);
    assert_eq!(gc.accel, 0.5);
}

#[test]
fn non_finite_lead_values_are_ignored() {
    let none = Lead::default();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut gc = GapControl::default();
        for l in [lead(bad, 20., 0.), lead(30., bad, 0.), lead(30., 20., bad)] {
            assert!(gc.update(&input([&l, &none], 20., 0.5)).is_none());
            assert!(gc.accel.is_finite());
        }
        // A broken first lead leaves the second one in charge.
        let good = lead(12., 5., 0.);
        let broken = lead(f64::NAN, 20., 0.);
        let out = gc.update(&input([&broken, &good], 20., 0.5)).unwrap();
        assert!(out.accel.is_finite() && out.accel < 0.5);
    }
}

#[test]
fn non_finite_ego_resets_to_plan() {
    let mut gc = GapControl::default();
    let l = lead(30., 20., 0.);
    let none = Lead::default();
    let mut i = input([&l, &none], f64::NAN, 0.3);
    assert!(gc.update(&i).is_none());
    i.ego_speed = 20.;
    i.dt = f64::NAN;
    assert!(gc.update(&i).is_none());
    assert_eq!(gc.accel, 0.3);
}

#[test]
fn second_lead_constrains_when_first_is_far() {
    let none = Lead::default();
    let far = lead(80., 25., 0.);
    let near = Lead {
        radar_track_id: 9,
        ..lead(15., 15., 0.)
    };
    let mut alone = GapControl::default();
    let mut both = GapControl::default();
    let mut a1 = 0.;
    let mut a2 = 0.;
    for _ in 0..20 {
        a1 = alone.update(&input([&far, &none], 20., 1.)).unwrap().accel;
        a2 = both.update(&input([&far, &near], 20., 1.)).unwrap().accel;
    }
    assert!(a2 < a1 - 0.2, "{a2} vs {a1}");
}

#[test]
fn request_is_continuous() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let mut prev = 0.;
    for k in 0..200 {
        let l = lead(25., if k < 60 { 20. } else { 15. }, 0.);
        let a = gc.update(&input([&l, &none], 20., 1.)).unwrap().accel;
        assert!((a - prev).abs() <= 12. * 0.05 + 1e-9);
        prev = a;
    }
}

#[test]
fn hard_brake_keeps_distance() {
    // 27 m/s behind a lead at the following gap that brakes at -4 to a stop.
    let v = 27.;
    let gap = 3.5 + 0.8 + crate::longitudinal_mpc::steady_following_time(0, v) * v;
    let (min_gap, min_accel) = follow(gap, v, |t| if t > 2. { -4. } else { 0. }, 15.);
    assert!(min_gap > 1., "{min_gap}");
    assert!(min_accel > -4.3);
}

#[test]
fn stops_and_holds_behind_a_stopped_lead() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let l = lead(4.5, 0., 0.);
    let mut held = false;
    for _ in 0..60 {
        let out = gc.update(&input([&l, &none], 0., 1.)).unwrap();
        held = out.hold;
    }
    assert!(held);
    assert!(gc.accel < 0.);
    // A small speed blip does not release the hold; the lead moving off does.
    let l2 = lead(4.7, 0.4, 0.3);
    assert!(gc.update(&input([&l2, &none], 0.1, 1.)).unwrap().hold);
    // Nor does a lead creeping forward at walking pace while it speeds up.
    let creeping = lead(4.4, 0.6, 0.45);
    assert!(gc.update(&input([&creeping, &none], 0., 1.)).unwrap().hold);
    let l3 = lead(5.5, 1.5, 0.5);
    assert!(!gc.update(&input([&l3, &none], 0.1, 1.)).unwrap().hold);
}

#[test]
fn comes_to_rest_behind_a_lead_that_stops() {
    // The lead slows from 8 m/s to a stop; the ego must stop and hold, not creep.
    let none = Lead::default();
    let mut gc = GapControl::default();
    let (mut x_lead, mut v_lead, mut x, mut v, mut a) = (16., 8., 0., 8., 0.);
    let mut out = None;
    for _ in 0..(30. / 0.05) as usize {
        let al = if v_lead > 0. { -1.2 } else { 0. };
        let l = lead(x_lead - x, v_lead, al);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        out = gc.update(&i);
        a += (out.unwrap().accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        x += v * 0.05;
        v_lead = (v_lead + al * 0.05).max(0.);
        x_lead += v_lead * 0.05;
    }
    let out = out.unwrap();
    assert!(v < 0.05, "still rolling at {v}");
    assert!(out.hold);
    assert!(
        x_lead - x < out.target_distance + 1.,
        "{} vs {}",
        x_lead - x,
        out.target_distance
    );
}

/// Drive up to a lead that stands still, from `gap` metres at `speed`, until the car rests.
struct Arrival {
    gap: f64,
    /// Time spent below 10 km/h and below 0.5 m/s before resting (s).
    slow: f64,
    crawl: f64,
    hardest: f64,
    fastest: f64,
    /// Speed on passing 30 m (m/s).
    at_30: f64,
    /// Time in the last 2 s with a request weaker than the brake lamp needs (s).
    weak: f64,
}

fn arrive(gap: f64, speed: f64) -> Arrival {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let mut r = Arrival {
        gap,
        slow: 0.,
        crawl: 0.,
        hardest: 0.,
        fastest: speed,
        at_30: 0.,
        weak: 0.,
    };
    let mut requests = Vec::new();
    let (mut v, mut a) = (speed, 0.);
    for _ in 0..(90. / 0.05) as usize {
        let l = lead(r.gap, 0., 0.);
        let mut i = input([&l, &none], v, 0.8);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        a += (out.accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        r.gap -= v * 0.05;
        if v == 0. && out.hold {
            let last = &requests[requests.len() - 40..];
            r.weak = last.iter().filter(|&&a| a > -0.295).count() as f64 * 0.05;
            return r;
        }
        requests.push(out.accel);
        if r.gap > 30. {
            r.at_30 = v;
        }
        r.hardest = r.hardest.min(out.accel);
        r.fastest = r.fastest.max(v);
        r.slow = if v < 10. / 3.6 { r.slow + 0.05 } else { 0. };
        r.crawl = if v < 0.5 { r.crawl + 0.05 } else { 0. };
    }
    panic!("never came to rest: {v} m/s at {} m", r.gap);
}

#[test]
fn drives_up_to_a_stopped_lead_without_crawling() {
    // 000004f4 segment 3 (82 m at 35 km/h) and a faster arrival: V3 braked at -1.0 from afar
    // and then crept below 10 km/h for half a minute.
    // The room is driven first: still at 24 km/h with 30 m to go, for a little more brake later.
    for (gap, speed, hardest) in [(82., 9.8, -1.1), (120., 13.9, -1.35)] {
        let r = arrive(gap, speed);
        assert!(r.at_30 > 24. / 3.6, "{} m/s at 30 m", r.at_30);
        assert!(r.slow < 5.5, "{} s below 10 km/h", r.slow);
        assert!(r.crawl < 2., "{} s below 0.5 m/s", r.crawl);
        assert!(r.weak < 0.5, "{} s of weak braking before rest", r.weak);
        assert!(r.hardest > hardest, "{}", r.hardest);
        assert!((3.1..4.).contains(&r.gap), "stopped at {} m", r.gap);
    }
    // Segment 19: 12 km/h with a stopped car still 41 m ahead closes the room first.
    let r = arrive(41., 3.4);
    assert!(r.fastest > 4., "{} m/s", r.fastest);
    assert!((3.1..4.).contains(&r.gap), "stopped at {} m", r.gap);
}

#[test]
fn matches_a_braking_lead_despite_spare_room() {
    // Segment 13: 2.8 s behind, but the lead is braking; do not use the room up first.
    let none = Lead::default();
    let mut gc = GapControl::default();
    let (mut gap, mut v, mut vl) = (50., 17.8, 15.);
    let mut a = 0.;
    for _ in 0..40 {
        let l = lead(gap, vl, -2.);
        a = gc.update(&input([&l, &none], v, 0.5)).unwrap().accel;
        v += a * 0.05;
        vl -= 2. * 0.05;
        gap += (vl - v) * 0.05;
    }
    assert!(a < -1.5, "{a}");
}

#[test]
fn releases_a_slow_departure_before_the_lead_is_away() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let stopped = lead(4., 0., 0.);
    for _ in 0..60 {
        gc.update(&input([&stopped, &none], 0., 1.));
    }
    let (mut gap, mut vl) = (4., 0.);
    while gc
        .update(&input([&lead(gap, vl, 0.6), &none], 0., 1.))
        .unwrap()
        .hold
    {
        vl += 0.6 * 0.05;
        gap += vl * 0.05;
        assert!(vl < 0.8, "still held with the lead at {vl} m/s");
    }
}

#[test]
fn eases_the_brake_off_before_the_car_stops() {
    // Under a second from standstill with -1.5 still on: the car must not stop on that brake.
    let none = Lead::default();
    let mut gc = GapControl::default();
    gc.reset(-1.5);
    let (mut gap, mut v, mut a) = (5., 1.2, -1.5);
    let mut landing = a;
    for _ in 0..200 {
        let l = lead(gap, 0., 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        a += (out.accel - a) * 0.05 / 0.3;
        landing = a;
        v = (v + a * 0.05).max(0.);
        gap -= v * 0.05;
        if v == 0. {
            break;
        }
    }
    assert_eq!(v, 0.);
    assert!(landing > -0.6, "stopped at {landing}");
}

#[test]
fn stops_even_when_the_car_brakes_less_than_asked() {
    // Downhill or creep torque nobody compensates: the car gains `bias` on every request.
    let none = Lead::default();
    for bias in [0.1, 0.15, 0.2] {
        for (start, speed) in [(8., 1.5), (2.6, 0.29)] {
            let mut gc = GapControl::default();
            gc.reset(-0.5);
            let (mut gap, mut v, mut a): (f64, f64, f64) = (start, speed, -0.5);
            let mut hold = false;
            for _ in 0..400 {
                let l = lead(gap, 0., 0.);
                let mut i = input([&l, &none], v, 1.);
                i.ego_accel = a;
                let out = gc.update(&i).unwrap();
                hold = out.hold;
                a += (out.accel + bias - a) * 0.05 / 0.3;
                v = (v + a * 0.05).max(0.);
                gap -= v * 0.05;
            }
            let least = if start > 5. { 2.7 } else { 2. };
            assert!(v == 0. && hold, "bias {bias}: still rolling at {v}");
            assert!(
                gap > least,
                "bias {bias} from {start} m: stopped at {gap} m"
            );
        }
    }
}

#[test]
fn moves_off_gently_when_the_lead_leaves() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let stopped = lead(4.5, 0., 0.);
    for _ in 0..60 {
        gc.update(&input([&stopped, &none], 0., 1.));
    }
    let away = lead(6., 2., 1.);
    let mut last = gc.accel;
    for _ in 0..8 {
        let a = gc.update(&input([&away, &none], 0., 1.)).unwrap().accel;
        assert!(a > last && a - last <= Tuning::DEFAULT.launch_jerk * 0.05 + 1e-9);
        last = a;
    }
    assert!(last >= 0., "the hold's brake is still on: {last}");
    for _ in 0..20 {
        let a = gc.update(&input([&away, &none], 0.5, 1.)).unwrap().accel;
        assert!(a - last <= Tuning::DEFAULT.launch_jerk * 0.05 + 1e-9);
        last = a;
    }
    assert!(last > 0.5, "{last}");
}

#[test]
fn gas_override_syncs_to_the_car() {
    let none = Lead::default();
    let l = lead(20., 15., 0.);
    let mut gc = GapControl::default();
    for _ in 0..20 {
        gc.update(&input([&l, &none], 20., 1.));
    }
    let mut i = input([&l, &none], 20., 1.);
    i.gas = true;
    i.ego_accel = 0.8;
    assert!(gc.update(&i).is_none());
    assert!((gc.accel - 0.8).abs() < 1e-12);
    // On release the next request starts from what the car was doing.
    i.gas = false;
    let a = gc.update(&i).unwrap().accel;
    assert!(
        (a - 0.8).abs() <= Tuning::DEFAULT.max_jerk * 0.05 + 1e-9,
        "{a}"
    );
}

#[test]
fn crash_count_rises_only_on_a_planned_contact() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let calm = lead(40., 25., 0.);
    for _ in 0..5 {
        assert!(!gc.update(&input([&calm, &none], 25., 1.)).unwrap().crash);
    }
    assert_eq!(gc.crash_count, 0);
    let wall = lead(4., 0., 0.);
    for _ in 0..3 {
        gc.update(&input([&wall, &none], 20., 1.));
    }
    assert!(gc.crash_count >= 3);
}

#[test]
fn fcw_warns_once_the_curve_needs_more_than_full_braking() {
    // 20 m/s, 20 m behind a lead that brakes at -8: contact cannot be avoided at -4.2,
    // so the warning comes on the first ticks, not once the plan itself touches.
    let none = Lead::default();
    let mut gc = GapControl::default();
    let calm = lead(20., 20., 0.);
    for _ in 0..20 {
        assert!(!gc.update(&input([&calm, &none], 20., 0.)).unwrap().crash);
    }
    let braking = lead(20., 20., -8.);
    for _ in 0..3 {
        gc.update(&input([&braking, &none], 20., 0.));
    }
    assert!(gc.crash_count >= 3);
    // A lead braking at -3 from a normal gap stays within reach: no warning.
    let mut gc = GapControl::default();
    let firm = lead(30., 20., -3.);
    for _ in 0..20 {
        assert!(!gc.update(&input([&firm, &none], 20., 0.)).unwrap().crash);
    }
}

#[test]
fn tier_times_rise_with_the_setting() {
    let t: Vec<f64> = (0..4)
        .map(|k| crate::longitudinal_mpc::steady_following_time(k, 25.))
        .collect();
    assert!((t[0] - (0.65 + 25. / 136.)).abs() < 1e-9);
    assert!(t.windows(2).all(|w| w[1] > w[0]));
}

#[test]
fn brakes_at_once_for_a_close_cut_in() {
    // 000004ee segment 8: a car 3 m/s slower appears 3.4 m ahead just after moving off.
    let none = Lead::default();
    let mut gc = GapControl::default();
    let (mut gap, mut v, mut a) = (3.4, 6.1, 0.3);
    gc.reset(a);
    let mut hardest: f64 = 0.;
    for _ in 0..10 {
        let l = lead(gap, 3., 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap().accel;
        hardest = hardest.min(out);
        a += (out - a) * 0.05 / 0.3;
        v += a * 0.05;
        gap += (3. - v) * 0.05;
    }
    assert!(hardest < -2.7, "{hardest}");
}

#[test]
fn a_far_lead_that_moves_off_is_not_braked_for_as_if_stopped() {
    // Segment 10: 47 m behind at 42 km/h, the lead is just pulling away.
    let none = Lead::default();
    let mut gc = GapControl::default();
    let (mut gap, mut v, mut vl, mut a): (f64, f64, f64, f64) = (47., 11.7, 2., 0.);
    let mut hardest: f64 = 0.;
    for _ in 0..160 {
        let l = lead(gap, vl, 1.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap().accel;
        hardest = hardest.min(out);
        a += (out - a) * 0.05 / 0.3;
        v += a * 0.05;
        vl += 0.05;
        gap += (vl - v) * 0.05;
    }
    assert!(hardest > -0.98, "{hardest}");
    assert!(gap > 10., "{gap}");
}

#[test]
fn a_slightly_negative_wheel_speed_at_rest_is_accepted() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    let l = lead(4., 0., 0.);
    for _ in 0..20 {
        let out = gc.update(&input([&l, &none], -0.01, 1.)).unwrap();
        assert!(out.accel.is_finite());
    }
}

/// Roll up to a stopped lead with the wheel speed jittering by `noise` m/s. The generator and its
/// three steps per tick are those of the review that found seeds 3, 4 and 8 letting go. A hold entered at
/// `roll_speed` must not end on that: the request would jump from the roll-out brake to nothing.
fn hold_survives_speed_noise(noise: f64) {
    let none = Lead::default();
    let mut released = Vec::new();
    let mut steepest: f64 = 0.;
    for seed in 0..12_u64 {
        let mut rng = seed * 7919 + 12345;
        let mut gc = GapControl::default();
        gc.reset(-0.3);
        let (mut gap, mut v, mut a): (f64, f64, f64) = (8., 1.5, -0.3);
        let (mut held, mut last) = (false, -0.3);
        for _ in 0..400 {
            let draw = ((rng.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407)
                >> 33) as f64;
            let jitter = (draw / 2f64.powi(30) - 1.) * noise;
            for _ in 0..3 {
                rng = rng
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
            }
            let l = lead(gap, 0., 0.);
            let mut i = input([&l, &none], (v + jitter).max(0.), 1.);
            i.ego_accel = a;
            i.following_time = 1.;
            let out = gc.update(&i).unwrap();
            if held && !out.hold {
                released.push((seed, v));
            }
            steepest = steepest.max(out.accel - last);
            (held, last) = (out.hold, out.accel);
            a += (out.accel - a) * 0.05 / 0.3;
            v = (v + a * 0.05).max(0.);
            gap -= v * 0.05;
            if v == 0. {
                break;
            }
        }
        assert!(held && v == 0., "seed {seed}: not stopped");
    }
    assert!(
        released.is_empty() && steepest <= 0.05,
        "let go at (seed, m/s) {released:?}, steepest rise {steepest} in one tick"
    );
}

#[test]
fn a_hold_survives_speed_noise_of_2_cm_per_s() {
    hold_survives_speed_noise(0.02);
}

#[test]
fn a_hold_survives_speed_noise_of_5_cm_per_s() {
    hold_survives_speed_noise(0.05);
}

#[test]
fn the_request_never_steps_through_a_stop_and_go() {
    // Roll up, stop, creep, drive off and stop again with every measurement jittering: whatever
    // the hold does, the request rises by no more than the launch jerk and falls gradually.
    let none = Lead::default();
    let mut rng = 2026_u64;
    let mut jitter = |size: f64| {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 33) as f64 / 2f64.powi(30) - 1.) * size
    };
    for lead_start in [0.5, 1., 2.5] {
        let mut gc = GapControl::default();
        gc.reset(-0.3);
        let (mut gap, mut v, mut a, mut vl): (f64, f64, f64, f64) = (8., 1.5, -0.3, 0.);
        let (mut last, mut holds, mut was) = (-0.3, 0, false);
        for k in 0..560 {
            let t = k as f64 * 0.05;
            let al = match t {
                t if t < 9. => 0.,
                t if t < 11. => lead_start,
                t if t < 18. && vl > 0. => -1.,
                _ => 0.,
            };
            vl = (vl + al * 0.05).max(0.);
            let l = lead(gap + jitter(0.1), vl + jitter(0.05), al + jitter(0.1));
            let mut i = input([&l, &none], (v + jitter(0.05)).max(0.), 1.);
            i.ego_accel = a + jitter(0.2);
            let out = gc.update(&i).unwrap();
            let step = out.accel - last;
            if v < 0.7 {
                let rise = Tuning::DEFAULT.launch_jerk * 0.05;
                // Easing a firm brake off before it stops the car may be quicker.
                let landing = if last < -0.31 { 0.1 } else { 0. };
                assert!(
                    step <= rise.max(landing) + 1e-9,
                    "{last} up by {step} at {t} s, {v} m/s"
                );
                assert!(step >= -0.15, "{last} down by {step} at {t} s, {v} m/s");
            }
            holds += usize::from(out.hold && !was);
            (last, was) = (out.accel, out.hold);
            a += (out.accel - a) * 0.05 / 0.3;
            if v == 0. {
                a = a.max(0.);
            }
            v = (v + a * 0.05).max(0.);
            gap += (vl - v) * 0.05;
        }
        assert!(holds >= 2 && was && v < 0.05, "{holds} holds, {v} m/s");
        assert!(gap > 2.7, "{gap}");
    }
}

/// Hardest request and the gap at rest for a car that reaches a stopped lead at `speed`.
fn late_arrival(near_stop: f64, gap: f64, speed: f64) -> (f64, f64) {
    let none = Lead::default();
    let mut gc = GapControl::with_tuning(Tuning {
        near_stop,
        ..Tuning::DEFAULT
    });
    gc.reset(-0.3);
    let (mut gap, mut v, mut a, mut hardest) = (gap, speed, -0.3, 0.0_f64);
    for _ in 0..400 {
        let l = lead(gap, 0., 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        hardest = hardest.min(out.accel);
        a += (out.accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        gap -= v * 0.05;
    }
    assert_eq!(v, 0.);
    (hardest, gap)
}

#[test]
fn a_late_stop_uses_the_allowance_instead_of_braking_hard() {
    let share = Tuning::DEFAULT.near_stop;
    for (gap, speed, softer) in [(6.5, 3., 0.3), (4.2, 1.5, 0.), (3.8, 1.5, 0.05)] {
        let (full, _) = late_arrival(1., gap, speed);
        let (hardest, rest) = late_arrival(share, gap, speed);
        assert!(hardest > full + softer, "{gap} m: {full} then {hardest}");
        assert!(rest > share * 3.5, "{gap} m at {speed} m/s: {rest} m");
    }
    // With room to stop gently the stop distance itself is still the target.
    let (_, rest) = late_arrival(share, 6.5, 1.5);
    assert!(rest > 3.1, "{rest}");
}

/// Requests behind a lead that brakes from 12.6 m/s with `lead_accel(t)`, 61 m ahead of 17.2 m/s.
fn far_braking_lead(lead_accel: impl Fn(f64) -> f64) -> Vec<f64> {
    let none = Lead::default();
    let mut gc = GapControl::default();
    gc.reset(-0.5);
    let (mut gap, mut v, mut vl, mut a) = (61., 17.2, 12.6, -0.5);
    let mut requests = Vec::new();
    for k in 0..140 {
        let al = lead_accel(k as f64 * 0.05);
        let l = lead(gap, vl, al);
        let mut i = input([&l, &none], v, 0.5);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        requests.push(out.accel);
        a += (out.accel - a) * 0.05 / 0.3;
        v += a * 0.05;
        vl = (vl + al * 0.05).max(0.);
        gap += (vl - v) * 0.05;
    }
    requests
}

#[test]
fn a_far_lead_that_pauses_its_brake_is_followed_in_one_stroke() {
    // 000004f5 07:31:54: brakes to -1.8 for 3 s, eases to -0.2 for a moment, brakes again.
    let knots = [0., 0.5, 2.8, 4.7, 4.9, 5.4, 7.];
    let accels = [-0.5, -1.6, -1.8, -0.25, -0.25, -1., -1.15];
    let requests =
        far_braking_lead(|t| openpilot_control_policy::math::interp(t, &knots, &accels).unwrap());
    let (deepest, hardest) = requests
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    assert!(*hardest > -1.95, "{hardest}");
    let mut eased = *hardest;
    let mut again = 0.0_f64;
    for request in &requests[deepest..] {
        eased = eased.max(*request);
        again = again.max(eased - request);
    }
    assert!(again < 0.15, "eased and braked again by {again}");
}

/// Deepest request, smallest gap and largest one-tick step behind a lead at 60 km/h, 41 m ahead,
/// that brakes with `lead_accel(t)` while we still accelerate towards it.
fn roomy_braking_lead(tuning: Tuning, lead_accel: impl Fn(f64) -> f64) -> (f64, f64, f64) {
    let none = Lead::default();
    let mut gc = GapControl::with_tuning(tuning);
    gc.reset(0.7);
    let (mut gap, mut v, mut vl, mut a) = (41., 16.4, 17.9, 0.9);
    let (mut deepest, mut closest, mut step, mut last) = (0.0_f64, gap, 0.0_f64, 0.7_f64);
    for k in 0..240 {
        let al = if vl > 0. {
            lead_accel(k as f64 * 0.05)
        } else {
            0.
        };
        let l = lead(gap, vl, al);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        deepest = deepest.min(out.accel);
        step = step.max((out.accel - last).abs());
        last = out.accel;
        a += (out.accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        vl = (vl + al * 0.05).max(0.);
        gap += (vl - v) * 0.05;
        closest = closest.min(gap);
    }
    (deepest, closest, step)
}

#[test]
fn a_roomy_gap_meets_a_passing_brake_gently_and_a_lasting_one_in_time() {
    // 000004f7 20:42:20: the lead sheds 4.5 m/s in 3.5 s and then holds its speed.
    let passing = |t: f64| if t < 3.5 { -1.3 } else { -0.1 };
    let without = Tuning {
        spare_decel: 0.,
        spare_brake: 0.,
        ..Tuning::DEFAULT
    };
    let (before, _, _) = roomy_braking_lead(without, passing);
    let (deepest, closest, step) = roomy_braking_lead(Tuning::DEFAULT, passing);
    assert!(deepest > before + 0.2, "{before} then {deepest}");
    assert!(closest > 17., "{closest}");
    assert!(step < 0.1, "{step}");
    // The same start, but the lead brakes to a stop, gently or turning hard.
    for hard in [-1.3, -3., -4.] {
        let lasting = |t: f64| if t < 2. { -1.3 } else { hard };
        let (_, closest, _) = roomy_braking_lead(Tuning::DEFAULT, lasting);
        assert!(closest > 2.8, "{hard}: {closest}");
    }
}

/// Follow planner-tick speeds behind a stopped lead with room left, on a plan that asks for a stop
/// until the last one, met behind `lead_speed`. True if the hold carries the stop on.
fn hold_takes_over(speeds: &[f64], lead_speed: f64) -> bool {
    let none = Lead::default();
    let mut gc = GapControl::default();
    gc.reset(-0.28);
    let (last, before) = speeds.split_last().unwrap();
    let mut update = |v: f64, lead_speed: f64, plan_stops: bool| {
        let l = lead(4.5, lead_speed, 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = -0.28;
        i.plan_stops = plan_stops;
        gc.update(&i).unwrap().hold
    };
    for &v in before {
        assert!(!update(v, 0., true), "held early at {v}");
    }
    update(*last, lead_speed, false)
}

#[test]
fn a_stop_the_car_owns_passes_from_the_plan_to_the_hold_without_a_gap() {
    // 000004ee 1467 s at 20 Hz: the plan never asks for a stop below 0.5 m/s, but card, which runs
    // faster, sent StopReq at 0.493 between the last two ticks.
    assert!(hold_takes_over(&[0.535, 0.519, 0.503, 0.488], 0.));
    // Below 0.5 m/s for longer, and then a noisy speed just above it.
    assert!(hold_takes_over(&[0.503, 0.488, 0.474], 0.));
    assert!(hold_takes_over(&[0.503, 0.488, 0.51], 0.));
    // Never handed over (000004f4 974 s, 0.502 m/s), or the lead is leaving: nothing to carry on.
    assert!(!hold_takes_over(&[0.535, 0.518, 0.502], 0.));
    assert!(!hold_takes_over(&[0.519, 0.503, 0.488], 1.));
}

#[test]
fn a_plan_stop_that_ended_before_the_handover_is_not_revived_below_it() {
    let none = Lead::default();
    let mut gc = GapControl::default();
    gc.reset(-0.28);
    for (v, plan_stops) in [
        (0.518, true),
        (0.502, false),
        (0.488, false),
        (0.474, false),
    ] {
        let l = lead(4.5, 0., 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = -0.28;
        i.plan_stops = plan_stops;
        assert!(!gc.update(&i).unwrap().hold, "{v}");
    }
}

/// Stop behind a lead from `gap` on a slope: the car follows the request with a lag and gravity is
/// already in it, as `aEgo` is on the road. Returns the brakes' shares from the first time they
/// light the lamps to rest, and the gap left. `measured` adds the radar's error to the distance.
fn landing(
    gap: f64,
    v: f64,
    lead_from: f64,
    lead_accel: f64,
    pitch: f64,
    measured: impl Fn(f64) -> f64,
) -> (Vec<f64>, f64) {
    let mut gc = GapControl::default();
    gc.reset(0.);
    let none = Lead::default();
    let (mut x_lead, mut v_lead, mut x, mut ve, mut a) = (gap, lead_from, 0., v, 0.);
    let mut shares: Vec<f64> = vec![];
    for k in 0..600 {
        let al = if v_lead > 0. { lead_accel } else { 0. };
        let l = lead(x_lead - x + measured(k as f64 * 0.05), v_lead, al);
        let mut i = input([&l, &none], ve, 1.);
        i.pitch = pitch;
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        a += (out.accel - a) * 0.05 / 0.3;
        ve = (ve + a * 0.05).max(0.);
        x += ve * 0.05;
        v_lead = (v_lead + al * 0.05).max(0.);
        x_lead += v_lead * 0.05;
        let share = -out.accel - 9.81 * pitch.sin();
        if share >= 0.6 || !shares.is_empty() {
            shares.push(share);
        }
        if ve <= 0. {
            return (shares, x_lead - x);
        }
    }
    panic!("the car never stopped, {ve} m/s");
}

#[test]
fn braking_keeps_the_lamps_on_until_the_car_stands() {
    for pitch in [-0.0175, 0., 0.0175, 0.035, 0.052] {
        for (gap, v, lead_v, lead_a) in [(40., 10., 0., 0.), (9., 2., 0., 0.), (12., 5.6, 5.6, -1.)]
        {
            let (shares, left) = landing(gap, v, lead_v, lead_a, pitch, |_| 0.);
            let least = shares.iter().fold(f64::INFINITY, |m, s| m.min(*s));
            assert!(least > 0.35, "pitch {pitch} from {v}: share {least}");
            assert!(
                (2.8..5.).contains(&left),
                "pitch {pitch} from {v}: {left} m"
            );
        }
    }
}

#[test]
fn a_standing_stop_eases_to_the_lamp_floor() {
    let (shares, _) = landing(9., 2., 0., 0., 0., |_| 0.);
    let last = *shares.last().unwrap();
    assert!((0.36..0.5).contains(&last), "{last}");
}

#[test]
fn a_radar_jump_does_not_release_a_lit_brake() {
    // The point sits 4 m too far for half a second while the car lands.
    let jump = |t: f64| if (4.5..5.).contains(&t) { 4. } else { 0. };
    let (shares, left) = landing(30., 8., 0., 0., 0., jump);
    let least = shares.iter().fold(f64::INFINITY, |m, s| m.min(*s));
    assert!(least > 0.35, "{least}");
    assert!(left > 2., "{left}");
}

#[test]
fn another_lead_further_on_is_driven_up_to_in_one_stop() {
    // The lead leaves at 2.5 m/s or less and another one stands 3 or 5 m behind it.
    for (further, from) in [(5., 5.), (3., 6.5)] {
        let (_, left) = landing(
            12.,
            5.6,
            5.6,
            -1.,
            0.,
            |t| if t >= from { further } else { 0. },
        );
        let rest = left + further;
        assert!((2.8..4.2).contains(&rest), "{further} m further: {rest} m");
    }
}

#[test]
fn a_car_that_cuts_in_is_braked_for_at_least_as_hard_as_without_the_curve() {
    let hardest = |late_speed: f64, ease_speed: f64| {
        let mut gc = GapControl::with_tuning(Tuning {
            late_speed,
            ease_speed,
            ..Tuning::DEFAULT
        });
        gc.reset(0.);
        let none = Lead::default();
        let (mut gap, mut v, mut a, mut least) = (9., 4., 0., f64::INFINITY);
        for k in 0..200 {
            if k == 25 {
                gap -= 3.;
            }
            let l = lead(gap, 0., 0.);
            let mut i = input([&l, &none], v, 1.);
            i.ego_accel = a;
            let out = gc.update(&i).unwrap();
            a += (out.accel - a) * 0.05 / 0.3;
            v = (v + a * 0.05).max(0.);
            gap -= v * 0.05;
            least = least.min(gap);
        }
        least
    };
    let (with, without) = (
        hardest(Tuning::DEFAULT.late_speed, Tuning::DEFAULT.ease_speed),
        hardest(0., 0.),
    );
    assert!(with > without - 0.1, "{with} m, {without} m without");
}

#[test]
fn a_car_that_cut_in_is_not_driven_at_when_the_radar_loses_it() {
    // The radar shows it for a third of a second, then the standing lead 3 m behind it again.
    let mut gc = GapControl::default();
    gc.reset(-0.5);
    let none = Lead::default();
    let (mut gap, mut v, mut a) = (4.5, 2.9, -0.5);
    for k in 0..400 {
        let shown = if (6..13).contains(&k) { gap } else { gap + 3. };
        let l = lead(shown, 0., 0.);
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        let out = gc.update(&i).unwrap();
        a += (out.accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        gap -= v * 0.05;
    }
    assert!(gap > 0.5, "{gap} m");
    // The lead drives off: so does the car.
    let l = lead(gap + 6., 3., 1.);
    let mut accel = 0.;
    for _ in 0..40 {
        accel = gc.update(&input([&l, &none], 0., 1.)).unwrap().accel;
    }
    assert!(accel > 0.2, "{accel}");
}

/// Roll to a stop line `left` metres ahead while the plan brakes evenly for it. Returns the brakes'
/// shares from the first time they light the lamps to rest, and the distance left at rest.
fn line_stop(left: f64, v: f64, pitch: f64) -> (Vec<f64>, f64) {
    let mut stop = landing::SignalStop::default();
    let (mut left, mut v, mut a, mut accel): (f64, f64, f64, f64) = (left, v, 0., 0.);
    let mut shares: Vec<f64> = vec![];
    for _ in 0..600 {
        let plan = accel + (-v * v / (2. * left.max(0.3)) - accel).clamp(-0.1, 0.05);
        accel = stop.update(&landing::Line {
            speed: v,
            accel,
            plan,
            left,
            pitch,
            dt: 0.05,
        });
        a += (accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        left -= v * 0.05;
        let share = -accel - 9.81 * pitch.sin();
        // The car has the stop from 0.18 m/s on.
        if v > 0.15 && (share >= 0.6 || !shares.is_empty()) {
            shares.push(share);
        }
        if v <= 0. {
            return (shares, left);
        }
    }
    panic!("the car never stopped, {v} m/s");
}

#[test]
fn a_stop_at_a_line_keeps_the_lamps_on_until_the_car_stands() {
    for pitch in [0., 0.0175, 0.035] {
        for (left, v) in [(60., 11.), (25., 6.)] {
            let (shares, rest) = line_stop(left, v, pitch);
            let least = shares.iter().fold(f64::INFINITY, |m, s| m.min(*s));
            assert!(
                !shares.is_empty() && least > 0.35,
                "pitch {pitch} from {v}: {least}"
            );
            assert!(
                (-0.8..2.).contains(&rest),
                "pitch {pitch} from {v}: {rest} m"
            );
        }
    }
}

/// Behind a lead whose speed swings by 0.8 m/s every 12 s: how far the car's own speed swings, and
/// every request on the way.
fn behind_a_swinging_lead(sway: f64, shortest_gap: bool, floor_speed: f64) -> (f64, Vec<f64>) {
    let mut gc = GapControl::with_tuning(Tuning {
        sway,
        ..Tuning::DEFAULT
    });
    gc.reset(0.);
    let none = Lead::default();
    let mean = floor_speed + 0.8;
    let (mut gap, mut v, mut a) = (3.5 + 0.8 + mean, mean, 0.);
    let (mut low, mut high) = (f64::INFINITY, 0_f64);
    let mut requests = Vec::new();
    let turn = std::f64::consts::TAU / 12.;
    for k in 0..1600 {
        let phase = turn * k as f64 * 0.05;
        let l = lead(gap, mean + 0.8 * phase.sin(), 0.8 * turn * phase.cos());
        let mut i = input([&l, &none], v, 1.);
        i.ego_accel = a;
        i.shortest_gap = shortest_gap;
        let out = gc.update(&i).unwrap();
        requests.push(out.accel);
        a += (out.accel - a) * 0.05 / 0.3;
        v = (v + a * 0.05).max(0.);
        gap += (l.v_lead - v) * 0.05;
        assert!(gap > 3.5, "{gap} m");
        if k > 800 {
            (low, high) = (low.min(v), high.max(v));
        }
    }
    (high - low, requests)
}

#[test]
fn a_swinging_lead_is_followed_with_less_swing() {
    let full = Tuning::DEFAULT.sway;
    let (with, _) = behind_a_swinging_lead(full, true, 16.);
    let (without, _) = behind_a_swinging_lead(0., true, 16.);
    assert!(with < 0.9 * without, "{with} m/s, {without} m/s without");
    assert!(with < 1.6, "{with} m/s behind a lead that swings by 1.6");
}

#[test]
fn the_swing_term_leaves_other_gaps_and_walking_pace_alone() {
    let full = Tuning::DEFAULT.sway;
    for (shortest, speed) in [(false, 16.), (true, 1.)] {
        let (_, with) = behind_a_swinging_lead(full, shortest, speed);
        let (_, without) = behind_a_swinging_lead(0., shortest, speed);
        assert_eq!(with, without, "{speed} m/s");
    }
}

#[test]
fn the_swing_term_does_not_soften_a_firm_brake() {
    // The lead has been swinging, so the term is in, and then brakes for real.
    let run = |sway| {
        let mut gc = GapControl::with_tuning(Tuning {
            sway,
            ..Tuning::DEFAULT
        });
        (gc.beliefs[0].above, gc.beliefs[0].below) = (1., 1.);
        gc.beliefs[0].mean_speed = 16.;
        gc.beliefs[0].track = Some(lead(20., 16., -2.).radar_track_id);
        let l = lead(20., 16., -2.);
        gc.update(&input([&l, &Lead::default()], 16., 1.))
            .unwrap()
            .accel
    };
    assert_eq!(run(Tuning::DEFAULT.sway), run(0.));
}

#[test]
fn one_gentle_brake_is_not_a_swing() {
    let run = |sway| {
        let mut gc = GapControl::with_tuning(Tuning {
            sway,
            ..Tuning::DEFAULT
        });
        gc.reset(0.);
        let none = Lead::default();
        let (mut gap, mut v, mut a, mut v_lead) = (3.5 + 0.8 + 16., 16., 0., 16.);
        let mut requests = Vec::new();
        for k in 0..160 {
            let braking = k >= 40;
            let l = lead(gap, v_lead, if braking { -1.5 } else { 0. });
            let mut i = input([&l, &none], v, 1.);
            i.ego_accel = a;
            let out = gc.update(&i).unwrap();
            requests.push(out.accel);
            a += (out.accel - a) * 0.05 / 0.3;
            v += a * 0.05;
            v_lead += l.a_lead_k * 0.05;
            gap += (v_lead - v) * 0.05;
        }
        requests
    };
    assert_eq!(run(Tuning::DEFAULT.sway), run(0.));
}
