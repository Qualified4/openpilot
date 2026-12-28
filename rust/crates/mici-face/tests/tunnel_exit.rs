//! Day or night at a tunnel exit, from the light outside.
use openpilot_mici_face::{
    director::Director,
    scene::Scene,
    signals::{Events, Gear, Signals},
};

const DT: f64 = 0.05;

/// Drives through a tunnel whose light over time is `light(t)`, with the navigation flag dropping at
/// `flag_off`, and returns `tunnel_day` for every `TunnelExit` frame.
fn exit_days(light: impl Fn(f64) -> f32, flag_off: f64) -> Vec<bool> {
    let mut director = Director::new();
    (0..((flag_off + 5.0) / DT) as usize)
        .map(|i| i as f64 * DT)
        .filter_map(|t| {
            let out = director.step(
                t,
                Signals {
                    started: true,
                    car_fresh: true,
                    gear: Gear::Drive,
                    v_ego: 22.0,
                    navi_tunnel: t < flag_off,
                    light_sensor: light(t),
                    ..Signals::NEUTRAL
                },
            );
            (out.scene == Scene::TunnelExit).then_some(out.overlays.tunnel_day)
        })
        .collect()
}

/// Exposure logged while leaving a tunnel in early afternoon: 94.8 to 99.97 over 2.6 s from `start`.
fn slow_daylight(t: f64, start: f64) -> f32 {
    const LOG: [f32; 8] = [94.8, 96.12, 97.05, 98.19, 99.27, 99.66, 99.86, 99.97];
    let at = ((t - start) / 2.6).clamp(0.0, 1.0) as f32 * 7.0;
    let i = (at as usize).min(6);
    LOG[i] + (LOG[i + 1] - LOG[i]) * (at - i as f32)
}

#[test]
fn slowly_brightening_day_exit_is_day() {
    // The flag drops halfway through the rise, or right after it.
    for flag_off in [6.5, 7.6] {
        let days = exit_days(|t| slow_daylight(t, 5.0), flag_off);
        assert!(!days.is_empty() && days.iter().all(|&d| d), "{flag_off}");
    }
}

#[test]
fn day_exit_with_a_late_navigation_flag_is_day() {
    let days = exit_days(|t| if t < 5.0 { 90.0 } else { 99.7 }, 9.0);
    assert!(!days.is_empty() && days.iter().all(|&d| d));
}

#[test]
fn night_exit_stays_night() {
    for inside in [82.0, 90.0, 95.1, 99.0] {
        let days = exit_days(
            |t| match t {
                t if t < 7.4 => inside,
                t => 95.15 + 0.05 * (t * 9.0).sin() as f32,
            },
            8.0,
        );
        assert!(!days.is_empty() && days.iter().all(|&d| !d), "{inside}");
    }
}

/// Follows a lead 14 m ahead (0.64 s) out of a tunnel at t = 6 and returns `(t, scene, day)` for
/// every frame. `edit` changes the signals of a frame.
fn follow_out(outside: f32, edit: impl Fn(f64, &mut Signals)) -> Vec<(f64, Scene, bool)> {
    let mut director = Director::new();
    (0..240)
        .map(|i| f64::from(i) * DT)
        .map(|t| {
            let mut s = Signals {
                started: true,
                car_fresh: true,
                enabled: true,
                gear: Gear::Drive,
                v_ego: 22.0,
                lead: true,
                lead_d: 14.0,
                navi_tunnel: (2.0..6.0).contains(&t),
                light_sensor: if (2.0..5.5).contains(&t) {
                    85.0
                } else {
                    outside
                },
                ..Signals::NEUTRAL
            };
            edit(t, &mut s);
            let out = director.step(t, s);
            (t, out.scene, out.overlays.tunnel_day)
        })
        .collect()
}

#[test]
fn day_exit_covers_a_close_lead_and_gives_it_back() {
    let frames = follow_out(99.9, |_, _| ());
    let exit: Vec<_> = frames.iter().filter(|f| f.1 == Scene::TunnelExit).collect();
    let (first, last) = (exit[0].0, exit[exit.len() - 1].0);
    assert!(exit.iter().all(|f| f.2));
    assert!((6.2..6.4).contains(&first), "{first}");
    assert!((2.7..3.1).contains(&(last - first)), "{first} {last}");
    // One unbroken run, with the lead right before and after it. The entry stays under the lead.
    for &(t, scene, _) in frames.iter().filter(|f| f.0 > 1.9) {
        let want = if (first..=last).contains(&t) {
            Scene::TunnelExit
        } else {
            Scene::Lead
        };
        assert_eq!(scene, want, "{t}");
    }
}

#[test]
fn night_exit_stays_under_a_close_lead() {
    let frames = follow_out(95.1, |_, _| ());
    assert!(frames.iter().all(|f| f.1 != Scene::TunnelExit));
}

#[test]
fn warnings_and_driving_cues_outrank_a_day_exit_behind_a_lead() {
    type Edit = fn(&mut Signals);
    let cases: [(&str, Edit, Option<Scene>); 8] = [
        ("fcw", |s| s.fcw = true, Some(Scene::Fcw)),
        ("aeb", |s| s.events = Events(Events::AEB), Some(Scene::Aeb)),
        ("takeover", |s| s.critical = true, Some(Scene::Takeover)),
        ("hands", |s| s.steer_required = true, Some(Scene::Hands)),
        ("closing", |s| s.lead_v = -5.0, Some(Scene::Lead)),
        ("lane change", |s| s.lane_change = true, Some(Scene::Lead)),
        ("blinker", |s| s.left_blinker = true, Some(Scene::Lead)),
        // Brake lights take a few frames of real slowing, so only the exit is ruled out below.
        ("hard brake", |s| s.a_ego = -6.0, None),
    ];
    for (name, edit, want) in cases {
        // Starts in the middle of the exit and lasts past its end.
        let frames = follow_out(99.9, |t, s| {
            if t >= 7.0 {
                edit(s);
            }
        });
        assert!(frames.iter().any(|f| f.0 < 7.0 && f.1 == Scene::TunnelExit));
        match want {
            Some(want) => {
                for &(t, scene, _) in frames.iter().filter(|f| (7.0..9.0).contains(&f.0)) {
                    assert_eq!(scene, want, "{name} {t}");
                }
            }
            None => {
                let braking = frames.iter().filter(|f| (7.3..8.3).contains(&f.0));
                for &(t, scene, _) in braking {
                    assert_eq!(scene, Scene::LeadBrake, "{name} {t}");
                }
            }
        }
    }
}
