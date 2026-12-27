//! Day or night at a tunnel exit, from the light outside.
use openpilot_mici_face::{
    director::Director,
    scene::Scene,
    signals::{Gear, Signals},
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
