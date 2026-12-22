//! The set speed beside a limit in the bottom-left corner: how large it is while the driver turns
//! it, and how it looks when it flies home from the centre.

use super::{mix, SIDE, SIDE_ALPHA};
use crate::math::{clamp, ease, lerp};
use crate::rig::Rgb;

/// Size of the set speed beside a limit while it is being turned, relative to `SIDE`.
/// `SIDE * 1.5 = 0.30 = SC` matches the limit's own scale, grows to the right away from the limit,
/// and stays inside the bottom and right edges.
pub const LIFT: f32 = 1.5;

/// Size of the set speed at the top of its return after a limit, relative to its size at rest.
pub const RETURN_PEAK: f32 = 2.0;
/// The return: grow to the peak, stay a moment, settle back. Seconds.
const RETURN_GROW: f32 = 0.35;
const RETURN_STAY: f32 = 0.05;
const RETURN_SETTLE: f32 = 0.5;

/// How far the set speed has grown `age` seconds after the limit let go: 0 at rest, 1 at the peak.
pub fn return_pop(age: f32) -> f32 {
    ease(age / RETURN_GROW) - ease((age - RETURN_GROW - RETURN_STAY) / RETURN_SETTLE)
}

/// Scale of the set speed beside a limit. `lift`: 0 at rest, 1 while the driver turns it.
pub fn side_scale(lift: f32) -> f32 {
    SIDE * lerp(1.0, LIFT, clamp(lift, 0.0, 1.0))
}

/// Alpha of the set speed beside a limit. `lift`: 0 at rest (`SIDE_ALPHA`), 1 while turned (`1.0`).
pub fn side_alpha(lift: f32) -> f32 {
    lerp(SIDE_ALPHA, 1.0, clamp(lift, 0.0, 1.0))
}

/// Colour and alpha of the set speed flying home, `ek` 0 in the centre → 1 landed. Beside a limit
/// it lands as the corner pair draws it there (mint, at `side_alpha(lift)`); alone it lands in the
/// corner colour at full strength.
pub fn landing(beside: bool, from: Rgb, corner: Rgb, mint: Rgb, ek: f32, lift: f32) -> (Rgb, f32) {
    if beside {
        (mix(from, mint, ek), lerp(1.0, side_alpha(lift), ek))
    } else {
        (mix(from, corner, ek), 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rig::CornerPair;
    use crate::targets::{Targets, DAY};

    #[test]
    fn a_set_speed_beside_a_limit_lands_mint_and_faint() {
        let (white, orange) = ([1.0, 1.0, 1.0], DAY.down);
        let (c, a) = landing(true, white, orange, DAY.mint, 1.0, 0.0);
        assert_eq!(c, DAY.mint);
        assert!((a - SIDE_ALPHA).abs() < 1e-6);
        // While lifted it lands at full alpha (1.0) to match the lifted corner pair.
        let (c_lift, a_lift) = landing(true, white, orange, DAY.mint, 1.0, 1.0);
        assert_eq!(c_lift, DAY.mint);
        assert!((a_lift - 1.0).abs() < 1e-6);
        // On the way it never passes through orange: every channel moves straight to mint.
        for i in 0..=20 {
            let (c, a) = landing(true, white, orange, DAY.mint, i as f32 / 20.0, 0.0);
            for ch in 0..3 {
                let (lo, hi) = (white[ch].min(DAY.mint[ch]), white[ch].max(DAY.mint[ch]));
                assert!((lo - 1e-6..=hi + 1e-6).contains(&c[ch]), "{i}: {c:?}");
            }
            assert!((SIDE_ALPHA - 1e-6..=1.0 + 1e-6).contains(&a));
        }
        // Alone in the corner it still lands in the corner colour at full strength.
        assert_eq!(
            landing(false, white, orange, DAY.mint, 1.0, 0.0),
            (orange, 1.0)
        );
    }

    fn slowing(set: i32) -> Targets {
        Targets {
            corner_target: Some(60),
            corner_set: Some(set),
            ..Targets::default()
        }
    }

    #[test]
    fn turning_the_set_speed_beside_a_limit_lifts_it_then_it_settles_back() {
        let dt = 0.05;
        let mut pair = CornerPair::new();
        for _ in 0..20 {
            pair.update(&slowing(80), None, false, false, false, true, dt);
        }
        assert!((side_scale(pair.lift) - SIDE).abs() < 1e-4, "rests at SIDE");
        assert!((side_alpha(pair.lift) - SIDE_ALPHA).abs() < 1e-4);
        // The driver turns it up one km/h every 0.3 s for 1.5 s.
        let mut peak: f32 = 0.0;
        let mut peak_alpha: f32 = 0.0;
        let mut last = side_scale(pair.lift);
        for i in 0..30 {
            let set = 81 + i / 6;
            pair.update(&slowing(set), None, false, false, false, true, dt);
            let now = side_scale(pair.lift);
            assert!((now - last).abs() < SIDE * 0.2, "no jump: {last} → {now}");
            last = now;
            peak = peak.max(now);
            peak_alpha = peak_alpha.max(side_alpha(pair.lift));
        }
        assert!(
            peak > SIDE * 1.45 && peak <= SIDE * LIFT + 1e-5,
            "peak {peak}"
        );
        assert!(
            peak_alpha > 0.98 && peak_alpha <= 1.0 + 1e-5,
            "peak_alpha {peak_alpha}"
        );
        // Let go: it stays up for 1.1 s (22 frames), then shrinks back to SIDE smoothly.
        for i in 0..50 {
            pair.update(&slowing(85), None, false, false, false, true, dt);
            let now = side_scale(pair.lift);
            assert!((now - last).abs() < SIDE * 0.2, "{i}: {last} → {now}");
            assert!(i < 22 || now <= last + 1e-6, "{i}: {last} → {now}");
            last = now;
        }
        assert!((side_scale(pair.lift) - SIDE).abs() < SIDE * 0.01, "{last}");
        assert!((side_alpha(pair.lift) - SIDE_ALPHA).abs() < 0.01);
    }

    #[test]
    fn lift_hold_is_preserved_while_setting_is_in_flight() {
        let dt = 0.05;
        let mut pair = CornerPair::new();
        for _ in 0..10 {
            pair.update(&slowing(80), None, false, false, false, true, dt);
        }
        // Set speed changes while hidden (in centre / flying home) for 4 s: hold must not drain.
        for _ in 0..80 {
            pair.update(&slowing(85), Some(1.0), true, false, true, true, dt);
        }
        assert!(pair.lift > 0.99, "lifted during flight: {}", pair.lift);
        // Once landed (hidden=false), it stays lifted for ~1.1 s before settling.
        for _ in 0..20 {
            pair.update(&slowing(85), None, false, false, false, true, dt);
            assert!(
                pair.lift > 0.99,
                "still lifted after landing: {}",
                pair.lift
            );
        }
        for _ in 0..35 {
            pair.update(&slowing(85), None, false, false, false, true, dt);
        }
        assert!(pair.lift < 0.02, "settled after hold: {}", pair.lift);
    }

    #[test]
    fn the_set_speed_alone_never_lifts() {
        let mut pair = CornerPair::new();
        for i in 0..40 {
            let t = Targets {
                corner_set: Some(80 + i / 4),
                ..Targets::default()
            };
            pair.update(&t, None, false, false, false, true, 0.05);
            assert_eq!(pair.lift, 0.0);
        }
    }
}
