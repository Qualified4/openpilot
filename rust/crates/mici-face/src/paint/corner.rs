//! The set speed beside a limit in the bottom-left corner: how large it is while the driver turns
//! it, and how it looks when it flies home from the centre.

use super::{mix, SIDE, SIDE_ALPHA};
use crate::math::{clamp, lerp};
use crate::rig::Rgb;

/// Size of the set speed beside a limit while it is being turned, relative to `SIDE`. It grows
/// to the right, away from the limit, and stays inside the bottom edge.
pub const LIFT: f32 = 1.3;

/// Scale of the set speed beside a limit. `lift`: 0 at rest, 1 while the driver turns it.
pub fn side_scale(lift: f32) -> f32 {
    SIDE * lerp(1.0, LIFT, clamp(lift, 0.0, 1.0))
}

/// Colour and alpha of the set speed flying home, `ek` 0 in the centre → 1 landed. Beside a limit
/// it lands as the corner pair draws it there (mint, faint); alone it lands in the corner colour.
pub fn landing(beside: bool, from: Rgb, corner: Rgb, mint: Rgb, ek: f32) -> (Rgb, f32) {
    if beside {
        (mix(from, mint, ek), lerp(1.0, SIDE_ALPHA, ek))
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
        let (c, a) = landing(true, white, orange, DAY.mint, 1.0);
        assert_eq!(c, DAY.mint);
        assert!((a - SIDE_ALPHA).abs() < 1e-6);
        // On the way it never passes through orange: every channel moves straight to mint.
        for i in 0..=20 {
            let (c, a) = landing(true, white, orange, DAY.mint, i as f32 / 20.0);
            for ch in 0..3 {
                let (lo, hi) = (white[ch].min(DAY.mint[ch]), white[ch].max(DAY.mint[ch]));
                assert!((lo - 1e-6..=hi + 1e-6).contains(&c[ch]), "{i}: {c:?}");
            }
            assert!((SIDE_ALPHA - 1e-6..=1.0 + 1e-6).contains(&a));
        }
        // Alone in the corner it still lands in the corner colour at full strength.
        assert_eq!(landing(false, white, orange, DAY.mint, 1.0), (orange, 1.0));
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
            pair.update(&slowing(80), false, false, true, dt);
        }
        assert!((side_scale(pair.lift) - SIDE).abs() < 1e-4, "rests at SIDE");
        // The driver turns it up one km/h every 0.3 s for 1.5 s.
        let mut peak: f32 = 0.0;
        let mut last = side_scale(pair.lift);
        for i in 0..30 {
            let set = 81 + i / 6;
            pair.update(&slowing(set), false, false, true, dt);
            let now = side_scale(pair.lift);
            assert!((now - last).abs() < SIDE * 0.15, "no jump: {last} → {now}");
            last = now;
            peak = peak.max(now);
        }
        assert!(
            peak > SIDE * 1.25 && peak <= SIDE * LIFT + 1e-5,
            "peak {peak}"
        );
        // Let go: it stays up a moment, then shrinks back to SIDE smoothly.
        for i in 0..40 {
            pair.update(&slowing(85), false, false, true, dt);
            let now = side_scale(pair.lift);
            assert!((now - last).abs() < SIDE * 0.15, "{i}: {last} → {now}");
            assert!(i < 14 || now <= last + 1e-6, "{i}: {last} → {now}");
            last = now;
        }
        assert!((side_scale(pair.lift) - SIDE).abs() < SIDE * 0.01, "{last}");
    }

    #[test]
    fn the_set_speed_alone_never_lifts() {
        let mut pair = CornerPair::new();
        for i in 0..40 {
            let t = Targets {
                corner_set: Some(80 + i / 4),
                ..Targets::default()
            };
            pair.update(&t, false, false, true, 0.05);
            assert_eq!(pair.lift, 0.0);
        }
    }
}
