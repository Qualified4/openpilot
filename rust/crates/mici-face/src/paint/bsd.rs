//! Blind-spot lines along the left and right screen edges: the same lines as before, but each side
//! grows out of the middle and shrinks back on its own clock, so one side never cuts the other.

use super::{Pen, H, W};
use crate::canvas::Error;
use crate::math::{clamp, ease, sin};
use crate::rig::Rgb;

const ENTER: f32 = 0.3;
const LEAVE: f32 = 0.24;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lines {
    /// Per side, 0 hidden → 1 full length, linear in time.
    pub level: [f32; 2],
    last_t: Option<f32>,
}

impl Lines {
    /// Advances both sides to time `t`. A time that is not finite, or goes back, counts as no time.
    pub fn update(&mut self, on: [bool; 2], t: f32) {
        let dt = match self.last_t {
            Some(last) if t.is_finite() => clamp(t - last, 0.0, 0.1),
            _ => 0.0,
        };
        if t.is_finite() {
            self.last_t = Some(t);
        }
        for (level, on) in self.level.iter_mut().zip(on) {
            *level = if on {
                (*level + dt / ENTER).min(1.0)
            } else {
                (*level - dt / LEAVE).max(0.0)
            };
        }
    }

    /// The drawn line of `side` (0 left): top, bottom and opacity.
    pub fn span(&self, side: usize) -> Option<(f32, f32, f32)> {
        let k = ease(*self.level.get(side)?);
        if k <= 0.004 {
            return None;
        }
        let half = (H / 2.0 - 24.0) * k;
        let top = if side == 0 { 64.0 } else { 24.0 };
        Some(((H / 2.0 - half).max(top), H / 2.0 + half, k))
    }

    pub fn draw(&self, pen: &mut Pen<'_>, c: Rgb, t: f32) -> Result<(), Error> {
        let t = if t.is_finite() { t } else { 0.0 };
        let pul = 0.85 + 0.15 * sin(t * 2.0);
        for (side, bx) in [7.0, W - 7.0].into_iter().enumerate() {
            let Some((y0, y1, k)) = self.span(side) else {
                continue;
            };
            pen.line((bx, y0), (bx, y1), 16.0, c, pul * 0.25 * k)?;
            pen.line((bx, y0), (bx, y1), 10.0, c, pul * k)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 60.0;

    fn run(lines: &mut Lines, t: &mut f32, on: [bool; 2], secs: f32) {
        let end = *t + secs;
        while *t < end {
            *t += DT;
            lines.update(on, *t);
        }
    }

    #[test]
    fn full_lines_keep_the_original_place_and_length() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, true], 1.0);
        assert_eq!(lines.span(0), Some((64.0, 216.0, 1.0)));
        assert_eq!(lines.span(1), Some((24.0, 216.0, 1.0)));
    }

    #[test]
    fn one_side_opens_and_closes_while_the_other_holds() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, false], 1.0);
        let held = lines.span(0);
        let mut last = 0.0;
        let mut frames = 0;
        for on in [true, false] {
            for _ in 0..40 {
                run(&mut lines, &mut t, [true, on], DT);
                assert_eq!(lines.span(0), held, "left must not move");
                let len = lines.span(1).map_or(0.0, |(y0, y1, _)| y1 - y0);
                assert!((len - last).abs() < 22.0, "jump {last} → {len}");
                if len > 0.0 && last > 0.0 {
                    frames += 1;
                }
                last = len;
            }
        }
        assert!(frames > 20, "right should animate over several frames");
        assert!(lines.span(1).is_none());
        // Reversing midway continues from where it was.
        run(&mut lines, &mut t, [true, true], 0.12);
        let mid = lines.level[1];
        lines.update([true, false], t + DT);
        assert!((lines.level[1] - mid).abs() < 0.1);
    }

    #[test]
    fn times_that_are_not_finite_or_go_back_stay_still() {
        let mut lines = Lines::default();
        let mut t = 0.0;
        run(&mut lines, &mut t, [true, false], 0.15);
        let before = lines.level;
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -50.0] {
            lines.update([false, true], bad);
            assert_eq!(lines.level, before, "{bad}");
        }
    }
}
