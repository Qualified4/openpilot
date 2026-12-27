//! Bored looks for a long plain drive or wait. The section control mood and the rare idle scripts of
//! cruising and standing still share them.
use crate::{
    math::{clamp, ease, lerp, sin},
    rig::{F, FACE_COUNT},
};
use core::f32::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bored {
    /// Long unimpressed half eyes, only the gaze wanders slowly to one side and the other.
    Sour,
    /// The lids slide down with the head, a small start, and they are open again.
    Nod,
    /// Staring at nothing up in a corner, the head a little aside.
    Blank,
}

/// 1 between `a` and `b`, eased over `ramp` at both ends.
fn hold(t: f32, a: f32, b: f32, ramp: f32) -> f32 {
    ease((t - a) / ramp) * ease((b - t) / ramp)
}

impl Bored {
    /// The face `q` seconds into a look `len` seconds long, on top of the scene's own; `side` (-1 or 1)
    /// is where it looks first. Starts and ends on the face it was given.
    pub(crate) fn pose(self, face: &mut [f32; FACE_COUNT], q: f32, len: f32, side: f32) {
        let k = hold(q, 0.0, len, 0.6);
        let mut to = |key: F, value: f32, k: f32| {
            let v = &mut face[key as usize];
            *v = lerp(*v, value, k);
        };
        match self {
            Bored::Sour => {
                let half = 0.5 * len;
                let look = hold(q, half, len - 0.5, 1.1) - hold(q, 0.6, half, 1.1);
                to(F::Sour, 1.0, k);
                to(F::Ew, 80.0, k);
                to(F::LidT, 0.0, k);
                to(F::Tilt, 0.0, k);
                to(F::Gx, 17.0 * side * look, k);
                to(F::Gy, 1.0, k);
            }
            Bored::Nod => {
                // down slowly, one start, half way down again and up
                let start = 0.52 * len;
                let sink = clamp((q - 0.3) / (start - 0.3), 0.0, 1.0);
                let sink = sink * sink * (3.0 - 2.0 * sink);
                let wake = ease((q - start) / 0.16);
                let tail = 0.35 * hold(q, start + 0.7, len - 0.1, 0.8);
                let shut = sink * (1.0 - wake) + tail;
                let jump = wake * (1.0 - ease((q - start - 0.2) / 0.5));
                // lower and rounder rather than cut flat by a lid, down to a line
                to(F::Eh, 11.0, shut);
                to(F::Er, 6.0, shut);
                to(F::LidT, 0.0, shut);
                to(F::Gx, 0.0, k);
                to(F::Gy, 17.0, shut);
                to(F::Rot, 0.05 * side, shut);
                to(F::Eh, 90.0, jump);
                to(F::Gy, -6.0, jump);
                face[F::Jx as usize] += 3.0 * jump * sin((q - start) * 6.0 * PI);
            }
            Bored::Blank => {
                to(F::Gx, 19.0 * side, k);
                to(F::Gy, -13.0, k);
                to(F::Rot, 0.085 * side, k);
                // vacant: open, tall and narrow
                to(F::LidT, 0.0, k);
                to(F::Eh, 82.0, k);
                to(F::Ew, 60.0, k);
            }
        }
    }
}
