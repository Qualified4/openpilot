//! High-speed cabin wind streaks and shared curve-perspective depth helpers.
//!
//! Equations are ported directly from the approved prototypes:
//! - Straight & accel/decel: `cavin-wind-j1.html` ("고친 나안")
//! - Curve & vanishing point: `cavin-curve-c2.html` ("1. 확실하게", `bend`, `Z = 85`)
//!
//! `Perspective`, `eye_fade`, and `num_dim` are structured so future tunnel lighting can share
//! the same depth projection, curve vanishing-point shift, and eye-avoidance fading.

use crate::{
    math::{clamp, cos, ease, exp, lerp, pow, sin, tanh, wrap},
    rig::Rgb,
};
use std::f32::consts::PI;

/// Streak colour matching existing speed streaks (`rgb(220, 245, 255)`).
pub const WIND_RGB: Rgb = [220.0, 245.0, 255.0];
/// Maximum vanishing-point horizontal shift for wind streaks (`Z = 85 px`).
pub const VANISH_Z: f32 = 85.0;
/// Curve lateral-acceleration scale (`tanh(|L| / 0.8)`).
pub const CURVE_SCALE: f32 = 0.8;
/// Horizontal screen centre of the 536x240 face.
pub const CENTER_X: f32 = 268.0;
/// Vertical vanishing origin of the wind field.
pub const ORIGIN_Y: f32 = 108.0;
/// Maximum `dt` integrated per frame so frame-time spikes never teleport streaks.
pub const MAX_STEP_DT: f32 = 0.05;

/// Deterministic per-streak seeds (`S`: 12 main streaks, `X6`: 14 curve top/bottom streaks).
#[derive(Clone, Copy, Debug)]
pub struct StreakSeed {
    pub a: f32,
    pub b: f32,
    pub index: usize,
}

fn proto_hash(i: usize, a: f64, b: f64, m: f64) -> f32 {
    let x = ((i as f64 * a + b).sin() * m).abs();
    (x - x.floor()) as f32
}

pub fn main_seeds() -> [StreakSeed; 12] {
    std::array::from_fn(|i| StreakSeed {
        a: proto_hash(i, 91.7, 3.3, 43758.5),
        b: proto_hash(i, 17.1, 0.7, 9631.3),
        index: i,
    })
}

pub fn curve_seeds() -> [StreakSeed; 14] {
    std::array::from_fn(|i| StreakSeed {
        a: proto_hash(i, 53.1, 1.9, 7919.3),
        b: proto_hash(i, 29.3, 2.7, 5417.7),
        index: i,
    })
}

fn init_phases<const N: usize>(seeds: &[StreakSeed; N]) -> [f32; N] {
    std::array::from_fn(|i| wrap(seeds[i].a + i as f32 * 0.618, 1.0))
}

/// Shared curve-perspective state reusable by both wind streaks and future tunnel lights.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Perspective {
    /// Curve magnitude `m = tanh(|L| / 0.8)` in `[0, 1)`.
    pub m: f32,
    /// Vanishing-point horizontal shift `D = sign(L) * m * z_shift` (px; negative = left, positive = right).
    pub vanish_dx: f32,
}

impl Perspective {
    /// Builds perspective from prototype-signed lateral `l_right` (positive = right curve, negative = left curve).
    pub fn from_lateral_right(l_right: f32, z_shift: f32) -> Self {
        if !l_right.is_finite() || !z_shift.is_finite() {
            return Self::default();
        }
        let m = tanh(l_right.abs() / CURVE_SCALE);
        let sign = if l_right > 0.0 {
            1.0
        } else if l_right < 0.0 {
            -1.0
        } else {
            0.0
        };
        Self {
            m,
            vanish_dx: sign * m * z_shift,
        }
    }

    /// Builds perspective from openpilot ISO lateral acceleration `v_ego * yaw_rate` (positive = left curve).
    pub fn from_openpilot_lateral(lateral_left_pos: f32, z_shift: f32) -> Self {
        Self::from_lateral_right(-lateral_left_pos, z_shift)
    }

    /// Horizontal shift at normalised depth `depth_norm` (`0` = far vanishing point, `1` = near viewer).
    /// Wind uses `depth_norm = v / 390.0, power = 1.7`; tunnel lights use `depth_norm = q, power = 1.8`.
    pub fn depth_shift(self, depth_norm: f32, power: f32) -> f32 {
        self.vanish_dx * pow(clamp(1.0 - depth_norm, 0.0, 1.0), power)
    }
}

/// Eye-avoidance attenuation around the actual eye centre `(eye_x, eye_y)` (body shift included).
pub fn eye_fade(x: f32, y: f32, eye_x: f32, eye_y: f32) -> f32 {
    let dx = (x - eye_x).abs() - 104.0;
    let dy = (y - eye_y).abs() - 48.0;
    if dy < 0.0 {
        clamp(dx / 22.0, 0.0, 1.0)
    } else if dx < 0.0 {
        clamp(dy / 8.0 + 0.2, 0.0, 1.0)
    } else {
        1.0
    }
}

/// Bottom-left corner speed-number dimming (`num` radial gradient at `(60, 205)`, r = 20..90, max 0.9).
pub fn num_dim(x: f32, y: f32) -> f32 {
    let dx = x - 60.0;
    let dy = y - 205.0;
    let d = (dx * dx + dy * dy).sqrt();
    let t = clamp((d - 20.0) / 70.0, 0.0, 1.0);
    1.0 - 0.9 * (1.0 - t)
}

/// `kn = 1 - (1 - cl((V - 80) / 30))^2` (0 at 80, ~0.556 at 90, 1 at 110+).
pub fn speed_strength(v_kph: f32) -> f32 {
    if !v_kph.is_finite() {
        return 0.0;
    }
    let u = 1.0 - clamp((v_kph - 80.0) / 30.0, 0.0, 1.0);
    1.0 - u * u
}

/// `t = cl((V - 110) / 35)`.
pub fn overspeed_t(v_kph: f32) -> f32 {
    if !v_kph.is_finite() {
        return 0.0;
    }
    clamp((v_kph - 110.0) / 35.0, 0.0, 1.0)
}

/// `(ac, de) = (sm(A / 7), sm(-A / 11))` where `A` is acceleration in `(km/h)/s`.
pub fn accel_factors(accel_kph_s: f32) -> (f32, f32) {
    if !accel_kph_s.is_finite() {
        return (0.0, 0.0);
    }
    (ease(accel_kph_s / 7.0), ease(-accel_kph_s / 11.0))
}

/// `lenK(t, ac, de) = (0.75 + 0.55 * t + 0.35 * ac) * (1 - 0.5 * de)`.
pub fn length_scale(t: f32, ac: f32, de: f32) -> f32 {
    (0.75 + 0.55 * t + 0.35 * ac) * (1.0 - 0.5 * de)
}

/// `f = (170 + 190 * kn + 420 * t + 110 * ac) * (1 - 0.65 * de)`.
pub fn flow_rate(kn: f32, t: f32, ac: f32, de: f32) -> f32 {
    (170.0 + 190.0 * kn + 420.0 * t + 110.0 * ac) * (1.0 - 0.65 * de)
}

/// Per-frame target inputs produced by `targets::targets`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WindInput {
    /// True only in driving scenes where cabin wind is permitted (never P0/P1, sleep, stop, reverse, stale/NaN).
    pub allowed: bool,
    /// Display speed `V` in km/h (cluster speed with `v_ego` fallback).
    pub speed_kph: f32,
    /// Longitudinal acceleration `a_ego` in m/s^2.
    pub accel_mps2: f32,
    /// Lateral acceleration `v_ego * yaw_rate` in m/s^2 (positive = left curve).
    pub lateral_mps2: f32,
    /// True while hard acceleration / hard braking speed streaks (`p::WIND`) are active.
    pub hard_active: bool,
}

/// Computed per-frame wind parameters ready for rendering and inspection.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WindFrame {
    pub k: f32,
    pub kn: f32,
    pub t: f32,
    pub ac: f32,
    pub de: f32,
    pub len_k: f32,
    pub flow: f32,
    pub perspective: Perspective,
    pub hard_suppress: f32,
}

/// Persistent phase and smoothed kinematics for high-speed cabin wind.
#[derive(Clone, Copy, Debug)]
pub struct WindState {
    speed_kph: f32,
    accel_kph_s: f32,
    curve_l: f32,
    hard_suppress: f32,
    tunnel_suppress: f32,
    gate: f32,
    pub phase_main: [f32; 12],
    pub phase_curve: [f32; 14],
    inited: bool,
}

impl Default for WindState {
    fn default() -> Self {
        Self::new()
    }
}

impl WindState {
    pub fn new() -> Self {
        let s = main_seeds();
        let x6 = curve_seeds();
        Self {
            speed_kph: 0.0,
            accel_kph_s: 0.0,
            curve_l: 0.0,
            hard_suppress: 0.0,
            tunnel_suppress: 0.0,
            gate: 0.0,
            phase_main: init_phases(&s),
            phase_curve: init_phases(&x6),
            inited: false,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advances smoothing filters and streak phases by `dt` seconds.
    pub fn update(&mut self, dt: f32, input: WindInput) {
        let dt = if dt.is_finite() && dt > 0.0 {
            dt.min(MAX_STEP_DT)
        } else {
            0.0
        };
        if !input.allowed || !input.speed_kph.is_finite() || input.speed_kph < 0.0 {
            self.gate = 0.0;
            self.inited = false;
            return;
        }
        let target_v = input.speed_kph;
        let target_a = if input.accel_mps2.is_finite() {
            clamp(input.accel_mps2 * 3.6, -20.0, 12.0)
        } else {
            0.0
        };
        let target_l = if input.lateral_mps2.is_finite() {
            -input.lateral_mps2
        } else {
            0.0
        };
        let target_hard = if input.hard_active { 1.0 } else { 0.0 };

        if !self.inited {
            self.speed_kph = target_v;
            self.accel_kph_s = target_a;
            self.curve_l = target_l;
            self.hard_suppress = target_hard;
            self.gate = 1.0;
            self.inited = true;
        } else if dt > 0.0 {
            // Smooth speed (tau = 0.20 s) to avoid flicker when hovering near 80 km/h.
            self.speed_kph += (target_v - self.speed_kph) * (1.0 - exp(-dt / 0.20));
            // Prototype A filter (tau = 0.25 s).
            self.accel_kph_s += (target_a - self.accel_kph_s) * (1.0 - exp(-dt / 0.25));
            // Prototype L filter (tau = 0.40 s).
            self.curve_l += (target_l - self.curve_l) * (1.0 - exp(-dt / 0.40));
            // Prototype HU/HD yield filter (tau = 0.12 s).
            self.hard_suppress += (target_hard - self.hard_suppress) * (1.0 - exp(-dt / 0.12));
            self.gate = 1.0;
        } else {
            self.gate = 1.0;
        }

        let frame = self.frame();
        if dt > 0.0 {
            let main = main_seeds();
            for (ph, seed) in self.phase_main.iter_mut().zip(main) {
                let rate = 0.8 + 0.4 * seed.b;
                *ph = wrap(*ph + dt * frame.flow * rate / 300.0, 1.0);
            }
            let curve = curve_seeds();
            for (ph, seed) in self.phase_curve.iter_mut().zip(curve) {
                let rate = 0.8 + 0.4 * seed.b;
                *ph = wrap(*ph + dt * frame.flow * rate / 300.0, 1.0);
            }
        }
    }

    /// Sets the tunnel visibility suppression (`0` outside tunnel, `1` fully inside tunnel).
    pub fn set_tunnel_suppress(&mut self, tunnel_k: f32) {
        self.tunnel_suppress = clamp(tunnel_k, 0.0, 1.0);
    }

    /// Computes the current frame's wind parameters.
    pub fn frame(&self) -> WindFrame {
        let kn = speed_strength(self.speed_kph);
        let t = overspeed_t(self.speed_kph);
        let (ac, de) = accel_factors(self.accel_kph_s);
        let len_k = length_scale(t, ac, de);
        let flow = flow_rate(kn, t, ac, de);
        let k = kn
            * (1.0 - clamp(self.hard_suppress, 0.0, 1.0))
            * (1.0 - clamp(self.tunnel_suppress, 0.0, 1.0))
            * self.gate;
        let perspective = Perspective::from_lateral_right(self.curve_l, VANISH_Z);
        WindFrame {
            k,
            kn,
            t,
            ac,
            de,
            len_k,
            flow,
            perspective,
            hard_suppress: self.hard_suppress,
        }
    }
}

/// Evaluates one streak's geometry and alpha matching `bend()` in `cavin-curve-c2.html`.
#[derive(Clone, Copy, Debug)]
pub struct StreakParams {
    pub r: f32,
    pub len: f32,
    pub half_w: f32,
    pub alpha: f32,
    pub dx: f32,
    pub dy: f32,
}

impl StreakParams {
    pub fn eval(
        frame: WindFrame,
        angle: f32,
        side: f32,
        seed: StreakSeed,
        p: f32,
        a0: f32,
        eye_x: f32,
        eye_y: f32,
    ) -> Option<Self> {
        let m = frame.perspective.m;
        let e = pow(p, 1.5);
        let r_start = lerp(146.0 - 14.0 * frame.t, 84.0, m);
        let r = lerp(r_start, 330.0, e);
        let len = (30.0 + seed.b * 34.0 + 56.0 * e) * frame.len_k * (1.0 + 0.35 * m);
        let dx = cos(angle) * side;
        let dy = sin(angle) * 0.72;

        let mut al = frame.k * 0.56 * (1.0 + 1.1 * m) * a0 * pow(sin(PI * p).max(0.0), 0.8);
        for v in [r, r + len * 0.5, r + len] {
            let x = CENTER_X + dx * v + frame.perspective.depth_shift(v / 390.0, 1.7);
            let y = ORIGIN_Y + dy * v;
            al *= eye_fade(x, y, eye_x, eye_y);
        }
        if al < 0.004 {
            return None;
        }
        let half_w = 0.5 * (3.0 + seed.b * 2.0) * (0.65 + 0.5 * e);
        Some(Self {
            r,
            len,
            half_w,
            alpha: al.min(0.9),
            dx,
            dy,
        })
    }

    pub fn point_at(&self, frame: WindFrame, v: f32) -> (f32, f32) {
        (
            CENTER_X + self.dx * v + frame.perspective.depth_shift(v / 390.0, 1.7),
            ORIGIN_Y + self.dy * v,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_rel_1pct(actual: f32, expected: f32, label: &str) {
        if expected.abs() < 1e-6 {
            assert!(
                actual.abs() < 1e-5,
                "{label}: actual={actual} expected={expected}"
            );
        } else {
            let rel = (actual - expected).abs() / expected.abs();
            assert!(
                rel <= 0.01,
                "{label}: actual={actual} expected={expected} rel={rel}"
            );
        }
    }

    #[test]
    fn speed_and_accel_formulas_match_prototype_within_1_percent() {
        // cavin-wind-j1.html "고친 나안": kn = 1 - (1 - cl((V-80)/30))^2
        assert_rel_1pct(speed_strength(80.0), 0.0, "kn@80");
        assert_rel_1pct(speed_strength(84.0), 1.0 - (26.0_f32 / 30.0).powi(2), "kn@84");
        assert_rel_1pct(speed_strength(90.0), 5.0 / 9.0, "kn@90");
        assert_rel_1pct(speed_strength(110.0), 1.0, "kn@110");
        assert_rel_1pct(speed_strength(140.0), 1.0, "kn@140");

        // t = cl((V-110)/35)
        assert_rel_1pct(overspeed_t(110.0), 0.0, "t@110");
        assert_rel_1pct(overspeed_t(140.0), 30.0 / 35.0, "t@140");
        assert_rel_1pct(overspeed_t(150.0), 1.0, "t@150");

        // Accel (+4 km/h/s) and decel (-6 km/h/s)
        let (ac_up, de_up) = accel_factors(4.0);
        assert!(ac_up > 0.5 && de_up == 0.0);
        let len_up = length_scale(0.0, ac_up, de_up);
        let len_flat = length_scale(0.0, 0.0, 0.0);
        assert!(len_up > len_flat);
        assert!(flow_rate(1.0, 0.0, ac_up, de_up) > flow_rate(1.0, 0.0, 0.0, 0.0));

        let (ac_dn, de_dn) = accel_factors(-6.0);
        assert!(ac_dn == 0.0 && de_dn > 0.5);
        assert!(length_scale(0.0, ac_dn, de_dn) < len_flat);
        assert!(flow_rate(1.0, 0.0, ac_dn, de_dn) < flow_rate(1.0, 0.0, 0.0, 0.0));
    }

    #[test]
    fn curve_vanishing_point_sign_opposes_face_body_shift() {
        // Left curve: openpilot lateral = v_ego * yaw_rate > 0 (+1.0 m/s^2)
        // Prototype L = -1.0 -> D = -tanh(1.0/0.8)*85 < 0 (vanishing point moves LEFT),
        // while BodyX > 0 shifts the face RIGHT.
        let expected_m = (1.0_f64 / 0.8).tanh() as f32;
        let expected_d = expected_m * 85.0;

        let left = Perspective::from_openpilot_lateral(1.0, VANISH_Z);
        assert_rel_1pct(left.m, expected_m, "left.m");
        assert_rel_1pct(left.vanish_dx, -expected_d, "left.D");
        assert!(left.vanish_dx < 0.0);

        let right = Perspective::from_openpilot_lateral(-1.0, VANISH_Z);
        assert_rel_1pct(right.m, expected_m, "right.m");
        assert_rel_1pct(right.vanish_dx, expected_d, "right.D");
        assert!(right.vanish_dx > 0.0);

        let straight = Perspective::from_openpilot_lateral(0.0, VANISH_Z);
        assert_eq!(straight.m, 0.0);
        assert_eq!(straight.vanish_dx, 0.0);
    }

    #[test]
    fn speed_jitter_around_80_does_not_flicker() {
        let mut st = WindState::new();
        let mut ks = Vec::new();
        for i in 0..80 {
            let v = if i % 2 == 0 { 79.4 } else { 80.6 };
            st.update(
                0.05,
                WindInput {
                    allowed: true,
                    speed_kph: v,
                    accel_mps2: 0.0,
                    lateral_mps2: 0.0,
                    hard_active: false,
                },
            );
            ks.push(st.frame().k);
        }
        let max_step = ks
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0_f32, f32::max);
        assert!(max_step < 0.02, "flicker step {max_step}");
    }

    #[test]
    fn large_dt_jump_does_not_teleport_phase_and_nan_produces_no_wind() {
        let mut st = WindState::new();
        let input = WindInput {
            allowed: true,
            speed_kph: 110.0,
            accel_mps2: 0.0,
            lateral_mps2: 0.0,
            hard_active: false,
        };
        st.update(0.0, input);
        let p0 = st.phase_main;
        st.update(5.0, input);
        let p1 = st.phase_main;

        let mut st_clamped = WindState::new();
        st_clamped.update(0.0, input);
        st_clamped.update(MAX_STEP_DT, input);
        assert_eq!(p1, st_clamped.phase_main);
        assert_ne!(p0, p1);

        st.update(
            0.05,
            WindInput {
                allowed: true,
                speed_kph: f32::NAN,
                accel_mps2: f32::NAN,
                lateral_mps2: f32::NAN,
                hard_active: false,
            },
        );
        assert_eq!(st.frame().k, 0.0);
    }
}
