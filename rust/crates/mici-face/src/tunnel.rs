//! Cabin tunnel lighting state and perspective geometry.
//!
//! Ported from the approved `cavin-tunnel-o1.html` panel 2 ("2. 점선 위쪽만", `MODE = 1`)
//! with "벽을 진하게" enabled (`FULL = 1`: `WALL = 1.1`, `LAMP = 1.0`).
//! Shares curve perspective (`Perspective`, `VANISH_Z`) and corner dimming (`num_dim`) with `wind`.

use crate::{
    math::{clamp, ease, exp, pow, wrap},
    rig::Rgb,
    wind::{Perspective, CENTER_X, MAX_STEP_DT, VANISH_Z},
};

/// Horizontal vanishing point (536x240 centre).
pub const VX: f32 = CENTER_X;
/// Vertical vanishing point for tunnel walls, bands, floor, and lane lines.
pub const VY: f32 = 142.0;
/// Vertical offset added to wall/floor `y` before perspective scaling.
pub const HI: f32 = 68.0;
/// Subtle parabolic bow on the tunnel cross-section.
pub const BOW: f32 = 20.0;
/// Nearest scale floor for vault/band quads.
pub const S0: f32 = 0.05;
/// Vanishing-point Y used by ceiling corner dots and ceiling lamps.
pub const DOT_VY: f32 = 100.0;

/// Confirmed fixed intensity ("벽을 진하게" ON: `FULL = 1`).
pub const WALL: f32 = 1.1;
pub const LAMP: f32 = 1.0;

/// Fade-in duration in seconds (`K` ramp up).
pub const FADE_IN_SECS: f32 = 1.8;
/// Fade-out duration in seconds (`K` ramp down; shorter to compensate for late naviTunnel fall).
pub const FADE_OUT_SECS: f32 = 0.8;
/// Depth advance per second at 90 km/h (`1.55 * V / 90`).
pub const DEPTH_RATE_AT_90: f32 = 1.55;
/// Depth spacing between consecutive lamps / light pools.
pub const LAMP_DZ: f32 = 1.05;
/// Full depth span of the ceiling dotted guide line (`1.67 / 1.55 ≈ 1.077 s` at 90 km/h).
pub const DOT_SPAN: f32 = 1.67;

/// Palette colours from `cavin-tunnel-o1.html`.
pub const AMB_RGB: Rgb = [214.0, 140.0, 52.0];
pub const TILE_RGB: Rgb = [236.0, 232.0, 220.0];
pub const STRIPE_RGB: Rgb = [240.0, 170.0, 40.0];
pub const LANE_RGB: Rgb = [255.0, 255.0, 255.0];
pub const WARM_RGB: Rgb = [255.0, 206.0, 128.0];

/// Perspective X projection for tunnel vault, bands, lanes, and light pools.
#[inline]
pub fn sx(x: f32, s: f32, vanish_dx: f32) -> f32 {
    VX + x * s + vanish_dx * pow(clamp(1.0 - s / 1.25, 0.0, 1.0), 1.7)
}

/// Perspective Y projection for tunnel vault, bands, lanes, and light pools.
#[inline]
pub fn sy(y: f32, s: f32, x: f32) -> f32 {
    let u = x * s / 268.0;
    VY + (y + HI) * s + BOW * u * u
}

/// Perspective X projection for ceiling corner dots and ceiling lamps.
#[inline]
pub fn ceil_sx(x: f32, s: f32, vanish_dx: f32) -> f32 {
    VX + x * s + vanish_dx * pow(clamp(1.0 - (s - 0.4) / 0.8, 0.0, 1.0), 1.6)
}

/// Distance-from-vanishing-point radial falloff (`far()` in `cavin-tunnel-o1.html`).
#[inline]
pub fn far_alpha(px: f32, py: f32, vanish_dx: f32, a: f32, radius: f32) -> f32 {
    let cxx = VX + vanish_dx * 0.9;
    let dx = px - cxx;
    let dy = py - VY;
    let d = (dx * dx + dy * dy).sqrt();
    let u = clamp((d - 8.0) / (radius - 8.0), 0.0, 1.0);
    let factor = if u < 0.25 {
        0.12 + (0.40 - 0.12) * (u / 0.25)
    } else {
        0.40 + (1.0 - 0.40) * ((u - 0.25) / 0.75)
    };
    a * factor
}

/// Per-frame target inputs produced by `targets::targets`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TunnelInput {
    /// False on P0/P1 warnings, sleep/doze, reverse, park/offroad. True on standstill inside a tunnel.
    pub allowed: bool,
    /// Debounced tunnel occupancy from `director::TunnelState`.
    pub in_tunnel: bool,
    /// Display speed in km/h (0.0 at standstill -> tunnel lighting freezes in place).
    pub speed_kph: f32,
    /// Openpilot ISO lateral acceleration `v_ego * yaw_rate` (positive = left curve).
    pub lateral_mps2: f32,
}

/// Computed per-frame tunnel lighting parameters ready for rendering and inspection.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TunnelFrame {
    /// Smoothed visibility `sm(K)` in `[0, 1]`, zero when disallowed.
    pub k: f32,
    /// Raw linear fade `K` in `[0, 1]`.
    pub fade_raw: f32,
    /// Fractional lamp cycle `run % 1` in `[0, 1)`.
    pub lamp_frac: f32,
    /// Fractional dot span cycle in `[0, 1)`.
    pub dot_frac: f32,
    /// Shared curve perspective (`D = ±85 * tanh(|L| / 0.8)`).
    pub perspective: Perspective,
}

/// Persistent fade, accumulated depth, and smoothed curve state for tunnel lighting.
#[derive(Clone, Copy, Debug, Default)]
pub struct TunnelState {
    fade_raw: f32,
    depth_lamp: f32,
    depth_dot: f32,
    curve_l: f32,
    visible: bool,
    inited: bool,
}

impl TunnelState {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Advances fade, depth, and curve smoothing by `dt` seconds.
    pub fn update(&mut self, dt: f32, input: TunnelInput) {
        let dt = if dt.is_finite() && dt > 0.0 {
            dt.min(MAX_STEP_DT)
        } else {
            0.0
        };
        self.visible = input.allowed;
        let target_l = if input.lateral_mps2.is_finite() {
            -input.lateral_mps2
        } else {
            0.0
        };

        if !self.inited {
            self.fade_raw = if input.allowed && input.in_tunnel {
                1.0
            } else {
                0.0
            };
            self.curve_l = target_l;
            self.inited = true;
        } else if dt > 0.0 {
            let delta = if input.in_tunnel {
                dt / FADE_IN_SECS
            } else {
                -dt / FADE_OUT_SECS
            };
            self.fade_raw = clamp(self.fade_raw + delta, 0.0, 1.0);
            self.curve_l += (target_l - self.curve_l) * (1.0 - exp(-dt / 0.40));
        }

        if dt > 0.0 {
            let v = if input.speed_kph.is_finite() && input.speed_kph > 0.0 {
                input.speed_kph
            } else {
                0.0
            };
            let dd = dt * DEPTH_RATE_AT_90 * (v / 90.0);
            self.depth_lamp = wrap(self.depth_lamp + dd, LAMP_DZ);
            self.depth_dot = wrap(self.depth_dot + dd, DOT_SPAN);
        }
    }

    pub fn frame(&self) -> TunnelFrame {
        let k = if self.visible {
            ease(self.fade_raw)
        } else {
            0.0
        };
        TunnelFrame {
            k,
            fade_raw: self.fade_raw,
            lamp_frac: wrap(self.depth_lamp / LAMP_DZ, 1.0),
            dot_frac: wrap(self.depth_dot / DOT_SPAN, 1.0),
            perspective: Perspective::from_lateral_right(self.curve_l, VANISH_Z),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn depth_speed_passes_one_span_in_1_08s_at_90_and_scales_with_speed() {
        let step_span = |v_kph: f32, secs: f32| -> f32 {
            let mut st = TunnelState::new();
            let input = TunnelInput {
                allowed: true,
                in_tunnel: true,
                speed_kph: v_kph,
                lateral_mps2: 0.0,
            };
            st.update(0.0, input);
            let mut total_dot = 0.0_f32;
            let mut prev = st.frame().dot_frac;
            let steps = (secs / 0.02).round() as usize;
            for _ in 0..steps {
                st.update(0.02, input);
                let cur = st.frame().dot_frac;
                let mut d = cur - prev;
                if d < 0.0 {
                    d += 1.0;
                }
                total_dot += d;
                prev = cur;
            }
            total_dot
        };

        // At 90 km/h, 1 full dot span (1.67 / 1.55 = 1.0774 s) takes ~1.08 s.
        let spans_90 = step_span(90.0, 1.08);
        assert!(
            (spans_90 - 1.0).abs() < 0.01,
            "90 km/h in 1.08s: spans={spans_90}"
        );

        // Proportional to speed at 60 (2/3) and 120 (4/3), frozen at 0.
        let spans_60 = step_span(60.0, 1.08);
        let spans_120 = step_span(120.0, 1.08);
        let spans_0 = step_span(0.0, 1.08);
        assert!(
            (spans_60 / spans_90 - 60.0 / 90.0).abs() < 0.005,
            "60/90 ratio: {}",
            spans_60 / spans_90
        );
        assert!(
            (spans_120 / spans_90 - 120.0 / 90.0).abs() < 0.005,
            "120/90 ratio: {}",
            spans_120 / spans_90
        );
        assert_eq!(spans_0, 0.0);
    }

    #[test]
    fn partial_entry_exit_fades_from_current_level_and_dt_jump_clamps() {
        let mut st = TunnelState::new();
        let out = TunnelInput {
            allowed: true,
            in_tunnel: false,
            speed_kph: 90.0,
            lateral_mps2: 0.0,
        };
        let inside = TunnelInput {
            in_tunnel: true,
            ..out
        };
        st.update(0.0, out);
        // Enter for 0.72 s -> K = 0.72 / 1.8 = 0.4
        for _ in 0..18 {
            st.update(0.04, inside);
        }
        assert!((st.frame().fade_raw - 0.4).abs() < 0.01);
        // Exit immediately from 0.4 -> should decrease smoothly at 0.8 s rate without jumping
        st.update(0.04, out);
        assert!(
            (st.frame().fade_raw - (0.4 - 0.04 / FADE_OUT_SECS)).abs() < 1e-3,
            "fade_raw={}",
            st.frame().fade_raw
        );
        // Re-enter mid-exit -> should rise smoothly from current level at 1.8 s rate without jumping
        let mid_exit = st.frame().fade_raw;
        st.update(0.04, inside);
        assert!(
            (st.frame().fade_raw - (mid_exit + 0.04 / FADE_IN_SECS)).abs() < 1e-3,
            "mid_exit={mid_exit} after={}",
            st.frame().fade_raw
        );
        // Full exit from 1.0 finishes in 0.8 s
        for _ in 0..50 {
            st.update(0.04, inside);
        }
        assert_eq!(st.frame().fade_raw, 1.0);
        for _ in 0..10 {
            st.update(0.04, out);
        }
        assert!((st.frame().fade_raw - 0.5).abs() < 1e-3);
        for _ in 0..10 {
            st.update(0.04, out);
        }
        assert_eq!(st.frame().fade_raw, 0.0);

        // Large dt spike is clamped to MAX_STEP_DT
        let mut a = TunnelState::new();
        let mut b = TunnelState::new();
        a.update(0.0, inside);
        b.update(0.0, inside);
        a.update(4.0, inside);
        b.update(MAX_STEP_DT, inside);
        assert_eq!(a.frame().lamp_frac, b.frame().lamp_frac);
        assert_eq!(a.frame().dot_frac, b.frame().dot_frac);
    }
}
