//! Scalar helpers. Transcendentals go through f64 (`sin`, `cos`, `exp`, `atan2`), which the UI binary
//! already imports, so the face adds no new libm symbols (`sinf`, `expf`, …) to the ELF.
pub fn sin(x: f32) -> f32 {
    f64::from(x).sin() as f32
}
pub fn cos(x: f32) -> f32 {
    f64::from(x).cos() as f32
}
pub fn exp(x: f32) -> f32 {
    f64::from(x).exp() as f32
}
pub fn atan2(y: f32, x: f32) -> f32 {
    f64::from(y).atan2(f64::from(x)) as f32
}
pub fn pow(x: f32, y: f32) -> f32 {
    f64::from(x).powf(f64::from(y)) as f32
}
/// Hyperbolic tangent via `exp` (f64) so no `tanhf` / `tanh` dynsym is added.
pub fn tanh(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let e = exp(-2.0 * x.abs());
    let m = (1.0 - e) / (1.0 + e);
    if x < 0.0 {
        -m
    } else {
        m
    }
}
/// NaN-safe clamp: NaN becomes `lo`.
pub fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    if x.is_nan() {
        lo
    } else {
        x.max(lo).min(hi)
    }
}
pub fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}
/// Smoothstep-like ease used throughout the mockup (`ease`).
pub fn ease(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}
pub fn ease_in(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0);
    x * x * x
}
/// Breathing in: gathers pace slowly and settles at the top.
pub fn inhale(x: f32) -> f32 {
    ease(pow(clamp(x, 0.0, 1.0), 1.4))
}
/// Breathing out: lets go early, then sinks ever more slowly.
pub fn exhale(x: f32) -> f32 {
    ease(pow(clamp(x, 0.0, 1.0), 0.6))
}
pub fn back_out(x: f32) -> f32 {
    let x = clamp(x, 0.0, 1.0) - 1.0;
    let s = 1.9;
    1.0 + (s + 1.0) * x * x * x + s * x * x
}
/// `x mod m` in [0, m).
pub fn wrap(x: f32, m: f32) -> f32 {
    if m <= 0.0 || !x.is_finite() {
        return 0.0;
    }
    // floor-based (frintm on aarch64): `%` on floats would import fmodf
    let r = x - (x / m).floor() * m;
    clamp(r, 0.0, m)
}
/// Deterministic hash noise in [0, 1) (mockup `rnd`).
/// Mockup hash `fract(sin(k·a + b) · 43758.5453)`, in f64 like the browser: with f32 constants
/// (12.9898f32 ≠ 12.9898) the result drifted and the idle styles / glances ran in a different order.
pub fn rnd(k: f32, a: f64, b: f64) -> f32 {
    let x = (f64::from(k) * a + b).sin() * 43758.5453;
    (x - x.floor()) as f32
}

/// Mockup `Math.abs(sin(k·a + b) · 43758.5453) % 1` (abs before the fraction).
pub fn rnd_abs(k: f32, a: f64, b: f64) -> f32 {
    let x = ((f64::from(k) * a + b).sin() * 43758.5453).abs();
    (x - x.floor()) as f32
}
