//! Fixed-size least squares over the jerk sequence of the next ten seconds.
//!
//! Every cost row is a lower-triangular Toeplitz map of the jerk sequence
//! (acceleration, speed or position change), so a row block is described by
//! its kernel alone and nothing is allocated.

pub const N: usize = 40;
pub const STEP: f64 = 0.25;

pub type Vector = [f64; N];
pub type Matrix = [[f64; N]; N];

/// Acceleration change after `m + 1` steps of unit jerk at one step.
pub const fn accel_kernel() -> Vector {
    [STEP; N]
}

pub fn speed_kernel() -> Vector {
    std::array::from_fn(|m| STEP * STEP * (m as f64 + 1.))
}

pub fn position_kernel() -> Vector {
    std::array::from_fn(|m| {
        let m = m as f64;
        STEP * STEP * STEP * (m + 1.) * (m + 2.) / 2.
    })
}

/// `kernel_a + scale * kernel_b`.
pub fn combine(a: &Vector, scale: f64, b: &Vector) -> Vector {
    std::array::from_fn(|m| a[m] + scale * b[m])
}

/// `(M u)_i` for the Toeplitz map with this kernel.
pub fn apply(kernel: &Vector, u: &Vector) -> Vector {
    std::array::from_fn(|i| (0..=i).map(|j| kernel[i - j] * u[j]).sum())
}

/// `h += M^T diag(w) M`.
pub fn add_gram(h: &mut Matrix, kernel: &Vector, w: &Vector) {
    for p in 0..N {
        for q in p..N {
            let s: f64 = (q..N).map(|i| w[i] * kernel[i - p] * kernel[i - q]).sum();
            h[p][q] += s;
            if q != p {
                h[q][p] += s;
            }
        }
    }
}

/// `g += M^T y`.
pub fn add_transpose(g: &mut Vector, kernel: &Vector, y: &Vector) {
    for (p, out) in g.iter_mut().enumerate() {
        *out += (p..N).map(|i| kernel[i - p] * y[i]).sum::<f64>();
    }
}

/// Solve `h x = g` in place by Cholesky. Returns `None` if `h` is not positive definite.
pub fn solve(h: &mut Matrix, g: &Vector) -> Option<Vector> {
    for j in 0..N {
        let row_j = &mut h[j];
        let d = row_j[j] - row_j[..j].iter().map(|x| x * x).sum::<f64>();
        if d.is_nan() || d <= 1e-12 {
            return None;
        }
        let d = d.sqrt();
        row_j[j] = d;
        for i in j + 1..N {
            let (upper, lower) = h.split_at_mut(i);
            let (row_j, row_i) = (&upper[j], &mut lower[0]);
            let s = row_i[j] - dot(&row_i[..j], &row_j[..j]);
            row_i[j] = s / d;
        }
    }
    let mut y = [0.; N];
    for i in 0..N {
        y[i] = (g[i] - dot(&h[i][..i], &y[..i])) / h[i][i];
    }
    let mut x = [0.; N];
    for i in (0..N).rev() {
        let s: f64 = (i + 1..N).map(|k| h[k][i] * x[k]).sum();
        x[i] = (y[i] - s) / h[i][i];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dense(kernel: &Vector) -> Matrix {
        std::array::from_fn(|i| std::array::from_fn(|j| if j <= i { kernel[i - j] } else { 0. }))
    }

    #[test]
    fn kernels_integrate_jerk() {
        // Unit jerk for the first step only: a = 0.25, v grows by 0.0625 per step.
        let mut u = [0.; N];
        u[0] = 1.;
        let a = apply(&accel_kernel(), &u);
        let v = apply(&speed_kernel(), &u);
        let x = apply(&position_kernel(), &u);
        assert!((a[N - 1] - 0.25).abs() < 1e-12);
        assert!((v[3] - 4. * 0.0625).abs() < 1e-12);
        // Position is the running sum of speed times the step.
        let mut sum = 0.;
        for i in 0..N {
            sum += v[i] * STEP;
            assert!((x[i] - sum).abs() < 1e-12);
        }
    }

    #[test]
    fn gram_matches_dense_product() {
        let k = position_kernel();
        let w: Vector = std::array::from_fn(|i| (i % 3) as f64);
        let mut h = [[0.; N]; N];
        add_gram(&mut h, &k, &w);
        let m = dense(&k);
        for p in 0..N {
            for q in 0..N {
                let want: f64 = (0..N).map(|i| w[i] * m[i][p] * m[i][q]).sum();
                assert!((h[p][q] - want).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn cholesky_solves_and_rejects() {
        let mut h = [[0.; N]; N];
        for (i, row) in h.iter_mut().enumerate() {
            row[i] = 2.;
        }
        add_gram(&mut h, &speed_kernel(), &[1.; N]);
        let want: Vector = std::array::from_fn(|i| (i as f64).sin());
        let mut g = [0.; N];
        for (p, out) in g.iter_mut().enumerate() {
            *out = (0..N).map(|q| h[p][q] * want[q]).sum();
        }
        let x = solve(&mut h.clone(), &g).unwrap();
        for i in 0..N {
            assert!((x[i] - want[i]).abs() < 1e-9);
        }
        let mut bad = [[0.; N]; N];
        assert!(solve(&mut bad, &g).is_none());
    }
}
