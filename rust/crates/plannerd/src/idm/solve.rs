//! Least-jerk plan over 5 s: a Riccati recursion around the last path, three times.
use super::Tuning;

pub const NODES: usize = 25;
pub const STEP: f64 = 0.2;
const PASSES: usize = 3;

/// Position, speed and acceleration.
pub(super) type State = [f64; 3];

/// Wanted speed at one node and how fast it falls per metre driven.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Wanted {
    pub speed: f64,
    pub slope: f64,
    /// Errors well below this cost little, m/s.
    pub sponge: f64,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Path {
    pub jerk: [f64; NODES],
    /// The state at the end of each step.
    pub state: [State; NODES],
}

impl Default for Path {
    fn default() -> Self {
        Self {
            jerk: [0.; NODES],
            state: [[0.; 3]; NODES],
        }
    }
}

const A: [[f64; 3]; 3] = [[1., STEP, STEP * STEP / 2.], [0., 1., STEP], [0., 0., 1.]];
const B: State = [STEP * STEP * STEP / 6., STEP * STEP / 2., STEP];

fn advance(z: State, jerk: f64) -> State {
    std::array::from_fn(|r| (0..3).map(|c| A[r][c] * z[c]).sum::<f64>() + B[r] * jerk)
}

/// Share of the full cost that an error keeps. A tenth is left in the middle of the sponge.
fn weight(error: f64, sponge: f64) -> f64 {
    let square = sponge * sponge;
    1. - 0.9 * square / (error * error + square + 1e-9)
}

/// Starts from the last jerks. `wanted(node, position)` is the law at a node.
pub(super) fn solve(
    start: State,
    last: &Path,
    tuning: &Tuning,
    wanted: impl Fn(usize, f64) -> Wanted,
) -> Path {
    let roll = |jerk: [f64; NODES]| {
        let mut z = start;
        Path {
            jerk,
            state: jerk.map(|j| {
                z = advance(z, j);
                z
            }),
        }
    };
    let mut path = roll(last.jerk);
    for _ in 0..PASSES {
        let (mut p, mut q) = ([[0.; 3]; 3], [0.; 3]);
        let mut feedback = [[0.; 4]; NODES];
        for node in (0..NODES).rev() {
            let [x, v, _] = path.state[node];
            let goal = wanted(node, x);
            let w = weight(v - goal.speed, goal.sponge);
            let c = [goal.slope, 1., 0.];
            for r in 0..3 {
                for k in 0..3 {
                    p[r][k] += w * c[r] * c[k];
                }
                q[r] -= w * (goal.speed + goal.slope * x) * c[r];
            }
            p[2][2] += tuning.accel_cost;
            let pa: [State; 3] = std::array::from_fn(|r| {
                std::array::from_fn(|k| (0..3).map(|i| p[r][i] * A[i][k]).sum())
            });
            let pb: State = std::array::from_fn(|r| (0..3).map(|i| p[r][i] * B[i]).sum());
            let curve = tuning.jerk_cost + (0..3).map(|i| B[i] * pb[i]).sum::<f64>();
            let cross: State = std::array::from_fn(|k| (0..3).map(|i| B[i] * pa[i][k]).sum());
            let push = (0..3).map(|i| B[i] * q[i]).sum::<f64>();
            feedback[node] = [
                cross[0] / curve,
                cross[1] / curve,
                cross[2] / curve,
                push / curve,
            ];
            let before = q;
            for r in 0..3 {
                q[r] = (0..3).map(|i| A[i][r] * before[i]).sum::<f64>() - cross[r] * push / curve;
                for k in 0..3 {
                    p[r][k] = (0..3).map(|i| A[i][r] * pa[i][k]).sum::<f64>()
                        - cross[r] * cross[k] / curve;
                }
            }
        }
        let mut z = start;
        path = roll(feedback.map(|f| {
            let jerk = -(f[0] * z[0] + f[1] * z[1] + f[2] * z[2] + f[3]);
            z = advance(z, jerk);
            jerk
        }));
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_recursion_finds_the_least_cost() {
        let tuning = Tuning::default();
        let start = [0., 12., 0.4];
        let wanted = |_: usize, x: f64| Wanted {
            speed: 10. - 0.2 * x,
            slope: 0.2,
            sponge: 0.,
        };
        let cost = |jerk: [f64; NODES]| {
            let mut z = start;
            jerk.iter()
                .map(|j| {
                    z = advance(z, *j);
                    (z[1] - (10. - 0.2 * z[0])).powi(2)
                        + tuning.accel_cost * z[2] * z[2]
                        + tuning.jerk_cost * j * j
                })
                .sum::<f64>()
        };
        let best = solve(start, &Path::default(), &tuning, wanted).jerk;
        for node in 0..NODES {
            for change in [-0.01, 0.01] {
                let mut other = best;
                other[node] += change;
                assert!(cost(other) > cost(best), "{node}");
            }
        }
    }
}
