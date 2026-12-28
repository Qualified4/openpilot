//! The single-line anchor of laneless centring, on straight synthetic lanes
//! shaped after 000004a6--912a88ffc7--17 19–26 s (right line lost and spread
//! into a pocket, left line sure), 000004a8 seg 9 53–59 s (no-parking line
//! misread), 000004a7 seg 8 8–15 s (narrow road edge) and the anchor jumps
//! of 000004a7 seg 57/58/63/76. Model y is + right; radar yRel is + left.

use openpilot_controlsd::centering::{Block, Bounds, Centering, Lane, Sample, SideLead};

const XS: [f64; 33] = {
    let mut xs = [0.; 33];
    let mut i = 0;
    while i < 33 {
        xs[i] = 192. * (i as f64 / 32.) * (i as f64 / 32.);
        i += 1;
    }
    xs
};
const ANCHOR: u32 = Block::Anchor as u32;
const SIDE: u32 = Block::Side as u32;
const SPEED: f64 = 55. / 3.6;

/// One model frame: the left and right line y (flat), their probability and
/// std, the path y and the road edges' gaps past the lines.
#[derive(Clone, Copy)]
struct Frame {
    left: f64,
    right: f64,
    prob: (f64, f64),
    std: (f64, f64),
    path: f64,
    left_edge_gap: f64,
    right_edge_gap: f64,
    edge_std: f64,
    /// The road's and the model's curvature; every line bends with it.
    curvature: f64,
}

/// A good 3.27 m lane with the car 0.1 m right of its centre.
fn good() -> Frame {
    Frame {
        left: -1.74,
        right: 1.53,
        prob: (0.97, 0.97),
        std: (0.08, 0.08),
        path: -0.1,
        left_edge_gap: 3.,
        right_edge_gap: 0.6,
        edge_std: 0.4,
        curvature: 0.,
    }
}

#[derive(Default)]
struct Inputs {
    blinker: bool,
    desire: u16,
    steering: bool,
    left_blindspot: bool,
    leads_left: Vec<SideLead>,
    leads_right: Vec<SideLead>,
    strength: f64,
}

struct Drive {
    c: Centering,
    tick: u32,
    /// Per tick: accel_out, block, anchor_side.
    log: Vec<(f64, u32, i8)>,
    ordinary: Vec<f64>,
}

impl Drive {
    fn new() -> Self {
        Self {
            c: Centering::default(),
            tick: 0,
            log: Vec::new(),
            ordinary: Vec::new(),
        }
    }

    /// Five 100 Hz ticks of one 20 Hz model frame.
    fn frame(&mut self, f: Frame, inputs: &Inputs) {
        let bend = |y: f64| XS.map(|x| y + f.curvature * x * x / 2.);
        let left = bend(f.left);
        let right = bend(f.right);
        let path = bend(f.path);
        let left_edge = bend(f.left - f.left_edge_gap);
        let right_edge = bend(f.right + f.right_edge_gap);
        let left_outer = bend(f.left - 3.3);
        let right_outer = bend(f.right + 3.3);
        for _ in 0..5 {
            self.c.update(&Sample {
                strength: if inputs.strength.is_nan() {
                    1.4
                } else {
                    inputs.strength
                },
                speed: SPEED,
                model_curvature: f.curvature,
                lane: Some(Lane {
                    left_x: &XS,
                    left_y: &left,
                    right_x: &XS,
                    right_y: &right,
                    path_x: &XS,
                    path_y: &path,
                    left_prob: f.prob.0,
                    right_prob: f.prob.1,
                    left_std: f.std.0,
                    right_std: f.std.1,
                }),
                bounds: Some(Bounds {
                    left_edge_x: &XS,
                    left_edge_y: &left_edge,
                    right_edge_x: &XS,
                    right_edge_y: &right_edge,
                    left_edge_std: f.edge_std,
                    right_edge_std: f.edge_std,
                    left_outer_x: &XS,
                    left_outer_y: &left_outer,
                    right_outer_x: &XS,
                    right_outer_y: &right_outer,
                    left_outer_prob: 0.05,
                    right_outer_prob: 0.05,
                }),
                frame_id: self.tick / 5,
                desire: inputs.desire,
                lane_change: false,
                desire_state: &[],
                left_blinker: inputs.blinker,
                right_blinker: false,
                steering_pressed: inputs.steering,
                left_blindspot: inputs.left_blindspot,
                right_blindspot: false,
                atc_type: "",
                leads_left: &inputs.leads_left,
                leads_right: &inputs.leads_right,
                radar_valid: true,
            });
            self.ordinary.push(self.c.ordinary_accel());
            self.log
                .push((self.c.accel_out, self.c.block, self.c.anchor_side));
            self.tick += 1;
        }
    }

    fn frames(&mut self, n: usize, f: impl Fn(usize) -> Frame, inputs: &Inputs) {
        for i in 0..n {
            self.frame(f(i), inputs);
        }
    }
}

fn plain() -> Inputs {
    Inputs {
        strength: f64::NAN,
        ..Inputs::default()
    }
}

/// 4a6--17: 3 s of good lane, then the right line drops to p 0.15–0.4 and
/// spreads out to 3.1 m while the car and the path slide 0.4 m right.
fn pocket(i: usize) -> Frame {
    let slide = (i as f64 * 0.02).min(0.4);
    Frame {
        left: -1.74 - slide,
        right: 1.53 + (i as f64 * 0.08).min(1.6),
        prob: (0.95, if i < 10 { 0.15 } else { 0.35 }),
        std: (0.1, if i < 30 { 0.3 } else { 1.5 }),
        path: 0.,
        left_edge_gap: 3.,
        right_edge_gap: 0.6 + (i as f64 * 0.1).min(3.),
        edge_std: 0.4,
        curvature: 0.,
    }
}

#[test]
fn a6_17_pocket_anchors_on_the_left_line_and_pulls_back_left_only() {
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    d.frames(120, pocket, &plain());
    let run = &d.log[start..];
    let anchored = run
        .iter()
        .filter(|(_, b, s)| b & ANCHOR != 0 && *s == -1)
        .count();
    assert!(anchored > run.len() * 9 / 10, "{anchored} of {}", run.len());
    // Never toward the widened right.
    assert!(
        run.iter().all(|(a, _, _)| *a <= 0.),
        "{:?}",
        run.iter().map(|r| r.0).fold(f64::MIN, f64::max)
    );
    let strongest = run.iter().map(|r| r.0).fold(0., f64::min);
    assert!(strongest < -0.02, "{strongest}");
    // Within the straight-road request cap at 140 %.
    assert!(strongest >= -0.15 * 1.4 - 1e-9, "{strongest}");
}

#[test]
fn a6_17_only_the_guard_can_push_right_of_the_virtual_centre() {
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    // The car sits 0.3 m left of the anchored centre; the path agrees.
    d.frames(
        100,
        |i| Frame {
            left: -1.74 + (i as f64 * 0.02).min(0.4),
            ..pocket(i)
        },
        &plain(),
    );
    assert!(d.log[start..].iter().any(|(_, b, _)| b & ANCHOR != 0));
    assert!(d.ordinary[start..].iter().all(|a| *a <= 0.));
    assert!(d.log[start..].iter().any(|(a, _, _)| *a > 0.));
    assert!(d.log[start..]
        .iter()
        .all(|(a, b, _)| *a <= 0. || (*a <= 0.45 && b & Block::Guard as u32 != 0)));
    assert!(d.c.curvature_limits.1 == 0.);
}

#[test]
fn pure_spread_with_both_lines_seen_anchors_on_the_steady_line() {
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    // Both lines stay sure; the right one moves out 0.1 m a frame to 3.0 m.
    d.frames(
        60,
        |i| Frame {
            right: 1.53 + (i as f64 * 0.1).min(1.5),
            path: 0.3,
            ..good()
        },
        &plain(),
    );
    let run = &d.log[start..];
    assert!(run.iter().any(|(_, b, s)| b & ANCHOR != 0 && *s == -1));
    assert!(run.iter().all(|(a, _, _)| *a <= 0.));
}

#[test]
fn a8_9_misread_no_parking_line_never_anchors() {
    // No good lane before: the right line p 0.64–0.75, std 0.45–0.88;
    // the left p 0.23–0.56, std 0.68–1.1.
    let misread = |i: usize| Frame {
        prob: (
            0.23 + 0.33 * (i % 7) as f64 / 6.,
            0.64 + 0.11 * (i % 5) as f64 / 4.,
        ),
        std: (
            0.68 + 0.42 * (i % 3) as f64 / 2.,
            0.45 + 0.43 * (i % 4) as f64 / 3.,
        ),
        path: 0.4,
        ..good()
    };
    let mut d = Drive::new();
    d.frames(120, misread, &plain());
    assert!(d
        .log
        .iter()
        .all(|(a, b, s)| *a == 0. && b & ANCHOR == 0 && *s == 0));

    // A good lane first, then the same misread: the right line is not sure
    // enough to anchor and the left is weak.
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    d.frames(120, misread, &plain());
    assert!(d.log[start + 5..]
        .iter()
        .all(|(a, b, _)| *a == 0. && b & ANCHOR == 0));
}

#[test]
fn a7_8_road_edge_within_clearance_of_the_anchored_centre_blocks_that_way() {
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    // The car slides right of the left-anchored centre, but the left edge,
    // less its std, is 1.2 m from that centre: no pull left.
    d.frames(
        100,
        |i| Frame {
            left_edge_gap: -0.4,
            ..pocket(i)
        },
        &plain(),
    );
    let run = &d.log[start..];
    assert!(run.iter().any(|(_, b, _)| b & ANCHOR != 0));
    assert!(
        run.iter().all(|(a, _, _)| *a == 0.),
        "{:?}",
        run.iter().map(|r| r.0).fold(0., f64::min)
    );
    assert!(run.iter().any(|(_, b, _)| b & SIDE != 0));
}

#[test]
fn an_anchor_line_jump_releases_and_does_not_come_back() {
    for (name, step) in [("0.3 m in one frame", 0.3), ("0.1 m a frame to 0.7 m", 0.1)] {
        let mut d = Drive::new();
        d.frames(60, |_| good(), &plain());
        d.frames(
            20,
            |i| Frame {
                left: -1.74,
                ..pocket(i)
            },
            &plain(),
        );
        assert_eq!(d.c.anchor_side, -1, "{name}");
        let start = d.log.len();
        // The anchor line moves left by `step` each frame until 0.7 m, then holds.
        d.frames(
            80,
            |i| Frame {
                left: -1.74 - (step * (i + 1) as f64).min(0.7),
                ..pocket(20 + i)
            },
            &plain(),
        );
        let released = d.log[start..]
            .iter()
            .position(|(_, _, s)| *s == 0)
            .unwrap_or(usize::MAX);
        // At the frame that breaks the step or the 0.6 m drift.
        let limit = if step > 0.15 { 5 } else { 7 * 5 };
        assert!(released <= limit, "{name}: {released}");
        assert!(
            d.log[start + released..]
                .iter()
                .all(|(_, b, s)| *s == 0 && b & ANCHOR == 0),
            "{name}"
        );
    }
}

#[test]
fn intent_driver_bsd_and_side_traffic_stop_the_anchor_correction_at_once() {
    let vehicle = SideLead {
        status: true,
        radar: true,
        d_rel: 2.,
        y_rel: 3.2,
        v_lead: SPEED,
        v_lat: 0.,
    };
    let cases: [(&str, Inputs); 5] = [
        (
            "blinker",
            Inputs {
                blinker: true,
                ..plain()
            },
        ),
        (
            "desire",
            Inputs {
                desire: 3,
                ..plain()
            },
        ),
        (
            "driver torque",
            Inputs {
                steering: true,
                ..plain()
            },
        ),
        (
            "left BSD",
            Inputs {
                left_blindspot: true,
                ..plain()
            },
        ),
        (
            "left vehicle",
            Inputs {
                leads_left: vec![vehicle],
                ..plain()
            },
        ),
    ];
    for (name, inputs) in cases {
        let mut d = Drive::new();
        d.frames(60, |_| good(), &plain());
        d.frames(70, pocket, &plain());
        assert!(d.c.accel_out < -0.01, "{name}: {}", d.c.accel_out);
        let start = d.log.len();
        d.frames(20, |i| pocket(70 + i), &inputs);
        assert!(d.log[start..].iter().all(|(a, _, _)| *a == 0.), "{name}");
    }
}

#[test]
fn the_anchor_fades_from_3_to_7_s_and_ends_at_8_s_without_a_step() {
    let mut d = Drive::new();
    d.frames(60, |_| good(), &plain());
    let start = d.log.len();
    // 12 s with the right line lost and the car held 0.4 m right.
    d.frames(240, pocket, &plain());
    let run = &d.log[start..];
    let last = run.iter().rposition(|(_, _, s)| *s == -1).unwrap();
    // The hold counts from the last good frame (the first pocket tick).
    assert!((795..=801).contains(&last), "{last}");
    assert!(run[last + 1..]
        .iter()
        .all(|(a, b, s)| *a == 0. && *s == 0 && b & ANCHOR == 0));
    // No step once anchored (entry resumes the correction held through the
    // three-frame wait, as any non-urgent gate does): at most the 140 % rate
    // limit (0.4·1.4 m/s³) per tick, through the fade and the end.
    assert!(run.iter().position(|(_, _, s)| *s == -1).unwrap() <= 3 * 5);
    let first = run.iter().position(|(a, _, _)| *a != 0.).unwrap();
    let step = run[first + 1..]
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).abs())
        .fold(0., f64::max);
    assert!(step <= 0.4 * 1.4 * 0.01 + 1e-9, "{step}");
    // Faded to under a tenth of its peak before the end.
    let peak = run.iter().map(|r| r.0.abs()).fold(0., f64::max);
    assert!(run[last].0.abs() < peak / 10., "{} vs {peak}", run[last].0);
}

#[test]
fn off_at_zero_percent() {
    let off = Inputs {
        strength: 0.,
        ..Inputs::default()
    };
    let mut d = Drive::new();
    d.frames(60, |_| good(), &off);
    d.frames(120, pocket, &off);
    assert!(d
        .log
        .iter()
        .all(|(a, b, s)| *a == 0. && b & ANCHOR == 0 && *s == 0 && b & Block::Off as u32 != 0));
}

#[test]
fn nan_or_out_of_range_line_inputs_drop_the_anchor_until_a_good_lane() {
    for (name, bad) in [
        (
            "NaN prob",
            Frame {
                prob: (f64::NAN, 0.2),
                ..pocket(15)
            },
        ),
        (
            "negative std",
            Frame {
                std: (-0.1, 0.3),
                ..pocket(15)
            },
        ),
        (
            "NaN line",
            Frame {
                left: f64::NAN,
                ..pocket(15)
            },
        ),
    ] {
        let mut d = Drive::new();
        d.frames(60, |_| good(), &plain());
        d.frames(15, pocket, &plain());
        assert_eq!(d.c.anchor_side, -1, "{name}");
        d.frame(bad, &plain());
        let start = d.log.len();
        d.frames(40, |i| pocket(16 + i), &plain());
        assert!(d.log[start..].iter().all(|(_, _, s)| *s == 0), "{name}");
    }
}

#[test]
fn in_a_curve_a_sure_line_too_close_takes_over_from_its_anchor() {
    // 4b0--6 shaped, within the anchor's hold: a good lane on a 150 m curve,
    // then the right line goes weak (anchor on the left) while the car slides
    // to 1.2 m from the sure left line. The anchor would only pull left; the
    // floor pushes right, off the line, under the side limits alone.
    let curve = 1. / 150.;
    let bent = |f: Frame| Frame {
        curvature: curve,
        ..f
    };
    let slid = |i: usize| {
        let slide = (i as f64 * 0.02).min(0.54);
        bent(Frame {
            left: -1.74 + slide,
            right: 1.53 + slide,
            prob: (0.97, 0.15),
            std: (0.08, 0.3),
            path: -0.1,
            ..good()
        })
    };
    let mut d = Drive::new();
    d.frames(60, |_| bent(good()), &plain());
    let start = d.log.len();
    d.frames(80, slid, &plain());
    let run = &d.log[start..];
    assert!(run.iter().any(|(_, b, s)| b & ANCHOR != 0 && *s == -1));
    let floor = Block::Floor as u32;
    let pushed: Vec<_> = run.iter().filter(|(_, b, _)| b & floor != 0).collect();
    assert!(!pushed.is_empty());
    // floor steps: no anchor bit or side, and right only
    assert!(pushed
        .iter()
        .all(|(a, b, s)| b & ANCHOR == 0 && *s == 0 && *a >= 0.));
    assert!(
        pushed.iter().any(|(a, _, _)| *a > 0.05),
        "{:?}",
        d.log.last()
    );
    assert!(!d.c.urgent && d.c.curvature_limits.1 > 0.);
    // Traffic vetoes the floor, but the guard may push off the left line.
    let mut d = Drive::new();
    d.frames(60, |_| bent(good()), &plain());
    let start = d.log.len();
    let side = Inputs {
        leads_right: vec![SideLead {
            status: true,
            radar: true,
            d_rel: 2.,
            y_rel: -3.5,
            v_lead: 15.,
            v_lat: 0.,
        }],
        ..plain()
    };
    d.frames(80, slid, &side);
    assert!(d.ordinary[start..].iter().all(|a| *a <= 0.));
    assert!(d.log[start..].iter().any(|(a, _, _)| *a > 0.));
    assert!(d.log[start..]
        .iter()
        .all(|(a, b, _)| *a <= 0. || (*a <= 0.45 && b & Block::Guard as u32 != 0)));
}
