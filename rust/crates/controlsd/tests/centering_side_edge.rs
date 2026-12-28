//! Side traffic, road-edge returns, the low-speed ramp and the curve car
//! term of laneless centring, on synthetic lanes shaped after 000004aa
//! segment 5 (first lane, right bend, guardrail returns on the left).
//! Model y and curvature are + right; radar yRel is + left.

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

/// A lane of `curvature` 3.2 m wide whose centre is `centre` m right of the
/// car (− when the car sits right of it), the model's path `path` m right of
/// the centre, a left edge `left_gap` and a right edge `right_gap` past the
/// ego lines, and outer lines a lane (3.2 m) past them.
struct Road {
    left: [f64; 33],
    right: [f64; 33],
    path: [f64; 33],
    left_edge: [f64; 33],
    right_edge: [f64; 33],
    left_outer: [f64; 33],
    right_outer: [f64; 33],
}

fn road(curvature: f64, centre: f64, path: f64, left_gap: f64, right_gap: f64) -> Road {
    let centre = |x: f64| centre + curvature * x * x / 2.;
    Road {
        left: XS.map(|x| centre(x) - 1.6),
        right: XS.map(|x| centre(x) + 1.6),
        path: XS.map(|x| centre(x) + path),
        left_edge: XS.map(|x| centre(x) - 1.6 - left_gap),
        right_edge: XS.map(|x| centre(x) + 1.6 + right_gap),
        left_outer: XS.map(|x| centre(x) - 1.6 - 3.2),
        right_outer: XS.map(|x| centre(x) + 1.6 + 3.2),
    }
}

struct Scene<'a> {
    road: &'a Road,
    speed: f64,
    curvature: f64,
    edge_std: f64,
    outer_prob: f64,
    bounds: bool,
    line_prob: (f64, f64),
    line_std: (f64, f64),
    leads_left: &'a [SideLead],
    leads_right: &'a [SideLead],
    left_blindspot: bool,
}

impl<'a> Scene<'a> {
    fn new(road: &'a Road, speed: f64, curvature: f64) -> Self {
        Self {
            road,
            speed,
            curvature,
            edge_std: 0.6,
            outer_prob: 0.05,
            bounds: true,
            line_prob: (0.97, 0.97),
            line_std: (0.1, 0.1),
            leads_left: &[],
            leads_right: &[],
            left_blindspot: false,
        }
    }

    fn sample(&self, frame_id: u32) -> Sample<'_> {
        let r = self.road;
        Sample {
            strength: 1.4,
            speed: self.speed,
            model_curvature: self.curvature,
            lane: Some(Lane {
                left_x: &XS,
                left_y: &r.left,
                right_x: &XS,
                right_y: &r.right,
                path_x: &XS,
                path_y: &r.path,
                left_prob: self.line_prob.0,
                right_prob: self.line_prob.1,
                left_std: self.line_std.0,
                right_std: self.line_std.1,
            }),
            bounds: self.bounds.then_some(Bounds {
                left_edge_x: &XS,
                left_edge_y: &r.left_edge,
                right_edge_x: &XS,
                right_edge_y: &r.right_edge,
                left_edge_std: self.edge_std,
                right_edge_std: self.edge_std,
                left_outer_x: &XS,
                left_outer_y: &r.left_outer,
                right_outer_x: &XS,
                right_outer_y: &r.right_outer,
                left_outer_prob: self.outer_prob,
                right_outer_prob: self.outer_prob,
            }),
            frame_id,
            desire: 0,
            lane_change: false,
            desire_state: &[],
            left_blinker: false,
            right_blinker: false,
            steering_pressed: false,
            left_blindspot: self.left_blindspot,
            right_blindspot: false,
            atc_type: "",
            leads_left: self.leads_left,
            leads_right: self.leads_right,
            radar_valid: true,
        }
    }

    /// Runs `ticks` 100 Hz steps (20 Hz frames); returns the last applied
    /// correction (m/s²) and every block bit seen after the first second.
    fn run(&self, c: &mut Centering, ticks: u32) -> (f64, u32) {
        let mut seen = 0;
        for tick in 0..ticks {
            c.update(&self.sample(tick / 5));
            if tick >= 100 {
                seen |= c.block;
            }
        }
        (c.accel_out, seen)
    }
}

fn lead(y_rel: f64, v_lead: f64) -> SideLead {
    SideLead {
        status: true,
        radar: true,
        d_rel: 5.,
        y_rel,
        v_lead,
        v_lat: 0.,
    }
}

const SIDE: u32 = Block::Side as u32;
const BSD: u32 = Block::Bsd as u32;

/// 000004aa seg 5, 347–353 s: 42 km/h, R≈170 m right bend, the car and the
/// model 0.4 m right of the centre, the left edge 1.4 m past the left line,
/// guardrail returns at yRel +2.1…+3.0 m, vLead 2.1…3.7 m/s.
fn first_lane_bend() -> Road {
    road(1. / 170., -0.4, 0.4, 1.4, 4.)
}

#[test]
fn first_lane_guardrail_returns_do_not_block_the_correction_back_left() {
    let road = first_lane_bend();
    // The left line is 2.0 m out; returns from 0.3 m past it to the edge.
    for (y_rel, v_lead) in [(2.4, 2.1), (2.7, 3.0), (3.0, 3.7), (3.6, 2.5)] {
        let leads = [lead(y_rel, v_lead)];
        let scene = Scene {
            leads_left: &leads,
            ..Scene::new(&road, 11.7, 1. / 170.)
        };
        let mut c = Centering::default();
        let (accel, seen) = scene.run(&mut c, 300);
        assert_eq!(seen & SIDE, 0, "{y_rel} {v_lead}");
        assert!(accel < -0.1, "{y_rel} {v_lead}: {accel}");
        assert!(c.curvature_limits.0 < 0.);
    }
}

#[test]
fn traffic_in_a_real_lane_alongside_keeps_the_side_block() {
    // A lane next to ours: the edge 3.6 m past the line, or an outer line.
    let wide = road(1. / 170., -0.4, 0.4, 3.6, 4.);
    let narrow = first_lane_bend();
    for (name, road, outer_prob) in [("edge", &wide, 0.05), ("outer line", &narrow, 0.8)] {
        // Slow, crawling, or as fast as we are; inside or past the edge.
        for (y_rel, v_lead) in [(3.2, 2.1), (3.2, 3.0), (3.0, 11.), (2.4, 2.5), (4.8, 2.5)] {
            let leads = [lead(y_rel, v_lead)];
            let scene = Scene {
                outer_prob,
                leads_left: &leads,
                ..Scene::new(road, 11.7, 1. / 170.)
            };
            let mut c = Centering::default();
            let (accel, seen) = scene.run(&mut c, 300);
            assert_ne!(seen & SIDE, 0, "{name} {y_rel} {v_lead}");
            assert_eq!(accel, 0., "{name} {y_rel} {v_lead}");
            assert_eq!(c.curvature_limits.0, 0.);
        }
    }
}

#[test]
fn a_fast_track_by_a_narrow_side_is_still_traffic() {
    let road = first_lane_bend();
    // Over half our speed: not a guardrail return.
    let leads = [lead(2.6, 6.5)];
    let scene = Scene {
        leads_left: &leads,
        ..Scene::new(&road, 11.7, 1. / 170.)
    };
    let mut c = Centering::default();
    let (accel, seen) = scene.run(&mut c, 300);
    assert_ne!(seen & SIDE, 0);
    assert_eq!(accel, 0.);
}

#[test]
fn a_track_inside_the_ego_lane_line_is_never_an_edge() {
    let road = first_lane_bend();
    // The left line is 2.0 m left of the car here; 2.2 m is not 0.3 m past it.
    let leads = [lead(2.2, 2.5)];
    let scene = Scene {
        leads_left: &leads,
        ..Scene::new(&road, 11.7, 1. / 170.)
    };
    let mut c = Centering::default();
    let (_, seen) = scene.run(&mut c, 300);
    assert_ne!(seen & SIDE, 0);
}

#[test]
fn unsure_or_missing_road_edges_fail_closed() {
    let narrow = first_lane_bend();
    // 1.8 m of room and a 0.9 m std could hide a lane.
    let roomier = road(1. / 170., -0.4, 0.4, 1.8, 4.);
    let leads = [lead(2.5, 3.0)];
    for (name, road, edge_std, bounds) in [
        ("edge std 1.5", &narrow, 1.5, true),
        ("edge std NaN", &narrow, f64::NAN, true),
        ("edge std negative", &narrow, -0.1, true),
        ("gap + std over 2.6", &roomier, 0.9, true),
        ("no roadEdges", &narrow, 0.6, false),
    ] {
        let scene = Scene {
            edge_std,
            bounds,
            leads_left: &leads,
            ..Scene::new(road, 11.7, 1. / 170.)
        };
        let mut c = Centering::default();
        let (accel, seen) = scene.run(&mut c, 300);
        assert_ne!(seen & SIDE, 0, "{name}");
        assert_eq!(accel, 0., "{name}");
    }
}

#[test]
fn an_outer_line_probability_that_is_not_a_number_fails_closed() {
    // An outer line 2.0 m past the left line would not mark a lane, so only
    // the NaN probability may keep the guardrail return as traffic.
    let mut close_outer = first_lane_bend();
    close_outer.left_outer = close_outer.left.map(|y| y - 2.0);
    let leads = [lead(2.5, 3.0)];
    for (outer_prob, blocked) in [(0.8, false), (f64::NAN, true)] {
        let scene = Scene {
            outer_prob,
            leads_left: &leads,
            ..Scene::new(&close_outer, 11.7, 1. / 170.)
        };
        let mut c = Centering::default();
        let (accel, seen) = scene.run(&mut c, 300);
        assert_eq!(seen & SIDE != 0, blocked, "{outer_prob}");
        assert_eq!(accel == 0., blocked, "{outer_prob}");
    }
}

#[test]
fn bsd_blocks_whatever_the_edge_says() {
    let road = first_lane_bend();
    for leads in [&[][..], &[lead(2.5, 3.0)][..]] {
        let scene = Scene {
            left_blindspot: true,
            leads_left: leads,
            ..Scene::new(&road, 11.7, 1. / 170.)
        };
        let mut c = Centering::default();
        let (accel, seen) = scene.run(&mut c, 300);
        assert_ne!(seen & BSD, 0);
        assert_eq!(accel, 0.);
        assert_eq!(c.curvature_limits.0, 0.);
    }
}

#[test]
fn guardrail_returns_on_the_right_are_dropped_the_same_way() {
    // Mirror: left bend, the car left of the centre, the right edge 1.4 m out.
    let road = road(-1. / 170., 0.4, -0.4, 4., 1.4);
    let leads = [lead(-2.5, 3.0)];
    let scene = Scene {
        leads_right: &leads,
        ..Scene::new(&road, 11.7, -1. / 170.)
    };
    let mut c = Centering::default();
    let (accel, seen) = scene.run(&mut c, 300);
    assert_eq!(seen & SIDE, 0);
    assert!(accel > 0.1, "{accel}");
}

/// Settled correction on a straight with the car and path 0.3 m right.
fn settled_at(kmh: f64) -> (f64, u32) {
    let road = road(0., -0.3, 0.3, 4., 4.);
    let mut c = Centering::default();
    Scene::new(&road, kmh / 3.6, 0.).run(&mut c, 400)
}

#[test]
fn low_speed_ramps_in_from_20_to_30_kmh() {
    let (below, seen) = settled_at(19.9);
    assert_eq!(below, 0.);
    assert_ne!(seen & Block::Speed as u32, 0);
    let ramp: Vec<f64> = [20.5, 22., 24., 26., 28., 29.9, 30., 35.]
        .iter()
        .map(|&kmh| {
            let (accel, seen) = settled_at(kmh);
            assert_eq!(seen & Block::Speed as u32, 0, "{kmh}");
            -accel
        })
        .collect();
    assert!(ramp[0] > 0. && ramp[0] < 0.2 * ramp[6], "{ramp:?}");
    assert!(ramp.windows(2).all(|w| w[1] >= w[0] - 1e-9), "{ramp:?}");
    // Full weight from 30 km/h: the same request is no longer scaled down.
    assert!((ramp[5] - ramp[6]).abs() < 0.02 * ramp[6], "{ramp:?}");
    assert!((ramp[7] - ramp[6]).abs() < 1e-9, "{ramp:?}");
}

#[test]
fn speed_falling_through_the_ramp_withdraws_without_a_step() {
    let road = road(0., -0.3, 0.3, 4., 4.);
    let mut c = Centering::default();
    let mut previous = Scene::new(&road, 35. / 3.6, 0.).run(&mut c, 300).0;
    // Decelerate 35 → 15 km/h at 1.5 m/s².
    let mut v = 35. / 3.6;
    let mut tick = 300;
    while v > 15. / 3.6 {
        v -= 0.015;
        c.update(&Scene::new(&road, v, 0.).sample(tick / 5));
        assert!(
            (c.accel_out - previous).abs() < 0.01,
            "{v}: {previous} → {}",
            c.accel_out
        );
        previous = c.accel_out;
        tick += 1;
    }
    assert_eq!(c.accel_out, 0.);
}

/// The correction on the first ticks, before the integral builds.
fn early(curvature: f64, car: f64, path: f64) -> f64 {
    let road = road(curvature, car, path, 4., 4.);
    let mut c = Centering::default();
    Scene::new(&road, 13., curvature).run(&mut c, 120).0
}

#[test]
fn the_car_term_pulls_harder_only_in_a_bend_the_model_cuts() {
    // Right bend of 0.8 m/s² at 13 m/s; car and path to the inside. The
    // integral alone moves a straight by the same car offset this much:
    let k = 0.8 / 169.;
    let integral_only = early(0., -0.3, 0.25) - early(0., 0., 0.25);
    assert!(
        integral_only < 0. && integral_only > -0.01,
        "{integral_only}"
    );
    // A bend adds a proportional pull: 0.12 × 1.4 × 0.71 × 0.3 m ≈ 0.036 m/s²
    // on the target, most of it through the 0.5 s smoothing by 1.2 s.
    let bend = early(k, -0.3, 0.25) - early(k, 0., 0.25);
    assert!(bend < integral_only - 0.02, "{bend} {integral_only}");
    // A car the path is already bringing back gets only the integral.
    let returning = early(k, -0.3, -0.1) - early(k, 0., -0.1);
    assert!(
        (returning - integral_only).abs() < 0.002,
        "{returning} {integral_only}"
    );
}

#[test]
fn the_curve_car_term_stays_under_the_curve_cap() {
    let k = 1.2 / 169.;
    let road = road(k, -0.6, 0.6, 4., 4.);
    let mut c = Centering::default();
    let scene = Scene::new(&road, 13., k);
    let cap = openpilot_controlsd::centering::accel_cap(1.4, 1.2);
    for tick in 0..600 {
        c.update(&scene.sample(tick / 5));
        assert!(
            c.ordinary_accel().abs() <= cap + 1e-12,
            "{tick}: {} > {cap}",
            c.ordinary_accel()
        );
        assert!(c.accel_out.abs() <= 0.60);
    }
}

#[test]
fn the_straight_boost_follows_a_held_offset_and_never_a_forbidden_side() {
    let road = road(0., -0.3, 0.3, 4., 4.);
    let mut c = Centering::default();
    Scene::new(&road, 18., 0.).run(&mut c, 400);
    assert!(c.straight_boost < -0.9, "{}", c.straight_boost);
    // A small held offset opens nothing.
    let small = self::road(0., -0.1, 0.1, 4., 4.);
    let mut c = Centering::default();
    Scene::new(&small, 18., 0.).run(&mut c, 400);
    assert_eq!(c.straight_boost, 0.);
    // Traffic on the left: no boost toward it.
    let leads = [lead(3.2, 15.)];
    let wide = self::road(0., -0.3, 0.3, 3.6, 4.);
    let mut c = Centering::default();
    Scene {
        leads_left: &leads,
        ..Scene::new(&wide, 18., 0.)
    }
    .run(&mut c, 400);
    assert_eq!(c.straight_boost, 0.);
}

#[test]
fn never_toward_a_road_edge_close_to_the_lane_centre() {
    // A misread right line: the "centre" 0.3 m right of the car, the right
    // edge 0.1 m past that line, 1.7 m from the centre; less std 0.6.
    let road = road(0., 0.3, -0.3, 4., 0.1);
    let mut c = Centering::default();
    let (accel, seen) = Scene::new(&road, 18., 0.).run(&mut c, 400);
    assert_ne!(seen & SIDE, 0);
    assert_eq!(accel, 0.);
    assert_eq!(c.curvature_limits.1, 0.);
    assert_eq!(c.straight_boost, 0.);
    // The same edge with a sure std of 0.05 leaves 1.65 m: the correction acts.
    let mut c = Centering::default();
    let (accel, seen) = Scene {
        edge_std: 0.05,
        ..Scene::new(&road, 18., 0.)
    }
    .run(&mut c, 400);
    assert_eq!(seen & SIDE, 0);
    assert!(accel > 0.05, "{accel}");
    // A NaN edge std counts as close.
    let mut c = Centering::default();
    let (accel, _) = Scene {
        edge_std: f64::NAN,
        ..Scene::new(&road, 18., 0.)
    }
    .run(&mut c, 400);
    assert_eq!(accel, 0.);
    // A first lane by a barrier 0.7 m past the line keeps its correction back.
    let first = self::road(0., -0.25, 0.25, 0.7, 4.);
    let mut c = Centering::default();
    let (accel, seen) = Scene {
        edge_std: 0.5,
        ..Scene::new(&first, 18., 0.)
    }
    .run(&mut c, 400);
    assert_eq!(seen & SIDE, 0);
    assert!(accel < -0.05, "{accel}");
}

#[test]
fn a_guardrail_return_released_still_keeps_the_edge_clearance() {
    // First lane, the left edge only 0.2 m past a line 2.0 m out.
    let road = road(1. / 170., -0.4, 0.4, 0.2, 4.);
    let leads = [lead(2.4, 2.5)];
    let scene = Scene {
        leads_left: &leads,
        ..Scene::new(&road, 11.7, 1. / 170.)
    };
    let mut c = Centering::default();
    let (accel, seen) = scene.run(&mut c, 300);
    assert_ne!(seen & SIDE, 0);
    assert_eq!(accel, 0.);
}

/// 000004a8 segment 9, 55–60 s: a no-parking-zone line taken for a lane
/// line moves the "centre" 0.4–0.7 m to the left of the car at 48 km/h, with
/// line probabilities 0.30–0.64, stds 0.65–1.01 and the right edge 3–5 m out.
#[test]
fn a_parking_line_taken_for_a_lane_line_gets_no_correction() {
    let road = road(0., -0.7, 0.4, 5., 2.);
    for (prob, std) in [
        ((0.32, 0.64), (0.99, 0.66)),
        ((0.46, 0.51), (0.93, 0.65)),
        ((0.61, 0.47), (0.94, 0.72)),
    ] {
        let mut c = Centering::default();
        let (accel, seen) = Scene {
            line_prob: prob,
            line_std: std,
            ..Scene::new(&road, 13.3, 0.)
        }
        .run(&mut c, 600);
        assert_eq!(accel, 0., "{prob:?} {std:?}");
        assert_ne!(seen & (Block::Prob as u32 | Block::Std as u32), 0);
        assert_eq!(c.straight_boost, 0.);
    }
}
