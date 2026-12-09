//! Road camera motorcycle votes.

use super::*;
use crate::vision::kind::KIND_CAR;
use crate::vision::{Box as DetBox, FrontBox};

const STEP: f64 = 0.05;

fn radar(id: u64, x: f64, y: f64, v_rel: f64) -> RawPoint {
    RawPoint {
        track_id: id,
        d_rel: x as f32,
        y_rel: -y as f32,
        v_rel: v_rel as f32,
        a_rel: 0.,
        yv_rel: 0.,
        measured: true,
        v_lead: 0.,
        a_lead: 0.,
        j_lead: 0.,
        source: 0,
        track_state: 2,
        motion_state: 2,
    }
}

// ---- Road camera motorcycle votes -------------------------------------------------------------

fn camera() -> FrontCam {
    FrontCam::new([0., 0., 0.], 1.22).unwrap()
}

/// A box of `width_m` around the ground pixel of a radar point at `x` ahead, `y` right.
fn front_box(
    x: f64,
    y: f64,
    width_m: f64,
    class_id: u8,
    confidence: f64,
    bottom_cut: bool,
) -> FrontBox {
    let cam = camera();
    let (u, v) = cam.radar_ground(x, -y).unwrap();
    let w = width_m * crate::vision::kind::FOCAL / (x + det_rules::CAM2B);
    let bottom = if bottom_cut { 700. } else { v };
    FrontBox {
        detection: DetBox {
            xyxy: [u - w / 2., v - 300., u + w / 2., bottom],
            confidence,
            class_id,
        },
        cut: bottom_cut,
    }
}

/// An ego at rest with one or two co-moving near returns; then road camera frames, 50 ms apart.
fn near_track(points: &[(u64, f64, f64)]) -> (MapEngine, f64) {
    let mut engine = MapEngine::default();
    let raw: Vec<RawPoint> = points
        .iter()
        .map(|&(id, x, y)| radar(id, x, y, 0.))
        .collect();
    let mut time = 1.;
    for _ in 0..10 {
        engine.step(EngineInput {
            time,
            speed: 0.,
            yaw: None,
            road: None,
            radar: &raw,
            lead: None,
            vision: &[],
            blind: [false; 2],
            blinkers: [false; 2],
            steering_pressed: false,
        });
        time += STEP;
    }
    (engine, time - STEP)
}

fn frame(engine: &mut MapEngine, t: f64, boxes: &[FrontBox]) {
    engine.kind_frame((t * 1e9).round() as u64, &camera(), boxes);
}

fn kind_of(engine: &MapEngine, id: usize) -> VehicleKind {
    engine.objects()[id].detector_kind
}

#[test]
fn two_bonnet_cut_motorcycle_boxes_on_distinct_captures_make_a_motorcycle() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    let b = front_box(3.5, 0., 0.8, 3, 0.5, true);
    frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
    assert_eq!(kind_of(&engine, 0), VehicleKind::Unknown);
    assert_eq!(
        engine.objects()[0].moto_hits,
        0,
        "a single cut box is no motorcycle evidence"
    );
    assert!(!engine.objects()[0].vulnerable());
    // The same capture again does not count twice.
    frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
    assert_eq!(engine.objects()[0].cut_moto_hits, 1);
    frame(&mut engine, last + 0.04, std::slice::from_ref(&b));
    assert_eq!(kind_of(&engine, 0), VehicleKind::Motorcycle);
}

#[test]
fn a_single_confident_cut_box_is_not_enough() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    frame(
        &mut engine,
        last + 0.02,
        &[front_box(3.5, 0., 0.8, 3, 0.95, true)],
    );
    assert_eq!(kind_of(&engine, 0), VehicleKind::Unknown);
}

#[test]
fn cut_boxes_that_could_be_a_car_never_vote() {
    for (boxes, label) in [
        (vec![front_box(3.5, 0., 1.8, 3, 0.5, true)], "car width"),
        (
            vec![
                front_box(3.5, 0., 0.8, 3, 0.5, true),
                front_box(3.5, 0., 1.0, 2, 0.5, true),
            ],
            "car box as confident over it",
        ),
        (
            vec![front_box(3.5, 0., 0.8, 3, 0.4, true)],
            "low confidence",
        ),
        (vec![front_box(9.0, 0., 0.8, 3, 0.5, true)], "beyond 8 m"),
    ] {
        let x = if label == "beyond 8 m" { 9.0 } else { 3.5 };
        let (mut engine, last) = near_track(&[(5, x, 0.)]);
        frame(&mut engine, last + 0.02, &boxes);
        frame(&mut engine, last + 0.04, &boxes);
        assert_eq!(kind_of(&engine, 0), VehicleKind::Unknown, "{label}");
        assert_eq!(engine.objects()[0].cut_moto_hits, 0, "{label}");
    }
}

#[test]
fn a_box_two_tracks_could_be_abstains() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.), (6, 3.9, 0.1)]);
    let b = front_box(3.7, 0.05, 0.8, 3, 0.5, true);
    frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
    frame(&mut engine, last + 0.04, std::slice::from_ref(&b));
    assert!(engine.objects().iter().all(|o| o.cut_moto_hits == 0));
}

#[test]
fn side_cut_degenerate_and_late_boxes_are_ignored() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    let mut left = front_box(3.5, 0., 0.8, 3, 0.5, true);
    left.detection.xyxy[0] = 2.;
    let mut reversed = front_box(3.5, 0., 0.8, 3, 0.5, true);
    reversed.detection.xyxy.swap(0, 2);
    let mut nan = front_box(3.5, 0., 0.8, 3, 0.5, true);
    nan.detection.xyxy[1] = f64::NAN;
    for b in [left, reversed, nan] {
        frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
        frame(&mut engine, last + 0.04, std::slice::from_ref(&b));
    }
    // A capture 0.2 s after the last radar tick has no radar snapshot young enough.
    let b = front_box(3.5, 0., 0.8, 3, 0.5, true);
    frame(&mut engine, last + 0.2, std::slice::from_ref(&b));
    frame(&mut engine, last + 0.25, std::slice::from_ref(&b));
    // A capture before every radar snapshot has none either.
    frame(&mut engine, 0.5, std::slice::from_ref(&b));
    assert_eq!(engine.objects()[0].cut_moto_hits, 0);
}

#[test]
fn a_heavy_track_takes_no_cut_motorcycle_vote() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    engine.tracker.objects[0].detector_kind = VehicleKind::Heavy;
    let b = front_box(3.5, 0., 0.8, 3, 0.5, true);
    frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
    frame(&mut engine, last + 0.04, std::slice::from_ref(&b));
    assert_eq!(kind_of(&engine, 0), VehicleKind::Heavy);
}

#[test]
fn whole_car_boxes_undo_a_wrong_motorcycle_but_not_one_with_a_rider_box() {
    let (mut engine, last) = near_track(&[(5, 6.0, 0.)]);
    engine.tracker.objects[0].detector_kind = VehicleKind::Motorcycle;
    engine.tracker.objects[0].moto_hits = 2;
    let car = || front_box(6.0, 0., 1.8, 2, 0.8, false);
    let rider = || front_box(6.0, 0., 0.8, 3, 0.6, false);
    for k in 1..=3 {
        frame(&mut engine, last + 0.01 * f64::from(k), &[car(), rider()]);
    }
    assert_eq!(kind_of(&engine, 0), VehicleKind::Motorcycle);
    for k in 4..=5 {
        frame(&mut engine, last + 0.01 * f64::from(k), &[car()]);
    }
    assert_eq!(kind_of(&engine, 0), VehicleKind::Motorcycle);
    frame(&mut engine, last + 0.06, &[car()]);
    assert_eq!(kind_of(&engine, 0), VehicleKind::Car);
    assert!(!engine.objects()[0].vulnerable());
}

#[test]
fn a_classifier_car_answer_does_not_overwrite_a_detector_motorcycle_and_heavy_stays_heavy() {
    use crate::vision::kind::KIND_TRUCK;
    let (mut engine, _) = near_track(&[(5, 3.5, 0.)]);
    let id = engine.objects()[0].obj_id as u32;
    engine.tracker.objects[0].detector_kind = VehicleKind::Motorcycle;
    engine.tracker.kinds.force_confirmed_for_test(id, KIND_CAR);
    let raw = [radar(5, 3.5, 0., 0.)];
    let tick = |engine: &mut MapEngine, t: f64| {
        engine.step(EngineInput {
            time: t,
            speed: 0.,
            yaw: None,
            road: None,
            radar: &raw,
            lead: None,
            vision: &[],
            blind: [false; 2],
            blinkers: [false; 2],
            steering_pressed: false,
        });
    };
    let (_, last) = (0, 1. + 9. * STEP);
    tick(&mut engine, last + STEP);
    assert_eq!(engine.objects()[0].kind, VehicleKind::Motorcycle);
    engine
        .tracker
        .kinds
        .force_confirmed_for_test(id, KIND_TRUCK);
    tick(&mut engine, last + 2. * STEP);
    assert_eq!(engine.objects()[0].kind, VehicleKind::Heavy);
}

// ---- R2: independent verification counterexamples ------------------------------------------

#[test]
fn late_car_boxes_from_older_captures_cannot_undo_a_newer_motorcycle() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    let moto = front_box(3.5, 0., 0.8, 3, 0.5, true);
    frame(&mut engine, last + 0.08, std::slice::from_ref(&moto));
    frame(&mut engine, last + 0.10, std::slice::from_ref(&moto));
    assert_eq!(kind_of(&engine, 0), VehicleKind::Motorcycle);
    let car = front_box(3.5, 0., 1.8, 2, 0.8, false);
    for k in 1..=3 {
        frame(
            &mut engine,
            last + 0.01 * f64::from(k),
            std::slice::from_ref(&car),
        );
    }
    assert_eq!(kind_of(&engine, 0), VehicleKind::Motorcycle);
    assert_eq!(engine.objects()[0].car_recover_hits, 0);
}

#[test]
fn a_cut_box_reaching_past_the_frame_top_or_bottom_never_votes() {
    let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
    let mut b = front_box(3.5, 0., 0.8, 3, 0.5, true);
    b.detection.xyxy[1] = -400.;
    b.detection.xyxy[3] = 800.;
    frame(&mut engine, last + 0.02, std::slice::from_ref(&b));
    frame(&mut engine, last + 0.04, std::slice::from_ref(&b));
    assert_eq!(engine.objects()[0].cut_moto_hits, 0);
    assert_eq!(kind_of(&engine, 0), VehicleKind::Unknown);
}

#[test]
fn the_radar_age_bound_includes_exactly_150_ms() {
    for (age_ns, votes) in [(149_999_999u64, 1u8), (150_000_000, 1), (150_000_001, 0)] {
        let (mut engine, last) = near_track(&[(5, 3.5, 0.)]);
        let snap = (last * 1e9).round() as u64;
        let b = front_box(3.5, 0., 0.8, 3, 0.5, true);
        engine.kind_frame(snap + age_ns, &camera(), std::slice::from_ref(&b));
        assert_eq!(engine.objects()[0].cut_moto_hits, votes, "age {age_ns} ns");
    }
}

#[test]
fn motorcycle_and_omitted_classifier_sequences_keep_the_expected_slot() {
    use crate::vision::kind::{KindView, KIND_BUS, KIND_TRUCK};
    // The fourth model class never reaches the map. Exercise its empty answer along with
    // the preceding detection, a weak heavy answer, an existing vote and an inherited vote.
    for case in 0..6 {
        let cut_moto = matches!(case, 0 | 3 | 4);
        let distance = if cut_moto { 3.5 } else { 12. };
        let (mut engine, start) = near_track(&[(5, distance, 0.)]);
        let id = engine.objects()[0].obj_id as u32;
        if case == 3 {
            engine
                .tracker
                .kinds
                .force_confirmed_for_test(id, KIND_TRUCK);
        } else if case == 4 {
            engine
                .tracker
                .kinds
                .force_confirmed_for_test(id + 1, KIND_TRUCK);
            engine.tracker.kinds.inherit_confirmed(id + 1, id);
        }
        let raw = [radar(5, distance, 0., 0.)];
        for tick in 1..=32 {
            let now = start + f64::from(tick) * STEP;
            let ns = (now * 1e9).round() as u64;
            let detector_cls = if cut_moto { 3 } else { 2 };
            let mut body = front_box(
                distance,
                0.,
                if cut_moto { 0.8 } else { 1.8 },
                detector_cls,
                0.9,
                cut_moto,
            );
            // Keep the body at a plausible motorcycle height.
            if !cut_moto {
                body.detection.xyxy[1] = body.detection.xyxy[3]
                    - 1.5 * crate::vision::kind::FOCAL / (distance + det_rules::CAM2B);
            }
            let xyxy = body.detection.xyxy;
            let mut detections = vec![body];
            if case == 5 {
                let mut smaller = front_box(distance, 0., 0.8, 2, 0.9, false);
                smaller.detection.xyxy = xyxy;
                smaller.detection.xyxy[1] += 12.;
                detections.push(smaller);
            }
            frame(&mut engine, now, &detections);
            let mut answers = Vec::new();
            if case == 2 || case == 5 {
                let mut xyxy = xyxy;
                if case == 5 {
                    // The larger box produced motorcycle and was omitted. Its sub-box is a car answer.
                    xyxy[1] += 12.;
                }
                answers.push(KindResult {
                    time_ns: ns,
                    view: KindView::Front,
                    xyxy,
                    kind: if case == 5 {
                        KIND_CAR
                    } else if tick % 2 == 0 {
                        KIND_TRUCK
                    } else {
                        KIND_BUS
                    },
                    prob: if case == 5 { 0.96 } else { 0.59 },
                });
            }
            engine.observe_front_kinds(ns, &camera(), &answers);
            let output = engine.step(EngineInput {
                time: now,
                speed: 0.,
                yaw: None,
                road: None,
                radar: &raw,
                lead: None,
                vision: &[],
                blind: [false; 2],
                blinkers: [false; 2],
                steering_pressed: false,
            });
            if tick == 32 {
                let object = output
                    .objects
                    .iter()
                    .find(|o| o.obj_id == u64::from(id))
                    .unwrap();
                let slot = output
                    .slots
                    .iter()
                    .flatten()
                    .find(|s| s.obj_id == object.obj_id)
                    .expect("front slot");
                assert_eq!(slot.kind, object.kind, "case {case}");
                match case {
                    0 => assert_eq!(slot.kind, VehicleKind::Motorcycle),
                    1 | 2 => assert_ne!(slot.kind, VehicleKind::Heavy),
                    3 | 4 => assert_eq!(slot.kind, VehicleKind::Heavy),
                    5 => assert_eq!(slot.kind, VehicleKind::Car),
                    _ => unreachable!(),
                }
            }
        }
    }
}
