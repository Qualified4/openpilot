//! Ports ccnc-hda1 selfdrive/ui/tests/test_dm_preview.py. golden.json holds every draw call that
//! ccnc-hda1's own driver_preview.py (cda210086) made for the same inputs, recorded with a mocked
//! raylib and the same text measurement stub (len * size * 0.6).
use super::paint;
use super::policy::{
    eye_expression, rect, sample_fresh, smooth_expression, state, DriverSample, Frame, Input, Kind,
    Tracker,
};
use openpilot_ui_framework::{
    draw::{Draw, TextDraw},
    geometry::{Point, Rect},
    text::{Font, Measure},
    Error,
};
use serde_json::Value;

#[derive(Debug, PartialEq)]
struct Call {
    op: &'static str,
    text: Option<String>,
    values: Vec<f64>,
    color: [u8; 4],
}

#[derive(Default)]
struct Recorder(Vec<Call>);
impl Recorder {
    fn push(&mut self, op: &'static str, values: &[f32], color: u32) -> Result<(), Error> {
        self.0.push(Call {
            op,
            text: None,
            values: values.iter().map(|v| f64::from(*v)).collect(),
            color: color.to_le_bytes(),
        });
        Ok(())
    }
}
impl Measure for Recorder {
    fn measure(&self, _font: Font, text: &str, size: f32, _spacing: f32) -> Point {
        let chars = f32::from(u16::try_from(text.chars().count()).unwrap_or(u16::MAX));
        Point {
            x: chars * size * 0.6,
            y: size,
        }
    }
}
impl Draw for Recorder {
    fn text(&mut self, text: TextDraw<'_>) -> Result<(), Error> {
        let p = text.position;
        self.push("text", &[p.x, p.y, text.size, text.spacing], text.color)?;
        if let Some(call) = self.0.last_mut() {
            call.text = Some(text.text.to_owned());
        }
        Ok(())
    }
    fn rounded(&mut self, _rect: Rect, _roundness: f32, _color: u32) -> Result<(), Error> {
        panic!("the eyes use rounded_segments with explicit segments")
    }
    fn rounded_segments(
        &mut self,
        r: Rect,
        roundness: f32,
        segments: i32,
        color: u32,
        border: bool,
    ) -> Result<(), Error> {
        assert!(!border);
        let segments = f32::from(i16::try_from(segments).unwrap_or(i16::MAX));
        self.push(
            "rounded",
            &[r.x, r.y, r.width, r.height, roundness, segments],
            color,
        )
    }
    fn border(&mut self, _rect: Rect, _roundness: f32, _color: u32) -> Result<(), Error> {
        panic!("camera/card box must not be drawn")
    }
    fn rectangle_lines_ex(&mut self, _rect: Rect, _thick: f32, _color: u32) -> Result<(), Error> {
        panic!("camera/card box must not be drawn")
    }
    fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
        panic!("no camera texture")
    }
    fn scissor(&mut self, _rect: Option<Rect>) -> Result<(), Error> {
        Ok(())
    }
    fn circle(&mut self, c: Point, radius: f32, color: u32) -> Result<(), Error> {
        self.push("circle", &[c.x, c.y, radius], color)
    }
    fn circle_lines(&mut self, c: (i32, i32), radius: f32, color: u32) -> Result<(), Error> {
        let to = |v: i32| f32::from(i16::try_from(v).unwrap_or(i16::MAX));
        self.push("circle_lines", &[to(c.0), to(c.1), radius], color)
    }
    fn line(&mut self, a: Point, b: Point, thick: f32, color: u32) -> Result<(), Error> {
        self.push("line", &[a.x, a.y, b.x, b.y, thick], color)
    }
}

fn sample(changes: &[(&str, f64)]) -> DriverSample {
    let mut d = DriverSample {
        orientation: vec![0.0; 3],
        orientation_std: vec![0.1; 3],
        left_eye: 1.0,
        right_eye: 1.0,
        left_blink: 0.0,
        right_blink: 0.0,
        sunglasses: 0.0,
    };
    for (key, value) in changes {
        match *key {
            "left_eye" => d.left_eye = *value,
            "left_blink" => d.left_blink = *value,
            "right_blink" => d.right_blink = *value,
            "sunglasses" => d.sunglasses = *value,
            _ => panic!("{key}"),
        }
    }
    d
}

fn f(value: &Value) -> f64 {
    value.as_f64().expect("number")
}

fn frame(step: &Value) -> Frame {
    let d = &step["driver"];
    let list = |v: &Value| -> Vec<f64> { v.as_array().expect("list").iter().map(f).collect() };
    let b = |key: &str| step[key].as_bool().expect(key);
    Frame {
        now: f(&step["now"]),
        monitoring_fresh: b("monitoring_fresh"),
        driver_fresh: b("driver_fresh"),
        frame_id: u32::try_from(step["frame_id"].as_u64().expect("frame")).expect("u32"),
        camera_unavailable: b("camera_unavailable"),
        face_detected: b("face_detected"),
        distracted: b("distracted"),
        lockout: b("lockout"),
        wheel_policy: b("wheel_policy"),
        is_rhd: b("is_rhd"),
        driver: DriverSample {
            orientation: list(&d["orientation"]),
            orientation_std: list(&d["orientation_std"]),
            left_eye: f(&d["left_eye"]),
            right_eye: f(&d["right_eye"]),
            left_blink: f(&d["left_blink"]),
            right_blink: f(&d["right_blink"]),
            sunglasses: f(&d["sunglasses"]),
        },
    }
}

/// Draws one golden step with the Rust port; returns the recorded calls.
fn render(tracker: &mut Tracker, compact: bool, parent: [f64; 4], step: &Value) -> Vec<Call> {
    let (kind, label) = tracker.update(&frame(step));
    let [x, y, w, h] = parent;
    let mut recorder = Recorder::default();
    paint(
        &mut recorder,
        rect(x, y, w, h, compact),
        compact,
        kind,
        label,
        tracker.expression,
    )
    .expect("paint");
    recorder.0
}

#[test]
fn draw_calls_match_ccnc_hda1_golden_for_c3_and_c4() {
    let golden: Value = serde_json::from_str(include_str!("golden.json")).expect("golden.json");
    let mut compared = 0;
    for scenario in golden.as_array().expect("scenarios") {
        let name = scenario["scenario"].as_str().expect("name");
        let compact = scenario["compact"].as_bool().expect("compact");
        let parent: Vec<f64> = scenario["parent"]
            .as_array()
            .expect("parent")
            .iter()
            .map(f)
            .collect();
        let parent = [parent[0], parent[1], parent[2], parent[3]];
        let mut tracker = Tracker::default();
        for (index, step) in scenario["steps"]
            .as_array()
            .expect("steps")
            .iter()
            .enumerate()
        {
            let at = format!("{name} compact={compact} step={index}");
            let calls = render(&mut tracker, compact, parent, step);
            match (&step["expression"], tracker.expression) {
                (Value::Null, None) => {}
                (want, Some(got)) if !want.is_null() => {
                    for (key, value) in [
                        ("x", got.x),
                        ("y", got.y),
                        ("left_open", got.left_open),
                        ("right_open", got.right_open),
                    ] {
                        assert!(
                            (f(&want[key]) - value).abs() < 1e-9,
                            "{at} {key}: {want} vs {got:?}"
                        );
                    }
                    assert_eq!(want["left_known"].as_bool(), Some(got.left_known), "{at}");
                    assert_eq!(want["right_known"].as_bool(), Some(got.right_known), "{at}");
                }
                (want, got) => panic!("{at}: expression {want} vs {got:?}"),
            }
            let want = step["calls"].as_array().expect("calls");
            assert_eq!(want.len(), calls.len(), "{at}: {calls:?}");
            for (want, got) in want.iter().zip(&calls) {
                assert_eq!(want["op"].as_str(), Some(got.op), "{at}");
                assert_eq!(want["t"].as_str(), got.text.as_deref(), "{at}");
                let color: Vec<u64> = want["c"]
                    .as_array()
                    .expect("c")
                    .iter()
                    .map(|v| v.as_u64().expect("c"))
                    .collect();
                assert_eq!(color, got.color.map(u64::from), "{at} {}", got.op);
                let values: Vec<f64> = want["v"].as_array().expect("v").iter().map(f).collect();
                assert_eq!(values.len(), got.values.len(), "{at}");
                for (w, g) in values.iter().zip(&got.values) {
                    assert!(
                        (w - g).abs() < 1e-3,
                        "{at} {}: {values:?} vs {:?}",
                        got.op,
                        got.values
                    );
                }
                compared += 1;
            }
        }
    }
    assert_eq!(compared, 400);
}

type Change = fn(&mut Input);

fn input() -> Input {
    Input {
        monitoring_fresh: true,
        camera_unavailable: false,
        driver_fresh: true,
        face_detected: true,
        distracted: false,
        lockout: false,
        wheel_policy: false,
    }
}

#[test]
fn status_does_not_claim_valid_camera_or_attention() {
    let cases: [(Change, Kind); 9] = [
        (|_| {}, Kind::Tracking),
        (
            |i| {
                i.monitoring_fresh = false;
                i.camera_unavailable = true;
            },
            Kind::Waiting,
        ),
        (
            |i| {
                i.camera_unavailable = true;
                i.driver_fresh = false;
            },
            Kind::Wheel,
        ),
        (|i| i.driver_fresh = false, Kind::Waiting),
        (|i| i.face_detected = false, Kind::Searching),
        (|i| i.distracted = true, Kind::Warning),
        (
            |i| {
                i.lockout = true;
                i.camera_unavailable = true;
            },
            Kind::Warning,
        ),
        (|i| i.wheel_policy = true, Kind::Wheel),
        (
            |i| {
                i.distracted = true;
                i.wheel_policy = true;
            },
            Kind::Warning,
        ),
    ];
    for (change, kind) in cases {
        let mut i = input();
        change(&mut i);
        assert_eq!(state(&i).0, kind);
    }
}

#[test]
fn freshness_boundaries() {
    for (stamp, fresh) in [
        (10.0, true),
        (9.51, true),
        (9.5, false),
        (0.0, false),
        (11.0, false),
        (f64::NAN, false),
    ] {
        assert_eq!(sample_fresh(10.0, stamp), fresh, "{stamp}");
    }
}

#[test]
fn layout_respects_existing_panels_and_parent_offsets() {
    let [x, y, w, h] = rect(300.0, 30.0, 1830.0, 1020.0, false);
    assert!(x + w < 300.0 + 350.0 && y > 30.0 + 190.0 && y + h < 30.0 + 600.0);
    let [x, y, w, h] = rect(536.0, 0.0, 536.0, 240.0, true);
    assert_eq!((w, h), (84.0, 84.0));
    assert_eq!(x - (536.0 + 373.0), 9.0);
    assert_eq!((536.0 + 476.0) - (x + w), 10.0);
    assert_eq!((y, y + h), (144.0, 228.0));
}

#[test]
fn pose_is_bounded_mirrored_head_direction_and_blinks_are_independent() {
    let mut d = sample(&[("left_blink", 1.0)]);
    d.orientation = vec![1.0, 1.0, 0.0];
    let pose = eye_expression(&d);
    assert_eq!((pose.x, pose.y), (-1.0, 1.0));
    assert_eq!((pose.left_open, pose.right_open), (0.08, 1.0));
    assert!(pose.left_known && pose.right_known);
    let mut d = sample(&[("right_blink", 1.0)]);
    d.orientation = vec![-1.0, -1.0, 0.0];
    let pose = eye_expression(&d);
    assert_eq!((pose.x, pose.y), (1.0, -1.0));
    assert_eq!((pose.left_open, pose.right_open), (1.0, 0.08));
}

#[test]
fn expression_accepts_cereal_float32_values() {
    let mut d = sample(&[]);
    d.orientation = [0.1_f32, -0.2, 0.0].map(f64::from).to_vec();
    let pose = eye_expression(&d);
    assert!((pose.x - 1.0 / 3.0).abs() < 1e-6 && (pose.y - 0.2).abs() < 1e-6);
    assert!(pose.left_known && pose.right_known);
}

#[test]
fn uncertain_pose_cannot_move_pupils() {
    let nan = f64::NAN;
    let cases: [(Vec<f64>, Vec<f64>); 8] = [
        (vec![], vec![0.1; 3]),
        (vec![0.0], vec![0.1; 3]),
        (vec![nan, 0.0, 0.0], vec![0.1; 3]),
        (vec![0.0, f64::INFINITY, 0.0], vec![0.1; 3]),
        (vec![0.0; 3], vec![]),
        (vec![0.0; 3], vec![0.3, 0.1, 0.1]),
        (vec![0.0; 3], vec![-0.1, 0.1, 0.1]),
        (vec![0.0; 3], vec![0.1, nan, 0.1]),
    ];
    for (orientation, orientation_std) in cases {
        let mut d = sample(&[]);
        d.orientation = orientation
            .iter()
            .map(|v| if *v == 0.0 { 0.5 } else { *v })
            .collect();
        d.orientation_std = orientation_std;
        let pose = eye_expression(&d);
        assert_eq!((pose.x, pose.y), (0.0, 0.0), "{d:?}");
    }
}

#[test]
fn unreliable_eyes_do_not_invent_a_blink() {
    let nan = f64::NAN;
    for change in [
        ("left_eye", 0.65),
        ("left_eye", nan),
        ("left_eye", 1.1),
        ("left_blink", nan),
        ("left_blink", -0.1),
        ("left_blink", 1.1),
        ("sunglasses", 0.9),
        ("sunglasses", nan),
        ("sunglasses", -0.1),
    ] {
        let pose = eye_expression(&sample(&[
            change,
            (
                "left_blink",
                if change.0 == "left_blink" {
                    change.1
                } else {
                    0.5
                },
            ),
        ]));
        assert!(!pose.left_known, "{change:?}");
        assert_eq!(pose.left_open, 1.0);
    }
}

#[test]
fn smoothing_keeps_real_blinks_and_immediately_invalidates_unknown_eyes() {
    let opened = eye_expression(&sample(&[]));
    let closed = eye_expression(&sample(&[("left_blink", 1.0), ("right_blink", 1.0)]));
    let blink = smooth_expression(Some(opened), closed, 0.05);
    assert!(blink.left_open < 0.15 && blink.right_open < 0.15);
    let reopening = smooth_expression(Some(blink), opened, 0.05);
    assert!(blink.left_open < reopening.left_open && reopening.left_open < 1.0);
    let unknown = smooth_expression(
        Some(opened),
        eye_expression(&sample(&[("left_eye", 0.0)])),
        0.001,
    );
    assert!(!unknown.left_known && unknown.right_known);
    assert_eq!(smooth_expression(None, closed, 0.0), closed);
    assert_eq!(smooth_expression(Some(opened), opened, 100.0), opened); // No decorative blinks.
}

fn live(now: f64, frame_id: u32) -> Frame {
    let mut driver = sample(&[]);
    driver.orientation = vec![0.0, -0.3, 0.0];
    Frame {
        now,
        monitoring_fresh: true,
        driver_fresh: true,
        frame_id,
        camera_unavailable: false,
        face_detected: true,
        distracted: false,
        lockout: false,
        wheel_policy: false,
        is_rhd: false,
        driver,
    }
}

#[test]
fn stalled_model_frame_drops_pose_even_with_fresh_publications() {
    let mut t = Tracker::default();
    assert_eq!(t.update(&live(10.0, 100)).1, "DM FACE");
    assert_eq!(t.update(&live(10.5, 100)).1, "DM CHECK");
    assert!(t.expression.is_none());
    assert_eq!(t.update(&live(10.5, 101)).1, "DM FACE");
    assert!(t.expression.is_some());
}

#[test]
fn bad_data_and_reset_never_retain_live_eyes() {
    let mut t = Tracker::default();
    t.update(&live(10.0, 1));
    assert!(t.expression.is_some_and(|e| e.x > 0.0));
    let mut stale = live(10.01, 2);
    stale.monitoring_fresh = false;
    assert_eq!(t.update(&stale), (Kind::Waiting, "DM CHECK"));
    assert!(t.expression.is_none());
    t.update(&live(10.02, 3));
    t.reset();
    assert!(t.expression.is_none());
    let mut other = live(10.03, 4);
    other.driver.orientation = vec![0.0, 0.3, 0.0];
    t.update(&other);
    assert!(t.expression.is_some_and(|e| e.x < 0.0)); // No blend with the previous session.
}
