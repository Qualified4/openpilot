//! Ported from carrot-wip `opendbc/car/hyundai/tests/test_stopping.py`
//! (`test_stop_trial_preserves_real_lead...`, `test_receding_lead_stop_state...`).
use super::*;
use std::path::Path;

fn writer() -> CanWriter {
    CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap()
}
/// A stock camera SCC frame with every signal at zero.
fn stock(writer: &CanWriter) -> Values {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    message
        .signals
        .iter()
        .map(|signal| (std::sync::Arc::<str>::from(signal.name.as_str()), 0.))
        .collect()
}
/// Stopped in drive, cruise available, nothing pressed.
fn state(original: &Values) -> SccState<'_> {
    SccState {
        original: Some(original),
        wheels: [0.; 4],
        v_ego: 0.,
        v_ego_raw: 0.,
        a_ego: 0.,
        brake: false,
        gas: false,
        brake_hold: false,
        parking_brake: false,
        can_valid: true,
        can_timeout: false,
        drive: true,
        available: true,
        standstill: false,
        paddle: 0,
        soft_hold: false,
        scc_hold: false,
    }
}
/// A stop request with a real lead 5.1 m ahead moving at `v_rel`.
fn input(v_rel: f64) -> AccInput {
    AccInput {
        bus: 0,
        enabled: true,
        accel_last: 0.,
        value_last: 0.,
        accel: -0.5,
        stopping: true,
        gas_override: false,
        set_speed: 30.,
        gap: 2.,
        jerk_u: 1.,
        jerk_l: 1.,
        carrot_cruise: 0,
        carrot_accel: 0.,
        lead: [5.1, -0.1, v_rel, if v_rel > 0.3 { 1. } else { 2. }],
        signal_stop_object: false,
        has_lead: true,
        pitch_rad: 0.,
        close_lead: false,
        engaging: false,
    }
}
fn signal(writer: &CanWriter, frame: &Frame, name: &str) -> f64 {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    let signal = message.signals.iter().find(|s| s.name == name).unwrap();
    signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
}
fn send(
    writer: &mut CanWriter,
    state: &SccState<'_>,
    controller: Option<&mut CanfdStopping>,
    input: &AccInput,
) -> Frame {
    camera_acc(writer, state, controller, input)
        .unwrap()
        .frame
        .unwrap()
}

#[test]
fn uphill_precharge_precedes_zero_areq_and_preserves_bypasses() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut state = state(&original);
    let mut input = input(0.);
    input.pitch_rad = 0.08;
    input.jerk_u = 1.6;
    input.jerk_l = 3.;
    let mut controller = CanfdStopping::default();
    for (tick, speed) in [0.85, 0.70, 0.69, 0.68].into_iter().enumerate() {
        state.v_ego = speed;
        state.v_ego_raw = speed;
        state.wheels = [speed; 4];
        let CameraAcc { frame, value, .. } =
            camera_acc(&mut writer, &state, Some(&mut controller), &input).unwrap();
        let frame = frame.unwrap();
        assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
        assert!(signal(&writer, &frame, "aReqRaw") <= -1.07);
        assert!((value + 0.06 * (tick + 1) as f64).abs() < 1e-12);
        assert!((signal(&writer, &frame, "JerkUpperLimit") - 1.6).abs() < 1e-12);
        input.value_last = value;
    }
    // Below ENTRY_SPEED, transition cleanly to StopReq=1 with aReqValue=0 and JerkLowerLimit=1.
    state.v_ego = 0.16;
    state.v_ego_raw = 0.16;
    state.wheels = [0.16; 4];
    let frame = send(&mut writer, &state, Some(&mut controller), &input);
    assert_eq!(signal(&writer, &frame, "StopReq"), 1.);
    assert!(signal(&writer, &frame, "aReqValue").abs() < 1e-12);
    assert_eq!(signal(&writer, &frame, "JerkLowerLimit"), 1.);
    state.gas = true;
    let frame = send(&mut writer, &state, Some(&mut controller), &input);
    assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
    assert!(signal(&writer, &frame, "aReqRaw").abs() < 1e-12);
}

#[test]
fn final_stop_promotes_a_real_lead_and_release_restores_its_own_state() {
    for v_rel in [-0.4, 0., 0.3, 0.31, 0.6] {
        let mut writer = writer();
        let original = stock(&writer);
        let state = state(&original);
        let mut controller = CanfdStopping::default();
        let frame = send(&mut writer, &state, Some(&mut controller), &input(v_rel));
        assert_eq!(signal(&writer, &frame, "StopReq"), 1., "{v_rel}");
        assert_eq!(signal(&writer, &frame, "HUD_LEAD_INFO"), 2., "{v_rel}");
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - v_rel).abs() <= 0.051);
        let released = AccInput {
            stopping: false,
            ..input(v_rel)
        };
        let frame = send(&mut writer, &state, Some(&mut controller), &released);
        assert_eq!(signal(&writer, &frame, "StopReq"), 0., "{v_rel}");
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if v_rel > 0.3 { 1. } else { 2. },
            "{v_rel}"
        );
    }
}

#[test]
fn receding_lead_stop_state_follows_final_admission() {
    for scenario in [
        "approach",
        "disabled",
        "override",
        "brake",
        "gas",
        "can_invalid",
        "reverse",
        "legacy",
        "soft_hold",
    ] {
        let mut writer = writer();
        let original = stock(&writer);
        let mut state = state(&original);
        let mut input = input(0.6);
        let mut controller = Some(CanfdStopping::default());
        match scenario {
            "approach" => {
                state.v_ego = 1.;
                state.v_ego_raw = 1.;
                state.wheels = [1.; 4];
            }
            "disabled" => input.enabled = false,
            "override" => input.gas_override = true,
            "brake" => state.brake = true,
            "gas" => state.gas = true,
            "can_invalid" => state.can_valid = false,
            "reverse" => state.drive = false,
            "legacy" => controller = None,
            _ => {
                state.soft_hold = true;
                input.enabled = false;
                input.stopping = false;
            }
        }
        let frame = send(&mut writer, &state, controller.as_mut(), &input);
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if scenario == "soft_hold" { 2. } else { 1. },
            "{scenario}"
        );
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - 0.6).abs() <= 0.051);
    }
}

#[test]
fn the_signal_stop_object_waits_until_the_car_all_but_stands() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut state = state(&original);
    let mut controller = CanfdStopping::default();
    let mut request = input(0.);
    request.has_lead = false;
    request.signal_stop_object = true;
    for (speed, claimed) in [(0.45, false), (0.2, false), (0.17, true)] {
        state.v_ego = speed;
        state.v_ego_raw = speed;
        state.wheels = [speed; 4];
        let frame = send(&mut writer, &state, Some(&mut controller), &request);
        assert_eq!(
            signal(&writer, &frame, "StopReq"),
            f64::from(claimed),
            "{speed}"
        );
        assert_eq!(controller.stop_object_active, claimed, "{speed}");
    }
}

#[test]
fn a_faster_wheel_holds_the_stop_request_back() {
    let mut writer = writer();
    let original = stock(&writer);
    let mut state = state(&original);
    let mut controller = CanfdStopping::default();
    state.v_ego = 0.16;
    state.v_ego_raw = 0.16;
    state.wheels = [0.16, 0.16, 0.16, 0.2];
    let frame = send(&mut writer, &state, Some(&mut controller), &input(0.));
    assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
    state.wheels = [0.16; 4];
    let frame = send(&mut writer, &state, Some(&mut controller), &input(0.));
    assert_eq!(signal(&writer, &frame, "StopReq"), 1.);
}

/// Moving at `kph`, slowing at `a_ego`.
fn moving(original: &Values, kph: f64, a_ego: f64) -> SccState<'_> {
    SccState {
        v_ego: kph / 3.6,
        v_ego_raw: kph / 3.6,
        wheels: [kph / 3.6; 4],
        a_ego,
        ..state(original)
    }
}
fn go(accel: f64) -> AccInput {
    AccInput {
        accel,
        stopping: false,
        ..input(0.)
    }
}
fn off() -> AccInput {
    AccInput {
        enabled: false,
        ..go(0.)
    }
}
/// The controller's `value_last` and `scc_release` over (packets, state, input).
fn drive(runs: &[(usize, SccState<'_>, AccInput)]) -> Vec<f64> {
    let mut writer = writer();
    let mut stopping = CanfdStopping::default();
    let mut release = Release::default();
    let mut values = vec![0.];
    for (count, state, input) in runs {
        for _ in 0..*count {
            let input = AccInput {
                value_last: values[values.len() - 1],
                engaging: release.engaging(),
                ..*input
            };
            let sent = camera_acc(&mut writer, state, Some(&mut stopping), &input).unwrap();
            release.sent(sent.released);
            let frame = sent.frame.unwrap();
            let field = |name| signal(&writer, &frame, name);
            assert!((field("aReqValue") - sent.value).abs() < 0.0051);
            assert!(field("JerkLowerLimit") <= 5.);
            if sent.released {
                assert_eq!((field("aReqRaw"), sent.value), (0., 0.));
            }
            values.push(sent.value);
        }
    }
    values.remove(0);
    values
}
fn close(values: &[f64], expected: &[f64]) {
    assert_eq!(values.len(), expected.len());
    for (value, expected) in values.iter().zip(expected) {
        assert!((value - expected).abs() < 1e-9, "{values:?}");
    }
}

#[test]
fn an_engagement_goes_on_from_the_braking_that_is_there() {
    let original = stock(&writer());
    let at = |a_ego| moving(&original, 35., a_ego);
    let first =
        |a_ego, accel| drive(&[(20, at(a_ego), off()), (2, at(a_ego), go(accel))])[20..].to_vec();
    // From the request, then the jerk limit (jerk_l 1.0: 0.02 a packet).
    close(&first(-1.73, -1.46), &[-1.46, -1.46]);
    close(&first(-0.8, -1.5), &[-0.82, -0.84]);
    // Speeding up, no braking asked for, or no measurement: from 0.
    close(&first(1., -1.), &[-0.02, -0.04]);
    close(&first(-1., 0.5), &[0.02, 0.04]);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(first(bad, -1.)[0] >= -0.02, "{bad}");
    }
}

#[test]
fn the_start_step_is_capped_and_never_leaves_the_request_range() {
    let original = stock(&writer());
    for a_ego in [-9., -3.5, -2., -1., -0.3, 0., 2.] {
        for accel in [-4., -2., -0.5, 0., 1.] {
            for jerk_l in [0.5, 1., 5.] {
                let request = AccInput {
                    jerk_l,
                    ..go(accel)
                };
                let values = drive(&[
                    (10, moving(&original, 60., a_ego), off()),
                    (40, moving(&original, 60., a_ego), request),
                ]);
                let engaged = &values[10..];
                assert!(engaged[0] >= -ENGAGE_START_LIMIT - jerk_l * 0.02 - 1e-9);
                for pair in engaged.windows(2) {
                    assert!(pair[0] - pair[1] <= jerk_l * 0.02 + 1e-9);
                }
                for value in engaged {
                    assert!(
                        (accel.min(0.)..=accel.max(0.)).contains(value),
                        "{value} {accel}"
                    );
                }
            }
        }
    }
}

#[test]
fn every_release_sends_zero_and_a_flicker_does_not_repeat_the_step() {
    let original = stock(&writer());
    let at = || moving(&original, 50., -3.);
    let changes: [fn(&mut SccState<'_>, &mut AccInput); 9] = [
        |_, i| i.enabled = false,
        |_, i| i.gas_override = true,
        |s, _| s.gas = true,
        |s, _| s.brake = true,
        |s, _| s.paddle = 1,
        |s, _| s.available = false,
        |s, _| s.brake_hold = true,
        |s, _| s.parking_brake = true,
        |s, _| s.can_valid = false,
    ];
    for (index, change) in changes.into_iter().enumerate() {
        let (mut state, mut input) = (at(), go(-1.));
        change(&mut state, &mut input);
        let hold = |count| {
            let state = SccState {
                wheels: state.wheels,
                ..state
            };
            (count, state, input)
        };
        let values = drive(&[(60, at(), go(-1.)), hold(10), (1, at(), go(-1.))]);
        assert!(values[60..70].iter().all(|value| *value == 0.), "{index}");
        assert_eq!(values[70], -1., "{index}");
        let values = drive(&[
            (60, at(), go(-1.)),
            hold(10),
            (1, at(), go(-1.)),
            hold(1),
            (1, at(), go(-1.)),
            hold(9),
            (1, at(), go(-1.)),
        ]);
        close(&values[70..73], &[-1., 0., -0.02]);
        close(&values[82..], &[-0.02]);
    }
}

#[test]
fn cruise_presets_ignore_the_engagement_start() {
    let original = stock(&writer());
    for carrot_cruise in [1, 2] {
        let request = AccInput {
            carrot_cruise,
            carrot_accel: -0.7,
            ..go(-1.5)
        };
        let send = |engaging| {
            let input = AccInput {
                engaging,
                ..request
            };
            let mut controller = CanfdStopping::default();
            let state = moving(&original, 60., -1.2);
            let sent = camera_acc(&mut writer(), &state, Some(&mut controller), &input).unwrap();
            (sent.frame.unwrap().data, sent.value)
        };
        assert_eq!(send(true), send(false));
    }
}

#[test]
fn stop_requests_keep_their_sequence_across_an_engagement() {
    let original = stock(&writer());
    let stop = AccInput {
        accel: -1.2,
        ..input(0.)
    };
    let rolling = || moving(&original, 10., -1.5);
    close(
        &drive(&[(10, rolling(), off()), (1, rolling(), stop)])[10..],
        &[-1.2],
    );
    // Standing still the stop sequence sends 0, whatever aEgo says.
    let still = || moving(&original, 0., -0.4);
    close(
        &drive(&[(10, still(), off()), (2, still(), stop)])[10..],
        &[0., 0.],
    );
    // Soft hold keeps control under the brake: never a release at standstill.
    let held = SccState {
        soft_hold: true,
        brake: true,
        ..still()
    };
    let mut controller = CanfdStopping::default();
    let sent = camera_acc(&mut writer(), &held, Some(&mut controller), &stop).unwrap();
    assert!(!sent.released);
    assert_eq!(sent.value, 0.);
}

#[test]
fn a_hand_over_from_the_stock_camera_is_an_engagement() {
    let mut release = Release::default();
    assert!(release.engaging());
    release.sent(false);
    assert!(!release.engaging());
    release.handed_over();
    assert!(release.engaging());
}
