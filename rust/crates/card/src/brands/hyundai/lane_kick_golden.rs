//! Replays `lane_kick_golden.json.zst`: the ccnc-hda1 (cda210086)
//! carcontroller methods run unchanged on scripted inputs by
//! `j-port-blinker/scripts/golden_carcontroller.py`. Every frame's sends
//! (UDS bytes, SVM_STATUS_400 bytes, SPAS direction) must match.
use super::*;
use serde_json::Value;

fn direction(s: &str) -> log_capnp::LaneChangeDirection {
    match s {
        "left" => log_capnp::LaneChangeDirection::Left,
        "right" => log_capnp::LaneChangeDirection::Right,
        _ => log_capnp::LaneChangeDirection::None,
    }
}

fn state(s: &str) -> log_capnp::LaneChangeState {
    match s {
        "preLaneChange" => log_capnp::LaneChangeState::PreLaneChange,
        "laneChangeStarting" => log_capnp::LaneChangeState::LaneChangeStarting,
        "laneChangeFinishing" => log_capnp::LaneChangeState::LaneChangeFinishing,
        _ => log_capnp::LaneChangeState::Off,
    }
}

fn opt_f(v: &Value) -> Option<f64> {
    v.as_f64()
}

fn encode(sends: &[Send]) -> Vec<Value> {
    sends
        .iter()
        .map(|s| match s {
            Send::Raw { address, bus, data } => serde_json::json!({"raw": [address, bus, data]}),
            // create_spas_messages: left wins
            Send::Spas { left, right } => serde_json::json!({"spas": [left, *right && !*left]}),
        })
        .collect()
}

#[test]
fn lane_kick_matches_ccnc_hda1_carcontroller() {
    let raw = zstd::decode_all(&include_bytes!("lane_kick_golden.json.zst")[..]).unwrap();
    let scenarios: Vec<Value> = serde_json::from_slice(&raw).unwrap();
    assert_eq!(scenarios.len(), 22);
    let mut frames = 0;
    let mut sends = 0;
    for scenario in &scenarios {
        let name = scenario["name"].as_str().unwrap();
        let mut kick = LaneKick::new(CanBus {
            ecan: 0,
            acan: 1,
            cam: 2,
        });
        // the original kicks on the first crossing frame
        kick.crossing.confirm = 0;
        for row in scenario["rows"].as_array().unwrap() {
            let frame = row["frame"].as_i64().unwrap();
            let s = &row["settings"];
            let settings = Settings {
                kick: s["kick"].as_bool().unwrap(),
                kick_mode: s["kick_mode"].as_i64().unwrap() as i32,
                kick_model: s["kick_model"].as_bool().unwrap(),
                test: s["test"].as_i64().unwrap() as i32,
                hold_change: s["hold_change"].as_bool().unwrap(),
                hold_wait: s["hold_wait"].as_bool().unwrap(),
                bvm_view: s["bvm_view"].as_i64().unwrap() as i32,
                bvm_reverse: 0,
            };
            if frame % 50 == 0 {
                kick.settings = settings;
            }
            let c = &row["car"];
            let car = Car {
                drive: c["drive"].as_bool().unwrap(),
                reverse: false,
                left_blinker: c["left"].as_bool().unwrap(),
                right_blinker: c["right"].as_bool().unwrap(),
                steering_torque: c["torque"].as_f64().unwrap(),
                tunnel: c["tunnel"].as_bool().unwrap(),
                cruise_cancel: c["cancel"].as_bool().unwrap(),
                left_lane_line: c["lline"].as_i64().unwrap() as i32,
                right_lane_line: c["rline"].as_i64().unwrap() as i32,
                ccnc_yellow: [
                    c["ccnc"][0].as_bool().unwrap(),
                    c["ccnc"][1].as_bool().unwrap(),
                ],
            };
            let m = &row["model"];
            let model = if m.is_null() {
                Model::default()
            } else {
                Model {
                    lines: Some(crossing::Lines {
                        frame_id: m["frame_id"].as_u64().unwrap() as u32,
                        line_y0: m["lines"].as_array().unwrap().iter().map(opt_f).collect(),
                        probs: m["probs"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|v| v.as_f64().unwrap())
                            .collect(),
                        edge_y0: m["edges"].as_array().unwrap().iter().map(opt_f).collect(),
                    }),
                    meta: Some(Meta {
                        state: state(m["state"].as_str().unwrap()),
                        direction: direction(m["dir"].as_str().unwrap()),
                        hold: direction(m["hold"].as_str().unwrap()),
                        isolation_mask: m["mask"].as_u64().unwrap() as u8,
                    }),
                }
            };
            let can = &row["can"];
            kick.can_nanos = can["now"].as_i64().unwrap();
            kick.stock_nanos = can["stock"].as_i64().unwrap();
            kick.ack_nanos = can["ack"].as_i64().unwrap();
            kick.svm_status_400 = can["svm"]
                .as_array()
                .map(|a| a.iter().map(|v| v.as_u64().unwrap() as u8).collect());
            let got = encode(&kick.sends(&car, &model, frame, frame as u64 * 10_000_000, true));
            let stock_bvm = kick
                .svm_status_400
                .as_ref()
                .is_some_and(|b| b.len() == 8 && b[4] != 0);
            let raw_expected = row["expected"].as_array().unwrap();
            // joongyu01 693fbc54a: BVM 0x400 now intentionally yields whenever stock byte[4] != 0.
            let expected: Vec<Value> = raw_expected
                .iter()
                .filter(|v| {
                    !(stock_bvm
                        && v.get("raw").and_then(|r| r.get(0)).and_then(Value::as_u64)
                            == Some(u64::from(SVM_STATUS_400)))
                })
                .cloned()
                .collect();
            assert_eq!(got, expected, "{name} frame {frame}");
            frames += 1;
            sends += raw_expected.len();
        }
    }
    assert_eq!((frames, sends), (11000, 2286));
}

/// Settings off: this path adds nothing, so the CAN output is the one before the port.
#[test]
fn everything_off_adds_no_frame() {
    let mut kick = LaneKick::new(CanBus {
        ecan: 0,
        acan: 1,
        cam: 2,
    });
    kick.svm_status_400 = Some(vec![0, 0, 0, 0x70, 0, 0, 0, 0]);
    let car = Car {
        drive: true,
        steering_torque: 300.,
        ..Car::default()
    };
    for frame in 0..2000 {
        assert!(kick
            .sends(
                &car,
                &Model::default(),
                frame,
                frame as u64 * 10_000_000,
                true
            )
            .is_empty());
    }
    assert!(!kick.running());
}

/// The SPAS pair goes through the shared builder: SPAS2 byte 16 bits 5..7.
#[test]
fn spas_pack_sets_blinker_control() {
    let mut writer = CanWriter::new(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let bus = CanBus {
        ecan: 0,
        acan: 1,
        cam: 2,
    };
    for (left, right, code) in [
        (true, false, 3),
        (false, true, 4),
        (false, false, 0),
        (true, true, 3),
    ] {
        let frames = LaneKick::pack(&mut writer, bus, vec![Send::Spas { left, right }]).unwrap();
        assert_eq!(
            frames.iter().map(|f| f.address).collect::<Vec<_>>(),
            vec![0x165, 0x16a]
        );
        assert_eq!(frames[1].data.len(), 32);
        assert_eq!(frames[1].data[16] >> 5, code);
    }
}

/// `spas_packer_golden.json.zst`: 300 SPAS1/SPAS2 pairs from the ccnc-hda1
/// CANPacker as `create_spas_messages` makes them on a non-GV80 car
/// (j-port-blinker/scripts/golden_spas_packer.py). Same address, bus and
/// bytes, CRC and the advancing counter included.
#[test]
fn spas_frames_match_the_ccnc_hda1_canpacker() {
    let raw = zstd::decode_all(&include_bytes!("spas_packer_golden.json.zst")[..]).unwrap();
    let rows: Vec<Value> = serde_json::from_slice(&raw).unwrap();
    let mut writer = CanWriter::new(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let bus = CanBus {
        ecan: 0,
        acan: 1,
        cam: 2,
    };
    for (n, row) in rows.iter().enumerate() {
        let (left, right) = (
            row["left"].as_bool().unwrap(),
            row["right"].as_bool().unwrap(),
        );
        let frames = LaneKick::pack(&mut writer, bus, vec![Send::Spas { left, right }]).unwrap();
        let got: Vec<Value> = frames
            .iter()
            .map(|f| serde_json::json!([f.address, f.data, f.bus]))
            .collect();
        assert_eq!(&got, row["frames"].as_array().unwrap(), "pair {n}");
    }
    assert_eq!(rows.len(), 300);
}
