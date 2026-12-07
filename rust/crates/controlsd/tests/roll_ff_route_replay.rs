//! Replays logged routes through the torque feedforward's road roll.
//!
//! ROLL_FF_REPLAY_INPUT lists `name=path[,path...]` routes separated by `;`,
//! each path one `rlog.zst` in driving order. ROLL_FF_REPLAY_OUTPUT is the
//! directory for one CSV per route, a row per controlsState. Torque columns
//! are in the car's frame (+ = left), `f`/`p`/`i` as logged (+ = right).
use capnp::message::ReaderOptions;
use openpilot_cereal::log_capnp::{controls_state::lateral_control_state, event};
use openpilot_controlsd::roll_ff::{RollFeedforward, Sample};
use std::{
    fs::{self, File},
    io::{BufWriter, Write},
    path::PathBuf,
};

#[derive(Default)]
struct Latest {
    speed: f64,
    pressed: bool,
    angle: f64,
    roll: f64,
    live_valid: bool,
    offset: Option<f64>,
    factor: f64,
}

#[test]
#[ignore = "needs ROLL_FF_REPLAY_INPUT and ROLL_FF_REPLAY_OUTPUT"]
fn roll_ff_route_replay() {
    let input = std::env::var("ROLL_FF_REPLAY_INPUT").expect("ROLL_FF_REPLAY_INPUT");
    let output = PathBuf::from(std::env::var("ROLL_FF_REPLAY_OUTPUT").expect("output"));
    fs::create_dir_all(&output).unwrap();
    for route in input.split(';').filter(|route| !route.is_empty()) {
        let (name, paths) = route.split_once('=').expect("name=path[,path...]");
        let mut csv = BufWriter::new(File::create(output.join(format!("{name}.csv"))).unwrap());
        writeln!(
            csv,
            "segment,t,speed,roll,bias,road,roll_ff,ff_before,ff_after,active,pressed,\
             f,p,i,output,desired_accel,curvature,desired_curvature,angle,offset"
        )
        .unwrap();
        let mut roll_ff = RollFeedforward::default();
        let mut latest = Latest {
            factor: 2.5,
            ..Latest::default()
        };
        for (segment, path) in paths.split(',').enumerate() {
            replay(path, segment, &mut roll_ff, &mut latest, &mut csv);
        }
    }
}

fn replay(
    path: &str,
    segment: usize,
    roll_ff: &mut RollFeedforward,
    latest: &mut Latest,
    csv: &mut impl Write,
) {
    let bytes = zstd::stream::decode_all(File::open(path).expect(path)).unwrap();
    let mut rest = bytes.as_slice();
    let mut messages = Vec::new();
    let options = ReaderOptions {
        traversal_limit_in_words: None,
        nesting_limit: 64,
    };
    while let Ok(Some(message)) = capnp::serialize::try_read_message(&mut rest, options) {
        let time = message
            .get_root::<event::Reader<'_>>()
            .unwrap()
            .get_log_mono_time();
        messages.push((time, message));
    }
    messages.sort_by_key(|(time, _)| *time);
    // Segment time starts at the first carState, as in the incident reports.
    let start = messages
        .iter()
        .find(|(_, message)| {
            let ev = message.get_root::<event::Reader<'_>>().unwrap();
            matches!(ev.which(), Ok(event::CarState(_)))
        })
        .map_or(0, |(time, _)| *time);
    for (time, message) in &messages {
        let ev = message.get_root::<event::Reader<'_>>().unwrap();
        match ev.which() {
            Ok(event::CarState(Ok(car))) => {
                latest.speed = f64::from(car.get_v_ego());
                latest.pressed = car.get_steering_pressed();
                latest.angle = f64::from(car.get_steering_angle_deg());
            }
            Ok(event::LiveParameters(Ok(live))) => {
                latest.roll = f64::from(live.get_roll());
                latest.live_valid = ev.get_valid()
                    && live.get_valid()
                    && live.get_sensor_valid()
                    && live.get_posenet_valid();
            }
            Ok(event::LiveTorqueParameters(Ok(torque))) => {
                latest.offset = ev
                    .get_valid()
                    .then(|| f64::from(torque.get_lat_accel_offset_filtered()));
            }
            Ok(event::CarParams(Ok(car))) => {
                // LateralTorqueCustom=1 routes run LateralTorqueAccelFactor (2.5),
                // which the log does not carry; CarParams is only the fallback.
                if std::env::var_os("ROLL_FF_REPLAY_CAR_FACTOR").is_some() {
                    if let Ok(openpilot_cereal::car_capnp::car_params::lateral_tuning::Torque(
                        Ok(tune),
                    )) = car.get_lateral_tuning().which()
                    {
                        latest.factor = f64::from(tune.get_lat_accel_factor());
                    }
                }
            }
            Ok(event::ControlsState(Ok(controls))) => {
                let lateral_control_state::TorqueState(Ok(state)) =
                    controls.get_lateral_control_state().which().unwrap()
                else {
                    continue;
                };
                let active = state.get_active();
                let curvature = f64::from(controls.get_curvature());
                let desired = f64::from(controls.get_desired_curvature());
                let effective = roll_ff.update(Sample {
                    roll: latest.roll,
                    speed: latest.speed,
                    curvature: if active {
                        curvature.abs().max(desired.abs())
                    } else {
                        curvature
                    },
                    valid: latest.live_valid,
                    torque_offset: latest.offset,
                });
                writeln!(
                    csv,
                    "{segment},{:.2},{:.3},{:.5},{:.5},{:.5},{:.5},{:.4},{:.4},{},{},\
                     {:.4},{:.4},{:.4},{:.4},{:.4},{:.6},{:.6},{:.2},{:.4}",
                    (*time as f64 - start as f64) * 1e-9,
                    latest.speed,
                    latest.roll,
                    roll_ff.bias,
                    roll_ff.road,
                    effective,
                    9.81 * latest.roll / latest.factor,
                    9.81 * effective / latest.factor,
                    u8::from(active),
                    u8::from(latest.pressed),
                    state.get_f(),
                    state.get_p(),
                    state.get_i(),
                    state.get_output(),
                    state.get_desired_lateral_accel(),
                    curvature,
                    desired,
                    latest.angle,
                    latest.offset.unwrap_or(f64::NAN),
                )
                .unwrap();
            }
            _ => {}
        }
    }
}
