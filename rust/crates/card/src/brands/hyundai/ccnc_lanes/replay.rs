//! Log replay of the 0x161 lane positions (ignored; driven by CCNC_LANE_REPLAY=<rlog.zst ...> and
//! CCNC_LANE_REPLAY_OUT=<csv>). Feeds carState, modelV2 and the mapd output in log order and calls
//! the same MapLink, model reader and LanePanel that card runs at every 0x161 send.

use std::io::Write;

use ccnc_map::{cmap, input::map_events::CarState};
use openpilot_cereal::log_capnp::event;

use super::super::ccnc_map::{update_model, MapLink};
use super::LanePanel;

fn field(dat: &[u8], start: usize, len: usize) -> u64 {
    let mut raw = [0u8; 16];
    let n = dat.len().min(16);
    raw[..n].copy_from_slice(&dat[..n]);
    ((u128::from_le_bytes(raw) >> start) as u64) & ((1 << len) - 1)
}

#[test]
#[ignore]
fn ccnc_lane_replay() {
    let Ok(files) = std::env::var("CCNC_LANE_REPLAY") else {
        return;
    };
    let out = std::env::var("CCNC_LANE_REPLAY_OUT").unwrap();
    let mut out = std::io::BufWriter::new(std::fs::File::create(out).unwrap());
    writeln!(
        out,
        "t,left,right,crossed,spine,u,w,status,lb,rb,v,lc_dir,logged_left,logged_right,ly,ry,lp,rp"
    )
    .unwrap();
    let mut panel = LanePanel::default();
    let mut link = MapLink::default();
    let mut lane_model = None;
    let mut car = CarState::default();
    let mut steering = 0.;
    let mut model: Option<(u64, Vec<u8>)> = None;
    let mut map: Option<Vec<u8>> = None;
    let options = capnp::message::ReaderOptions {
        traversal_limit_in_words: None,
        nesting_limit: 128,
    };
    for path in files.split_whitespace() {
        let raw = zstd::decode_all(std::fs::File::open(path).unwrap()).unwrap();
        let mut rest = &raw[..];
        while !rest.is_empty() {
            let before = rest;
            let Ok(message) = capnp::serialize::read_message_from_flat_slice(&mut rest, options)
            else {
                break;
            };
            let bytes = &before[..before.len() - rest.len()];
            let Ok(root) = message.get_root::<event::Reader<'_>>() else {
                continue;
            };
            let mono = root.get_log_mono_time();
            match root.which() {
                Ok(event::Which::CarState(Ok(cs))) => {
                    car = CarState {
                        speed: f64::from(cs.get_v_ego()),
                        accel: f64::from(cs.get_a_ego()),
                        reverse: cs.get_gear_shifter().ok()
                            == Some(openpilot_cereal::car_capnp::car_state::GearShifter::Reverse),
                        blinker: cs.get_left_blinker() || cs.get_right_blinker(),
                        blinkers: [cs.get_left_blinker(), cs.get_right_blinker()],
                        steering_pressed: cs.get_steering_pressed(),
                        blind: [cs.get_left_blindspot(), cs.get_right_blindspot()],
                        can_valid: cs.get_can_valid(),
                        standstill: cs.get_standstill(),
                    };
                    steering = f64::from(cs.get_steering_angle_deg());
                }
                Ok(event::Which::ModelV2(Ok(_))) => model = Some((mono, bytes.to_vec())),
                Ok(event::Which::CustomReserved3(_)) => map = Some(bytes.to_vec()),
                Ok(event::Which::Sendcan(Ok(frames))) => {
                    let Some(logged) = frames
                        .iter()
                        .find(|f| f.get_address() == 0x161)
                        .and_then(|f| f.get_dat().ok().map(|d| d.to_vec()))
                    else {
                        continue;
                    };
                    let selected = link.select(mono, map.as_deref());
                    let parsed = model.as_ref().map(|(stamp, bytes)| {
                        let mut slice = &bytes[..];
                        (
                            *stamp,
                            capnp::serialize::read_message_from_flat_slice(&mut slice, options)
                                .unwrap(),
                        )
                    });
                    let reader = parsed.as_ref().and_then(|(stamp, msg)| {
                        let root = msg.get_root::<event::Reader<'_>>().ok()?;
                        match root.which().ok()? {
                            event::Which::ModelV2(Ok(m)) => Some((*stamp, m)),
                            _ => None,
                        }
                    });
                    update_model(&mut lane_model, mono, reader);
                    let lanes =
                        panel.update(mono, lane_model.as_ref(), car, steering, selected.as_ref());
                    let q = |i: usize| {
                        lanes
                            .positions
                            .map_or(-1., |p| (p[i].clamp(0., 3.) * 10.).round_ties_even())
                    };
                    let line = |i: usize| {
                        lane_model.as_ref().map_or((f64::NAN, f64::NAN), |m| {
                            let g = &m.geometry;
                            (
                                g.lines
                                    .get(i)
                                    .and_then(|l| l.1.first().copied())
                                    .unwrap_or(f64::NAN),
                                g.probs.get(i).copied().unwrap_or(f64::NAN),
                            )
                        })
                    };
                    let (u, w, status) = selected.map_or((f64::NAN, f64::NAN, 0), |m| {
                        (
                            f64::from(m.ego_lane_coord),
                            f64::from(m.lane_width),
                            m.status,
                        )
                    });
                    writeln!(
                        out,
                        "{:.3},{},{},{},{},{:.4},{:.3},{},{},{},{:.2},{},{},{},{:.3},{:.3},{:.2},{:.2}",
                        mono as f64 * 1e-9,
                        q(0),
                        q(1),
                        u8::from(lanes.crossed),
                        u8::from(status & cmap::STATUS_SPINE_LOCKED != 0),
                        u,
                        w,
                        status,
                        u8::from(car.blinkers[0]),
                        u8::from(car.blinkers[1]),
                        car.speed,
                        lane_model
                            .as_ref()
                            .and_then(|m| m.lane_change_direction)
                            .map_or(-1, |d| d as i32),
                        field(&logged, 84, 6),
                        field(&logged, 94, 6),
                        line(1).0,
                        line(2).0,
                        line(1).1,
                        line(2).1,
                    )
                    .unwrap();
                }
                _ => {}
            }
        }
    }
}
