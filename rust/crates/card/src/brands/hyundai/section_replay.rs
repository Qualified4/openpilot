//! Log replay of the stock-navigation section cap (ignored; driven by
//! SECTION_REPLAY=<rlog.zst ...>, SECTION_REPLAY_OUT=<tsv> and
//! SECTION_REPLAY_PARAMS=<params dir>). Feeds a drive's PT CAN frames and the
//! logged carState inputs (vEgo, gear, cruise) through the same
//! state_navigation::update that card runs, every card cycle, and writes the
//! section outputs next to the logged ones at 20 Hz. The params directory
//! receives the drive's initData params for the carrot-man replay.

use std::io::Write;

use openpilot_can::{Frame, Packet};
use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
use openpilot_params::Params;

use super::{
    bus::CanBus,
    config::CarConfig,
    flags,
    parser_inputs::Channel,
    state::{CanSetup, State},
};

const NAVIGATION: [(&str, &str); 4] = [
    ("HDA_INFO_4A3", "hda_info_4a3"),
    ("NEW_MSG_4B4", "navi_position_4b4"),
    ("NEW_MSG_4B9", "navi_segment_4b9"),
    ("NEW_MSG_4BE", "navi_profile_4be"),
];

struct Logged {
    v_ego: f32,
    v_clu_ratio: f32,
    v_cruise: f32,
    engaged: bool,
    gas: bool,
    reverse: bool,
    cap: f64,
}

fn state(params_dir: &str) -> State {
    let dbc = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
    let config = CarConfig {
        candidate: "HYUNDAI_SONATA_2024".into(),
        flags: flags::CAMERA_SCC | flags::CANFD,
        ext_flags: 0,
        bsm: true,
        longitudinal: true,
        pcm: false,
        wheel_speed_factor: 1.,
        wheelbase: 2.84,
        steer_ratio: 13.27,
        bus: CanBus::with_offset(0, false, 1),
    };
    let reopened = Params::open(std::path::Path::new(params_dir), "d").unwrap();
    let mut s = State::new(
        config,
        reopened,
        CanSetup {
            path: &dbc,
            fingerprints: &[],
            now_ns: 0,
        },
    )
    .unwrap();
    s.metric = true;
    for (name, key) in NAVIGATION {
        if !s
            .inputs
            .pt
            .states
            .contains_key(&s.inputs.pt.dbc.names[name])
        {
            s.inputs.pt.add(name, Some(f64::NAN), false, 0).unwrap();
        }
        assert!(s
            .inputs
            .capture((Channel::Pt, name, key), false, 0)
            .unwrap());
    }
    s
}

#[test]
#[ignore]
fn section_replay() {
    let Ok(files) = std::env::var("SECTION_REPLAY") else {
        return;
    };
    let out_path = std::env::var("SECTION_REPLAY_OUT").unwrap();
    let params_dir = std::env::var("SECTION_REPLAY_PARAMS").unwrap();
    std::fs::create_dir_all(&params_dir).unwrap();
    let params = Params::open(std::path::Path::new(&params_dir), "d").unwrap();
    let mut out = std::io::BufWriter::new(std::fs::File::create(out_path).unwrap());
    writeln!(
        out,
        "mono\tseg\tv_ego\tv_clu_ratio\tv_cruise\tgas\tspeed_limit\tsld\tnavi_active\tnavi_speed\tsection_active\tcap\tlogged_cap\texclude1m\tschool\tpoints\traise_block\trestored\troute_state\troute_path"
    )
    .unwrap();
    let options = capnp::message::ReaderOptions {
        traversal_limit_in_words: None,
        nesting_limit: 128,
    };
    let mut s: Option<State> = None;
    let mut logged: Option<Logged> = None;
    let mut source_bus: Option<u8> = None;
    let mut cycle = 0u64;
    for path in files.split_whitespace() {
        let seg = path
            .rsplit("--")
            .nth(1)
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(0);
        let raw = zstd::decode_all(std::fs::File::open(path).unwrap()).unwrap();
        let mut rest = &raw[..];
        while !rest.is_empty() {
            let Ok(message) = capnp::serialize::read_message_from_flat_slice(&mut rest, options)
            else {
                break;
            };
            let Ok(root) = message.get_root::<event::Reader<'_>>() else {
                continue;
            };
            let mono = root.get_log_mono_time();
            match root.which() {
                Ok(event::Which::InitData(Ok(init))) if s.is_none() => {
                    if let Ok(entries) = init.get_params().and_then(|p| p.get_entries()) {
                        for entry in entries {
                            if let (Ok(k), Ok(v)) = (entry.get_key(), entry.get_value()) {
                                let _ = params.put(k.to_str().unwrap_or_default(), v);
                            }
                        }
                    }
                    s = Some(state(&params_dir));
                }
                Ok(event::Which::CarState(Ok(c))) => {
                    logged = Some(Logged {
                        v_ego: c.get_v_ego(),
                        v_clu_ratio: c.get_v_clu_ratio(),
                        v_cruise: c.get_v_cruise(),
                        engaged: c
                            .get_cruise_state()
                            .map(|v| v.get_enabled())
                            .unwrap_or(false),
                        gas: c.get_gas_pressed(),
                        reverse: c.get_gear_shifter() == Ok(car_state::GearShifter::Reverse),
                        cap: c.get_vehicle_navi_section_cap(),
                    });
                }
                Ok(event::Which::Can(Ok(frames))) => {
                    let (Some(s), Some(l)) = (s.as_mut(), logged.as_ref()) else {
                        continue;
                    };
                    if source_bus.is_none() {
                        source_bus = frames
                            .iter()
                            .find(|f| f.get_address() == 0x4b4 && f.get_src() < 64)
                            .map(|f| f.get_src());
                    }
                    let Some(src) = source_bus else {
                        continue;
                    };
                    let bus = s.inputs.pt.bus;
                    let pt: Vec<Frame> = frames
                        .iter()
                        .filter(|f| f.get_src() == src)
                        .filter_map(|f| {
                            Some(Frame {
                                address: f.get_address(),
                                bus,
                                data: f.get_dat().ok()?.to_vec(),
                            })
                        })
                        .collect();
                    s.inputs
                        .pt
                        .update(&[Packet {
                            mono_time: mono,
                            frames: pt,
                        }])
                        .unwrap();
                    let hda = s.inputs.captured("hda_info_4a3").unwrap();
                    let (limit, camera) = hda.as_ref().map_or((0., false), |d| {
                        let limit = d.get("SPEED_LIMIT").copied().unwrap_or(0.);
                        (
                            if limit < 255. { limit } else { 0. },
                            d.get("MapSource").copied().unwrap_or(0.).trunc() == 2.,
                        )
                    });
                    s.speedcam_engaged = l.engaged;
                    s.speedcam_v_cruise = f64::from(l.v_cruise);
                    let mut msg = capnp::message::Builder::new_default();
                    let mut car = msg.init_root::<car_state::Builder<'_>>();
                    car.set_speed_limit(limit as f32);
                    car.set_v_ego(l.v_ego);
                    car.set_v_clu_ratio(l.v_clu_ratio);
                    car.set_gas_pressed(l.gas);
                    car.set_gear_shifter(if l.reverse {
                        car_state::GearShifter::Reverse
                    } else {
                        car_state::GearShifter::Drive
                    });
                    super::state_navigation::update(s, car.reborrow(), camera, true, false)
                        .unwrap();
                    let restored = std::mem::take(&mut s.inputs.diagnostics.logs)
                        .iter()
                        .any(|l| l.message.starts_with("hyundai_section reroute=restored"));
                    let block = s.navigation.raise_block.unwrap_or("-");
                    cycle += 1;
                    if !cycle.is_multiple_of(5) && !restored {
                        continue;
                    }
                    let r = car.into_reader();
                    let points = r
                        .get_vehicle_navi_camera_points()
                        .unwrap()
                        .iter()
                        .map(|p| format!("{}:{}", p.get_speed_limit(), p.get_distance()))
                        .collect::<Vec<_>>()
                        .join(";");
                    writeln!(
                        out,
                        "{mono}\t{seg}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{points}\t{block}\t{restored}\t{}\t{:?}",
                        l.v_ego,
                        l.v_clu_ratio,
                        l.v_cruise,
                        u8::from(l.gas),
                        r.get_speed_limit(),
                        r.get_speed_limit_distance(),
                        u8::from(r.get_vehicle_navi_active()),
                        r.get_vehicle_navi_speed(),
                        u8::from(r.get_vehicle_navi_section_active()),
                        r.get_vehicle_navi_section_cap(),
                        l.cap,
                        u8::from(r.get_vehicle_navi_exclude_virtual1m()),
                        u8::from(r.get_school_zone_active()),
                        s.navigation.route_state,
                        s.navigation.route_path,
                    )
                    .unwrap();
                }
                _ => {}
            }
        }
    }
}
