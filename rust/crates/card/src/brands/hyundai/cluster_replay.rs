//! Log replay of the cluster messages (ignored; driven by CLUSTER_REPLAY=<rlog.zst ...> and
//! CLUSTER_REPLAY_OUT=<tsv>). Feeds a drive's carState, carControl, modelV2, radarState, the
//! mapd/liveTracks/lane-marking streams and the camera's own 0x161/0x162/0x1e0/0x200 frames in log
//! order into the same draw_extended + canfd_cluster::messages that card runs, and counts per
//! signal how often the result equals what the drive actually sent. Inputs card keeps in its own
//! state (paddle, soft hold, trailer, blinker hold, lane warnings) are taken as off.

use std::collections::BTreeMap;
use std::io::Write;

use openpilot_cereal::{car_capnp::car_state, log_capnp::event};

use super::{
    bus::CanBus,
    canfd_cluster::{messages, ClusterInput, ClusterMessages, ClusterState},
    ccnc_display::CcncInput,
    cluster_hud::HudInput,
    controller_model::Model,
    flags,
    lead::LeadLateralFilter,
    wire::{CanWriter, Values},
};

const ADDRESSES: [(u32, &str); 4] = [
    (0x161, "ADRV_0x161"),
    (0x162, "CCNC_0x162"),
    (0x1e0, "LFAHDA_CLUSTER"),
    (0x200, "ADRV_0x200"),
];

fn decode(writer: &CanWriter, name: &str, data: &[u8]) -> Values {
    let message = writer.packer.dbc.message(name).unwrap();
    message
        .signals
        .iter()
        .filter_map(|s| {
            let raw = s.raw(data).ok()?;
            Some((s.name.as_str().into(), s.physical(&raw).ok()?))
        })
        .collect()
}

fn read_event(
    bytes: &[u8],
    options: capnp::message::ReaderOptions,
) -> capnp::message::Reader<capnp::serialize::BufferSegments<&[u8]>> {
    let mut slice = bytes;
    capnp::serialize::read_message_from_flat_slice(&mut slice, options).unwrap()
}

fn param(params: &BTreeMap<String, String>, key: &str) -> i32 {
    params
        .get(key)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(0)
}

#[test]
#[ignore]
fn cluster_replay() {
    let Ok(files) = std::env::var("CLUSTER_REPLAY") else {
        return;
    };
    let out_path = std::env::var("CLUSTER_REPLAY_OUT").unwrap();
    let mut writer = CanWriter::new(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let options = capnp::message::ReaderOptions {
        traversal_limit_in_words: None,
        nesting_limit: 128,
    };
    let mut cluster = ClusterState::default();
    let mut atc_turn = super::controller_hud::AtcTurn::default();
    let mut lateral = LeadLateralFilter::default();
    let mut params = BTreeMap::new();
    let mut candidate = String::new();
    let mut latest: BTreeMap<&'static str, Vec<u8>> = BTreeMap::new();
    let mut stock: BTreeMap<u32, Vec<u8>> = BTreeMap::new();
    let mut lane_marking = None;
    let mut frame: u32 = 0;
    let mut configured = false;
    // (address, signal) -> [equal, total, (logged, ours) -> count]
    let mut stats: BTreeMap<(u32, String), (u64, u64, BTreeMap<(i64, i64), u64>)> =
        BTreeMap::new();
    for path in files.split_whitespace() {
        let raw = zstd::decode_all(std::fs::File::open(path).unwrap()).unwrap();
        let mut rest = &raw[..];
        while !rest.is_empty() {
            let before = rest;
            let Ok(message) = capnp::serialize::read_message_from_flat_slice(&mut rest, options)
            else {
                break;
            };
            let bytes = before[..before.len() - rest.len()].to_vec();
            let Ok(root) = message.get_root::<event::Reader<'_>>() else {
                continue;
            };
            let mono = root.get_log_mono_time();
            match root.which() {
                Ok(event::Which::InitData(Ok(init))) => {
                    if let Ok(entries) = init.get_params().and_then(|p| p.get_entries()) {
                        for entry in entries {
                            if let (Ok(k), Ok(v)) = (entry.get_key(), entry.get_value()) {
                                params.insert(
                                    k.to_string().unwrap_or_default(),
                                    String::from_utf8_lossy(v).into_owned(),
                                );
                            }
                        }
                    }
                }
                Ok(event::Which::CarParams(Ok(cp))) => {
                    candidate = cp
                        .get_car_fingerprint()
                        .ok()
                        .and_then(|t| t.to_string().ok())
                        .unwrap_or_default();
                }
                Ok(event::Which::CarState(_)) => drop(latest.insert("carState", bytes)),
                Ok(event::Which::CarControl(_)) => drop(latest.insert("carControl", bytes)),
                Ok(event::Which::ModelV2(_)) => drop(latest.insert("modelV2", bytes)),
                Ok(event::Which::RadarState(_)) => drop(latest.insert("radarState", bytes)),
                Ok(event::Which::LiveTracks(_)) => drop(latest.insert("liveTracks", bytes)),
                Ok(event::Which::CustomReserved3(_)) => drop(latest.insert("map", bytes)),
                Ok(event::Which::CarrotMan(_)) => drop(latest.insert("carrotMan", bytes)),
                Ok(event::Which::LongitudinalPlan(_)) => drop(latest.insert("plan", bytes)),
                Ok(event::Which::CustomReservedRawData2(_)) => {
                    lane_marking = crate::lane_marking::LaneMarking::read(&bytes);
                }
                Ok(event::Which::Can(Ok(frames))) => {
                    for f in frames.iter() {
                        if f.get_src() == 2
                            && ADDRESSES.iter().any(|(a, _)| *a == f.get_address())
                        {
                            if let Ok(d) = f.get_dat() {
                                stock.insert(f.get_address(), d.to_vec());
                            }
                        }
                    }
                }
                Ok(event::Which::Sendcan(Ok(frames))) => {
                    let logged: BTreeMap<u32, Vec<u8>> = frames
                        .iter()
                        .filter(|f| f.get_src() == 0)
                        .filter_map(|f| Some((f.get_address(), f.get_dat().ok()?.to_vec())))
                        .collect();
                    if !logged.contains_key(&0x161) {
                        continue;
                    }
                    let (Some(cs_bytes), Some(cc_bytes)) =
                        (latest.get("carState"), latest.get("carControl"))
                    else {
                        continue;
                    };
                    if !configured {
                        cluster.extended = param(&params, "CcncExtendedDisplay") > 0;
                        cluster.configure_position(
                            param(&params, "CcncPosDisplayMode"),
                            cluster.extended,
                        );
                        configured = true;
                    }
                    frame += 5;
                    let (cs_msg, cc_msg) = (read_event(cs_bytes, options), read_event(cc_bytes, options));
                    let Ok(event::Which::CarState(Ok(cs))) =
                        cs_msg.get_root::<event::Reader<'_>>().unwrap().which()
                    else {
                        continue;
                    };
                    let Ok(event::Which::CarControl(Ok(cc))) =
                        cc_msg.get_root::<event::Reader<'_>>().unwrap().which()
                    else {
                        continue;
                    };
                    let model_msg = latest.get("modelV2").map(|b| read_event(b, options));
                    let model_reader = model_msg.as_ref().and_then(|m| {
                        match m.get_root::<event::Reader<'_>>().ok()?.which().ok()? {
                            event::Which::ModelV2(Ok(r)) => Some(r),
                            _ => None,
                        }
                    });
                    let model_stamp = model_msg.as_ref().map(|m| {
                        m.get_root::<event::Reader<'_>>()
                            .unwrap()
                            .get_log_mono_time()
                    });
                    let radar_msg = latest.get("radarState").map(|b| read_event(b, options));
                    let radar_reader = radar_msg.as_ref().and_then(|m| {
                        match m.get_root::<event::Reader<'_>>().ok()?.which().ok()? {
                            event::Which::RadarState(Ok(r)) => Some(r),
                            _ => None,
                        }
                    });
                    let model = Model::read(model_reader, radar_reader).unwrap();
                    let lateral_value = lateral.update(&model.leads, (&model.x, &model.y)).unwrap();
                    let plan_msg = latest.get("plan").map(|b| read_event(b, options));
                    let stop_plan = plan_msg.as_ref().is_some_and(|m| {
                        matches!(
                            m.get_root::<event::Reader<'_>>().unwrap().which(),
                            Ok(event::Which::LongitudinalPlan(Ok(p))) if matches!(p.get_x_state(), 3 | 5)
                        )
                    });
                    let man_msg = latest.get("carrotMan").map(|b| read_event(b, options));
                    let atc_type = man_msg
                        .as_ref()
                        .and_then(|m| {
                            let event = m.get_root::<event::Reader<'_>>().ok()?;
                            match event.which().ok()? {
                                event::Which::CarrotMan(Ok(man)) if event.get_valid() => {
                                    man.get_atc_type().ok()?.to_str().ok()
                                }
                                _ => None,
                            }
                        })
                        .unwrap_or_default();
                    let hud = cc.get_hud_control().unwrap();
                    let values: BTreeMap<u32, Values> = ADDRESSES
                        .iter()
                        .filter_map(|(a, n)| Some((*a, decode(&writer, n, stock.get(a)?))))
                        .collect();
                    let display = super::lead::nearest(&model.leads);
                    let traffic_background = param(&params, "CcncTrafficBackground") > 0;
                    let mut hud_input = HudInput {
                        frame,
                        dm_alert: hud.get_driver_monitoring_alert(),
                        enabled: cc.get_enabled(),
                        active: cc.get_lat_active(),
                        main_enabled: cs.get_cruise_state().unwrap().get_available(),
                        lat_enabled: cs.get_lat_enabled(),
                        steering_pressed: cs.get_steering_pressed(),
                        nav_active: hud.get_active_carrot() > 1,
                        navi_available: cs.get_vehicle_navi_available(),
                        hdp_use: param(&params, "HDPuse"),
                        set_speed: f64::from(hud.get_set_speed()) * 3.6,
                        cruise_cluster: f64::from(cs.get_v_cruise_cluster()),
                        stock_speed_limit: values.get(&0x162).and_then(|v| v.get("SPEEDLIMIT").copied()),
                        gap: f64::from(hud.get_lead_distance_bars()),
                        lead_visible: display.is_some(),
                        lead_distance: display.map_or(0., |l| l.d_rel.clamp(0.1, 204.5)),
                        paddle: false,
                        paddle_mode: param(&params, "PaddleMode"),
                        hda_mode: values
                            .get(&0x1e0)
                            .and_then(|v| v.get("HDA_CntrlModSta").copied())
                            .unwrap_or(0.),
                        steering_angle: f64::from(cs.get_steering_angle_deg()),
                        soft_hold: 0,
                        trailer: false,
                        reverse: cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Reverse),
                        lane_check: param(&params, "LaneLineCheck"),
                        lane_lines: [cs.get_left_lane_line(), cs.get_right_lane_line()],
                        lane_visible: [hud.get_left_lane_visible(), hud.get_right_lane_visible()],
                        lane_depart: [hud.get_left_lane_depart(), hud.get_right_lane_depart()],
                        change_available: model.change_available,
                        blindspot: [cs.get_left_blindspot(), cs.get_right_blindspot()],
                        blinker: [cs.get_left_blinker(), cs.get_right_blinker()],
                        desire: model.desire,
                        atc_turn: atc_turn.update(model.desire, atc_type),
                        standstill: cs.get_standstill(),
                        accel: f64::from(cs.get_a_ego()),
                        drive_mode: (cs.get_gear_shifter().ok() == Some(car_state::GearShifter::Drive))
                            .then_some(param(&params, "MyDrivingMode")),
                        stop_intent: traffic_background && stop_plan,
                        lane_marking: None,
                        lane_marking_now: 0,
                        model_lane_changing: false,
                        ccnc: CcncInput {
                            display: param(&params, "CcncClusterDisplay") > 0,
                            traffic_background,
                            desired_distance: f64::from(hud.get_desired_distance()),
                            alert_type: hud
                                .get_alert_type()
                                .ok()
                                .and_then(|t| t.to_str().ok())
                                .unwrap_or_default()
                                .to_owned(),
                            lat_hud: hud.get_lat_hud_state(),
                            lane_probs: model.lane_probs,
                            non_dbc_car: super::ccnc_display::non_dbc_car(&candidate),
                            lane_wip_car: super::ccnc_display::lane_wip_car(&candidate),
                        },
                    };
                    let template = values.get(&0x162).filter(|_| cluster.extended && values.contains_key(&0x161));
                    let map = cluster.select_map(mono, template.is_some(), latest.get("map").map(|b| &b[..]));
                    let (mut lanes, mut local_slots) = (None, None);
                    hud_input.lane_marking = lane_marking;
                    hud_input.lane_marking_now = mono;
                    if let Some(template) = template {
                        use openpilot_cereal::log_capnp::LaneChangeState;
                        hud_input.model_lane_changing = model_reader
                            .and_then(|m| m.get_meta().ok()?.get_lane_change_state().ok())
                            .is_some_and(|s| s != LaneChangeState::Off);
                        let car = ::ccnc_map::input::map_events::CarState {
                            speed: f64::from(cs.get_v_ego()),
                            accel: f64::from(cs.get_a_ego()),
                            reverse: hud_input.reverse,
                            blinker: cs.get_left_blinker() || cs.get_right_blinker(),
                            blinkers: [cs.get_left_blinker(), cs.get_right_blinker()],
                            steering_pressed: cs.get_steering_pressed(),
                            blind: [cs.get_left_blindspot(), cs.get_right_blindspot()],
                            can_valid: cs.get_can_valid(),
                            standstill: cs.get_standstill(),
                        };
                        (lanes, local_slots) = cluster.draw_extended(
                            ::ccnc_map::mode0::Input {
                                now: mono,
                                car,
                                tracks: latest.get("liveTracks").map(|b| &b[..]),
                                motion: Default::default(),
                            },
                            model_stamp.zip(model_reader),
                            template,
                            map,
                            &hud_input,
                        );
                    }
                    let input = ClusterInput {
                        bus: CanBus::with_offset(0, false, 1),
                        flags: flags::CANFD | flags::CAMERA_SCC,
                        hud: hud_input,
                        main_mode: values.get(&0x161).is_some(),
                        acc_mode: 0.,
                        speed: f64::from(cs.get_v_ego()),
                        stopping: false,
                        interlock: false,
                        button_name: "CRUISE_BUTTONS",
                        lane_changing: 0,
                        corner_radar: 0,
                        debug: 0,
                        leads: &model.leads,
                        path: (&model.x, &model.y),
                        hud_lateral: Some(lateral_value),
                        lane_warnings: [false; 2],
                        scc_main_ready: false,
                        set_kph: f64::from(cs.get_v_cruise_cluster()),
                        v_ego_cluster: f64::from(cs.get_v_ego_cluster()),
                        metric: true,
                        map,
                        local_slots,
                        lanes,
                    };
                    let source = ClusterMessages {
                        adrv161: values.get(&0x161),
                        ccnc162: values.get(&0x162),
                        lfahda: values.get(&0x1e0),
                        adrv200: values.get(&0x200),
                        ..Default::default()
                    };
                    let ours = messages(&mut writer, &mut cluster, &input, &source).unwrap();
                    for f in &ours {
                        let Some((_, name)) = ADDRESSES.iter().find(|(a, _)| *a == f.address) else {
                            continue;
                        };
                        let Some(sent) = logged.get(&f.address) else {
                            continue;
                        };
                        let message = writer.packer.dbc.message(name).unwrap();
                        for s in &message.signals {
                            if matches!(s.name.as_str(), "CHECKSUM" | "COUNTER") {
                                continue;
                            }
                            let a: i64 = s.raw(sent).unwrap().try_into().unwrap_or(i64::MIN);
                            let b: i64 = s.raw(&f.data).unwrap().try_into().unwrap_or(i64::MIN);
                            let e = stats.entry((f.address, s.name.clone())).or_default();
                            e.1 += 1;
                            if a == b {
                                e.0 += 1;
                            } else {
                                *e.2.entry((a, b)).or_default() += 1;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let mut out = std::io::BufWriter::new(std::fs::File::create(out_path).unwrap());
    writeln!(out, "address\tsignal\tequal\ttotal\ttop_mismatch(logged>ours:n)").unwrap();
    for ((address, signal), (equal, total, mismatch)) in &stats {
        let mut top: Vec<_> = mismatch.iter().collect();
        top.sort_by(|a, b| b.1.cmp(a.1));
        let top: Vec<String> = top
            .iter()
            .take(5)
            .map(|((a, b), n)| format!("{a}>{b}:{n}"))
            .collect();
        writeln!(out, "{address:#x}\t{signal}\t{equal}\t{total}\t{}", top.join(" ")).unwrap();
    }
}
