use super::*;
use crate::brands::hyundai::{
    bus::CanBus,
    canfd_cluster::{messages, ClusterInput, ClusterMessages, ClusterState},
    cluster_hud::HudInput,
    flags,
    wire::CanWriter,
};
use ccnc_map::cmap::{STATUS_BSD_LEFT, STATUS_BSD_RIGHT};
use std::path::Path;

const TICK: u64 = 50_000_000;

fn sample(stamp: u64, generation: u32) -> MapOut {
    let slots = std::array::from_fn(|i| {
        Some(Slot {
            vid: i as u32 + 1,
            distance: if i < 3 {
                20. + i as f32 * 5.
            } else {
                -(i as f32 * 5.)
            },
            lateral: [0., 3., -3., 3.5, -3.5][i],
            detect: 2,
            lane_coord_rel: 0.,
            v_rel: 0.,
            kind: if i == 1 { KIND_TRUCK } else { 0 },
            kind_confirmed: i == 1,
            kind_wanted: false,
            vision: 0,
        })
    });
    MapOut {
        radar_log_mono_time: stamp,
        generation,
        status: 0,
        ego_lane_coord: 0.5,
        lane_width: 0.,
        slots,
        valid: true,
    }
}

#[test]
fn rear_slot_shows_new_owners_at_their_own_range_without_blank_frames() {
    let mut map = sample(0, 1);
    let mut link = MapLink::default();
    let mut tick = |vid, target, code| {
        map.slots[3].as_mut().unwrap().vid = vid;
        link.rear_display(&map, 0, target, code)
    };
    assert_eq!(tick(0, 8., 4), (8., 4));
    // A new owner, near or far, is drawn at its own range on its first frame.
    assert_eq!(tick(1, 0., 4), (0., 4));
    assert_eq!(tick(2, 2., 4), (2., 4));
    assert_eq!(tick(4, 12., 4), (12., 4));
    // The same owner is still smoothed.
    assert_eq!(tick(4, 2., 4), (11.2, 4));
    assert_eq!(tick(5, 1.6, 4), (1.6, 4));
    assert_eq!(tick(0, 0., 0), (0., 0));
    assert_eq!(tick(6, 0., 4), (0., 4));
}

#[test]
fn invalid_or_missing_map_holds_250_ms_and_recovers_after_two_seconds() {
    let mut link = MapLink::default();
    let start = 3_000_000_000;
    let map = sample(start, 1);
    let valid = cmap::encode(&map);
    assert_eq!(link.select(start, Some(&valid)), Some(map));
    assert_eq!(link.select(start + STALE_NS, Some(&[1, 2, 3])), Some(map));
    assert_eq!(link.select(start + STALE_NS + 1, None), None);

    let recovery = start + STALE_NS + TICK;
    for i in 0..=RECOVERY_NS / TICK {
        let stamp = recovery + i * TICK;
        let updated = sample(stamp, 2);
        let bytes = cmap::encode(&updated);
        assert_eq!(
            link.select(stamp, Some(&bytes)),
            (i == RECOVERY_NS / TICK).then_some(updated),
        );
    }

    let stamp = recovery + RECOVERY_NS + TICK;
    let replacement = MapOut {
        slots: [None; 5],
        ..sample(stamp, 3)
    };
    assert_eq!(
        link.select(stamp, Some(&cmap::encode(&replacement))),
        Some(replacement)
    );
    let future = cmap::encode(&sample(stamp + TICK, 3));
    assert_eq!(link.select(stamp + 1, Some(&future)), Some(replacement));
}

#[test]
fn position_mode_and_camera_gate_own_the_map_latch() {
    use mode0::PositionMode::{Precise, A, B};

    let mut cluster = ClusterState::default();
    let start = 3_000_000_000;
    let bytes = cmap::encode(&sample(start, 1));
    for (param, enabled, local) in [
        (0, false, Precise),
        (2, true, B),
        (1, false, A),
        (12, true, Precise),
    ] {
        cluster.configure_position(param, enabled);
        assert_eq!(cluster.local_mode(), local);
        assert_eq!(cluster.select_map(start, true, Some(&bytes)), None);
    }
    let mut default_mode = ClusterState::default();
    default_mode.configure_position(0, true);
    assert_eq!(default_mode.local_mode(), Precise);
    assert!(default_mode.select_map(start, true, Some(&bytes)).is_some());

    cluster.configure_position(1, true);
    assert_eq!(cluster.local_mode(), Precise);
    assert_eq!(cluster.select_map(start, false, Some(&bytes)), None);
    assert!(cluster.select_map(start, true, Some(&bytes)).is_some());
    assert!(cluster.select_map(start + STALE_NS, true, None).is_some());
    assert!(cluster
        .select_map(start + STALE_NS + 1, true, None)
        .is_none());

    let retry = start + STALE_NS + TICK;
    for i in 0..=2 * (RECOVERY_NS / TICK) {
        let now = retry + i * TICK;
        let generation = if i < 20 { 2 } else { 3 };
        let map = sample(now, generation);
        let chosen = cluster.select_map(now, true, Some(&cmap::encode(&map)));
        assert_eq!(chosen, (i >= 20 + RECOVERY_NS / TICK).then_some(map));
    }
    cluster.configure_position(1, false);
    assert!(cluster
        .select_map(retry + 5_000_000_000, true, None)
        .is_none());
    assert_eq!(cluster.local_mode(), A);
    cluster.configure_position(1, true);
    // A new clock/session cannot inherit the previous latch's hold or timer.
    assert!(cluster.select_map(start, true, Some(&bytes)).is_some());
    assert!(cluster
        .select_map(start + TICK, false, Some(&bytes))
        .is_none());
    let now = start + 2 * TICK;
    let other = cmap::encode(&sample(now, 9));
    assert_eq!(
        cluster.select_map(now, true, Some(&other)),
        cmap::decode(&other)
    );
}

#[test]
fn ccnc_sources_keep_the_latest_eligible_model_and_clear_missing_input() {
    let message = capnp::message::Builder::new_default();
    let reader = message
        .get_root_as_reader::<model_data_v2::Reader<'_>>()
        .unwrap();
    let start = 3_000_000_000;
    let mut model = None;
    update_model(&mut model, start, Some((start + 1, reader)));
    assert!(model.is_none());
    update_model(&mut model, start, Some((start, reader)));
    update_model(&mut model, start + TICK, Some((start + TICK + 1, reader)));
    assert_eq!(model.as_ref().unwrap().stamp, start);
    update_model(
        &mut model,
        start + TICK + 1,
        Some((start + TICK + 1, reader)),
    );
    assert_eq!(model.as_ref().unwrap().stamp, start + TICK + 1);
    update_model(&mut model, start + 2 * TICK, None);
    assert!(model.is_none());
    update_model(&mut model, start + STALE_NS + 1, Some((start, reader)));
    assert!(model.is_none());
}

fn signals(writer: &CanWriter, name: &str) -> Values {
    writer
        .packer
        .dbc
        .message(name)
        .unwrap()
        .signals
        .iter()
        .map(|signal| (signal.name.as_str().into(), 0.))
        .collect()
}

#[test]
fn all_map_slots_are_packed_inside_only_the_ccnc_display_allowlist() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let mut lanes = signals(&writer, "ADRV_0x161");
    lanes.insert("COUNTER".into(), 19.);
    let mut slots = signals(&writer, "CCNC_0x162");
    slots.insert("COUNTER".into(), 27.);
    let source = ClusterMessages {
        adrv161: Some(&lanes),
        ccnc162: Some(&slots),
        ..Default::default()
    };
    let mut input = cluster_input();
    let baseline = messages(&mut writer, &mut ClusterState::default(), &input, &source).unwrap();

    let mut map = sample(1, 1);
    for (slot, kind, detect) in [
        (0, KIND_PEDESTRIAN, 2),
        (2, KIND_MOTORCYCLE, 1),
        (3, KIND_MOTORCYCLE, 2),
        (4, KIND_PEDESTRIAN, 1),
    ] {
        let slot = map.slots[slot].as_mut().unwrap();
        slot.kind = kind;
        slot.kind_confirmed = true;
        slot.detect = detect;
    }
    input.map = Some(map);
    let mut map_writer = CanWriter::from_dbc(std::sync::Arc::clone(&writer.packer.dbc));
    let with_map = messages(
        &mut map_writer,
        &mut ClusterState::default(),
        &input,
        &source,
    )
    .unwrap();
    assert_eq!(baseline.len(), 2);
    assert_eq!(with_map.len(), baseline.len());
    for (off, on) in baseline.iter().zip(&with_map) {
        assert_eq!((on.address, on.bus), (off.address, off.bus));
        if on.address != 0x162 {
            assert_eq!(on.data, off.data);
            continue;
        }
        let definition = writer.packer.dbc.message("CCNC_0x162").unwrap();
        let mut expected = Values::default();
        apply(&mut expected, &input.map.unwrap(), &mut MapLink::default());
        for signal in &definition.signals {
            let old = signal.raw(&off.data).unwrap();
            let new = signal.raw(&on.data).unwrap();
            if let Some(&value) = expected.get(signal.name.as_str()) {
                let displayed = signal.physical(&new).unwrap();
                assert!((displayed - value).abs() < 0.051, "{}", signal.name);
            } else if signal.name != "CHECKSUM" {
                assert_eq!(new, old, "{}", signal.name);
            }
        }
        for [_, _, detect] in SLOT_FIELDS {
            assert!(expected[detect] >= 4.);
        }
        assert_eq!(expected["LF_DETECT"], 6.);
        assert_eq!(expected["FF_DETECT"], 8.);
        assert_eq!(expected["RF_DETECT"], 11.);
        assert_eq!(expected["LR_DETECT"], 12.);
        assert_eq!(expected["RR_DETECT"], 7.);
    }

    // The same selection/packer path must clear all previous slot fields.
    input.map = Some(MapOut {
        slots: [None; 5],
        ..sample(2, 2)
    });
    let mut empty_writer = CanWriter::from_dbc(std::sync::Arc::clone(&writer.packer.dbc));
    let empty = messages(
        &mut empty_writer,
        &mut ClusterState::default(),
        &input,
        &source,
    )
    .unwrap();
    let empty = &empty[1];
    let definition = writer.packer.dbc.message("CCNC_0x162").unwrap();
    for name in SLOT_FIELDS.into_iter().flatten() {
        let signal = definition
            .signals
            .iter()
            .find(|signal| signal.name == name)
            .unwrap();
        assert_eq!(
            signal.physical(&signal.raw(&empty.data).unwrap()).unwrap(),
            0.
        );
    }
}

#[test]
fn rear_handover_shows_every_new_owner_without_blank_frames() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let dbc = writer.packer.dbc.clone();
    let slots = signals(&writer, "CCNC_0x162");
    let hud = signals(&writer, "ADRV_0x161");
    let source = ClusterMessages {
        ccnc162: Some(&slots),
        adrv161: Some(&hud),
        ..Default::default()
    };
    for side in 0..2 {
        let index = side + 3;
        for animated in [false, true] {
            // Map longitudinal coordinates are scaled by -0.8 on rear slots.
            for (old_vid, old_x, old_dm, new_vid, new_x, new_dm) in [
                (0, -19.875, 159, 2329, 0., 0),
                (100, -15., 120, 200, -2., 16),
                (100, -10., 80, 200, 0., 0),
            ] {
                let mut state = ClusterState::default();
                let mut map = sample(1, 1);
                map.status = STATUS_BSD_LEFT | STATUS_BSD_RIGHT;
                if animated {
                    map.status |= STATUS_REAR_ANIMATED[side];
                }
                let mut input = cluster_input();
                input.hud.active = true;
                input.hud.blindspot = [true; 2];
                for frame in 0..=30 {
                    input.hud.frame = frame;
                    let slot = map.slots[index].as_mut().unwrap();
                    (slot.vid, slot.distance, slot.detect) = match frame {
                        0 => (old_vid, old_x, 2),
                        1..=15 => (new_vid, new_x, 2),
                        16..=20 => (0, 0., 0),
                        21..=25 => (300, 0., 2),
                        _ => (300, -10., 2),
                    };
                    input.map = Some(map);
                    let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
                    if frame % 5 != 0 {
                        assert!(frames.is_empty());
                        continue;
                    }
                    let [hud, display] = frames.as_slice() else {
                        panic!("expected HUD and map");
                    };
                    assert_eq!((hud.address, display.address), (0x161, 0x162));
                    let raw = |msg, data: &[u8], field| {
                        dbc.message(msg)
                            .unwrap()
                            .signals
                            .iter()
                            .find(|s| s.name == field)
                            .unwrap()
                            .raw(data)
                            .unwrap()
                    };
                    for field in ["LCA_LEFT_ICON", "LCA_RIGHT_ICON"] {
                        assert_eq!(raw("ADRV_0x161", &hud.data, field), 1.into());
                    }
                    for (i, [dist, lat, detect]) in SLOT_FIELDS.into_iter().enumerate() {
                        let (dm, code) = if i == index {
                            match frame {
                                0 => (old_dm, 4),
                                // A new owner replaces the old icon on the next frame: no gap.
                                5 | 10 | 15 => (new_dm, 4),
                                20 => (0, 0),
                                25 => (0, 4), // Empty slot: show the new owner immediately.
                                30 => (8, 4), // Same owner: limit the change to 0.8 m.
                                _ => unreachable!(),
                            }
                        } else {
                            ([160, 200, 240, 120, 160][i], [4, 6, 4, 4, 4][i])
                        };
                        for (field, expected) in
                            [(dist, dm), (detect, code), (lat, [0, 30, 30, 35, 35][i])]
                        {
                            assert_eq!(
                                raw("CCNC_0x162", &display.data, field),
                                expected.into(),
                                "side={side} frame={frame} field={field}"
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn map_saturates_ff_on_the_wire_and_keeps_an_empty_rear_slot_empty_under_bsd() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let template = signals(&writer, "CCNC_0x162");
    let source = ClusterMessages {
        ccnc162: Some(&template),
        ..Default::default()
    };
    let dbc = writer.packer.dbc.clone();
    let definition = dbc.message("CCNC_0x162").unwrap();
    let mut state = ClusterState::default();
    let mut input = cluster_input();
    for (lateral, raw_ff) in [(-6.4, 63), (6.51, 64), (9.85, 64)] {
        let mut map = sample(1, 1);
        map.status = STATUS_BSD_LEFT | STATUS_BSD_RIGHT;
        map.slots[0].as_mut().unwrap().lateral = lateral;
        map.slots[3] = None;
        input.map = Some(map);
        let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
        let [frame] = frames.as_slice() else {
            panic!("expected one packed CCNC frame");
        };
        assert_eq!(frame.address, 0x162);
        let field = |name| definition.signals.iter().find(|s| s.name == name).unwrap();
        let raw = |name| field(name).raw(&frame.data).unwrap();
        assert_eq!(raw("FF_LATERAL"), raw_ff.into());
        let physical = |name| field(name).physical(&raw(name)).unwrap();
        // The map draws a pure warning itself; a rear slot it left empty stays empty.
        assert_eq!(physical("LR_DETECT_DISTANCE"), 0.);
        assert_eq!(physical("LR_DETECT_LATERAL"), 0.);
        assert_eq!(physical("LR_DETECT"), 0.);
        assert_eq!(physical("RR_DETECT_DISTANCE"), 16.);
        assert_eq!(physical("RR_DETECT_LATERAL"), 3.5);
        assert_eq!(physical("RR_DETECT"), 4.);
    }
}

#[test]
fn mode0_missing_tracks_clears_front_detection_and_packs_bsd() {
    use ccnc_map::input::map_events::CarState;
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let lanes = signals(&writer, "ADRV_0x161");
    let mut original = signals(&writer, "CCNC_0x162");
    original.insert("LF_DETECT".into(), 4.);
    original.insert("LF_DETECT_DISTANCE".into(), 10.);
    original.insert("RR_DETECT".into(), 1.);
    original.insert("RR_DETECT_DISTANCE".into(), 12.);
    original.insert("COUNTER".into(), 33.);
    let source = ClusterMessages {
        adrv161: Some(&lanes),
        ccnc162: Some(&original),
        ..Default::default()
    };
    let mut input = cluster_input();
    let baseline = messages(&mut writer, &mut ClusterState::default(), &input, &source).unwrap();
    let mut mode = mode0::LocalDisplay::default();
    input.local_slots = Some(draw_local(
        &mut mode,
        mode0::PositionMode::Precise,
        mode0::Input {
            now: 1_000_000_000,
            car: CarState {
                blind: [true, false],
                can_valid: true,
                ..Default::default()
            },
            tracks: Some(b"broken"),
            motion: Default::default(),
        },
        None,
        [1.5; 2],
        &original,
    ));
    let mut mode_writer = CanWriter::from_dbc(std::sync::Arc::clone(&writer.packer.dbc));
    let actual = messages(
        &mut mode_writer,
        &mut ClusterState::default(),
        &input,
        &source,
    )
    .unwrap();
    assert_eq!(actual[0].data, baseline[0].data);
    let definition = writer.packer.dbc.message("CCNC_0x162").unwrap();
    for signal in &definition.signals {
        let raw = signal.raw(&actual[1].data).unwrap();
        let expected = match signal.name.as_str() {
            "FF_DETECT" | "LF_DETECT" | "RF_DETECT" => 0.,
            "LF_DETECT_DISTANCE" => 10.,
            "LR_DETECT" => 4.,
            "LR_DETECT_DISTANCE" => 16.,
            "LR_DETECT_LATERAL" => 2.8,
            "RR_DETECT" => 0.,
            "RR_DETECT_DISTANCE" => 12.,
            "CHECKSUM" => continue,
            _ if SLOT_FIELDS
                .iter()
                .flatten()
                .any(|name| *name == signal.name) =>
            {
                continue
            }
            _ => {
                assert_eq!(
                    raw,
                    signal.raw(&baseline[1].data).unwrap(),
                    "{}",
                    signal.name
                );
                continue;
            }
        };
        let actual = signal.physical(&raw).unwrap();
        assert!(
            (actual - expected).abs() < 0.051,
            "{}: {actual} vs {expected}",
            signal.name
        );
    }
}

fn cluster_input() -> ClusterInput<'static> {
    ClusterInput {
        bus: CanBus::with_offset(0, false, 1),
        flags: flags::CANFD | flags::CAMERA_SCC,
        hud: HudInput {
            frame: 0,
            dm_alert: 0,
            enabled: false,
            active: false,
            main_enabled: false,
            lat_enabled: false,
            steering_pressed: false,
            nav_active: false,
            navi_available: false,
            hdp_active: false,
            set_speed: 0.,
            cruise_cluster: 0.,
            stock_speed_limit: None,
            gap: 1.,
            lead_visible: false,
            lead_distance: 0.,
            paddle: false,
            paddle_mode: 0,
            hda_mode: 0.,
            steering_angle: 0.,
            soft_hold: 0,
            trailer: false,
            reverse: false,
            lane_check: 0,
            lane_lines: [0; 2],
            lane_visible: [false; 2],
            lane_depart: [false; 2],
            change_available: [false; 2],
            blindspot: [false; 2],
            blinker: [false; 2],
            desire: 0,
            standstill: true,
            accel: 0.,
            in_drive: false,
            stop_intent: false,
            lane_marking: None,
            lane_marking_now: 0,
            model_lane_changing: false,
            ccnc: Default::default(),
        },
        main_mode: false,
        acc_mode: 0.,
        speed: 0.,
        stopping: false,
        interlock: false,
        button_name: "CRUISE_BUTTONS",
        lane_changing: 0,
        corner_radar: 0,
        debug: 0,
        leads: &[],
        path: (&[], &[]),
        hud_lateral: None,
        lane_warnings: [false; 2],
        scc_main_ready: false,
        set_kph: 0.,
        v_ego_cluster: 0.,
        metric: true,
        map: None,
        local_slots: None,
        lanes: None,
    }
}

#[test]
fn ccnc_extended_lane_fields_prioritize_parking_and_keep_the_blindspot_icon() {
    use crate::brands::hyundai::ccnc_lanes::LaneOutput;

    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let original = signals(&writer, "ADRV_0x161");
    let source = ClusterMessages {
        adrv161: Some(&original),
        ..Default::default()
    };
    let mut input = cluster_input();
    input.hud.lane_depart[0] = true;
    input.hud.lat_enabled = true;
    input.hud.blindspot[1] = true;
    let baseline = messages(&mut writer, &mut ClusterState::default(), &input, &source).unwrap();
    input.lanes = Some(LaneOutput {
        model_lanes_present: true,
        positions: Some([0.8, 2.2]),
        curvature: Some(-4.),
        parked: true,
        crossed: true,
        auto_side: Some(0),
    });
    let mut extended_writer = CanWriter::from_dbc(std::sync::Arc::clone(&writer.packer.dbc));
    let extended = messages(
        &mut extended_writer,
        &mut ClusterState::default(),
        &input,
        &source,
    )
    .unwrap();
    let definition = writer.packer.dbc.message("ADRV_0x161").unwrap();
    let field = |name, frame: &openpilot_can::Frame| {
        let signal = definition.signals.iter().find(|s| s.name == name).unwrap();
        signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
    };
    let (old, new) = (&baseline[0], &extended[0]);
    assert_eq!(field("LANELINE_LEFT", old), 4.);
    assert_eq!(field("LANELINE_LEFT", new), 14.);
    assert_eq!(field("LANELINE_RIGHT", new), 14.);
    assert_eq!(field("LANE_HIGHLIGHT", new), 1.);
    assert_eq!(field("LANE_HIGHLIGHT_DISTANCE", new), 60.);
    assert_eq!(field("LANELINE_LEFT_POSITION", new), 8.);
    assert_eq!(field("LANELINE_RIGHT_POSITION", new), 22.);
    assert_eq!(field("LANELINE_CURVATURE", new), 3.);
    assert_eq!(field("LANELINE_CURVATURE_DIRECTION", new), 1.);
    assert_eq!(field("LCA_RIGHT_ICON", new), 1.);
}

fn white_lane_marking(stamp: u64) -> crate::lane_marking::LaneMarking {
    use openpilot_cereal::log_capnp::event;
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(stamp);
    event.set_valid(true);
    event.set_custom_reserved_raw_data2(br#"{"type":"ccncLaneMarking","version":1,"left":{"color":"white","colorAgeNs":0},"right":{"color":"white","colorAgeNs":0}}"#);
    crate::lane_marking::LaneMarking::read(&capnp::serialize::write_message_to_words(&message))
        .unwrap()
}

#[test]
fn packed_lane_lines_and_highlight_follow_display_mode_and_gear() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let mut stock = signals(&writer, "ADRV_0x161");
    stock.insert("LANELINE_LEFT".into(), 2.);
    stock.insert("LANELINE_RIGHT".into(), 2.);
    let source = ClusterMessages {
        adrv161: Some(&stock),
        ..Default::default()
    };
    let dbc = writer.packer.dbc.clone();
    for lanes in [None, Some(Default::default())] {
        let mut state = ClusterState::default();
        let mut input = cluster_input();
        input.lanes = lanes;
        input.hud.lane_visible = [true; 2];
        input.hud.ccnc.display = true;
        input.hud.ccnc.lat_hud = 1;
        input.hud.lane_marking_now = TICK;
        let mut packed = |input: &ClusterInput| {
            let frame = &messages(&mut writer, &mut state, input, &source).unwrap()[0];
            assert_eq!(frame.address, 0x161);
            ["LANELINE_LEFT", "LANELINE_RIGHT", "LANE_HIGHLIGHT"].map(|name| {
                let signal = dbc
                    .message("ADRV_0x161")
                    .unwrap()
                    .signals
                    .iter()
                    .find(|s| s.name == name)
                    .unwrap();
                signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
            })
        };
        if lanes.is_some() {
            assert_eq!(packed(&input), [14., 14., 0.]);
        } else {
            assert_eq!(packed(&input), [2., 2., 1.]);
            input.hud.change_available = [true; 2];
            assert_eq!(packed(&input), [6., 6., 1.]);
            input.hud.change_available = [false; 2];
        }
        input.hud.lane_marking = Some(white_lane_marking(TICK));
        input.hud.frame = 5;
        assert_eq!(packed(&input), [2., 2., 1.]);
        input.hud.reverse = true;
        input.hud.frame = 10;
        assert_eq!(packed(&input), [14., 14., 0.]);
        if lanes.is_some() {
            use crate::brands::hyundai::ccnc_lanes::LanePanel;
            use ccnc_map::input::map_events::CarState;

            let mut message = capnp::message::Builder::new_default();
            let mut model = message.init_root::<model_data_v2::Builder<'_>>();
            model.reborrow().init_lane_line_probs(4);
            model.reborrow().set_road_edge_stds(&[2., 2.][..]).unwrap();
            let model = read_model(TICK, model.into_reader()).unwrap();
            let mut panel = LanePanel::default();
            let mut car = CarState {
                speed: 4.,
                ..Default::default()
            };
            for step in 1..=26 {
                input.lanes = Some(panel.update(step * TICK, Some(&model), car, 0., None));
            }
            input.hud.reverse = false;
            input.hud.lane_depart = [true; 2];
            assert!(input.lanes.unwrap().parked);
            assert_eq!(packed(&input), [14., 14., 0.]);
            car.reverse = true;
            input.hud.reverse = car.reverse;
            input.lanes = Some(panel.update(27 * TICK, Some(&model), car, 0., None));
            assert!(input.lanes.unwrap().parked);
            assert_eq!(packed(&input), [14., 14., 0.]);
        }
    }
}

/// ccnc-hda1 drives 00000488/490: with the blind spot lit and no blinker the
/// lane keeps its colour (8/2/10, never 4) and only LCA_*_ICON turns 1.
#[test]
fn blind_spot_keeps_the_lane_colour_and_lights_the_icon_as_ccnc_hda1() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let original = signals(&writer, "ADRV_0x161");
    let source = ClusterMessages {
        adrv161: Some(&original),
        ..Default::default()
    };
    let mut input = cluster_input();
    input.hud.enabled = true;
    input.hud.active = true;
    input.hud.lat_enabled = true;
    input.hud.standstill = false;
    input.hud.lane_visible = [true; 2];
    input.hud.change_available = [true; 2];
    input.hud.blindspot = [true, true];
    input.hud.lane_marking = Some(white_lane_marking(TICK));
    input.hud.lane_marking_now = TICK;
    let definition = writer.packer.dbc.message("ADRV_0x161").unwrap().clone();
    let frame = messages(&mut writer, &mut ClusterState::default(), &input, &source).unwrap();
    let field = |name| {
        let signal = definition.signals.iter().find(|s| s.name == name).unwrap();
        signal
            .physical(&signal.raw(&frame[0].data).unwrap())
            .unwrap()
    };
    assert_eq!(field("LANELINE_LEFT"), 6.);
    assert_eq!(field("LANELINE_RIGHT"), 6.);
    assert_eq!(field("LCA_LEFT_ICON"), 1.);
    assert_eq!(field("LCA_RIGHT_ICON"), 1.);

    // The camera's lane warning still turns the line orange.
    input.hud.lane_lines = [21, 0];
    let frame = messages(&mut writer, &mut ClusterState::default(), &input, &source).unwrap();
    let signal = definition
        .signals
        .iter()
        .find(|s| s.name == "LANELINE_LEFT")
        .unwrap();
    assert_eq!(
        signal
            .physical(&signal.raw(&frame[0].data).unwrap())
            .unwrap(),
        4.
    );
}

#[test]
fn stopped_front_lead_background_is_packed_into_0x161() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let camera = signals(&writer, "ADRV_0x161");
    let vehicles = signals(&writer, "CCNC_0x162");
    let background = writer
        .packer
        .dbc
        .message("ADRV_0x161")
        .unwrap()
        .signals
        .iter()
        .find(|signal| signal.name == "BACKGROUND")
        .unwrap()
        .clone();
    let source = ClusterMessages {
        adrv161: Some(&camera),
        ccnc162: Some(&vehicles),
        ..Default::default()
    };
    let leads = [crate::brands::hyundai::lead::Lead {
        status: true,
        radar: true,
        radar_track_id: 1,
        d_rel: 60.,
        y_rel: 0.,
        v_rel: 0.8,
        ..Default::default()
    }];
    for (mode, map_ff, enabled, expected) in [
        (0, None, true, 5.),
        (1, None, true, 7.),
        (0, Some((60., -10.)), true, 5.),
        (0, Some((60.1, -10.)), true, 7.),
        (0, Some((20., -10.81)), true, 7.),
        (0, Some((20., f32::NAN)), true, 7.),
        (0, Some((20., -10.)), false, 7.),
    ] {
        let mut state = ClusterState::default();
        state.configure_position(mode, false);
        let mut input = cluster_input();
        input.hud.standstill = false;
        input.hud.ccnc.traffic_background = enabled;
        input.lanes = Some(Default::default());
        input.leads = &leads;
        if let Some((distance, v_rel)) = map_ff {
            input.speed = 10.;
            let mut map = sample(0, 1);
            let ff = map.slots[0].as_mut().unwrap();
            ff.distance = distance;
            ff.v_rel = v_rel;
            input.map = Some(map);
        }
        for frame in (0..=50).step_by(5) {
            input.hud.frame = frame;
            let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
            let bytes = &frames
                .iter()
                .find(|frame| frame.address == 0x161)
                .unwrap()
                .data;
            let code = background
                .physical(&background.raw(bytes).unwrap())
                .unwrap();
            assert_eq!(code, if frame < 50 { 7. } else { expected });
        }
    }
}

/// Neither manual nor ATC turns flash BACKGROUND=6. Stop, paddle, alert and sound
/// indications retain their normal priorities.
#[test]
fn turns_preserve_normal_background_stop_and_paddle_alerts() {
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let mut camera = signals(&writer, "ADRV_0x161");
    camera.insert("ALERTS_2".into(), 10.);
    camera.insert("SOUNDS_2".into(), 1.);
    let vehicles = signals(&writer, "CCNC_0x162");
    let dbc = std::sync::Arc::clone(&writer.packer.dbc);
    let mut render = |desire, enabled, alert: &str, stop: bool, paddle: bool| {
        let mut state = ClusterState::default();
        let mut input = cluster_input();
        input.hud.ccnc.display = true;
        input.hud.ccnc.traffic_background = true;
        input.hud.ccnc.alert_type = alert.into();
        input.hud.enabled = enabled;
        input.hud.active = true;
        input.hud.lat_enabled = true;
        input.hud.dm_alert = if alert.is_empty() { 0 } else { 3 };
        input.hud.desire = desire;
        input.hud.paddle = paddle;
        input.hud.paddle_mode = 1;
        input.hud.standstill = stop;
        input.speed = if stop { 0. } else { 8. };
        let source = ClusterMessages {
            adrv161: Some(&camera),
            ccnc162: Some(&vehicles),
            ..Default::default()
        };
        let mut fields = std::collections::BTreeMap::new();
        for frame in (0..=100).step_by(5) {
            input.hud.frame = frame;
            for sent in messages(&mut writer, &mut state, &input, &source).unwrap() {
                let name = match sent.address {
                    0x161 => "ADRV_0x161",
                    0x162 => "CCNC_0x162",
                    _ => continue,
                };
                for signal in &dbc.message(name).unwrap().signals {
                    if !matches!(signal.name.as_str(), "CHECKSUM" | "COUNTER") {
                        let value = signal.physical(&signal.raw(&sent.data).unwrap()).unwrap();
                        fields.insert((sent.address, signal.name.to_string()), value);
                    }
                }
            }
        }
        fields
    };
    let key = (0x161, "BACKGROUND".to_owned());
    for desire in [1, 2] {
        for alert in ["", "steerSaturated/warning"] {
            for (enabled, stop, paddle, expected) in [
                (true, false, false, 1.),
                (false, false, false, 3.),
                (true, true, false, 5.),
                (true, false, true, 6.),
            ] {
                let fields = render(desire, enabled, alert, stop, paddle);
                assert_eq!(fields.get(&key), Some(&expected));
                // The camera's own DM alert passes only during a DM warning.
                let oem = if alert.is_empty() {
                    [0., 0.]
                } else {
                    [10., 1.]
                };
                for (name, value) in ["ALERTS_2", "SOUNDS_2"].into_iter().zip(oem) {
                    assert_eq!(
                        fields.get(&(0x161, name.to_owned())),
                        Some(&value),
                        "{name}"
                    );
                }
            }
        }
    }
    for desire in [0, 3, 4] {
        let fields = render(desire, true, "", false, false);
        assert_eq!(fields.get(&key), Some(&1.));
    }
}

#[test]
fn ccnc_extended_hud_priorities_and_capture_reset() {
    use crate::brands::hyundai::ccnc_lanes::LaneOutput;

    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let mut camera = signals(&writer, "ADRV_0x161");
    camera.insert("LCA_LEFT_ICON".into(), 3.);
    camera.insert("LCA_RIGHT_ICON".into(), 3.);
    let vehicles = signals(&writer, "CCNC_0x162");
    let mut state = ClusterState::default();
    let mut input = cluster_input();
    input.hud.ccnc.display = true;
    input.hud.ccnc.traffic_background = true;
    input.hud.ccnc.non_dbc_car = true;
    input.hud.active = true;
    input.hud.steering_pressed = true;
    input.hud.lat_enabled = true;
    input.hud.desire = 2;
    input.hud.blinker = [true, false];
    input.hud.change_available = [true; 2];
    input.hud.blindspot = [true, false];
    input.lanes = Some(LaneOutput {
        model_lanes_present: true,
        ..Default::default()
    });
    let render = |writer: &mut CanWriter,
                  state: &mut ClusterState,
                  input: &mut ClusterInput,
                  frame,
                  stock: &Values| {
        input.hud.frame = frame;
        let source = ClusterMessages {
            adrv161: Some(stock),
            ccnc162: Some(&vehicles),
            ..Default::default()
        };
        let now = u64::from(frame) * 10_000_000;
        state.select_map(now, input.lanes.is_some(), None);
        let frames = messages(writer, state, input, &source).unwrap();
        assert_eq!(
            frames.iter().map(|f| f.address).collect::<Vec<_>>(),
            [0x161, 0x162]
        );
        frames[0].clone()
    };
    let dbc = std::sync::Arc::clone(&writer.packer.dbc);
    let field = |frame: &openpilot_can::Frame, name| {
        let signal = dbc
            .message("ADRV_0x161")
            .unwrap()
            .signals
            .iter()
            .find(|s| s.name == name)
            .unwrap();
        signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
    };
    let first = render(&mut writer, &mut state, &mut input, 0, &camera);
    for (key, value) in [
        ("LCA_LEFT_ICON", 1.),
        ("LCA_RIGHT_ICON", 4.),
        ("LCA_LEFT_ARROW", 2.),
        ("LFA_ICON", 3.),
        ("ALERTS_5", 19.),
        ("BACKGROUND", 3.),
    ] {
        assert_eq!(field(&first, key), value, "{key}");
    }

    input.hud.ccnc.alert_type = "steerSaturated/warning".into();
    input.hud.dm_alert = 3;
    let red = render(&mut writer, &mut state, &mut input, 50, &camera);
    for (key, value) in [
        ("ALERTS_3", 18.),
        ("ALERTS_2", 2.),
        ("SOUNDS_2", 0.),
        ("SOUNDS_4", 2.),
        ("BACKGROUND", 5.),
    ] {
        assert_eq!(field(&red, key), value, "{key}");
    }
    camera.insert("ALERTS_2".into(), 10.);
    camera.insert("SOUNDS_2".into(), 1.);
    let oem = render(&mut writer, &mut state, &mut input, 55, &camera);
    assert_eq!(field(&oem, "ALERTS_2"), 10.);
    assert_eq!(field(&oem, "SOUNDS_2"), 1.);
    assert_eq!(field(&oem, "SOUNDS_4"), 0.);
    render(&mut writer, &mut state, &mut input, 195, &camera);
    input.hud.standstill = false;
    input.speed = 0.31;
    assert_eq!(
        field(
            &render(&mut writer, &mut state, &mut input, 200, &camera),
            "BACKGROUND"
        ),
        5.
    );
    assert_eq!(
        field(
            &render(&mut writer, &mut state, &mut input, 220, &camera),
            "BACKGROUND"
        ),
        8.
    );
    assert_eq!(
        field(
            &render(&mut writer, &mut state, &mut input, 470, &camera),
            "BACKGROUND"
        ),
        3.
    );
    // Consume the 100-send startup window, then rearm on a complete model.
    for frame in (475..=1000).step_by(5) {
        render(&mut writer, &mut state, &mut input, frame, &camera);
    }
    assert_eq!(
        field(
            &render(&mut writer, &mut state, &mut input, 1005, &camera),
            "ALERTS_5"
        ),
        0.
    );
    input.lanes = Some(LaneOutput::default());
    let missing_model = render(&mut writer, &mut state, &mut input, 1010, &camera);
    assert_eq!(field(&missing_model, "ALERTS_5"), 19.);
    assert_eq!(field(&missing_model, "LCA_LEFT_ICON"), 3.);
    assert_eq!(field(&missing_model, "LCA_RIGHT_ICON"), 3.);
    input.hud.lat_enabled = false;
    input.lanes = None;
    let fallback = render(&mut writer, &mut state, &mut input, 1015, &camera);
    assert_eq!(field(&fallback, "ALERTS_5"), 0.);
    input.lanes = Some(LaneOutput {
        model_lanes_present: true,
        ..Default::default()
    });
    input.hud.ccnc.traffic_background = false;
    input.hud.ccnc.alert_type = "steerUnavailable/immediateDisable".into();
    let restored = render(&mut writer, &mut state, &mut input, 1020, &camera);
    assert_eq!(field(&restored, "ALERTS_5"), 9.);
    assert_eq!(field(&restored, "LFA_ICON"), 0.);
    assert_eq!(field(&restored, "LCA_LEFT_ICON"), 3.);
    assert_eq!(field(&restored, "BACKGROUND"), 3.);
}

/// ccnc-hda1 `update_lanes` (cda210086, 24b97bd49) run by
/// `scripts/hdp_alert_golden.py`: the HDP-ready alert (ALERTS_5 19) for 100
/// sends at start and once per model outage, never over a stock ALERTS_5.
/// Compared on the encoded 0x161 bytes.
#[test]
fn ccnc_hdp_ready_alert_matches_ccnc_hda1() {
    use crate::brands::hyundai::ccnc_lanes::LaneOutput;
    let golden: serde_json::Value =
        serde_json::from_str(include_str!("hdp_alert_golden.json")).unwrap();
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let vehicles = signals(&writer, "CCNC_0x162");
    let dbc = std::sync::Arc::clone(&writer.packer.dbc);
    let signal = dbc
        .message("ADRV_0x161")
        .unwrap()
        .signals
        .iter()
        .find(|s| s.name == "ALERTS_5")
        .unwrap()
        .clone();
    let mut state = ClusterState::default();
    let mut input = cluster_input();
    let sequence = golden["sequence"].as_array().unwrap();
    let expected = golden["alerts_5"].as_array().unwrap();
    assert_eq!(sequence.len(), expected.len());
    for (call, (step, want)) in sequence.iter().zip(expected).enumerate() {
        let present = step[0].as_bool() == Some(true);
        let mut camera = signals(&writer, "ADRV_0x161");
        camera.insert("ALERTS_5".into(), step[1].as_f64().unwrap());
        input.lanes = Some(LaneOutput {
            model_lanes_present: present,
            ..Default::default()
        });
        let frame = call as u32 * 5;
        input.hud.frame = frame;
        state.select_map(u64::from(frame) * 10_000_000, true, None);
        let source = ClusterMessages {
            adrv161: Some(&camera),
            ccnc162: Some(&vehicles),
            ..Default::default()
        };
        let frames = messages(&mut writer, &mut state, &input, &source).unwrap();
        let bytes = &frames.iter().find(|f| f.address == 0x161).unwrap().data;
        let got = signal.physical(&signal.raw(bytes).unwrap()).unwrap();
        assert_eq!(got, want.as_f64().unwrap(), "call {call}");
    }
}

/// Drive 0x161 through the extended display (lanes present) for each step,
/// keeping the ClusterState, and read back the named fields.
fn extended_steps(
    steps: &[(&dyn Fn(&mut ClusterInput<'static>), &[&str])],
    camera: &[(&str, f64)],
) -> Vec<Vec<f64>> {
    use crate::brands::hyundai::ccnc_lanes::LaneOutput;
    let mut writer = CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap();
    let mut original = signals(&writer, "ADRV_0x161");
    for (key, value) in camera {
        original.insert((*key).into(), *value);
    }
    let definition = writer.packer.dbc.message("ADRV_0x161").unwrap().clone();
    let source = ClusterMessages {
        adrv161: Some(&original),
        ..Default::default()
    };
    let mut state = ClusterState::default();
    let mut out = Vec::new();
    for (apply, fields) in steps {
        let mut input = cluster_input();
        input.hud.enabled = true;
        input.hud.active = true;
        input.hud.lat_enabled = true;
        input.hud.main_enabled = true;
        input.hud.standstill = false;
        input.hud.lane_visible = [true; 2];
        input.lanes = Some(LaneOutput {
            model_lanes_present: true,
            positions: Some([1.5, 1.5]),
            curvature: None,
            parked: false,
            crossed: false,
            auto_side: None,
        });
        apply(&mut input);
        let frame = messages(&mut writer, &mut state, &input, &source).unwrap();
        out.push(
            fields
                .iter()
                .map(|name| {
                    let signal = definition.signals.iter().find(|s| s.name == *name).unwrap();
                    signal
                        .physical(&signal.raw(&frame[0].data).unwrap())
                        .unwrap()
                })
                .collect(),
        );
    }
    out
}

/// ccnc-hda1 drives 00000488/490 (extended display): LKA_ICON is the
/// camera's 1 on every engaged frame; draw_161 never writes it.
#[test]
fn extended_display_keeps_the_camera_lka_icon_as_ccnc_hda1() {
    let keep: &dyn Fn(&mut ClusterInput<'static>) = &|_| {};
    let off: &dyn Fn(&mut ClusterInput<'static>) = &|input| {
        input.hud.active = false;
        input.hud.enabled = false;
    };
    let plain: &dyn Fn(&mut ClusterInput<'static>) = &|input| input.lanes = None;
    let got = extended_steps(
        &[
            (keep, &["LKA_ICON"]),
            (off, &["LKA_ICON"]),
            (plain, &["LKA_ICON"]),
        ],
        &[("LKA_ICON", 1.)],
    );
    assert_eq!(got, vec![vec![1.], vec![1.], vec![4.]]);
}

#[test]
fn drive_lane_highlight_follows_ccnc_hda1() {
    let fields: &[&str] = &["LANE_HIGHLIGHT", "LANE_HIGHLIGHT_DISTANCE"];
    let cruise: &dyn Fn(&mut ClusterInput<'static>) = &|input| {
        input.hud.in_drive = true;
        input.speed = 80. / 3.6;
    };
    let brake: &dyn Fn(&mut ClusterInput<'static>) = &|input| {
        input.hud.in_drive = true;
        input.speed = 40. / 3.6;
        input.hud.accel = -3.;
    };
    let ease: &dyn Fn(&mut ClusterInput<'static>) = &|input| {
        input.hud.in_drive = true;
        input.speed = 20. / 3.6;
        input.hud.accel = -0.5;
    };
    let hard_accel: &dyn Fn(&mut ClusterInput<'static>) = &|input| {
        input.hud.in_drive = true;
        input.hud.accel = 3.;
        input.speed = 100. / 3.6;
    };
    let park: &dyn Fn(&mut ClusterInput<'static>) = &|input| input.hud.in_drive = false;
    let got = extended_steps(
        &[
            (cruise, fields),
            (brake, fields),
            (ease, fields),
            (hard_accel, fields),
            (park, fields),
        ],
        &[("LANE_HIGHLIGHT", 2.), ("LANE_HIGHLIGHT_DISTANCE", 15.)],
    );
    assert_eq!(
        got,
        vec![
            vec![0., 60.],
            vec![4., 23.],
            vec![4., 10.],
            vec![5., 60.],
            vec![2., 15.],
        ]
    );
}

#[test]
fn motorcycle_detect_codes_match_dbc_across_all_five_slots() {
    for (detect, expected) in [(1_u8, 11.0_f64), (2_u8, 12.0_f64)] {
        let mut map = sample(1, 1);
        for slot in map.slots.iter_mut().flatten() {
            slot.kind = KIND_MOTORCYCLE;
            slot.kind_confirmed = true;
            slot.detect = detect;
        }
        let mut values = Values::default();
        apply(&mut values, &map, &mut MapLink::default());
        for [_, _, field] in SLOT_FIELDS {
            assert_eq!(
                values[field], expected,
                "{field} detect={detect} must emit DBC motorcycle code (11/12), not bicycle (9/10)"
            );
        }
    }

    // Unconfirmed motorcycle must still fall back to generic car detect (3/4), never bicycle (9/10).
    let mut map = sample(2, 1);
    for slot in map.slots.iter_mut().flatten() {
        slot.kind = KIND_MOTORCYCLE;
        slot.kind_confirmed = false;
        slot.detect = 2;
    }
    let mut values = Values::default();
    apply(&mut values, &map, &mut MapLink::default());
    for [_, _, field] in SLOT_FIELDS {
        assert_eq!(
            values[field], 4.0,
            "{field} unconfirmed must emit 4 (WHITE CAR)"
        );
    }
}

#[test]
fn rear_catches_up_only_when_the_front_gap_requires_outward_motion() {
    for (kind, gap) in [(0, 6.5), (KIND_TRUCK, 8.5)] {
        let mut link = MapLink::default();
        let mut map = sample(1, 1);
        map.status = STATUS_REAR_ANIMATED[0];
        let front = map.slots[1].as_mut().unwrap();
        front.kind = kind;
        front.distance = 0.;
        assert_eq!(link.rear_display(&map, 0, 0., 2).0, 0.);
        assert_eq!(link.rear_display(&map, 0, gap, 2).0, gap);
        assert_eq!(link.rear_display(&map, 0, gap + 3., 2).0, gap + 0.8);
        assert!((link.rear_display(&map, 0, 0., 2).0 - gap).abs() < 1e-6);
    }
}

#[test]
fn hdp_auto_spacing_keeps_fixed_first_gap_and_lateral_interlock_on_encoded_161() {
    let fields = &[
        "SETSPEED",
        "SETSPEED_HUD",
        "HDA_ICON",
        "LFA_ICON",
        "DISTANCE_CAR",
        "CAR_CIRCLE",
        "DISTANCE",
        "DISTANCE_SPACING",
    ];
    for n in 1..=4 {
        let mut message = capnp::message::Builder::new_default();
        let mut cc = message.init_root::<openpilot_cereal::car_capnp::car_control::Builder>();
        cc.set_enabled(true);
        let mut hud = cc.reborrow().init_hud_control();
        hud.set_hdp_active(true);
        hud.set_lead_distance_bars(n);
        let active = super::super::controller_hud::hdp_active;
        assert!(!active(cc.reborrow_as_reader()).unwrap());
        cc.set_long_active(true);
        let cc = cc.into_reader();
        let on = |i: &mut ClusterInput<'static>| {
            i.hud.hdp_active = active(cc).unwrap();
            i.hud.gap = f64::from(cc.get_hud_control().unwrap().get_lead_distance_bars());
        };
        let off = |i: &mut ClusterInput<'static>| {
            i.hud.gap = n as f64;
        };
        let no_lat = |i: &mut ClusterInput<'static>| {
            on(i);
            i.lanes = None;
            i.hud.active = false;
            i.hud.lat_enabled = false;
        };
        let rows = extended_steps(
            &[
                (&off, fields),
                (&on, fields),
                (&no_lat, fields),
                (&off, fields),
            ],
            &[],
        );
        assert_eq!(rows[1][..6], [6., 5., 5., 5., 3., 2.]);
        let spacing = [1., 3., 3., 5.][n as usize - 1];
        assert_eq!(rows[1][6..], [n as f64, spacing]);
        assert_eq!(rows[2][6..], [n as f64, spacing]);
        assert_eq!(rows[0][6..], [n as f64, 1.]);
        assert_eq!(rows[0], rows[3]);
        assert_eq!(rows[2][3], 0.);
    }
}
