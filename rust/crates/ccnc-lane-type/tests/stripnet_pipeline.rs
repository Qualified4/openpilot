use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::{atomic::AtomicBool, Arc},
    time::{Duration, Instant},
};

use openpilot_card::{
    brands::hyundai::{
        bus::CanBus,
        canfd_cluster::{messages, ClusterInput, ClusterMessages, ClusterState},
        cluster_hud::HudInput,
        flags,
        wire::{CanWriter, Values},
    },
    core::StepIo,
    runtime::NativeIo,
};
use openpilot_ccnc_lane_type::messages::{self as marking, SERVICE};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, frame_data::ImageSensor, init_data::DeviceType, live_calibration_data},
};
use openpilot_messaging::services;
use openpilot_msgq::{
    Publisher, Subscriber, VisionClient, VisionLayout, VisionMetadata, VisionServer, VisionStream,
};

struct Queues(PathBuf);
impl Drop for Queues {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

struct Worker(Child);
impl Drop for Worker {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn clock(clock: rustix::time::ClockId) -> u64 {
    let t = rustix::time::clock_gettime(clock);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

fn event(stamp: u64, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(stamp);
    event.set_valid(true);
    fill(event);
    capnp::serialize::write_message_to_words(&message)
}

fn capacity(name: &str) -> usize {
    services::lookup(name).unwrap().queue_size
}

fn template(writer: &CanWriter, name: &str) -> Values {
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

fn check_frames(
    writer: &CanWriter,
    baseline: &[openpilot_can::Frame],
    frames: &[openpilot_can::Frame],
    expected: [u64; 2],
) {
    assert_eq!(baseline.len(), 2);
    assert_eq!(frames.len(), baseline.len());
    for (base, frame) in baseline.iter().zip(frames) {
        assert_eq!((frame.address, frame.bus), (base.address, base.bus));
        if frame.address == 0x162 {
            assert_eq!(frame.data, base.data);
        }
        let name = if frame.address == 0x161 {
            "ADRV_0x161"
        } else {
            "CCNC_0x162"
        };
        let definition = writer.packer.dbc.message(name).unwrap();
        // Compare bytes after restoring the only two permitted signal bits
        // and CRC. This also covers unlabelled DBC bits and the CAN counter.
        let mut restored = frame.data.clone();
        for signal in &definition.signals {
            let raw = signal.raw(&frame.data).unwrap();
            match (frame.address, signal.name.as_str()) {
                (0x161, "LANELINE_LEFT") => assert_eq!(raw, expected[0].into()),
                (0x161, "LANELINE_RIGHT") => assert_eq!(raw, expected[1].into()),
                (_, "COUNTER") => assert_eq!(raw, 1.into()),
                (_, "CHECKSUM") => {
                    let crc = openpilot_can::checksum::Kind::HyundaiFd
                        .compute(frame.address, signal, &mut frame.data.clone())
                        .unwrap();
                    assert_eq!(raw, crc.into());
                }
                _ => continue,
            }
            signal
                .set(&mut restored, &signal.raw(&base.data).unwrap())
                .unwrap();
        }
        assert_eq!(restored, base.data);
    }
}

// Padded NV12, a yellow solid on the left and white dashes on the right.
// This is a projected pair of synthetic markings, with no road log input.
fn fixture(layout: VisionLayout) -> Vec<u8> {
    let mut pixels = vec![117; layout.len];
    for y in 0..layout.height {
        let distance = 1141.5 * 1.22 / (y as f64 - 380.).max(0.1);
        for x in 0..layout.width {
            let lateral = (x as f64 - 672.) * distance / 1141.5;
            let left = y >= 390 && (lateral + 1.75).abs() < 0.075;
            let right = y >= 390 && (lateral - 1.75).abs() < 0.075 && distance % 7. < 3.;
            pixels[y * layout.stride + x] = if left {
                217
            } else if right {
                220
            } else {
                87
            };
            if y % 2 == 0 && x % 2 == 0 {
                let chroma = layout.uv_offset + (y / 2) * layout.stride + x;
                pixels[chroma..chroma + 2].copy_from_slice(if left {
                    &[67, 162]
                } else {
                    &[128, 128]
                });
            }
        }
    }
    pixels
}

#[test]
fn ccnc_stripnet_pipeline() {
    let (width, height, stride) = (1344, 760, 1408);
    let uv_offset = stride * height + 128;
    let layout = VisionLayout {
        width,
        height,
        stride,
        uv_offset,
        len: uv_offset + stride * height / 2,
    };
    let pixels = fixture(layout);
    let prefix = format!("rust-probe-stripnet-{}", std::process::id());
    std::env::set_var("OPENPILOT_PREFIX", &prefix);
    let queues = Queues(Path::new("/dev/shm").join(format!("msgq_{prefix}")));
    fs::create_dir(&queues.0).unwrap();
    let server = VisionServer::new("camerad").unwrap();
    let images = server.create_stream(VisionStream::Road, 4, layout).unwrap();
    for image in &images {
        image.write(0, &pixels).unwrap();
    }
    server.start_listener().unwrap();
    let publish = |frame_id: u32, eof: u64, valid: bool| {
        let index = frame_id as usize % images.len();
        images[index]
            .publish(VisionMetadata {
                frame_id,
                timestamp_sof: eof - 10_000_000,
                timestamp_eof: eof,
                valid,
                width: layout.width,
                height: layout.height,
                stride: layout.stride,
                uv_offset: layout.uv_offset,
                len: layout.len,
                received: false,
                index,
                fd: -1,
            })
            .unwrap();
    };

    let mut reader = VisionClient::new("camerad", VisionStream::Road, false).unwrap();
    assert!(reader.connect().unwrap());
    for (frame_id, valid) in [(100, false), (101, true)] {
        let eof = clock(rustix::time::ClockId::Boottime);
        publish(frame_id, eof, valid);
        let frame = reader.receive(Duration::from_millis(100)).unwrap().unwrap();
        let meta = frame.metadata();
        assert_eq!(
            (meta.frame_id, meta.timestamp_sof, meta.timestamp_eof),
            (frame_id, eof - 10_000_000, eof)
        );
        assert_eq!(meta.valid, valid);
        assert!(meta.received);
    }
    drop(reader);

    let mut inputs = [
        "carState",
        "deviceState",
        "liveCalibration",
        "roadCameraState",
        "modelV2",
    ]
    .map(|name| Publisher::for_runtime(name, capacity(name)).unwrap());
    let mut output = Subscriber::for_runtime(SERVICE, true, capacity(SERVICE)).unwrap();
    let mut child = Worker(
        Command::new(env!("CARGO_BIN_EXE_openpilot-ccnc-lane-type"))
            .stdin(Stdio::null())
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + Duration::from_secs(30);
    let mut candidate = None;
    let mut processed = 0;
    let mut stale_checked = false;
    for id in 1..=70 {
        assert!(Instant::now() < deadline);
        assert!(child.0.try_wait().unwrap().is_none());
        let now = clock(rustix::time::ClockId::Monotonic);
        let mut eof = clock(rustix::time::ClockId::Boottime);
        let stale = processed == 1 && !stale_checked;
        if stale {
            eof -= 1_000_000_000;
        }
        publish(id, eof, false);
        let [car, device, calibration, camera, model] = &mut inputs;
        car.send(&event(now, |e| {
            let mut c = e.init_car_state();
            c.set_can_valid(true);
            c.set_gear_shifter(car_state::GearShifter::Drive);
            c.set_v_ego(12.);
        }))
        .unwrap();
        device
            .send(&event(now, |e| {
                let mut d = e.init_device_state();
                d.set_started(true);
                d.set_device_type(DeviceType::Mici);
            }))
            .unwrap();
        calibration
            .send(&event(now, |e| {
                let mut c = e.init_live_calibration();
                c.set_cal_status(live_calibration_data::Status::Calibrated);
                c.init_rpy_calib(3);
            }))
            .unwrap();
        camera
            .send(&event(now, |e| {
                e.init_road_camera_state().set_sensor(ImageSensor::Os04c10)
            }))
            .unwrap();
        model
            .send(&event(now, |e| {
                let mut m = e.init_model_v2();
                m.set_frame_id(id);
                m.set_timestamp_eof(eof);
                let mut probs = m.reborrow().init_lane_line_probs(4);
                for side in 0..4 {
                    probs.set(side, 0.95);
                }
                let mut lanes = m.init_lane_lines(4);
                for (side, y) in [-5.25, -1.75, 1.75, 5.25].into_iter().enumerate() {
                    let mut lane = lanes.reborrow().get(side as u32);
                    let mut xs = lane.reborrow().init_x(6);
                    for (j, x) in [0., 5., 10., 15., 21., 40.].into_iter().enumerate() {
                        xs.set(j as u32, x);
                    }
                    let mut ys = lane.reborrow().init_y(6);
                    for j in 0..6 {
                        ys.set(j, y);
                    }
                    let mut zs = lane.init_z(6);
                    for j in 0..6 {
                        zs.set(j, 1.22);
                    }
                }
            }))
            .unwrap();
        let message = output.receive(Duration::from_millis(120)).unwrap();
        if stale {
            assert!(
                message.is_none(),
                "stale VisionIPC frame produced a marking"
            );
            stale_checked = true;
            continue;
        }
        if let Some(raw) = message {
            let reader =
                capnp::serialize::read_message_from_flat_slice(&mut &raw[..], Default::default())
                    .unwrap();
            let header = reader.get_root::<event::Reader<'_>>().unwrap();
            let event::Which::CustomReservedRawData2(Ok(payload)) = header.which().unwrap() else {
                panic!("wrong cereal union member");
            };
            let packet: serde_json::Value = serde_json::from_slice(payload).unwrap();
            processed = packet["counters"]["processed"].as_u64().unwrap();
            assert_eq!(packet["model"]["sha256"], "4a41cd4dcb8b");
            assert_eq!(packet["timing"]["frameMatch"], "exact");
            assert_eq!(packet["left"]["raw"]["type"], "solid");
            assert_eq!(packet["left"]["raw"]["color"], "yellow");
            assert_eq!(packet["right"]["raw"]["type"], "dashed");
            assert_eq!(packet["right"]["raw"]["color"], "white");
            if packet["left"]["color"] == "yellow" && packet["right"]["type"] == "dashed" {
                let stamp = header.get_log_mono_time();
                candidate = Some((raw, stamp));
                break;
            }
        }
    }
    let (raw, stamp) = candidate.expect("StripNet never confirmed both synthetic markings");
    if let Some(path) = std::env::var_os("STRIPNET_TEST_SINK") {
        fs::write(PathBuf::from(path).with_extension("capnp"), &raw).unwrap();
    }
    drop(child);
    assert_eq!(processed, 2);
    assert!(stale_checked);
    // Replay the exact producer frame into the real optional card subscription.
    let mut relay = Publisher::for_runtime(SERVICE, capacity(SERVICE)).unwrap();
    drop(output);
    // card owns its ordinary carState publisher.
    drop(inputs);
    let temp = tempfile::tempdir().unwrap();
    let params = openpilot_params::Params::open(temp.path(), "d").unwrap();
    let mut card = NativeIo::new(params, Arc::new(AtomicBool::new(false))).unwrap();
    card.subscribe_ccnc_display();

    let dbc = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
    let writer = CanWriter::new(&dbc).unwrap();
    let lanes = template(&writer, "ADRV_0x161");
    let slots = template(&writer, "CCNC_0x162");
    let source = ClusterMessages {
        adrv161: Some(&lanes),
        ccnc162: Some(&slots),
        ..Default::default()
    };
    let mut i = ClusterInput {
        bus: CanBus::with_offset(0, false, 1),
        flags: flags::CANFD | flags::CAMERA_SCC,
        hud: HudInput {
            active: true,
            lane_visible: [true; 2],
            lane_marking_now: stamp,
            ..Default::default()
        },
        main_mode: false,
        acc_mode: 0.,
        speed: 12.,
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
        lanes: Some(Default::default()),
    };
    let mut hud = ClusterState::default();
    // Each case models the same captured counter, with its own TX counter state.
    let pack = |state: &mut ClusterState, input: &ClusterInput| {
        let mut independent = CanWriter::from_dbc(writer.packer.dbc.clone());
        messages(&mut independent, state, input, &source).unwrap()
    };
    let baseline = pack(&mut ClusterState::default(), &i);

    relay.send(&raw).unwrap();
    card.update_subscribers().unwrap();
    i.hud.lane_marking = card.lane_marking();
    assert!(i.hud.lane_marking.is_some());
    let styled = pack(&mut hud, &i);
    check_frames(&writer, &baseline, &styled, [4, 8]);

    // Expired heads keep their hold (ccnc_lane_marking.SideDisplay, 5 s);
    // after the hold expires, the extended display hides both lines.
    i.hud.lane_marking_now = stamp + 500_000_001;
    let held = pack(&mut hud, &i);
    check_frames(&writer, &baseline, &held, [4, 8]);
    i.hud.lane_marking_now = stamp + 5_000_000_001;
    let stale = pack(&mut hud, &i);
    check_frames(&writer, &baseline, &stale, [14, 14]);
    i.hud.lane_marking_now = stamp;
    relay
        .send(&marking::encode(b"invalid JSON", stamp))
        .unwrap();
    card.update_subscribers().unwrap();
    i.hud.lane_marking = card.lane_marking();
    assert!(i.hud.lane_marking.is_none());
    let invalid = pack(&mut hud, &i);
    check_frames(&writer, &baseline, &invalid, [14, 14]);

    if let Some(path) = std::env::var_os("STRIPNET_TEST_SINK") {
        let mut sink = fs::File::create(path).unwrap();
        for (case, frames) in [
            ("baseline", baseline),
            ("actual", styled),
            ("stale", stale),
            ("invalid", invalid),
        ] {
            for frame in frames {
                let bytes = frame
                    .data
                    .iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect::<String>();
                writeln!(sink, "{case},0x{:03x},{bytes}", frame.address).unwrap();
            }
        }
    }
    eprintln!("VisionIPC false/true roundtrip passed; StripNet used {processed} valid=false frames and skipped stale EOF; 0x161 [4, 8], held 0.5 s later; stale (5 s) and invalid [14, 14]; 0x162 byte-equal");
}
