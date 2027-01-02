use super::*;
use crate::brands::hyundai::{
    bus::CanBus, config::CarConfig, controller::Controller, state::CanSetup, wire::CanWriter,
};
use capnp::message::Builder;
use openpilot_can::Packet;
use openpilot_messaging::state::State as Subscribers;
use openpilot_params::Params;
use serde_json::Value;
use std::{
    io::Write,
    os::unix::fs::{symlink, PermissionsExt},
};
use tempfile::TempDir;

fn test_config() -> Value {
    let vehicle = |distance, lateral| {
        json!({
            "enabled": true, "detect": 31, "distance": distance, "lateral": lateral,
        })
    };
    json!({
        "transmit": true, "vehicles_enabled": true, "lanes_enabled": true,
        "vehicles": {
            "LF": vehicle(204.7, 12.7), "FF": vehicle(204.7, -6.4), "RF": vehicle(204.7, 12.7),
            "LR": vehicle(25.5, 12.7), "RR": vehicle(25.5, 12.7),
        },
        "lanes": {
            "left": {"enabled": true, "display": 14, "position": 0},
            "right": {"enabled": true, "display": 14, "position": 63},
        },
        "curve_enabled": true, "curvature": 15, "direction": 1,
    })
}

struct Rig {
    _dir: TempDir,
    state: State,
    controller: Controller,
    subscribers: Subscribers,
    config: Value,
    gear: GearShifter,
    brake: bool,
    speed: f32,
    gas: bool,
    blind: bool,
    enabled: bool,
    lat_active: bool,
    long_active: bool,
    warning: bool,
    valid: bool,
    timeout: bool,
    initialized: bool,
    control_valid: bool,
    rx_age_ms: i64,
    rx_bad_counter: bool,
    rx_bad_dlc: bool,
    rx_warning: bool,
}

impl Rig {
    fn new() -> Self {
        let dir = tempfile::tempdir().unwrap();
        let settings = Params::open(dir.path(), "d").unwrap();
        let dbc = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let config = CarConfig {
            candidate: "HYUNDAI_SONATA".into(),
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
        let mut state = State::new(
            config,
            settings,
            CanSetup {
                path: &dbc,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        for (name, key) in [
            (NAMES[0], "adrv_0x161"),
            (NAMES[1], "ccnc_0x162"),
            ("ADRV_0x200", "adrv_0x200"),
            ("ADRV_0x1ea", "adrv_0x1ea"),
        ] {
            state.inputs.cam.add(name, Some(20.), false, 0).unwrap();
            state.inputs.captures.insert(key, (Channel::Cam, name));
        }
        let mut controller = Controller::new(&state).unwrap();
        controller.ccnc_debug.command_path = dir.path().join("command");
        controller.ccnc_debug.status_path = dir.path().join("status");
        Self {
            _dir: dir,
            state,
            controller,
            subscribers: Subscribers::new(&["carControl"], Default::default()).unwrap(),
            config: test_config(),
            gear: GearShifter::Park,
            brake: false,
            speed: 0.,
            gas: false,
            blind: false,
            enabled: false,
            lat_active: false,
            long_active: false,
            warning: false,
            valid: true,
            timeout: false,
            initialized: true,
            control_valid: true,
            rx_age_ms: 0,
            rx_bad_counter: false,
            rx_bad_dlc: false,
            rx_warning: false,
        }
    }

    fn command_path(&self) -> &Path {
        &self.controller.ccnc_debug.command_path
    }

    fn status(&self) -> Value {
        serde_json::from_slice(&fs::read(&self.controller.ccnc_debug.status_path).unwrap()).unwrap()
    }

    fn write(&self, owner: &str, updated_at: f64) {
        let mut temp = tempfile::NamedTempFile::new_in(self._dir.path()).unwrap();
        serde_json::to_writer(
            &mut temp,
            &json!({
                "session": owner, "updated_at": updated_at, "config": self.config,
            }),
        )
        .unwrap();
        temp.persist(self.command_path()).unwrap();
    }

    fn step(&mut self, now_ms: u64, frame: u32) -> Vec<Frame> {
        let now_ns = now_ms * 1_000_000;
        let mut cs = self.state.out.get_root::<car_state::Builder<'_>>().unwrap();
        cs.set_can_valid(self.valid);
        cs.set_can_timeout(self.timeout);
        cs.set_standstill(true);
        cs.set_gear_shifter(self.gear);
        cs.set_brake_pressed(self.brake);
        cs.set_gas_pressed(self.gas);
        cs.set_left_blindspot(self.blind);
        cs.reborrow().init_wheel_speeds().set_rl(self.speed);
        let mut event = Builder::new_default();
        let mut root = event.init_root::<event::Builder<'_>>();
        root.set_valid(self.control_valid);
        root.set_log_mono_time(now_ns);
        let mut cc = root.init_car_control();
        cc.set_enabled(self.enabled);
        cc.set_lat_active(self.lat_active);
        cc.set_long_active(self.long_active);
        cc.init_hud_control().set_left_lane_depart(self.warning);
        let control_bytes = capnp::serialize::write_message_to_words(&event);
        self.subscribers
            .update(now_ms as f64 / 1000., &[control_bytes])
            .unwrap();
        let event::Which::CarControl(control) = event
            .get_root_as_reader::<event::Reader<'_>>()
            .unwrap()
            .which()
            .unwrap()
        else {
            unreachable!();
        };

        let dbc = self.controller.writer.packer.dbc.clone();
        let mut writer = CanWriter::from_dbc(dbc);
        // Decode real 32-byte camera frames through the normal CRC/counter parser.
        // Each scenario starts from the same OEM/TX counter to compare bytes.
        for rx in self.state.inputs.cam.states.values_mut() {
            rx.counter = 250.into();
            rx.counter_fail = 0;
            rx.timestamps.clear();
        }
        for counter in 251..=254 {
            let mut camera_frames = Vec::new();
            for name in [NAMES[0], "ADRV_0x200", "ADRV_0x1ea", NAMES[1]] {
                let mut fields = super::super::wire::values(&[("COUNTER", f64::from(counter))]);
                if name == NAMES[0] {
                    fields.insert("FCA_ICON".into(), 3.);
                    fields.insert("LANE_HIGHLIGHT".into(), 5.);
                    if self.rx_warning {
                        fields.insert("ALERTS_1".into(), 1.);
                    }
                } else if name == NAMES[1] {
                    fields.insert("FAULT_FCA".into(), 5.);
                    fields.insert("SPEEDLIMIT".into(), 80.);
                    if self.rx_bad_counter && counter == 254 {
                        fields.insert("COUNTER".into(), 255.);
                    }
                }
                let mut camera = writer.frame(name, 2, &fields, None).unwrap();
                if self.rx_bad_dlc && name == NAMES[1] {
                    camera.data.truncate(20);
                }
                camera_frames.push(camera);
            }
            let stamp = (now_ns as i64
                - self.rx_age_ms * 1_000_000
                - i64::from(254 - counter) * 50_000_000) as u64;
            self.state
                .inputs
                .cam
                .update(&[Packet {
                    mono_time: stamp,
                    frames: camera_frames,
                }])
                .unwrap();
        }
        self.controller.frame = frame;
        self.controller.writer.packer.counters.clear();
        self.controller
            .apply(
                &mut self.state,
                ApplyInput {
                    control: control.unwrap(),
                    now_ns,
                    subscribers: Some(&self.subscribers),
                    initialized: self.initialized,
                    lateral_ready: true,
                    impact_reboot: false,
                    vision: None,
                    monotonic_ns: now_ns,
                    lane_marking: None,
                    ccnc_map_bytes: None,
                    ccnc_tracks_bytes: None,
                    model: None,
                    radar: None,
                },
            )
            .unwrap()
            .can
    }
}

#[test]
fn fresh_canfd_stop_lamp_reaches_car_state_and_expires() {
    let mut rig = Rig::new();
    let bus = rig.state.config.bus.ecan;
    let stamp = 1_000_000_000;
    let frame = |size: usize| {
        let mut data = vec![0; size];
        data[6] = 4; // 0x412 STOP_LAMP, bit 50.
        openpilot_can::Frame {
            address: 0x412,
            bus,
            data,
        }
    };
    let update = |state: &mut State, time, mut frames: Vec<openpilot_can::Frame>| {
        // Other traffic continues on ECAN so this measures signal age, not bus timeout.
        frames.push(openpilot_can::Frame {
            address: 0x700,
            bus,
            data: vec![0; 8],
        });
        let out = state
            .update(
                &[Packet {
                    mono_time: time,
                    frames,
                }],
                time,
            )
            .unwrap();
        out.get_root_as_reader::<openpilot_cereal::car_capnp::car_state::Reader<'_>>()
            .unwrap()
            .get_brake_lights()
    };
    assert!(update(&mut rig.state, stamp, vec![frame(8)]));
    assert!(update(&mut rig.state, stamp + 300_000_000, vec![]));
    assert!(!update(&mut rig.state, stamp + 300_000_001, vec![]));
    assert!(!update(
        &mut rig.state,
        stamp + 310_000_000,
        vec![frame(16)]
    ));
}

fn bytes(frames: &[Frame]) -> Vec<(u32, u8, Vec<u8>)> {
    frames
        .iter()
        .map(|frame| (frame.address, frame.bus, frame.data.clone()))
        .collect()
}

fn assert_overlay(dbc: &Dbc, normal: &[Frame], active: &[Frame], config: &Value) {
    let config: Config = serde_json::from_value(config.clone()).unwrap();
    let values = config.selected().unwrap();
    let mut groups = 0;
    assert_eq!(normal.len(), active.len());
    for (before, after) in normal.iter().zip(active) {
        assert_eq!((before.address, before.bus), (after.address, after.bus));
        let Some(group) = ADDRESSES.iter().position(|a| *a == before.address) else {
            assert_eq!(before.data, after.data);
            continue;
        };
        groups += 1;
        let m = dbc.message(NAMES[group]).unwrap();
        let checksum = signal(m, &Field("CHECKSUM", 0, 16, 1., true)).unwrap();
        assert_eq!(before.data[2], 255);
        assert_eq!(after.data[2], before.data[2]);
        let mut restored = after.data.clone();
        for (spec, physical) in &values[group] {
            let s = signal(m, spec).unwrap();
            let expected = ((physical / spec.3).round() as i32).rem_euclid(1 << spec.2);
            assert_eq!(s.raw(&after.data).unwrap(), expected.into(), "{}", spec.0);
            s.set(&mut restored, &s.raw(&before.data).unwrap()).unwrap();
        }
        let crc = checksum
            .kind
            .compute(after.address, checksum, &mut after.data.clone())
            .unwrap();
        assert_eq!(checksum.raw(&after.data).unwrap(), crc.into());
        checksum
            .set(&mut restored, &checksum.raw(&before.data).unwrap())
            .unwrap();
        assert_eq!(restored, before.data);
    }
    assert_eq!(groups, 2);
}

#[test]
fn scheduled_display_preserves_unselected_bits_counters_and_crc() {
    let mut rig = Rig::new();
    let normal = rig.step(100_000, 5);
    rig.write("first", 100.05);
    let active = rig.step(100_050, 5);
    let status = rig.status();
    assert_eq!(status["active"], true, "{status}");
    assert_overlay(
        &rig.controller.writer.packer.dbc,
        &normal,
        &active,
        &rig.config,
    );
    let off_schedule = rig.step(100_060, 6);
    assert!(off_schedule
        .iter()
        .all(|frame| !ADDRESSES.contains(&frame.address)));

    rig.config["vehicles"]["RF"]["enabled"] = json!(false);
    rig.config["lanes_enabled"] = json!(false);
    rig.write("first", 100.10);
    let partial = rig.step(100_100, 5);
    assert_overlay(
        &rig.controller.writer.packer.dbc,
        &normal,
        &partial,
        &rig.config,
    );
    assert_eq!(rig.status()["fields"][NAMES[0]], json!({}));

    rig.config["transmit"] = json!(false);
    rig.write("first", 100.15);
    assert_eq!(bytes(&rig.step(100_150, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "preview");
}

#[test]
fn only_one_owner_and_an_unchanged_duplicate_does_not_renew() {
    let mut rig = Rig::new();
    let normal = rig.step(100_000, 5);
    rig.write("first", 100.05);
    assert_ne!(bytes(&rig.step(100_050, 5)), bytes(&normal));
    assert_ne!(bytes(&rig.step(100_100, 5)), bytes(&normal));
    rig.write("second", 100.15);
    assert_eq!(bytes(&rig.step(100_150, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "session already owned");
    rig.write("first", 100.05);
    assert_eq!(bytes(&rig.step(100_650, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "settings expired");
    rig.write("first", 100.70);
    assert_ne!(bytes(&rig.step(100_700, 5)), bytes(&normal));
    rig.write("first", 100.69);
    assert_eq!(bytes(&rig.step(100_750, 5)), bytes(&normal));
    assert_eq!(rig.status()["disarmed"], true);
    fs::remove_file(rig.command_path()).unwrap();
    assert_eq!(bytes(&rig.step(100_800, 5)), bytes(&normal));
    rig.write("second", 100.85);
    assert_ne!(bytes(&rig.step(100_850, 5)), bytes(&normal));
    fs::remove_file(rig.command_path()).unwrap();
    assert_eq!(bytes(&rig.step(100_900, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "command removed");
}

#[test]
fn ineligible_vehicle_or_controls_immediately_restore_and_hard_stop() {
    let mut rig = Rig::new();
    rig.gear = GearShifter::Neutral;
    rig.brake = true;
    rig.write("first", 100.);
    let active = rig.step(100_000, 5);
    assert_eq!(rig.status()["active"], true, "{}", rig.status());
    rig.brake = false;
    let normal = rig.step(100_050, 5);
    assert_ne!(bytes(&normal), bytes(&active));
    assert_eq!(rig.status()["paused"], true);
    rig.brake = true;
    rig.step(100_100, 5);
    assert_eq!(rig.status()["active"], true);
    rig.speed = 0.01;
    rig.step(100_150, 5);
    rig.write("first", 100.4);
    rig.step(100_400, 5);
    assert_eq!(rig.status()["paused"], true);
    rig.write("first", 100.65);
    rig.step(100_650, 5);
    assert_eq!(rig.status()["disarmed"], true);
    assert_eq!(rig.status()["reason"], "vehicle moving");
    rig.speed = 0.;
    rig.step(100_700, 5);
    assert_eq!(rig.status()["active"], false);
    fs::remove_file(rig.command_path()).unwrap();
    rig.step(100_750, 5);
    rig.write("second", 100.8);
    rig.step(100_800, 5);
    assert_eq!(rig.status()["active"], true);
    rig.long_active = true;
    rig.step(100_850, 5);
    assert_eq!(rig.status()["reason"], "controls active");
}

#[test]
fn temporary_interlocks_and_unsupported_harness_return_normal_output() {
    type Mutate = fn(&mut Rig);
    for (change, reason) in [
        (
            (|r: &mut Rig| r.state.config.flags |= flags::HDA2) as Mutate,
            "HDA1 CAMERA_SCC required",
        ),
        (
            |r| r.state.config.flags |= flags::CLUSTER_DIRECT_TX,
            "RX-based cluster forwarding required",
        ),
        (
            |r| r.initialized = false,
            "CAN or control state unavailable",
        ),
        (
            |r| r.control_valid = false,
            "CAN or control state unavailable",
        ),
        (|r| r.valid = false, "CAN or control state unavailable"),
        (|r| r.timeout = true, "CAN or control state unavailable"),
        (
            |r| r.state.trailer_connected = true,
            "pedal, blind spot or trailer warning",
        ),
        (|r| r.gas = true, "pedal, blind spot or trailer warning"),
        (|r| r.blind = true, "pedal, blind spot or trailer warning"),
        (|r| r.rx_age_ms = 500, "CCNC RX stale"),
        (|r| r.rx_age_ms = -1, "CCNC RX stale"),
        (|r| r.rx_bad_counter = true, "CCNC RX stale"),
        (|r| r.rx_bad_dlc = true, "CCNC RX stale"),
        (|r| r.warning = true, "warning active"),
        (|r| r.rx_warning = true, "warning active"),
    ] {
        let mut rig = Rig::new();
        change(&mut rig);
        let normal = rig.step(100_000, 5);
        rig.write("first", 100.05);
        assert_eq!(bytes(&rig.step(100_050, 5)), bytes(&normal), "{reason}");
        let status = rig.status();
        assert_eq!(status["reason"], reason, "{status}");
        assert_eq!(status["paused"], true);
    }
}

#[test]
fn rejects_untrusted_file_invalid_fields_and_status_error() {
    let mut rig = Rig::new();
    let normal = rig.step(100_000, 5);
    rig.write("first", 100.05);
    rig.step(100_050, 5);
    let link = rig._dir.path().join("link");
    fs::hard_link(rig.command_path(), &link).unwrap();
    assert_eq!(
        read_command(rig.command_path()).err().unwrap().kind(),
        io::ErrorKind::PermissionDenied
    );
    fs::remove_file(link).unwrap();
    fs::set_permissions(rig.command_path(), fs::Permissions::from_mode(0o644)).unwrap();
    assert_eq!(bytes(&rig.step(100_100, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "invalid command");
    let original = rig._dir.path().join("other");
    fs::rename(rig.command_path(), &original).unwrap();
    fs::set_permissions(&original, fs::Permissions::from_mode(0o600)).unwrap();
    symlink(&original, rig.command_path()).unwrap();
    assert_eq!(bytes(&rig.step(100_150, 5)), bytes(&normal));
    fs::remove_file(rig.command_path()).unwrap();
    rig.step(100_200, 5);

    rig.config["vehicles"]["LF"]["lateral"] = json!(-0.1);
    rig.write("bad", 100.25);
    assert_eq!(bytes(&rig.step(100_250, 5)), bytes(&normal));
    assert_eq!(rig.status()["disarmed"], true);
    rig.config = test_config();
    rig.write("future", 101.);
    assert_eq!(bytes(&rig.step(100_300, 5)), bytes(&normal));
    assert_eq!(bytes(&rig.step(101_000, 5)), bytes(&normal));
    rig.write("fresh", 101.05);
    let status_path = &rig.controller.ccnc_debug.status_path;
    fs::remove_file(status_path).unwrap();
    fs::create_dir(status_path).unwrap();
    assert_eq!(bytes(&rig.step(101_050, 5)), bytes(&normal));
    fs::remove_dir(&rig.controller.ccnc_debug.status_path).unwrap();
    assert_eq!(bytes(&rig.step(101_100, 5)), bytes(&normal));
    assert_eq!(rig.status()["reason"], "status unavailable");
}

#[test]
fn rejects_unknown_duplicate_off_grid_and_disabled_bad_options() {
    let parse = |config| {
        serde_json::from_value::<Config>(config)
            .ok()
            .and_then(|config| config.selected())
            .is_none()
    };
    let config = test_config();
    for (field, value) in [
        ("direction", json!(2)),
        ("curvature", json!(true)),
        ("COUNTER", json!(0)),
        ("vehicles_enabled", json!(1)),
    ] {
        let mut invalid = config.clone();
        invalid[field] = value;
        assert!(parse(invalid));
    }
    let duplicate = config.to_string().replacen(
        "\"transmit\":true",
        "\"transmit\":false,\"transmit\":true",
        1,
    );
    assert!(serde_json::from_str::<Config>(&duplicate).is_err());
    let mut invalid = config;
    invalid["lanes_enabled"] = json!(false);
    invalid["lanes"]["left"]["display"] = json!(0);
    assert!(parse(invalid));
    let mut invalid = test_config();
    invalid["vehicles"]["FF"]["distance"] = json!(12.05);
    assert!(parse(invalid));
}

#[test]
#[ignore = "manual isolated file sink"]
fn ccnc_debug_file_sink() {
    let scope = std::env::var_os("CCNC_PHASE9_SINK").unwrap();
    let scope = Path::new(&scope);
    let mut rig = Rig::new();
    rig.config =
        serde_json::from_slice(&fs::read(scope.join("active-config.json")).unwrap()).unwrap();
    let mut sink = fs::File::create(scope.join("candidate-can.csv")).unwrap();
    let normal = rig.step(100_000, 5);
    rig.write("replay", 100.05);
    let active = rig.step(100_050, 5);
    assert_eq!(rig.status()["active"], true, "{}", rig.status());
    assert_overlay(
        &rig.controller.writer.packer.dbc,
        &normal,
        &active,
        &rig.config,
    );
    let expired = rig.step(100_650, 5);
    assert_eq!(rig.status()["reason"], "settings expired");
    rig.warning = true;
    rig.write("replay", 100.7);
    let warning = rig.step(100_700, 5);
    assert_eq!(rig.status()["reason"], "warning active");
    rig.warning = false;
    fs::remove_file(rig.command_path()).unwrap();
    let removed = rig.step(100_750, 5);
    assert_eq!(rig.status()["reason"], "command removed");
    assert_eq!(bytes(&normal), bytes(&expired));
    assert_eq!(bytes(&normal), bytes(&removed));
    for (case, frames) in [
        ("normal", normal),
        ("active", active),
        ("expired", expired),
        ("warning", warning),
        ("removed", removed),
    ] {
        for frame in frames {
            let hex = frame
                .data
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect::<String>();
            writeln!(sink, "{case},{:03x},{},{hex}", frame.address, frame.bus).unwrap();
        }
    }
}

#[test]
fn ccnc_offline_status_uses_only_fresh_owned_files() {
    let mut rig = Rig::new();
    let path = rig.controller.ccnc_debug.status_path.clone();
    assert!(read_status(&path, "first", 100.).unwrap().is_none());
    rig.write("first", 100.);
    rig.step(100_000, 5);
    assert!(read_status(&path, "first", 100.).unwrap().unwrap().active);
    assert!(read_status(&path, "second", 100.).unwrap().is_none());
    assert!(read_status(&path, "first", 99.9).unwrap().is_none());
    assert!(read_status(&path, "first", 100.7).unwrap().is_none());

    rig.speed = 1.;
    rig.step(100_050, 5);
    let stopped = read_status(&path, "first", 100.05).unwrap().unwrap();
    assert!(!stopped.active && stopped.paused);
    assert_eq!(stopped.reason, "vehicle moving");

    let link = path.with_extension("link");
    fs::hard_link(&path, &link).unwrap();
    assert_eq!(
        read_status(&path, "first", 100.05).unwrap_err().kind(),
        io::ErrorKind::PermissionDenied
    );
    fs::remove_file(&link).unwrap();
    symlink(&path, &link).unwrap();
    assert!(read_status(&link, "first", 100.05).is_err());
    fs::set_permissions(&path, fs::Permissions::from_mode(0o644)).unwrap();
    assert!(read_status(&path, "first", 100.05).is_err());
}

#[test]
fn only_confirmed_esc_standstill_acknowledges_the_scc_stop() {
    let mut rig = Rig::new();
    let bus = rig.state.config.bus.ecan;
    let mut writer = CanWriter::from_dbc(rig.controller.writer.packer.dbc.clone());
    for (tick, status) in [0, 1, 2, 3].into_iter().enumerate() {
        let fields = [("ESC_StdStillVal".into(), f64::from(status))].into();
        let mono_time = 1_000_000_000 + tick as u64 * 10_000_000;
        let frames = vec![writer.frame("TCS", bus, &fields, None).unwrap()];
        rig.state
            .update(&[Packet { mono_time, frames }], mono_time)
            .unwrap();
        assert_eq!(rig.state.scc_hold, status == 1);
    }
}
