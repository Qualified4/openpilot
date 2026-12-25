use super::{
    navigation::{Input, Output},
    parser_inputs::Channel,
    state::State,
    state_fields::{float32, timestamp},
    wire::Values,
    Error,
};
use openpilot_cereal::car_capnp::car_state;

pub struct NavigationData {
    hda: Option<Values>,
    position: Option<Values>,
    segment: Option<Values>,
    profile: Option<Values>,
    status: Option<Values>,
    profile_timestamp: u64,
    position_timestamp: u64,
    segment_timestamp: u64,
    segment_size: usize,
    hda_timestamp: u64,
    status_timestamp: u64,
    last_update: u64,
    pt_timeout: bool,
    alt_timeout: bool,
    hda_size: usize,
    status_size: usize,
    metric: bool,
}

impl NavigationData {
    pub fn input(&self) -> Input<'_> {
        Input {
            hda: self.hda.as_ref(),
            position: self.position.as_ref(),
            segment: self.segment.as_ref(),
            profile: self.profile.as_ref(),
            status: self.status.as_ref(),
            profile_timestamp: self.profile_timestamp,
            position_timestamp: self.position_timestamp,
            segment_timestamp: self.segment_timestamp,
            segment_size: self.segment_size,
            hda_timestamp: self.hda_timestamp,
            status_timestamp: self.status_timestamp,
            last_update: self.last_update,
            pt_timeout: self.pt_timeout,
            forward_motion: true,
            alt_timeout: self.alt_timeout,
            hda_size: self.hda_size,
            status_size: self.status_size,
            metric: self.metric,
        }
    }
}

pub fn data(state: &State) -> Result<NavigationData, Error> {
    Ok(NavigationData {
        hda: state.inputs.captured("hda_info_4a3")?,
        position: state.inputs.captured("navi_position_4b4")?,
        segment: state.inputs.captured("navi_segment_4b9")?,
        segment_size: state.inputs.pt.raw.get(&0x4b9).map_or(0, Vec::len),
        profile: state.inputs.captured("navi_profile_4be")?,
        status: state.inputs.captured("navi_status_380")?,
        profile_timestamp: timestamp(
            state,
            Channel::Pt,
            if state.navigation.wrapped || state.navigation.ev4 {
                "CANFD_NAVI_PROFILE_093"
            } else {
                "NEW_MSG_4BE"
            },
            None,
        ),
        position_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B4", None),
        segment_timestamp: timestamp(
            state,
            Channel::Pt,
            if state.navigation.ev4 {
                "CANFD_NAVI_SEGMENT_099"
            } else {
                "NEW_MSG_4B9"
            },
            None,
        ),
        hda_timestamp: timestamp(
            state,
            Channel::Pt,
            if state.navigation.wrapped || state.navigation.ev4 {
                "CANFD_HDA_INFO_364"
            } else {
                "HDA_INFO_4A3"
            },
            None,
        ),
        status_timestamp: timestamp(state, Channel::Alt, "CANFD_NAVI_STATUS_380", None),
        last_update: state.inputs.pt.last_update,
        pt_timeout: state.inputs.pt.bus_timeout(),
        alt_timeout: state
            .inputs
            .alt
            .as_ref()
            .is_some_and(openpilot_can::parser::Parser::bus_timeout),
        hda_size: state.inputs.pt.raw.get(&0x364).map_or(0, Vec::len),
        status_size: state
            .inputs
            .alt
            .as_ref()
            .and_then(|parser| parser.raw.get(&0x380))
            .map_or(0, Vec::len),
        metric: state.metric,
    })
}

pub fn update(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    camera: bool,
    canfd: bool,
    accel_rising: bool,
) -> Result<(), Error> {
    let data = data(state)?;
    let mut input = data.input();
    let car = ret.reborrow_as_reader();
    let speed = car.get_v_ego();
    input.forward_motion = car.get_gear_shifter()? != car_state::GearShifter::Reverse
        && speed.is_finite()
        && speed >= 0.;
    let changed = state.navigation.refresh(&state.settings)?;
    if canfd && state.navigation.params_counter == 0 {
        state.navigation_config = super::navigation::policy::Config::read(
            &state.settings,
            &mut state.navigation.camera_policy,
        )?;
    }
    if canfd
        && !state.navigation.wrapped
        && !state.navigation.ev4
        && state.navigation_config.section_control
    {
        // The PT parser can have received a frame before monitor registers
        // its capture. Check raw DLC independently of position availability.
        let dlc = |address| state.inputs.pt.raw.get(&address).map_or(0, Vec::len);
        state
            .navigation
            .stock_section
            .guard_input(&input, dlc(0x4a3), dlc(0x4b4), dlc(0x4be));
    }
    let mut output = Output {
        speed_limit: f64::from(ret.reborrow_as_reader().get_speed_limit()),
        ..Output::default()
    };
    let warning = (camera, output.speed_limit);
    let camera = if canfd {
        state.navigation.update_events(
            &input,
            &mut output,
            camera,
            state.navigation_config.section_control,
        )? || camera
    } else {
        camera
    };
    let context = super::navigation::policy::Context {
        accel_rising,
        gas_tap: if canfd {
            state
                .navigation_policy
                .gas_tap(ret.reborrow_as_reader().get_gas_pressed())
        } else {
            false
        },
        engaged: state.speedcam_engaged,
        cruise_kph: state.speedcam_v_cruise,
        v_ego: f64::from(ret.reborrow_as_reader().get_v_ego()),
        cluster_ratio: f64::from(ret.reborrow_as_reader().get_v_clu_ratio()),
    };
    let camera = if canfd {
        let camera = state.navigation_policy.camera(
            &mut state.navigation,
            &output,
            camera,
            warning,
            context,
            &state.navigation_config,
        )?;
        state.navigation_policy.bump(
            &mut state.navigation,
            &mut output,
            context,
            &state.navigation_config,
        );
        camera
    } else {
        camera
    };
    // Upstream runs the turn receiver before this cycle's vEgo * DT_CTRL integration.
    let turn_distance = state.navigation.total_distance;
    state.navigation.speed_limit(
        &mut output,
        &input,
        camera,
        f64::from(ret.reborrow_as_reader().get_v_ego()),
        changed,
    );
    if canfd {
        state.navigation_long_press = state.navigation_policy.decel_long_press(
            state.cruise_buttons.back().copied().unwrap_or(0),
            &state.navigation_config,
        );
        state.navigation_policy.section(
            &state.navigation,
            &mut output,
            context,
            state.navigation_long_press,
            &state.navigation_config,
        );
        state.navigation.publish_section(
            &input,
            &output,
            &state.navigation_config,
            camera,
            ret.reborrow(),
        )?;
        log_section(state);
        state.speedcam_gas_tok_consumed = state.navigation_policy.gas_consumed;
    }
    ret.set_speed_limit(float32(output.speed_limit)?);
    ret.set_speed_limit_distance(float32(output.speed_limit_distance)?);
    if canfd {
        ret.set_speed_bump_distance(float32(output.bump_distance)?);
        ret.set_school_zone_active(state.navigation.school_active);
        ret.set_vehicle_navi_active(output.active);
        ret.set_vehicle_navi_section_active(output.section_active);
        ret.set_vehicle_navi_speed(float32(output.speed)?);
        ret.set_vehicle_navi_available(output.available);
    }
    if state.navi_turn_supported() {
        let turn = state
            .navi_turn
            .update(state.inputs.pt.last_update, turn_distance);
        super::navigation::navi_turn::publish(&mut ret, turn);
        state.navi_turn.publish_junction(&mut ret);
        state.navi_turn.publish_curve(&mut ret, f64::from(speed));
        state.navi_turn.publish_route(&mut ret);
    }
    Ok(())
}

/// Carlog the section raise gate on change, without a schema field.
fn log_section(state: &mut State) {
    let nav = &mut state.navigation;
    let mut messages = Vec::new();
    if std::mem::take(&mut nav.reroute_restored) {
        messages.push(format!(
            "hyundai_section reroute=restored path={:?}",
            nav.route_path
        ));
    }
    if nav.raise_block != nav.raise_block_logged {
        nav.raise_block_logged = nav.raise_block;
        messages.push(format!(
            "hyundai_section raise_block={}",
            nav.raise_block.unwrap_or("none")
        ));
    }
    for message in messages {
        state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
            level: crate::query::DiagnosticLevel::Info,
            message,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{bus::CanBus, config::CarConfig, flags, state::CanSetup};
    use openpilot_can::{Frame, Packet};
    use openpilot_params::Params;
    use std::path::Path;

    #[test]
    fn r3_state_navigation_reads_dbc_timestamps_lengths_and_section_toggle() {
        // At 70 * 6.1 the status target is 427 m. Keep the original 10 m
        // profile as a negative control and also drive through a real match.
        for entry in [10, 427] {
            section_dbc_entry(entry);
        }
    }

    fn navigation_state(mode: &str, school: &str) -> (tempfile::TempDir, State) {
        let dir = tempfile::tempdir().unwrap();
        let settings = Params::open(dir.path(), "d").unwrap();
        for (key, value) in [
            ("VehicleNaviCanControl", mode),
            ("VehicleNaviSchoolZoneControl", school),
            ("VehicleNaviSectionAvgControl", "1"),
            ("AutoNaviSpeedSafetyFactor", "105"),
            ("VehicleSpeedCameraDistanceTime", "61"),
            ("AutoNaviSpeedCtrlEnd", "9"),
            ("AutoNaviSpeedDecelRate", "50"),
            ("VehicleSpeedCameraControlMode", "1"),
        ] {
            settings.put(key, value.as_bytes()).unwrap();
        }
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
        let mut s = State::new(
            config,
            settings,
            CanSetup {
                path: &dbc,
                fingerprints: &[],
                now_ns: 0,
            },
        )
        .unwrap();
        s.metric = true;
        s.speedcam_engaged = true;
        s.speedcam_v_cruise = 90.;
        for (name, key) in [
            ("HDA_INFO_4A3", "hda_info_4a3"),
            ("NEW_MSG_4B4", "navi_position_4b4"),
            ("NEW_MSG_4B9", "navi_segment_4b9"),
            ("NEW_MSG_4BE", "navi_profile_4be"),
        ] {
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
        (dir, s)
    }

    #[test]
    fn school_display_is_independent_of_control() {
        for (mode, school) in [("1", "0"), ("0", "0"), ("1", "1")] {
            let (_dir, mut s) = navigation_state(mode, school);
            let bus = s.inputs.pt.bus;
            let frame = |address, x: u64| Frame {
                address,
                bus,
                data: x.to_le_bytes().to_vec(),
            };
            for (k, camera, expected) in [
                (1, true, false),
                (2, true, true),
                (3, true, true),
                (4, false, false),
                (5, true, false),
            ] {
                let mut frames = vec![frame(0x4a3, (30 << 8) | (u64::from(camera) << 28))];
                if k == 2 {
                    // PROLONG type 16, offset 0, kind 7, (7 - 1) * 5 km/h.
                    frames.push(frame(0x4be, (16 << 54) | (8 << 48) | (7 << 4) | 7));
                }
                s.inputs
                    .pt
                    .update(&[Packet {
                        mono_time: k * 10_000_000,
                        frames,
                    }])
                    .unwrap();
                let mut msg = capnp::message::Builder::new_default();
                let mut car = msg.init_root::<car_state::Builder<'_>>();
                car.set_speed_limit(30.);
                car.set_v_ego(15.);
                update(&mut s, car.reborrow(), camera, true, false).unwrap();
                let r = car.into_reader();
                assert_eq!(
                    r.get_school_zone_active(),
                    expected,
                    "{mode}/{school} frame {k}"
                );
                let control = school == "1" && expected;
                assert_eq!(r.get_vehicle_navi_active(), control);
                assert_eq!(r.get_vehicle_navi_speed(), if control { 30. } else { 0. });
                assert_eq!(r.get_speed_limit_distance() > 0., camera);
            }
        }
    }

    fn section_dbc_entry(entry: u64) {
        let (_dir, mut s) = navigation_state("1", "0");
        let bus = s.inputs.pt.bus;
        for (k, dist, avg) in [
            (1u64, entry, 70u64),
            (2, 1995, 60),
            (3, 1995, 74),
            (4, 1995, 70),
            (5, 1995, 70),
        ] {
            let stamp = k * 10_000_000;
            let frame = |address, x: u64| Frame {
                address,
                bus,
                data: x.to_le_bytes().to_vec(),
            };
            s.inputs
                .pt
                .update(&[Packet {
                    mono_time: stamp,
                    frames: vec![
                        frame(1187, (70 << 8) | (2 << 27)),
                        frame(1204, avg << 21),
                        frame(1209, (1 << 22) | (8 << 13)),
                        frame(1214, (16 << 54) | (8 << 48) | (dist << 32) | (15 << 4)),
                    ],
                }])
                .unwrap();
            if k == 2 {
                s.navigation.total_distance = f64::from(u32::try_from(entry).unwrap()) + 1.;
            }
            if k == 5 {
                s.settings
                    .put_bool("VehicleNaviSectionAvgControl", false)
                    .unwrap();
                s.navigation.params_counter = 99;
            }
            let mut msg = capnp::message::Builder::new_default();
            let mut car = msg.init_root::<car_state::Builder<'_>>();
            car.set_speed_limit(70.);
            car.set_gear_shifter(car_state::GearShifter::Drive);
            car.set_v_ego(20.);
            car.set_v_clu_ratio(1.);
            update(&mut s, car.reborrow(), true, true, false).unwrap();
            let r = car.into_reader();
            assert_eq!(data(&s).unwrap().hda_timestamp, stamp);
            assert_eq!(r.get_vehicle_navi_speed(), 70.);
            assert!(r.get_vehicle_navi_section_active());
            if k > 1 {
                assert_eq!(r.get_speed_limit_distance(), 1.);
                assert_eq!(
                    r.get_vehicle_navi_camera_points().unwrap().len(),
                    u32::from(k != 5)
                );
                // A low average only lifts the floor after both targets pass.
                // A high average never publishes a cap below the base.
                assert!(!r.get_vehicle_navi_exclude_virtual1m());
                assert_eq!(
                    r.get_vehicle_navi_section_cap(),
                    match (k, entry) {
                        (2, 427) => 73.5 * 1.10,
                        (4, 427) => 77.,
                        _ => 0.,
                    }
                );
            }
        }
        // Re-enable section control and clear 0x4A3 warning (MapSource=0):
        // forward registered 4BE camera restores section cap 77.0 without 1 m exclusion.
        s.settings
            .put_bool("VehicleNaviSectionAvgControl", true)
            .unwrap();
        s.navigation.params_counter = 99;
        let frame = |address, x: u64| Frame {
            address,
            data: x.to_le_bytes().to_vec(),
            bus,
        };
        let stamp = 60_000_000u64;
        s.inputs
            .pt
            .update(&[Packet {
                mono_time: stamp,
                frames: vec![
                    frame(1187, 70 << 8),
                    frame(1204, 70 << 21),
                    frame(1209, (1 << 22) | (8 << 13)),
                    frame(1214, (16 << 54) | (8 << 48) | (1500 << 32) | (15 << 4)),
                ],
            }])
            .unwrap();
        let mut msg = capnp::message::Builder::new_default();
        let mut car = msg.init_root::<car_state::Builder<'_>>();
        car.set_speed_limit(70.);
        car.set_gear_shifter(car_state::GearShifter::Drive);
        car.set_v_ego(20.);
        car.set_v_clu_ratio(1.);
        update(&mut s, car.reborrow(), false, true, false).unwrap();
        let r = car.into_reader();
        assert!(r.get_speed_limit_distance() > 1.);
        assert!(!r.get_vehicle_navi_exclude_virtual1m());
        assert_eq!(r.get_vehicle_navi_section_cap(), 77.);
    }
}
