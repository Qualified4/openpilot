use super::{
    bus::{contains, Fingerprints},
    config::CarConfig,
    flags as f,
    limits::TorqueLimits,
    monitor::Monitor,
    navigation::Navigation,
    parameters::setting_int,
    parser_inputs::{Channel, Inputs},
    Error,
};
use crate::state_helpers::{Blinkers, SpeedFilter, SteeringPressed};
use capnp::message::{Builder, HeapAllocator};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};
use openpilot_params::Params;
use std::{
    collections::{BTreeMap, VecDeque},
    path::Path,
};

pub struct Capabilities {
    pub lfa_button: bool,
    pub alt_cruise_button: bool,
    pub alt_lfa_button: bool,
    pub gear: bool,
    pub alt_gear: bool,
    pub tpms: bool,
    pub local_time: bool,
}

pub struct CanSetup<'a> {
    pub path: &'a Path,
    pub fingerprints: &'a Fingerprints,
    pub now_ns: u64,
}

pub struct State {
    pub config: CarConfig,
    pub settings: Params,
    pub inputs: Inputs,
    pub monitor: Monitor,
    pub navigation: Navigation,
    pub navi_turn: super::navigation::navi_turn::NaviTurn,
    pub vehicle_gps: super::vehicle_gps::VehicleGps,
    pub navigation_policy: super::navigation::policy::Policy,
    pub navigation_config: super::navigation::policy::Config,
    pub navigation_long_press: bool,
    pub soft_hold: i16,
    pub speedcam_engaged: bool,
    pub speedcam_v_cruise: f64,
    pub speedcam_gas_tok_consumed: bool,
    /// Fresh cluster speed-limit sign from CCNC 0x162 SPEEDLIMIT (km/h; 0 = blank/stale).
    pub cluster_speed_limit_kph: f64,
    pub out: Builder<HeapAllocator>,
    pub metric: bool,
    pub main_enabled: bool,
    pub manual_main_off: bool,
    pub gear_shifter: GearShifter,
    pub limits: TorqueLimits,
    pub speed_filter: SpeedFilter,
    pub cluster_filter: SpeedFilter,
    pub blinkers: Blinkers,
    pub steering_pressed: SteeringPressed,
    pub steering_touch: super::steering_touch::SteeringTouch,
    pub stalks: super::stalks::Stalks,
    pub cluster_speed: f64,
    pub cluster_counter: u32,
    pub cluster_seen: bool,
    pub cruise_buttons: VecDeque<u8>,
    pub main_buttons: VecDeque<u8>,
    pub paddle: u8,
    /// Frames a released paddle still counts as held (carrot `paddle_hold_frames`).
    pub paddle_hold: u8,
    /// carrot PR580 restart hand-over (`_update_stock_adopt`).
    pub stock_adopt: super::stock_adopt::StockAdopt,
    pub buttons_counter: f64,
    pub main_mode: bool,
    pub acc_mode: f64,
    pub lfa_icon: f64,
    pub bsm_channel: Option<Channel>,
    pub front_bsm_channel: Option<Channel>,
    pub steering_rate: Option<(u64, f64, f64)>,
    pub trailer_connected: bool,
    pub trailer_count: u32,
    pub avh_latched: bool,
    pub avh_grace: u32,
    pub scc_hold: bool,
    /// Comma Pedal sensor state and OEM cruise blocking (Ray EV adapter).
    pub pedal: super::pedal::State,
    pub pedal_cruise_blocked: bool,
    pub gear_values: BTreeMap<i64, String>,
    pub capabilities: Capabilities,
    pub time_zone: Option<&'static str>,
    pub zone: Option<super::local_time::Zone>,
}

impl State {
    pub fn new(config: CarConfig, settings: Params, can: CanSetup<'_>) -> Result<Self, Error> {
        let CanSetup {
            path,
            fingerprints,
            now_ns,
        } = can;
        let mut inputs = Inputs::new(path, &config, now_ns)?;
        super::diagnostics::constructor(&mut inputs, config.flags & f::CANFD != 0);
        let monitor = Monitor::new(&config, &settings)?;
        let mut navigation = Navigation::new(
            config.candidate == "KIA_PV5",
            config.candidate == "KIA_EV4",
            &settings,
        )?;
        let main_enabled = setting_int(&settings, "AutoEngage")? == 2;
        let (gear_message, gear_signal) = if config.flags & f::CANFD != 0 {
            (config.gear_message(), "GEAR")
        } else if config.flags & (f::HYBRID | f::EV) != 0 {
            ("ELECT_GEAR", "Elect_Gear_Shifter")
        } else if config.flags & f::CLUSTER_GEARS != 0 {
            ("CLU15", "CF_Clu_Gear")
        } else if config.flags & f::TCU_GEARS != 0 {
            ("TCU12", "CUR_GR")
        } else if config.flags & f::FCEV != 0 {
            ("EMS20", "HYDROGEN_GEAR_SHIFTER")
        } else {
            ("LVR12", "CF_Lvr_Gear")
        };
        let address = inputs.pt.dbc.message(gear_message)?.address;
        let gear_values = inputs
            .pt
            .dbc
            .definitions()?
            .get(&address)
            .and_then(|signals| signals.get(gear_signal))
            .cloned()
            .ok_or_else(|| Error::Signal(gear_signal.into()))?;
        let capabilities = Capabilities {
            lfa_button: contains(fingerprints, 0, 0x391),
            alt_cruise_button: contains(fingerprints, 0, 0x3ef),
            alt_lfa_button: contains(fingerprints, 0, 0x416),
            gear: contains(fingerprints, config.bus.ecan, 69),
            alt_gear: contains(fingerprints, config.bus.ecan, 64),
            tpms: contains(fingerprints, config.bus.ecan, 0x3a0),
            local_time: contains(fingerprints, config.bus.ecan, 1264),
        };
        let limits = TorqueLimits::new(&config.candidate, config.flags);
        let mut out = Builder::new_default();
        out.init_root::<car_state::Builder>();
        let navigation_config =
            super::navigation::policy::Config::read(&settings, &mut navigation.camera_policy)?;
        let stock_adopt = super::stock_adopt::StockAdopt::new(
            config.flags & f::CANFD != 0
                && config.flags & f::CAMERA_SCC != 0
                && config.longitudinal,
        );
        Ok(Self {
            config,
            settings,
            inputs,
            monitor,
            navigation_config,
            navigation,
            vehicle_gps: super::vehicle_gps::VehicleGps::default(),
            navigation_policy: super::navigation::policy::Policy::default(),
            navi_turn: Default::default(),
            navigation_long_press: false,
            soft_hold: 0,
            speedcam_engaged: false,
            speedcam_v_cruise: 0.,
            speedcam_gas_tok_consumed: false,
            cluster_speed_limit_kph: 0.,
            out,
            metric: false,
            main_enabled,
            manual_main_off: false,
            gear_shifter: GearShifter::Drive,
            limits,
            speed_filter: SpeedFilter::new()?,
            cluster_filter: SpeedFilter::new()?,
            blinkers: Blinkers::default(),
            steering_pressed: SteeringPressed::default(),
            steering_touch: super::steering_touch::SteeringTouch::default(),
            stalks: super::stalks::Stalks::default(),
            cluster_speed: 0.,
            cluster_counter: 20,
            cluster_seen: false,
            cruise_buttons: VecDeque::from([0; 8]),
            main_buttons: VecDeque::from([0; 8]),
            paddle: 0,
            paddle_hold: 0,
            stock_adopt,
            buttons_counter: 0.,
            main_mode: false,
            acc_mode: 0.,
            lfa_icon: 0.,
            bsm_channel: None,
            front_bsm_channel: None,
            steering_rate: None,
            trailer_connected: false,
            trailer_count: 0,
            avh_latched: false,
            avh_grace: 0,
            scc_hold: false,
            pedal: super::pedal::State::default(),
            pedal_cruise_blocked: true,
            gear_values,
            capabilities,
            time_zone: None,
            zone: None,
        })
    }

    pub fn navi_turn_supported(&self) -> bool {
        super::navigation::navi_turn::supported(
            self.config.flags & f::CANFD != 0,
            self.navigation.wrapped,
            self.navigation.ev4,
        )
    }

    pub fn commit(&mut self, reader: car_state::Reader<'_>) -> Result<(), Error> {
        // set_root on a kept Builder leaves the old root in its arena, so card grew
        // by two CarStates a frame (~5 MB/min) until selfdrived's lowMemory.
        let mut out = Builder::new_default();
        out.set_root(reader)?;
        self.out = out;
        Ok(())
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        self.inputs.update(packets)?;
        if self.navi_turn_supported() {
            self.navi_turn.ingest(packets, self.config.bus.ecan);
        }
        self.monitor
            .update(&mut self.inputs, &self.config, &self.settings, now)?;
        let mut message = Builder::new_default();
        let mut ret = message.init_root::<car_state::Builder>();
        if self.config.flags & f::CANFD != 0 {
            super::state_canfd::update(self, ret.reborrow(), now)?;
        } else {
            super::state_legacy::update(self, ret.reborrow(), now)?;
        }
        let [valid, timeout] = self.inputs.validity();
        ret.set_can_valid(valid);
        ret.set_can_timeout(timeout);
        if super::vehicle_gps::supported(&self.inputs.pt.dbc) {
            let stamp = self
                .inputs
                .pt
                .states
                .get(&0x374)
                .and_then(|s| s.timestamps.back())
                .copied()
                .unwrap_or(0);
            let raw = self
                .inputs
                .pt
                .raw
                .get(&0x374)
                .map_or(&[][..], Vec::as_slice);
            // Not v_ego: its filter goes below zero at a stop, and that is no speed.
            let speed = f64::from(ret.reborrow_as_reader().get_v_ego_raw());
            let reverse = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Reverse;
            self.vehicle_gps
                .update(
                    self.inputs.pt.last_update,
                    stamp,
                    self.inputs.pt.bus_timeout(),
                    raw,
                    speed,
                    reverse,
                )
                .write(ret.reborrow().init_vehicle_gps());
        }
        let mut cluster = ret.reborrow_as_reader().get_v_ego_cluster();
        if cluster == 0. && !self.cluster_seen {
            cluster = ret.reborrow_as_reader().get_v_ego();
        } else {
            self.cluster_seen = true;
        }
        ret.set_v_ego_cluster(cluster);
        let mut cruise = ret.reborrow().get_cruise_state()?;
        if cruise.reborrow_as_reader().get_speed_cluster() == 0. {
            let speed = cruise.reborrow_as_reader().get_speed();
            cruise.set_speed_cluster(speed);
        }
        let enabled = crate::state_helpers::button_enable(
            self.config.pcm,
            ret.reborrow_as_reader().get_button_events()?,
        )?;
        ret.set_button_enable(enabled);
        self.commit(ret.into_reader())?;
        Ok(message)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{bus::CanBus, flags};

    fn canfd_state(dir: &Path) -> State {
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
        let can = CanSetup {
            path: &dbc,
            fingerprints: &[],
            now_ns: 0,
        };
        State::new(config, Params::open(dir, "d").unwrap(), can).unwrap()
    }

    fn hda_tick(state: &mut State, now: u64, country: Option<u16>) -> bool {
        // Keep ECAN live so only the HDA message age can expire.
        let bus = state.config.bus.ecan;
        let mut frames = vec![openpilot_can::Frame {
            address: 0x4b4,
            bus,
            data: vec![0; 8],
        }];
        if let Some(country) = country {
            frames.push(openpilot_can::Frame {
                address: 0x4a3,
                bus,
                // DBC: CountryCode starts at bit 16, TunnelExist at bit 38.
                data: ((u64::from(country) << 16) | (1 << 38))
                    .to_le_bytes()
                    .to_vec(),
            });
        }
        let message = state
            .update(
                &[Packet {
                    mono_time: now,
                    frames,
                }],
                now,
            )
            .unwrap();
        message
            .get_root_as_reader::<car_state::Reader>()
            .unwrap()
            .get_navi_tunnel()
    }

    #[test]
    fn late_hda_waits_for_country_and_tunnel_tracks_fresh_receipts() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = canfd_state(dir.path());
        assert!(state.inputs.pt.states[&0x4a3].ignore_alive);
        state.settings.put_bool("ControlsReady", true).unwrap();
        state.monitor.count = 121;
        assert!(!hda_tick(&mut state, 10_000_000, None));
        assert!(!state.inputs.captures.contains_key("hda_info_4a3"));
        assert!(!hda_tick(&mut state, 20_000_000, None));
        assert!(state.inputs.captures.contains_key("hda_info_4a3"));
        assert_eq!(state.inputs.captured_stamp("hda_info_4a3"), 0);
        assert!(state.time_zone.is_none() && state.zone.is_none());

        let now = 30_000_000;
        assert!(hda_tick(&mut state, now, Some(410)));
        assert_eq!(state.time_zone, Some("Asia/Seoul"));
        assert!(state.zone.is_some());
        assert!(hda_tick(&mut state, now + 1_000_000_000, None));
        assert!(!hda_tick(&mut state, now + 1_000_000_001, None));
        assert!(hda_tick(&mut state, now + 1_200_000_000, Some(0)));
        assert_eq!(state.time_zone, Some("Asia/Seoul"));
    }

    #[test]
    fn unset_hda_countries_wait_for_seoul_and_cannot_override_it() {
        for unset in [0, 1023] {
            let dir = tempfile::tempdir().unwrap();
            let mut state = canfd_state(dir.path());
            state.settings.put_bool("ControlsReady", true).unwrap();
            state.monitor.count = 121;
            hda_tick(&mut state, 10_000_000, Some(unset));
            hda_tick(&mut state, 20_000_000, None);
            assert!(state.time_zone.is_none() && state.zone.is_none());
            hda_tick(&mut state, 30_000_000, Some(410));
            assert_eq!(state.time_zone, Some("Asia/Seoul"));
            assert!(state.zone.is_some());
            hda_tick(&mut state, 40_000_000, Some(unset));
            assert_eq!(state.time_zone, Some("Asia/Seoul"));
            assert!(state.zone.is_some());
        }
    }

    #[test]
    fn committing_every_frame_keeps_the_state_builder_one_car_state_large() {
        // Given a CAN-FD Sonata state and a CarState with lists, like card's 100 Hz loop.
        let dir = tempfile::tempdir().unwrap();
        let mut state = canfd_state(dir.path());
        let mut frame = Builder::new_default();
        let mut car = frame.init_root::<car_state::Builder>();
        car.set_v_ego(20.);
        car.reborrow().init_button_events(4);
        state.commit(frame.get_root_as_reader().unwrap()).unwrap();
        let one = state.out.size_in_words();

        // When card commits it two times a frame for one minute.
        for _ in 0..12_000 {
            state.commit(frame.get_root_as_reader().unwrap()).unwrap();
        }

        // Then the builder still holds one CarState, not one per commit.
        assert_eq!(state.out.size_in_words(), one);
        let out = state.out.get_root_as_reader::<car_state::Reader>().unwrap();
        assert_eq!(out.get_v_ego(), 20.);
        assert_eq!(out.get_button_events().unwrap().len(), 4);
    }

    #[test]
    fn the_cars_position_stays_valid_at_a_stop() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = canfd_state(dir.path());
        if !super::super::vehicle_gps::supported(&state.inputs.pt.dbc) {
            return;
        }
        let dbc_path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let wheel_def = state.inputs.pt.dbc.message("WHEEL_SPEEDS").unwrap().clone();
        let pos_def = state
            .inputs
            .pt
            .dbc
            .message(super::super::vehicle_gps::MESSAGE)
            .unwrap()
            .clone();
        let mut writer = super::super::wire::CanWriter::new(&dbc_path).unwrap();

        let mut below = false;
        let mut now: u64 = 1_000_000_000;
        let mut lat = 37.5;
        let mut step_speed = |i: usize, kph: f64| {
            now += 10_000_000;
            let mut wheel_vals = super::super::wire::Values::new();
            for s in [
                "WHEEL_SPEED_1",
                "WHEEL_SPEED_2",
                "WHEEL_SPEED_3",
                "WHEEL_SPEED_4",
            ] {
                wheel_vals.insert(s.into(), kph);
            }
            let wheel_frame = writer
                .frame(&wheel_def.name, state.config.bus.ecan, &wheel_vals, None)
                .unwrap();
            let mut frames = vec![wheel_frame];
            if i % 100 == 0 {
                if kph > 0. {
                    lat += 0.00005;
                }
                let mut pos_vals = super::super::wire::Values::new();
                pos_vals.insert("LATITUDE".into(), lat);
                pos_vals.insert("LONGITUDE".into(), 127.0);
                frames.push(
                    writer
                        .frame(&pos_def.name, state.config.bus.ecan, &pos_vals, None)
                        .unwrap(),
                );
            }
            let msg = state
                .update(&[Packet { mono_time: now, frames }], now)
                .unwrap();
            let cs = msg.get_root_as_reader::<car_state::Reader>().unwrap();
            (
                cs.get_v_ego(),
                cs.get_v_ego_raw(),
                cs.get_vehicle_gps().unwrap().get_valid(),
            )
        };
        // Warm up vehicle_gps acceptance (needs >=3 samples at 1 Hz) and wheel speed filter.
        for i in 0..300 {
            step_speed(i, 20.);
        }
        // Decelerate to 0 km/h and hold stop: filtered v_ego dips below 0,
        // while vehicle_gps uses v_ego_raw (>= 0) and stays valid.
        for (j, kph) in (0..20)
            .rev()
            .map(f64::from)
            .chain(std::iter::repeat_n(0., 100))
            .enumerate()
        {
            let (v_ego, v_ego_raw, valid) = step_speed(300 + j, kph);
            below |= v_ego < 0.;
            assert!(
                valid,
                "step {}, kph {kph}, v_ego={v_ego}, v_ego_raw={v_ego_raw}",
                300 + j
            );
        }
        assert!(below, "expected v_ego filter to dip below 0 during stop");
    }
}
