use super::{
    flags as f,
    parser_inputs::Channel,
    state::State,
    state_fields::{self, float32, int16},
    wire::get,
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

pub(super) fn pt(state: &mut State, input: (&str, &str), now: u64) -> Result<f64, Error> {
    state.inputs.signal(Channel::Pt, input.0, input.1, now)
}

pub fn update(state: &mut State, mut ret: car_state::Builder<'_>, now: u64) -> Result<(), Error> {
    let flags = state.config.flags;
    let observation = state.steering_touch.update_parser(&mut state.inputs.pt)?;
    let mut touch = ret.reborrow().init_steering_touch();
    if let Some(observation) = observation {
        touch.set_available(observation.available);
        touch.set_valid(observation.valid);
        touch.set_touched(observation.touched);
        touch.set_sample_mono_time(observation.sample_mono_time);
        touch.set_raw_status(observation.raw_status);
        touch.set_raw_touch1(observation.raw_touch1);
        touch.set_raw_touch2(observation.raw_touch2);
    }

    let brake = super::fd_powertrain::update(state, ret.reborrow(), now)?;
    state_fields::wheels(
        state,
        ret.reborrow(),
        (
            "WHEEL_SPEEDS",
            [
                "WHEEL_SPEED_1",
                "WHEEL_SPEED_2",
                "WHEEL_SPEED_3",
                "WHEEL_SPEED_4",
            ],
        ),
        now,
    )?;
    let lamp = state
        .inputs
        .fresh_values(Channel::Pt, "BRAKE_LIGHT_412", 8, 300_000_000)?;
    let lamp_on = lamp.is_some_and(|values| values.get("STOP_LAMP") == Some(&1.));
    ret.set_brake_lights(
        brake
            || pt(state, ("TCS", "BrakeLight"), now)? == 1.
            || lamp_on
            || ret.reborrow_as_reader().get_a_ego() < -0.5,
    );
    if let Some(imu) = state
        .inputs
        .fresh_values(Channel::Pt, "IMU_01_10MS", 32, 150_000_000)?
    {
        ret.set_yaw_rate(float32(get(&imu, "IMU_YawRtVal")?.to_radians())?);
        let accel = f64::from(ret.reborrow_as_reader().get_a_ego());
        ret.set_slope_accel(float32(get(&imu, "IMU_LongAccelVal")? * 9.80665 - accel)?);
    }
    const STEERING: &str = "STEERING_SENSORS";
    let magnitude = pt(state, (STEERING, "STEERING_RATE"), now)?;
    let rate = if let Some(values) =
        state
            .inputs
            .fresh_values(Channel::Pt, STEERING, 16, 150_000_000)?
    {
        let stamp = state_fields::timestamp(state, Channel::Pt, STEERING, None);
        let angle = -get(&values, "STEERING_ANGLE")?;
        let (previous_stamp, previous_angle, sign) = state.steering_rate.unwrap_or((0, angle, 0.));
        let mut direction = sign;
        if stamp > previous_stamp {
            let delta = angle - previous_angle;
            if stamp - previous_stamp > 150_000_000 {
                direction = 0.;
            } else if delta.abs() > 1e-3 {
                direction = delta.signum();
            }
            state.steering_rate = Some((stamp, angle, direction));
        }
        magnitude * direction
    } else {
        state.steering_rate = None;
        0.
    };
    ret.set_steering_rate_deg(float32(rate)?);
    let angle = if flags & f::ANGLE_CONTROL != 0 {
        pt(state, ("MDPS", "STEERING_ANGLE_2"), now)?
    } else {
        pt(state, ("STEERING_SENSORS", "STEERING_ANGLE"), now)?
    };
    ret.set_steering_angle_deg(float32(-angle)?);
    let previous_trailer = state.trailer_connected;
    let trailer = state
        .inputs
        .captured("trailer_status")?
        .is_some_and(|data| {
            data.get("TRAILER_CONNECTED")
                .is_some_and(|value| *value != 0.)
        });
    if trailer {
        state.trailer_count = 0;
        state.trailer_connected = true;
    } else if state.trailer_connected {
        state.trailer_count += 1;
        if state.trailer_count > 500 {
            state.trailer_connected = false;
        }
    } else {
        state.trailer_count = 0;
    }
    ret.set_trailer_connected(state.trailer_connected);
    if state.trailer_connected != previous_trailer {
        state.inputs.diagnostics.prints.push(format!(
            "[TRAILER_DEBUG] connected={} timeout={}",
            if state.trailer_connected {
                "True"
            } else {
                "False"
            },
            state.trailer_count
        ));
    }
    ret.set_steering_torque(float32(pt(state, ("MDPS", "STEERING_COL_TORQUE"), now)?)?);
    ret.set_steering_torque_eps(float32(pt(state, ("MDPS", "STEERING_OUT_TORQUE"), now)?)?);
    let pressed =
        f64::from(ret.reborrow_as_reader().get_steering_torque()).abs() > state.limits.threshold;
    ret.set_steering_pressed(state.steering_pressed.update(pressed, 5));
    ret.set_steer_fault_temporary(
        pt(state, ("MDPS", "LKA_FAULT"), now)? != 0.
            || pt(state, ("MDPS", "LFA2_FAULT"), now)? != 0.,
    );
    let stalk_sample = match state.inputs.captured("blinker_stalks")? {
        Some(data) => Some([
            get(&data, "LEFT_BLINKER")? != 0.,
            get(&data, "RIGHT_BLINKER")? != 0.,
            get(&data, "LEFT_BLINKER_TAP")? != 0.,
            get(&data, "RIGHT_BLINKER_TAP")? != 0.,
        ]),
        None => None,
    };
    let [lever, left_count, right_count] = state.stalks.update(stalk_sample);
    ret.set_blinker_lever(lever);
    ret.set_left_blinker_stalk_count(left_count);
    ret.set_right_blinker_stalk_count(right_count);
    let blink = state
        .inputs
        .captured("blinkers")?
        .or(state.inputs.captured("blinkers_alt")?);
    if let Some(data) = blink {
        let lamps = [
            get(&data, "LEFT_LAMP")? != 0. || get(&data, "LEFT_LAMP_ALT")? != 0.,
            get(&data, "RIGHT_LAMP")? != 0. || get(&data, "RIGHT_LAMP_ALT")? != 0.,
        ];
        let blink = state.blinkers.lamp(50, lamps[0], lamps[1]);
        ret.set_left_blinker(blink[0]);
        ret.set_right_blinker(blink[1]);
        ret.set_blinker_lamp(if lamps[0] {
            1
        } else if lamps[1] {
            2
        } else {
            0
        });
    }
    if state.config.bsm {
        const FRONT_BSD: &str = "BLINDSPOTS_FRONT_CORNER_1";
        if state.front_bsm_channel.is_none() {
            state.front_bsm_channel = [Channel::Pt, Channel::Cam]
                .into_iter()
                .find(|channel| state_fields::timestamp(state, *channel, FRONT_BSD, None) > 0);
        }
        if let Some(channel) = state.bsm_channel {
            let left =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FL_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_FOUR",
                        now,
                    )?;
            let right =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FR_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_FOUR",
                        now,
                    )?;
            ret.set_left_blindspot(left > 0.);
            ret.set_right_blindspot(right > 0.);
            // carrot rear_gap.tbt_bsd_inputs: fresh OEM right BSD only, for the
            // optional TBT physical-indicator trigger.
            let latest = state
                .inputs
                .pt
                .last_update
                .max(state.inputs.cam.last_update);
            let available = state.inputs.message_fresh(
                channel,
                "BLINDSPOTS_REAR_CORNERS",
                24,
                latest,
                150_000_000,
            );
            ret.set_tbt_rear_inputs_available(available);
            ret.set_tbt_right_rear_blocked(!available || right != 0.);
        } else if state.inputs.pt.seen_addresses.contains(&442) {
            state.bsm_channel = Some(Channel::Pt);
            state
                .inputs
                .diagnostics
                .prints
                .push("######## BSM in ECAN".into());
        } else if state.inputs.cam.seen_addresses.contains(&442) {
            state.bsm_channel = Some(Channel::Cam);
            state
                .inputs
                .diagnostics
                .prints
                .push("######## BSM in CAM".into());
        }
        if let Some(channel) = state.front_bsm_channel {
            let values = state
                .inputs
                .fresh_values(channel, FRONT_BSD, 16, 150_000_000)?;
            let blocked = ["INDICATOR_LEFT", "INDICATOR_RIGHT"].map(|name| {
                values
                    .as_ref()
                    .and_then(|values| values.get(name))
                    .is_none_or(|value| *value != 0.)
            });
            let current = ret.reborrow_as_reader();
            let left = current.get_left_blindspot() || blocked[0];
            let right = current.get_right_blindspot() || blocked[1];
            let tbt = current.get_tbt_right_rear_blocked() || blocked[1];
            ret.set_left_blindspot(left);
            ret.set_right_blindspot(right);
            ret.set_tbt_right_rear_blocked(tbt);
        }
    }
    let previous_main = super::fd_buttons::main(state, now)?;
    super::fd_cruise::update(state, ret.reborrow(), now)?;
    super::fd_corner::update(state, ret.reborrow())?;
    let mut camera = false;
    if let Some(data) = state.inputs.captured("hda_info_4a3")? {
        let mut limit = get(&data, "SPEED_LIMIT")?;
        if !state.metric {
            limit *= 1.609344;
        }
        ret.set_speed_limit(float32(if limit < 255. { limit } else { 0. })?);
        camera = get(&data, "MapSource")?.trunc() == 2.;
        // The first HDA frames can still contain an unset CountryCode.
        if state.time_zone.is_none() && state.inputs.captured_stamp("hda_info_4a3") > 0 {
            let country = get(&data, "CountryCode")?.to_i32().ok_or(Error::Numeric)?;
            if let Some(zone) = super::local_time::country_zone(country) {
                state.zone = Some(super::local_time::Zone::load(zone)?);
                state.time_zone = Some(zone);
            }
        }
    }
    if state.navigation.wrapped {
        let data = super::state_navigation::data(state)?;
        camera = state.navigation.pv5_camera_warning(&data.input())?;
    }
    ret.set_navi_tunnel(fresh_hda_4a3_tunnel(&state.inputs, now)?);
    ret.set_navi_toll(fresh_hda_4a3_toll(&state.inputs, now)?);
    ret.set_parking_proximity(fresh_spas1_parking_proximity(&state.inputs, now));
    ret.set_parking_zones(fresh_spas1_parking_zones(&state.inputs, now));
    let (fcw, aeb) = fresh_stock_alerts(&state.inputs, now)?;
    ret.set_stock_fcw(fcw);
    ret.set_stock_aeb(aeb);
    state.cluster_speed_limit_kph =
        fresh_ccnc_0x162_cluster_speed_limit(&state.inputs, now, state.metric)?;
    let step = if state.capabilities.gear {
        pt(state, ("GEAR", "GEAR_STEP"), now)?
    } else {
        0.
    };
    ret.set_gear_step(int16(step)?);
    if (1..=8).contains(&ret.reborrow_as_reader().get_gear_step())
        && ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Unknown
    {
        ret.set_gear_shifter(GearShifter::Drive);
    }
    if state.capabilities.alt_gear {
        let step = int16(pt(state, ("GEAR_ALT", "GEAR_STEP"), now)?)?;
        let gv80 = state.config.candidate == "GENESIS_GV80";
        let drive = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Drive;
        ret.set_gear_step(if gv80 && (!drive || !(1..=8).contains(&step)) {
            0
        } else {
            step
        });
    }
    let lanes = state
        .inputs
        .captured("cam_0x2a4")?
        .or(state.inputs.captured("cam_0x362")?);
    // carrot lane_line_time: the exact cached OEM lane description's time.
    ret.set_lane_line_info_mono_time(if state.inputs.captured("cam_0x2a4")?.is_some() {
        state.inputs.captured_stamp("cam_0x2a4")
    } else if lanes.is_some() {
        state.inputs.captured_stamp("cam_0x362")
    } else {
        0
    });
    if let Some(data) = lanes {
        ret.set_left_lane_line(int16(
            get(&data, "LEFT_LANE_COLOR")? * 10. + get(&data, "LEFT_LANE_TYPE")?,
        )?);
        ret.set_right_lane_line(int16(
            get(&data, "RIGHT_LANE_COLOR")? * 10. + get(&data, "RIGHT_LANE_TYPE")?,
        )?);
    }
    if flags & f::EV != 0 {
        if let Some(data) = state.inputs.captured("manual_speed_limit_assist")? {
            ret.reborrow()
                .get_cruise_state()?
                .set_non_adaptive(get(&data, "MSLA_ENABLED")? == 1.);
        }
    }
    if state.capabilities.local_time {
        if let Some(zone) = &state.zone {
            state
                .inputs
                .signal(Channel::Pt, "LOCAL_TIME", "YEAR", now)?;
            if let Some(value) = super::local_time::timestamp(
                zone,
                &state.inputs.values(Channel::Pt, "LOCAL_TIME")?,
            )? {
                ret.set_datetime(value);
            }
        }
    }
    ret.set_acc_faulted(pt(state, ("TCS", "ACCEnable"), now)? != 0.);
    let speed = pt(state, ("CRUISE_BUTTONS_ALT", "CLU_SPEED"), now)? / 3.6;
    state_fields::cluster_speed(state, ret.reborrow(), speed)?;
    let events = super::fd_buttons::events(state, previous_main, now)?;
    let accel_rising = events
        .iter()
        .any(|(pressed, kind)| *pressed && *kind == car_state::button_event::Type::AccelCruise);
    super::state_navigation::update(state, ret.reborrow(), camera, true, accel_rising)?;
    let events = state
        .navigation_policy
        .filter_buttons(events, state.navigation_long_press);
    state_fields::button_list(ret, &events)
}

/// Maximum age for `0x4A3 HDA_INFO_4A3` (5 Hz) before `naviTunnel` clears on reception loss.
const HDA_INFO_4A3_MAX_AGE_NS: u64 = 1_000_000_000;
/// Maximum age for `0x165 SPAS1` parking ultrasonic frame before proximity clears immediately.
const SPAS1_MAX_AGE_NS: u64 = 1_000_000_000;
fn fresh_stock_alerts(
    inputs: &super::parser_inputs::Inputs,
    now: u64,
) -> Result<(bool, bool), Error> {
    // At 20 Hz, allow six frame periods. FCA_ICON blinks during a sustained warning.
    if !inputs.message_fresh(Channel::Cam, "ADRV_0x161", 32, now, 300_000_000) {
        return Ok((false, false));
    }
    let alert = inputs.cam.signal("ADRV_0x161", "ALERTS_1")?;
    Ok(((1.0..=5.0).contains(&alert), (11.0..=15.0).contains(&alert)))
}

/// Maximum age for `0x162 CCNC_0x162` (cam bus) cluster speed-limit sign.
const CCNC_0X162_MAX_AGE_NS: u64 = 1_000_000_000;

fn fresh_ccnc_0x162_cluster_speed_limit(
    inputs: &super::parser_inputs::Inputs,
    now: u64,
    metric: bool,
) -> Result<f64, Error> {
    // joongyu01 5b3e53d77: road-limit sign the cluster shows (CCNC 0x162 SPEEDLIMIT).
    // 0x4A3 carries no road limit on LinkClass 0/5 roads, so fall back to this fresh sign.
    if !inputs.message_fresh(Channel::Cam, "CCNC_0x162", 32, now, CCNC_0X162_MAX_AGE_NS) {
        return Ok(0.);
    }
    let data = inputs.values(Channel::Cam, "CCNC_0x162")?;
    let raw = data.get("SPEEDLIMIT").copied().unwrap_or(0.);
    Ok(if raw > 0. && raw < 255. {
        if metric {
            raw
        } else {
            raw * 1.609344
        }
    } else {
        0.
    })
}

fn fresh_hda_4a3_tunnel(inputs: &super::parser_inputs::Inputs, now: u64) -> Result<bool, Error> {
    if !inputs.message_fresh(Channel::Pt, "HDA_INFO_4A3", 8, now, HDA_INFO_4A3_MAX_AGE_NS) {
        return Ok(false);
    }
    let data = inputs.values(Channel::Pt, "HDA_INFO_4A3")?;
    Ok(data.get("TunnelExist").is_some_and(|value| *value == 1.))
}

fn fresh_hda_4a3_toll(inputs: &super::parser_inputs::Inputs, now: u64) -> Result<bool, Error> {
    if !inputs.message_fresh(Channel::Pt, "HDA_INFO_4A3", 8, now, HDA_INFO_4A3_MAX_AGE_NS) {
        return Ok(false);
    }
    let data = inputs.values(Channel::Pt, "HDA_INFO_4A3")?;
    Ok(data.get("TollExist").is_some_and(|value| *value == 1.))
}

/// Decodes 8 ultrasonic parking zones from CAN-FD `0x165 SPAS1` payload (strict DLC 24):
/// `byte[5]`, `byte[6]`, `byte[7]`, `byte[15]`, each split into `b & 0x07` and `(b >> 3) & 0x07`.
/// Returns `1..=3` (max active proximity), `5` (sensors on & clear), or `0` (sensors off / invalid).
pub(crate) fn decode_spas1_parking_proximity(raw: &[u8]) -> u8 {
    if raw.len() != 24 {
        return 0;
    }
    let mut max_level = 0_u8;
    let mut any_active_clear = false;
    for idx in [5usize, 6, 7, 15] {
        let b = raw[idx];
        for zone in [b & 0x07, (b >> 3) & 0x07] {
            match zone {
                1..=3 => max_level = max_level.max(zone),
                5 => any_active_clear = true,
                _ => {}
            }
        }
    }
    if max_level > 0 {
        max_level
    } else if any_active_clear {
        5
    } else {
        0
    }
}

/// Packs the ten ultrasonic zones of `0x165 SPAS1` as received, 3 bits each from bit 0: front
/// left/centre/right, rear left/centre/right, side front left/right, side rear left/right.
/// For the display only. 0 when the payload is not 24 bytes long.
pub(crate) fn decode_spas1_parking_zones(raw: &[u8]) -> u32 {
    if raw.len() != 24 {
        return 0;
    }
    [5_usize, 6, 7, 15, 17]
        .iter()
        .enumerate()
        .fold(0, |zones, (i, idx)| {
            let pair = raw.get(*idx).map_or(0, |b| u32::from(b & 0x3f));
            zones | pair << (6 * i)
        })
}

/// The newest `0x165` payload, unless it is older than `SPAS1_MAX_AGE_NS`.
fn fresh_spas1(inputs: &super::parser_inputs::Inputs, now: u64) -> Option<&[u8]> {
    let stamp = *inputs.pt.states.get(&0x165)?.timestamps.back()?;
    if now < stamp || now - stamp > SPAS1_MAX_AGE_NS {
        return None;
    }
    inputs.pt.raw.get(&0x165).map(|raw| &raw[..])
}

fn fresh_spas1_parking_proximity(inputs: &super::parser_inputs::Inputs, now: u64) -> u8 {
    fresh_spas1(inputs, now).map_or(0, decode_spas1_parking_proximity)
}

fn fresh_spas1_parking_zones(inputs: &super::parser_inputs::Inputs, now: u64) -> u32 {
    fresh_spas1(inputs, now).map_or(0, decode_spas1_parking_zones)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::{diagnostics::Diagnostics, parser_inputs::Inputs};
    use openpilot_can::{dbc::Dbc, parser::Parser, Frame, Packet};
    use std::{collections::BTreeMap, path::Path, sync::Arc};

    fn test_inputs() -> Inputs {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc");
        let dbc = Arc::new(Dbc::load(&path).expect("load canfd dbc"));
        let mut pt = Parser::new(Arc::clone(&dbc), 0, 1_000_000_000);
        pt.controls_ready = true;
        Inputs {
            diagnostics: Diagnostics::default(),
            pt,
            cam: Parser::new(dbc, 2, 1_000_000_000),
            alt: None,
            pedal: None,
            captures: BTreeMap::new(),
            values_cache: Default::default(),
        }
    }

    fn receive_pt(inputs: &mut Inputs, now: u64, address: u32, data: Vec<u8>) {
        inputs
            .pt
            .update(&[Packet {
                mono_time: now,
                frames: vec![Frame {
                    address,
                    data,
                    bus: 0,
                }],
            }])
            .expect("pt update");
    }

    #[test]
    fn stock_alerts_follow_fresh_camera_frames() {
        let mut inputs = test_inputs();
        let mut now = 1_000_000_000;
        let mut packer = openpilot_can::packer::Packer::new(Arc::clone(&inputs.cam.dbc));
        let off = (false, false);
        assert_eq!(fresh_stock_alerts(&inputs, now).unwrap(), off);
        inputs.cam.add("ADRV_0x161", None, false, now).unwrap();
        for code in [0, 1, 2, 3, 4, 5, 6, 10, 11, 12, 13, 14, 15, 16, 63, 0] {
            now += 50_000_000;
            let data = packer
                .pack("ADRV_0x161", &[("ALERTS_1", f64::from(code))], None)
                .unwrap();
            inputs
                .cam
                .update(&[Packet {
                    mono_time: now,
                    frames: vec![Frame {
                        address: 0x161,
                        bus: 2,
                        data,
                    }],
                }])
                .unwrap();
            let expected = match code {
                1..=5 => (true, false),
                11..=15 => (false, true),
                _ => off,
            };
            assert_eq!(
                fresh_stock_alerts(&inputs, now).unwrap(),
                expected,
                "code={code}"
            );
            assert_eq!(
                fresh_stock_alerts(&inputs, now + 300_000_000).unwrap(),
                expected
            );
            assert_eq!(fresh_stock_alerts(&inputs, now + 300_000_001).unwrap(), off);
        }
    }

    #[test]
    fn hda_4a3_tunnel_clears_on_timeout_and_ignores_0x364_capture_key() {
        let mut inputs = test_inputs();
        let t0 = 1_000_000_000_u64;
        // TunnelExist = 1 at bit 38 (2 bits, little-endian) -> byte 4 bit 6 = 0x40.
        let tunnel_on = (1_u64 << 38).to_le_bytes().to_vec();
        let tunnel_off = 0_u64.to_le_bytes().to_vec();

        // 1. Fresh 0x4A3 (1187) with TunnelExist=1 -> true.
        receive_pt(&mut inputs, t0, 0x4A3, tunnel_on.clone());
        inputs
            .capture((Channel::Pt, "HDA_INFO_4A3", "hda_info_4a3"), false, t0)
            .expect("capture 0x4A3");
        receive_pt(&mut inputs, t0 + 200_000_000, 0x4A3, tunnel_on);
        assert!(
            fresh_hda_4a3_tunnel(&inputs, t0 + 200_000_000).expect("fresh true"),
            "fresh 0x4A3 with TunnelExist=1 must report naviTunnel=true"
        );

        // 2. Reception stops past 1.0s timeout -> immediately false (no latch).
        assert!(
            !fresh_hda_4a3_tunnel(&inputs, t0 + 1_300_000_000).expect("stale false"),
            "stale 0x4A3 after reception loss must immediately clear naviTunnel"
        );

        // 3. Fresh 0x4A3 with TunnelExist=0 -> false.
        let t_off = t0 + 1_400_000_000;
        receive_pt(&mut inputs, t_off, 0x4A3, tunnel_off);
        assert!(!fresh_hda_4a3_tunnel(&inputs, t_off).expect("tunnel_off false"));

        // 4. PV5/EV4 0x364 mapped under the same "hda_info_4a3" capture key must never trigger.
        let mut ev4_inputs = test_inputs();
        receive_pt(&mut ev4_inputs, t0, 0x364, vec![0xFF; 8]);
        ev4_inputs
            .capture(
                (Channel::Pt, "CANFD_HDA_INFO_364", "hda_info_4a3"),
                false,
                t0,
            )
            .expect("capture 0x364");
        assert!(
            !fresh_hda_4a3_tunnel(&ev4_inputs, t0).expect("ev4 0x364 ignored"),
            "0x364 capture key must never set 0x4A3 naviTunnel"
        );
    }

    #[test]
    fn hda_4a3_toll_accepts_only_one_clears_on_timeout_and_ignores_0x364() {
        let mut inputs = test_inputs();
        let t0 = 1_000_000_000_u64;
        let toll_frame = |val: u64| (val << 30).to_le_bytes().to_vec();

        // 1. TollExist == 3 (ignition false positive) -> false.
        receive_pt(&mut inputs, t0, 0x4A3, toll_frame(3));
        inputs
            .capture((Channel::Pt, "HDA_INFO_4A3", "hda_info_4a3"), false, t0)
            .expect("capture 0x4A3");
        assert!(
            !fresh_hda_4a3_toll(&inputs, t0).expect("toll 3 false"),
            "TollExist == 3 must never report naviToll=true"
        );

        // 2. TollExist == 2 -> false.
        receive_pt(&mut inputs, t0 + 100_000_000, 0x4A3, toll_frame(2));
        assert!(!fresh_hda_4a3_toll(&inputs, t0 + 100_000_000).expect("toll 2 false"));

        // 3. TollExist == 1 -> true.
        receive_pt(&mut inputs, t0 + 200_000_000, 0x4A3, toll_frame(1));
        assert!(
            fresh_hda_4a3_toll(&inputs, t0 + 200_000_000).expect("toll 1 true"),
            "fresh 0x4A3 with TollExist=1 must report naviToll=true"
        );

        // 4. Stale > 1.0s -> false.
        assert!(
            !fresh_hda_4a3_toll(&inputs, t0 + 1_300_000_000).expect("stale false"),
            "stale 0x4A3 must clear naviToll"
        );

        // 5. TollExist == 0 -> false.
        receive_pt(&mut inputs, t0 + 1_400_000_000, 0x4A3, toll_frame(0));
        assert!(!fresh_hda_4a3_toll(&inputs, t0 + 1_400_000_000).expect("toll 0 false"));

        // 6. 0x364 capture key must never trigger 0x4A3 naviToll.
        let mut ev4_inputs = test_inputs();
        receive_pt(&mut ev4_inputs, t0, 0x364, vec![0xFF; 8]);
        ev4_inputs
            .capture(
                (Channel::Pt, "CANFD_HDA_INFO_364", "hda_info_4a3"),
                false,
                t0,
            )
            .expect("capture 0x364");
        assert!(
            !fresh_hda_4a3_toll(&ev4_inputs, t0).expect("ev4 0x364 ignored"),
            "0x364 capture key must never set 0x4A3 naviToll"
        );
    }

    #[test]
    fn replay_real_toll_can_logs_when_scratch_present() {
        let path = "/tmp/orca-scratch-toll-mood/toll_replay.tsv";
        let Ok(content) = std::fs::read_to_string(path) else {
            return;
        };
        let mut cases: Vec<(String, String, bool, Vec<(u64, Vec<u8>)>)> = Vec::new();
        for line in content.lines() {
            if let Some(rest) = line.strip_prefix("#CASE\t") {
                let p: Vec<&str> = rest.split('\t').collect();
                cases.push((p[0].to_string(), p[1].to_string(), p[2] == "1", Vec::new()));
            } else if let Some(cur) = cases.last_mut() {
                let p: Vec<&str> = line.split('\t').collect();
                if p.len() == 2 {
                    let ns: u64 = p[0].parse().unwrap();
                    let hex = p[1].as_bytes();
                    let bytes: Vec<u8> = (0..hex.len())
                        .step_by(2)
                        .map(|i| {
                            u8::from_str_radix(std::str::from_utf8(&hex[i..i + 2]).unwrap(), 16)
                                .unwrap()
                        })
                        .collect();
                    cur.3.push((ns, bytes));
                }
            }
        }
        assert!(cases.len() >= 4, "expected >= 4 toll cases");
        for (cid, short, expect_hit, frames) in &cases {
            let mut inputs = test_inputs();
            if let Some(&(first_ns, _)) = frames.first() {
                inputs
                    .pt
                    .add("HDA_INFO_4A3", Some(f64::NAN), false, first_ns)
                    .expect("add HDA_INFO_4A3");
            }
            let mut true_count = 0usize;
            let mut rising_edges = 0usize;
            let mut prev = false;
            for &(ns, ref data) in frames {
                receive_pt(&mut inputs, ns, 0x4A3, data.clone());
                let hit = fresh_hda_4a3_toll(&inputs, ns).expect("fresh_hda_4a3_toll");
                if hit {
                    true_count += 1;
                }
                if hit && !prev {
                    rising_edges += 1;
                }
                prev = hit;
            }
            if *expect_hit {
                assert!(
                    true_count > 0 && rising_edges >= 1,
                    "{cid} ({short}): expected naviToll=true, got true_count={true_count} rising={rising_edges}"
                );
            } else {
                assert_eq!(
                    true_count, 0,
                    "{cid} ({short}): false-positive TollExist==3 drive must never set naviToll=true"
                );
            }
            eprintln!("TOLL_REPLAY {cid} ({short}) expect={expect_hit} frames={} true={true_count} rising={rising_edges}", frames.len());
        }
    }

    #[test]
    fn spas1_0x165_parking_proximity_decodes_8_zones_and_times_out() {
        let mut inputs = test_inputs();
        let t0 = 2_000_000_000_u64;
        inputs
            .pt
            .add("SPAS1", Some(f64::NAN), true, t0)
            .expect("register SPAS1");
        let sig = inputs
            .pt
            .dbc
            .message("SPAS1")
            .expect("SPAS1 in dbc")
            .signals
            .iter()
            .find(|s| s.name == "CHECKSUM")
            .expect("SPAS1 CHECKSUM")
            .clone();
        let sign_frame = |mut data: Vec<u8>| {
            let crc = openpilot_can::checksum::Kind::HyundaiFd
                .compute(0x165, &sig, &mut data)
                .expect("crc");
            data[0..2].copy_from_slice(&crc.to_le_bytes());
            data
        };

        // All zero -> 0 (off)
        receive_pt(&mut inputs, t0, 0x165, sign_frame(vec![0; 24]));
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0), 0);

        // All 8 zones = 5 (on, clear) -> 5
        let mut clear = vec![0; 24];
        for idx in [5, 6, 7, 15] {
            clear[idx] = 5 | (5 << 3);
        }
        receive_pt(
            &mut inputs,
            t0 + 100_000_000,
            0x165,
            sign_frame(clear.clone()),
        );
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0 + 100_000_000), 5);

        // One zone = 1 (byte 5 upper), another = 2 (byte 15 lower), rest = 5 -> max 2
        let mut lv2 = clear.clone();
        lv2[5] = 5 | (1 << 3);
        lv2[15] = 2 | (5 << 3);
        receive_pt(&mut inputs, t0 + 200_000_000, 0x165, sign_frame(lv2));
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0 + 200_000_000), 2);

        // Byte 17 holds the rear side zones: `parkingZones` has them, the older maximum does not.
        let mut side = clear.clone();
        side[17] = 2 | (3 << 3);
        receive_pt(&mut inputs, t0 + 250_000_000, 0x165, sign_frame(side));
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0 + 250_000_000), 5);
        let zones = fresh_spas1_parking_zones(&inputs, t0 + 250_000_000);
        assert_eq!(
            std::array::from_fn::<_, 10, _>(|i| zones >> (3 * i) & 7),
            [5, 5, 5, 5, 5, 5, 5, 5, 2, 3]
        );
        assert_eq!(fresh_spas1_parking_zones(&inputs, t0 + 1_300_000_000), 0);

        // Byte 15 upper = 3 -> max 3
        let mut lv3 = clear;
        lv3[15] = 5 | (3 << 3);
        receive_pt(&mut inputs, t0 + 300_000_000, 0x165, sign_frame(lv3));
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0 + 300_000_000), 3);

        // Future timestamp (now < stamp) -> 0 (defensive reject)
        assert_eq!(fresh_spas1_parking_proximity(&inputs, t0 + 250_000_000), 0);

        // Past 1.0s freshness timeout -> 0 immediately
        assert_eq!(
            fresh_spas1_parking_proximity(&inputs, t0 + 1_350_000_000),
            0
        );

        // Non-24 DLC payloads (short or oversized) -> 0
        assert_eq!(decode_spas1_parking_proximity(&[0xFF; 8]), 0);
        assert_eq!(decode_spas1_parking_proximity(&[0xFF; 16]), 0);
        assert_eq!(decode_spas1_parking_proximity(&[0xFF; 23]), 0);
        assert_eq!(decode_spas1_parking_proximity(&[0xFF; 25]), 0);
        for len in [0, 8, 23, 25, 32] {
            assert_eq!(decode_spas1_parking_zones(&vec![0xFF; len]), 0);
        }
    }

    /// One zone at a time: every field lands in its own place and in no other.
    #[test]
    fn spas1_0x165_parking_zones_keep_their_places() {
        let fields = [
            (5, 0), (5, 3), (6, 0), (6, 3), (7, 0), (7, 3), (15, 0), (15, 3), (17, 0), (17, 3),
        ];
        for (zone, (byte, shift)) in fields.into_iter().enumerate() {
            for value in 0..8_u8 {
                let mut raw = [0_u8; 24];
                raw[byte] = value << shift | 0xC0;
                assert_eq!(decode_spas1_parking_zones(&raw), u32::from(value) << (3 * zone));
            }
        }
    }
}
