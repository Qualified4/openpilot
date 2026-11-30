//! The control consumer of StripNet v1 (ccnc-hda1 LaneChangeYellowSolid). Card's display hold is independent.
use openpilot_cereal::{car_capnp::car_params, log_capnp::event};
use openpilot_messaging::services;
use openpilot_msgq::Subscriber;

const SERVICE: &str = "customReservedRawData2";
const MAX_AGE_NS: u64 = 500_000_000;

pub fn supported(cp: car_params::Reader<'_>) -> bool {
    !cp.get_not_car() && ccnc_map::activation::cluster_support(cp).is_some_and(|s| s.hda1)
}

pub fn subscribe() -> Option<Subscriber> {
    let service = services::lookup(SERVICE)?;
    Subscriber::for_runtime(SERVICE, true, service.queue_size).ok()
}

/// ccnc-hda1 `lane_type/marking.py` `parse` + `current` as DesireHelper uses
/// them for LaneChangeYellowSolid: each head expires at its receive time minus
/// its age at publish plus MAX_AGE_NS; a side blocks only while both its type
/// `solid` and its colour `yellow` are unexpired. A packet that fails to parse
/// clears the marking; no packet keeps the last one.
#[derive(Default)]
pub struct YellowSolid {
    /// Per side: (type is solid, expiry), (colour is yellow, expiry).
    heads: Option<[[Option<(bool, u64)>; 2]; 2]>,
}

impl YellowSolid {
    /// `marking.parse`: a packet with any malformed side or head raises there
    /// (modeld then drops the whole packet), so it is None here too.
    pub fn parse_payload(payload: &[u8], received_ns: u64) -> Option<[[Option<(bool, u64)>; 2]; 2]> {
        use serde_json::Value;
        let data: Value = serde_json::from_slice(payload).ok()?;
        let data = data.as_object()?;
        if data.get("type") != Some(&Value::from("ccncLaneMarking")) || data.get("version") != Some(&Value::from(1)) {
            return None;
        }
        // Python's `type(age) is int`: a JSON integer, not a float or a bool
        let int = |v: &Value| v.as_i64().filter(|_| v.is_i64() || v.is_u64());
        let mut out = [[None; 2]; 2];
        for (index, side) in ["left", "right"].into_iter().enumerate() {
            let entry = match data.get(side) {
                None | Some(Value::Null) => continue,
                Some(Value::Object(entry)) => entry,
                Some(_) => return None,
            };
            for (head, (classes, wanted)) in [(["dashed", "solid"], "solid"), (["white", "yellow"], "yellow")].into_iter().enumerate() {
                let name = if head == 0 { "type" } else { "color" };
                let value = match entry.get(name) {
                    None | Some(Value::Null) => None,
                    Some(Value::String(v)) => Some(v.as_str()),
                    Some(_) => return None,
                };
                let age = match entry.get(&format!("{name}AgeNs")) {
                    None | Some(Value::Null) => None,
                    Some(v) => Some(int(v)?),
                };
                if let (Some(value), Some(age)) = (value.filter(|v| classes.contains(v)), age) {
                    if (0..=MAX_AGE_NS as i64).contains(&age) {
                        let expiry = i128::from(received_ns) - i128::from(age) + i128::from(MAX_AGE_NS as i64);
                        out[index][head] = Some((value == wanted, expiry as u64));
                    }
                }
            }
        }
        Some(out)
    }

    /// A packet already parsed (None: it failed and clears the marking).
    pub fn set(&mut self, parsed: Option<[[Option<(bool, u64)>; 2]; 2]>) {
        self.heads = parsed;
    }

    pub fn receive(&mut self, received: Result<Option<&[u8]>, &openpilot_msgq::Error>, now: u64) {
        match received {
            Ok(Some(bytes)) => self.heads = parse_event(bytes, now),
            Ok(None) => {}
            Err(_) => self.heads = None,
        }
    }

    pub fn current(&self, now: u64) -> [bool; 2] {
        let Some(heads) = self.heads else { return [false; 2] };
        heads.map(|side| side.iter().all(|h| h.is_some_and(|(hit, expiry)| hit && now <= expiry)))
    }
}

fn parse_event(mut bytes: &[u8], now: u64) -> Option<[[Option<(bool, u64)>; 2]; 2]> {
    let message = capnp::serialize::read_message_from_flat_slice(&mut bytes, Default::default()).ok()?;
    let event = message.get_root::<event::Reader<'_>>().ok()?;
    let event::Which::CustomReservedRawData2(Ok(data)) = event.which().ok()? else {
        return None;
    };
    YellowSolid::parse_payload(data, now)
}

#[cfg(test)]
mod yellow_golden {
    //! Replays `yellow_solid_golden.json.zst`: the ccnc-hda1 DesireHelper run
    //! unchanged (j-port-blinker/scripts/golden_yellow_solid.py) on lane change
    //! scenarios with StripNet packets. The packet goes through
    //! `YellowSolid` (marking.parse/current) and the daemon's gate, then the
    //! Rust helper; laneChangeState, direction and desire must match.
    use super::YellowSolid;
    use openpilot_desire::{
        helper::DesireHelper,
        types::{Car, Config, Input, Model},
    };
    use serde_json::Value;

    #[test]
    fn yellow_solid_matches_ccnc_hda1_desire_helper() {
        let raw = zstd::decode_all(&include_bytes!("yellow_solid_golden.json.zst")[..]).unwrap();
        let scenarios: Vec<Value> = serde_json::from_slice(&raw).unwrap();
        assert_eq!(scenarios.len(), 14);
        let mut frames = 0;
        for scenario in &scenarios {
            let name = scenario["name"].as_str().unwrap();
            let s = &scenario["settings"];
            let config = Config {
                need_torque: s["LaneChangeNeedTorque"].as_i64().unwrap() as i32,
                bsd: s["LaneChangeBsd"].as_i64().unwrap() as i32,
                line_check: s["LaneLineCheck"].as_i64().unwrap() as i32,
                yellow_solid: s["LaneChangeYellowSolid"].as_bool().unwrap(),
                ..Config::default()
            };
            let display = s["CcncExtendedDisplay"].as_bool().unwrap();
            let mut helper = DesireHelper::new(false, None);
            let mut yellow = YellowSolid::default();
            for row in scenario["rows"].as_array().unwrap() {
                let now = row["now_ns"].as_u64().unwrap();
                let packet = row["packet"].as_str().map(|p| YellowSolid::parse_payload(p.as_bytes(), now));
                if let Some(parsed) = packet {
                    yellow.set(parsed);
                }
                let car: Car = serde_json::from_value(row["car"].clone()).unwrap();
                let mut input = Input {
                    car,
                    model: Model { frame_id: row["frame"].as_u64().unwrap() as u32, ..Model::default() },
                    lane_change_prob: row["lane_change_prob"].as_f64().unwrap(),
                    ..Input::default()
                };
                input.indicator.now = now as f64 * 1e-9;
                // daemon.rs: StripNet on (CcncExtendedDisplay, HDA1) and the helper's setting
                input.yellow_solid = if display && helper.config_yellow_solid() {
                    yellow.current(now)
                } else {
                    [false; 2]
                };
                helper.update(&input, || config.clone(), |_| None).unwrap();
                let got = [
                    helper.lane_change_state as i64,
                    i64::from(helper.lane_change_direction),
                    i64::from(helper.desire),
                ];
                let expected: Vec<i64> = row["expected"].as_array().unwrap().iter().map(|v| v.as_i64().unwrap()).collect();
                assert_eq!(got.to_vec(), expected, "{name} frame {}", row["frame"]);
                frames += 1;
            }
        }
        assert_eq!(frames, 14 * 320);
    }
}
