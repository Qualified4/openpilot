//! The optional CCNC display stream and the per-side hold policy from ccnc-hda1.
#[cfg(any(feature = "native", test))]
use openpilot_cereal::log_capnp::event;
#[cfg(any(feature = "native", test))]
use serde::Deserialize;

#[cfg(feature = "native")]
pub(crate) const SERVICE: &str = "customReservedRawData2";
const HIGH_SPEED_MPS: f64 = 60. / 3.6;
const SOLID_CONFIRM_M: f64 = 12.;
#[cfg(any(feature = "native", test))]
const MAX_AGE_NS: u64 = 500_000_000;
/// ccnc_lane_marking.HOLD_S: a confirmed head fills a missing one this long.
const HOLD_S: f64 = 5.;
/// A packet older than one hold carries nothing the hold could still show.
const PACKET_HOLD_NS: u64 = 5_000_000_000;

#[derive(Clone, Copy)]
pub struct LaneMarking {
    published: u64,
    sides: [Marking; 2],
}

#[derive(Clone, Copy, Default)]
struct Marking {
    kind: Option<(bool, u64)>,
    color: Option<(bool, u64)>,
    reset_ns: u64,
}

#[cfg(any(feature = "native", test))]
#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct WirePacket<'a> {
    #[serde(rename = "type", borrow)]
    name: &'a str,
    version: u64,
    camera_mono_time_nanos: Option<u64>,
    #[serde(borrow)]
    left: Option<WireSide<'a>>,
    #[serde(borrow)]
    right: Option<WireSide<'a>>,
}

#[cfg(any(feature = "native", test))]
#[derive(Default, Deserialize)]
#[serde(rename_all = "camelCase")]
struct WireSide<'a> {
    #[serde(rename = "type", borrow)]
    kind: Option<&'a str>,
    color: Option<&'a str>,
    #[serde(rename = "typeAgeNs")]
    kind_age_ns: Option<i64>,
    color_age_ns: Option<i64>,
    display_reset_ns: Option<u64>,
}

impl LaneMarking {
    /// ccnc_lane_marking.heads(marking, side, now_ns)[1] == "yellow": a colour
    /// head that has not expired.
    pub(crate) fn color_yellow(&self, side: usize, now_ns: u64) -> bool {
        self.sides
            .get(side)
            .and_then(|s| s.color)
            .is_some_and(|(yellow, expires)| yellow && now_ns <= expires)
    }

    #[cfg(any(feature = "native", test))]
    pub(crate) fn read(bytes: &[u8]) -> Option<Self> {
        if bytes.len() > 16 * 1024 {
            return None;
        }
        let mut bytes = bytes;
        let reader =
            capnp::serialize::read_message_from_flat_slice(&mut bytes, Default::default()).ok()?;
        let event = reader.get_root::<event::Reader<'_>>().ok()?;
        let published = event.get_log_mono_time();
        if published == 0 || !event.get_valid() || !bytes.is_empty() {
            return None;
        }
        let event::Which::CustomReservedRawData2(Ok(payload)) = event.which().ok()? else {
            return None;
        };
        let packet: WirePacket<'_> = serde_json::from_slice(payload).ok()?;
        if packet.name != "ccncLaneMarking" || packet.version != 1 {
            return None;
        }
        // Both endpoints use the Event clock. Age at publish plus queue delay
        // consumes the same 0.5 s lease, so delayed delivery cannot revive paint.
        let head = |value: Option<&str>, age: Option<i64>, names: [&str; 2]| {
            let value = names.iter().position(|&name| Some(name) == value)?;
            let age = u64::try_from(age?).ok()?;
            let remaining = MAX_AGE_NS.checked_sub(age)?;
            Some((value == 1, published.checked_add(remaining)?))
        };
        Some(Self {
            published,
            sides: [packet.left, packet.right].map(|side| {
                let side = side.unwrap_or_default();
                Marking {
                    kind: head(side.kind, side.kind_age_ns, ["solid", "dashed"]),
                    color: head(side.color, side.color_age_ns, ["white", "yellow"]),
                    reset_ns: side
                        .display_reset_ns
                        .filter(|&reset| {
                            packet
                                .camera_mono_time_nanos
                                .is_some_and(|camera| reset <= camera && camera <= published)
                        })
                        .unwrap_or(0),
                }
            }),
        })
    }

    /// Its heads expire on their own after MAX_AGE_NS; until then and for one
    /// hold after, the sides keep their memory like SideDisplay.
    fn live(self, now: u64) -> bool {
        now.checked_sub(self.published)
            .is_some_and(|age| age <= PACKET_HOLD_NS)
    }
}

#[derive(Clone, Copy, Default)]
struct Head {
    last: Option<bool>,
    held_at: Option<f64>,
    lapsed: bool,
}

impl Head {
    fn update(
        &mut self,
        fresh: Option<bool>,
        now: f64,
        slow: bool,
        changing: bool,
    ) -> Option<bool> {
        if let Some(fresh) = fresh {
            self.last = Some(fresh);
            self.held_at = Some(now);
            self.lapsed = false;
        } else if self
            .held_at
            .is_some_and(|held| slow || changing || now - held <= HOLD_S)
        {
            if slow || changing {
                self.held_at = Some(now);
            }
        } else if changing && self.last.is_some() {
            self.held_at = Some(now);
            self.lapsed = false;
        } else if self.held_at.take().is_some() {
            self.lapsed = true;
        }
        self.held_at.and(self.last)
    }
}

#[derive(Clone, Copy, Default)]
enum DashDisplay {
    #[default]
    Off,
    Dashed,
    Confirming {
        frame: u32,
        meters: f64,
    },
}

impl DashDisplay {
    // Count only intervals between consecutive solid observations. A held
    // head can preserve the dash, but cannot confirm new paint.
    fn update(self, i: &Conditions, dashed: bool, confirmed: bool) -> Self {
        if dashed {
            return Self::Dashed;
        }
        if matches!(self, Self::Off)
            || i.changing
            || !i.speed.is_finite()
            || i.speed < HIGH_SPEED_MPS
        {
            return Self::Off;
        }
        if !confirmed {
            return Self::Dashed;
        }
        // Match the existing 0.2 s display time limit, restarting on a gap.
        let meters = match self {
            Self::Confirming { frame, meters } if i.frame.wrapping_sub(frame) <= 20 => {
                meters + i.speed * (f64::from(i.frame.wrapping_sub(frame)) * 0.01)
            }
            _ => 0.,
        };
        if meters >= SOLID_CONFIRM_M {
            Self::Off
        } else {
            Self::Confirming {
                frame: i.frame,
                meters,
            }
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Side {
    heads: [Head; 2],
    dash_display: DashDisplay,
    reset_ns: u64,
    green: Option<bool>,
    green_s: f64,
    low: bool,
    low_s: f64,
    last: Option<f64>,
}

pub(crate) struct Conditions {
    pub frame: u32,
    pub speed: f64,
    pub available: [bool; 2],
    pub probs: Option<[f64; 2]>,
    pub changing: bool,
    pub lat_active: bool,
}

impl Side {
    fn code(&mut self, i: &Conditions, side: usize, marking: Marking, now_ns: u64) -> u8 {
        if marking.reset_ns > self.reset_ns {
            self.reset_ns = marking.reset_ns;
            self.heads = [Head::default(); 2];
            self.dash_display = DashDisplay::Off;
        }
        let now = f64::from(i.frame) * 0.01;
        let dt = self
            .last
            .replace(now)
            .map_or(0., |last| (now - last).clamp(0., 0.2));
        let available = i.available[side];
        self.green_s = if available { self.green_s + dt } else { 0. };
        if self.green.is_none() || !available || self.green_s >= 1. {
            self.green = Some(available);
        }
        if i.changing && self.heads[1].last.is_some() {
            self.low = false;
            self.low_s = 0.;
        } else if let Some(probs) = i.probs.filter(|_| i.speed >= 0.5) {
            let prob = probs[side];
            self.low_s = if prob < 0.5 { self.low_s + dt } else { 0. };
            if self.low_s >= 1.5 {
                self.low = true;
            } else if prob >= 0.5 {
                self.low = false;
            }
        }
        let fresh = |head: Option<(bool, u64)>| {
            head.filter(|&(_, expires)| now_ns <= expires)
                .map(|(value, _)| value)
        };
        let slow = i.speed < 2.;
        let kind = fresh(marking.kind);
        let color = fresh(marking.color);
        let dash = self.heads[0].update(kind, now, slow, i.changing);
        let yellow = self.heads[1].update(color, now, slow, i.changing);
        let previous = std::mem::take(&mut self.dash_display);
        if self.heads[1].last.is_none() {
            14
        } else if self.low
            || (yellow.is_none() && self.heads[1].lapsed)
            || (yellow == Some(false) && dash.is_none() && self.heads[0].lapsed)
        {
            0
        } else if yellow == Some(true) {
            4
        } else {
            let green = self.green == Some(true) && i.lat_active;
            let confirmed = kind == Some(false)
                && color == Some(false)
                && i.probs.is_some_and(|p| p[side] >= 0.5);
            self.dash_display =
                previous.update(i, yellow == Some(false) && dash == Some(true), confirmed);
            match (green, !matches!(self.dash_display, DashDisplay::Off)) {
                (false, false) => 2,
                (true, false) => 6,
                (false, true) => 8,
                (true, true) => 10,
            }
        }
    }
}

#[derive(Default)]
pub(crate) struct Display {
    sides: [Side; 2],
}

impl Display {
    pub(crate) fn update(
        &mut self,
        packet: Option<LaneMarking>,
        now: u64,
        conditions: &Conditions,
    ) -> Option<[u8; 2]> {
        let Some(packet) = packet.filter(|packet| packet.live(now)) else {
            *self = Self::default();
            return None;
        };
        Some([0, 1].map(|side| self.sides[side].code(conditions, side, packet.sides[side], now)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};

    fn event(stamp: u64, left: Value, valid: bool) -> Vec<u8> {
        let payload = json!({
            "type": "ccncLaneMarking", "version": 1, "left": left,
            "mode": "stripnet", "cameraMonoTimeNanos": stamp - 5,
        });
        let mut msg = capnp::message::Builder::new_default();
        let mut event = msg.init_root::<event::Builder<'_>>();
        event.set_log_mono_time(stamp);
        event.set_valid(valid);
        event.set_custom_reserved_raw_data2(&serde_json::to_vec(&payload).unwrap());
        capnp::serialize::write_message_to_words(&msg)
    }

    fn cond() -> Conditions {
        Conditions {
            frame: 0,
            speed: 12.,
            available: [true; 2],
            probs: Some([1.; 2]),
            changing: false,
            lat_active: true,
        }
    }

    const SOLID: Marking = Marking {
        kind: Some((false, u64::MAX)),
        color: Some((false, u64::MAX)),
        reset_ns: 0,
    };
    const DASH: Marking = Marking {
        kind: Some((true, u64::MAX)),
        ..SOLID
    };

    #[test]
    fn highway_short_solid_pulse_and_immediate_dash_return() {
        let mut side = Side::default();
        let mut i = Conditions {
            speed: 105. / 3.6,
            ..cond()
        };
        assert_eq!(side.code(&i, 1, DASH, 0), 10);
        // 28 ticks at 105 km/h cover just over 8 m.
        for frame in 1..=28 {
            i.frame = frame;
            assert_eq!(side.code(&i, 1, SOLID, 0), 10);
        }
        i.frame = 29;
        assert_eq!(side.code(&i, 1, DASH, 0), 10);
        for frame in 30..=72 {
            i.frame = frame;
            assert_eq!(side.code(&i, 1, SOLID, 0), if frame < 72 { 10 } else { 6 });
        }
        i.frame = 73;
        assert_eq!(side.code(&i, 1, DASH, 0), 10);
    }

    #[test]
    fn solid_requires_twelve_continuous_meters() {
        let mut i = Conditions {
            speed: 20.,
            lat_active: false,
            ..cond()
        };
        let mut side = Side::default();
        assert_eq!(side.code(&i, 0, DASH, 0), 8);
        for frame in (5..=55).step_by(5) {
            i.frame = frame;
            assert_eq!(side.code(&i, 0, SOLID, 0), 8);
        }
        for (mark, probs) in [
            (Marking::default(), i.probs),
            (SOLID, None),
            (SOLID, Some([0.49; 2])),
        ] {
            let mut s = side;
            let mut input = Conditions {
                frame: 60,
                probs,
                ..i
            };
            assert_eq!(s.code(&input, 0, mark, 0), 8);
            input.probs = i.probs;
            for frame in (65..=125).step_by(5) {
                input.frame = frame;
                assert_eq!(s.code(&input, 0, SOLID, 0), if frame < 125 { 8 } else { 2 });
            }
        }
        let yellow = Marking {
            color: Some((true, u64::MAX)),
            ..SOLID
        };
        let reset = Marking {
            reset_ns: 1,
            ..SOLID
        };
        let changing = Conditions {
            changing: true,
            ..i
        };
        let slow = Conditions {
            speed: 59. / 3.6,
            ..i
        };
        for (input, mark, expected) in [
            (&i, yellow, 4),
            (&i, reset, 2),
            (&changing, SOLID, 2),
            (&slow, SOLID, 2),
        ] {
            let mut s = side;
            assert_eq!(s.code(input, 0, mark, 1), expected);
            assert!(matches!(s.dash_display, DashDisplay::Off));
        }
    }

    #[test]
    fn ccnc_lane_packet_head_age_and_invalid_envelope() {
        let t = 1_000_000_000;
        let head =
            json!({"type": "dashed", "typeAgeNs": 500_000_000, "color": "white", "colorAgeNs": 0});
        let mark = LaneMarking::read(&event(t, head.clone(), true)).unwrap();
        assert!(LaneMarking::read(&event(t, head.clone(), false)).is_none());
        assert!(LaneMarking::read(&event(t, json!({"typeAgeNs": true}), true)).is_none());
        assert_eq!(Display::default().update(Some(mark), t - 1, &cond()), None);
        assert_eq!(
            Display::default().update(Some(mark), t, &cond()),
            Some([10, 14])
        );
        assert_eq!(
            Display::default().update(Some(mark), t + 1, &cond()),
            Some([6, 14])
        );
        assert_eq!(
            Display::default().update(Some(mark), t + PACKET_HOLD_NS + 1, &cond()),
            None
        );
    }

    #[test]
    fn ccnc_lane_display_holds_across_a_late_packet() {
        // 11-30 drive 496: the recogniser paused > 0.5 s about 10 times a minute;
        // wiping the sides then showed hidden 14 until a colour was confirmed again.
        let mut display = Display::default();
        let t = 1_000_000_000;
        let mut i = cond();
        let head = json!({"type": "solid", "typeAgeNs": 0, "color": "yellow", "colorAgeNs": 0});
        let mark = LaneMarking::read(&event(t, head, true));
        assert_eq!(display.update(mark, t, &i), Some([4, 14]));
        for step in 1..=20u32 {
            let now = t + u64::from(step) * 50_000_000;
            i.frame = step * 5;
            assert_eq!(display.update(mark, now, &i), Some([4, 14]), "{step}");
        }
        let unknown = LaneMarking::read(&event(
            t + 1_100_000_000,
            json!({"type": "unknown", "color": "unknown"}),
            true,
        ));
        i.frame = 110;
        assert_eq!(
            display.update(unknown, t + 1_100_000_000, &i),
            Some([4, 14])
        );
        i.frame = 700;
        assert_eq!(display.update(unknown, t + 7_000_000_000, &i), None);
    }

    #[test]
    fn ccnc_lane_display_holds_creep_then_clears_on_reset() {
        let mut display = Display::default();
        let t = 1_000_000_000;
        let mut i = cond();
        let head = json!({"type": "solid", "typeAgeNs": 0, "color": "yellow", "colorAgeNs": 0});
        let mark = LaneMarking::read(&event(t, head, true));
        assert_eq!(display.update(mark, t, &i), Some([4, 14]));
        let now = t + 10_000_000_000;
        i.frame = 1000;
        i.speed = 1.5;
        assert_eq!(
            display.update(LaneMarking::read(&event(now, Value::Null, true)), now, &i),
            Some([4, 14])
        );
        let reset = json!({"displayResetNs": now - 5});
        assert_eq!(
            display.update(LaneMarking::read(&event(now, reset, true)), now, &i),
            Some([14, 14])
        );
        assert_eq!(display.update(None, now, &i), None);
    }
}
