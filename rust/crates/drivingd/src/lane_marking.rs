//! The control consumer of StripNet v1. Card's display hold is independent.
use openpilot_cereal::{car_capnp::car_params, log_capnp::event};
use openpilot_messaging::services;
use openpilot_msgq::Subscriber;
use serde::Deserialize;

const SERVICE: &str = "customReservedRawData2";
const MAX_AGE_NS: u64 = 500_000_000;
const MIN_CONFIDENCE: f64 = 0.85;

pub fn supported(cp: car_params::Reader<'_>) -> bool {
    !cp.get_not_car() && ccnc_map::activation::cluster_support(cp).is_some_and(|s| s.hda1)
}

pub fn subscribe() -> Option<Subscriber> {
    let service = services::lookup(SERVICE)?;
    Subscriber::for_runtime(SERVICE, true, service.queue_size).ok()
}

pub fn live_camera(frame: u32, eof: u64) -> Option<(u32, u64)> {
    use rustix::time::{clock_gettime, ClockId};
    let boot = clock_gettime(ClockId::Boottime);
    let now = u64::try_from(boot.tv_sec)
        .ok()?
        .checked_mul(1_000_000_000)?
        .checked_add(u64::try_from(boot.tv_nsec).ok()?)?;
    fresh(now, eof).then_some((frame, eof))
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Packet<'a> {
    #[serde(rename = "type")]
    name: &'a str,
    version: u64,
    mode: &'a str,
    frame_id: u32,
    camera_mono_time_nanos: u64,
    publish_mono_time_nanos: u64,
    #[serde(borrow)]
    left: Option<Side<'a>>,
    #[serde(borrow)]
    right: Option<Side<'a>>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Side<'a> {
    #[serde(rename = "type")]
    kind: Option<&'a str>,
    color: Option<&'a str>,
    #[serde(rename = "typeAgeNs")]
    kind_age: Option<u64>,
    #[serde(rename = "colorAgeNs")]
    color_age: Option<u64>,
    display_reset_ns: Option<u64>,
    #[serde(borrow)]
    raw: Option<Raw<'a>>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Raw<'a> {
    #[serde(rename = "type")]
    kind: Option<&'a str>,
    color: Option<&'a str>,
    #[serde(rename = "typeConfidence")]
    kind_confidence: Option<f64>,
    color_confidence: Option<f64>,
}

pub struct LaneMarking {
    cutoff: u64,
    // The reader's current VisionIPC EOF is BOOTTIME. Its continuity is
    // checked here, independently of the packet/head stamps in MONOTONIC.
    camera: Option<(u32, u64)>,
    last_event: u64,
    last_sample: Option<(u32, u64)>,
    reset: [u64; 2],
    heads: [[u64; 2]; 2],
    yellow: [Option<u64>; 2],
}

fn fresh(now: u64, stamp: u64) -> bool {
    stamp != 0 && now.checked_sub(stamp).is_some_and(|age| age <= MAX_AGE_NS)
}

impl LaneMarking {
    pub fn new(now: u64) -> Self {
        Self {
            cutoff: now,
            camera: None,
            last_event: 0,
            last_sample: None,
            reset: [0; 2],
            heads: [[0; 2]; 2],
            yellow: [None; 2],
        }
    }

    fn read(&mut self, mut bytes: &[u8], now: u64) -> Option<[Option<u64>; 2]> {
        if bytes.len() > 16 * 1024 {
            return None;
        }
        let message =
            capnp::serialize::read_message_from_flat_slice(&mut bytes, Default::default()).ok()?;
        let event = message.get_root::<event::Reader<'_>>().ok()?;
        let event_ns = event.get_log_mono_time();
        if !bytes.is_empty() || !fresh(now, event_ns) || event_ns <= self.last_event {
            return None;
        }
        self.last_event = event_ns;
        if !event.get_valid() {
            return None;
        }
        let event::Which::CustomReservedRawData2(Ok(payload)) = event.which().ok()? else {
            return None;
        };
        let packet: Packet<'_> = serde_json::from_slice(payload).ok()?;
        let (current_frame, _) = self.camera?;
        let published = packet.publish_mono_time_nanos;
        let camera = packet.camera_mono_time_nanos;
        if packet.name != "ccncLaneMarking"
            || packet.version != 1
            || packet.mode != "stripnet"
            || !fresh(now, published)
            || camera > published
            || published > event_ns
            || !fresh(now, camera)
            || camera <= self.cutoff
            || current_frame.wrapping_sub(packet.frame_id) > i32::MAX as u32
            || self.last_sample.is_some_and(|(id, stamp)| {
                camera <= stamp
                    || (stamp > self.cutoff
                        && !(1..=i32::MAX as u32).contains(&packet.frame_id.wrapping_sub(id)))
            })
        {
            return None;
        }
        self.last_sample = Some((packet.frame_id, camera));
        let mut yellow = [None; 2];
        for (index, side) in [packet.left, packet.right].into_iter().enumerate() {
            let Some(side) = side else { continue };
            if let Some(reset) = side.display_reset_ns {
                if reset == 0 || reset > camera {
                    continue;
                }
                self.reset[index] = self.reset[index].max(reset);
            }
            let Some(raw) = side.raw else { continue };
            let mut stamps = [None; 2];
            for (head, (value, raw, confidence, age, expected)) in [
                (
                    side.kind,
                    raw.kind,
                    raw.kind_confidence,
                    side.kind_age,
                    "solid",
                ),
                (
                    side.color,
                    raw.color,
                    raw.color_confidence,
                    side.color_age,
                    "yellow",
                ),
            ]
            .into_iter()
            .enumerate()
            {
                let Some(stamp) = age.and_then(|age| published.checked_sub(age)) else {
                    continue;
                };
                if stamp > camera
                    || stamp <= self.cutoff.max(self.reset[index])
                    || !fresh(now, stamp)
                    || stamp < self.heads[index][head]
                {
                    continue;
                }
                self.heads[index][head] = stamp;
                // A display-confirmed head can remain in the packet when the
                // live observation disagrees or has low confidence.
                if value == Some(expected)
                    && raw == value
                    && confidence.is_some_and(|p| (MIN_CONFIDENCE..=1.).contains(&p))
                {
                    stamps[head] = Some(stamp);
                }
            }
            if let [Some(kind), Some(color)] = stamps {
                yellow[index] = Some(kind.min(color));
            }
        }
        Some(yellow)
    }

    pub fn update(
        &mut self,
        now: u64,
        camera: Option<(u32, u64)>,
        changing: bool,
        received: Result<Option<&[u8]>, &openpilot_msgq::Error>,
    ) -> [bool; 2] {
        let previous = std::mem::replace(&mut self.camera, camera);
        let discontinuity = previous
            .zip(camera)
            .is_some_and(|((id, eof), (next_id, next_eof))| {
                next_id.wrapping_sub(id) > i32::MAX as u32
                    || !fresh(next_eof, eof)
                    || (next_id == id) != (next_eof == eof)
            });
        if camera.is_none() || changing || discontinuity {
            self.cutoff = self.cutoff.max(now);
            self.yellow = [None; 2];
            return [false; 2];
        }
        match received {
            Ok(Some(bytes)) => self.yellow = self.read(bytes, now).unwrap_or_default(),
            Ok(None) => {}
            Err(_) => self.yellow = [None; 2],
        }
        self.yellow
            .map(|stamp| stamp.is_some_and(|stamp| fresh(now, stamp)))
    }
}
