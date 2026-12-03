use crate::{
    daemon::{buffer_drop_reason, Buffered, Daemon, FrameBuffer, Step, MAX_HOLD_NS},
    messages::{self, Payload, SERVICE},
    model::StripModel,
    recogniser::Recogniser,
    strip::Nv12,
};
use anyhow::Context;
use openpilot_messaging::services;
use openpilot_msgq::{MultiSubscriber, Publisher, Subscription, VisionClient, VisionStream};
use rustix::time::{clock_gettime, ClockId};
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

const INPUTS: [&str; 6] = [
    "modelV2",
    "liveCalibration",
    "carState",
    "deviceState",
    "roadCameraState",
    "radarState",
];

const OFFSET_BRACKET_MAX_NS: i64 = 200_000;
const OFFSET_SAMPLE_ATTEMPTS: usize = 3;
const OFFSET_JUMP_THRESHOLD_NS: u64 = 50_000_000;

fn clock_ns(clock: ClockId) -> i64 {
    let time = clock_gettime(clock);
    time.tv_sec * 1_000_000_000 + time.tv_nsec
}

fn monotonic_ns() -> i64 {
    clock_ns(ClockId::Monotonic)
}

fn sample_boottime_offset_raw(
    mut monotonic: impl FnMut() -> i64,
    mut boottime: impl FnMut() -> i64,
) -> (Option<i64>, i64) {
    let mut last = 0;
    for _ in 0..OFFSET_SAMPLE_ATTEMPTS {
        let m1 = monotonic();
        let b = boottime();
        let m2 = monotonic();
        let span = m2.saturating_sub(m1);
        let mid = m1.saturating_add(span / 2);
        last = b.saturating_sub(mid);
        if (0..=OFFSET_BRACKET_MAX_NS).contains(&span) {
            return (Some(last), last);
        }
    }
    (None, last)
}

fn sample_boottime_offset(
    monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> Option<i64> {
    sample_boottime_offset_raw(monotonic, boottime).0
}

fn init_boottime_offset(
    monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> i64 {
    let (clean, last) = sample_boottime_offset_raw(monotonic, boottime);
    clean.unwrap_or(last)
}

fn sync_boottime_offset<B>(
    offset: &mut i64,
    frames: &mut FrameBuffer<B>,
    daemon: &mut Daemon,
    mut monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> Option<i64> {
    let jumped = sample_boottime_offset(&mut monotonic, boottime).is_some_and(|sampled| {
        if sampled.abs_diff(*offset) > OFFSET_JUMP_THRESHOLD_NS {
            *offset = sampled;
            true
        } else {
            false
        }
    });
    let now = monotonic();
    if jumped {
        frames.clear();
        daemon.invalidate(now);
        return None;
    }
    Some(now)
}

pub(crate) fn load_model() -> anyhow::Result<StripModel> {
    StripModel::load(
        include_bytes!("../assets/lane_strip_v4.json"),
        include_bytes!("../assets/lane_strip_v4.onnx"),
    )
    .context("load embedded StripNet v4 assets")
}

fn capacity(service: &str) -> usize {
    services::lookup(service)
        .expect("StripNet cereal service is registered")
        .queue_size
}

pub fn run() -> anyhow::Result<()> {
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [libc::SIGTERM, libc::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stopping))?;
    }
    if std::path::Path::new("/TICI").is_file() {
        // SAFETY: nice only changes the current thread's priority.
        unsafe { libc::nice(10) };
        let cpus = crate::tail::cpu_mask();
        if !crate::tail::pin_cpus(cpus) {
            eprintln!("ccnc_lane_type: CPU mask {cpus:#x} refused");
        }
    }
    crate::tail::tune_allocator();
    let model = load_model()?;
    let specs = INPUTS.map(|endpoint| Subscription {
        endpoint,
        capacity: capacity(endpoint),
        polled: endpoint == "modelV2",
    });
    let mut input = MultiSubscriber::for_runtime(&specs)?;
    let mut output = Publisher::for_runtime(SERVICE, capacity(SERVICE))?;
    let mut camera = VisionClient::new("camerad", VisionStream::Road, false)?;
    let mut frames = FrameBuffer::default();
    let mut pixels = Vec::new();
    let mut daemon = Daemon::new(Recogniser::new(model));
    let mut last_error = None;
    let mut offset = init_boottime_offset(monotonic_ns, || clock_ns(ClockId::Boottime));
    while !stopping.load(Ordering::Relaxed) {
        let mut model = None;
        for message in input.receive(Duration::from_millis(100))? {
            if let Some(event) = messages::parse(&message.bytes) {
                if let Payload::ModelV2(value) = event.payload {
                    model = Some((event.log_mono_time, value));
                } else {
                    daemon.latest.take(&event);
                }
            }
        }
        if !camera.is_connected() {
            if !frames.frames.is_empty() {
                daemon.invalidate(monotonic_ns());
                frames.clear();
            }
            if !camera.connect()? {
                continue;
            }
        }
        for _ in 0..64 {
            let Some(frame) = camera.receive(Duration::ZERO)? else {
                break;
            };
            let metadata = *frame.metadata();
            // Live camerad publishes the legacy VIPC valid bit as false.
            frames.push(Buffered {
                frame_id: metadata.frame_id,
                eof: metadata.timestamp_eof,
                buf: metadata.index,
                recv_ns: monotonic_ns(),
            });
        }
        let Some((published, mut model)) = model else {
            continue;
        };
        // Native camerad and modelV2 EOF share BOOTTIME. Match in that domain,
        // then move both timestamps to cereal's MONOTONIC for ages and resets.
        let Some(now) = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            monotonic_ns,
            || clock_ns(ClockId::Boottime),
        ) else {
            continue;
        };
        if !u64::try_from(now)
            .ok()
            .and_then(|t| t.checked_sub(published))
            .is_some_and(|age| age <= MAX_HOLD_NS as u64)
        {
            continue;
        }
        let Some((frame, kind)) = frames.select(model.frame_id, model.timestamp_eof) else {
            continue;
        };
        let (Ok(eof), Ok(model_eof)) =
            (i64::try_from(frame.eof), i64::try_from(model.timestamp_eof))
        else {
            continue;
        };
        let stamp = eof - offset;
        if !(0..MAX_HOLD_NS).contains(&(now - stamp)) {
            continue;
        }
        if crate::daemon::camera_restarted(daemon.last_stamp, stamp) {
            daemon.invalidate(stamp);
        } else if daemon.last_stamp == Some(stamp) {
            continue;
        }
        let Ok(model_eof) = (model_eof - offset).try_into() else {
            continue;
        };
        model.timestamp_eof = model_eof;
        let retained = camera.retained_buffer(frame.buf)?;
        let layout = retained.layout();
        // Never retain a Rust slice into a buffer which camerad can recycle.
        // Verify the producer ID around the single copy, then infer on private bytes.
        let drop_reason = |now| {
            let id = retained
                .frame_id()
                .ok()
                .and_then(|id| u32::try_from(id).ok());
            id.map_or(Some("frame_id"), |id| {
                buffer_drop_reason(frame.frame_id, id, frame.recv_ns, now)
            })
        };
        if drop_reason(now).is_some() {
            continue;
        }
        pixels.resize(layout.len, 0);
        retained.copy_into(&mut pixels)?;
        if drop_reason(monotonic_ns()).is_some() {
            continue;
        }
        let Some(image) = Nv12::from_buffer(
            &pixels,
            layout.width,
            layout.height,
            layout.stride,
            layout.uv_offset,
        ) else {
            continue;
        };
        match daemon.step(
            &model,
            now,
            Some((frame.frame_id, stamp as u64, &image, kind, frame.recv_ns)),
            monotonic_ns,
            |now| (now - stamp >= MAX_HOLD_NS).then_some("hold"),
        ) {
            Step::Published { packet, .. } => {
                let publish_time = packet["publishMonoTimeNanos"]
                    .as_u64()
                    .context("invalid StripNet clock")?;
                output.send(&messages::encode(
                    &serde_json::to_vec(&packet)?,
                    publish_time,
                ))?;
                last_error = None;
            }
            Step::Error(error) => {
                if last_error.as_deref() != Some(error.as_str()) {
                    eprintln!("ccnc_lane_type: {error}");
                }
                last_error = Some(error);
            }
            // step already cleared what marking_daemon.py clears for these
            // (policy on stale/error, scanner on a late drop); the shown paint stays.
            Step::Stale | Step::Dropped(_) | Step::Mismatch => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::display::Confirmed;
    use crate::result::filter_input;
    use serde_json::json;

    #[test]
    fn sample_boottime_offset_brackets_and_retries() {
        // Attempt 1 preempted (m2 - m1 = 200_001 ns > 200_000 ns),
        // attempt 2 tight (m2 - m1 = 200_000 ns <= 200_000 ns) -> adopts attempt 2.
        let mut mono = [
            1_000_000_000i64,
            1_000_200_001,
            2_000_000_000,
            2_000_200_000,
            3_000_000_000,
            3_000_000_010,
        ]
        .into_iter();
        let mut boot = [6_500_000_000i64, 7_000_100_000, 9_999_999_999].into_iter();
        let sampled = sample_boottime_offset(|| mono.next().unwrap(), || boot.next().unwrap());
        assert_eq!(sampled, Some(5_000_000_000));
        // Attempt 3 must not be consumed once attempt 2 succeeded.
        assert_eq!(mono.count(), 2);
        assert_eq!(boot.count(), 1);

        // All 3 attempts preempted -> sample returns None, init falls back to 3rd midpoint.
        let samples = [
            (1_000_000_000i64, 6_000_000_000i64, 1_002_000_000i64),
            (2_000_000_000, 7_000_000_000, 2_005_000_000),
            (3_000_000_000, 8_002_000_000, 3_004_000_000),
        ];
        let mut m = samples.iter().flat_map(|&(m1, _, m2)| [m1, m2]);
        let mut b = samples.iter().map(|&(_, boot, _)| boot);
        assert_eq!(
            sample_boottime_offset(|| m.next().unwrap(), || b.next().unwrap()),
            None
        );

        let mut m = samples.iter().flat_map(|&(m1, _, m2)| [m1, m2]);
        let mut b = samples.iter().map(|&(_, boot, _)| boot);
        assert_eq!(
            init_boottime_offset(|| m.next().unwrap(), || b.next().unwrap()),
            5_000_000_000
        );
    }

    #[test]
    fn sync_boottime_offset_ignores_preemption_and_invalidates_only_on_suspend_jump() {
        let mut daemon = Daemon::new(Recogniser::new(load_model().unwrap()));
        let initial_stamp = 10_000_000_000i64;
        daemon.last_stamp = Some(initial_stamp);
        let mut frames: FrameBuffer<usize> = FrameBuffer::default();
        frames.push(Buffered {
            frame_id: 42,
            eof: 15_000_000_000,
            buf: 0,
            recv_ns: initial_stamp,
        });
        let mut offset = 5_000_000_000i64;

        // 1. All 3 attempts preempted with large apparent offset error -> no invalidate.
        let mut m = [
            10_000_000_000i64,
            10_080_000_000,
            10_081_000_000,
            10_160_000_000,
            10_161_000_000,
            10_240_000_000,
            10_241_000_000, // final `now`
        ]
        .into_iter();
        let mut b = [15_000_000_000i64, 15_081_000_000, 15_161_000_000].into_iter();
        let now = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(now, Some(10_241_000_000));
        assert_eq!(offset, 5_000_000_000);
        assert_eq!(frames.frames.len(), 1);
        assert_eq!(daemon.last_stamp, Some(initial_stamp));

        // 2. Tight bracket within 50 ms threshold (exact boundary 50_000_000 ns) -> no invalidate.
        let mut m = [11_000_000_000i64, 11_000_020_000, 11_000_030_000].into_iter();
        let mut b = [16_050_010_000i64].into_iter();
        let now = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(now, Some(11_000_030_000));
        assert_eq!(offset, 5_000_000_000);
        assert_eq!(frames.frames.len(), 1);
        assert_eq!(daemon.last_stamp, Some(initial_stamp));

        // 3. Attempt 1 preempted, attempt 2 tight with genuine suspend jump (> 50 ms)
        //    -> updates offset, clears frames, invalidates daemon.
        let jump_now = 12_000_500_000i64;
        let mut m = [
            12_000_000_000i64,
            12_003_000_000, // attempt 1 preempted (3 ms)
            12_000_400_000,
            12_000_440_000, // attempt 2 tight (40 us), mid = 12_000_420_000
            jump_now,       // final `now`
        ]
        .into_iter();
        let mut b = [
            17_000_000_000i64,
            17_050_420_001, // offset = 5_050_000_001 (+50_000_001 ns > 50 ms)
        ]
        .into_iter();
        let res = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(res, None);
        assert_eq!(offset, 5_050_000_001);
        assert!(frames.frames.is_empty());
        assert!(daemon.last_stamp.is_none());
        let side = || filter_input("unknown", "unknown", 0., 0., jump_now, false, "lane_prob_dip");
        let pkt = daemon.packet(
            1,
            jump_now,
            &[side(), side()],
            &[Confirmed::default(), Confirmed::default()],
            jump_now,
            json!({}),
        );
        assert_eq!(pkt["left"]["displayResetNs"], jump_now);
        assert_eq!(pkt["right"]["displayResetNs"], jump_now);
    }
}
