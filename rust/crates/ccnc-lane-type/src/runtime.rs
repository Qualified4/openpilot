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

fn clock_ns(clock: ClockId) -> i64 {
    let time = clock_gettime(clock);
    time.tv_sec * 1_000_000_000 + time.tv_nsec
}

fn monotonic_ns() -> i64 {
    clock_ns(ClockId::Monotonic)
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
    let mut offset = clock_ns(ClockId::Boottime) - monotonic_ns();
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
        let boot_now = clock_ns(ClockId::Boottime);
        let now = monotonic_ns();
        // Native camerad and modelV2 EOF share BOOTTIME. Match in that domain,
        // then move both timestamps to cereal's MONOTONIC for ages and resets.
        let sampled_offset = boot_now - now;
        if sampled_offset.abs_diff(offset) > 1_000_000 {
            offset = sampled_offset;
            frames.clear();
            daemon.invalidate(now);
            continue;
        }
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
