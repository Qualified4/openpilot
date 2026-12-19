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
        atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering},
        Arc,
    },
    time::Duration,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Nv12Band {
    y_start: usize,
    y_end: usize,
    uv_start: usize,
    uv_end: usize,
}

impl Nv12Band {
    /// Computes the byte ranges `[y_start..y_end)` and `[uv_start..uv_end)` needed for an NV12
    /// strip spanning `y_min..=y_max`. Includes 1 guard row below `y_max` (clamped) and the
    /// full bilinear UV row pair `(y_min/2)..=(y_max/2 + 1)` (clamped) so both 1D and 2D paths
    /// read 100% valid pixels identical to a full-frame copy.
    fn from_y_bounds(
        y_min: usize,
        y_max: usize,
        width: usize,
        height: usize,
        stride: usize,
        uv_offset: usize,
        len: usize,
    ) -> Option<Self> {
        if width == 0
            || height < 2
            || !width.is_multiple_of(2)
            || !height.is_multiple_of(2)
            || stride < width
            || uv_offset < stride.checked_mul(height)?
            || y_min > y_max
            || y_max >= height
        {
            return None;
        }
        let ch = height / 2;
        let uv_plane_end = uv_offset.checked_add(stride.checked_mul(ch)?)?;
        if len < uv_plane_end {
            return None;
        }
        let y_row_end = (y_max + 1).min(height - 1);
        let uv_row_start = y_min / 2;
        let uv_row_end = (y_max / 2 + 1).min(ch - 1);
        Some(Self {
            y_start: y_min * stride,
            y_end: (y_row_end + 1) * stride,
            uv_start: uv_offset + uv_row_start * stride,
            uv_end: uv_offset + (uv_row_end + 1) * stride,
        })
    }

    #[cfg(test)]
    fn copied_bytes(self) -> usize {
        (self.y_end - self.y_start) + (self.uv_end - self.uv_start)
    }
}

/// Copies `[offset..offset + dst.len())` from a live 8-byte-aligned VisionIPC mapping using the
/// exact atomic access widths (`AtomicU64` below `word_end`, `AtomicU8` for tail bytes) defined by
/// `openpilot-msgq`'s `ImageMemory`.
///
/// # Safety
/// `base_addr` must be an 8-byte-aligned exposed provenance address of a live mapping of at least
/// `data_len` bytes, and `offset + dst.len() <= data_len`.
unsafe fn copy_atomic_range(base_addr: usize, data_len: usize, offset: usize, dst: &mut [u8]) {
    debug_assert!(base_addr != 0 && base_addr.is_multiple_of(8));
    debug_assert!(offset.checked_add(dst.len()).is_some_and(|e| e <= data_len));
    let word_end = data_len / 8 * 8;
    let base = std::ptr::with_exposed_provenance::<u8>(base_addr);
    let mut pos = offset;
    let end = offset + dst.len();
    let mut out = 0usize;
    let word_region_end = end.min(word_end);

    // 1. Leading unaligned prefix inside the first 8-byte atomic word.
    if pos < word_region_end && !pos.is_multiple_of(8) {
        let word_off = pos & !7;
        let word = AtomicU64::from_ptr(base.add(word_off).cast::<u64>() as *mut u64)
            .load(Ordering::Relaxed)
            .to_ne_bytes();
        let in_word = pos - word_off;
        let take = (8 - in_word).min(word_region_end - pos);
        dst[out..out + take].copy_from_slice(&word[in_word..in_word + take]);
        pos += take;
        out += take;
    }

    // 2. Bulk aligned 8-byte atomic words.
    let aligned_end = word_region_end & !7;
    while pos < aligned_end {
        let word =
            AtomicU64::from_ptr(base.add(pos).cast::<u64>() as *mut u64).load(Ordering::Relaxed);
        dst[out..out + 8].copy_from_slice(&word.to_ne_bytes());
        pos += 8;
        out += 8;
    }

    // 3. Trailing partial bytes inside the last complete 8-byte atomic word.
    if pos < word_region_end {
        let word = AtomicU64::from_ptr(base.add(pos).cast::<u64>() as *mut u64)
            .load(Ordering::Relaxed)
            .to_ne_bytes();
        let take = word_region_end - pos;
        dst[out..out + take].copy_from_slice(&word[..take]);
        pos += take;
        out += take;
    }

    // 4. Tail bytes beyond `word_end` (accessed via byte atomics).
    while pos < end {
        dst[out] = AtomicU8::from_ptr(base.add(pos) as *mut u8).load(Ordering::Relaxed);
        pos += 1;
        out += 1;
    }
}

/// Copies only the active Y and UV row bands of an NV12 frame into their matching offsets in `dst`.
///
/// # Safety
/// Same requirements as `copy_atomic_range`; `dst.len() >= data_len` and `band` lies within `data_len`.
unsafe fn copy_nv12_band_atomic(base_addr: usize, data_len: usize, band: Nv12Band, dst: &mut [u8]) {
    copy_atomic_range(
        base_addr,
        data_len,
        band.y_start,
        &mut dst[band.y_start..band.y_end],
    );
    copy_atomic_range(
        base_addr,
        data_len,
        band.uv_start,
        &mut dst[band.uv_start..band.uv_end],
    );
}

#[derive(Clone, Copy, Debug)]
struct RetainedSlot {
    index: usize,
    data_address: usize,
    generation: u64,
}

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct BoottimeOffset {
    value: i64,
    calibrated: bool,
}

fn init_boottime_offset(
    monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> BoottimeOffset {
    let (clean, last) = sample_boottime_offset_raw(monotonic, boottime);
    match clean {
        Some(value) => BoottimeOffset {
            value,
            calibrated: true,
        },
        None => BoottimeOffset {
            value: last,
            calibrated: false,
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FrameEofAction {
    Process,
    Duplicate,
    Restarted,
}

fn sync_boottime_offset<B>(
    offset: &mut BoottimeOffset,
    frames: &mut FrameBuffer<B>,
    daemon: &mut Daemon,
    last_eof_boot: &mut Option<u64>,
    mut monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> Option<i64> {
    let sampled = sample_boottime_offset(&mut monotonic, boottime);
    let now = monotonic();
    let Some(sampled) = sampled else {
        return Some(now);
    };
    let jumped = sampled.abs_diff(offset.value) > OFFSET_JUMP_THRESHOLD_NS;
    if jumped {
        offset.value = sampled;
        offset.calibrated = true;
        frames.clear();
        *last_eof_boot = None;
        daemon.invalidate(now);
        return None;
    }
    if !offset.calibrated {
        offset.value = sampled;
        offset.calibrated = true;
        frames.clear();
    }
    Some(now)
}

fn check_camera_eof(
    last_eof_boot: &mut Option<u64>,
    daemon: &mut Daemon,
    eof_boot: u64,
    stamp: i64,
) -> FrameEofAction {
    if last_eof_boot.is_some_and(|last| eof_boot < last) {
        daemon.invalidate(stamp);
        *last_eof_boot = None;
        FrameEofAction::Restarted
    } else if *last_eof_boot == Some(eof_boot) {
        FrameEofAction::Duplicate
    } else {
        FrameEofAction::Process
    }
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

fn apply_startup_placement(
    watcher: &mut crate::tail::PlacementWatcher,
    on_device: bool,
    mut apply: impl FnMut(u64, i32) -> crate::tail::AppliedScheduling,
) -> crate::tail::Sides {
    let target = watcher.current();
    if !on_device {
        let observed = crate::tail::observe_scheduling();
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} reason={} on_device=false {}",
            target.cpu_mask,
            target.sides.as_str(),
            target.reason.as_str(),
            observed.format_summary("observed"),
        );
        return target.sides;
    }
    let applied = apply(target.cpu_mask, crate::tail::DEFAULT_NICE);
    if applied.affinity_verified(target.cpu_mask) {
        watcher.commit(target);
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} reason={} status=committed {}",
            target.cpu_mask,
            target.sides.as_str(),
            target.reason.as_str(),
            applied.format_summary("applied"),
        );
        target.sides
    } else {
        // Never enable a side worker when the target affinity mask was not verified by the kernel.
        let active_sides = if watcher.is_env_overridden() {
            target.sides
        } else {
            crate::tail::Sides::Seq
        };
        if !watcher.is_env_overridden() {
            watcher.mark_unapplied(applied.cpu_mask, active_sides);
        }
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} active_sides={} reason={} status=deferred {}",
            target.cpu_mask,
            target.sides.as_str(),
            active_sides.as_str(),
            target.reason.as_str(),
            applied.format_summary("applied"),
        );
        active_sides
    }
}

fn apply_placement_transition(
    watcher: &mut crate::tail::PlacementWatcher,
    recogniser: &mut Recogniser,
    next: crate::tail::Placement,
    on_device: bool,
    mut apply: impl FnMut(u64, i32) -> crate::tail::AppliedScheduling,
) -> bool {
    if !on_device {
        let observed = crate::tail::observe_scheduling();
        recogniser.set_sides(next.sides);
        watcher.commit(next);
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} reason={} on_device=false {}",
            next.cpu_mask,
            next.sides.as_str(),
            next.reason.as_str(),
            observed.format_summary("observed"),
        );
        return true;
    }
    // Join and drop any existing worker thread before switching CPU affinity without mutating
    // `recogniser.sides` yet, so no stale worker survives on the old mask and a refused
    // affinity change never spawns a worker on the old core (e.g. core 4).
    recogniser.drop_worker();
    let applied = apply(next.cpu_mask, crate::tail::DEFAULT_NICE);
    if applied.affinity_verified(next.cpu_mask) {
        recogniser.set_sides(next.sides);
        watcher.commit(next);
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} reason={} status=committed {}",
            next.cpu_mask,
            next.sides.as_str(),
            next.reason.as_str(),
            applied.format_summary("applied"),
        );
        true
    } else {
        watcher.mark_unverified();
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} active_sides={} reason={} status=deferred {}",
            next.cpu_mask,
            next.sides.as_str(),
            recogniser.sides.as_str(),
            next.reason.as_str(),
            applied.format_summary("applied"),
        );
        false
    }
}

pub fn run() -> anyhow::Result<()> {
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [libc::SIGTERM, libc::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stopping))?;
    }
    let on_device = std::path::Path::new("/TICI").is_file();
    let mut placement_watcher = crate::tail::PlacementWatcher::for_runtime(monotonic_ns());
    let initial_sides = apply_startup_placement(
        &mut placement_watcher,
        on_device,
        crate::tail::apply_scheduling,
    );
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
    let mut camera_generation = 0u64;
    let mut frames: FrameBuffer<RetainedSlot> = FrameBuffer::default();
    let mut pixels = Vec::new();
    let mut recogniser = Recogniser::new(model);
    recogniser.set_sides(initial_sides);
    let mut daemon = Daemon::new(recogniser);
    let mut last_error = None;
    let mut offset = init_boottime_offset(monotonic_ns, || clock_ns(ClockId::Boottime));
    let mut last_eof_boot: Option<u64> = None;
    while !stopping.load(Ordering::Relaxed) {
        if let Some(next_placement) = placement_watcher.poll(monotonic_ns()) {
            apply_placement_transition(
                &mut placement_watcher,
                &mut daemon.recogniser,
                next_placement,
                on_device,
                crate::tail::apply_scheduling,
            );
        }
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
                last_eof_boot = None;
            }
            if !camera.connect()? {
                continue;
            }
            camera_generation = camera_generation.wrapping_add(1);
        }
        for _ in 0..64 {
            let Some(frame) = camera.receive(Duration::ZERO)? else {
                break;
            };
            let metadata = *frame.metadata();
            let data_address = frame.data_address();
            // Live camerad publishes the legacy VIPC valid bit as false.
            frames.push(Buffered {
                frame_id: metadata.frame_id,
                eof: metadata.timestamp_eof,
                buf: RetainedSlot {
                    index: metadata.index,
                    data_address,
                    generation: camera_generation,
                },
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
            &mut last_eof_boot,
            monotonic_ns,
            || clock_ns(ClockId::Boottime),
        ) else {
            continue;
        };
        if u64::try_from(now)
            .ok()
            .and_then(|t| t.checked_sub(published))
            .is_none_or(|age| age > MAX_HOLD_NS as u64)
        {
            continue;
        }
        let Some((frame, kind)) = frames.select(model.frame_id, model.timestamp_eof) else {
            continue;
        };
        let frame_eof_boot = frame.eof;
        let (Ok(eof), Ok(model_eof)) = (
            i64::try_from(frame_eof_boot),
            i64::try_from(model.timestamp_eof),
        ) else {
            continue;
        };
        let stamp = eof - offset.value;
        if !(0..MAX_HOLD_NS).contains(&(now - stamp)) {
            continue;
        }
        if matches!(
            check_camera_eof(&mut last_eof_boot, &mut daemon, frame_eof_boot, stamp),
            FrameEofAction::Duplicate
        ) {
            continue;
        }
        let Ok(model_eof) = (model_eof - offset.value).try_into() else {
            continue;
        };
        model.timestamp_eof = model_eof;
        let retained = camera.retained_buffer(frame.buf.index)?;
        let layout = retained.layout();
        // Never retain a Rust slice into a buffer which camerad can recycle.
        // Verify the producer ID around the single copy (only the active 4.5-20 m row band),
        // then infer on private bytes.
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
        if pixels.len() != layout.len {
            pixels.resize(layout.len, 0);
        }
        if let Some((y_min, y_max)) =
            daemon.strip_y_bounds(&model, now, stamp, layout.width, layout.height)
        {
            if let Some(band) = Nv12Band::from_y_bounds(
                y_min,
                y_max,
                layout.width,
                layout.height,
                layout.stride,
                layout.uv_offset,
                layout.len,
            ) {
                if frame.buf.generation == camera_generation
                    && frame.buf.data_address != 0
                    && frame.buf.data_address % 8 == 0
                {
                    // SAFETY: `retained` borrows `&camera` for the same connection generation,
                    // keeping the VisionIPC mapping live for `layout.len` bytes; `band` is
                    // bounds-checked within `layout.len`, and producer recycling is verified
                    // around the copy via `drop_reason`.
                    unsafe {
                        copy_nv12_band_atomic(
                            frame.buf.data_address,
                            layout.len,
                            band,
                            &mut pixels,
                        );
                    }
                } else {
                    retained.copy_into(&mut pixels)?;
                }
            } else {
                retained.copy_into(&mut pixels)?;
            }
        }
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
        let step = daemon.step(
            &model,
            now,
            Some((frame.frame_id, stamp as u64, &image, kind, frame.recv_ns)),
            monotonic_ns,
            |now| (now - stamp >= MAX_HOLD_NS).then_some("hold"),
        );
        if daemon.last_stamp == Some(stamp) {
            last_eof_boot = Some(frame_eof_boot);
        }
        match step {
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
            BoottimeOffset {
                value: 5_000_000_000,
                calibrated: false,
            }
        );

        let mut m = [4_000_000_000i64, 4_000_020_000].into_iter();
        let mut b = [9_000_010_000i64].into_iter();
        assert_eq!(
            init_boottime_offset(|| m.next().unwrap(), || b.next().unwrap()),
            BoottimeOffset {
                value: 5_000_000_000,
                calibrated: true,
            }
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
        let mut offset = BoottimeOffset {
            value: 5_000_000_000,
            calibrated: true,
        };
        let mut last_eof_boot = Some(15_000_000_000u64);

        // 1. All 3 attempts preempted with strictly monotonic MONOTONIC timestamps and
        //    120 ms brackets whose midpoint error is -60 ms (> 50 ms jump threshold).
        //    Proves the 200 us bracket filter rejects preemption independently of the 50 ms gate.
        let mut m = [
            10_000_000_000i64,
            10_120_000_000,
            10_121_000_000,
            10_241_000_000,
            10_242_000_000,
            10_362_000_000,
            10_363_000_000, // final `now`
        ]
        .into_iter();
        let mut b = [15_000_000_000i64, 15_121_000_000, 15_242_000_000].into_iter();
        let now = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(now, Some(10_363_000_000));
        assert_eq!(
            offset,
            BoottimeOffset {
                value: 5_000_000_000,
                calibrated: true,
            }
        );
        assert_eq!(frames.frames.len(), 1);
        assert_eq!(last_eof_boot, Some(15_000_000_000));
        assert_eq!(daemon.last_stamp, Some(initial_stamp));

        // 2. Tight bracket within 50 ms threshold (exact boundary +50_000_000 ns) while
        //    already calibrated -> keeps calibrated offset stable without clearing frames
        //    or invalidating daemon.
        let mut m = [11_000_000_000i64, 11_000_020_000, 11_000_030_000].into_iter();
        let mut b = [16_050_010_000i64].into_iter();
        let now = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(now, Some(11_000_030_000));
        assert_eq!(
            offset,
            BoottimeOffset {
                value: 5_000_000_000,
                calibrated: true,
            }
        );
        assert_eq!(frames.frames.len(), 1);
        assert_eq!(last_eof_boot, Some(15_000_000_000));
        assert_eq!(daemon.last_stamp, Some(initial_stamp));

        // 3. Attempt 1 preempted (3 ms), attempt 2 tight with strictly monotonic timestamps
        //    and genuine suspend jump (+50_000_001 ns > 50 ms) -> updates offset, clears
        //    frames & last_eof_boot, and invalidates daemon.
        let jump_now = 12_004_100_000i64;
        let mut m = [
            12_000_000_000i64,
            12_003_000_000, // attempt 1 preempted (3 ms)
            12_004_000_000,
            12_004_040_000, // attempt 2 tight (40 us), mid = 12_004_020_000
            jump_now,       // final `now`
        ]
        .into_iter();
        let mut b = [
            17_000_000_000i64,
            17_054_020_001, // offset = 5_050_000_001 (+50_000_001 ns > 50 ms)
        ]
        .into_iter();
        let res = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            || m.next().unwrap(),
            || b.next().unwrap(),
        );
        assert_eq!(res, None);
        assert_eq!(
            offset,
            BoottimeOffset {
                value: 5_050_000_001,
                calibrated: true,
            }
        );
        assert!(frames.frames.is_empty());
        assert!(last_eof_boot.is_none());
        assert!(daemon.last_stamp.is_none());
        let side = || {
            filter_input(
                "unknown",
                "unknown",
                0.,
                0.,
                jump_now,
                false,
                "lane_prob_dip",
            )
        };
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

    #[test]
    fn initial_fallback_error_is_silently_calibrated_on_first_tight_sample() {
        let true_offset = 5_000_000_000i64;
        // Startup: 3 consecutive 90 ms wide brackets (strictly monotonic) produce a
        // -45 ms fallback error with calibrated == false.
        let mut init_m = [
            10_000_000_000i64,
            10_090_000_000,
            10_091_000_000,
            10_181_000_000,
            10_182_000_000,
            10_272_000_000,
        ]
        .into_iter();
        let mut init_b = [
            10_000_000_000 + true_offset,
            10_091_000_000 + true_offset,
            10_182_000_000 + true_offset,
        ]
        .into_iter();
        let mut offset = init_boottime_offset(|| init_m.next().unwrap(), || init_b.next().unwrap());
        assert_eq!(
            offset,
            BoottimeOffset {
                value: true_offset - 45_000_000,
                calibrated: false,
            }
        );

        let mut daemon = Daemon::new(Recogniser::new(load_model().unwrap()));
        let initial_stamp = 10_500_000_000i64;
        daemon.last_stamp = Some(initial_stamp);
        let mut last_eof_boot: Option<u64> = None;
        let mut frames: FrameBuffer<usize> = FrameBuffer::default();
        frames.push(Buffered {
            frame_id: 1,
            eof: (10_480_000_000 + true_offset) as u64,
            buf: 0,
            recv_ns: initial_stamp,
        });

        // First normal 20 us tight bracket: immediately corrects the -45 ms error,
        // clears stale pre-calibration frames once, sets calibrated = true, and
        // never invalidates daemon.
        let mut m1 = [11_000_000_000i64, 11_000_020_000, 11_000_030_000].into_iter();
        let mut b1 = [11_000_010_000 + true_offset].into_iter();
        let now1 = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            || m1.next().unwrap(),
            || b1.next().unwrap(),
        );
        assert_eq!(now1, Some(11_000_030_000));
        assert_eq!(
            offset,
            BoottimeOffset {
                value: true_offset,
                calibrated: true,
            }
        );
        assert!(frames.frames.is_empty());
        assert_eq!(daemon.last_stamp, Some(initial_stamp));
        let side = || {
            filter_input(
                "unknown",
                "unknown",
                0.,
                0.,
                initial_stamp,
                false,
                "lane_prob_dip",
            )
        };
        let pkt = daemon.packet(
            1,
            initial_stamp,
            &[side(), side()],
            &[Confirmed::default(), Confirmed::default()],
            initial_stamp,
            json!({}),
        );
        assert!(pkt["left"]["displayResetNs"].is_null());
        assert!(pkt["right"]["displayResetNs"].is_null());

        // Subsequent frame with 20 ms camera EOF latency is preserved and passes the
        // `0..MAX_HOLD_NS` age gate (previously rejected at -25 ms before calibration).
        let frame_eof = (11_030_000_000 + true_offset) as u64;
        frames.push(Buffered {
            frame_id: 2,
            eof: frame_eof,
            buf: 1,
            recv_ns: 11_035_000_000,
        });
        let mut m2 = [11_050_000_000i64, 11_050_020_000, 11_050_030_000].into_iter();
        let mut b2 = [11_050_010_000 + true_offset].into_iter();
        let now2 = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            || m2.next().unwrap(),
            || b2.next().unwrap(),
        )
        .unwrap();
        assert_eq!(now2, 11_050_030_000);
        assert_eq!(frames.frames.len(), 1);
        assert_eq!(daemon.last_stamp, Some(initial_stamp));
        let stamp = (frame_eof as i64) - offset.value;
        let age = now2 - stamp;
        assert_eq!(age, 20_030_000);
        assert!((0..MAX_HOLD_NS).contains(&age));
    }

    #[test]
    fn nearest_reselection_under_tight_jitter_skips_duplicate_and_real_eof_regression_restarts() {
        let true_offset = 5_000_000_000i64;
        let mut offset = BoottimeOffset {
            value: true_offset,
            calibrated: true,
        };
        let mut daemon = Daemon::new(Recogniser::new(load_model().unwrap()));
        let mut frames: FrameBuffer<usize> = FrameBuffer::default();
        let mut last_eof_boot: Option<u64> = None;

        // Frame 42 buffered and selected exact on first model input.
        let frame42_mono = 10_000_000_000i64;
        let frame42_eof = (frame42_mono + true_offset) as u64;
        frames.push(Buffered {
            frame_id: 42,
            eof: frame42_eof,
            buf: 0,
            recv_ns: frame42_mono + 5_000_000,
        });
        let (f, kind) = frames.select(42, frame42_eof).unwrap();
        assert_eq!((f.frame_id, kind), (42, "exact"));
        let stamp42 = (f.eof as i64) - offset.value;
        assert_eq!(
            check_camera_eof(&mut last_eof_boot, &mut daemon, f.eof, stamp42),
            FrameEofAction::Process
        );
        daemon.last_stamp = Some(stamp42);
        last_eof_boot = Some(f.eof);

        // Next model input arrives 49 ms later without frame 43 -> selects frame 42 as `nearest`.
        // Tight 20 us brackets jitter +1 us then -1 us: calibrated offset stays fixed,
        // frame 42 is skipped as Duplicate, and daemon is never invalidated.
        for (idx, jitter_ns) in [1_000i64, -1_000i64].into_iter().enumerate() {
            let base_m = 10_060_000_000 + (idx as i64) * 5_000_000;
            let mut m = [base_m, base_m + 20_000, base_m + 30_000].into_iter();
            let mut b = [base_m + 10_000 + true_offset + jitter_ns].into_iter();
            let now = sync_boottime_offset(
                &mut offset,
                &mut frames,
                &mut daemon,
                &mut last_eof_boot,
                || m.next().unwrap(),
                || b.next().unwrap(),
            )
            .unwrap();
            assert_eq!(offset.value, true_offset);
            let (selected, match_kind) = frames
                .select(43 + idx as u32, frame42_eof + 49_000_000)
                .unwrap();
            assert_eq!((selected.frame_id, match_kind), (42, "nearest"));
            let stamp = (selected.eof as i64) - offset.value;
            assert!((0..MAX_HOLD_NS).contains(&(now - stamp)));
            assert_eq!(
                check_camera_eof(&mut last_eof_boot, &mut daemon, selected.eof, stamp),
                FrameEofAction::Duplicate
            );
            assert_eq!(daemon.last_stamp, Some(stamp42));
            assert_eq!(last_eof_boot, Some(frame42_eof));
        }

        // Defense B independently prevents false restart even if converted `stamp` shifts
        // by -1 us while raw BOOTTIME EOF is identical.
        assert_eq!(
            check_camera_eof(
                &mut last_eof_boot,
                &mut daemon,
                frame42_eof,
                stamp42 - 1_000
            ),
            FrameEofAction::Duplicate
        );
        assert_eq!(daemon.last_stamp, Some(stamp42));

        // Genuine camera restart: raw BOOTTIME EOF goes backward -> invalidates daemon
        // and updates displayResetNs.
        let restart_eof = frame42_eof - 1_000_000;
        let restart_stamp = (restart_eof as i64) - offset.value;
        assert_eq!(
            check_camera_eof(&mut last_eof_boot, &mut daemon, restart_eof, restart_stamp),
            FrameEofAction::Restarted
        );
        assert!(daemon.last_stamp.is_none());
        assert!(last_eof_boot.is_none());
        let side = || {
            filter_input(
                "unknown",
                "unknown",
                0.,
                0.,
                restart_stamp,
                false,
                "lane_prob_dip",
            )
        };
        let pkt = daemon.packet(
            1,
            restart_stamp,
            &[side(), side()],
            &[Confirmed::default(), Confirmed::default()],
            restart_stamp,
            json!({}),
        );
        assert_eq!(pkt["left"]["displayResetNs"], restart_stamp);
        assert_eq!(pkt["right"]["displayResetNs"], restart_stamp);
    }

    #[test]
    fn partial_nv12_band_copy_matches_full_frame_bit_identically() {
        use crate::messages::{Calibration, CarState, DeviceState, Line, ModelV2};
        use crate::strip::{self, RemapRule, StripScratch, DEFAULT_STRIP};

        // 1. Realistic C4 os04c10 padded NV12 layout (1344x760, stride 1408, uv_offset 1408*760+128)
        let (width, height, stride) = (1344usize, 760usize, 1408usize);
        let uv_offset = stride * height + 128;
        let len = uv_offset + stride * (height / 2);
        // 8-byte aligned backing allocation simulating VisionIPC mmap.
        let words = len.div_ceil(8);
        let mut aligned_src = vec![0u64; words];
        let src_bytes: &mut [u8] =
            unsafe { std::slice::from_raw_parts_mut(aligned_src.as_mut_ptr().cast::<u8>(), len) };
        let mut seed = 0x1234_5678u32;
        for b in src_bytes.iter_mut() {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            *b = (seed >> 24) as u8;
        }
        let src_addr = src_bytes.as_ptr().expose_provenance();

        let mut daemon = Daemon::new(Recogniser::new(load_model().unwrap()));
        let stamp = 20_000_000_000i64;
        let lane = |lat: f32| Line {
            x: vec![0., 5., 10., 15., 21., 40.],
            y: vec![lat; 6],
            z: vec![1.22; 6],
        };
        let model = ModelV2 {
            frame_id: 7,
            timestamp_eof: stamp as u64,
            lane_lines: vec![lane(-5.25), lane(-1.75), lane(1.75)],
            lane_line_probs: vec![0.95, 0.95, 0.95],
            lane_change_state: 0,
        };

        // Stale inputs -> strip_y_bounds returns None (0 bytes copied)
        assert_eq!(
            daemon.strip_y_bounds(&model, stamp, stamp, width, height),
            None
        );

        daemon.latest.calibration = Some((
            Calibration {
                cal_status: 1,
                rpy_calib: vec![0.005, -0.008, 0.01],
            },
            true,
            stamp,
        ));
        daemon.latest.car = Some((
            CarState {
                v_ego: 15.0,
                left_blinker: false,
                right_blinker: false,
            },
            stamp,
        ));
        daemon.latest.device = Some((
            DeviceState {
                started: true,
                device_type: 7, // mici
            },
            stamp,
        ));
        daemon.latest.sensor = Some(3); // os04c10

        let (y_min, y_max) = daemon
            .strip_y_bounds(&model, stamp, stamp, width, height)
            .expect("valid strip_y_bounds");
        let band = Nv12Band::from_y_bounds(y_min, y_max, width, height, stride, uv_offset, len)
            .expect("valid Nv12Band");
        // Partial band must copy substantially less than the full 1.53+ MB frame
        assert!(
            band.copied_bytes() < len / 2,
            "expected >50% copy reduction, copied={} full={}",
            band.copied_bytes(),
            len
        );

        // Fill private destination with poison bytes outside the copied band to prove no
        // out-of-band row is ever read by strip extraction.
        let mut partial_pixels = vec![0xA5u8; len];
        unsafe {
            copy_nv12_band_atomic(src_addr, len, band, &mut partial_pixels);
        }
        let full_img = Nv12::from_buffer(src_bytes, width, height, stride, uv_offset).unwrap();
        let part_img =
            Nv12::from_buffer(&partial_pixels, width, height, stride, uv_offset).unwrap();

        let camera = crate::daemon::road_camera("mici", "os04c10").unwrap();
        let k = crate::daemon::intrinsics(camera, width, height);
        let m = strip::projection([0.005, -0.008, 0.01], &k);
        let dist = strip::distances();
        let mut scratch = StripScratch::default();
        for side_idx in [1usize, 2usize] {
            let line = crate::daemon::line_of(&model.lane_lines[side_idx], 0.);
            let r = strip::rows(&line, &m, height, &dist).unwrap();
            let g = strip::maps(&r, &m, DEFAULT_STRIP.half_m, DEFAULT_STRIP.cols);
            for rule in [
                RemapRule::OpenCv,
                RemapRule::KleidiCv { fused: true },
                RemapRule::KleidiCv { fused: false },
            ] {
                let mut st_a = strip::Stages::default();
                let mut st_b = strip::Stages::default();
                let mut out_full = Vec::new();
                let mut out_part = Vec::new();
                strip::sample_timed_into(
                    &full_img,
                    &g,
                    DEFAULT_STRIP,
                    side_idx == 2,
                    rule,
                    &mut st_a,
                    &mut scratch,
                    &mut out_full,
                );
                strip::sample_timed_into(
                    &part_img,
                    &g,
                    DEFAULT_STRIP,
                    side_idx == 2,
                    rule,
                    &mut st_b,
                    &mut scratch,
                    &mut out_part,
                );
                assert_eq!(out_full.len(), out_part.len());
                for (idx, (&a, &b)) in out_full.iter().zip(&out_part).enumerate() {
                    assert_eq!(
                        a.to_bits(),
                        b.to_bits(),
                        "partial vs full NV12 mismatch side={side_idx} rule={rule:?} idx={idx}"
                    );
                }
            }
        }

        // 2. Unaligned stride / uv_offset / odd tail stress test for copy_atomic_range
        let (uw, uh, ustride) = (64usize, 36usize, 66usize);
        let u_uv_off = ustride * uh + 3;
        let u_len = u_uv_off + ustride * (uh / 2) + 5; // non-multiple of 8 tail
        let mut u_aligned = vec![0u64; u_len.div_ceil(8)];
        let u_src: &mut [u8] =
            unsafe { std::slice::from_raw_parts_mut(u_aligned.as_mut_ptr().cast::<u8>(), u_len) };
        for (i, b) in u_src.iter_mut().enumerate() {
            *b = ((i * 131 + 7) % 256) as u8;
        }
        let u_addr = u_src.as_ptr().expose_provenance();
        let u_band = Nv12Band::from_y_bounds(5, 34, uw, uh, ustride, u_uv_off, u_len).unwrap();
        let mut u_dst = vec![0x5Au8; u_len];
        unsafe {
            copy_nv12_band_atomic(u_addr, u_len, u_band, &mut u_dst);
        }
        assert_eq!(
            &u_dst[u_band.y_start..u_band.y_end],
            &u_src[u_band.y_start..u_band.y_end]
        );
        assert_eq!(
            &u_dst[u_band.uv_start..u_band.uv_end],
            &u_src[u_band.uv_start..u_band.uv_end]
        );
        // Also verify tail bytes past word_end via copy_atomic_range
        let mut tail_dst = vec![0u8; 13];
        unsafe {
            copy_atomic_range(u_addr, u_len, u_len - 13, &mut tail_dst);
        }
        assert_eq!(&tail_dst[..], &u_src[u_len - 13..]);

        // 3. Extreme inverted z projection must safely return None without debug overflow
        //    or release wrapping.
        let extreme_lane = Line {
            x: vec![0., 5., 10., 15., 21., 40.],
            y: vec![-1.75; 6],
            z: vec![-1e6, -1e6, 0., 1e18, 1e18, 1e18],
        };
        let extreme_model = ModelV2 {
            frame_id: 8,
            timestamp_eof: stamp as u64,
            lane_lines: vec![extreme_lane.clone(), extreme_lane.clone(), extreme_lane],
            lane_line_probs: vec![0.95, 0.95, 0.95],
            lane_change_state: 0,
        };
        assert_eq!(
            daemon.strip_y_bounds(&extreme_model, stamp, stamp, width, height),
            None
        );
    }

    #[test]
    fn placement_transition_defers_on_affinity_refusal_and_commits_on_retry() {
        use crate::tail::{
            AppliedScheduling, PlacementReason, PlacementWatcher, Sides, DEFAULT_CPUS,
            FALLBACK_LITTLE_CPUS,
        };

        let dir = tempfile::tempdir().unwrap();
        let disp_path = dir.path().join("CcncClusterDisplay");
        std::fs::write(&disp_path, "0").unwrap();

        let ok_sched = |mask: u64, nice: i32| AppliedScheduling {
            policy_ok: true,
            nice_ok: true,
            affinity_ok: true,
            policy_err: None,
            nice_err: None,
            affinity_err: None,
            policy: Some(libc::SCHED_OTHER),
            nice: Some(nice),
            cpu_mask: Some(mask),
        };
        let refused_sched = |actual_mask: u64, nice: i32| AppliedScheduling {
            policy_ok: true,
            nice_ok: true,
            affinity_ok: false,
            policy_err: None,
            nice_err: None,
            affinity_err: Some(libc::EINVAL),
            policy: Some(libc::SCHED_OTHER),
            nice: Some(nice),
            cpu_mask: Some(actual_mask),
        };
        let mismatch_sched = |actual_mask: u64, nice: i32| AppliedScheduling {
            policy_ok: true,
            nice_ok: true,
            affinity_ok: true,
            policy_err: None,
            nice_err: None,
            affinity_err: None,
            policy: Some(libc::SCHED_OTHER),
            nice: Some(nice),
            cpu_mask: Some(actual_mask),
        };

        let mut watcher =
            PlacementWatcher::new(None, None, disp_path.clone(), 10_000_000_000, 1_000_000_000);
        let initial_sides = apply_startup_placement(&mut watcher, true, ok_sched);
        assert_eq!(initial_sides, Sides::Seq);
        let mut recogniser = Recogniser::new(load_model().unwrap());
        recogniser.set_sides(initial_sides);
        assert_eq!(recogniser.sides, Sides::Seq);
        assert!(!recogniser.has_worker());

        // 1. CcncClusterDisplay turns ON while cpuset refuses 0-2 (EINVAL, stays on core 4).
        //    Must keep Seq (no worker on core 4) and leave watcher uncommitted for retry.
        std::fs::write(&disp_path, "1").unwrap();
        let next = watcher
            .poll(11_000_000_000)
            .expect("detect CcncClusterDisplay=1");
        assert_eq!(next.cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(next.sides, Sides::Worker);
        assert!(!apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            next,
            true,
            |_, nice| refused_sched(DEFAULT_CPUS, nice),
        ));
        assert_eq!(recogniser.sides, Sides::Seq);
        assert!(!recogniser.has_worker());
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert_eq!(watcher.current().sides, Sides::Seq);

        // 2. Next 1 Hz poll retries automatically; kernel readback mismatch must also defer.
        let retry1 = watcher
            .poll(12_000_000_000)
            .expect("auto-retry after EINVAL");
        assert_eq!(retry1, next);
        assert!(!apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            retry1,
            true,
            |_, nice| mismatch_sched(DEFAULT_CPUS, nice),
        ));
        assert_eq!(recogniser.sides, Sides::Seq);
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);

        // 3. Next 1 Hz poll retries again and succeeds with verified 0-2 -> commits Worker.
        let retry2 = watcher
            .poll(13_000_000_000)
            .expect("auto-retry after readback mismatch");
        assert!(apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            retry2,
            true,
            ok_sched,
        ));
        assert_eq!(recogniser.sides, Sides::Worker);
        assert_eq!(watcher.current().cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(watcher.current().sides, Sides::Worker);
        assert_eq!(
            watcher.current().reason,
            PlacementReason::ClusterDisplayFallback
        );
        assert_eq!(watcher.poll(14_000_000_000), None);

        // 4. CcncClusterDisplay turns OFF; if core 4 affinity is temporarily refused, drop existing
        //    worker safely, stay in Worker on 0-2, and retry until core 4 succeeds.
        std::fs::write(&disp_path, "0").unwrap();
        let back = watcher
            .poll(15_000_000_000)
            .expect("detect CcncClusterDisplay=0");
        assert_eq!(back.cpu_mask, DEFAULT_CPUS);
        assert_eq!(back.sides, Sides::Seq);
        assert!(!apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            back,
            true,
            |_, nice| refused_sched(FALLBACK_LITTLE_CPUS, nice),
        ));
        assert!(!recogniser.has_worker());
        assert_eq!(recogniser.sides, Sides::Worker);
        assert_eq!(watcher.current().cpu_mask, FALLBACK_LITTLE_CPUS);

        let back_retry = watcher
            .poll(16_000_000_000)
            .expect("auto-retry return to core 4");
        assert!(apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            back_retry,
            true,
            ok_sched,
        ));
        assert_eq!(recogniser.sides, Sides::Seq);
        assert!(!recogniser.has_worker());
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert_eq!(watcher.current().sides, Sides::Seq);
        assert_eq!(watcher.poll(17_000_000_000), None);

        // 5. Startup failure when CcncClusterDisplay=1 must defer Worker (stay Seq) and retry at 1 Hz.
        std::fs::write(&disp_path, "1").unwrap();
        let mut boot_watcher =
            PlacementWatcher::new(None, None, disp_path, 20_000_000_000, 1_000_000_000);
        let boot_sides = apply_startup_placement(&mut boot_watcher, true, |_, nice| {
            refused_sched(DEFAULT_CPUS, nice)
        });
        assert_eq!(boot_sides, Sides::Seq);
        assert_eq!(boot_watcher.current().cpu_mask, DEFAULT_CPUS);
        assert_eq!(boot_watcher.current().sides, Sides::Seq);
        let boot_retry = boot_watcher
            .poll(21_000_000_000)
            .expect("retry deferred startup fallback");
        assert_eq!(boot_retry.cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(boot_retry.sides, Sides::Worker);
    }

    #[test]
    fn placement_transition_restores_original_core_after_partial_mask_and_display_revert() {
        use crate::tail::{
            AppliedScheduling, PlacementReason, PlacementWatcher, Sides, DEFAULT_CPUS,
            FALLBACK_LITTLE_CPUS,
        };

        let dir = tempfile::tempdir().unwrap();
        let disp_path = dir.path().join("CcncClusterDisplay");
        std::fs::write(&disp_path, "0").unwrap();

        let ok_sched = |mask: u64, nice: i32| AppliedScheduling {
            policy_ok: true,
            nice_ok: true,
            affinity_ok: true,
            policy_err: None,
            nice_err: None,
            affinity_err: None,
            policy: Some(libc::SCHED_OTHER),
            nice: Some(nice),
            cpu_mask: Some(mask),
        };
        let partial_sched = |actual_mask: u64, nice: i32| AppliedScheduling {
            policy_ok: true,
            nice_ok: true,
            affinity_ok: true,
            policy_err: None,
            nice_err: None,
            affinity_err: None,
            policy: Some(libc::SCHED_OTHER),
            nice: Some(nice),
            cpu_mask: Some(actual_mask),
        };

        // 1. Confirm default core 4 / Seq at startup.
        let mut watcher =
            PlacementWatcher::new(None, None, disp_path.clone(), 10_000_000_000, 1_000_000_000);
        let initial_sides = apply_startup_placement(&mut watcher, true, ok_sched);
        assert_eq!(initial_sides, Sides::Seq);
        assert!(!watcher.is_dirty());
        let mut recogniser = Recogniser::new(load_model().unwrap());
        recogniser.set_sides(initial_sides);

        // 2. Enable CcncClusterDisplay=1 -> requests 0-2, but kernel only allows CPU 0 (partial mask 0x1).
        //    Verification fails (0x1 != 0x7), so Seq stays active and watcher is marked dirty.
        std::fs::write(&disp_path, "1").unwrap();
        let to_fallback = watcher
            .poll(11_000_000_000)
            .expect("detect CcncClusterDisplay=1");
        assert_eq!(to_fallback.cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(to_fallback.sides, Sides::Worker);
        assert!(!apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            to_fallback,
            true,
            |_, nice| partial_sched(1 << 0, nice),
        ));
        assert_eq!(recogniser.sides, Sides::Seq);
        assert!(!recogniser.has_worker());
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert!(watcher.is_dirty());

        // 3. Revert CcncClusterDisplay=0 before 0-2 ever succeeded: desired (core 4 / Seq) equals
        //    last committed `current`, yet poll() MUST return Some(core 4 / Seq) because
        //    actual kernel affinity diverged to CPU 0 (dirty == true).
        std::fs::write(&disp_path, "0").unwrap();
        let restore = watcher
            .poll(12_000_000_000)
            .expect("must reconcile core 4 after partial mask and HUD revert");
        assert_eq!(restore.cpu_mask, DEFAULT_CPUS);
        assert_eq!(restore.sides, Sides::Seq);
        assert_eq!(restore.reason, PlacementReason::DefaultCore4Seq);
        assert!(apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            restore,
            true,
            ok_sched,
        ));
        assert_eq!(recogniser.sides, Sides::Seq);
        assert!(!recogniser.has_worker());
        assert_eq!(watcher.current().cpu_mask, DEFAULT_CPUS);
        assert!(!watcher.is_dirty());
        assert_eq!(watcher.poll(13_000_000_000), None);

        // 4. Reverse direction: commit 0-2 / Worker, disable CcncClusterDisplay -> partial mask 0x1,
        //    re-enable CcncClusterDisplay=1 -> poll() MUST reconcile 0-2 / Worker and clear dirty.
        std::fs::write(&disp_path, "1").unwrap();
        let fallback_ok = watcher.poll(14_000_000_000).expect("switch to 0-2");
        assert!(apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            fallback_ok,
            true,
            ok_sched,
        ));
        assert!(!watcher.is_dirty());

        std::fs::write(&disp_path, "0").unwrap();
        let back_attempt = watcher.poll(15_000_000_000).expect("attempt core 4");
        assert!(!apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            back_attempt,
            true,
            |_, nice| partial_sched(1 << 0, nice),
        ));
        assert!(watcher.is_dirty());
        assert_eq!(watcher.current().cpu_mask, FALLBACK_LITTLE_CPUS);

        std::fs::write(&disp_path, "1").unwrap();
        let restore_fallback = watcher
            .poll(16_000_000_000)
            .expect("must reconcile 0-2 after partial mask and HUD re-enable");
        assert_eq!(restore_fallback.cpu_mask, FALLBACK_LITTLE_CPUS);
        assert_eq!(restore_fallback.sides, Sides::Worker);
        assert!(apply_placement_transition(
            &mut watcher,
            &mut recogniser,
            restore_fallback,
            true,
            ok_sched,
        ));
        assert!(!watcher.is_dirty());
        assert_eq!(watcher.poll(17_000_000_000), None);
    }
}
