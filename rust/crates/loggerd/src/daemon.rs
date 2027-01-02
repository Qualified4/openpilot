use crate::{
    clock, diagnostics,
    encoder::{Encoder, Stream},
    metadata::Environment,
    rotation::Rotation,
    writer::{identifier, Logger},
    Error,
};
use openpilot_cereal::log_capnp::event;
use openpilot_logging::{log_site, record::Level};
use openpilot_messaging::services::{Service, SERVICES};
use openpilot_msgq::{MultiSubscriber, Subscription};
use openpilot_params::Params;
use std::{
    sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    },
    time::Duration,
};

struct ServiceState {
    service: &'static Service,
    counter: u64,
    encoder: Option<Encoder>,
}

pub fn run(environment: Environment) -> Result<(), Error> {
    diagnostics::initialize(environment.device_name()?);
    let signal = Arc::new(AtomicUsize::new(0));
    for value in [
        signal_hook::consts::SIGINT,
        signal_hook::consts::SIGTERM,
        rustix::process::Signal::POWER.as_raw(),
    ] {
        signal_hook::flag::register_usize(value, Arc::clone(&signal), usize::try_from(value)?)?;
    }
    if environment.device != openpilot_cereal::log_capnp::init_data::DeviceType::Pc {
        let mut cores = rustix::thread::CpuSet::new();
        for index in 0..4 {
            cores.set(index);
        }
        rustix::thread::sched_setaffinity(None, &cores).map_err(std::io::Error::from)?;
    }
    let params = Params::for_runtime()?;
    let record_audio = crate::encoder::record_audio(&params)?;
    let mut states = Vec::new();
    for service in SERVICES {
        let stream = Stream::from_service(service.name);
        if service.should_log
            || stream.is_some()
            || (service.name == "rawAudioData" && record_audio)
        {
            states.push(ServiceState {
                service,
                counter: 0,
                encoder: stream
                    .map(|stream| Encoder::new(stream, &params))
                    .transpose()?,
            });
        }
    }
    states.sort_unstable_by_key(|state| state.service.name);
    for state in &states {
        diagnostics::emit(
            log_site!(),
            Level::Debug,
            format!("logging {}", state.service.name),
        );
    }
    let specifications: Vec<_> = states
        .iter()
        .map(|state| Subscription {
            endpoint: state.service.name,
            capacity: state.service.queue_size,
            polled: true,
        })
        .collect();
    let mut subscribers = MultiSubscriber::queued_for_runtime(&specifications)?;
    let route = identifier(&params, "RouteCount", &environment.log_root)?;
    let mut logger = Logger::new(&environment.log_root, route, environment.route_init_data()?);
    let recorded = record(
        &signal,
        &params,
        record_audio,
        &mut states,
        &mut subscribers,
        &mut logger,
    );
    if let Err(error) = &recorded {
        diagnostics::emit(
            log_site!(),
            Level::Error,
            format!(
                "recording {} segment {}: {error}",
                logger.route, logger.part
            ),
        );
    }
    let signal = signal.load(Ordering::Relaxed) as i32;
    diagnostics::emit(log_site!(), Level::Warning, "closing logger".into());
    let closed = finish_shutdown(
        signal,
        || {
            close_writers(
                &mut logger,
                states.iter_mut().filter_map(|state| state.encoder.as_mut()),
                signal,
            )
        },
        || {
            rustix::fs::sync();
            diagnostics::emit(log_site!(), Level::Error, "sync done".into());
        },
    );
    recorded.and(closed)
}

fn finish_shutdown<T>(signal: i32, close: impl FnOnce() -> T, sync: impl FnOnce()) -> T {
    let power_failure = signal == rustix::process::Signal::POWER.as_raw();
    if power_failure {
        diagnostics::emit(log_site!(), Level::Error, "power failure".into());
    }
    let result = close();
    if power_failure {
        sync();
    }
    result
}

fn close_writers<'a>(
    logger: &mut Logger,
    encoders: impl Iterator<Item = &'a mut Encoder>,
    signal: i32,
) -> Result<(), Error> {
    let now = clock::now();
    let mut result = logger.close(signal, now.as_ref().copied().unwrap_or(0));
    result = now.map(|_| ()).and(result);
    for encoder in encoders {
        result = result.and(encoder.close());
    }
    result
}

fn record(
    signal: &AtomicUsize,
    params: &Params,
    record_audio: bool,
    states: &mut [ServiceState],
    subscribers: &mut MultiSubscriber,
    logger: &mut Logger,
) -> Result<(), Error> {
    let mut rotation = Rotation {
        test_mode: std::env::var_os("LOGGERD_TEST").is_some(),
        ..Rotation::default()
    };
    rotate(logger, &mut rotation)?;
    logger.announce(params);
    let mut message_count = 0_u64;
    let mut byte_count = 0_u64;
    let mut receive_buffer = Vec::new();
    let started = clock::now()?;
    // Logging needs no low latency: scan the ~140 queues at most every 10 ms
    // and drain what came meanwhile, instead of once per message (~1,150 a
    // second, 21 % of a core on a comma 3X; see msgq's poll_not_before).
    const BATCH: Duration = Duration::from_millis(10);
    let mut last_poll = std::time::Instant::now();
    let power = usize::try_from(rustix::process::Signal::POWER.as_raw())?;
    loop {
        // On a normal stop, drain the last partial batch once, without waiting for new
        // messages. A power failure closes at once.
        let finishing = signal.load(Ordering::Relaxed) != 0;
        let stops = || stops(signal.load(Ordering::Relaxed), power, finishing);
        if stops() {
            break;
        }
        let timeout = if finishing { 0 } else { 1000 };
        let ready =
            subscribers.poll_ready_not_before(Duration::from_millis(timeout), last_poll + BATCH)?;
        last_poll = std::time::Instant::now();
        for index in ready {
            if stops() {
                break;
            }
            let name = states
                .get(index)
                .ok_or(Error::Invalid("native service index"))?
                .service
                .name;
            if matches!(name, "userBookmark" | "audioFeedback") {
                logger.preserve(params)?;
            }
            for count in 0..200 {
                if stops() {
                    break;
                }
                // Encoder packets can be retained across rotation; give those
                // their own allocation. Ordinary log packets are consumed here.
                let mut encoder_bytes = Vec::new();
                let bytes = if states[index].encoder.is_some() {
                    &mut encoder_bytes
                } else {
                    &mut receive_buffer
                };
                if !subscribers.receive_one_into(index, bytes)? {
                    break;
                }
                if name == "rawAudioData" && record_audio {
                    let message = capnp::serialize::read_message_from_flat_slice(
                        &mut bytes.as_slice(),
                        Default::default(),
                    )?;
                    let event = message.get_root::<event::Reader>()?;
                    let event::RawAudioData(data) = event.which()? else {
                        return Err(Error::Invalid("audio event does not match service"));
                    };
                    let data = data?;
                    for state in states.iter_mut() {
                        if let Some(encoder) = &mut state.encoder {
                            if encoder.include_audio {
                                if data.get_sample_rate() > 0 {
                                    encoder.audio_rate = data.get_sample_rate();
                                }
                                if let Some(writer) = &mut encoder.writer {
                                    writer.write_audio(
                                        data.get_data()?,
                                        event.get_log_mono_time() / 1000,
                                        data.get_sample_rate(),
                                    )?;
                                }
                            }
                        }
                    }
                }
                let state = states
                    .get_mut(index)
                    .ok_or(Error::Invalid("native service index"))?;
                match &mut state.encoder {
                    Some(encoder) => {
                        rotation.last_camera_ns = clock::now()?;
                        rotation.stream_seen_ns[encoder.stream.index()] = rotation.last_camera_ns;
                        let outcome = encoder.handle(logger, std::mem::take(bytes))?;
                        byte_count = byte_count.wrapping_add(u64::try_from(outcome.bytes)?);
                        if let Some(part) = outcome.part {
                            rotation.encoder_part[encoder.stream.index()] = Some(part);
                        }
                    }
                    None => {
                        let qlog = state.service.decimation.is_some_and(|frequency| {
                            state.counter.is_multiple_of(u64::from(frequency))
                        });
                        state.counter = state.counter.wrapping_add(1);
                        logger.write(bytes, qlog)?;
                        byte_count = byte_count.wrapping_add(u64::try_from(bytes.len())?);
                    }
                }
                let now = clock::now()?;
                if let Some(reason) = rotation.timeout_reason(now) {
                    diagnostics::emit(log_site!(), Level::Error, reason.into());
                }
                if rotation.due(now, logger.part) {
                    let encoders = states.iter_mut().filter_map(|state| state.encoder.as_mut());
                    byte_count =
                        byte_count.wrapping_add(rotate_encoders(logger, &mut rotation, encoders)?);
                }
                message_count = message_count.wrapping_add(1);
                if message_count.is_multiple_of(10000) {
                    let seconds = (clock::now()? - started) as f64 / 1e9;
                    diagnostics::emit(
                        log_site!(),
                        Level::Debug,
                        format!(
                            "{message_count} messages, {:.2} msg/sec, {:.2} KB/sec",
                            message_count as f64 / seconds,
                            byte_count as f64 * 0.001 / seconds
                        ),
                    );
                }
                if count == 199 {
                    diagnostics::emit(
                        log_site!(),
                        Level::Debug,
                        format!("large volume of '{name}' messages"),
                    );
                }
            }
        }
        if finishing {
            break;
        }
    }
    Ok(())
}

/// Whether to leave the read loop now: a signal, unless this pass is the last drain after a normal one.
fn stops(signal: usize, power: usize, finishing: bool) -> bool {
    signal == power || (signal != 0 && !finishing)
}

fn rotate_encoders<'a>(
    logger: &mut Logger,
    rotation: &mut Rotation,
    encoders: impl Iterator<Item = &'a mut Encoder>,
) -> Result<u64, Error> {
    rotate(logger, rotation)?;
    let mut bytes = 0_u64;
    for encoder in encoders {
        if let Err(error) = encoder.close() {
            diagnostics::emit(
                log_site!(),
                Level::Warning,
                format!("closing previous video segment: {error}"),
            );
        }
        bytes = bytes.wrapping_add(u64::try_from(encoder.flush_current(logger)?)?);
    }
    Ok(bytes)
}

fn rotate(logger: &mut Logger, rotation: &mut Rotation) -> Result<(), Error> {
    rotate_with_clock(logger, rotation, clock::now)
}

fn rotate_with_clock(
    logger: &mut Logger,
    rotation: &mut Rotation,
    mut now: impl FnMut() -> Result<u64, Error>,
) -> Result<(), Error> {
    logger.next(now()?)?;
    rotation.last_rotation_ns = now()?;
    diagnostics::emit(
        log_site!(),
        Level::Warning,
        format!(
            "{} {}",
            if logger.part == 0 {
                "logging to"
            } else {
                "rotated to"
            },
            logger.path()?.display()
        ),
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_normal_stop_allows_one_last_drain_and_a_power_failure_none() {
        let (term, power) = (15, 30);
        assert!(!stops(0, power, false));
        assert!(stops(term, power, false));
        assert!(!stops(term, power, true));
        assert!(stops(power, power, false) && stops(power, power, true));
    }

    #[test]
    fn power_failure_syncs_after_closing_even_on_error() {
        let order = std::cell::RefCell::new(Vec::new());
        let result = finish_shutdown(
            rustix::process::Signal::POWER.as_raw(),
            || {
                order.borrow_mut().push("close_writers");
                Err::<(), _>("close failed")
            },
            || order.borrow_mut().push("sync"),
        );
        assert_eq!(result, Err("close failed"));
        assert_eq!(*order.borrow(), ["close_writers", "sync"]);
        finish_shutdown(0, || (), || panic!("unexpected sync"));
    }

    #[test]
    fn a_failed_video_close_keeps_its_lock_and_finishes_other_writers() {
        use crate::media::{Packet, VideoSpec, VideoWriter};
        use openpilot_cereal::log_capnp::encode_index::Type;
        use std::os::unix::fs::symlink;
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(&root.path().join("params"), "d").unwrap();
        let mut logger = Logger::new(root.path(), "route".into(), Vec::new());
        logger.next(1).unwrap();
        let path = logger.path().unwrap().to_path_buf();
        symlink("/dev/full", path.join("bad.hevc")).unwrap();
        let mut encoders = Vec::new();
        for name in ["bad.hevc", "good.hevc"] {
            let mut encoder = Encoder::new(Stream::Road, &params).unwrap();
            let mut writer = VideoWriter::open(
                &path.join(name),
                VideoSpec {
                    width: 16,
                    height: 16,
                    fps: 20,
                    audio_rate: None,
                    codec: Type::FullHEVC,
                },
            )
            .unwrap();
            writer
                .write(Packet {
                    data: &[42],
                    timestamp_us: 1,
                    configuration: false,
                    keyframe: true,
                })
                .unwrap();
            encoder.writer = Some(writer);
            encoders.push(encoder);
        }
        let error = close_writers(&mut logger, encoders.iter_mut(), 0).unwrap_err();
        assert!(error.to_string().contains("bad.hevc.lock"));
        assert!(path.join("bad.hevc.lock").exists());
        assert!(!path.join("good.hevc.lock").exists());
        assert_eq!(std::fs::read(path.join("good.hevc")).unwrap(), [42]);
        assert!(!path.join("rlog.lock").exists());
    }

    #[test]
    fn rotation_keeps_only_the_failed_lock_and_records_queued_frames() {
        use openpilot_cereal::log_capnp::encode_index::Type;
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(&root.path().join("params"), "d").unwrap();
        params.put("RecordRoadCam", b"2").unwrap();
        let mut logger = Logger::new(root.path(), "route".into(), Vec::new());
        logger.next(1).unwrap();
        let old = logger.path().unwrap().to_owned();
        std::os::unix::fs::symlink("/dev/full", old.join("fcamera.hevc")).unwrap();
        let mut encoders = Vec::new();
        for stream in [Stream::Road, Stream::Wide] {
            let mut encoder = Encoder::new(stream, &params).unwrap();
            for part in [0, 1] {
                let mut message = capnp::message::Builder::new_default();
                let event = message.init_root::<event::Builder>();
                let mut data = if stream == Stream::Road {
                    event.init_road_encode_data()
                } else {
                    event.init_wide_road_encode_data()
                };
                data.set_data(&[42]);
                let mut index = data.init_idx();
                index.set_flags(8);
                index.set_segment_num(part);
                index.set_type(Type::FullHEVC);
                encoder
                    .handle(
                        &mut logger,
                        capnp::serialize::write_message_to_words(&message),
                    )
                    .unwrap();
            }
            encoders.push(encoder);
        }
        assert!(
            rotate_encoders(&mut logger, &mut Rotation::default(), encoders.iter_mut()).unwrap()
                > 0
        );
        assert_eq!(logger.part, 1);
        assert!(old.join("fcamera.hevc.lock").is_file());
        assert!(!old.join("ecamera.hevc.lock").exists());
        assert!(!old.join("rlog.lock").exists());
        let next = logger.path().unwrap().to_owned();
        close_writers(&mut logger, encoders.iter_mut(), 0).unwrap();
        for video in ["fcamera.hevc", "ecamera.hevc"] {
            assert_eq!(std::fs::read(next.join(video)).unwrap(), [42]);
            assert!(!next.join(format!("{video}.lock")).exists());
        }
    }

    #[test]
    fn starts_rotation_timeout_after_opening_and_writing_the_new_segment() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("route--0/rlog.zst");
        let mut logger = Logger::new(root.path(), "route".into(), Vec::new());
        let mut rotation = Rotation::default();
        let mut calls = 0;
        rotate_with_clock(&mut logger, &mut rotation, || {
            calls += 1;
            assert_eq!(path.exists(), calls == 2);
            Ok(if calls == 1 {
                1_000_000_000
            } else {
                9_000_000_000
            })
        })
        .unwrap();
        assert_eq!(calls, 2);
        assert!(!rotation.due(61_000_000_001, logger.part));
        assert!(rotation.due(69_000_000_001, logger.part));
        logger.close(0, 70_000_000_000).unwrap();
    }
}
