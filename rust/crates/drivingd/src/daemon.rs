use crate::{process, Options};
use openpilot_cereal::car_capnp::car_params;
use openpilot_desire::helper::DesireHelper;
use openpilot_driving_modeld::{
    bus::{self, Inputs},
    diagnostics::{thread_cpu, Backend, FrameDiagnostics, FrameTiming, ModelIdentity, TimingLog},
    indicator, lane_marking, parameters,
    publication::{Output, Publication, Sources},
    state::State,
    turn_gate::TurnGate,
    usb_selection, Error,
};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::Options as SubscriberOptions,
};
use openpilot_model_runtime::catalog::Catalog;
use openpilot_modeld::{
    calibration::DrivingCalibration, camera::receive_pair_traced, inputs::DropTracker,
    model_wire::ModelTiming,
};
use std::{
    env,
    io::Cursor,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

pub struct Configuration {
    pub options: Options,
    pub usb: usb_selection::Configuration,
}

pub fn run(
    config: Configuration,
    logger: &mut Logger,
    timing_log: &TimingLog,
    stop: &Arc<AtomicBool>,
) -> Result<(), Error> {
    let Configuration {
        options,
        usb: usb_config,
    } = config;
    let params = parameters::open()?;
    let catalog = Catalog::load(&options.catalog)?;
    let Some((mut main, mut extra, main_wide)) =
        process::cameras(stop, parameters::use_wide(&params)?, logger)?
    else {
        return Ok(());
    };
    let layout = main
        .client
        .layout()
        .ok_or(Error::Contract("connected camera has no layout"))?;
    // Camera geometry is now fixed. Overlap USB preparation with the internal
    // model load and CarParams wait. Only the publication loop can claim it.
    let camera = [
        u32::try_from(layout.width).map_err(|_| Error::Contract("camera width"))?,
        u32::try_from(layout.height).map_err(|_| Error::Contract("camera height"))?,
    ];
    let status = usb_selection::Status::new(params.clone());
    let usb_discovery = usb_selection::monitor(usb_config, params.clone(), status.clone(), camera)
        .map_err(|error| eprintln!("eGPU discovery unavailable: {error}"))
        .ok();
    // InternalDrivingModel selects a model from internal_model::MODELS; each
    // non-CD210 model is a catalog next to CD210's. Any failure to load it
    // keeps driving on CD210, and the screen badge and Carrot Web show it
    // through InternalDrivingModelStatus.
    let (wanted, mut selection_error) = read_internal_model_selection(&params, |message| {
        if let Err(log_error) =
            logger.emit(log_site!(), Record::text(Level::Error, message.to_owned()))
        {
            eprintln!("{message} (logging failed: {log_error})");
        }
    });
    let cd210 = &openpilot_driving_modeld::internal_model::CD210;
    let alternative = if wanted == cd210 || selection_error.is_some() {
        None
    } else {
        let path = options.catalog.with_file_name(wanted.directory);
        Catalog::load(&path)
            .map_err(|error| selection_error = Some(format!("model files: {error}")))
            .ok()
    };
    let mut runtime = match alternative
        .as_ref()
        .map(|alternative| process::model(alternative, &layout, logger))
    {
        Some(Ok(runtime)) => runtime,
        Some(Err(error)) => {
            selection_error = Some(format!("load: {error}"));
            process::model(&catalog, &layout, logger)?
        }
        None => process::model(&catalog, &layout, logger)?,
    };
    // Loading competes with boot; only the frame loop needs modeld's live
    // scheduling. Promote this thread after the load, before the threads that
    // must inherit it, as the source's modeld does.
    process::configure()?;
    if let Some(error) = &selection_error {
        logger.emit(
            log_site!(),
            Record::text(
                Level::Error,
                format!("{} unavailable, using CD210: {error}", wanted.name),
            ),
        )?;
    }
    status.put(
        "InternalDrivingModelStatus",
        serde_json::json!({
            "selected": wanted.id,
            "running": runtime.model_id(),
            "error": selection_error,
        })
        .to_string(),
    );
    let mut recovery = None;
    let mut usb_first_publication = false;
    let mut subscribers = SubMaster::for_runtime(bus::TOPICS, SubscriberOptions::default())?;
    let mut publishers = PubMaster::for_runtime(bus::OUTPUTS)?;
    let Some(car_params) = process::car_params(&params, stop)? else {
        return Ok(());
    };
    let car_params = capnp::serialize::read_message(
        Cursor::new(car_params),
        capnp::message::ReaderOptions::new(),
    )?;
    logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!(
                "modeld got CarParams: {}",
                car_params
                    .get_root::<car_params::Reader>()?
                    .get_brand()?
                    .to_str()?
            ),
        ),
    )?;
    let mut state = State::new(parameters::settings(&params)?);
    logger.emit(
        log_site!(),
        Record::text(
            Level::Info,
            format!("CameraYawTrimDeg None → {}", state.settings.camera_yaw_trim),
        ),
    )?;
    let mut calibration = DrivingCalibration::default();
    let mut drops = DropTracker::default();
    let mut turn_gate = TurnGate::default();
    let fingerprint = car_params
        .get_root::<car_params::Reader>()?
        .get_car_fingerprint()?
        .to_str()?
        .to_owned();
    let support = indicator::Support::read(car_params.get_root::<car_params::Reader>()?)?;
    // Keep the optional StripNet queue outside the required-message parser.
    let mut stripnet = lane_marking::supported(car_params.get_root::<car_params::Reader>()?)
        .then(lane_marking::subscribe)
        .flatten();
    let mut stripnet_enabled =
        stripnet.is_some() && params.get_bool("CcncExtendedDisplay").unwrap_or(false);
    let supported = support.any();
    let (tesla_signals, native_voice) = {
        let cp = car_params.get_root::<car_params::Reader>()?;
        let brand = cp.get_brand()?.to_str()?;
        let flags = cp.get_flags();
        // carrot voice_indicator.native_indicator: EA_02 or Hyundai SPAS2.
        const HYUNDAI_NATIVE: u32 = (1 << 13) | 1 | (1 << 5); // CANFD | CANFD_HDA2 | ENABLE_BLINKERS
                                                              // carrot 2accb1fa3: a Kick car has no native voice route.
        let native = !cp.get_passive()
            && !support.kick
            && ((brand == "volkswagen" && flags & 16384 != 0)
                || (brand == "hyundai" && flags & HYUNDAI_NATIVE == HYUNDAI_NATIVE));
        (brand == "tesla" && flags & 32 != 0, native) // TeslaFlags.AUTO_TURN_SIGNALS
    };
    let mut publication = Publication::new(
        DesireHelper::new(
            supported,
            if supported {
                indicator::startup_journal()
            } else {
                None
            },
        )
        .with_kick(support.kick)
        .with_tesla(tesla_signals, (process::monotonic() * 1e9) as u64)
        .with_assistant(&fingerprint, native_voice),
    );
    let raw = env::var_os("SEND_RAW_PRED").is_some_and(|value| !value.is_empty());
    let simulation = env::var("SIMULATION")
        .unwrap_or_else(|_| "0".to_owned())
        .trim()
        .parse::<i64>()
        .map_err(|_| Error::Contract("invalid SIMULATION"))?
        != 0;
    let mut navigation_input = openpilot_driving_modeld::navigation::NavigationInput::default();
    let mut frame_count = 0u64;
    let mut camera_gap = openpilot_driving_modeld::camera_gap::CameraGapTrace::default();
    let mut diagnostics = FrameDiagnostics::new(process::monotonic(), runtime.model_id());
    let internal_model = ModelIdentity::Id(runtime.model_id());
    let mut yellow = lane_marking::YellowSolid::default();
    while !stop.load(Ordering::Relaxed) {
        if let Some(candidate) = usb_discovery.as_ref().and_then(|rx| rx.try_recv().ok()) {
            recovery = Some(candidate);
        }
        let loop_start = process::monotonic();
        let cpu_start = thread_cpu();
        if state.begin_iteration() {
            let settings = parameters::settings(&params)?;
            let previous_trim = state.settings.camera_yaw_trim;
            if settings.camera_yaw_trim != previous_trim {
                logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Info,
                        format!(
                            "CameraYawTrimDeg {previous_trim} → {}",
                            settings.camera_yaw_trim
                        ),
                    ),
                )?;
            }
            state.refresh(settings);
        }
        camera_gap.received.clear();
        let Some(pair) =
            receive_pair_traced(&mut main, extra.as_mut(), Some(&mut camera_gap.received))?
        else {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Debug,
                    "camera pair unavailable or out of sync".into(),
                ),
            )?;
            continue;
        };
        let camera_ready = process::monotonic();
        let frame = pair.main();
        let extra_frame = pair.extra();
        runtime.validate_frame(&frame.buffer.layout)?;
        runtime.validate_frame(&extra_frame.buffer.layout)?;
        subscribers.update(Duration::ZERO)?;
        let sources = Inputs::read(&subscribers.state)?;
        sources.update_calibration(
            &subscribers.state,
            &mut calibration,
            state.settings.camera_yaw_trim,
            main_wide,
            extra.is_some(),
        )?;
        let dropped = drops.observe(frame.metadata.frame_id);
        if dropped.prepare_only {
            logger.emit(
                log_site!(),
                Record::text(
                    Level::Error,
                    format!(
                        "camera dropped {} frames; advancing model history",
                        dropped.dropped
                    ),
                ),
            )?;
        }
        let (lateral, longitudinal) = state.action_times();
        let model_controls = openpilot_driving_modeld::usb_model::Controls {
            desire: turn_gate.update(
                sources.new_signal_state(&subscribers.state)?,
                sources.car.get_gas_pressed(),
                i32::from(publication.desire.desire),
            ),
            is_rhd: sources.monitoring.get_is_r_h_d(),
            lateral_time: lateral,
            longitudinal_time: longitudinal,
        };
        runtime.update_inputs(model_controls);
        let start = Instant::now();
        let inference_started = process::monotonic();
        let camera_age_at_run_ms =
            (process::monotonic() - frame.metadata.timestamp_eof as f64 * 1e-9) * 1000.0;
        let inference_cpu_start = thread_cpu();
        let usb_navigation = runtime.usb_navigation_model();
        let navigation = navigation_input
            .update(
                usb_navigation.is_some(),
                f64::from(sources.car.get_v_ego()),
                || {
                    let car = subscribers.state.topic("carState");
                    let carrot = subscribers.state.topic("carrotMan");
                    match (car, carrot) {
                        (Ok(car), Ok(carrot)) => {
                            openpilot_driving_modeld::navigation::StockTurn::read(
                                car,
                                sources.car,
                                carrot,
                                sources.navigation,
                                process::monotonic(),
                            )
                        }
                        _ => openpilot_driving_modeld::navigation::StockTurn {
                            source: 0,
                            info: -1,
                            distance: 0.,
                            fresh: false,
                            external_active: true,
                        },
                    }
                },
            )
            .unwrap_or([0.; openpilot_modeld::navigation::NAVIGATION_LEN]);
        let usb_input = usb_navigation.map_or(Ok(()), |model| model.set_navigation(&navigation));
        let ran_usb = runtime.uses_usb();
        let prediction = if let Err(error) = usb_input {
            Err(error)
        } else {
            runtime.infer(
                &frame.buffer,
                &extra_frame.buffer,
                [calibration.main(), calibration.extra()],
                dropped.prepare_only,
            )
        };
        let prediction = match prediction {
            Ok(prediction) => prediction,
            Err(error) if ran_usb => {
                let artifact = runtime.disable_usb();
                diagnostics.flush(process::monotonic(), timing_log);
                if let Err(log_error) = logger.emit(
                    log_site!(),
                    Record::text(
                        Level::Error,
                        format!("eGPU model failed, falling back to internal GPU: {error}"),
                    ),
                ) {
                    eprintln!("eGPU failure: {error}; log error: {log_error}");
                }
                if let Some(active_recovery) = &mut recovery {
                    if let Err(arm_error) =
                        active_recovery.failed(process::monotonic(), &error.to_string())
                    {
                        eprintln!("eGPU recovery could not be armed: {arm_error}");
                        recovery = None;
                    }
                }
                if let (Some(path), Error::UsbGpu(error)) = (artifact, error) {
                    timing_log.usb_failure(path, error);
                }
                status.fail();
                runtime.reset_internal_after_usb()?;
                drops.reset_warmup();
                // A failed USB wait can outlive this camera pair. The consumed
                // frame is already accounted for by DropTracker; receive a fresh
                // synchronized pair before native inference or publication.
                continue;
            }
            Err(error) => return Err(error),
        };
        let model_execution_time = start.elapsed().as_secs_f64();
        let inference_finished = process::monotonic();
        let inference_cpu_ms = (thread_cpu() - inference_cpu_start) * 1000.0;
        let published = prediction.is_some();
        let backend = if ran_usb {
            Backend::UsbGpu
        } else {
            Backend::Internal
        };
        if let Some(prediction) = prediction {
            let config = if (publication.desire.frame + 1).is_multiple_of(100) {
                stripnet_enabled =
                    stripnet.is_some() && params.get_bool("CcncExtendedDisplay").unwrap_or(false);
                Some(parameters::desire_config(&params)?)
            } else {
                None
            };
            let marking = stripnet
                .as_mut()
                .map_or(Ok(None), |subscriber| subscriber.receive(Duration::ZERO));
            let now = process::timestamp()?;
            // ccnc-hda1 DesireHelper: LaneChangeYellowSolid with the StripNet
            // mode on reads modeld's latest parsed packet (lane_type/marking.py).
            yellow.receive(marking.as_ref().map(|bytes| bytes.as_deref()), now);
            let yellow_solid = if stripnet_enabled && publication.desire.config_yellow_solid() {
                yellow.current(now)
            } else {
                [false; 2]
            };
            let messages = publication.build(
                &mut state,
                Output {
                    prediction: &prediction,
                    timing: ModelTiming {
                        log_mono_time: now,
                        frame_id: frame.metadata.frame_id,
                        frame_id_extra: extra_frame.metadata.frame_id,
                        camera_state_frame_id: sources.road.get_frame_id(),
                        frame_drop: dropped.ratio,
                        timestamp_eof: frame.metadata.timestamp_eof,
                        model_execution_time,
                        valid: calibration.seen(),
                    },
                    simulation,
                    dropped: dropped.dropped,
                    calibration: calibration.applied(),
                    raw_predictions: raw.then(|| runtime.raw_predictions()),
                },
                Sources {
                    car: sources.car,
                    navigation: sources.navigation,
                    radar: sources.radar,
                    lateral_active: sources.control.get_lat_active(),
                    seed_curvature: sources.seed_curvature(&subscribers.state)?,
                    live_lateral_delay: sources.delay.get_lateral_delay().into(),
                    yellow_solid,
                    indicator: indicator::inputs(
                        &subscribers.state,
                        sources.control,
                        &params,
                        &publication.desire,
                        process::monotonic(),
                    )?,
                },
                || config.clone().unwrap_or_default(),
            )?;
            publishers.send(
                "modelV2",
                &capnp::serialize::write_message_to_words(&messages.model),
            )?;
            publishers.send(
                "drivingModelData",
                &capnp::serialize::write_message_to_words(&messages.driving),
            )?;
            publishers.send(
                "cameraOdometry",
                &capnp::serialize::write_message_to_words(&messages.pose),
            )?;
            let model = match backend {
                Backend::Internal => internal_model,
                Backend::UsbGpu => runtime
                    .usb_model_identity()
                    .unwrap_or(ModelIdentity::Id("unknown")),
            };
            diagnostics.published(
                frame.metadata.frame_id,
                backend,
                model,
                process::monotonic,
                timing_log,
            );
            if usb_first_publication && runtime.uses_usb() {
                status.published();
                usb_first_publication = false;
            }
        }
        if !runtime.uses_usb() {
            if let Some(active_recovery) = &mut recovery {
                let now = process::monotonic();
                let camera_age = now - frame.metadata.timestamp_eof as f64 * 1e-9;
                let healthy = published && calibration.seen() && (0. ..0.15).contains(&camera_age);
                let join = sources.egpu_may_join(&subscribers.state, now)?;
                let previous = active_recovery.policy.state;
                let recovered = active_recovery
                    .observe(now, healthy, now - camera_ready, dropped.dropped > 0)
                    .and_then(|()| {
                        active_recovery.tick(
                            now,
                            params.get_bool("UsbGpuPresent")?
                                && params.get_bool("UsbGpuCompiled")?,
                            join,
                        )
                    });
                use openpilot_driving_modeld::recovery_policy::State as RecoveryState;
                // A ready worker can be claimed in this same tick.
                if previous == RecoveryState::Recovering
                    && matches!(
                        active_recovery.policy.state,
                        RecoveryState::Ready | RecoveryState::Idle
                    )
                {
                    if let Some(timings) = active_recovery.startup_timings() {
                        if let Err(error) = logger.emit(
                            log_site!(),
                            Record::text(Level::Info, format!("eGPU startup {timings}")),
                        ) {
                            eprintln!("eGPU startup {timings} (logging failed: {error})");
                        }
                    }
                }
                match recovered {
                    Ok(Some(model)) => {
                        runtime.enable_usb(model);
                        process::live_worker(logger, runtime.usb_worker_id())?;
                        usb_first_publication = true;
                        status.flag("UsbGpuStartupFailed", false);
                        status.flag("UsbGpuLoading", true);
                        drops.reset_warmup();
                    }
                    Ok(None) if previous != active_recovery.policy.state => {
                        use openpilot_driving_modeld::recovery_policy::State;
                        match active_recovery.policy.state {
                            State::Recovering | State::Ready => status.flag("UsbGpuLoading", true),
                            State::Stopped => status.fail(),
                            _ => status.flag("UsbGpuLoading", false),
                        }
                    }
                    Ok(None) => {}
                    Err(error) => {
                        status.fail();
                        eprintln!("eGPU recovery disabled; retaining internal model: {error}");
                        recovery = None;
                    }
                }
            }
        }
        {
            let now = process::monotonic();
            let backend = if runtime.uses_usb() {
                "usbgpu"
            } else {
                "internal"
            };
            camera_gap.record(
                logger,
                now,
                frame.metadata.frame_id,
                dropped.dropped,
                backend,
                &[
                    ("camera_wait", (camera_ready - loop_start) * 1000.0),
                    (
                        "before_inference",
                        (inference_started - camera_ready) * 1000.0,
                    ),
                    ("inference", model_execution_time * 1000.0),
                    ("postprocess", (now - inference_finished) * 1000.0),
                    ("loop", (now - loop_start) * 1000.0),
                ],
            );
        }
        diagnostics.record(
            FrameTiming {
                frame_id: frame.metadata.frame_id,
                loop_start,
                cpu_start,
                camera_ready,
                camera_age_at_run_ms,
                inference_seconds: model_execution_time,
                inference_cpu_ms,
                inference_finished,
                postprocess_end: process::monotonic(),
                loop_end: process::monotonic(),
                cpu_end: thread_cpu(),
                dropped: dropped.dropped,
                published,
            },
            backend,
            timing_log,
        );
        frame_count += 1;
        if options.frames == Some(frame_count) {
            break;
        }
    }
    diagnostics.flush(process::monotonic(), timing_log);
    Ok(())
}

fn read_internal_model_selection(
    params: &openpilot_params::Params,
    mut record_diagnostic: impl FnMut(&str),
) -> (
    &'static openpilot_driving_modeld::internal_model::Model,
    Option<String>,
) {
    let choice = parameters::integer(params, "InternalDrivingModel").unwrap_or(0);
    match params.get("InternalDrivingModelStatus") {
        Ok(bytes) => {
            openpilot_driving_modeld::internal_model::of_this_drive(choice, bytes.as_deref())
        }
        Err(error) => {
            let detail = format!("status read: {error}");
            let message =
                format!("InternalDrivingModelStatus read failed, using CD210: {error}");
            record_diagnostic(&message);
            (
                &openpilot_driving_modeld::internal_model::CD210,
                Some(detail),
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::read_internal_model_selection;
    use openpilot_cereal::{
        car_capnp::car_state,
        custom_capnp::carrot_man,
        log_capnp::{event, radar_state},
    };
    use openpilot_desire::types::{Config, Indicator};
    use openpilot_driving_modeld::{
        internal_model::CD210,
        publication::{Output, Publication, Sources},
        state::{Settings, State},
    };
    use openpilot_modeld::{
        model_wire::ModelTiming,
        parse::Normal,
        prediction::DrivingPrediction,
    };
    use openpilot_params::Params;
    use std::os::unix::fs::PermissionsExt;

    fn zero_prediction() -> DrivingPrediction {
        DrivingPrediction {
            plan: [[0.0; 15]; 33],
            plan_std: [[0.0; 15]; 33],
            pose: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            wide_euler: Normal {
                mean: [0.0; 3],
                std: [0.0; 3],
            },
            road_transform: Normal {
                mean: [0.0; 6],
                std: [0.0; 6],
            },
            lanes: Normal {
                mean: [0.0; 264],
                std: [0.0; 264],
            },
            edges: Normal {
                mean: [0.0; 132],
                std: [0.0; 132],
            },
            leads: Normal {
                mean: [0.0; 72],
                std: [0.0; 72],
            },
            lane_prob: [0.0; 8],
            lead_prob: [0.0; 3],
            meta: [0.0; 55],
            desire_state: [0.0; 8],
            desire_prediction: [0.0; 32],
            direct_action: Some([0.0, 0.0]),
        }
    }

    fn publish_first_frame() {
        let mut state = State::new(Settings {
            custom_lateral_delay: 0.2,
            lateral_smooth: 0.2,
            longitudinal_delay: 0.275,
            v_ego_stopping: 0.5,
            camera_yaw_trim: 0,
        });
        let mut car_msg = capnp::message::Builder::new_default();
        car_msg.init_root::<car_state::Builder>().set_v_ego(10.0);
        let mut nav_msg = capnp::message::Builder::new_default();
        nav_msg.init_root::<carrot_man::Builder>();
        let mut radar_msg = capnp::message::Builder::new_default();
        radar_msg.init_root::<radar_state::Builder>();
        let prediction = zero_prediction();
        let mut publication = Publication::default();
        let messages = publication
            .build(
                &mut state,
                Output {
                    prediction: &prediction,
                    timing: ModelTiming {
                        log_mono_time: 1_000_000,
                        frame_id: 1,
                        frame_id_extra: 1,
                        camera_state_frame_id: 1,
                        frame_drop: 0.0,
                        timestamp_eof: 1_000_000,
                        model_execution_time: 0.01,
                        valid: true,
                    },
                    simulation: false,
                    dropped: 0,
                    raw_predictions: None,
                    calibration: None,
                },
                Sources {
                    car: car_msg.get_root_as_reader().unwrap(),
                    navigation: nav_msg.get_root_as_reader().unwrap(),
                    radar: radar_msg.get_root_as_reader().unwrap(),
                    lateral_active: false,
                    seed_curvature: None,
                    live_lateral_delay: 0.2,
                    yellow_solid: [false; 2],
                    indicator: Indicator::default(),
                },
                Config::default,
            )
            .unwrap();
        let ev = messages
            .model
            .get_root_as_reader::<event::Reader>()
            .unwrap();
        let event::ModelV2(model) = ev.which().unwrap() else {
            panic!("expected modelV2 first frame");
        };
        assert_eq!(model.unwrap().get_frame_id(), 1);
    }

    #[test]
    fn status_read_errors_fall_back_to_cd210_and_publish_first_frame() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let params_dir = dir.path().join("d");
        std::fs::create_dir_all(&params_dir).unwrap();
        let status_path = params_dir.join("InternalDrivingModelStatus");

        // 1. Directory at InternalDrivingModelStatus path
        std::fs::create_dir(&status_path).unwrap();
        let mut diagnostics = Vec::new();
        let (wanted, error) = read_internal_model_selection(&params, |msg| {
            diagnostics.push(msg.to_owned());
        });
        assert_eq!(wanted, &CD210);
        assert!(
            error.as_deref().is_some_and(|e| e.starts_with("status read:")),
            "expected status read diagnostic error, got {error:?}"
        );
        assert_eq!(diagnostics.len(), 1);
        publish_first_frame();
        std::fs::remove_dir(&status_path).unwrap();

        // 2. Unreadable file (permission denied) at InternalDrivingModelStatus path
        std::fs::write(&status_path, b"{\"selected\":\"cheddar\"}").unwrap();
        std::fs::set_permissions(&status_path, std::fs::Permissions::from_mode(0o000)).unwrap();
        diagnostics.clear();
        let (wanted, error) = read_internal_model_selection(&params, |msg| {
            diagnostics.push(msg.to_owned());
        });
        std::fs::set_permissions(&status_path, std::fs::Permissions::from_mode(0o600)).unwrap();
        assert_eq!(wanted, &CD210);
        assert!(
            error.as_deref().is_some_and(|e| e.starts_with("status read:")),
            "expected permission denied diagnostic error, got {error:?}"
        );
        assert_eq!(diagnostics.len(), 1);
        publish_first_frame();
    }
}
