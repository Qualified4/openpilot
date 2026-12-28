use openpilot_cereal::log_capnp::event;
use openpilot_control_policy::numerics::Numerics;
use openpilot_controlsd::{
    config::Config,
    controller::Controls,
    input_decode,
    inputs::{LateralPlan, Model},
    interface::ControlInterface,
    parameters::Parameters,
    publication, Error, SERVICES,
};
use openpilot_messaging::state::{Options, Poll, State};
use std::{
    collections::{BTreeMap, HashMap},
    fs::{self, File},
    io::{BufReader, BufWriter, Cursor, Read, Write},
    path::{Path, PathBuf},
};

#[derive(Clone)]
struct ReplayParams {
    values: BTreeMap<String, String>,
    strength: i32,
}

impl Parameters for ReplayParams {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        Ok(if key == "LanelessCentering" {
            self.strength
        } else {
            self.values
                .get(key)
                .and_then(|value| value.parse().ok())
                .unwrap_or(0)
        })
    }

    fn float(&mut self, key: &'static str) -> Result<f64, Error> {
        Ok(self
            .values
            .get(key)
            .and_then(|value| value.parse().ok())
            .unwrap_or(0.))
    }

    fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
        Ok(self.values.get(key).is_some_and(|value| value == "1"))
    }

    fn string(&mut self, key: &'static str) -> Result<Option<String>, Error> {
        Ok(self.values.get(key).cloned())
    }

    fn put_integer(&mut self, key: &'static str, value: i32) -> Result<(), Error> {
        self.values.insert(key.into(), value.to_string());
        Ok(())
    }

    fn put_boolean(&mut self, key: &'static str, value: bool) -> Result<(), Error> {
        self.put_integer(key, i32::from(value))
    }
}

struct Packet {
    time: u64,
    bytes: Vec<u8>,
}

fn read_events(dir: &Path, segment: usize) -> Vec<Packet> {
    let mut file = BufReader::new(File::open(dir.join(format!("{segment}.events"))).unwrap());
    let mut events = Vec::new();
    loop {
        let mut size = [0; 4];
        if file.read(&mut size[..1]).unwrap() == 0 {
            break;
        }
        file.read_exact(&mut size[1..]).unwrap();
        let size = u32::from_le_bytes(size) as usize;
        assert!((8..=4 * 1024 * 1024).contains(&size));
        let mut bytes = vec![0; size];
        file.read_exact(&mut bytes).unwrap();
        let message = decode(&bytes);
        let time = message
            .get_root::<event::Reader<'_>>()
            .unwrap()
            .get_log_mono_time();
        events.push(Packet { time, bytes });
    }
    events.sort_by_key(|event| event.time);
    events
}

fn decode(bytes: &[u8]) -> capnp::message::Reader<capnp::serialize::OwnedSegments> {
    capnp::serialize::read_message(Cursor::new(bytes), Default::default()).unwrap()
}

fn config(events: &[Packet]) -> Vec<u8> {
    for packet in events {
        let message = decode(&packet.bytes);
        let ev = message.get_root::<event::Reader<'_>>().unwrap();
        if let Ok(event::CarParams(value)) = ev.which() {
            let mut builder = capnp::message::Builder::new_default();
            builder.set_root(value.unwrap()).unwrap();
            return capnp::serialize::write_message_to_words(&builder);
        }
    }
    panic!("missing logged CarParams");
}

fn service(event: event::Reader<'_>) -> String {
    let capnp::dynamic_value::Reader::Struct(value) = event.into() else {
        unreachable!();
    };
    value
        .which()
        .unwrap()
        .unwrap()
        .get_proto()
        .get_name()
        .unwrap()
        .to_str()
        .unwrap()
        .into()
}

struct Run {
    controller: Controls,
    params: ReplayParams,
    output: BufWriter<File>,
    previous: Option<(f64, f64)>,
}

/// The model frame's y (+ right) at x on a line, by linear interpolation.
fn line_at(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    if xs.len() < 2 || xs.len() != ys.len() || x < xs[0] || x > xs[xs.len() - 1] {
        return f64::NAN;
    }
    let i = xs.windows(2).position(|w| x <= w[1]).unwrap();
    ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])
}

/// The closest radar side track in the centring window (d_rel, y_rel, v_lead).
fn side_track(leads: &[openpilot_controlsd::centering::SideLead]) -> (f64, f64, f64) {
    leads
        .iter()
        .filter(|lead| (-5. ..=10.).contains(&lead.d_rel))
        .min_by(|a, b| a.y_rel.abs().total_cmp(&b.y_rel.abs()))
        .map_or((f64::NAN, f64::NAN, f64::NAN), |lead| {
            (lead.d_rel, lead.y_rel, lead.v_lead)
        })
}

fn env_path(name: &str) -> PathBuf {
    std::env::var_os(name)
        .unwrap_or_else(|| panic!("missing {name}"))
        .into()
}

#[test]
#[ignore = "requires a recorded route, verified numerics, and original torque assets"]
fn centering_route_replay() {
    let input_dir = env_path("CENTERING_REPLAY_INPUT");
    let output_dir = env_path("CENTERING_REPLAY_OUTPUT");
    let assets = env_path("CENTERING_REPLAY_ASSETS");
    let numerics = env_path("CENTERING_REPLAY_NUMERICS");
    let first = read_events(&input_dir, 0);
    let cp = config(&first);
    let mut settings: BTreeMap<String, String> =
        serde_json::from_slice(&fs::read(input_dir.join("0.params.json")).unwrap()).unwrap();
    let make_controller = |strength| {
        let mut params = ReplayParams {
            values: settings.clone(),
            strength,
        };
        let config = Config::decode(&cp).unwrap();
        let interface = ControlInterface::new(
            &config,
            &mut params,
            &assets,
            Numerics::load(&numerics).unwrap(),
        )
        .unwrap();
        let controller = Controls::new(config, interface, &mut params).unwrap();
        (controller, params)
    };
    let segments = fs::read_dir(&input_dir)
        .unwrap()
        .filter(|entry| {
            entry
                .as_ref()
                .unwrap()
                .file_name()
                .to_string_lossy()
                .ends_with(".events")
        })
        .count();
    let strengths: Vec<i32> = std::env::var("CENTERING_REPLAY_STRENGTHS")
        .unwrap_or_else(|_| "0,140,200".into())
        .split(',')
        .map(|value| value.trim().parse().unwrap())
        .collect();
    // The synthetic lane-mode check needs the 000004a7 segment 19 inputs.
    let lane_check = std::env::var("CENTERING_REPLAY_LANE_CHECK").is_ok_and(|value| value == "1");
    let mut lane_runs = [0, 140, 200].map(make_controller);
    let mut active_lane_ticks = 0;
    let mut runs: Vec<Run> = strengths.iter().copied().map(|strength| {
        let (controller, params) = make_controller(strength);
        let mut output = BufWriter::new(File::create(output_dir.join(format!("{strength}.csv"))).unwrap());
        writeln!(output,"segment,mono,kst,model_mono,recorded_active,active,speed,roll,actual,base,desired,applied,blend,internal,block,iso_jerk,derivative_jerk,recorded_desired,recorded_internal,recorded_block,lane_lines,left_veto,right_veto,blinker,change,driver,bsd_left,bsd_right,steer_torque,bias0,pathoff,left_prob,right_prob,left_std,right_std,outer_left_prob,outer_right_prob,edges,edge_left_gap,edge_right_gap,edge_left_dist,edge_right_dist,edge_left_std,edge_right_std,outer_left_gap,outer_right_gap,model_kappa,left_d,left_y,left_v,right_d,right_y,right_v,anchor,ctr5,h,z,wl,wr,q,shift,c0,urgent_l,urgent_r,width_range,radar_valid,desire,atc,guard,left_distance,right_distance,torque").unwrap();
        Run { controller, params, output, previous: None }
    }).collect();
    let mut state = State::new(
        &SERVICES,
        Options {
            poll: Poll::One("selfdriveState".into()),
            ..Options::default()
        },
    )
    .unwrap();
    let mut pending = HashMap::<String, Vec<u8>>::new();
    let mut model = Model::default();
    let mut model_packets = BTreeMap::<u64, Vec<u8>>::new();
    let mut consumed_model = 0;
    let mut previous_tick = 0;
    let mut unpaired = 0;
    let mut missing_model = 0;
    let mut last_offset = 0;
    let mut next_controls_pair = BTreeMap::new();
    let mut events = first;
    for segment in 0..segments {
        let next_events = if segment + 1 < segments {
            read_events(&input_dir, segment + 1)
        } else {
            Vec::new()
        };
        let next: BTreeMap<String, String> = serde_json::from_slice(
            &fs::read(input_dir.join(format!("{segment}.params.json"))).unwrap(),
        )
        .unwrap();
        for (key, value) in &next {
            if settings.get(key) != Some(value) {
                for run in &mut runs {
                    run.params.values.insert(key.clone(), value.clone());
                }
            }
        }
        settings = next;

        let mut clocks = Vec::new();
        let mut recorded = std::mem::take(&mut next_controls_pair);
        for packet in &events {
            let message = decode(&packet.bytes);
            let ev = message.get_root::<event::Reader<'_>>().unwrap();
            match ev.which().unwrap() {
                event::Clocks(data) => {
                    let offset = data.unwrap().get_wall_time_nanos() as i64 - packet.time as i64;
                    if offset > 1_000_000_000_000_000_000 {
                        clocks.push(offset);
                    }
                }
                event::CarControl(data) => {
                    recorded.insert(packet.time, data.unwrap().get_lat_active());
                }
                event::ModelV2(_) => {
                    model_packets.insert(packet.time, packet.bytes.clone());
                }
                _ => {}
            }
        }
        // The logger can put a tick's model or carControl publication in
        // the adjacent file. Find those messages by their actual timestamp.
        if let Some(last) = events.last() {
            for packet in next_events
                .iter()
                .take_while(|packet| packet.time <= last.time + 150_000)
            {
                let message = decode(&packet.bytes);
                let ev = message.get_root::<event::Reader<'_>>().unwrap();
                match ev.which() {
                    Ok(event::CarControl(Ok(data))) => {
                        recorded.insert(packet.time, data.get_lat_active());
                    }
                    Ok(event::ModelV2(_)) => {
                        model_packets.insert(packet.time, packet.bytes.clone());
                    }
                    _ => {}
                }
            }
        }
        clocks.sort_unstable();
        if let Some(offset) = clocks.get(clocks.len() / 2) {
            last_offset = *offset;
        }
        let mut ticks = 0;
        for packet in events {
            let message = decode(&packet.bytes);
            let ev = message.get_root::<event::Reader<'_>>().unwrap();
            let recorded_controls = match ev.which().unwrap() {
                event::ModelV2(_) => continue,
                event::ControlsState(data) if packet.time > previous_tick => data.unwrap(),
                _ => {
                    let name = service(ev);
                    if SERVICES.contains(&name.as_str()) {
                        pending.insert(name, packet.bytes);
                    }
                    continue;
                }
            };
            let recorded_active = recorded
                .range(packet.time..packet.time + 150_000)
                .next()
                .map(|(_, value)| i32::from(*value))
                .unwrap_or_else(|| {
                    unpaired += 1;
                    eprintln!(
                        "carControl absent for segment {segment}, control time {}",
                        packet.time
                    );
                    -1
                });
            let model_time = recorded_controls.get_lateral_plan_mono_time();
            if model_time != consumed_model {
                if let Some(bytes) = model_packets.remove(&model_time) {
                    pending.insert("modelV2".into(), bytes);
                    model_packets = model_packets.split_off(&model_time);
                    consumed_model = model_time;
                } else {
                    missing_model += 1;
                    eprintln!("model missing in segment {segment}: {model_time}, control time {}, recorded_active {recorded_active}", packet.time);
                }
            }
            let messages: Vec<_> = pending.drain().map(|(_, bytes)| bytes).collect();
            let now = packet.time as f64 * 1e-9;
            state.update(now, &messages).unwrap();
            if state.topic("modelV2").unwrap().updated {
                model = input_decode::decode_model(&state).unwrap();
            }
            let mut input = input_decode::decode_with_model(&state, now, model).unwrap();
            let kst = (packet.time as i64 + last_offset) as f64 * 1e-9 + 9. * 3600.;
            let speed = input.car.speed;
            let speed_squared = speed.max(1.).powi(2);
            let m = &input.model;
            let lookahead = (speed * 2.).clamp(15., 50.);
            let lane_centre = |x: f64| {
                (line_at(&m.left_x, &m.left_y, x) + line_at(&m.right_x, &m.right_y, x)) / 2.
            };
            let bias0 = if m.lanes { -lane_centre(0.) } else { f64::NAN };
            let pathoff = if m.lanes {
                line_at(&m.path_x, &m.path_y, lookahead) - lane_centre(lookahead)
            } else {
                f64::NAN
            };
            let gap = |line_x: &[f64], line_y: &[f64], other_x: &[f64], other_y: &[f64]| {
                [0., 5., 10.]
                    .map(|x| (line_at(line_x, line_y, x) - line_at(other_x, other_y, x)).abs())
                    .into_iter()
                    .fold(f64::NAN, f64::max)
            };
            let (edge_left_gap, edge_right_gap, edge_left_dist, edge_right_dist) =
                if m.lanes && m.edges {
                    (
                        gap(&m.left_x, &m.left_y, &m.edge_left_x, &m.edge_left_y),
                        gap(&m.right_x, &m.right_y, &m.edge_right_x, &m.edge_right_y),
                        -line_at(&m.edge_left_x, &m.edge_left_y, 5.),
                        line_at(&m.edge_right_x, &m.edge_right_y, 5.),
                    )
                } else {
                    (f64::NAN, f64::NAN, f64::NAN, f64::NAN)
                };
            let (outer_left_gap, outer_right_gap) = if m.lanes {
                (
                    line_at(&m.left_x, &m.left_y, 5.)
                        - line_at(&m.outer_left_x, &m.outer_left_y, 5.),
                    line_at(&m.outer_right_x, &m.outer_right_y, 5.)
                        - line_at(&m.right_x, &m.right_y, 5.),
                )
            } else {
                (f64::NAN, f64::NAN)
            };
            let left_track = side_track(&input.radar.leads_left);
            let right_track = side_track(&input.radar.leads_right);
            let diagnostics = format!(
                "{:.1},{bias0:.4},{pathoff:.4},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{edge_left_gap:.3},{edge_right_gap:.3},{edge_left_dist:.3},{edge_right_dist:.3},{:.3},{:.3},{outer_left_gap:.3},{outer_right_gap:.3},{:.6},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}",
                input.car.steer_torque, m.left_prob, m.right_prob, m.left_std, m.right_std,
                m.outer_left_prob, m.outer_right_prob, u8::from(m.edges),
                m.edge_left_std, m.edge_right_std, m.desired_curvature,
                left_track.0, left_track.1, left_track.2, right_track.0, right_track.1, right_track.2,
            );
            for run in &mut runs {
                let command = run
                    .controller
                    .control(&input, &mut run.params)
                    .unwrap_or_else(|err| {
                        panic!("{segment} {} {}: {err}", packet.time, run.params.strength)
                    });
                let packets = publication::publish(
                    &mut run.controller,
                    &input,
                    &command,
                    &mut run.params,
                    || packet.time,
                )
                .unwrap();
                let msg = decode(&packets[1]);
                let ev = msg.get_root::<event::Reader<'_>>().unwrap();
                let event::CarControl(data) = ev.which().unwrap() else {
                    panic!("publication")
                };
                let data = data.unwrap();
                assert_eq!(data.get_lat_active(), command.lateral);
                let torque = data.get_actuators().unwrap().get_torque();
                assert_eq!(torque, command.torque);
                let desired = run.controller.desired;
                let (internal, block) = run.controller.laneless_centering();
                let state_msg = decode(&packets[0]);
                let state_ev = state_msg.get_root::<event::Reader<'_>>().unwrap();
                let event::ControlsState(Ok(published)) = state_ev.which().unwrap() else {
                    panic!("controlsState publication")
                };
                assert_eq!(published.get_desired_curvature(), desired as f32);
                assert_eq!(published.get_laneless_centering_block(), block);
                let (blend, (left, right)) = run.controller.centering_diagnostics();
                let (iso, derivative) =
                    run.previous.map_or((0., 0.), |(previous, prev_speed_sq)| {
                        (
                            (desired - previous) * speed_squared,
                            desired * speed_squared - previous * prev_speed_sq,
                        )
                    });
                run.previous = Some((desired, speed_squared));
                let [h, z, wl, wr, q, shift, c0, ul, ur, range] = run.controller.path_diagnostics();
                let ctr5 = lane_centre(5.);
                writeln!(run.output,
                    "{segment},{},{kst:.9},{model_time},{recorded_active},{},{speed:.9},{:.9},{:.12},{:.12},{desired},{:.9},{blend:.6},{internal:.9},{block},{iso:.9},{derivative:.9},{:.12},{:.9},{},{},{},{},{},{},{},{},{},{diagnostics},{},{ctr5},{h},{z},{wl},{wr},{q},{shift},{c0},{ul},{ur},{range},{},{},{},{},{},{},{}",
                    packet.time, u8::from(command.lateral), input.live.roll, run.controller.curvature,
                    run.controller.model_curvature, run.controller.centering_curvature * speed_squared,
                    recorded_controls.get_desired_curvature(), recorded_controls.get_laneless_centering_accel(),
                    recorded_controls.get_laneless_centering_block(), u8::from(run.controller.lane_lines),
                    u8::from(left == 0.), u8::from(right == 0.),
                    u8::from(input.car.left_blinker || input.car.right_blinker),
                    u8::from(input.model.lane_change), u8::from(input.car.steering_pressed),
                    u8::from(input.car.left_blindspot), u8::from(input.car.right_blindspot),
                    run.controller.centering_anchor(),u8::from(input.radar.fresh),m.desire_raw,
                    u8::from(openpilot_controlsd::centering::atc_active(&input.carrot.turn_type)),
                    run.controller.boundary_guard_accel(), -line_at(&m.left_x, &m.left_y, 0.), line_at(&m.right_x, &m.right_y, 0.), torque,
                ).unwrap();
            }
            if lane_check && segment == 19 && recorded_active == 1 && active_lane_ticks < 300 {
                // Reuse recorded engaged inputs with a valid synthetic lane
                // plan. The actual drive had no lane-line active examples.
                input.lateral = LateralPlan {
                    lane_lines: true,
                    solution_valid: true,
                    psis: vec![0.; 17],
                    curvatures: vec![0.001; 17],
                    distances: (0..17).map(f64::from).collect(),
                };
                input.startup.services.lane =
                    openpilot_control_policy::lateral_readiness::Service {
                        seen: true,
                        valid: true,
                        alive: true,
                        checks: true,
                    };
                input.carrot.turn_speed = 250.;
                let mut desired_bits = None;
                for (controller, params) in &mut lane_runs {
                    let command = controller.control(&input, params).unwrap();
                    let outputs =
                        publication::publish(controller, &input, &command, params, || packet.time)
                            .unwrap();
                    let msg = decode(&outputs[0]);
                    let ev = msg.get_root::<event::Reader<'_>>().unwrap();
                    let event::ControlsState(Ok(value)) = ev.which().unwrap() else {
                        panic!("controlsState schema")
                    };
                    assert!(command.lateral && value.get_active_lane_line());
                    assert_eq!(controller.centering_curvature, 0.);
                    let bits = controller.desired.to_bits();
                    assert_eq!(*desired_bits.get_or_insert(bits), bits);
                }
                active_lane_ticks += 1;
            }
            model = input.model;
            previous_tick = packet.time;
            ticks += 1;
        }
        assert!(ticks > 0, "missing control ticks for segment {segment}");
        eprintln!("segment {segment}: {ticks} ticks");
        next_controls_pair = recorded.split_off(&previous_tick.saturating_add(1));
        events = next_events;
    }
    eprintln!("unpaired carControl: {unpaired}; unavailable consumed model: {missing_model}");
    assert_eq!(unpaired, 0, "source carControl unavailable");
    assert_eq!(missing_model, 0, "source modelV2 unavailable");
    assert_eq!(active_lane_ticks, if lane_check { 300 } else { 0 });
    eprintln!("synthetic activeLaneLine: {active_lane_ticks} identical ticks at 0/140/200%");
    for mut run in runs {
        run.output.flush().unwrap();
    }
}

#[cfg(feature = "native")]
#[test]
#[ignore = "requires a recorded route and a fresh, isolated IPC namespace"]
fn centering_native_300() {
    use openpilot_messaging::runtime::PubMaster;
    use openpilot_msgq::Subscriber;
    use std::{
        process::{Child, Command, Stdio},
        thread,
        time::{Duration, Instant},
    };

    struct Process(Child);
    impl Drop for Process {
        fn drop(&mut self) {
            if self.0.try_wait().is_ok_and(|status| status.is_none()) {
                let _ = self.0.kill();
                let _ = self.0.wait();
            }
        }
    }

    let prefix = std::env::var("OPENPILOT_PREFIX").expect("isolated prefix required");
    assert!(prefix.starts_with("rust-probe-"));
    let params_root = env_path("PARAMS_ROOT");
    let input = env_path("CENTERING_REPLAY_INPUT");
    let assets = env_path("CENTERING_REPLAY_ASSETS");
    let numerics = env_path("CENTERING_REPLAY_NUMERICS");
    let first = read_events(&input, 0);
    let settings: BTreeMap<String, String> =
        serde_json::from_slice(&fs::read(input.join("0.params.json")).unwrap()).unwrap();
    let params = openpilot_params::Params::open(&params_root, &prefix).unwrap();
    for (key, value) in &settings {
        match params.put(key, value.as_bytes()) {
            Ok(()) | Err(openpilot_params::Error::UnknownKey(_)) => {}
            Err(err) => panic!("{key}: {err}"),
        }
    }
    params.put("CarParams", &config(&first)).unwrap();
    params.put("LanelessCentering", b"140").unwrap();

    let mut publishers = PubMaster::isolated(&SERVICES).unwrap();
    let subscribe = |name| {
        let service = openpilot_messaging::services::lookup(name).unwrap();
        Subscriber::with_capacity(name, false, service.queue_size).unwrap()
    };
    let mut controls = subscribe("controlsState");
    let mut car = subscribe("carControl");
    let bin = std::env::var_os("CENTERING_NATIVE_BINARY")
        .unwrap_or_else(|| env!("CARGO_BIN_EXE_openpilot-controlsd").into());
    let mut child = Process(
        Command::new(bin)
            .arg("--frames")
            .arg("300")
            .arg("--numerics")
            .arg(numerics)
            .arg("--assets")
            .arg(assets)
            .stdin(Stdio::null())
            .spawn()
            .unwrap(),
    );

    let rss = |pid| -> Option<f64> {
        fs::read_to_string(format!("/proc/{pid}/status"))
            .ok()?
            .lines()
            .find_map(|line| {
                line.strip_prefix("VmRSS:")?
                    .split_whitespace()
                    .next()?
                    .parse()
                    .ok()
            })
    };
    let pid = child.0.id();
    thread::sleep(Duration::from_millis(200));
    let events = read_events(&input, 19);
    let origin = events[0].time;
    let scheduled = Instant::now();
    let mut last = None::<u64>;
    let mut intervals = Vec::new();
    let mut rss_samples = Vec::new();
    let mut car_count = 0;
    let mut active = 0;
    for packet in events {
        let msg = decode(&packet.bytes);
        let ev = msg.get_root::<event::Reader<'_>>().unwrap();
        let name = service(ev);
        if !SERVICES.contains(&name.as_str()) {
            continue;
        }
        let deadline = scheduled + Duration::from_nanos(packet.time - origin);
        if let Some(wait) = deadline.checked_duration_since(Instant::now()) {
            thread::sleep(wait);
        }
        publishers.send(&name, &packet.bytes).unwrap();
        while let Some(bytes) = controls.receive(Duration::ZERO).unwrap() {
            let msg = decode(&bytes);
            let ev = msg.get_root::<event::Reader<'_>>().unwrap();
            assert!(matches!(ev.which(), Ok(event::ControlsState(Ok(_)))));
            let time = ev.get_log_mono_time();
            if let Some(prev) = last {
                intervals.push((time - prev) as f64 / 1e6);
            }
            last = Some(time);
            if intervals.len() >= 50 && intervals.len() % 50 == 0 {
                if let Some(kib) = rss(pid) {
                    rss_samples.push((time, kib));
                }
            }
        }
        while let Some(bytes) = car.receive(Duration::ZERO).unwrap() {
            let msg = decode(&bytes);
            let ev = msg.get_root::<event::Reader<'_>>().unwrap();
            let event::CarControl(Ok(control)) = ev.which().unwrap() else {
                panic!("carControl schema")
            };
            car_count += 1;
            active += usize::from(control.get_lat_active());
        }
        if let Some(status) = child.0.try_wait().unwrap() {
            assert!(status.success(), "{status}");
            if car_count == 300 {
                break;
            }
        }
        assert!(
            scheduled.elapsed() < Duration::from_secs(8),
            "300-frame IPC run did not finish"
        );
    }
    assert!(child.0.wait().unwrap().success());
    assert_eq!(car_count, 300);
    assert_eq!(intervals.len(), 299);
    assert!(active > 0);
    intervals.sort_by(f64::total_cmp);
    let rss_slope = rss_samples
        .first()
        .zip(rss_samples.last())
        .and_then(|(a, b)| (b.0 > a.0).then(|| (b.1 - a.1) * 60e9 / (b.0 - a.0) as f64));
    eprintln!("published: {car_count}/300; active: {active}; period p50/p99/max ms: {:.3}/{:.3}/{:.3}; RSS KiB/min (short-run slope): {rss_slope:?}; RSS samples: {rss_samples:?}",
              intervals[149], intervals[296], intervals[298]);
}
