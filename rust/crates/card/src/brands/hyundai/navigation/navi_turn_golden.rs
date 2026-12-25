//! Every-tick replay of owner Sonata rlogs against carrot-wip c3e5070 `navi_turn.py`.
//!
//! Each fixture keeps, losslessly, every `can` event of the route: its logMonoTime, the
//! latest `carState.vEgo` (f32), and the bus 0 8-byte 0x4B9/0x4BF/0x4B4/0x4A3 frames in
//! order. The expected output is the upstream Python receiver run on that same input
//! with the same odometer (`dist += vEgo * dt` for 0 < dt < 1 s), stored per tick.
//! Layout after zstd: "NTG1", tick count, six section lengths (u32 LE), then sections
//! [time deltas (LEB128), vEgo f32, frame counts u8, frames (id index + 8 bytes),
//! output transitions (tick u32, side i8; -1 none), active distances f64].
use super::{publish, NaviTurn, HDA, POSITION, SEGMENT, STUB};
use capnp::message::{Builder, ReaderOptions};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::car_state;
use std::time::{Duration, Instant};

const ADDRESSES: [u32; 4] = [SEGMENT, STUB, POSITION, HDA];

struct Tick {
    time: u64,
    v_ego: f32,
    frames: Vec<Frame>,
}

struct Fixture {
    ticks: Vec<Tick>,
    expected: Vec<Option<(i8, f64)>>,
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> &'a [u8] {
        let (head, tail) = self.0.split_at(n);
        self.0 = tail;
        head
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take(4).try_into().unwrap())
    }
    fn varint(&mut self) -> u64 {
        let mut value = 0;
        for shift in (0..64).step_by(7) {
            let byte = self.take(1)[0];
            value |= u64::from(byte & 0x7F) << shift;
            if byte & 0x80 == 0 {
                return value;
            }
        }
        panic!("varint overflow");
    }
}

fn load(compressed: &[u8]) -> Fixture {
    let bytes = zstd::decode_all(compressed).unwrap();
    let mut r = Reader(&bytes);
    assert_eq!(r.take(4), b"NTG1");
    let count = r.u32() as usize;
    let lengths: Vec<usize> = (0..6).map(|_| r.u32() as usize).collect();
    let mut times = Reader(r.take(lengths[0]));
    let mut speeds = Reader(r.take(lengths[1]));
    let counts = r.take(lengths[2]);
    let mut frames = Reader(r.take(lengths[3]));
    let mut transitions = Reader(r.take(lengths[4]));
    let mut distances = Reader(r.take(lengths[5]));
    assert!(r.0.is_empty());

    let mut time = 0;
    let ticks: Vec<Tick> = counts
        .iter()
        .map(|&n| {
            time += times.varint();
            let v_ego = f32::from_le_bytes(speeds.take(4).try_into().unwrap());
            let frames = (0..n)
                .map(|_| Frame {
                    address: ADDRESSES[usize::from(frames.take(1)[0])],
                    data: frames.take(8).to_vec(),
                    bus: 0,
                })
                .collect();
            Tick {
                time,
                v_ego,
                frames,
            }
        })
        .collect();
    assert_eq!(ticks.len(), count);
    assert!(times.0.is_empty() && speeds.0.is_empty() && frames.0.is_empty());

    let mut changes = Vec::new();
    while !transitions.0.is_empty() {
        let tick = transitions.u32() as usize;
        changes.push((tick, transitions.take(1)[0] as i8));
    }
    let mut side = -1;
    let mut next = changes.iter().peekable();
    let expected = (0..count)
        .map(|tick| {
            if let Some(&&(at, value)) = next.peek() {
                if at == tick {
                    side = value;
                    next.next();
                }
            }
            (side != -1).then(|| {
                let distance = f64::from_le_bytes(distances.take(8).try_into().unwrap());
                (side, distance)
            })
        })
        .collect();
    assert!(distances.0.is_empty());
    Fixture { ticks, expected }
}

fn serialized(turn: Option<super::Turn>) -> (u8, i8, f32) {
    let mut message = Builder::new_default();
    publish(&mut message.init_root::<car_state::Builder>(), turn);
    let words = capnp::serialize::write_message_to_words(&message);
    let reader =
        capnp::serialize::read_message(&mut words.as_slice(), ReaderOptions::new()).unwrap();
    let cs = reader.get_root::<car_state::Reader>().unwrap();
    (
        cs.get_vehicle_navi_turn_source(),
        cs.get_vehicle_navi_turn_info(),
        cs.get_vehicle_navi_turn_distance(),
    )
}

struct Replay {
    preview_ticks: [usize; 2],
    outputs: Vec<Option<(i8, f64)>>,
    elapsed: Duration,
    capacities: [(usize, usize); 2],
}

fn replay(fixture: &Fixture) -> Replay {
    let mut nt = NaviTurn::default();
    let (mut distance, mut last) = (0f64, None::<u64>);
    let mut preview_ticks = [0; 2];
    let mut outputs = Vec::with_capacity(fixture.ticks.len());
    let mut elapsed = Duration::ZERO;
    let mut capacities = [(0, 0); 2];
    let mut packet = Packet {
        mono_time: 0,
        frames: Vec::new(),
    };
    for (i, tick) in fixture.ticks.iter().enumerate() {
        if let Some(last) = last {
            let dt = tick.time as i128 - last as i128;
            if dt > 0 && dt < 1_000_000_000 {
                distance += f64::from(tick.v_ego) * (dt as f64 * 1e-9);
            }
        }
        last = Some(tick.time);
        packet.mono_time = tick.time;
        packet.frames.clone_from(&tick.frames);
        let start = Instant::now();
        nt.ingest(std::slice::from_ref(&packet), 0);
        let turn = nt.update(tick.time, distance);
        elapsed += start.elapsed();
        if let Some(&(kind, target)) = nt.junctions.targets.first() {
            let remaining = target - nt.last_distance.unwrap();
            if remaining > 0. && remaining <= 600. {
                preview_ticks[usize::from(kind) - 1] += 1;
            }
        }
        outputs.push(turn.map(|t| (t.side, t.distance)));
        if i == 1000 {
            capacities[0] = (nt.pending.capacity(), nt.points.capacity());
        }
    }
    capacities[1] = (nt.pending.capacity(), nt.points.capacity());
    Replay {
        preview_ticks,
        outputs,
        elapsed,
        capacities,
    }
}

/// Compares every tick (side and f64 distance bit for bit) and the serialized CarState.
fn check(name: &str, compressed: &[u8], ticks: usize, active: usize) -> Vec<Option<(i8, f64)>> {
    let fixture = load(compressed);
    assert_eq!(fixture.ticks.len(), ticks, "{name} ticks");
    let run = replay(&fixture);
    eprintln!("{name}: fork/merge preview ticks {:?}", run.preview_ticks);
    if name == "4a6" {
        assert!(run.preview_ticks.iter().all(|&ticks| ticks > 0));
    }
    let mut mismatches = 0;
    for (i, (got, want)) in run.outputs.iter().zip(&fixture.expected).enumerate() {
        let same = match (got, want) {
            (None, None) => true,
            (Some(a), Some(b)) => a.0 == b.0 && a.1.to_bits() == b.1.to_bits(),
            _ => false,
        };
        if !same {
            mismatches += 1;
            if mismatches <= 5 {
                eprintln!("{name} tick {i}: rust {got:?} python {want:?}");
            }
        }
        let turn = got.map(|(side, distance)| super::Turn { side, distance });
        let want_cs = got.map_or((2, -1, 0.), |(side, d)| (2, side, d as f32));
        assert_eq!(serialized(turn), want_cs);
    }
    assert_eq!(mismatches, 0, "{name}: ticks differing from upstream");
    let got_active = run.outputs.iter().filter(|o| o.is_some()).count();
    assert_eq!(got_active, active, "{name} active ticks");
    let per_tick = run.elapsed.as_secs_f64() * 1e6 / ticks as f64;
    eprintln!(
        "{name}: {ticks} ticks identical to upstream, {active} active, ingest+update {per_tick:.3} us/tick, \
         capacity (pending, points) at tick 1000 {:?} end {:?}",
        run.capacities[0], run.capacities[1]
    );
    assert!(run.capacities[1].0 <= 1000 && run.capacities[1].1 <= 33);
    run.outputs
}

/// First tick of each published turn: (tick, side, distance) when it appears after None,
/// switches side, or jumps by more than 3 m (another point).
fn first_publications(outputs: &[Option<(i8, f64)>]) -> Vec<(usize, i8, f64)> {
    let mut firsts = Vec::new();
    let mut prev: Option<(i8, f64)> = None;
    for (i, out) in outputs.iter().enumerate() {
        if let Some((side, d)) = *out {
            if prev.is_none_or(|(ps, pd)| ps != side || (d - pd).abs() > 3.) {
                firsts.push((i, side, d));
            }
        }
        prev = *out;
    }
    firsts
}

#[test]
fn adasis_4a6_every_tick_matches_upstream() {
    let outputs = check(
        "4a6",
        include_bytes!("navi_turn_4a6.bin.zst"),
        132_223,
        33_992,
    );
    let firsts = first_publications(&outputs);
    let summary: Vec<(usize, i8, f64)> = firsts
        .iter()
        .map(|&(i, s, d)| (i, s, (d * 10.).round() / 10.))
        .collect();
    eprintln!("4a6 first publications {summary:?}");
    assert_eq!(
        summary,
        [
            (3554, 2, 11.1),
            (4545, 1, -13.7),
            (4890, 2, 78.6),
            (9122, 1, 1677.0),
            (31500, 2, 1996.8),
            (39211, 2, 1215.3),
            (46886, 2, 681.0)
        ]
    );
    // Active -> inactive -> active transitions happen and match upstream tick for tick.
    let drops = outputs
        .windows(2)
        .filter(|w| w[0].is_some() && w[1].is_none())
        .count();
    assert_eq!(drops, 4);
}

#[test]
fn adasis_4a6_second_turn_first_published_after_passing() {
    let fixture = load(include_bytes!("navi_turn_4a6.bin.zst"));
    let outputs = replay(&fixture).outputs;
    let (_, side, distance) = first_publications(&outputs)[1];
    assert_eq!(side, 1);
    assert!((distance + 13.7).abs() < 0.05, "{distance}");
}

#[test]
fn adasis_4aa_unguided_every_tick_inactive() {
    check("4aa", include_bytes!("navi_turn_4aa.bin.zst"), 108_180, 0);
}

#[test]
fn adasis_4b1_unguided_every_tick_inactive() {
    check("4b1", include_bytes!("navi_turn_4b1.bin.zst"), 36_167, 0);
}

#[test]
fn vehicle_navi_route_4a6_transitions_4aa_never_guiding_and_invariance() {
    let f4a6 = load(include_bytes!("navi_turn_4a6.bin.zst"));
    let t0 = f4a6.ticks[0].time;
    let mut nt_base = NaviTurn::default();
    let mut nt_route = NaviTurn::default();
    let mut dist = 0.0_f64;
    let mut last_time: Option<u64> = None;
    let mut prev_route = 0u8;
    let mut transitions = Vec::new();
    let mut base_ns = Vec::with_capacity(f4a6.ticks.len());
    let mut with_ns = Vec::with_capacity(f4a6.ticks.len());

    for (idx, tick) in f4a6.ticks.iter().enumerate() {
        if let Some(prev) = last_time {
            let dt = (tick.time.saturating_sub(prev)) as f64 * 1e-9;
            if dt > 0. && dt < 1. {
                dist += f64::from(tick.v_ego) * dt;
            }
        }
        last_time = Some(tick.time);
        let pkt = [Packet {
            mono_time: tick.time,
            frames: tick.frames.clone(),
        }];

        // Baseline: without publish_route
        let s0 = Instant::now();
        nt_base.ingest(&pkt, 0);
        let turn_b = nt_base.update(tick.time, dist);
        let mut msg_b = Builder::new_default();
        {
            let mut cs = msg_b.init_root::<car_state::Builder<'_>>();
            publish(&mut cs, turn_b);
            nt_base.publish_junction(&mut cs);
            nt_base.publish_curve(&mut cs, f64::from(tick.v_ego));
        }
        base_ns.push(s0.elapsed().as_nanos() as u64);

        // With publish_route
        let s1 = Instant::now();
        nt_route.ingest(&pkt, 0);
        let turn_r = nt_route.update(tick.time, dist);
        let mut msg_r = Builder::new_default();
        {
            let mut cs = msg_r.init_root::<car_state::Builder<'_>>();
            publish(&mut cs, turn_r);
            nt_route.publish_junction(&mut cs);
            nt_route.publish_curve(&mut cs, f64::from(tick.v_ego));
            nt_route.publish_route(&mut cs);
        }
        with_ns.push(s1.elapsed().as_nanos() as u64);

        let rb = msg_b
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let rr = msg_r
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        assert_eq!(rb.get_vehicle_navi_turn_source(), rr.get_vehicle_navi_turn_source());
        assert_eq!(rb.get_vehicle_navi_turn_info(), rr.get_vehicle_navi_turn_info());
        assert_eq!(
            rb.get_vehicle_navi_turn_distance().to_bits(),
            rr.get_vehicle_navi_turn_distance().to_bits()
        );
        assert_eq!(rb.get_vehicle_navi_junction_type(), rr.get_vehicle_navi_junction_type());
        assert_eq!(
            rb.get_vehicle_navi_junction_distance().to_bits(),
            rr.get_vehicle_navi_junction_distance().to_bits()
        );
        assert_eq!(rb.get_vehicle_navi_curve_route_state(), rr.get_vehicle_navi_curve_route_state());
        assert_eq!(rb.get_vehicle_navi_curve_route_active(), rr.get_vehicle_navi_curve_route_active());
        assert_eq!(rb.get_vehicle_navi_curve_road_allowed(), rr.get_vehicle_navi_curve_road_allowed());
        assert_eq!(
            rb.get_vehicle_navi_curve_distance().to_bits(),
            rr.get_vehicle_navi_curve_distance().to_bits()
        );
        assert_eq!(
            rb.get_vehicle_navi_curve_curvature().to_bits(),
            rr.get_vehicle_navi_curve_curvature().to_bits()
        );
        let route = rr.get_vehicle_navi_route();
        if idx == 0 || route != prev_route {
            let secs = (tick.time.saturating_sub(t0)) as f64 * 1e-9;
            transitions.push((idx, secs, prev_route, route));
            prev_route = route;
        }
    }
    base_ns.sort_unstable();
    with_ns.sort_unstable();
    let pct = |v: &[u64], p: usize| v[(v.len() * p / 100).min(v.len() - 1)];
    eprintln!(
        "4a6 route transitions ({}): {:?}",
        transitions.len(),
        transitions
    );
    eprintln!(
        "4a6 latency ns: base p50={} p99={}, with_route p50={} p99={}",
        pct(&base_ns, 50),
        pct(&base_ns, 99),
        pct(&with_ns, 50),
        pct(&with_ns, 99)
    );
    assert!(transitions.iter().any(|t| t.3 == 2), "4a6 must have guiding(2)");
    assert!(transitions.iter().any(|t| t.3 == 3), "4a6 must have recalculating(3)");
    assert!(transitions.iter().any(|t| t.3 == 1), "4a6 must have unguided(1)");

    // 4aa (unguided): route == 2 must never appear across all 108,180 ticks.
    let f4aa = load(include_bytes!("navi_turn_4aa.bin.zst"));
    let mut nt_4aa = NaviTurn::default();
    let mut dist_4aa = 0.0_f64;
    let mut last_4aa: Option<u64> = None;
    let mut guiding_count = 0usize;
    let mut seen_4aa = [0usize; 4];
    for tick in &f4aa.ticks {
        if let Some(prev) = last_4aa {
            let dt = (tick.time.saturating_sub(prev)) as f64 * 1e-9;
            if dt > 0. && dt < 1. {
                dist_4aa += f64::from(tick.v_ego) * dt;
            }
        }
        last_4aa = Some(tick.time);
        let pkt = [Packet {
            mono_time: tick.time,
            frames: tick.frames.clone(),
        }];
        nt_4aa.ingest(&pkt, 0);
        nt_4aa.update(tick.time, dist_4aa);
        let mut msg = Builder::new_default();
        {
            let mut cs = msg.init_root::<car_state::Builder<'_>>();
            nt_4aa.publish_route(&mut cs);
        }
        let r = msg
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap()
            .get_vehicle_navi_route();
        seen_4aa[usize::from(r)] += 1;
        if r == 2 {
            guiding_count += 1;
        }
    }
    eprintln!("4aa route histogram (0,1,2,3): {seen_4aa:?}");
    assert_eq!(guiding_count, 0, "4aa unguided must never report route=2");
}

#[test]
fn vehicle_navi_route_padding_ignored_and_stale_returns_zero() {
    let mut nt = NaviTurn::default();
    let hda_ok = 0u64; // link class 0
    let pos_ok = 100u64; // valid offset != 0x1FFF, valid heading < 510
    let seg = |mode: u64, path: u64| ((mode & 3) << 22) | ((path & 63) << 13) | 100;
    let step = |nt: &mut NaviTurn, time: u64, extra: Option<u64>| -> u8 {
        let mut frames = vec![
            Frame {
                address: HDA,
                data: hda_ok.to_le_bytes().to_vec(),
                bus: 0,
            },
            Frame {
                address: POSITION,
                data: pos_ok.to_le_bytes().to_vec(),
                bus: 0,
            },
        ];
        if let Some(raw) = extra {
            frames.push(Frame {
                address: SEGMENT,
                data: raw.to_le_bytes().to_vec(),
                bus: 0,
            });
        }
        nt.ingest(&[Packet { mono_time: time, frames }], 0);
        nt.update(time, 0.0);
        let mut msg = Builder::new_default();
        {
            let mut cs = msg.init_root::<car_state::Builder<'_>>();
            nt.publish_route(&mut cs);
        }
        msg.get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap()
            .get_vehicle_navi_route()
    };

    let t0 = 10_000_000_000u64;
    // Before any 0x4B9 -> 0 (unknown)
    assert_eq!(step(&mut nt, t0, None), 0);
    // Guiding (raw_mode = 1) -> 2
    assert_eq!(step(&mut nt, t0 + 10_000_000, Some(seg(1, 8))), 2);
    // Padding frame (u64::MAX) must neither overwrite nor renew the route state
    assert_eq!(step(&mut nt, t0 + 100_000_000_000, Some(u64::MAX)), 2);
    // Past 180 s since real 0x4B9 (despite padding at +100 s) -> 0 (stale)
    assert_eq!(step(&mut nt, t0 + 181_000_000_000, None), 0);
    // Recalculating (raw_mode = 2) -> 3
    assert_eq!(step(&mut nt, t0 + 182_000_000_000, Some(seg(2, 8))), 3);
    // Unguided / MPP (raw_mode = 0) -> 1
    assert_eq!(step(&mut nt, t0 + 183_000_000_000, Some(seg(0, 8))), 1);
}

#[test]
#[ignore = "replays local NAS rlog 000004b3 to print vehicleNaviRoute transitions"]
fn replay_4b3_route_transitions() {
    use openpilot_cereal::log_capnp::event;
    use std::io::BufReader;
    use std::path::Path;

    let dir = Path::new("/mnt/nas-docs/openpilot-logs/roadviewer/000004b3--1968e198cf");
    let mut segs: Vec<(usize, std::path::PathBuf)> = std::fs::read_dir(dir)
        .expect("4b3 dir")
        .filter_map(|e| {
            let p = e.ok()?.path();
            let name = p.file_name()?.to_str()?;
            if !name.ends_with("--rlog.zst") {
                return None;
            }
            let num: usize = name.split("--").nth(2)?.parse().ok()?;
            Some((num, p))
        })
        .collect();
    segs.sort_by_key(|(n, _)| *n);

    let mut nt = NaviTurn::default();
    let mut t0: Option<u64> = None;
    let mut last_time: Option<u64> = None;
    let mut dist = 0.0_f64;
    let mut v_ego = 0.0_f32;
    let mut prev_route = 0u8;
    let mut transitions = Vec::new();
    let mut tick_idx = 0usize;

    for (_, path) in segs {
        let f = std::fs::File::open(&path).unwrap();
        let dec = zstd::Decoder::new(f).unwrap();
        let mut reader = BufReader::new(dec);
        while let Ok(Some(msg)) =
            capnp::serialize::try_read_message(&mut reader, ReaderOptions::new())
        {
            let ev = msg.get_root::<event::Reader<'_>>().unwrap();
            let mono = ev.get_log_mono_time();
            match ev.which() {
                Ok(event::CarState(Ok(cs))) => {
                    v_ego = cs.get_v_ego();
                }
                Ok(event::Can(Ok(can_list))) => {
                    let t_start = *t0.get_or_insert(mono);
                    if let Some(prev) = last_time {
                        let dt = mono.saturating_sub(prev) as f64 * 1e-9;
                        if dt > 0. && dt < 1. {
                            dist += f64::from(v_ego) * dt;
                        }
                    }
                    last_time = Some(mono);
                    let mut frames = Vec::new();
                    for f in can_list.iter() {
                        if f.get_src() == 0 {
                            let addr = f.get_address();
                            if matches!(addr, SEGMENT | STUB | POSITION | HDA) {
                                if let Ok(dat) = f.get_dat() {
                                    frames.push(Frame {
                                        address: addr,
                                        data: dat.to_vec(),
                                        bus: 0,
                                    });
                                }
                            }
                        }
                    }
                    nt.ingest(&[Packet { mono_time: mono, frames }], 0);
                    nt.update(mono, dist);
                    let mut out_msg = Builder::new_default();
                    {
                        let mut cs = out_msg.init_root::<car_state::Builder<'_>>();
                        nt.publish_route(&mut cs);
                    }
                    let route = out_msg
                        .get_root_as_reader::<car_state::Reader<'_>>()
                        .unwrap()
                        .get_vehicle_navi_route();
                    if tick_idx == 0 || route != prev_route {
                        let secs = mono.saturating_sub(t_start) as f64 * 1e-9;
                        transitions.push((tick_idx, secs, prev_route, route));
                        prev_route = route;
                    }
                    tick_idx += 1;
                }
                _ => {}
            }
        }
    }
    eprintln!(
        "4b3 ticks={} route transitions ({}): {:?}",
        tick_idx,
        transitions.len(),
        transitions
    );
    assert!(transitions.iter().any(|t| t.3 == 2), "4b3 must have guiding(2)");
    assert!(transitions.iter().any(|t| t.3 == 1), "4b3 must have unguided(1)");
}

#[test]
#[ignore = "exports 6 real rlog routes through NaviTurn for Director arrival replay"]
fn replay_six_routes_for_arrival() {
    use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
    use std::io::{BufReader, Write};
    use std::path::{Path, PathBuf};

    let out_dir = Path::new("/tmp/orca-scratch-cavin-arrival/replays");
    std::fs::create_dir_all(out_dir).expect("mkdir replays");
    let routes = [
        ("000004a6", Path::new("/tmp/orca-scratch-cavin-arrival/000004a6--912a88ffc7")),
        ("000004b3", Path::new("/mnt/nas-docs/openpilot-logs/roadviewer/000004b3--1968e198cf")),
        ("000004b7", Path::new("/tmp/orca-scratch-cavin-arrival/000004b7--288c764a92")),
        ("000004ec", Path::new("/mnt/nas-docs/openpilot-logs/roadviewer/000004ec--857a01170b")),
        ("000004bc", Path::new("/tmp/orca-scratch-cavin-arrival/000004bc--bc87a98a6c")),
        ("000004aa", Path::new("/mnt/nas-docs/openpilot-logs/roadviewer/000004aa--c5f7fe9400")),
    ];

    for (tag, dir) in routes {
        let mut segs: Vec<(usize, PathBuf)> = std::fs::read_dir(dir)
            .unwrap_or_else(|e| panic!("missing {tag} at {}: {e}", dir.display()))
            .filter_map(|e| {
                let p = e.ok()?.path();
                let name = p.file_name()?.to_str()?;
                if !name.ends_with("--rlog.zst") {
                    return None;
                }
                let num: usize = name.split("--").nth(2)?.parse().ok()?;
                Some((num, p))
            })
            .collect();
        segs.sort_by_key(|(n, _)| *n);

        let mut nt = NaviTurn::default();
        let mut t0: Option<u64> = None;
        let mut last_time: Option<u64> = None;
        let mut last_emit: u64 = 0;
        let mut dist = 0.0_f64;
        let mut v_ego = 0.0_f32;
        let mut gear: u8 = 0; // 0 Other, 1 Park, 2 Drive, 3 Reverse, 4 Neutral
        let mut prev_route = 0u8;
        let mut prev_gear = 0u8;
        let mut out_file =
            std::io::BufWriter::new(std::fs::File::create(out_dir.join(format!("{tag}.tsv"))).unwrap());

        for (_, path) in segs {
            let f = std::fs::File::open(&path).unwrap();
            let dec = zstd::Decoder::new(f).unwrap();
            let mut reader = BufReader::new(dec);
            while let Ok(Some(msg)) =
                capnp::serialize::try_read_message(&mut reader, ReaderOptions::new())
            {
                let ev = msg.get_root::<event::Reader<'_>>().unwrap();
                let mono = ev.get_log_mono_time();
                match ev.which() {
                    Ok(event::CarState(Ok(cs))) => {
                        v_ego = cs.get_v_ego();
                        gear = match cs.get_gear_shifter() {
                            Ok(GearShifter::Park) => 1,
                            Ok(
                                GearShifter::Drive
                                | GearShifter::Sport
                                | GearShifter::Low
                                | GearShifter::Eco,
                            ) => 2,
                            Ok(GearShifter::Reverse) => 3,
                            Ok(GearShifter::Neutral) => 4,
                            _ => 0,
                        };
                    }
                    Ok(event::Can(Ok(can_list))) => {
                        let t_start = *t0.get_or_insert(mono);
                        if let Some(prev) = last_time {
                            let dt = mono.saturating_sub(prev) as f64 * 1e-9;
                            if dt > 0. && dt < 1. {
                                dist += f64::from(v_ego) * dt;
                            }
                        }
                        last_time = Some(mono);
                        let mut frames = Vec::new();
                        for f in can_list.iter() {
                            if f.get_src() == 0 {
                                let addr = f.get_address();
                                if matches!(addr, SEGMENT | STUB | POSITION | HDA) {
                                    if let Ok(dat) = f.get_dat() {
                                        frames.push(Frame {
                                            address: addr,
                                            data: dat.to_vec(),
                                            bus: 0,
                                        });
                                    }
                                }
                            }
                        }
                        nt.ingest(&[Packet { mono_time: mono, frames }], 0);
                        nt.update(mono, dist);
                        let mut out_msg = Builder::new_default();
                        {
                            let mut cs = out_msg.init_root::<car_state::Builder<'_>>();
                            nt.publish_route(&mut cs);
                        }
                        let route = out_msg
                            .get_root_as_reader::<car_state::Reader<'_>>()
                            .unwrap()
                            .get_vehicle_navi_route();
                        // Emit at 20 Hz or immediately on any route/gear transition.
                        if last_emit == 0
                            || mono.saturating_sub(last_emit) >= 50_000_000
                            || route != prev_route
                            || gear != prev_gear
                        {
                            let secs = mono.saturating_sub(t_start) as f64 * 1e-9;
                            writeln!(out_file, "{secs:.6}\t{gear}\t{v_ego:.4}\t{route}").unwrap();
                            last_emit = mono;
                            prev_route = route;
                            prev_gear = gear;
                        }
                    }
                    _ => {}
                }
            }
        }
        eprintln!("exported {tag}: dist={dist:.1}m");
    }
}
