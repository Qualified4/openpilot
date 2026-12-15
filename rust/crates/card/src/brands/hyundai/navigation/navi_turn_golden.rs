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
