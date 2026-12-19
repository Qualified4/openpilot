//! marking_daemon.Recogniser (StripNet, mode 2) with the product switches: lane-change variant C2, gate G1, the default
//! strip filter. The replay variants (CCNC_LANECHANGE_INFER other than C2, GATE_RELAX, HOLD_COLOR) are not ported.

use std::time::Instant;

use crate::display::Confirmed;
use crate::filter::{p_of, StripFilter};
use crate::model::{Decision, StripModel};
use crate::result::{filter_input, Extras, SideResult};
use crate::strip::{self, LineF64, Nv12};

pub const LANE_PROB_MIN: f64 = 0.25;
pub const LANE_PROB_LOST: f64 = 0.15;
pub const LANE_DIP_MAX_NS: i64 = 1_000_000_000;
pub const LANECHANGE_SPEED: f64 = 24. / 3.6;
pub const LEAD_GATE_DREL: f64 = 4.;
pub const C2_BLINKER_PROB: f64 = 0.3;
pub const LANECHANGE_CONFIDENCE: f64 = 0.9;

/// The frame dict marking_daemon.main builds for Recogniser.process.
#[derive(Clone, Debug)]
pub struct Frame {
    pub lines: [LineF64; 2],
    pub probs: [f64; 2],
    pub rpy: [f64; 3],
    pub k: [[f64; 3]; 3],
    pub stamp: i64,
    pub odometer: f64,
    pub blinker: bool,
    /// modelV2.meta.laneChangeState (0 = off).
    pub lcs: u16,
    pub v_ego: f64,
    pub lead_d_rel: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timing {
    pub extract_ms: f64,
    pub infer_ms: f64,
    /// Extraction stages summed over the sides (both threads' wall time, so it can exceed extract_ms).
    pub stages: strip::Stages,
    /// Time the caller waited for the other side's thread after finishing its own (extraction + inference).
    pub wait_ms: f64,
    /// Each side's own inference time (0 when not inferred or batched).
    pub infer_side_ms: [f64; 2],
}

pub struct Recogniser {
    pub model: StripModel,
    filter: StripFilter,
    dip_since: [Option<i64>; 2],
    crossing_y: [Option<f64>; 2],
    crossing_min: [Option<f64>; 2],
    crossing_stamp: Option<i64>,
    lc_seen: [[bool; 2]; 2],
    lc_frame_stamp: Option<i64>,
    lc_fresh: [[bool; 2]; 2],
    dist: Vec<f64>,
    pub threads: usize,
    /// Reuse each side's rows / maps while the geometry inputs are bit-identical (strip::MapCache).
    pub map_cache_on: bool,
    map_cache: [strip::MapCache; 2],
    /// Reusable per-side strip extraction scratch and output tensor buffers (0 per-frame heap allocs).
    scratch: [strip::StripScratch; 2],
    strip_bufs: [Vec<f32>; 2],
    pub timing: Timing,
    /// How the second side runs (tail::Sides, STRIPNET_SIDES) and its resident thread for `Worker`.
    pub sides: crate::tail::Sides,
    worker: Option<crate::tail::Worker>,
    /// Replay diagnostics: keep each inferred side's strip sha256 (first 16 hex) and logits.
    pub record: bool,
    pub last: [Option<Diag>; 2],
}

#[derive(Clone, Debug, Default)]
pub struct Diag {
    pub strip_sha: String,
    pub type_logits: Vec<f32>,
    pub color_logits: Vec<f32>,
}

fn strip_sha(s: &[f32]) -> String {
    use sha2::{Digest, Sha256};
    let mut h = Sha256::new();
    for v in s {
        h.update(v.to_le_bytes());
    }
    format!("{:x}", h.finalize())[..16].to_string()
}

impl Recogniser {
    pub fn new(model: StripModel) -> Self {
        Recogniser {
            model,
            filter: StripFilter::default(),
            dip_since: [None; 2],
            crossing_y: [None; 2],
            crossing_min: [None; 2],
            crossing_stamp: None,
            lc_seen: [[false; 2]; 2],
            lc_frame_stamp: None,
            lc_fresh: [[false; 2]; 2],
            dist: strip::distances(),
            threads: 2,
            map_cache_on: strip::map_cache_enabled(),
            map_cache: Default::default(),
            scratch: Default::default(),
            strip_bufs: Default::default(),
            timing: Timing::default(),
            sides: crate::tail::sides(),
            worker: None,
            record: false,
            last: [None, None],
        }
    }

    pub(crate) fn dist(&self) -> &[f64] {
        &self.dist
    }

    /// Drops and joins any resident side worker thread without altering `self.sides`.
    /// Called before changing thread CPU affinity so no worker thread remains pinned to a
    /// stale core mask during a transition.
    pub fn drop_worker(&mut self) {
        self.worker = None;
    }

    /// Updates side execution mode dynamically (e.g. `CcncClusterDisplay` runtime toggle).
    /// Drops any resident worker thread so `Seq` keeps zero background threads and a subsequent
    /// `Worker` mode spawns a fresh thread inheriting the updated affinity and nice.
    pub fn set_sides(&mut self, sides: crate::tail::Sides) {
        self.sides = sides;
        self.worker = None;
    }

    #[cfg(test)]
    pub(crate) fn has_worker(&self) -> bool {
        self.worker.is_some()
    }

    #[cfg(test)]
    pub(crate) fn scratch_allocated_bytes(&self) -> usize {
        self.scratch[0].allocated_bytes()
            + self.scratch[1].allocated_bytes()
            + self.strip_bufs[0].capacity() * std::mem::size_of::<f32>()
            + self.strip_bufs[1].capacity() * std::mem::size_of::<f32>()
    }

    pub fn reset(&mut self) {
        self.filter.reset();
        self.dip_since = [None; 2];
        self.crossing_y = [None; 2];
        self.crossing_min = [None; 2];
        self.crossing_stamp = None;
        self.lc_seen = [[false; 2]; 2];
        self.lc_frame_stamp = None;
        self.lc_fresh = [[false; 2]; 2];
    }

    fn lifecycle_resets(&mut self, frame: &Frame) -> [bool; 2] {
        if self.lc_frame_stamp.is_some_and(|s| frame.stamp <= s) {
            self.lc_seen = [[false; 2]; 2];
        }
        self.lc_frame_stamp = Some(frame.stamp);
        let mut resets = [false; 2];
        for (side, reset) in resets.iter_mut().enumerate() {
            if self.lc_seen[side].iter().any(|&h| h) && frame.v_ego < LANECHANGE_SPEED {
                *reset = true;
                self.lc_seen[side] = [false; 2];
            }
        }
        resets
    }

    pub fn observe_confirmation(&mut self, confirmed: &[Confirmed; 2], frame: &Frame) {
        for (side, confirmation) in confirmed.iter().enumerate() {
            for (head, h) in [confirmation.kind, confirmation.color]
                .into_iter()
                .enumerate()
            {
                let Some(h) = h else { continue };
                if h.stamp != frame.stamp || !self.lc_fresh[side][head] {
                    continue;
                }
                if frame.blinker && frame.v_ego >= LANECHANGE_SPEED {
                    self.lc_seen[side][head] = true;
                } else if !frame.blinker {
                    self.lc_seen[side][head] = false;
                }
            }
        }
    }

    fn lanechange_infer(frame: &Frame) -> bool {
        frame.v_ego >= LANECHANGE_SPEED && (frame.blinker || frame.lcs != 0)
    }

    fn crossing(&mut self, frame: &Frame) -> bool {
        let stamp = frame.stamp;
        let changing = Self::lanechange_infer(frame);
        if !changing
            || self
                .crossing_stamp
                .is_some_and(|c| !(0 < stamp - c && stamp - c <= 300_000_000))
        {
            self.crossing_y = [None; 2];
            self.crossing_min = [None; 2];
        }
        self.crossing_stamp = Some(stamp);
        if !changing {
            return false;
        }
        let mut crossed = false;
        let mut current = [None; 2];
        for (side, position) in current.iter_mut().enumerate() {
            let ys = &frame.lines[side].y;
            if ys.is_empty() || !ys[0].is_finite() {
                self.crossing_y[side] = None;
                self.crossing_min[side] = None;
                continue;
            }
            let y = ys[0];
            *position = Some(y);
            let old = self.crossing_y[side];
            let near = self.crossing_min[side].unwrap_or(y.abs());
            crossed |= old.is_some_and(|o| o * y < 0.) || (near < 1. && y.abs() - near > 1.5);
            self.crossing_min[side] = Some(near.min(y.abs()));
            if y != 0. {
                self.crossing_y[side] = Some(y);
            }
        }
        if crossed {
            self.crossing_min = current.map(|y| y.map(f64::abs));
            self.crossing_y = current;
        }
        crossed
    }

    fn skip_reason(&mut self, side: usize, frame: &Frame) -> Option<&'static str> {
        let (prob, stamp) = (frame.probs[side], frame.stamp);
        let lead = || {
            frame
                .lead_d_rel
                .is_some_and(|d| d < LEAD_GATE_DREL)
                .then_some("lead_close")
        };
        if Self::lanechange_infer(frame) {
            self.dip_since[side] = None;
            if frame.lcs == 0 && (prob.is_nan() || prob < C2_BLINKER_PROB) {
                return Some("lane_prob_dip");
            }
            return lead();
        }
        if frame.blinker || frame.lcs != 0 {
            return Some("lane_change");
        }
        let since = if prob >= LANE_PROB_MIN {
            self.dip_since[side] = None;
            stamp
        } else {
            let since = self.dip_since[side].get_or_insert(stamp);
            if stamp < *since {
                *since = stamp;
            }
            *since
        };
        if prob >= LANE_PROB_MIN {
            return lead();
        }
        Some(
            if prob >= LANE_PROB_LOST && stamp - since <= LANE_DIP_MAX_NS {
                "lane_prob_dip"
            } else {
                "not_detected"
            },
        )
    }

    /// Recogniser.process: the per-side raw (filtered) results.
    pub fn process(&mut self, image: &Nv12, frame: &Frame) -> anyhow::Result<[SideResult; 2]> {
        let lifecycle = self.lifecycle_resets(frame);
        let extract_start = Instant::now();
        let mut out: [Option<SideResult>; 2] = [None, None];
        let mut eligible = Vec::new();
        for (side, result) in out.iter_mut().enumerate() {
            match self.skip_reason(side, frame) {
                Some(skip) => {
                    *result = Some(filter_input(
                        "unknown",
                        "unknown",
                        0.,
                        0.,
                        frame.stamp,
                        false,
                        skip,
                    ))
                }
                None => eligible.push(side),
            }
        }
        let m = strip::projection(frame.rpy, &frame.k);
        let shape = self.model.strip;
        let mirror = self.model.mirror_right;
        let dist = &self.dist;
        let cache_on = self.map_cache_on;
        let extract = |side: usize,
                       cache: &mut strip::MapCache,
                       scratch: &mut strip::StripScratch,
                       out_buf: &mut Vec<f32>| {
            let mut st = strip::Stages::default();
            let ok = strip::extract_cached_into(
                image,
                &frame.lines[side],
                &m,
                shape,
                mirror && side == 1,
                dist,
                &mut st,
                cache_on.then_some(cache),
                scratch,
                out_buf,
            );
            (ok, st)
        };
        // Both sides sequentially on the caller by default (core 4 `seq`, zero extra worker thread),
        // or in parallel when `STRIPNET_SIDES=worker|spawn` or `CcncClusterDisplay=1` fallback.
        let threads = self.threads;
        let mode = if threads > 1 {
            self.sides
        } else {
            crate::tail::Sides::Seq
        };
        if mode == crate::tail::Sides::Worker && self.worker.is_none() {
            self.worker = Some(crate::tail::Worker::new());
        }
        let worker = self.worker.as_ref();
        let mut wait_ns = 0u64;
        let caches = &mut self.map_cache;
        let scratches = &mut self.scratch;
        let strip_bufs = &mut self.strip_bufs;
        let mut stages = strip::Stages::default();
        let mut valid = [false; 2];
        let mut strips: Vec<usize> = Vec::with_capacity(2);
        if eligible.len() == 2 && mode != crate::tail::Sides::Seq {
            let [c0, c1] = caches; // eligible == [0, 1]
            let [sc0, sc1] = scratches;
            let [sb0, sb1] = strip_bufs;
            let ((ok1, st1), (ok0, st0), w) = crate::tail::pair(
                mode,
                worker,
                || extract(1, c1, sc1, sb1),
                || extract(0, c0, sc0, sb0),
            );
            wait_ns += w;
            stages.add(&st0);
            stages.add(&st1);
            valid = [ok0, ok1];
        } else {
            // Sequential path: reuse scratches[0] for both sides to halve steady-state RAM.
            for &side in &eligible {
                let (ok, st) = extract(
                    side,
                    &mut caches[side],
                    &mut scratches[0],
                    &mut strip_bufs[side],
                );
                stages.add(&st);
                valid[side] = ok;
            }
        }
        for &side in &eligible {
            if valid[side] {
                strips.push(side);
            } else {
                out[side] = Some(filter_input(
                    "unknown",
                    "unknown",
                    0.,
                    0.,
                    frame.stamp,
                    false,
                    "invalid_lane_geometry",
                ));
            }
        }
        let infer_start = Instant::now();
        let model = &self.model;
        let record = self.record;
        let run = |side: usize, s: &[f32]| -> anyhow::Result<((Decision, Option<Diag>), f64)> {
            let t0 = Instant::now();
            let (t, c) = model.forward_side(side, s)?;
            let ms = t0.elapsed().as_nanos() as f64 / 1e6;
            let d = model.decide4(&t, &c);
            Ok((
                (
                    d,
                    record.then(|| Diag {
                        strip_sha: strip_sha(s),
                        type_logits: t,
                        color_logits: c,
                    }),
                ),
                ms,
            ))
        };
        let mut infer_side_ms = [0.; 2];
        let decisions: Vec<(usize, (Decision, Option<Diag>))> = if strips.len() == 2 {
            let (s0, s1) = (strips[0], strips[1]);
            let (b, a, w) = crate::tail::pair(
                mode,
                worker,
                || run(s1, &strip_bufs[s1]),
                || run(s0, &strip_bufs[s0]),
            );
            wait_ns += w;
            let ((a, ma), (b, mb)) = (a?, b?);
            infer_side_ms = [ma, mb];
            vec![(s0, a), (s1, b)]
        } else {
            strips
                .iter()
                .map(|&side| {
                    let (r, ms) = run(side, &strip_bufs[side])?;
                    infer_side_ms[side] = ms;
                    Ok((side, r))
                })
                .collect::<anyhow::Result<_>>()?
        };
        let now = Instant::now();
        self.timing = Timing {
            extract_ms: (infer_start - extract_start).as_nanos() as f64 / 1e6,
            infer_ms: (now - infer_start).as_nanos() as f64 / 1e6,
            stages,
            wait_ms: wait_ns as f64 / 1e6,
            infer_side_ms,
        };
        let mut models: [Option<Decision>; 2] = [None, None];
        self.last = [None, None];
        for (side, (r, diag)) in decisions {
            self.last[side] = diag;
            let mut o = filter_input(
                r.kind,
                r.color,
                r.type_confidence,
                r.color_confidence,
                frame.stamp,
                r.kind == "dashed",
                r.reason,
            );
            o.extras = Some(Extras {
                type_class: r.type_class,
                color_class: r.color_class,
                double: r.double,
                blue: r.blue,
                p_unknown: r.p_unknown,
            });
            out[side] = Some(o);
            models[side] = Some(r);
        }
        let mut out = out.map(|o| o.expect("every side has a result"));
        let changing = Self::lanechange_infer(frame);
        let crossed = self.crossing(frame);
        if changing {
            for side in 0..2 {
                let Some(r) = &models[side] else { continue };
                let o = &mut out[side];
                if !r.type_confidence.is_finite() || r.type_confidence < LANECHANGE_CONFIDENCE {
                    o.kind = "unknown";
                    o.type_confidence = 0.;
                }
                if !r.color_confidence.is_finite() || r.color_confidence < LANECHANGE_CONFIDENCE {
                    o.color = "unknown";
                    o.color_confidence = 0.;
                }
                if o.kind == "unknown" && o.color == "unknown" {
                    o.reason = "lane_prob_dip";
                }
            }
        }
        for side in 0..2 {
            if crossed || lifecycle[side] {
                out[side].tracking_reset = true;
                self.dip_since[side] = None;
            }
        }
        for side in 0..2 {
            let r = &models[side];
            let learned = r.as_ref().is_some_and(|r| r.reason == "strip_model");
            let (mut p, mut py) = match r {
                Some(r) if learned => (
                    Some(p_of(r.type_candidate, r.type_confidence, "dashed")),
                    Some(p_of(r.color_candidate, r.color_confidence, "yellow")),
                ),
                _ => (None, None),
            };
            if changing {
                if out[side].kind == "unknown" {
                    p = None;
                }
                if out[side].color == "unknown" {
                    py = None;
                }
            }
            out[side] =
                self.filter
                    .update(side, out[side].clone(), p, frame.stamp, frame.odometer, py);
        }
        for side in 0..2 {
            self.lc_fresh[side] = [false; 2];
            if let Some(r) = &models[side] {
                let ok = |value: &str, mine: &str, conf: f64| {
                    r.reason == "strip_model" && value == mine && value != "unknown" && conf >= 0.9
                };
                self.lc_fresh[side] = [
                    ok(r.kind, out[side].kind, r.type_confidence),
                    ok(r.color, out[side].color, r.color_confidence),
                ];
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::load_model;
    use crate::tail::Sides;

    fn sample_frame_and_nv12() -> (Vec<u8>, usize, usize, usize, usize, Frame) {
        let (width, height, stride) = (1344, 760, 1408);
        let uv_offset = stride * height + 128;
        let len = uv_offset + stride * height / 2;
        let mut pixels = vec![90u8; len];
        for y in 0..height {
            let distance = 1141.5 * 1.22 / (y as f64 - 380.).max(0.1);
            for x in 0..width {
                let lateral = (x as f64 - 672.) * distance / 1141.5;
                let left = y >= 390 && (lateral + 1.75).abs() < 0.075;
                let right = y >= 390 && (lateral - 1.75).abs() < 0.075 && distance % 7. < 3.;
                pixels[y * stride + x] = if left {
                    217
                } else if right {
                    220
                } else {
                    87
                };
                if y % 2 == 0 && x % 2 == 0 {
                    let chroma = uv_offset + (y / 2) * stride + x;
                    pixels[chroma..chroma + 2].copy_from_slice(if left {
                        &[67, 162]
                    } else {
                        &[128, 128]
                    });
                }
            }
        }
        let line = |lat: f64| LineF64 {
            x: vec![0., 5., 10., 15., 21., 40.],
            y: vec![lat; 6],
            z: vec![1.22; 6],
        };
        let frame = Frame {
            lines: [line(-1.75), line(1.75)],
            probs: [0.95, 0.95],
            rpy: [0., 0., 0.],
            k: [[1141.5, 0., 672.], [0., 1141.5, 380.], [0., 0., 1.]],
            stamp: 10_000_000_000,
            odometer: 0.,
            blinker: false,
            lcs: 0,
            v_ego: 12.,
            lead_d_rel: None,
        };
        (pixels, width, height, stride, uv_offset, frame)
    }

    #[test]
    fn seq_mode_spawns_zero_workers_reuses_scratch_and_matches_worker_mode() {
        let (pixels, w, h, stride, uv_offset, mut frame) = sample_frame_and_nv12();
        let image = Nv12::from_buffer(&pixels, w, h, stride, uv_offset).unwrap();

        let mut r_seq = Recogniser::new(load_model().unwrap());
        r_seq.sides = Sides::Seq;
        r_seq.record = true;

        let mut r_worker = Recogniser::new(load_model().unwrap());
        r_worker.sides = Sides::Worker;
        r_worker.record = true;

        let mut steady_bytes = 0usize;
        for i in 0..8usize {
            frame.stamp = 10_000_000_000 + i as i64 * 50_000_000;
            frame.odometer = i as f64 * 0.6;
            let res_seq = r_seq.process(&image, &frame).unwrap();
            let res_wrk = r_worker.process(&image, &frame).unwrap();

            assert!(!r_seq.has_worker(), "seq mode must spawn 0 worker threads");
            assert!(r_worker.has_worker(), "worker mode spawns 1 worker thread");
            assert_eq!(res_seq[0].kind, res_wrk[0].kind);
            assert_eq!(res_seq[0].color, res_wrk[0].color);
            assert_eq!(res_seq[1].kind, res_wrk[1].kind);
            assert_eq!(res_seq[1].color, res_wrk[1].color);
            assert_eq!(
                r_seq.last[0].as_ref().unwrap().strip_sha,
                r_worker.last[0].as_ref().unwrap().strip_sha
            );
            assert_eq!(
                r_seq.last[1].as_ref().unwrap().strip_sha,
                r_worker.last[1].as_ref().unwrap().strip_sha
            );

            if i == 0 {
                steady_bytes = r_seq.scratch_allocated_bytes();
                assert!(steady_bytes > 0);
            } else {
                assert_eq!(
                    r_seq.scratch_allocated_bytes(),
                    steady_bytes,
                    "Recogniser scratch grew on frame {i}"
                );
            }
        }

        // Dynamic mode switch: Seq -> Worker -> Seq must cleanly spawn and join the worker,
        // producing identical outputs across transitions.
        r_seq.set_sides(Sides::Worker);
        assert!(!r_seq.has_worker());
        frame.stamp += 50_000_000;
        frame.odometer += 0.6;
        let res_after_worker = r_seq.process(&image, &frame).unwrap();
        let res_ref_worker = r_worker.process(&image, &frame).unwrap();
        assert!(r_seq.has_worker());
        assert_eq!(res_after_worker[0].kind, res_ref_worker[0].kind);
        assert_eq!(res_after_worker[1].kind, res_ref_worker[1].kind);
        assert_eq!(
            r_seq.last[0].as_ref().unwrap().strip_sha,
            r_worker.last[0].as_ref().unwrap().strip_sha
        );
        r_seq.set_sides(Sides::Seq);
        assert!(!r_seq.has_worker());
        frame.stamp += 50_000_000;
        frame.odometer += 0.6;
        let res_back_seq = r_seq.process(&image, &frame).unwrap();
        let res_ref_worker2 = r_worker.process(&image, &frame).unwrap();
        assert!(!r_seq.has_worker());
        assert_eq!(res_back_seq[0].kind, res_ref_worker2[0].kind);
        assert_eq!(res_back_seq[1].kind, res_ref_worker2[1].kind);
    }
}
