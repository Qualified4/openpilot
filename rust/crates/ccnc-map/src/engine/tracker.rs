use super::barrier::BarrierMap;
use super::object::{Evidence, RadarSample, TrackState, TrackedObject, STATIONARY_VISION_WINDOW};
use super::road_frame::{RoadFrame, LANE_WIDTH};
use super::{selector, VehicleKind, VisionObservation};
use crate::input::{live_tracks::RawPoint, map_events::DisplayLead};
use crate::vision::kind::{
    front_gate, front_height, FrontCam, KindResult, Kinds, COCO_BUS, COCO_TRUCK, KIND_CAR, MAX_TALL_M, SAME_CAR_LON_M, SAME_TRUCK_LON_M,
};
use crate::world::PoseAt;
use det_rules::{Track, CAM2B};
use std::collections::VecDeque;

pub(super) const CONFIRM: f64 = 0.85;
const SIDE_CONFIRM: f64 = 1.35;
const DROP: f64 = -1.8;
const MAX_OBJECTS: usize = 80;
// Bound how long a radar ID can be reserved after the last return on the original object.
const SIDE_REFLECTION_MAX_RADAR_AGE_S: f64 = 3.5;
// Keep the capture-time radar history for asynchronous visiond classifier answers.
const CAMERA_HISTORY_NS: u64 = 4_000_000_000;
const CAMERA_MATCH_NS: u64 = 150_000_000;

#[derive(Clone, Copy)]
struct Measurement {
    id: u64,
    x: f64,
    y: f64,
    s: f64,
    d: f64,
    speed: f64,
    moving: bool,
}

#[derive(Default)]
pub(super) struct Tracker {
    pub objects: Vec<TrackedObject>,
    last_id: u64,
    camera_history: VecDeque<(u64, Vec<Track>)>,
    pub(super) kinds: Kinds,
}

impl Tracker {
    fn create(&mut self, s: f64, d: f64, v_s: f64, lane_u: f64) -> Option<&mut TrackedObject> {
        if self.objects.len() >= MAX_OBJECTS {
            return None;
        }
        self.last_id += 1;
        self.objects.push(TrackedObject {
            obj_id: self.last_id,
            state: TrackState::Tentative,
            s,
            d,
            projection_remainder: (0., 0.),
            v_s,
            v_d: 0.,
            var_s: 1.4,
            var_d: 0.7,
            lane_u,
            kind: VehicleKind::Unknown,
            existence_log_odds: -1.3,
            evidence: Evidence::default(),
            lane: lane_u.round().clamp(-3., 3.) as i8,
            effective_lane: lane_u.round().clamp(-3., 3.) as i8,
            lane_filtered: lane_u,
            radar_fresh: false,
            camera_fresh: false,
            radar_hits: 0,
            radar_streak: 0,
            same_track_streak: 0,
            last_radar_motion: [0.; 3],
            motion_hits: 0,
            radar_sample: None,
            motion_time: 0.,
            verified_travel: 0.,
            moved: false,
            range_consistent: false,
            range_recovered_t: None,
            handoff_until: f64::NEG_INFINITY,
            vision_hits: 0,
            last_vision_conf: 0.,
            prev_vision_obs: None,
            front_box_t: None,
            stationary_vision_t: None,
            stationary_vision_confirmed: false,
            stationary_radar_continuous: false,
            last_lead_sample: None,
            last_ff_t: None,
            cut_in_latch: false,
            rear: s < 0.,
            in_rear_zone: s < 0.,
            just_crossed_origin: false,
            virtual_rear_until: f64::NEG_INFINITY,
            side_reflection: None,
            side_front_misses: 0,
            bsd_touched: false,
            split_until: f64::NEG_INFINITY,
            detector_kind: VehicleKind::Unknown,
            kind_vote: 0.,
            car_streak: 0,
            moto_hits: 0,
            ped_hits: 0,
            last_ped_t: None,
        });
        self.objects.last_mut()
    }

    pub fn reset(&mut self) {
        self.objects.clear();
        self.camera_history.clear();
        self.kinds = Kinds::default();
    }

    pub fn front_kinds(&mut self, published: u64, camera: &FrontCam, results: &[KindResult]) {
        self.observe_kinds(published, camera, results, |_, _| None);
    }

    pub fn observe_kinds(
        &mut self,
        published: u64,
        camera: &FrontCam,
        results: &[KindResult],
        side_cands: impl Fn(u64, crate::vision::Side) -> Option<Vec<det_rules::Cand>>,
    ) {
        let results: Vec<_> = results
            .iter()
            .copied()
            .filter(|result| {
                published >= result.time_ns && published - result.time_ns <= CAMERA_HISTORY_NS
            })
            .collect();
        let history = &self.camera_history;
        // A box votes for its best capture-time object. A nearby shadow object may
        // be a separate passenger car even when it fits within one bus length.
        self.kinds.observe_matches(
            &results,
            camera,
            |t| camera_tracks(history, t).map(|(stamp, tracks)| (*stamp, tracks.clone())),
            side_cands,
        );
    }

    /// Classify low-speed non-vehicle radar tracks that match size-guarded person detections (N >= 2)
    /// as Pedestrian. Never creates a new slot without radar and never overrides confirmed vehicles.
    pub fn observe_pedestrian(
        &mut self,
        obs_time: f64,
        speed: f64,
        frame: &RoadFrame,
        confidence: f64,
        x: f64,
        y: f64,
    ) {
        if !(0.45..=1.).contains(&confidence) || !x.is_finite() || !y.is_finite() {
            return;
        }
        let (s, d) = frame.project(x, y);
        let range_gate = (2.0 + 0.15 * s.abs()).min(5.0);
        let matched = self
            .objects
            .iter_mut()
            .filter(|o| {
                o.vision_hits == 0
                    && !matches!(
                        o.detector_kind,
                        VehicleKind::Car | VehicleKind::Heavy | VehicleKind::Motorcycle
                    )
                    && o.moto_hits == 0
                    && (o.v_s + speed).abs() <= 3.5
                    && (o.s - s).abs() <= range_gate
                    && (o.d - d).abs() <= 1.2
            })
            .min_by(|a, b| {
                let cost = |o: &TrackedObject| (o.s - s).abs() / range_gate + (o.d - d).abs() / 1.2;
                cost(a).total_cmp(&cost(b))
            });
        if let Some(o) = matched {
            if o.last_ped_t.is_none_or(|t| obs_time > t) {
                o.last_ped_t = Some(obs_time);
                o.ped_hits = o.ped_hits.saturating_add(1);
                if o.ped_hits >= 2 {
                    o.detector_kind = VehicleKind::Pedestrian;
                }
            }
        }
    }

    pub fn front_boxes(&mut self, capture: u64, camera: &FrontCam, boxes: &[[f64; 4]]) {
        let Some((_, tracks)) = camera_tracks(&self.camera_history, capture) else {
            return;
        };
        let t = capture as f64 * 1e-9;
        for bbox in boxes {
            let id = tracks
                .iter()
                .filter(|track| (1. ..=MAX_TALL_M).contains(&front_height(track, bbox)))
                .filter_map(|track| front_gate(camera, track, bbox).map(|cost| (track.id, cost)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(id, _)| id as u64);
            if let Some(o) = self.objects.iter_mut().find(|o| Some(o.obj_id) == id) {
                if o.front_box_t.is_none_or(|last| t > last) {
                    o.front_box_t = Some(t);
                    if o.is_confirmed() && o.v_s.abs() <= 0.8 && (1.0..=18.5).contains(&o.s) {
                        o.support(1.2);
                        if o.evidence.last_vision_t.is_none_or(|last| t > last) {
                            o.evidence.last_vision_t = Some(t);
                            o.last_vision_conf = o.last_vision_conf.max(0.60);
                        }
                    }
                }
            }
        }
    }

    /// The detector's truck and bus boxes of a road frame, whatever their score: each on the track it is placed at
    /// (as `front_boxes`) for the kind vote, which measures it at that track's distance (`Kinds::observe_body`).
    pub fn heavy_boxes(&mut self, capture: u64, camera: &FrontCam, boxes: &[crate::vision::FrontBox]) {
        let Some((_, tracks)) = camera_tracks(&self.camera_history, capture) else {
            return;
        };
        let t = capture as f64 * 1e-9;
        for b in boxes.iter().filter(|b| matches!(b.detection.class_id, COCO_BUS | COCO_TRUCK)) {
            let detection = &b.detection;
            let Some(track) = tracks
                .iter()
                .filter(|track| !(front_height(track, &detection.xyxy) > MAX_TALL_M))
                .filter_map(|track| front_gate(camera, track, &detection.xyxy).map(|cost| (track, cost)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(track, _)| *track)
            else {
                continue;
            };
            if let Ok(vid) = u32::try_from(track.id) {
                self.kinds.observe_detector_body(vid, t, &track, b);
            }
        }
    }

    pub fn predict(
        &mut self,
        dt: f64,
        speed: f64,
        old: &RoadFrame,
        new: &RoadFrame,
        past: PoseAt,
        ego: PoseAt,
    ) {
        let turning = (ego.heading - past.heading).abs() > 0.085 * dt;
        for o in &mut self.objects {
            let v_absolute = o.v_s + speed;
            if o.in_rear_zone {
                // Virtual rear physics advancement is executed in lifecycle() with BSD awareness
                // so blind-spot holding at -10.0 m never overshoots or pulls forward.
                o.projection_remainder = (0., 0.);
                o.v_d *= (-dt / 0.45).exp();
                o.var_s = (o.var_s + 1.8 * dt).min(3.);
                o.var_d = (o.var_d + 0.85 * dt).min(1.5);
                continue;
            }
            let predicted_d = o.d + o.v_d * dt;
            let (x, y) = old.cartesian(o.s + v_absolute * dt, predicted_d);
            let (rx, ry) = o.projection_remainder;
            let (wx, wy) = past.to_world(x + rx, -(y + ry));
            let (ex, ey) = ego.to_ego(wx, wy);
            let (mut s, mut d) = new.project(ex, -ey);
            let chart_jump = (d - predicted_d).abs();
            if chart_jump > 0.95 || turning && chart_jump > 0.55 {
                let predicted_s = o.s + v_absolute * dt - (ego.s - past.s);
                if (s - predicted_s).abs() > 4.2 {
                    (s, d) = new.project_near(ex, -ey, predicted_s, 4.2);
                }
                // A refreshed forecast (including its tail) can move the road frame
                // several metres in one tick. Adopt it gradually while preserving the
                // Cartesian prediction for radar association via the remainder below.
                let step = (6. * dt).min(0.40);
                d = predicted_d + (d - predicted_d).clamp(-step, step);
            }
            (o.s, o.d) = (s, d);
            let (x, y) = new.cartesian(o.s, o.d);
            o.projection_remainder = (ex - x, -ey - y);
            o.v_d *= (-dt / 0.45).exp();
            o.var_s = (o.var_s + 1.8 * dt).min(7.);
            o.var_d += 0.85 * dt;
        }
    }

    pub fn radar(
        &mut self,
        now: f64,
        speed: f64,
        frame: &RoadFrame,
        barrier: &BarrierMap,
        ego: PoseAt,
        points: &[RawPoint],
        vision: &[VisionObservation],
    ) -> Vec<(f64, f64)> {
        let static_tol = (0.06 * speed).max(1.3);
        let measurements: Vec<_> = points
            .iter()
            .filter_map(|p| {
                let (x, y, v) = (f64::from(p.d_rel), -f64::from(p.y_rel), f64::from(p.v_rel));
                if p.track_id == 0
                    || p.source != 0
                    || !p.measured
                    || p.track_state < 2
                    || !(0.1..=130.).contains(&x)
                    || y.abs() > 13.
                    || !y.is_finite()
                    // Reject oncoming vehicles across all lanes (v_abs < -0.9 m/s).
                    || !(-0.9..=75.).contains(&(v + speed))
                {
                    return None;
                }
                let (s, d) = frame.project(x, y);
                if s < -1.5 || d.abs() > 8.5 {
                    return None;
                }
                let cos_theta = x / x.hypot(y).max(0.5);
                let v_ground = v + speed * cos_theta;
                let is_static = speed > 2.5 && v_ground.abs() <= static_tol;
                let has_vehicle_box = vision.iter().any(|vis| {
                    vis.position && vis.confidence >= 0.45 && (vis.x - x).hypot(vis.y - y) <= 1.2
                });
                // BarrierMap Rules B1 & B2: absorb static wall clutter & reject beyond-wall / mirror ghosts.
                if barrier.absorbs_static_clutter(s, d, is_static, has_vehicle_box)
                    || barrier.rejects_beyond_or_mirror(s, d, v, has_vehicle_box, &self.objects)
                {
                    return None;
                }
                Some(Measurement {
                    id: p.track_id,
                    x,
                    y,
                    s,
                    d,
                    speed: v,
                    moving: (p.motion_state == 2 && v + speed > -0.6)
                        || (v_ground > 1.8 && v + speed > 1.8),
                })
            })
            .collect();

        // Bounded greedy assignment on gated costs. Each observation and object is consumed once.
        // ponytail: on crowded splits, a globally optimal assignment could recover crossed matches.
        let mut pairs = Vec::new();
        for (mi, m) in measurements.iter().enumerate() {
            if (0.0..=9.0).contains(&m.s)
                && self.objects.iter().any(|o| follows_side_reflection(o, *m, now))
            {
                continue;
            }
            for (oi, o) in self.objects.iter().enumerate() {
                let same = o.evidence.last_track_id == Some(m.id);
                let (mut ds, mut dd, dv) = (
                    (o.s - m.s).abs(),
                    (o.d - m.d).abs(),
                    (o.v_s - m.speed).abs(),
                );
                if frame.beyond_forecast(o.s.max(m.s))
                    || o.projection_remainder.0.hypot(o.projection_remainder.1) > 0.25
                {
                    let (x, y) = o.cartesian(frame);
                    ds = (x - m.x).abs();
                    dd = (y - m.y).abs();
                }
                if o.s < -1.0 && m.s > o.s + 0.9
                    || ds > if same { 4.2 } else { 2.8 }
                    || dd > if same { 2.5 } else { 1.6 }
                    || dv > if same { 6. } else { 3.5 }
                {
                    continue;
                }
                let score = ds * ds / (o.var_s + 0.7) + dd * dd / (o.var_d + 0.35) + dv * dv / 6.
                    - if same { 1.8 } else { 0. };
                if score <= 8.5 {
                    pairs.push((score, mi, oi));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut seen_point = vec![false; measurements.len()];
        let mut seen_object = vec![false; self.objects.len()];
        let mut camera = Vec::with_capacity(measurements.len());
        for (_, mi, oi) in pairs {
            if seen_point[mi] || seen_object[oi] {
                continue;
            }
            seen_point[mi] = true;
            seen_object[oi] = true;
            let o = &mut self.objects[oi];
            let m = measurements[mi];
            if let Some(old) = o.evidence.last_track_id.filter(|&old| old != m.id) {
                // A different, still measured return now owns that raw track. An inherited
                // classification without a supporting answer cannot follow this reassignment.
                if measurements.iter().any(|point| point.id == old) {
                    if let Ok(id) = u32::try_from(o.obj_id) {
                        self.kinds.discard_unverified_inheritance(id);
                    }
                }
            }
            update_radar(o, m, now, ego, speed);
            camera.push(camera_track(o, m));
        }
        for (i, &m) in measurements.iter().enumerate() {
            if !seen_point[i] {
                if let Some(owner) = self.objects.iter_mut().find(|o| {
                    follows_side_reflection(o, m, now) || starts_side_reflection(o, m, now)
                }) {
                    // Keep the origin trajectory and remember only the radar reflection motion.
                    owner.side_reflection = Some((now, [m.x, m.y, m.speed]));
                    continue;
                }
                // A continuous body return outside the normal association gate still belongs
                // to its original front object, independent of the display slot or lane.
                if let Some((owner, seen)) = self.objects.iter_mut().zip(&mut seen_object)
                    .find(|(o, seen)| !**seen && !o.in_rear_zone && is_recent_body_reflection(o, m, now))
                {
                    *seen = true;
                    update_radar(owner, m, now, ego, speed);
                    camera.push(camera_track(owner, m));
                    continue;
                }
                let u = frame.lane_u(m.s, m.d);
                if let Some(o) = self.create(m.s, m.d, m.speed, u) {
                    update_radar(o, m, now, ego, speed);
                    camera.push(camera_track(o, m));
                }
            }
        }
        // Keep confirmed zero-Doppler stopped vehicles (s <= 18.5 m) in camera_history so
        // CropFront GPU boxes continue to match and sustain them while radar is blind at vRel ~ 0.
        if speed <= 1.5 {
            for o in &self.objects {
                if o.is_confirmed()
                    && o.evidence.last_radar_t != Some(now)
                    && o.v_s.abs() <= 0.8
                    && (1.0..=18.5).contains(&o.s)
                {
                    let (cx, cy) = o.cartesian(frame);
                    camera.push(Track {
                        id: o.obj_id as i64,
                        d_rel: cx,
                        y_rel: -cy,
                        v_rel: o.v_s,
                    });
                }
            }
        }
        self.handoff_kind(now);
        let stamp = (now * 1e9).round() as u64;
        self.camera_history
            .retain(|(t, _)| stamp.saturating_sub(*t) <= CAMERA_HISTORY_NS);
        self.camera_history.push_back((stamp, camera));
        measurements.iter().map(|m| (m.x, m.y)).collect()
    }

    fn handoff_kind(&mut self, now: f64) {
        let mut detector_inherits: Vec<(usize, VehicleKind)> = Vec::new();
        for (idx, o) in self
            .objects
            .iter()
            .enumerate()
            .filter(|(_, o)| o.evidence.last_radar_t == Some(now) && o.same_track_streak >= 3)
        {
            let Ok(to) = u32::try_from(o.obj_id) else {
                continue;
            };
            let need_mnv3 = self.kinds.confirmed_kind(to).is_none();
            let need_det = o.detector_kind == VehicleKind::Unknown;
            if !need_mnv3 && !need_det {
                continue;
            }
            let mut donors = self.objects.iter().filter(|old| {
                let dt = old.radar_age(now);
                let [x, y, v] = o.last_radar_motion;
                let [old_x, old_y, old_v] = old.last_radar_motion;
                dt > 0.
                    && dt <= 0.25
                    && old.evidence.last_track_id == o.evidence.last_track_id
                    && (x - old_x - old_v * dt).abs() <= 1.
                    && (y - old_y).abs() <= 0.85
                    && (v - old_v).abs() <= 2.
            });
            // The raw radar return stayed continuous across a change of shadow object.
            // Use raw motion here because refreshed lane coordinates can diverge at range.
            if let Some(old) = donors.next().filter(|_| donors.next().is_none()) {
                if need_mnv3 {
                    if let Ok(from) = u32::try_from(old.obj_id) {
                        self.kinds.inherit_confirmed(from, to);
                    }
                }
                if need_det
                    && matches!(
                        old.detector_kind,
                        VehicleKind::Motorcycle | VehicleKind::Pedestrian
                    )
                {
                    detector_inherits.push((idx, old.detector_kind));
                }
            }
        }
        for (idx, kind) in detector_inherits {
            self.objects[idx].detector_kind = kind;
        }
    }

    pub fn lead(
        &mut self,
        now: f64,
        speed: f64,
        lead: Option<(f64, DisplayLead)>,
        frame: &RoadFrame,
    ) -> Option<u64> {
        let (stamp, lead) = lead.filter(|(t, l)| {
            (0. ..=0.18).contains(&(now - *t)) && (0.60..=1.).contains(&l.model_prob)
        })?;
        let (x, y, v) = lead.motion;
        // Reject oncoming lead (v_abs < -0.9 m/s) across all lanes.
        if v + speed < -0.9 {
            return None;
        }
        let (s, d) = frame.project(x, -y);
        let ids_match = |o: &TrackedObject| {
            lead.measured_track
                .map(u64::from)
                .is_some_and(|id| o.evidence.last_track_id == Some(id))
        };
        // Compare independent sensors in ego coordinates before consulting the model path.
        let strong = self.objects.iter().position(|o| {
            let [rx, ry, rv] = o.last_radar_motion;
            lead.model_prob >= 0.75
                && ids_match(o)
                && o.evidence.last_radar_t == Some(now)
                && (0. ..=100.).contains(&rx)
                && (rx - x).abs() <= 2.5
                && (ry + y).abs() <= 1.8
                && (rv - v).abs() <= 3.
                && rv + speed >= -0.9
        });
        let matched = strong.or_else(|| {
            self.objects
                .iter()
                .enumerate()
                .filter(|(_, o)| {
                    o.s > 0.
                        && o.v_s + speed >= -0.9
                        && frame.lane_u(o.s, o.d).abs() < if ids_match(o) { 0.82 } else { 0.7 }
                        && (o.s - s).abs() <= if ids_match(o) { 4. } else { 2.0 }
                        && (o.d - d).abs() <= 1.8
                        && (o.v_s - v).abs() <= 3.
                })
                .min_by(|(_, a), (_, b)| {
                    let cost = |o: &TrackedObject| {
                        (o.s - s).abs() + (o.d - d).abs() - 2. * f64::from(ids_match(o))
                    };
                    cost(a).total_cmp(&cost(b))
                })
                .map(|(i, _)| i)
        });
        if let Some(i) = matched {
            let o = &mut self.objects[i];
            // Inward Cut-in one-way FF latch (Scenario 7: only for adjacent-lane vehicles entering
            // our lane; prevents FF<->LF ping-pong at prob=0.60..0.74 without holding departing FF).
            let u = frame.lane_u(o.s, o.d);
            if o.lane != 0 && u * o.v_d < -0.15 && u.abs() <= 0.65 {
                o.cut_in_latch = true;
                o.lane = 0;
            }
            if lead.model_prob >= 0.65 && o.last_lead_sample != Some(stamp) {
                o.support(0.65 * lead.model_prob);
                o.evidence.last_lead_t = Some(now);
                o.last_lead_sample = Some(stamp);
            }
        }
        strong.map(|i| self.objects[i].obj_id)
    }

    pub fn vision(
        &mut self,
        now: f64,
        speed: f64,
        frame: &RoadFrame,
        obs: VisionObservation,
        x: f64,
        y: f64,
        inside_outer_line: impl Fn(f64, f64, f64) -> bool,
        has_inner_lane: impl Fn(f64) -> bool,
    ) {
        if !(0.3..=1.).contains(&obs.confidence) {
            return;
        }
        let (s, d) = frame.project(x, y);
        let age = now - obs.time;
        if age > 0.5 {
            // Slow camera frames can confirm a stopped vehicle that radar still sees
            // or sustain a confirmed zero-Doppler stopped vehicle (s <= 18 m).
            if !obs.position || obs.confidence < 0.48 || speed > 3. {
                return;
            }
            let vision_range = x + CAM2B;
            if vision_range <= CAM2B {
                return;
            }
            let candidate = self
                .objects
                .iter_mut()
                .filter(|o| o.supports_stationary_vision(now, speed))
                .filter_map(|o| {
                    let (rx, ry) = o.cartesian(frame);
                    let radar_range = rx + CAM2B;
                    // Flat-road range inferred from a box bottom is noisy. Bearing
                    // constrains the match without letting a close box label a distant echo.
                    let ratio = vision_range / radar_range;
                    let lateral_error = (y / ratio - ry).abs();
                    ((0.55..=1.6).contains(&ratio) && lateral_error <= 0.75)
                        .then_some((o, lateral_error + ratio.ln().abs()))
                })
                .min_by(|(_, a), (_, b)| a.total_cmp(b))
                .map(|(o, _)| o);
            if let Some(o) = candidate {
                if obs.kind != VehicleKind::Unknown
                    && o.evidence.last_kind_t.is_none_or(|t| obs.time > t)
                {
                    o.vote(obs.kind, obs.confidence);
                    o.evidence.last_kind_t = Some(obs.time);
                }
                if o.is_confirmed() && speed <= 1.5 && o.v_s.abs() <= 0.8 && o.s <= 18. {
                    if o.evidence.last_vision_t.is_none_or(|last| obs.time > last) {
                        o.evidence.last_vision_t = Some(obs.time);
                        o.last_vision_conf = obs.confidence;
                        o.support(1.25 * obs.confidence);
                    }
                }
                update_stationary_vision(o, obs, &inside_outer_line);
            }
            return;
        }
        let match_cost = |o: &TrackedObject| {
            // Warp the static ground contact with ego pose, then let association account for
            // the object's own travel since capture. Camera range is noticeably noisier than radar.
            let ds = (o.s - s - (o.v_s + speed) * age).abs();
            let dd = (o.d - d).abs();
            let range_gate = (1.6 + 0.12 * s.abs()).min(5.);
            // Motorcycles (0.8 m width) use a tighter lateral gate so lane-splitting bikes stay
            // separate from neighboring passenger cars.
            let lat_gate = if obs.kind == VehicleKind::Motorcycle
                || o.detector_kind == VehicleKind::Motorcycle
            {
                0.85
            } else {
                1.3
            };
            (ds <= range_gate && dd < lat_gate).then_some(ds / range_gate + dd / lat_gate)
        };
        let matched = self
            .objects
            .iter_mut()
            .filter_map(|o| match_cost(o).map(|cost| (cost, o)))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, o)| o);
        let u = frame.lane_u(s, d);
        let object = match matched {
            some @ Some(_) => some,
            None if obs.position
                && (0. ..=6.).contains(&s)
                && (0.5..=1.55).contains(&u.abs())
                && age <= 0.2
                && inside_outer_line(u, x, y)
                // Block no-lane stopped wide-only sidewalk false positives (Scenario 6 / 48a--3).
                && (speed > 1.5 || has_inner_lane(u)) =>
            {
                // While driving (> 3 m/s), a blind-spot side detection is assumed co-moving (v_s = 0)
                // rather than stationary (-speed) so it stays inside the association gate until the next wide frame.
                let initial_v_s = if speed > 3. { 0. } else { -speed };
                self.create(s, d, initial_v_s, u)
            }
            None => None,
        };
        if let Some(o) = object {
            if obs.kind != VehicleKind::Unknown
                && o.evidence.last_kind_t.is_none_or(|t| obs.time > t)
            {
                o.vote(obs.kind, obs.confidence);
                o.evidence.last_kind_t = Some(obs.time);
            }
            if obs.position && o.evidence.last_vision_t.is_none_or(|last| obs.time > last) {
                let prev_obs = o.prev_vision_obs;
                o.evidence.last_vision_t = Some(obs.time);
                o.last_vision_conf = obs.confidence;
                o.vision_hits += 1;
                if o.vision_hits >= 2 && o.detector_kind == VehicleKind::Pedestrian {
                    o.detector_kind = VehicleKind::Unknown;
                    o.ped_hits = 0;
                }
                o.support(1.25 * obs.confidence);
                if speed <= 3. && obs.confidence >= 0.48 && o.supports_stationary_vision(now, speed)
                {
                    update_stationary_vision(o, obs, &inside_outer_line);
                }
                if o.evidence.last_radar_t.is_none_or(|t| now - t > 0.12) && s <= 15. {
                    let s_obs = s + speed * age;
                    let innovation = s_obs + o.v_s * age - o.s;
                    if let Some((prev_t, prev_s)) = prev_obs {
                        let dt_vis = obs.time - prev_t;
                        if (0.12..=1.2).contains(&dt_vis) {
                            // Decoupled velocity LPF from consecutive vision observations avoids
                            // radar-vision bias injection and eliminates alpha-beta oscillation,
                            // while clamping only the per-step delta so normal overtaking v_s is preserved.
                            let v_vis = (s_obs - prev_s) / dt_vis;
                            let mut next_v_s = o.v_s + 0.25 * (v_vis - o.v_s).clamp(-2.5, 2.5);
                            if o.is_confirmed() && (o.v_s + speed) >= -0.9 {
                                next_v_s = next_v_s.max(-speed - 0.7);
                            }
                            o.v_s = next_v_s;
                        }
                    }
                    o.s += 0.32 * innovation.clamp(-1., 1.);
                    o.d += 0.32 * (d - o.d).clamp(-0.8, 0.8);
                    // Bayesian measurement variance update prevents 1 Hz vision variance divergence
                    // while keeping a floor (>= 0.60) so radar re-association slack is preserved.
                    o.var_s = (o.var_s * 1.6) / (o.var_s + 1.6);
                    o.var_d = ((o.var_d * 1.8) / (o.var_d + 1.8)).max(0.60);
                }
                o.prev_vision_obs = Some((obs.time, s + speed * age));
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn lifecycle(
        &mut self,
        now: f64,
        dt: f64,
        speed: f64,
        changing_lanes: bool,
        frame: &RoadFrame,
        barrier: &BarrierMap,
        radar: &[(f64, f64)],
        blind: [bool; 2],
        previous_displayed: [Option<u64>; 5],
        primary: Option<u64>,
        same_lane_ahead: impl Fn(&TrackedObject) -> bool,
        outside_road_edge: impl Fn(usize, &TrackedObject) -> bool,
    ) {
        let previous_rear = [previous_displayed[3], previous_displayed[4]];
        for o in &mut self.objects {
            o.just_crossed_origin = false;
            o.radar_fresh = o.evidence.last_radar_t == Some(now);
            let cam_win = if o.radar_hits == 0
                && o.vision_hits >= 3
                && o.lane_u.abs() > 0.5
                && (-1. ..=6.5).contains(&o.s)
            {
                if speed <= 3. {
                    2.2
                } else {
                    1.15
                }
            } else {
                0.45
            };
            o.camera_fresh = o.evidence.last_vision_t.is_some_and(|t| now - t <= cam_win);
            let (x, y) = o.cartesian(frame);
            o.lane_u = frame.lane_u(o.s, o.d);
            if o.cut_in_latch && (o.lane_u.abs() > 0.72 || o.s <= 0. || o.lane_u * o.v_d > 0.08) {
                o.cut_in_latch = false;
            }
            // Update filtered lane in Layer 1 (selector consumes immutable &[TrackedObject]).
            o.lane_filtered += 0.24 * (o.lane_u - o.lane_filtered);
            if o.cut_in_latch {
                o.lane = 0;
            } else {
                let lane = f64::from(o.lane);
                if (o.lane_filtered - lane).abs() > 0.59 {
                    o.lane = o.lane_filtered.round().clamp(-3., 3.) as i8;
                }
            }
            o.stationary_radar_continuous &=
                speed <= 3. && o.supports_stationary_vision(now, speed);
            let side = o.lane_u.abs() > 0.5;
            // Drop oncoming vehicles across all lanes before promotion or selection.
            if !o.in_rear_zone && (o.v_s + speed) < -0.9 {
                o.existence_log_odds = DROP - 1.0;
                continue;
            }
            let has_lead =
                o.evidence.last_lead_t.is_some_and(|t| now - t <= 0.16) && o.lane_u.abs() <= 0.82;
            let confirm_thresh = if side && !has_lead {
                SIDE_CONFIRM
            } else {
                CONFIRM
            };
            // Stage 2/3: Tentative -> Confirmed one-way promotion latch (never demotes Confirmed).
            if !o.is_confirmed()
                && o.existence_log_odds >= confirm_thresh
                && (o.radar_hits >= 3 || o.vision_hits >= 3 || o.stationary_vision_confirmed)
                && (o.v_s + speed) >= -0.9
            {
                let far_band = side && !o.in_rear_zone && o.s > 50.0;
                let far_ok = !far_band
                    || (o.moved
                        && o.range_consistent
                        && o.verified_travel >= 3.0
                        && (o.v_s + speed) >= 3.0);
                let cos_theta = x.max(0.) / x.hypot(y).max(0.5);
                let oblique_margin = (speed * (1. - cos_theta)).min(4.0);
                let stationary = speed > 5.0
                    && ((o.v_s + speed * cos_theta).abs() < 1.8
                        || (o.v_s + speed) < 1.5 + oblique_margin);
                let side_idx = usize::from(o.lane_u > 0.0);
                let outside_edge = side && outside_road_edge(side_idx, o);
                let w4_parked = speed > 5.0
                    && !o.moved
                    && ((o.v_s + speed * cos_theta).abs() < 1.8 || (o.v_s + speed).abs() < 1.2)
                    && (speed > 8.0
                        || ((o.vision_hits == 0 || o.last_vision_conf < 0.48)
                            && o.front_box_t.is_none_or(|t| now - t > 1.5)));
                let vision_confirmed_queue = (3.0..=8.0).contains(&speed)
                    && !outside_edge
                    && ((o.vision_hits >= 1 && o.last_vision_conf >= 0.48 && o.radar_hits >= 2)
                        || (o.front_box_t.is_some_and(|t| now - t <= 1.5) && o.radar_hits >= 3))
                    && (0.0..=35.0).contains(&o.s)
                    && o.lane_u.abs() <= 1.35;
                let moving_ok = o.moved
                    && (o.range_consistent || o.same_track_streak >= 15)
                    && (speed <= 5.0 || (o.v_s + speed) >= 1.5 || o.verified_travel >= 3.0);
                let low_speed_motion = speed <= 5.0 && o.motion_hits >= 3;
                let near_cam_only =
                    o.radar_hits == 0 && o.vision_hits >= 3 && side && (0.0..=6.5).contains(&o.s);
                let ff_motion_ok = !side
                    && (!stationary || o.verified_travel >= 3.0)
                    && (o.motion_hits >= 3 || o.vision_hits >= 3);
                let vision_moving_ok = o.camera_fresh
                    && o.last_vision_conf >= 0.48
                    && !outside_edge
                    && if speed <= 5.0 {
                        o.moved || o.motion_hits >= 3 || o.verified_travel >= 3.0
                    } else {
                        !stationary || o.verified_travel >= 3.0
                    };
                if far_ok
                    && !w4_parked
                    && (has_lead
                        || ff_motion_ok
                        || vision_moving_ok
                        || o.stationary_vision_confirmed
                        || vision_confirmed_queue
                        || moving_ok
                        || low_speed_motion
                        || near_cam_only)
                {
                    o.state = TrackState::Confirmed;
                }
            }

            // Compute effective_lane in Layer 1 (including Cut-in latch, outward FF departure,
            // lateral bounds, far-band > 50 m motion check, road-edge boundary, and curve same-lane).
            let ff_incumbent = previous_displayed[0] == Some(o.obj_id);
            let eff = if primary == Some(o.obj_id) || o.cut_in_latch {
                0
            } else if has_lead || (ff_incumbent && changing_lanes && o.lane_filtered.abs() <= 0.95)
            {
                0
            } else {
                o.lane
            };
            o.effective_lane = eff;

            // Stage 2: 0 m origin crossing & unified virtual rear simulation (s > 0 -> 0 -> s < 0).
            if !o.in_rear_zone {
                let fresh_for_crossing = o.radar_age(now) <= 0.50
                    || o.evidence.last_vision_t.is_some_and(|t| now - t <= 0.50);
                let rear_side_idx = usize::from(o.lane_u > 0.0);
                // A car drawn in this side's front slot moves on to the rear slot however old its last
                // measurement is: the radar loses a side car within about 2 m, before it reaches 0 m.
                let drawn_front = previous_displayed[1 + rear_side_idx] == Some(o.obj_id);
                let near_confirmed = drawn_front
                    || (now <= o.handoff_until || o.vision_hits >= 1) && fresh_for_crossing;
                let stationary_outside_edge = !o.moved && outside_road_edge(rear_side_idx, o);
                if o.is_confirmed()
                    && near_confirmed
                    && side
                    && !stationary_outside_edge
                    && o.s <= 0.0
                    && o.v_s < -0.25
                {
                    o.in_rear_zone = true;
                    o.rear = true;
                    o.just_crossed_origin = true;
                    o.s = 0.0;
                    o.virtual_rear_until = now + 3.0;
                    o.bsd_touched = false;
                }
            } else if o.s > 0.35 {
                // Re-overtaking forward past +0.35 m exits the rear zone.
                o.in_rear_zone = false;
                o.rear = false;
                o.virtual_rear_until = f64::NEG_INFINITY;
                o.bsd_touched = false;
            } else {
                let bsd_side = usize::from(o.lane_u > 0.0);
                let limit = o.rear_exit_limit();
                if !o.bsd_touched && !o.moved && outside_road_edge(bsd_side, o) {
                    o.existence_log_odds = DROP - 1.0;
                    continue;
                }
                if blind[bsd_side] {
                    o.bsd_touched = true;
                    o.evidence.last_bsd_t = Some(now);
                    o.virtual_rear_until = now + 3.0;
                    let error = -10.0 - o.s;
                    let step = error * (1.0 - (-dt / 0.6).exp());
                    o.s = if error.abs() <= 0.05 {
                        -10.0
                    } else {
                        o.s + step.clamp(-6.0 * dt, 6.0 * dt)
                    };
                    o.support(-0.30 * dt);
                } else if now > o.virtual_rear_until || o.s <= limit {
                    o.existence_log_odds = DROP - 1.0;
                    continue;
                } else {
                    o.s = (o.s + o.v_s * dt).max(limit);
                    o.support(-0.45 * dt);
                }
                o.var_d = o.var_d.min(1.5);
                continue;
            }

            let near_side = side && (-1. ..=6.5).contains(&o.s);
            let stopped_cam_only = speed <= 3. && o.radar_hits == 0 && o.vision_hits >= 3;
            let vision_window = if near_side {
                if stopped_cam_only {
                    1.1
                } else {
                    0.55
                }
            } else {
                0.12
            };
            let zero_doppler_hold = speed <= 1.5
                && o.v_s.abs() <= 0.8
                && o.is_confirmed()
                && (0.0..=18.5).contains(&o.s);
            if zero_doppler_hold {
                o.var_d = o.var_d.min(1.5);
            }
            let observed = o.evidence.last_radar_t == Some(now)
                || o.evidence.last_lead_t == Some(now)
                || o.evidence.last_vision_t.is_some_and(|t| now - t <= vision_window);
            if observed {
                continue;
            }
            let in_bsd = side && (-8. ..=0.).contains(&o.s);
            let bsd = in_bsd && blind[usize::from(o.lane_u > 0.)];
            let occluded = x > 6.
                && radar.iter().any(|&(near_x, near_y)| {
                    let fraction = near_x / x;
                    near_x >= 3.
                        && near_x + 2. < x
                        && (y * fraction - near_y).abs() <= 0.9 - 0.7 * fraction
                });
            let visible = (6. ..=super::selector::SIDE_FRONT_LIMIT).contains(&o.s)
                && y.abs() < 1. + x * 0.55
                && !occluded;
            // A current return at the predicted location consumed by another object
            // is stronger negative evidence than the absence of a return in a blind zone.
            let replaced = radar
                .iter()
                .any(|&(rx, ry)| (x - rx).abs() < 0.65 && (y - ry).abs() < 0.55);
            let near_side_hold = if stopped_cam_only { 2.4 } else { 1.15 };
            let decay = if replaced {
                30.
            } else if zero_doppler_hold {
                // Zero-Doppler stationary hold (vRel ~ 0): replace harsh 22/s visible decay
                // with gentle 0.35/s retention supported by <= 18 m GPU camera matches.
                0.35
            } else if visible {
                22.
            } else if side
                && o.rear_coast(
                    now,
                    previous_rear[usize::from(o.lane_u > 0.)] == Some(o.obj_id),
                    blind[usize::from(o.lane_u > 0.)],
                )
            {
                1.5
            } else if bsd {
                o.evidence.last_bsd_t = Some(now);
                if now <= o.handoff_until {
                    0.30
                } else {
                    8.
                }
            } else if now <= o.handoff_until && o.s < 6. {
                3.2
            } else if occluded {
                8.
            } else if near_side
                && o.evidence
                    .last_vision_t
                    .is_some_and(|t| now - t <= near_side_hold)
            {
                // Bridge 2 Hz (500 ms total / 1.0 s per-side) cruise wide cadence and stopped side cadence.
                0.5
            } else {
                12.
            };
            o.support(-decay * dt);
        }
        self.objects.retain(|o| {
            let min_log_odds = if o.is_confirmed() && !o.in_rear_zone {
                0.0
            } else {
                DROP
            };
            o.existence_log_odds >= min_log_odds
                && o.var_d <= (LANE_WIDTH * 0.5).powi(2)
                && (-23. ..=155.).contains(&o.s)
                && o.d.abs() <= 10.
        });
        // Second pass on surviving objects: determine FF winner so displaced outward-departing
        // FF vehicles immediately hand off to LF/RF, then apply side bounds / road-edge / curve checks.
        let ff_winner = primary.or_else(|| {
            self.objects
                .iter()
                .filter(|o| {
                    o.is_confirmed()
                        && !o.in_rear_zone
                        && o.effective_lane == 0
                        && (0.0..=100.0).contains(&o.s)
                })
                .min_by(|a, b| {
                    let cost = |o: &TrackedObject| {
                        o.s - if previous_displayed[0] == Some(o.obj_id) {
                            0.8
                        } else {
                            0.0
                        }
                    };
                    cost(a).total_cmp(&cost(b))
                })
                .map(|o| o.obj_id)
        });
        let side_limit = selector::dynamic_side_limit(frame);
        let mut grace = [None; 2];
        for o in &mut self.objects {
            let previous_misses = std::mem::take(&mut o.side_front_misses);
            let mut eff = o.effective_lane;
            let displaced_ff = ff_winner.is_some_and(|wid| wid != o.obj_id);
            let ff_handoff = o.last_ff_t.is_some_and(|t| now - t <= 1.8)
                && (0.30..0.85).contains(&o.lane_u.abs())
                && o.lane_u * o.v_d >= -0.08;
            let past_marking_displaced = (0.50..0.85).contains(&o.lane_u.abs());
            if eff == 0
                && !o.in_rear_zone
                && !o.cut_in_latch
                && displaced_ff
                && (ff_handoff || past_marking_displaced)
            {
                eff = if o.lane_u > 0.0 { 1 } else { -1 };
            }
            if eff.abs() == 1 && !o.in_rear_zone {
                let side_idx = usize::from(eff > 0);
                let was_side = previous_displayed[side_idx + 1] == Some(o.obj_id);
                let far_band = o.s > 50.0;
                let far_ok = !far_band
                    || (o.moved
                        && o.range_consistent
                        && o.verified_travel >= 3.0
                        && (o.v_s + speed) >= 3.0);
                let far_slack = (o.s - 18.0).max(0.0);
                let max_u = if far_band {
                    1.25
                } else {
                    (if was_side { 1.38 } else { 1.32 } + 0.02 * far_slack).min(1.48)
                };
                let max_d = if far_band {
                    4.40
                } else {
                    (if was_side { 4.85 } else { 4.70 } + 0.07 * far_slack).min(5.25)
                };
                let motion_or_fresh_vision = (o.moved && o.verified_travel >= 1.5)
                    || (o.camera_fresh && o.last_vision_conf >= 0.55);
                let outside_barrier = !motion_or_fresh_vision && outside_road_edge(side_idx, o);
                let outside_bounds = o.lane_u.abs() > max_u || o.d.abs() > max_d;
                let excluded = !far_ok || outside_bounds || outside_barrier;
                if excluded {
                    eff *= 2;
                } else if same_lane_ahead(o) {
                    eff = 0;
                }
                // Only bridge a slight lapse by the same adjacent-lane incumbent. Hard road-edge
                // and wall checks, far motion evidence, and a move into FF still apply immediately.
                if was_side
                    && o.lane == if side_idx == 0 { -1 } else { 1 }
                    && eff != 0
                    && (outside_bounds || o.s > side_limit)
                    && far_ok
                    && dt <= 0.10
                    && o.s > 0.
                    && o.s <= side_limit + 2.0
                    && o.lane_u.abs() <= max_u + 0.10
                    && o.d.abs() <= max_d + 0.35
                    && !outside_road_edge(side_idx, o)
                    && (!excluded || !same_lane_ahead(o))
                {
                    o.side_front_misses = previous_misses.saturating_add(1);
                    if o.side_front_misses <= selector::SIDE_FRONT_GRACE_TICKS {
                        grace[side_idx] = Some(o.obj_id);
                    }
                }
            }
            o.effective_lane = eff;
        }
        for id in grace.into_iter().flatten() {
            let index = self.objects.iter().position(|o| o.obj_id == id).unwrap();
            let o = &self.objects[index];
            let static_return = (o.v_s + speed).abs() <= (0.06 * speed).max(1.3);
            // Apply the wall model to the estimated position even when the raw return was lost.
            if barrier.absorbs_static_clutter(o.s, o.d, static_return, o.camera_fresh)
                || barrier.rejects_beyond_or_mirror(o.s, o.d, o.v_s, o.camera_fresh, &self.objects)
            {
                self.objects[index].side_front_misses = u8::MAX;
            }
        }
        self.kinds
            .retain(|vid| self.objects.iter().any(|o| o.obj_id == u64::from(vid)));
        for o in &mut self.objects {
            o.kind = match u32::try_from(o.obj_id)
                .ok()
                .and_then(|id| self.kinds.confirmed_kind(id))
            {
                Some(KIND_CAR) => VehicleKind::Car,
                Some(_) => VehicleKind::Heavy,
                None => o.detector_kind,
            };
        }
    }
}

// The same raw track can jump from the near end of a long vehicle to a point
// farther ahead while we are overtaking it. Reserve that return while its own
// motion remains continuous, so it cannot start a second object behind the first.
fn follows_side_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    o.evidence.last_track_id == Some(m.id)
        && (0.0..=9.0).contains(&m.s)
        && m.s - o.s <= SAME_TRUCK_LON_M
        && o.radar_age(now) <= SIDE_REFLECTION_MAX_RADAR_AGE_S
        && o.side_reflection.is_some_and(|(time, [x, y, v])| {
            let dt = now - time;
            dt <= 0.25
                && (m.x - x - v * dt).abs() <= 2.0
                && (m.y - y).abs() <= 1.15
                && (m.speed - v).abs() <= 3.0
        })
}

fn starts_side_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    let [_, y, _] = o.last_radar_motion;
    let heavy = o.kind == VehicleKind::Heavy;
    let separation = m.s - o.s;
    let crossing = o.just_crossed_origin
        && (heavy || o.v_s < -1.5 && o.radar_age(now) <= 0.5 && separation <= SAME_CAR_LON_M);
    let approaching = heavy && !o.in_rear_zone
        && (0.0..=3.5).contains(&o.s) && o.radar_age(now) <= 0.35;
    let continuous_near_origin = (-2.0..=3.5).contains(&o.s)
        && o.v_s < -1.5 && is_recent_body_reflection(o, m, now);
    o.is_confirmed()
        && o.evidence.last_track_id == Some(m.id)
        && o.lane.abs() == 1
        && o.radar_age(now) <= SIDE_REFLECTION_MAX_RADAR_AGE_S
        && (crossing || approaching || continuous_near_origin)
        && o.v_s < -0.25
        && (0.0..=9.0).contains(&m.s)
        && (1.5..=SAME_TRUCK_LON_M).contains(&separation)
        && (m.y - y).abs() <= 1.15
        && (m.speed - o.v_s).abs() <= 2.5
}

fn is_recent_body_reflection(o: &TrackedObject, m: Measurement, now: f64) -> bool {
    let age = o.radar_age(now);
    let [x, y, v] = o.last_radar_motion;
    let jump = (m.x - x - v * age).abs();
    let length = if o.kind == VehicleKind::Heavy {
        SAME_TRUCK_LON_M
    } else {
        SAME_CAR_LON_M
    };
    o.is_confirmed()
        && o.evidence.last_track_id == Some(m.id)
        && o.same_track_streak >= 3
        && age > 0.0 && age <= 0.15
        && (2.8..=length).contains(&jump)
        && (m.y - y).abs() <= 1.15
        && (m.speed - v).abs() <= 2.5
}

fn update_stationary_vision(
    o: &mut TrackedObject,
    obs: VisionObservation,
    inside_outer_line: &impl Fn(f64, f64, f64) -> bool,
) {
    let first_frame = o.stationary_vision_t.is_none();
    let gap = o
        .stationary_vision_t
        .map_or(f64::INFINITY, |t| obs.time - t);
    if first_frame || gap >= 0.25 {
        // Confirm immediately on the first >= 0.48 confidence stationary vision match
        // inside the outer lane boundary (fixes gap == INFINITY first-frame ignore bug).
        let [rx, ry, _] = o.last_radar_motion;
        let adjacent = inside_outer_line(o.lane_u, rx, ry);
        let immediate_confirm = adjacent && obs.confidence >= f64::from(0.48_f32);
        o.stationary_vision_confirmed = adjacent
            && (immediate_confirm
                || o.stationary_radar_continuous
                || gap <= STATIONARY_VISION_WINDOW);
        if o.stationary_vision_confirmed {
            o.state = TrackState::Confirmed;
        }
        o.stationary_radar_continuous = o.stationary_vision_confirmed && adjacent;
        o.stationary_vision_t = Some(obs.time);
    }
}

fn camera_tracks(
    history: &VecDeque<(u64, Vec<Track>)>,
    capture: u64,
) -> Option<&(u64, Vec<Track>)> {
    let i = history.partition_point(|(stamp, _)| *stamp <= capture);
    [
        i.checked_sub(1).and_then(|j| history.get(j)),
        history.get(i),
    ]
    .into_iter()
    .flatten()
    .min_by_key(|(stamp, _)| stamp.abs_diff(capture))
    .filter(|(stamp, _)| stamp.abs_diff(capture) <= CAMERA_MATCH_NS)
}

fn camera_track(o: &TrackedObject, m: Measurement) -> Track {
    Track {
        id: o.obj_id as i64,
        d_rel: m.x,
        y_rel: -m.y,
        v_rel: m.speed,
    }
}

fn update_radar(o: &mut TrackedObject, m: Measurement, now: f64, ego: PoseAt, speed: f64) {
    update_motion(o, m, now, ego, speed);
    o.side_reflection = None;
    let ds = m.s - o.s;
    let dd = m.d - o.d;
    // Huber influence bounds the displacement from a single inconsistent reflection.
    // Measured relative speed, rather than the position residual, drives longitudinal prediction.
    let gain_s = o.var_s / (o.var_s + 0.55);
    // Suppress small stationary innovations while responding to lateral travel.
    let near = ((15. - m.x) / 5.).clamp(0., 1.);
    let movement = ((o.v_d.abs() - 0.22) / 0.55).clamp(0., 1.);
    let response = ((dd.abs() - 0.20) / 0.45)
        .clamp(0., 1.)
        .max(near * movement);
    let gain_d = o.var_d / (o.var_d + 0.32) * (0.40 + 0.60 * response);
    o.s += gain_s * ds.clamp(-0.40, 0.40);
    o.v_s += 0.45 * (m.speed - o.v_s).clamp(-2.6, 2.6);
    // Non-holonomic steering kinematic bound: a vehicle's lateral velocity cannot exceed
    // tan(delta_max) * |v_abs| + sensor floor, preventing stationary reflection crab-walk.
    let v_abs = (o.v_s + speed).abs();
    let standstill_inner_corner = o.is_confirmed()
        && speed < 0.35
        && v_abs < 0.35
        && !m.moving
        && o.lane.abs() == 1
        && m.d * o.d > 0.
        && m.d.abs() < o.d.abs()
        && m.d.abs() < 2.2;
    if standstill_inner_corner {
        o.v_d = 0.;
    } else {
        o.d += gain_d * dd.clamp(-0.62, 0.62);
        let max_v_d = (0.35 * v_abs + 0.05).min(2.7);
        o.v_d = (o.v_d + (0.3 + 0.3 * response) * dd.clamp(-0.8, 0.8)).clamp(-max_v_d, max_v_d);
        o.var_d *= 1. - gain_d * (0.62 / dd.abs()).min(1.);
    }
    o.var_s *= 1. - gain_s * (0.4 / ds.abs()).min(1.);
    let prior = o.evidence.last_radar_t;
    if o.radar_age(now) > 0.2 {
        o.radar_streak = 0;
    }
    o.radar_streak += 1;
    if o.radar_streak == 1 || o.evidence.last_track_id != Some(m.id) {
        o.same_track_streak = 0;
    }
    o.same_track_streak += 1;
    o.last_radar_motion = [m.x, m.y, m.speed];
    o.evidence.last_radar_t = Some(now);
    o.evidence.last_track_id = Some(m.id);
    o.radar_hits += 1;
    if o.motion_hits < 3 {
        o.motion_hits = if m.moving {
            o.motion_hits + 1
        } else {
            o.motion_hits.saturating_sub(1)
        };
    }
    if m.s < 6. && (o.moved || speed <= 5. && o.motion_hits >= 3) {
        o.handoff_until = now + 1.15;
    }
    let quality = if m.moving {
        0.85
    } else if o.s > 1.5 && prior.is_some() {
        0.28
    } else {
        0.10
    };
    o.support(quality);
}

fn update_motion(o: &mut TrackedObject, m: Measurement, now: f64, ego: PoseAt, speed: f64) {
    let (world_x, world_y) = ego.to_world(m.x, -m.y);
    let sample = RadarSample {
        time: now,
        range: m.x.hypot(m.y),
        relative_speed: m.speed,
        world_x,
        world_y,
    };
    let interrupted = o.radar_age(now) > 0.20;
    if interrupted || o.evidence.last_track_id != Some(m.id) {
        o.stationary_vision_t = None;
        o.stationary_vision_confirmed = false;
        o.stationary_radar_continuous = false;
        o.front_box_t = None;
        o.range_recovered_t = None;
    }
    if interrupted {
        o.radar_sample = Some(sample);
        o.motion_time = 0.;
        return;
    }
    let Some(previous) = o.radar_sample else {
        o.radar_sample = Some(sample);
        return;
    };
    let interval = now - previous.time;
    if interval < 0.24 {
        return;
    }
    o.radar_sample = Some(sample);

    // Doppler must agree with the change in slant range. Use ego-compensated
    // Cartesian displacement for motion: a near static post can have a large
    // positive vRel + vEgo because the radar observes it at an oblique angle.
    let doppler = (sample.relative_speed + previous.relative_speed) * 0.5;
    let range_error = (sample.range - previous.range - doppler * interval).abs();
    let consistent = range_error <= 0.65 + 2.0 * interval;
    if o.moved && consistent && !o.range_consistent {
        o.range_recovered_t = Some(now);
    }
    o.range_consistent = consistent;
    let (previous_x, _) = ego.to_ego(previous.world_x, previous.world_y);
    let ground_speed = (m.x - previous_x) / interval;
    let min_ground_speed = if speed <= 1.0 { 0.45 } else { 1.5 };
    if o.range_consistent
        && ground_speed > min_ground_speed
        && (m.x >= 6. || m.speed.abs() < 0.5 * speed || o.moved || speed <= 1.0)
    {
        o.motion_time += interval;
        o.verified_travel = (o.verified_travel + ground_speed * interval).min(10.);
        let need_time = if ground_speed >= 4. { 0.24 } else { 0.48 };
        let need_travel = if speed <= 1.0 && ground_speed <= 1.5 {
            0.45
        } else {
            0.
        };
        o.moved |= o.motion_time >= need_time && o.verified_travel >= need_travel;
    } else {
        o.motion_time = 0.;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reflection_reservation_expires_with_the_original_radar_return() {
        let mut tracker = Tracker::default();
        let o = tracker.create(-4., 3.5, -3., 1.).unwrap();
        o.evidence.last_track_id = Some(11);
        o.evidence.last_radar_t = Some(1.0);
        o.side_reflection = Some((4.45, [4., 3.5, -3.]));
        let m = Measurement { id: 11, x: 3.8, y: 3.5, s: 3.8, d: 3.5, speed: -3., moving: true };

        assert!(follows_side_reflection(o, m, 4.49));
        assert!(!follows_side_reflection(o, m, 4.51));
    }

    #[test]
    fn a_continuous_body_return_is_recognized_in_left_center_and_right_lanes() {
        for y in [-3.5, 0., 3.5] {
            let mut tracker = Tracker::default();
            let o = tracker.create(3., y, -3., y / 3.5).unwrap();
            o.state = TrackState::Confirmed;
            o.same_track_streak = 3;
            o.evidence.last_track_id = Some(11);
            o.evidence.last_radar_t = Some(0.95);
            o.last_radar_motion = [3., y, -3.];
            let m = Measurement { id: 11, x: 7., y, s: 7., d: y, speed: -3., moving: true };

            assert!(is_recent_body_reflection(o, m, 1.0));
            assert!(!is_recent_body_reflection(o, Measurement { id: 12, ..m }, 1.0));
            assert!(!is_recent_body_reflection(o, Measurement { speed: 2., ..m }, 1.0));
            assert!(!is_recent_body_reflection(o, m, 1.5));
        }
    }

    #[test]
    fn slow_passenger_handoff_does_not_reserve_a_reused_radar_id() {
        let mut tracker = Tracker::default();
        let o = tracker.create(0., 3.5, -0.8, 1.).unwrap();
        o.state = TrackState::Confirmed;
        o.kind = VehicleKind::Car;
        o.in_rear_zone = true;
        o.just_crossed_origin = true;
        o.evidence.last_track_id = Some(11);
        o.evidence.last_radar_t = Some(0.9);
        o.last_radar_motion = [0.2, 3.5, -0.8];
        let m = Measurement { id: 11, x: 4., y: 3.5, s: 4., d: 3.5, speed: -0.8, moving: true };

        assert!(!starts_side_reflection(o, m, 1.0));
        o.kind = VehicleKind::Heavy;
        assert!(starts_side_reflection(o, m, 1.0));

        o.kind = VehicleKind::Unknown;
        o.v_s = -3.;
        let m = Measurement { speed: -3., ..m };
        assert!(starts_side_reflection(o, m, 1.0));
        assert!(!starts_side_reflection(o, m, 1.5));
        o.just_crossed_origin = false;
        o.s = -0.7;
        o.same_track_streak = 3;
        o.last_radar_motion[2] = -3.0;
        assert!(starts_side_reflection(o, m, 1.0));
    }
}
