//! Stock-navigation section time bank, with source odometer scale and end debounce.
use serde::{Deserialize, Serialize};
pub const DISTANCE_SCALE: f64 = 1.015;
#[derive(Default, Deserialize, Serialize)]
pub struct SectionAverage {
    pub active: bool,
    pub unlocked: bool,
    pub limit_kph: f64,
    pub start_time: f64,
    pub start_distance: f64,
    pub inactive_since: Option<f64>,
}
impl SectionAverage {
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn update(&mut self, section_active: bool, limit_kph: f64, now: f64, total_distance: f64) {
        if section_active && limit_kph > 0. {
            self.inactive_since = None;
            if !self.active || limit_kph != self.limit_kph {
                self.reset();
                self.active = true;
                self.limit_kph = limit_kph;
                self.start_time = now;
                self.start_distance = total_distance;
            }
        } else if self.active {
            if let Some(since) = self.inactive_since {
                if now - since >= 3. {
                    self.reset();
                }
            } else {
                self.inactive_since = Some(now);
            }
        }
    }
    pub fn unlock(&mut self) {
        if self.active {
            self.unlocked = true;
        }
    }
    pub fn lock(&mut self) {
        self.unlocked = false;
    }
    fn limit_ms(&self) -> f64 {
        1_f64.max(self.limit_kph / 3.6)
    }
    pub fn bank_seconds(&self, now: f64, total_distance: f64) -> f64 {
        if !self.active {
            return 0.;
        }
        (now - self.start_time)
            - (total_distance - self.start_distance) * DISTANCE_SCALE / self.limit_ms()
    }
    pub fn allowance_kph(&self, now: f64, total_distance: f64) -> f64 {
        if !self.unlocked {
            return 0.;
        }
        let bank = self.bank_seconds(now, total_distance);
        if bank <= 0.5 {
            return 0.;
        }
        let remaining = 1000. / self.limit_ms() - bank;
        if remaining <= 1000. / (250. / 3.6) {
            return 250.;
        }
        250_f64.min(1000. / remaining * 3.6)
    }
}

/// Raise cap in cluster km/h, including the safety factor. Only the planner
/// converts to road speed. An average at or above the base yields no cap:
/// the section never lowers the target below the base.
pub fn stock_cap(limit: f64, average: f64, factor: f64) -> Option<f64> {
    let base = limit * factor;
    if !(factor.is_finite()
        && factor > 0.
        && base.is_finite()
        && limit > 30.
        && limit < 255.
        && average > 0.
        && average < 511.
        && average.fract() == 0.)
    {
        return None;
    }
    let cap = (2. * base - average).min(base * 1.10);
    (cap.is_finite() && cap > base).then_some(cap)
}

#[derive(Clone, Copy, PartialEq)]
struct PassedEntry {
    path: u8,
    limit: f64,
    status_target: f64,
    event_target: f64,
}

fn has_forward_hazard(nav: &super::Navigation, controlled: bool) -> bool {
    let any_camera = nav.events.iter().any(|e| {
        e.kind == super::EventType::Camera
            && !e.cancelled
            && e.target.is_finite()
            && e.target >= nav.total_distance
            && !(controlled && e.speed == 30.)
    });
    if any_camera {
        return true;
    }
    nav.camera_policy.previews.iter().any(|preview| {
        if controlled && preview.speed == 30 && !preview.flagged && preview.kind <= 2 {
            return false;
        }
        preview.target.is_finite() && preview.target >= nav.total_distance
    })
}

fn passed_entry_matches(
    pe: PassedEntry,
    nav: &super::Navigation,
    input: &super::Input<'_>,
    output: &super::Output,
    path: Option<u8>,
    limit: f64,
) -> bool {
    let hda_fresh = !input.pt_timeout
        && input.hda_timestamp > 0
        && input
            .last_update
            .checked_sub(input.hda_timestamp)
            .is_some_and(|age| age <= super::POSITION_TIMEOUT_NS);
    let map_warn = input.hda.and_then(|h| h.get("MapSource")) == Some(&2.);
    let route_ok =
        nav.route_path == Some(pe.path) || (nav.route_state == 2 && nav.route_path.is_none());
    nav.mode == 1
        && route_ok
        && hda_fresh
        && map_warn
        && output.section_active
        && !output.school_zone
        && path == Some(pe.path)
        && limit == pe.limit
        && output.speed == pe.limit
        && output.speed_limit == pe.limit
        && nav.camera_speed == pe.limit
        && nav.camera_status_target == Some(pe.status_target)
        && pe.event_target < nav.total_distance
}

/// Keep the original path and point identities across route resets.
/// The section ends only on a new, valid zero. Relaxation requires normal
/// route evidence in mode 1 (without 2s 0x4B9 expiry), independent of legacy event retention.
#[derive(Default)]
pub struct StockSection {
    started: Option<u64>,
    path: Option<u8>,
    limit: f64,
    points: Vec<super::Event>,
    // Last published lower limits. Absolute odometer targets survive a route reset.
    protection: Vec<super::Event>,
    recovering_protection: bool,
    passed_entry: Option<PassedEntry>,
    // Last tracked point actually crossed, with the average before a route search.
    passed_points: Option<(PassedEntry, f64)>,
    last_position: u64,
    last_segment: u64,
    last_update: u64,
    invalid_position: bool,
    pub(super) disabled_at: u64,
    last_status: u64,
    last_profile: u64,
    reset: u64,
    normal: Option<u64>,
    recovered: bool,
    blocked: Option<&'static str>,
}

/// Route-search gate of one section, kept across a re-search on the same path.
#[derive(Clone, Copy)]
pub(super) struct RouteGate {
    started: Option<u64>,
    reset: u64,
    normal: Option<u64>,
    recovered: bool,
    blocked: Option<&'static str>,
    passed_entry: Option<PassedEntry>,
    passed_points: Option<(PassedEntry, f64)>,
}

impl StockSection {
    pub(super) fn route_gate(&self) -> RouteGate {
        RouteGate {
            started: self.started,
            reset: self.reset,
            normal: self.normal,
            recovered: self.recovered,
            blocked: self.blocked,
            passed_entry: self.passed_entry,
            passed_points: self.passed_points,
        }
    }

    /// Undo a route search that returned to the same section. A frame error
    /// or a different section since the search keeps the search in force.
    pub(super) fn restore_route_gate(&mut self, gate: RouteGate) -> bool {
        if self.blocked == Some("frame") || self.started != gate.started {
            return false;
        }
        self.reset = gate.reset;
        self.normal = gate.normal;
        self.recovered = gate.recovered;
        self.blocked = gate.blocked;
        self.passed_entry = gate.passed_entry;
        self.passed_points = gate.passed_points;
        true
    }

    pub(super) fn clear_protection(&mut self) {
        self.protection.clear();
        self.recovering_protection = false;
    }

    /// A live report for the same event may refine its offset in either
    /// direction. Never lengthen an existing approach or merge two live IDs.
    pub(super) fn protect(
        &mut self,
        distance: f64,
        limit: f64,
        controlled: bool,
        points: &mut Vec<super::Event>,
    ) -> bool {
        let live = points.len();
        self.protection
            .retain(|p| p.target > distance && !(controlled && p.speed == 30.));
        for event in points.iter_mut() {
            if let Some(index) = self.protection.iter().position(|p| {
                (event.id == p.id || self.recovering_protection)
                    && event.path == p.path
                    && event.speed == p.speed
                    && event.subtype == p.subtype
                    && (event.target - p.target).abs() < 20.
            }) {
                let prior = self.protection.swap_remove(index);
                event.target = event.target.min(prior.target);
            }
        }
        // Unmatched restrictions are never evidence for raising the cap.
        let retained = !self.protection.is_empty();
        self.recovering_protection &= retained;
        points.extend(self.protection.iter().cloned());
        self.protection
            .extend(points[..live].iter().filter(|e| e.speed < limit).cloned());
        if self.protection.len() > 32 {
            self.protection
                .sort_by(|a, b| a.target.total_cmp(&b.target));
            self.protection.truncate(32);
        }
        retained
    }

    /// Reject relaxation without altering legacy camera/section detection.
    pub fn guard_input(
        &mut self,
        input: &super::Input<'_>,
        status_len: usize,
        position_len: usize,
        profile_len: usize,
    ) {
        let bad = |stamp: u64, last: u64, len: usize| {
            stamp < last || stamp > input.last_update || ((stamp != 0 || len != 0) && len != 8)
        };
        self.invalid_position = bad(input.position_timestamp, self.last_position, position_len);
        if self.invalid_position
            || bad(input.hda_timestamp, self.last_status, status_len)
            || bad(input.profile_timestamp, self.last_profile, profile_len)
            || bad(
                input.segment_timestamp,
                self.last_segment,
                input.segment_size,
            )
            || input.last_update < self.last_update
        {
            self.invalid_position = true;
            self.blocked = Some("frame");
            self.recovered = false;
            self.normal = None;
            self.passed_entry = None;
            self.passed_points = None;
        }
        self.last_update = self.last_update.max(input.last_update);
        self.last_segment = self.last_segment.max(input.segment_timestamp);
        self.last_status = self.last_status.max(input.hda_timestamp);
    }

    pub(super) fn valid_end(&self, input: &super::Input<'_>, reset: u64) -> bool {
        !self.invalid_position
            && input.position.and_then(|p| p.get("POS_RANGE_AVG_SPEED")) == Some(&0.)
            && input.fresh_stock_signal(input.position_timestamp, reset)
            && input.position_timestamp > self.last_position
    }

    /// Discard section identities and any stale block, retaining monotonic floors.
    pub(super) fn clear_history(&mut self, input: &super::Input<'_>) {
        *self = Self {
            last_position: self.last_position.max(input.position_timestamp),
            last_status: self.last_status.max(input.hda_timestamp),
            last_profile: self.last_profile.max(input.profile_timestamp),
            last_segment: self.last_segment.max(input.segment_timestamp),
            last_update: self.last_update.max(input.last_update),
            ..Default::default()
        };
    }

    pub fn blocked(&self) -> Option<&'static str> {
        self.blocked
    }

    /// Invalidate passed-entry recovery evidence if any forward camera or preview
    /// hazard exists right before `clear_events` discards them.
    pub(super) fn note_pre_clear_hazards(&mut self, nav: &super::Navigation, controlled: bool) {
        if has_forward_hazard(nav, controlled) {
            self.passed_entry = None;
            self.passed_points = None;
        }
    }

    /// Invalidate passed-entry recovery evidence if a brand-new (unprocessed)
    /// `0x4BE` camera/preview hazard is discarded in the same cycle as a route reset.
    pub(super) fn note_discarded_profile(
        &mut self,
        profile: super::Profile,
        controlled: bool,
    ) -> bool {
        if profile.profile_type != 16 {
            return false;
        }
        let preview_hazard =
            super::speedcam::decode_camera_profile(profile.value, f64::from(profile.offset))
                .is_some_and(|(kind, speed, flagged)| {
                    !(controlled && speed == 30 && !flagged && kind <= 2)
                });
        let camera_hazard = matches!(
            profile.classify(),
            Some((super::EventType::Camera, speed, _)) if !(controlled && speed == 30.)
        );
        if preview_hazard || camera_hazard {
            self.passed_entry = None;
            self.passed_points = None;
        }
        preview_hazard || camera_hazard
    }

    pub(super) fn recovered_after_points(&self) -> bool {
        self.recovered && self.blocked.is_none() && self.passed_points.is_some()
    }

    fn has_valid_passed_entry(
        &self,
        nav: &super::Navigation,
        input: &super::Input<'_>,
        output: &super::Output,
    ) -> bool {
        self.passed_entry.is_some_and(|pe| {
            nav.route_state == 1
                && nav.route_path == Some(pe.path)
                && passed_entry_matches(pe, nav, input, output, self.path, self.limit)
        })
    }

    fn matching_camera(
        &self,
        nav: &super::Navigation,
        input: &super::Input<'_>,
        output: &super::Output,
    ) -> bool {
        let Some(normal) = self.normal else {
            return false;
        };
        let stamp = input.profile_timestamp;
        if stamp != nav.profile_timestamp
            || stamp <= self.last_profile
            || !input.fresh_stock_signal(stamp, normal)
        {
            return false;
        }
        let Some(profile) = input.profile.and_then(|v| super::Profile::decode(v).ok()) else {
            return false;
        };
        let Some((super::EventType::Camera, speed, subtype)) = profile.classify() else {
            return false;
        };
        if self.path != Some(profile.path) {
            return false;
        }
        let target = nav.total_distance + f64::from(profile.offset);
        if self.points.is_empty() {
            if nav.mode != 1 || !self.has_valid_passed_entry(nav, input, output) {
                return false;
            }
            let controlled = nav.controlled_access(input);
            if speed != self.limit || (controlled && speed == 30.) {
                return false;
            }
            return nav.events.iter().any(|e| {
                e.kind == super::EventType::Camera
                    && !e.cancelled
                    && e.path == profile.path
                    && e.speed == speed
                    && e.subtype == subtype
                    && e.target.is_finite()
                    && e.target > nav.total_distance + 1.
                    && (e.target - target).abs() < 20.
            });
        }
        // Same target tolerance as Navigation::add_event. Do not let a different
        // camera at the same limit stand in for a discarded nearer point.
        let same_point = |prior: &super::Event, new: &super::Event| {
            prior.path == new.path
                && prior.speed == new.speed
                && prior.subtype == new.subtype
                && (prior.target - new.target).abs() < 20.
        };
        nav.events.iter().any(|e| {
            e.kind == super::EventType::Camera
                && !e.cancelled
                && e.path == profile.path
                && e.speed == speed
                && e.subtype == subtype
                && e.target > nav.total_distance
                && (e.target - target).abs() < 20.
                && self.points.iter().any(|prior| same_point(prior, e))
                && self.points.iter().all(|prior| {
                    nav.events.iter().any(|new| {
                        new.kind == super::EventType::Camera
                            && !new.cancelled
                            && new.target > nav.total_distance
                            && same_point(prior, new)
                    })
                })
        })
    }

    pub(super) fn observe(
        &mut self,
        nav: &super::Navigation,
        input: &super::Input<'_>,
        output: &super::Output,
        enabled: bool,
    ) -> bool {
        if nav.route_state != 1 && !self.protection.is_empty() {
            self.recovering_protection = true;
        }
        // Do not clear the section history or use zero as an average while
        // card is waiting for another distinct position frame.
        if matches!(nav.section_warning, super::SectionWarning::FirstZero(_)) {
            return false;
        }
        if self.valid_end(input, nav.route_reset_timestamp) {
            // A fresh zero ends averaging, but cannot cancel a lower point
            // lost to a route reset. Repeated zeros must not restart its distance.
            let pending = self
                .recovering_protection
                .then(|| std::mem::take(&mut self.protection));
            self.clear_history(input);
            if let Some(points) = pending {
                self.protection = points;
                self.recovering_protection = true;
            }
            return false;
        }
        if self.blocked == Some("frame") {
            self.passed_entry = None;
            self.passed_points = None;
            self.last_profile = self.last_profile.max(input.profile_timestamp);
            self.last_position = self.last_position.max(input.position_timestamp);
            return false;
        }
        if let Some(pe) = self.passed_entry {
            if !passed_entry_matches(pe, nav, input, output, self.path, self.limit) {
                self.passed_entry = None;
            }
        }
        if self.started.is_none() && !output.section_active {
            self.last_position = self.last_position.max(input.position_timestamp);
            self.last_profile = self.last_profile.max(input.profile_timestamp);
            return false;
        }
        // An initial route search has no established path to invalidate.
        if self.path.is_none() && nav.route_state >= 2 {
            return false;
        }
        let upcoming = |event: &&super::Event| {
            event.kind == super::EventType::Camera
                && Some(event.path) == nav.route_path
                && !event.cancelled
                && event.target.is_finite()
                && event.target >= nav.total_distance
        };
        let map_warn = input.hda.and_then(|h| h.get("MapSource")) == Some(&2.);
        let status = input.hda_timestamp >= self.last_status
            && input.fresh_stock_signal(input.hda_timestamp, nav.route_reset_timestamp)
            && input
                .hda
                .and_then(|h| h.get("SPEED_LIMIT"))
                .is_some_and(|v| *v > 30. && *v < 255.)
            && (!map_warn
                || (nav.camera_status_target.is_some_and(f64::is_finite)
                    && output.speed_limit_distance.is_finite()
                    && output.speed_limit_distance > 0.));
        let reset = nav.route_reset_timestamp;
        if reset > self.reset && self.started.is_some_and(|start| reset >= start) {
            self.reset = reset;
            self.normal = None;
            self.recovered = false;
            self.blocked = Some("route");
        }
        let normal_path = self.path.is_some()
            && nav.route_state == 1
            && nav.route_path == self.path
            && nav.segment_timestamp > self.reset
            && nav.segment_timestamp <= input.last_update;
        let average = input.stock_average(self.limit, 0);
        let valid_section = status
            && output.section_active
            && output.speed == self.limit
            && input.position_timestamp >= self.last_position
            && input.position_timestamp > self.reset
            && average.is_some();
        // Freeze the last normal average throughout the search, including repeated
        // 0x4B9 announcements. A sequence of small changes cannot bridge a jump.
        let searching = self.reset != 0 && !self.recovered;
        if let Some((point, before)) = self.passed_points {
            if !enabled
                || !passed_entry_matches(point, nav, input, output, self.path, self.limit)
                || !matches!(nav.route_state, 1 | 2)
                || !average.is_some_and(|v| (v - before).abs() <= 3.)
                || has_forward_hazard(nav, nav.controlled_access(input))
            {
                self.passed_points = None;
            } else if !searching {
                self.passed_points = average.map(|v| (point, v));
            }
        }
        if searching {
            if !normal_path {
                self.normal = None;
            } else {
                self.normal.get_or_insert(nav.segment_timestamp);
                let passed = self.blocked == Some("route")
                    && self.points.is_empty()
                    && self.passed_points.is_some()
                    && self.protection.is_empty()
                    && output.speed_limit_distance == 1.;
                if enabled && valid_section && (passed || self.matching_camera(nav, input, output))
                {
                    self.recovered = true;
                    self.blocked = None;
                }
            }
        } else if self.blocked.is_none() {
            self.blocked = if nav.route_state >= 2
                || (self.path.is_some() && nav.route_path != self.path)
                || (self.recovered && !normal_path)
            {
                Some("route")
            } else if !status || (self.recovered && !valid_section) {
                Some("status")
            } else if self.points.iter().any(|p| {
                p.target >= nav.total_distance
                    && !nav.events.iter().filter(upcoming).any(|e| e.id == p.id)
            }) {
                Some("point")
            } else {
                None
            };
        }
        self.last_status = self.last_status.max(input.hda_timestamp);
        self.last_position = self.last_position.max(input.position_timestamp);
        self.last_profile = self.last_profile.max(input.profile_timestamp);
        if self.blocked.is_some() {
            if has_forward_hazard(nav, nav.controlled_access(input)) {
                self.passed_entry = None;
            }
            return false;
        }
        // Disappearance or cancellation alone is never a pass. The odometer
        // must have crossed every previously tracked target on the same path.
        if !self.points.is_empty()
            && enabled
            && valid_section
            && normal_path
            && !nav.events.iter().any(|e| upcoming(&e))
            && self
                .points
                .iter()
                .all(|p| p.target < nav.total_distance && p.speed == self.limit)
            && !has_forward_hazard(nav, nav.controlled_access(input))
        {
            if let (Some(last), Some(status_target), Some(avg)) = (
                self.points
                    .iter()
                    .max_by(|a, b| a.target.total_cmp(&b.target)),
                nav.camera_status_target,
                average,
            ) {
                let point = PassedEntry {
                    path: last.path,
                    limit: self.limit,
                    status_target,
                    event_target: last.target,
                };
                if passed_entry_matches(point, nav, input, output, self.path, self.limit) {
                    self.passed_points = Some((point, avg));
                }
            }
        }
        self.points.clear();
        self.points
            .extend(nav.events.iter().filter(upcoming).cloned());
        self.path = nav.route_path;
        // Only resets since the first confirmed path can invalidate this section.
        if self.path.is_some() {
            self.started.get_or_insert(input.last_update);
        }
        // The HDA warning can temporarily replace both output speeds with
        // a standalone camera limit. Keep the section identity until a fresh zero.
        if output.section_active && self.limit == 0. {
            self.limit = output.speed;
        }
        if nav.mode == 1 && enabled && nav.virtual_1m_floor {
            if let (Some(path), Some(status_target), Some(event)) = (
                self.path,
                nav.camera_status_target,
                nav.camera_event.as_ref(),
            ) {
                if nav.passed_status_matches()
                    && event.target.is_finite()
                    && event.kind == super::EventType::Camera
                    && !event.cancelled
                    && event.path == path
                    && event.speed == self.limit
                    && output.speed_limit == self.limit
                    && nav.camera_speed == self.limit
                    && nav.camera_target == Some(event.target)
                    && event.target < nav.total_distance
                {
                    self.passed_entry = Some(PassedEntry {
                        path,
                        limit: self.limit,
                        status_target,
                        event_target: event.target,
                    });
                }
            }
        }
        self.limit == output.speed
    }
}

#[cfg(test)]
mod tests {
    use super::super::{
        policy::{Config, Context, Policy},
        EventType, Input, Navigation, Output, Values,
    };
    use super::*;
    use openpilot_cereal::car_capnp::car_state::{self, button_event::Type};

    fn config() -> Config {
        Config {
            mobile_decel: true,
            skip_box: true,
            skip_mobile: true,
            skip_unknown: true,
            cancel_bump: false,
            bump_decel: true,
            bump_speed: 25.,
            bump_time: 1.,
            bump_end: 2.,
            decel_rate: 0.5,
            section_control: true,
            safety_factor: 1.05,
            long_press: 2,
        }
    }
    fn context() -> Context {
        Context {
            accel_rising: false,
            gas_tap: false,
            engaged: true,
            cruise_kph: 90.,
            v_ego: 20.,
            cluster_ratio: 1.,
        }
    }
    fn input<'a>(hda: &'a Values, pos: &'a Values) -> Input<'a> {
        Input {
            hda: Some(hda),
            position: Some(pos),
            segment: None,
            profile: None,
            status: None,
            segment_size: 8,
            profile_timestamp: 100,
            position_timestamp: 100,
            segment_timestamp: 100,
            hda_timestamp: 100,
            status_timestamp: 0,
            last_update: 100,
            pt_timeout: false,
            forward_motion: true,
            alt_timeout: false,
            hda_size: 0,
            status_size: 0,
            metric: true,
        }
    }
    fn signals() -> (Values, Values) {
        (
            Values::from([("SPEED_LIMIT".into(), 70.), ("MapSource".into(), 2.)]),
            Values::from([("POS_RANGE_AVG_SPEED".into(), 70.)]),
        )
    }
    fn scene() -> (Navigation, Output) {
        let mut nav = Navigation::with(false, false, 6.1, 1, false);
        nav.route_path = Some(8);
        nav.route_state = 1;
        nav.segment_timestamp = 100;
        nav.profile_timestamp = 100;
        nav.add_event(EventType::Camera, 70., 0, 10);
        nav.add_event(EventType::Camera, 70., 0, 2006);
        nav.camera_event = Some(nav.events[1].clone());
        nav.camera_target = Some(2006.);
        nav.camera_status_target = Some(2006.);
        nav.total_distance = 11.;
        nav.virtual_1m_floor = false;
        let o = Output {
            active: true,
            section_active: true,
            speed: 70.,
            speed_limit: 70.,
            speed_limit_distance: 1995.,
            ..Default::default()
        };
        (nav, o)
    }
    fn read(
        nav: &mut Navigation,
        i: &Input<'_>,
        o: &Output,
        cfg: &Config,
        camera: bool,
    ) -> (f64, bool, u32) {
        let mut msg = capnp::message::Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder<'_>>();
        nav.publish_section(i, o, cfg, camera, cs.reborrow())
            .unwrap();
        let r = cs.into_reader();
        (
            r.get_vehicle_navi_section_cap(),
            r.get_vehicle_navi_exclude_virtual1m(),
            r.get_vehicle_navi_camera_points().unwrap().len(),
        )
    }

    #[test]
    fn section_exit_requires_two_distinct_zeros_and_keeps_the_next_camera() {
        for next in [None, Some(70.), Some(50.)] {
            let (h, mut pos) = signals();
            let mut nav = Navigation::with(false, false, 6., 1, false);
            nav.route_path = Some(8);
            nav.route_state = 1;
            nav.segment_timestamp = 100;
            nav.profile_timestamp = 100;
            nav.add_event(EventType::Camera, 70., 0, 420);
            let mut policy = Policy::default();
            let cfg = config();
            // A nonzero sample between zeros cancels the first candidate.
            for (tick, stamp, avg) in [
                (100, 100, 70.),
                (110, 110, 0.),
                (120, 110, 0.),
                (130, 130, 65.),
                (140, 140, 0.),
                (150, 140, 0.),
                (160, 160, 0.),
                (170, 170, 0.),
                (180, 180, 0.),
                (190, 190, 0.),
            ] {
                if tick == 110 {
                    nav.total_distance = 800.;
                    if let Some(speed) = next {
                        nav.add_event(EventType::Camera, speed, 0, 250);
                    }
                }
                pos.insert("POS_RANGE_AVG_SPEED".into(), avg);
                let mut i = input(&h, &pos);
                i.position_timestamp = stamp;
                i.hda_timestamp = tick;
                i.last_update = tick;
                nav.stock_section.guard_input(&i, 8, 8, 8);
                let mut o = Output {
                    speed_limit: 70.,
                    ..Default::default()
                };
                let warning = tick != 180;
                let camera = nav.update_events(&i, &mut o, warning, true).unwrap() || warning;
                let c = Context {
                    gas_tap: tick == 160,
                    accel_rising: tick == 170,
                    ..context()
                };
                let camera = policy
                    .camera(&mut nav, &o, camera, (warning, 70.), c, &cfg)
                    .unwrap();
                nav.speed_limit(&mut o, &i, camera, 0., false);
                let (cap, _, points) = read(&mut nav, &i, &o, &cfg, camera);
                assert_eq!(o.section_active, tick < 160);
                if tick < 160 {
                    assert!(nav.camera_event.is_some());
                    assert_eq!(nav.stock_section.started, Some(100));
                    if avg == 0. {
                        assert_eq!(cap, 0.);
                        assert_eq!(points, u32::from(next.is_some()));
                    }
                } else if tick < 180 {
                    assert!(
                        !policy.input_consumed && !policy.gas_consumed && !policy.accel_swallow
                    );
                    assert!(nav.camera_event.is_none());
                    assert!(nav.stock_section.started.is_none());
                    assert_eq!(o.active, next.is_some());
                    assert_eq!(
                        o.speed_limit_distance,
                        if next.is_some() { 250. } else { 0. }
                    );
                    assert_eq!(o.speed_limit, next.unwrap_or(70.));
                } else if tick == 190 {
                    assert_eq!(nav.camera_status_target, Some(1220.));
                    assert!(nav.section_warning != super::super::SectionWarning::Passed);
                }
            }
        }
    }

    #[test]
    fn section_exit_does_not_retire_an_unconfirmed_or_forward_warning() {
        for case in [
            "disabled", "ahead", "updated", "new", "missing", "timeout", "bad_dlc",
        ] {
            let (h, mut pos) = signals();
            let mut nav = Navigation::with(false, false, 6., 1, false);
            nav.add_event(EventType::Camera, 70., 0, 420);
            let mut o = Output {
                speed_limit: 70.,
                ..Default::default()
            };
            nav.update_events(&input(&h, &pos), &mut o, true, true)
                .unwrap();
            nav.total_distance = if case == "ahead" { 419. } else { 800. };
            pos.insert("POS_RANGE_AVG_SPEED".into(), 0.);
            for tick in [110, 120] {
                let mut i = input(&h, &pos);
                i.last_update = tick;
                i.position_timestamp = tick;
                match case {
                    "updated" => nav.events[0].target = 1000.,
                    "new" => o.speed_limit = 80.,
                    "missing" => i.position = None,
                    "timeout" => i.pt_timeout = true,
                    _ => {}
                }
                nav.stock_section
                    .guard_input(&i, 8, if case == "bad_dlc" { 4 } else { 8 }, 8);
                nav.update_events(&i, &mut o, true, case != "disabled")
                    .unwrap();
                nav.speed_limit(&mut o, &i, true, 0., false);
                assert!(!o.section_active, "{case}");
                assert!(o.speed_limit_distance > 0., "{case}");
            }
        }
    }

    #[test]
    fn nav779_reset_dropout_and_distance_bound() {
        let (h, p) = signals();
        let (mut nav, mut o) = scene();
        let mut i = input(&h, &p);
        nav.add_event(EventType::Camera, 60., 0, 30);
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (77., false, 2));
        nav.route_state = 2;
        nav.route_reset_timestamp = 101;
        nav.route_path = None;
        nav.clear_events();
        o.section_active = false;
        o.active = false;
        for (t, delta) in [(101, 0.), (102, 15.), (103, 29.5), (104, 30.)] {
            nav.total_distance = 11. + delta;
            i.last_update = t;
            let mut msg = capnp::message::Builder::new_default();
            let mut cs = msg.init_root::<car_state::Builder<'_>>();
            nav.publish_section(&i, &o, &config(), false, cs.reborrow())
                .unwrap();
            let r = cs.into_reader();
            assert_eq!(r.get_vehicle_navi_section_cap(), 0.);
            assert!(!r.get_vehicle_navi_exclude_virtual1m());
            let list = r.get_vehicle_navi_camera_points().unwrap();
            assert_eq!(list.len(), u32::from(delta < 30.));
            if delta < 30. {
                assert_eq!(list.get(0).get_speed_limit(), 60.);
                assert_eq!(f64::from(list.get(0).get_distance()), 30. - delta);
            }
        }
    }

    #[test]
    fn nav779_replacement_cannot_extend_original_target() {
        let mut stock = super::StockSection::default();
        let (mut nav, _) = scene();
        nav.add_event(EventType::Camera, 60., 0, 30);
        let event = nav.events.iter().find(|e| e.speed == 60.).unwrap().clone();
        let mut points = vec![event.clone()];
        assert!(!stock.protect(11., 70., false, &mut points));
        let mut farther = vec![super::super::Event {
            target: 51.,
            ..event.clone()
        }];
        assert!(!stock.protect(16., 70., false, &mut farther));
        assert_eq!(farther.len(), 1);
        assert_eq!(farther[0].target - 16., 25.);
        let mut closer = vec![super::super::Event {
            target: 37.,
            ..event
        }];
        assert!(!stock.protect(17., 70., false, &mut closer));
        assert_eq!(closer[0].target - 17., 20.);
        assert!(!stock.protect(37., 70., false, &mut Vec::new()));
    }

    #[test]
    fn nav779_r2_zero_during_reset_clears_average_only() {
        let (h, p) = signals();
        let zero = Values::from([("POS_RANGE_AVG_SPEED".into(), 0.)]);
        for off in [false, true] {
            let (mut nav, mut o) = scene();
            let mut i = input(&h, &p);
            let mut cfg = config();
            nav.add_event(EventType::Camera, 60., 0, 30);
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 2));
            nav.route_state = 2;
            nav.route_reset_timestamp = 101;
            nav.route_path = None;
            nav.clear_events();
            o.active = false;
            o.section_active = false;
            i.last_update = 101;
            assert_eq!(read(&mut nav, &i, &o, &cfg, false), (0., false, 1));
            i.position = Some(&zero);
            for (t, delta) in [(102, 0.2), (103, 1.), (104, 29.5), (105, 30.)] {
                if t == 103 {
                    nav.route_state = 1;
                    nav.route_path = Some(8);
                    nav.segment_timestamp = t;
                }
                i.position_timestamp = t;
                i.last_update = t;
                nav.total_distance = 11. + delta;
                cfg.section_control = !(off && t == 103);
                let present = delta < 30. && (!off || t < 103);
                assert_eq!(
                    read(&mut nav, &i, &o, &cfg, false),
                    (0., false, u32::from(present))
                );
                assert!(nav.stock_section.started.is_none());
                if present {
                    let point = &nav.stock_section.protection[0];
                    assert_eq!(point.speed, 60.);
                    assert!((point.target - nav.total_distance - (30. - delta)).abs() < 1e-6);
                }
            }
        }
    }

    #[test]
    fn nav779_r2_same_id_shift_preserves_cap_and_distinct_points() {
        let (h, p) = signals();
        let (mut nav, o) = scene();
        let i = input(&h, &p);
        nav.add_event(EventType::Camera, 60., 0, 1500);
        nav.add_event(EventType::Camera, 60., 0, 1530);
        for tick in 0..5000 {
            if tick == 100 {
                nav.events
                    .iter_mut()
                    .find(|e| e.speed == 60.)
                    .unwrap()
                    .target += 1.;
            }
            assert_eq!(read(&mut nav, &i, &o, &config(), true), (77., false, 3));
            assert_eq!(nav.stock_section.protection.len(), 2);
            assert_eq!(nav.stock_section.protection[0].target, 1511.);
            assert_eq!(nav.stock_section.protection[1].target, 1541.);
            nav.total_distance += 19.444 * 0.01;
        }
    }

    #[test]
    fn nav779_reject_forward_or_unmatched_status() {
        let (h, p) = signals();
        for (status, passed_entry_recorded) in
            [(427., false), (11., false), (9., true), (-40., false)]
        {
            let (mut nav, mut o) = scene();
            nav.camera_event = Some(nav.events[0].clone());
            nav.camera_target = Some(10.);
            nav.camera_speed = 70.;
            nav.camera_status_target = Some(status);
            nav.virtual_1m_floor = true;
            o.speed_limit_distance = 1.;
            let result = read(&mut nav, &input(&h, &p), &o, &config(), true);
            assert_eq!(
                result,
                (if status < nav.total_distance { 77. } else { 0. }, false, 1)
            );
            assert_eq!(
                nav.stock_section.passed_entry.is_some(),
                passed_entry_recorded
            );
        }
    }

    #[test]
    fn passed_warning_without_points_requires_fresh_matching_section() {
        let (mut h, mut p) = signals();
        let (mut nav, mut o) = scene();
        nav.events.clear();
        nav.camera_target = None;
        nav.camera_event = None;
        nav.camera_status_target = Some(9.);
        nav.camera_speed = 110.;
        o.speed = 110.;
        o.speed_limit = 110.;
        o.speed_limit_distance = 1.;
        h.insert("SPEED_LIMIT".into(), 110.);
        p.insert("POS_RANGE_AVG_SPEED".into(), 89.);
        let cfg = config();
        let mut i = input(&h, &p);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (115.5 * 1.10, false, 0));
        i.forward_motion = false;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true).0, 0.);
        i.forward_motion = true;
        nav.camera_status_target = Some(nav.total_distance + 0.5);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true).0, 0.);
        nav.camera_status_target = Some(9.);
        // Both output speeds can follow the new HDA camera warning.
        h.insert("SPEED_LIMIT".into(), 100.);
        nav.camera_speed = 100.;
        o.speed = 100.;
        o.speed_limit = 100.;
        for _ in 0..2 {
            assert_eq!(read(&mut nav, &input(&h, &p), &o, &cfg, true).0, 0.);
        }
        h.insert("SPEED_LIMIT".into(), 110.);
        nav.camera_speed = 110.;
        o.speed = 110.;
        o.speed_limit = 110.;
        let mut i = input(&h, &p);
        i.last_update += super::super::POSITION_TIMEOUT_NS;
        i.hda_timestamp = i.last_update;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true).0, 115.5 * 1.10);
        i.last_update += 1;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true).0, 0.);
    }

    #[test]
    fn boot_route_search_does_not_latch_or_require_a_missing_profile_at_one_meter() {
        let (mut h, mut p) = signals();
        h.insert("SPEED_LIMIT".into(), 100.);
        p.insert("POS_RANGE_AVG_SPEED".into(), 103.);
        let (mut nav, mut o) = scene();
        nav.events.clear();
        nav.camera_event = None;
        nav.camera_target = None;
        nav.camera_status_target = Some(9.);
        nav.camera_speed = 100.;
        o.speed = 100.;
        o.speed_limit = 100.;
        o.speed_limit_distance = 1.;
        nav.route_state = 0;
        nav.route_path = None;
        nav.profile_timestamp = 0;
        let mut i = input(&h, &p);
        i.profile_timestamp = 0;
        nav.segment_timestamp = 0;
        i.segment_timestamp = 0;
        i.segment_size = 0;
        nav.stock_section.guard_input(&i, 8, 8, 0);
        assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 0.);
        nav.route_state = 2;
        nav.route_reset_timestamp = 101;
        nav.segment_timestamp = 101;
        i.segment_timestamp = 101;
        i.segment_size = 8;
        i.last_update = 101;
        nav.stock_section.guard_input(&i, 8, 8, 0);
        assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 0.);
        assert_eq!(nav.stock_section.blocked(), None);
        i.last_update += 8_000_000;
        i.hda_timestamp = i.last_update;
        i.position_timestamp = i.last_update;
        i.segment_timestamp = i.last_update;
        nav.segment_timestamp = i.last_update;
        nav.route_path = Some(8);
        nav.route_state = 1;
        for _ in 0..3 {
            nav.stock_section.guard_input(&i, 8, 8, 0);
            assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 107.);
            assert_eq!(nav.stock_section.blocked(), None);
            i.last_update += 10_000_000;
        }
        o.speed_limit_distance = 2.;
        assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 0.);
    }

    #[test]
    fn stock_average_bounds() {
        for (limit, avg, expected) in [
            (100., 98., 112.),
            (100., 99., 111.),
            (100., 100., 110.),
            (100., 101., 109.),
            (100., 103., 107.),
            (100., 104., 106.),
            (100., 90., 115.5),
            (110., 90., 127.05),
        ] {
            assert!((stock_cap(limit, avg, 1.05).unwrap() - expected).abs() < 1e-9);
        }
        // An average at or above the base never yields a lower cap.
        for (limit, avg) in [(100., 105.), (100., 107.), (100., 120.), (110., 130.)] {
            assert_eq!(stock_cap(limit, avg, 1.05), None);
        }
        assert_eq!(stock_cap(100., 105., 0.95), None);
        assert!((stock_cap(100., 85., 0.95).unwrap() - 104.5).abs() < 1e-9);
        for avg in [0., 511., f64::NAN, 70.5] {
            assert_eq!(stock_cap(70., avg, 1.05), None);
        }
    }
    #[test]
    fn disabled_outside_and_controlled_access() {
        let (mut h, p) = signals();
        h.insert("LinkClass".into(), 1.);
        let i = input(&h, &p);
        let (mut nav, mut o) = scene();
        let mut cfg = config();
        let mut policy = Policy::default();
        cfg.section_control = false;
        policy.section(&nav, &mut o, context(), false, &cfg);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        assert_eq!((o.speed, o.speed_limit_distance), (70., 1995.));
        cfg.section_control = true;
        let (mut nav, mut o) = scene();
        o.section_active = false;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        o.section_active = true;
        nav.add_event(EventType::Camera, 30., 0, 30);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
        o.speed_limit = 30.;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
    }
    #[test]
    fn cancelled_or_suppressed_cameras_stay_suppressed() {
        let (h, p) = signals();
        for (kind, mobile, consume) in [(2, true, true), (3, true, true), (3, false, false)] {
            let (mut nav, mut o) = scene();
            o.section_active = false;
            let mut cfg = config();
            cfg.mobile_decel = mobile;
            let mut policy = Policy::default();
            nav.camera_policy
                .add_preview((15 << 4) | kind, 427., nav.total_distance);
            let mut c = context();
            c.accel_rising = true;
            let camera = policy
                .camera(&mut nav, &o, true, (true, 70.), c, &cfg)
                .unwrap();
            assert!(!camera);
            assert_eq!(policy.input_consumed, consume);
            for active in [true, false] {
                o.section_active = active;
                assert_eq!(
                    read(&mut nav, &input(&h, &p), &o, &cfg, camera),
                    (0., false, 0)
                );
            }
        }
    }
    #[test]
    fn genuine_close_or_unmatched_warning_survives() {
        let (h, p) = signals();
        let i = input(&h, &p);
        for distance in [0., 0.5, 1., 20., -5.] {
            for matched in [true, false] {
                let (mut nav, mut o) = scene();
                let target = nav.total_distance + distance;
                nav.camera_status_target = Some(target);
                nav.camera_target = matched.then_some(target);
                if let Some(event) = nav.camera_event.as_mut() {
                    event.target = target;
                }
                nav.speed_limit(&mut o, &i, true, 0., false);
                assert_eq!(o.speed_limit_distance, distance.max(1.));
                let (cap, exclude, _) = read(&mut nav, &i, &o, &config(), true);
                assert!(!exclude);
                if distance <= 1. {
                    assert_eq!(cap, 0.);
                }
            }
        }
    }
    #[test]
    fn r5_no_lock_and_buttons_pass_through() {
        let (h, p) = signals();
        let i = input(&h, &p);
        let (mut nav, mut o) = scene();
        let cfg = config();
        let mut pol = Policy::default();
        pol.section(&nav, &mut o, context(), false, &cfg);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
        for gas in [false, true] {
            let decel_down = vec![(true, Type::DecelCruise)];
            let decel_up = vec![(false, Type::DecelCruise)];
            assert_eq!(pol.filter_buttons(decel_down.clone(), false), decel_down);
            pol.section(&nav, &mut o, context(), true, &cfg);
            assert_eq!(pol.filter_buttons(decel_up.clone(), true), decel_up);
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
            let c = Context {
                gas_tap: gas,
                accel_rising: !gas,
                ..context()
            };
            assert!(pol
                .camera(&mut nav, &o, true, (true, 70.), c, &cfg)
                .unwrap());
            pol.section(&nav, &mut o, c, false, &cfg);
            assert!(!pol.input_consumed && !pol.gas_consumed && !pol.accel_swallow);
            let accel = vec![(true, Type::AccelCruise), (false, Type::AccelCruise)];
            assert_eq!(pol.filter_buttons(accel.clone(), false), accel);
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
        }
        assert_eq!((o.speed, o.speed_limit_distance), (70., 1995.));
    }
    #[test]
    fn r5_overlap_camera_and_bump_do_not_consume_or_release() {
        let (h, p) = signals();
        let i = input(&h, &p);
        for (kind, mobile) in [(2, true), (3, true), (3, false)] {
            let (mut nav, mut o) = scene();
            let mut cfg = config();
            cfg.mobile_decel = mobile;
            cfg.cancel_bump = true;
            nav.camera_policy
                .add_preview((15 << 4) | kind, 427., nav.total_distance);
            nav.add_event(EventType::Bump, 0., 0, 50);
            let mut pol = Policy::default();
            for c in [
                Context {
                    accel_rising: true,
                    ..context()
                },
                Context {
                    gas_tap: true,
                    ..context()
                },
            ] {
                let camera = pol
                    .camera(&mut nav, &o, true, (true, 70.), c, &cfg)
                    .unwrap();
                pol.bump(&mut nav, &mut o, c, &cfg);
                pol.section(&nav, &mut o, c, false, &cfg);
                assert_eq!(camera, mobile);
                assert!(!pol.input_consumed && !pol.gas_consumed && !pol.accel_swallow);
                assert_eq!(o.bump_distance, 50.);
                assert!(nav
                    .events
                    .iter()
                    .any(|e| e.kind == EventType::Bump && !e.cancelled));
                if !mobile {
                    assert_eq!(read(&mut nav, &i, &o, &cfg, camera), (0., false, 0));
                }
            }
        }
    }
    #[test]
    fn malformed_and_stale_frames_cannot_relax() {
        let (h, mut p) = signals();
        let (mut nav, o) = scene();
        let mut i = input(&h, &p);
        i.position_timestamp = 0;
        i.hda_timestamp = 0;
        i.profile_timestamp = 0;
        nav.stock_section.guard_input(&i, 0, 0, 0);
        assert_eq!(nav.stock_section.blocked(), None);
        let i = input(&h, &p);
        nav.stock_section.guard_input(&i, 8, 4, 8);
        assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 0.);
        assert_eq!(nav.stock_section.blocked(), Some("frame"));
        assert!(i.position.is_some());
        p.insert("POS_RANGE_AVG_SPEED".into(), 0.);
        let mut i = input(&h, &p);
        i.last_update = 110;
        i.position_timestamp = 110;
        nav.stock_section.guard_input(&i, 8, 8, 8);
        read(&mut nav, &i, &o, &config(), true);
        assert_eq!(nav.stock_section.blocked(), None);
        i.position_timestamp = 109;
        nav.stock_section.guard_input(&i, 8, 8, 8);
        assert_eq!(nav.stock_section.blocked(), Some("frame"));
        let (mut nav, o) = scene();
        let (h, p) = signals();
        let mut i = input(&h, &p);
        i.last_update = 3_000_000_000;
        i.hda_timestamp = i.last_update;
        i.position_timestamp = i.last_update;
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (77., false, 1));
        nav.mode = 2;
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (0., false, 0));
        nav.mode = 1;
        nav.events.clear();
        i.last_update = 100;
        i.hda_timestamp = 100;
        i.position_timestamp = 100;
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (0., false, 0));
    }

    #[test]
    fn r6_mode1_no_2s_route_expiry_and_boundaries() {
        let (h, p) = signals();
        let cfg = config();

        // 1. Time boundary: mode 1 allows 0x4B9 age > 2s (even 60s) when 0x4A3/0x4B4 are fresh.
        let (mut nav, o) = scene();
        let mut i = input(&h, &p);
        i.last_update = 60_000_000_100;
        i.hda_timestamp = i.last_update;
        i.position_timestamp = i.last_update;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));

        // 2. Mode 2/3 regression: 0x4B9 age > 2s still blocked in mode 2 and mode 3.
        for mode in [2, 3] {
            let (mut nav, o) = scene();
            nav.mode = mode;
            let mut i = input(&h, &p);
            i.last_update = 2_000_000_101;
            i.hda_timestamp = i.last_update;
            i.position_timestamp = i.last_update;
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        }

        // 3. Route missing (0x4B9 never received) or future timestamp blocked in mode 1.
        let (mut nav, o) = scene();
        nav.segment_timestamp = 0;
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &cfg, true),
            (0., false, 0)
        );
        let (mut nav, o) = scene();
        nav.segment_timestamp = 200;
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &cfg, true),
            (0., false, 0)
        );

        // 4. Route loss (route_state=0) & recalculation (route_state=2) blocked in mode 1.
        for state in [0u8, 2u8] {
            let (mut nav, o) = scene();
            nav.route_state = state;
            if state == 2 {
                nav.route_reset_timestamp = 150;
                nav.route_path = None;
            }
            let mut i = input(&h, &p);
            i.last_update = 200;
            i.hda_timestamp = 200;
            i.position_timestamp = 200;
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        }

        // 5. Path change mid-section blocked in mode 1.
        let (mut nav, o) = scene();
        let i = input(&h, &p);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
        nav.route_path = Some(9);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 6. Other signal expiry (0x4B4 position or 0x4A3 HDA > 2s) still blocked in mode 1.
        for stale_pos in [true, false] {
            let (mut nav, o) = scene();
            let mut i = input(&h, &p);
            i.last_update = 2_000_000_101;
            if stale_pos {
                i.hda_timestamp = i.last_update;
                i.position_timestamp = 100;
            } else {
                i.hda_timestamp = 100;
                i.position_timestamp = i.last_update;
            }
            let r = read(&mut nav, &i, &o, &cfg, true);
            assert_eq!(r.0, 0.);
            assert!(!r.1);
        }
    }
    #[test]
    fn route_recovery_needs_both_original_points() {
        let (h, p) = signals();
        let mut i = input(&h, &p);
        let (mut nav, o) = scene();
        nav.add_event(EventType::Camera, 60., 0, 30);
        let cfg = config();
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 2));
        nav.route_reset_timestamp = 101;
        nav.route_state = 2;
        nav.route_path = None;
        nav.clear_events();
        i.last_update = 101;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 1));
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 102;
        for (t, speed, d) in [(103, 70, 1995), (104, 60, 30)] {
            let profile = Values::from([
                ("PROLONG_PATH_INDEX".into(), 8.),
                ("PROLONG_PROFILE_TYPE".into(), 16.),
                ("PROLONG_VALUE".into(), f64::from((speed / 5 + 1) << 4)),
                ("PROLONG_OFFSET".into(), f64::from(d)),
            ]);
            let mut i = input(&h, &p);
            i.profile = Some(&profile);
            i.last_update = t;
            i.hda_timestamp = t;
            i.position_timestamp = t;
            i.profile_timestamp = t;
            nav.profile_timestamp = t;
            nav.add_event(EventType::Camera, f64::from(speed), 0, d);
            nav.camera_target = Some(nav.total_distance + f64::from(d));
            nav.virtual_1m_floor = false;
            let mut o = o.clone();
            o.speed_limit_distance = f64::from(d);
            assert_eq!(
                read(&mut nav, &i, &o, &cfg, true).0,
                if t == 104 { 77. } else { 0. }
            );
        }
    }

    #[test]
    fn section_dropout_keeps_only_original_camera_path() {
        let (h, p) = signals();
        for warn in [true, false] {
            let (mut nav, mut o) = scene();
            let mut i = input(&h, &p);
            i.position = None;
            i.position_timestamp = 0;
            nav.clear_events();
            nav.speed_zone_active = true;
            nav.speed_zone_speed = 70.;
            nav.stock_section.guard_input(&i, 8, 0, 8);
            let camera = nav.update_events(&i, &mut o, warn, true).unwrap() || warn;
            nav.speed_limit(&mut o, &i, camera, 0., false);
            assert_eq!(o.section_active, warn);
            assert_eq!(o.speed_limit_distance > 0., warn);
            assert_eq!(read(&mut nav, &i, &o, &config(), camera), (0., false, 0));
        }
    }
    #[test]
    fn r3_unmatched_previews_and_ambiguous_paths_block_relaxation() {
        let (h, p) = signals();
        let i = input(&h, &p);
        for kind in [3, 512] {
            let (mut nav, o) = scene();
            nav.camera_policy
                .add_preview((15 << 4) | kind, 100., nav.total_distance);
            assert_eq!(read(&mut nav, &i, &o, &config(), true), (0., false, 1));
        }
        let (mut nav, o) = scene();
        nav.add_event_on_path(EventType::Camera, 60., 0, 100, 8);
        nav.add_event_on_path(EventType::Camera, 60., 0, 100, 9);
        assert!(nav.events.iter().any(|e| e.path == u8::MAX));
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (0., false, 1));
    }
    #[test]
    fn r3_off_clears_state_but_preserves_high_water_marks() {
        let (h, p) = signals();
        let mut i = input(&h, &p);
        let (mut nav, mut o) = scene();
        let mut cfg = config();
        let mut pol = Policy::default();
        nav.stock_section.guard_input(&i, 8, 5, 8);
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(nav.stock_section.blocked(), Some("frame"));
        cfg.section_control = false;
        pol.section(&nav, &mut o, context(), false, &cfg);
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        assert!(nav.stock_section.blocked().is_none());
        cfg.section_control = true;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        i.position_timestamp = 99;
        nav.stock_section.guard_input(&i, 8, 8, 8);
        assert_eq!(nav.stock_section.blocked(), Some("frame"));
    }
    #[test]
    fn r3_ev4_keeps_legacy_unlock_and_distance() {
        let (h, p) = signals();
        let (mut nav, mut o) = scene();
        nav.ev4 = true;
        let mut pol = Policy::default();
        let cfg = config();
        pol.section(
            &nav,
            &mut o,
            Context {
                accel_rising: true,
                ..context()
            },
            false,
            &cfg,
        );
        assert_eq!(o.speed_limit_distance, 1995.);
        assert!(pol.section.unlocked && pol.input_consumed);
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &cfg, true),
            (0., false, 0)
        );
        pol.section(&nav, &mut o, context(), true, &cfg);
        assert!(!pol.section.unlocked);
    }
    #[test]
    fn r4_controlled_access_ignores_only_ordinary_30_preview() {
        for (controlled, flagged) in [(true, false), (false, false), (true, true)] {
            let (mut h, p) = signals();
            h.insert("LinkClass".into(), if controlled { 1. } else { 0. });
            let i = input(&h, &p);
            let (mut nav, mut o) = scene();
            nav.camera_policy.add_preview(
                (7 << 4) | if flagged { 512 } else { 0 },
                1500.,
                nav.total_distance,
            );
            assert_eq!(nav.camera_policy.previews[0].speed, 30);
            let r = read(&mut nav, &i, &o, &config(), true);
            assert_eq!(
                r,
                if controlled && !flagged {
                    (77., false, 1)
                } else {
                    (0., false, 1)
                }
            );
            o.speed_limit = 30.;
            o.speed_limit_distance = 20.;
            let r = read(&mut nav, &i, &o, &config(), true);
            assert_eq!((r.0, r.1), (0., false));
            assert_eq!((o.speed_limit, o.speed_limit_distance), (30., 20.));
            assert_eq!(nav.camera_policy.previews.len(), 1);
        }
    }

    #[test]
    fn r4_frame_checks_without_position() {
        let (h, p) = signals();
        for case in 0..6 {
            let mut i = input(&h, &p);
            i.position = None;
            i.position_timestamp = 0;
            let (mut nav, _) = scene();
            nav.stock_section.guard_input(&i, 8, 0, 8);
            nav.stock_section.observe(
                &Navigation::with(false, false, 6.1, 1, false),
                &i,
                &Output::default(),
                false,
            );
            assert_eq!(nav.stock_section.blocked(), None);
            match case {
                0 => i.hda_timestamp -= 1,
                1 => i.profile_timestamp -= 1,
                2 => i.segment_timestamp -= 1,
                3 => i.segment_size = 4,
                _ => {}
            }
            nav.stock_section.guard_input(
                &i,
                if case == 4 { 4 } else { 8 },
                0,
                if case == 5 { 4 } else { 8 },
            );
            assert_eq!(nav.stock_section.blocked(), Some("frame"));
        }
    }

    #[test]
    fn r7_empty_points_reroute_recovery_and_protections() {
        let (h, p) = signals();
        let cfg = config();
        let cam_profile = |path: u8, speed: u32, dist: u32| {
            Values::from([
                ("PROLONG_PATH_INDEX".into(), f64::from(path)),
                ("PROLONG_PROFILE_TYPE".into(), 16.),
                ("PROLONG_VALUE".into(), f64::from((speed / 5 + 1) << 4)),
                ("PROLONG_OFFSET".into(), f64::from(dist)),
            ])
        };
        // Helper: section active with matched passed entry camera, NO forward points.
        let empty_passed_scene = || {
            let mut nav = Navigation::with(false, false, 6.1, 1, false);
            nav.route_path = Some(8);
            nav.route_state = 1;
            nav.segment_timestamp = 100;
            nav.profile_timestamp = 100;
            nav.add_event(EventType::Camera, 70., 0, 10);
            nav.camera_event = Some(nav.events[0].clone());
            nav.camera_target = Some(10.);
            nav.camera_speed = 70.;
            nav.camera_status_target = Some(9.);
            nav.total_distance = 11.;
            nav.virtual_1m_floor = true;
            let o = Output {
                active: true,
                section_active: true,
                speed: 70.,
                speed_limit: 70.,
                speed_limit_distance: 1.,
                ..Default::default()
            };
            let i = input(&h, &p);
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 0));
            assert_eq!(nav.stock_section.blocked(), None);
            (nav, o)
        };
        let trigger_reroute = |nav: &mut Navigation, o: &Output, t: u64| {
            nav.route_reset_timestamp = t;
            nav.route_state = 2;
            nav.route_path = None;
            nav.clear_events();
            nav.virtual_1m_floor = false;
            let mut i = input(&h, &p);
            i.last_update = t;
            i.hda_timestamp = t;
            i.position_timestamp = t;
            assert_eq!(read(nav, &i, o, &cfg, true), (0., false, 0));
            assert_eq!(nav.stock_section.blocked(), Some("route"));
        };
        let deliver_camera = |nav: &mut Navigation,
                              o: &Output,
                              t: u64,
                              path: u8,
                              speed: u32,
                              dist: u32,
                              hda: &Values,
                              pos: &Values| {
            let prof = cam_profile(path, speed, dist);
            let mut i = input(hda, pos);
            i.profile = Some(&prof);
            i.last_update = t;
            i.hda_timestamp = t;
            i.position_timestamp = t;
            i.profile_timestamp = t;
            nav.profile_timestamp = t;
            nav.add_event_on_path(EventType::Camera, f64::from(speed), 0, dist, path);
            read(nav, &i, o, &cfg, true)
        };

        // 1. Valid empty-points reroute recovery: the cap returns at the passed 1 m
        // warning and remains when the forward registered camera takes over.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1995, &h, &p),
            (77., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), None);
        assert_eq!(o.speed_limit_distance, 1.);
        let mut h_clear = h.clone();
        h_clear.insert("MapSource".into(), 0.);
        nav.camera_target = Some(nav.total_distance + 1995.);
        let mut o_clear = o.clone();
        o_clear.speed_limit_distance = 1995.;
        let mut i_clear = input(&h_clear, &p);
        i_clear.last_update = 221;
        i_clear.hda_timestamp = 221;
        i_clear.position_timestamp = 221;
        assert_eq!(
            read(&mut nav, &i_clear, &o_clear, &cfg, true),
            (77., false, 1)
        );

        // 2. Empty points WITHOUT prior passed-entry proof (never matched) -> stays blocked.
        let (mut nav, o) = empty_passed_scene();
        nav.stock_section.clear_history(&input(&h, &p));
        nav.camera_event = None;
        nav.camera_target = None;
        nav.virtual_1m_floor = false;
        let mut i = input(&h, &p);
        i.last_update = 150;
        i.hda_timestamp = 150;
        i.position_timestamp = 150;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 0));
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 3. Real near camera (d <= 1m) after reroute -> blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 4. Unmatched mobile/flagged preview after reroute -> blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        nav.camera_policy
            .add_preview((15 << 4) | 3, 200., nav.total_distance);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1995, &h, &p),
            (0., false, 1)
        );

        // 5. Path change (route_path 8 -> 9) or wrong-path profile -> blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(9);
        nav.segment_timestamp = 210;
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 9, 70, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 6. Signal error (0x4A3 timeout > 1s during reroute) -> invalidates passed_entry, stays blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        let mut stale = input(&h, &p);
        stale.last_update = 2_000_000_200;
        stale.hda_timestamp = 200;
        stale.position_timestamp = 2_000_000_200;
        read(&mut nav, &stale, &o, &cfg, true);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 2_000_000_210;
        let mut i = input(&h, &p);
        i.last_update = 2_000_000_210;
        i.hda_timestamp = 2_000_000_210;
        i.position_timestamp = 2_000_000_210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 2_000_000_220, 8, 70, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 7. Lower speed limit (new 50 km/h camera or 0x4A3 drop 70 -> 50) -> blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 50, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 8. Repeated reroute -> blocked during 2nd reroute, needs fresh normal + fresh 0x4BE after reset2.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        trigger_reroute(&mut nav, &o, 230);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 240;
        let mut i = input(&h, &p);
        i.last_update = 240;
        i.hda_timestamp = 240;
        i.position_timestamp = 240;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 250, 8, 70, 1995, &h, &p),
            (77., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), None);

        // 9. Independent warning (0x4A3 drops and re-arms with new status_target) -> clears passed_entry, blocked.
        let (mut nav, o) = empty_passed_scene();
        trigger_reroute(&mut nav, &o, 200);
        nav.camera_status_target = None;
        nav.camera_speed = 0.;
        let mut i = input(&h, &p);
        i.last_update = 205;
        i.hda_timestamp = 205;
        i.position_timestamp = 205;
        read(&mut nav, &i, &o, &cfg, false);
        nav.camera_status_target = Some(900.);
        nav.camera_speed = 70.;
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 10. Non-empty prior points before reroute -> new farther camera cannot substitute.
        let (mut nav, o) = empty_passed_scene();
        nav.add_event(EventType::Camera, 70., 0, 500);
        let mut i = input(&h, &p);
        i.last_update = 150;
        i.hda_timestamp = 150;
        i.position_timestamp = 150;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 1));
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 220, 8, 70, 1995, &h, &p),
            (0., false, 1)
        );
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 11. Mode 2 still enforces 2s 0x4B9 expiry even after empty-points recovery.
        let (mut nav, o) = empty_passed_scene();
        nav.mode = 2;
        trigger_reroute(&mut nav, &o, 200);
        nav.route_state = 1;
        nav.route_path = Some(8);
        nav.segment_timestamp = 210;
        let mut i = input(&h, &p);
        i.last_update = 210;
        i.hda_timestamp = 210;
        i.position_timestamp = 210;
        read(&mut nav, &i, &o, &cfg, true);
        assert_eq!(
            deliver_camera(&mut nav, &o, 2_000_000_220, 8, 70, 1995, &h, &p),
            (0., false, 0)
        );

        // 12. section_control=false clears passed_entry; ev4=true stays untouched.
        let (mut nav, o) = empty_passed_scene();
        let mut off = config();
        off.section_control = false;
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &off, true),
            (0., false, 0)
        );
        let (mut nav, o) = empty_passed_scene();
        nav.ev4 = true;
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &cfg, true),
            (0., false, 0)
        );
    }

    /// One nanosecond past the same-path re-search restore window after 101.
    const LATE: u64 = 5_000_000_000;

    fn segment_values(route: u8, path: u8) -> Values {
        let raw: u64 = (u64::from(route) << 22) | (u64::from(path) << 13);
        let bytes = raw.to_le_bytes();
        (1..=8)
            .map(|idx| (format!("BYTE_{idx}").into(), f64::from(bytes[idx - 1])))
            .collect()
    }

    fn after_middle_point_reset() -> (Navigation, Output) {
        let (h, p) = signals();
        let (mut nav, mut o) = scene();
        // The entry warning stays at one metre while a separate camera passes.
        nav.camera_speed = 70.;
        nav.camera_status_target = Some(9.);
        nav.camera_target = Some(10.);
        nav.camera_event = Some(nav.events[0].clone());
        nav.virtual_1m_floor = true;
        o.speed_limit_distance = 1.;
        let mut i = input(&h, &p);
        assert_eq!(read(&mut nav, &i, &o, &config(), true).2, 1);
        nav.total_distance = 2007.;
        assert_eq!(read(&mut nav, &i, &o, &config(), true), (77., false, 0));
        assert!(nav.stock_section.passed_points.is_some());

        let search = segment_values(2, 8);
        i.segment = Some(&search);
        i.last_update = 101;
        i.segment_timestamp = 101;
        nav.update_route(&i).unwrap();
        nav.virtual_1m_floor = false;
        assert_eq!(read(&mut nav, &i, &o, &config(), true).0, 0.);
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        (nav, o)
    }

    fn return_to_section(
        nav: &mut Navigation,
        o: &Output,
        path: u8,
        limit: f64,
        average: f64,
        source: f64,
    ) -> f64 {
        let h = Values::from([("SPEED_LIMIT".into(), limit), ("MapSource".into(), source)]);
        let p = Values::from([("POS_RANGE_AVG_SPEED".into(), average)]);
        let segment = segment_values(1, path);
        let mut i = input(&h, &p);
        i.segment = Some(&segment);
        // Past the same-path restore window: a real route search.
        i.last_update = LATE + 102;
        i.segment_timestamp = LATE + 102;
        i.position_timestamp = LATE + 102;
        i.hda_timestamp = LATE + 102;
        nav.update_route(&i).unwrap();
        nav.camera_speed = limit;
        let mut output = o.clone();
        output.speed = limit;
        output.speed_limit = limit;
        read(nav, &i, &output, &config(), true).0
    }

    fn research(
        nav: &mut Navigation,
        o: &Output,
        (route, path, t): (u8, u8, u64),
        (limit, average, source): (f64, f64, f64),
    ) -> (f64, bool, u32) {
        let h = Values::from([("SPEED_LIMIT".into(), limit), ("MapSource".into(), source)]);
        let p = Values::from([("POS_RANGE_AVG_SPEED".into(), average)]);
        let segment = segment_values(route, path);
        let mut i = input(&h, &p);
        i.segment = Some(&segment);
        i.last_update = t;
        i.segment_timestamp = t;
        i.position_timestamp = t;
        i.hda_timestamp = t;
        nav.update_route(&i).unwrap();
        // update_events reselects the status camera from the events each cycle.
        nav.camera_target = nav
            .events
            .iter()
            .find(|e| e.target == 2006.)
            .map(|e| e.target);
        read(nav, &i, o, &config(), true)
    }

    #[test]
    fn same_path_research_keeps_the_raise_and_forward_points() {
        let (mut nav, o) = scene();
        let (h, p) = signals();
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &config(), true),
            (77., false, 1)
        );
        let section = (70., 70., 2.);
        assert_eq!(research(&mut nav, &o, (2, 8, 101), section), (0., false, 0));
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        assert!(nav.events.is_empty());
        // route=1 on the same path within 5 s with a continuous average.
        let section = (70., 72., 2.);
        let out = research(&mut nav, &o, (1, 8, 102), section);
        assert_eq!(out, (75., false, 1), "{:?}", nav.raise_block);
        assert_eq!(nav.stock_section.blocked(), None);
        assert_eq!(nav.route_reset_timestamp, 0);
        assert!(nav.reroute_restored);
        assert!(nav
            .events
            .iter()
            .any(|e| e.target == 2006. && e.path == 8 && e.speed == 70.));
    }

    #[test]
    fn a_real_route_change_still_blocks_the_raise() {
        for (path, t, limit, average, source) in [
            (9, 102, 70., 70., 2.),
            (8, LATE + 102, 70., 70., 2.),
            (8, 102, 80., 70., 2.),
            (8, 102, 70., 66., 2.),
            (8, 102, 70., 70., 1.),
        ] {
            let (mut nav, o) = scene();
            let (h, p) = signals();
            assert_eq!(read(&mut nav, &input(&h, &p), &o, &config(), true).0, 77.);
            research(&mut nav, &o, (2, 8, 101), (70., 70., 2.));
            let cap = research(&mut nav, &o, (1, path, t), (limit, average, source)).0;
            assert_eq!(cap, 0., "path {path} t {t} limit {limit} avg {average}");
            assert_eq!(nav.stock_section.blocked(), Some("route"));
            assert!(!nav.reroute_restored);
            assert!(!nav.events.iter().any(|e| e.target == 2006.));
        }
        // A camera first announced during the search keeps the search in force.
        let (mut nav, o) = scene();
        let (h, p) = signals();
        read(&mut nav, &input(&h, &p), &o, &config(), true);
        research(&mut nav, &o, (2, 8, 101), (70., 70., 2.));
        nav.add_event_on_path(EventType::Camera, 70., 0, 1500, 8);
        assert_eq!(research(&mut nav, &o, (1, 8, 102), (70., 70., 2.)).0, 0.);
        assert_eq!(nav.stock_section.blocked(), Some("route"));
    }

    #[test]
    fn same_path_research_keeps_a_lower_point_without_lengthening_it() {
        let (mut nav, o) = scene();
        nav.add_event(EventType::Camera, 50., 0, 989);
        let (h, p) = signals();
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &config(), true),
            (77., false, 2)
        );
        // The search drops live points; protection still publishes the lower one.
        let (cap, _, points) = research(&mut nav, &o, (2, 8, 101), (70., 70., 2.));
        assert_eq!((cap, points), (0., 1));
        // A re-announcement 15 m farther cannot lengthen the restored approach.
        nav.add_event_on_path(EventType::Camera, 50., 0, 1004, 8);
        assert_eq!(
            research(&mut nav, &o, (1, 8, 102), (70., 70., 2.)),
            (77., false, 2)
        );
        let lower: Vec<_> = nav.events.iter().filter(|e| e.speed == 50.).collect();
        assert_eq!(lower.len(), 1);
        assert_eq!(lower[0].target, 1000.);
    }

    #[test]
    fn passed_middle_point_recovers_on_same_route_without_new_profile() {
        for average in [67., 70., 73.] {
            let (mut nav, o) = after_middle_point_reset();
            assert_eq!(
                return_to_section(&mut nav, &o, 8, 70., average, 2.),
                147. - average
            );
            assert_eq!(nav.stock_section.blocked(), None);
        }
    }

    #[test]
    fn passed_middle_point_rejects_changed_route_limit_source_or_average() {
        for (path, limit, avg, source) in [
            (9, 70., 70., 2.),
            (8, 80., 70., 2.),
            (8, 70., 70., 1.),
            (8, 70., 66., 2.),
        ] {
            let (mut nav, o) = after_middle_point_reset();
            assert_eq!(
                return_to_section(&mut nav, &o, path, limit, avg, source),
                0.
            );
            assert_eq!(nav.stock_section.blocked(), Some("route"));
            assert!(nav.stock_section.passed_points.is_none());
        }
        let (mut nav, o) = after_middle_point_reset();
        // A high average never publishes a lower cap.
        assert_eq!(return_to_section(&mut nav, &o, 8, 70., 75., 2.), 0.);
        assert_eq!(nav.stock_section.blocked(), Some("route"));
    }

    #[test]
    fn passed_middle_point_cannot_override_hazards_or_section_end() {
        let (mut nav, o) = after_middle_point_reset();
        nav.add_event_on_path(EventType::Camera, 60., 0, 100, 8);
        assert_eq!(return_to_section(&mut nav, &o, 8, 70., 70., 2.), 0.);
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        let (mut nav, o) = after_middle_point_reset();
        nav.camera_policy
            .add_preview(0x173, 1995., nav.total_distance);
        assert_eq!(return_to_section(&mut nav, &o, 8, 70., 70., 2.), 0.);
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        let (mut nav, mut o) = after_middle_point_reset();
        o.school_zone = true;
        assert_eq!(return_to_section(&mut nav, &o, 8, 70., 70., 2.), 0.);
        assert!(nav.stock_section.passed_points.is_none());

        let (mut nav, o) = after_middle_point_reset();
        assert_eq!(return_to_section(&mut nav, &o, 8, 70., 0., 2.), 0.);
        assert!(nav.stock_section.passed_points.is_none());
        assert!(nav.stock_section.started.is_none());
    }

    #[test]
    fn r7_revised_p1_p2_mode1_protections() {
        let (h, p) = signals();
        let cfg = config();
        let cam_profile = |path: u8, speed: u32, dist: u32| {
            Values::from([
                ("PROLONG_PATH_INDEX".into(), f64::from(path)),
                ("PROLONG_PROFILE_TYPE".into(), 16.),
                ("PROLONG_VALUE".into(), f64::from((speed / 5 + 1) << 4)),
                ("PROLONG_OFFSET".into(), f64::from(dist)),
            ])
        };
        let setup_passed = |mode: i32| {
            let mut nav = Navigation::with(false, false, 6.1, mode, false);
            nav.route_path = Some(8);
            nav.route_state = 1;
            nav.segment_timestamp = 100;
            nav.profile_timestamp = 100;
            nav.add_event(EventType::Camera, 70., 0, 10);
            nav.camera_event = Some(nav.events[0].clone());
            nav.camera_target = Some(10.);
            nav.camera_speed = 70.;
            nav.camera_status_target = Some(9.);
            nav.total_distance = 11.;
            nav.virtual_1m_floor = true;
            let o = Output {
                active: true,
                section_active: true,
                speed: 70.,
                speed_limit: 70.,
                speed_limit_distance: 1.,
                ..Default::default()
            };
            let i = input(&h, &p);
            assert_eq!(read(&mut nav, &i, &o, &cfg, true), (77., false, 0));
            (nav, o)
        };
        // Returns after the same-path restore window: a real route search.
        let late = |t: u64| if t > 200 { LATE + t } else { t };
        let real_reroute = |nav: &mut Navigation, o: &Output, t: u64| {
            let t = late(t);
            let seg = segment_values(2, 0);
            let mut i = input(&h, &p);
            i.segment = Some(&seg);
            i.segment_timestamp = t;
            i.last_update = t;
            i.hda_timestamp = t;
            i.position_timestamp = t;
            nav.update_route(&i).unwrap();
            nav.virtual_1m_floor = false;
            assert_eq!(read(nav, &i, o, &cfg, true), (0., false, 0));
            assert_eq!(nav.stock_section.blocked(), Some("route"));
        };
        let real_normal = |nav: &mut Navigation, o: &Output, t: u64, path: u8| {
            let t = late(t);
            let seg = segment_values(1, path);
            let mut i = input(&h, &p);
            i.segment = Some(&seg);
            i.segment_timestamp = t;
            i.last_update = t;
            i.hda_timestamp = t;
            i.position_timestamp = t;
            nav.update_route(&i).unwrap();
            read(nav, &i, o, &cfg, true)
        };
        let deliver =
            |nav: &mut Navigation, o: &Output, t: u64, path: u8, dist: u32, pos: &Values| {
                let t = late(t);
                let prof = cam_profile(path, 70, dist);
                let mut i = input(&h, pos);
                i.profile = Some(&prof);
                i.last_update = t;
                i.hda_timestamp = t;
                i.position_timestamp = t;
                i.profile_timestamp = t;
                nav.profile_timestamp = t;
                nav.add_event_on_path(EventType::Camera, 70., 0, dist, path);
                read(nav, &i, o, &cfg, true)
            };

        // 1. P1-1a: 300m kind=3 or flagged preview ahead right before real update_route(route=2) -> discards passed_entry.
        for raw_val in [(15 << 4) | 3, (15 << 4) | 512] {
            let (mut nav, o) = setup_passed(1);
            nav.camera_policy
                .add_preview(raw_val, 300., nav.total_distance);
            real_reroute(&mut nav, &o, 200);
            real_normal(&mut nav, &o, 210, 8);
            assert_eq!(deliver(&mut nav, &o, 220, 8, 1995, &p), (0., false, 1));
            assert_eq!(nav.stock_section.blocked(), Some("route"));
        }

        // 2. P1-1b: other-path (9) or ambiguous-path (255) forward camera right before real update_route(route=2) -> discards passed_entry.
        for hazard_path in [9u8, u8::MAX] {
            let (mut nav, o) = setup_passed(1);
            nav.add_event_on_path(EventType::Camera, 70., 0, 300, hazard_path);
            real_reroute(&mut nav, &o, 200);
            real_normal(&mut nav, &o, 210, 8);
            assert_eq!(deliver(&mut nav, &o, 220, 8, 1995, &p), (0., false, 1));
            assert_eq!(nav.stock_section.blocked(), Some("route"));
        }

        // 3. P1-2: After reset1, 500m camera A arrives while avg invalid (blocked), then reset2 wipes A, then only far B arrives -> must NOT forget A.
        let (mut nav, o) = setup_passed(1);
        real_reroute(&mut nav, &o, 200);
        real_normal(&mut nav, &o, 210, 8);
        let bad_pos = Values::from([("POS_RANGE_AVG_SPEED".into(), 511.)]);
        assert_eq!(deliver(&mut nav, &o, 220, 8, 500, &bad_pos), (0., false, 1));
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        // The second search returns to path 8 within the restore window, so
        // camera A comes back with the still-blocked section.
        real_reroute(&mut nav, &o, 230);
        real_normal(&mut nav, &o, 240, 8);
        assert_eq!(deliver(&mut nav, &o, 250, 8, 1995, &p), (0., false, 2));
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 4. P2: Real normal path switch 8 -> 9 -> 8 invalidates passed_entry (blocked), unlike route=2 temporary None.
        let (mut nav, o) = setup_passed(1);
        real_normal(&mut nav, &o, 150, 9);
        assert_eq!(nav.stock_section.blocked(), Some("route"));
        real_reroute(&mut nav, &o, 200);
        real_normal(&mut nav, &o, 210, 8);
        assert_eq!(deliver(&mut nav, &o, 220, 8, 1995, &p), (0., false, 1));
        assert_eq!(nav.stock_section.blocked(), Some("route"));

        // 5. Mode 2 & Mode 3 with fresh 0x4B9 keep R6 behavior (empty-points recovery disabled).
        for mode in [2, 3] {
            let (mut nav, o) = setup_passed(mode);
            real_reroute(&mut nav, &o, 200);
            real_normal(&mut nav, &o, 210, 8);
            assert_eq!(deliver(&mut nav, &o, 220, 8, 1995, &p), (0., false, 1));
            assert_eq!(nav.stock_section.blocked(), Some("route"));
        }

        // 6. Clean mode 1 real update_route(route=2) -> normal(path=8) -> new 0x4BE unblocks route,
        // allowing a lift at the passed 1 m warning.
        let (mut nav, o) = setup_passed(1);
        real_reroute(&mut nav, &o, 200);
        real_normal(&mut nav, &o, 210, 8);
        assert_eq!(deliver(&mut nav, &o, 220, 8, 1995, &p), (77., false, 1));
        assert_eq!(nav.stock_section.blocked(), None);
        assert_eq!(o.speed_limit_distance, 1.);
    }

    #[test]
    fn r7_final_same_cycle_update_events_discarded_profile_vs_cached() {
        let (h, p) = signals();
        let cfg = config();
        let cam_profile = |path: u8, val: u32, dist: u32| {
            Values::from([
                ("PROLONG_PATH_INDEX".into(), f64::from(path)),
                ("PROLONG_PROFILE_TYPE".into(), 16.),
                ("PROLONG_VALUE".into(), f64::from(val)),
                ("PROLONG_OFFSET".into(), f64::from(dist)),
            ])
        };
        // Three cases via real Navigation::update_events:
        // (profile_ts, val, expect_recover):
        // 1. simultaneous new camera (ts == reset 200) -> blocked
        // 2. just-before new kind=3 preview (ts 199 < reset 200) -> blocked
        // 3. old cached re-read (ts == old profile_timestamp 100) -> recovers
        // A return within the same-path window restores case 3 at once; a lost
        // hazard (cases 1 and 2) cancels that restore.
        for (late, (prof_ts, prof_val, expect_recover)) in [0, LATE].into_iter().flat_map(|late| {
            [
                (200u64, 15u32 << 4, false),
                (199u64, (15u32 << 4) | 3, false),
                (100u64, 15u32 << 4, true),
            ]
            .map(|case| (late, case))
        }) {
            let mut nav = Navigation::with(false, false, 6.1, 1, false);
            nav.route_path = Some(8);
            nav.route_state = 1;
            nav.segment_timestamp = 100;
            nav.profile_timestamp = 100;
            nav.add_event(EventType::Camera, 70., 0, 10);
            nav.camera_event = Some(nav.events[0].clone());
            nav.camera_target = Some(10.);
            nav.camera_speed = 70.;
            nav.camera_status_target = Some(9.);
            nav.total_distance = 11.;
            nav.virtual_1m_floor = true;
            let o = Output {
                active: true,
                section_active: true,
                speed: 70.,
                speed_limit: 70.,
                speed_limit_distance: 1.,
                ..Default::default()
            };
            assert_eq!(
                read(&mut nav, &input(&h, &p), &o, &cfg, true),
                (77., false, 0)
            );

            // Same processing cycle: 0x4B9 route=2 at ts=200 + 0x4BE at prof_ts via real update_events
            let seg2 = segment_values(2, 0);
            let prof_reset = cam_profile(8, prof_val, 300);
            let mut i = input(&h, &p);
            i.segment = Some(&seg2);
            i.segment_timestamp = 200;
            i.profile = Some(&prof_reset);
            i.profile_timestamp = prof_ts;
            i.last_update = 200;
            i.hda_timestamp = 200;
            i.position_timestamp = 200;
            let mut o2 = Output {
                speed_limit: 70.,
                ..Default::default()
            };
            let _ = nav.update_events(&i, &mut o2, true, true).unwrap();
            let cam = true;
            nav.speed_limit(&mut o2, &i, cam, 0., false);
            assert_eq!(read(&mut nav, &i, &o2, &cfg, cam), (0., false, 0));
            assert_eq!(nav.stock_section.blocked(), Some("route"));

            // Return to normal path 8 at ts=210, then new 0x4BE camera at ts=220 via real update_events
            let seg1 = segment_values(1, 8);
            let mut i1 = input(&h, &p);
            i1.segment = Some(&seg1);
            i1.segment_timestamp = late + 210;
            i1.profile = Some(&prof_reset);
            i1.profile_timestamp = prof_ts;
            i1.last_update = late + 210;
            i1.hda_timestamp = late + 210;
            i1.position_timestamp = late + 210;
            let mut o3 = Output {
                speed_limit: 70.,
                ..Default::default()
            };
            let _ = nav.update_events(&i1, &mut o3, true, true).unwrap();
            let cam1 = true;
            nav.speed_limit(&mut o3, &i1, cam1, 0., false);
            let restored = late == 0 && expect_recover;
            assert_eq!(
                read(&mut nav, &i1, &o3, &cfg, cam1),
                (if restored { 77. } else { 0. }, false, 0)
            );

            let prof_new = cam_profile(8, 15 << 4, 1995);
            let mut i2 = input(&h, &p);
            i2.segment = Some(&seg1);
            i2.segment_timestamp = late + 210;
            i2.profile = Some(&prof_new);
            i2.profile_timestamp = late + 220;
            i2.last_update = late + 220;
            i2.hda_timestamp = late + 220;
            i2.position_timestamp = late + 220;
            let mut o4 = Output {
                speed_limit: 70.,
                ..Default::default()
            };
            let _ = nav.update_events(&i2, &mut o4, true, true).unwrap();
            let cam2 = true;
            nav.speed_limit(&mut o4, &i2, cam2, 0., false);
            let res = read(&mut nav, &i2, &o4, &cfg, cam2);
            if expect_recover {
                assert_eq!(res, (77., false, 1));
                assert_eq!(nav.stock_section.blocked(), None);
            } else {
                assert_eq!(res, (0., false, 1));
                assert_eq!(nav.stock_section.blocked(), Some("route"));
            }
        }
    }

    #[test]
    fn r7_final_post_reroute_normal_path_8_9_8_blocks_reuse() {
        let (h, p) = signals();
        let cfg = config();
        let cam_profile = |path: u8, dist: u32| {
            Values::from([
                ("PROLONG_PATH_INDEX".into(), f64::from(path)),
                ("PROLONG_PROFILE_TYPE".into(), 16.),
                ("PROLONG_VALUE".into(), f64::from(15u32 << 4)),
                ("PROLONG_OFFSET".into(), f64::from(dist)),
            ])
        };
        let mut nav = Navigation::with(false, false, 6.1, 1, false);
        nav.route_path = Some(8);
        nav.route_state = 1;
        nav.segment_timestamp = 100;
        nav.profile_timestamp = 100;
        nav.add_event(EventType::Camera, 70., 0, 10);
        nav.camera_event = Some(nav.events[0].clone());
        nav.camera_target = Some(10.);
        nav.camera_speed = 70.;
        nav.camera_status_target = Some(427.);
        nav.total_distance = 11.;
        nav.virtual_1m_floor = true;
        let o = Output {
            active: true,
            section_active: true,
            speed: 70.,
            speed_limit: 70.,
            speed_limit_distance: 1.,
            ..Default::default()
        };
        assert_eq!(
            read(&mut nav, &input(&h, &p), &o, &cfg, true),
            (0., false, 0)
        );

        // 1. Reroute route=2 (temporary None) at t=200
        let seg2 = segment_values(2, 0);
        let mut i = input(&h, &p);
        i.segment = Some(&seg2);
        i.segment_timestamp = 200;
        i.last_update = 200;
        i.hda_timestamp = 200;
        i.position_timestamp = 200;
        nav.update_route(&i).unwrap();
        nav.virtual_1m_floor = false;
        assert_eq!(read(&mut nav, &i, &o, &cfg, true), (0., false, 0));

        // 2. Post-reroute normal path switches to 9 at t=210 -> invalidates passed_entry
        let seg9 = segment_values(1, 9);
        let mut i9 = input(&h, &p);
        i9.segment = Some(&seg9);
        i9.segment_timestamp = 210;
        i9.last_update = 210;
        i9.hda_timestamp = 210;
        i9.position_timestamp = 210;
        nav.update_route(&i9).unwrap();
        assert_eq!(read(&mut nav, &i9, &o, &cfg, true), (0., false, 0));

        // 3. Returns to normal path 8 at t=220 and receives new 0x4BE at t=230 -> must stay blocked
        let seg8 = segment_values(1, 8);
        let mut i8 = input(&h, &p);
        i8.segment = Some(&seg8);
        i8.segment_timestamp = 220;
        i8.last_update = 220;
        i8.hda_timestamp = 220;
        i8.position_timestamp = 220;
        nav.update_route(&i8).unwrap();
        assert_eq!(read(&mut nav, &i8, &o, &cfg, true), (0., false, 0));

        let prof = cam_profile(8, 1995);
        let mut ic = input(&h, &p);
        ic.profile = Some(&prof);
        ic.profile_timestamp = 230;
        ic.last_update = 230;
        ic.hda_timestamp = 230;
        ic.position_timestamp = 230;
        nav.profile_timestamp = 230;
        nav.add_event_on_path(EventType::Camera, 70., 0, 1995, 8);
        assert_eq!(read(&mut nav, &ic, &o, &cfg, true), (0., false, 1));
        assert_eq!(nav.stock_section.blocked(), Some("route"));
    }

    #[test]
    fn at_limit_floor_lifts_but_preserves_lower_camera() {
        let (h_warn, p) = signals();
        let cfg = config();
        let (mut nav, mut o) = scene();
        // B1: continuous same-speed 0x4A3 warning at 1 m floor after entry camera.
        nav.camera_event = Some(nav.events[0].clone());
        nav.camera_target = Some(10.);
        nav.camera_speed = 70.;
        nav.camera_status_target = Some(9.);
        nav.virtual_1m_floor = true;
        o.speed_limit_distance = 1.;
        let i_warn = input(&h_warn, &p);
        assert_eq!(read(&mut nav, &i_warn, &o, &cfg, true), (77., false, 1));

        // Lower registered 60 km/h camera inside 70 km/h section is still published.
        nav.add_event(EventType::Camera, 60., 0, 30);
        assert_eq!(read(&mut nav, &i_warn, &o, &cfg, true), (0., false, 2));

        // Warning clears (MapSource != 2) and resolves to forward registered camera (> 1 m):
        // normal section cap (77.0) returns with exclude_virtual_1m = false.
        let mut h_clear = h_warn.clone();
        h_clear.insert("MapSource".into(), 0.);
        let mut i_clear = input(&h_clear, &p);
        i_clear.last_update = 101;
        i_clear.hda_timestamp = 101;
        i_clear.position_timestamp = 101;
        nav.camera_event = None;
        nav.camera_status_target = None;
        nav.camera_speed = 0.;
        nav.camera_target = Some(nav.events[1].target);
        nav.virtual_1m_floor = false;
        o.speed_limit_distance = nav.events[1].target - nav.total_distance;
        assert_eq!(read(&mut nav, &i_clear, &o, &cfg, true), (77., false, 2));

        // Outside section: no cap, lower 60 km/h point stays retained until passed, then 0.
        o.section_active = false;
        assert_eq!(read(&mut nav, &i_clear, &o, &cfg, true), (0., false, 1));
        nav.total_distance = 50.;
        assert_eq!(read(&mut nav, &i_clear, &o, &cfg, true), (0., false, 0));
    }
}
