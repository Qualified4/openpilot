use super::{Event, Input, Navigation, POSITION_TIMEOUT_NS};
use crate::brands::hyundai::{wire::Values, Error};
use num_traits::ToPrimitive;

pub(super) const ROUTE_TIMEOUT_NS: u64 = 2_000_000_000;
/// The stock navigation re-searches the same path about every 303 s and
/// announces `route=1` 2-3 s after `route=2`.
const REROUTE_RESTORE_NS: u64 = 5_000_000_000;
/// Same bound as the passed-point recovery in `StockSection::observe`.
const REROUTE_AVERAGE_KPH: f64 = 3.;
const MAX_ROAD_SEGMENTS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventType {
    Camera,
    Bump,
    SpeedZone,
}

#[derive(Clone, Copy)]
pub struct Profile {
    pub value: u32,
    pub offset: u32,
    pub counter: u32,
    pub update: u32,
    pub path: u8,
    pub profile_type: u8,
}

fn integer(data: &Values, name: &str, default: u32) -> Result<u32, Error> {
    data.get(name)
        .map(|v| v.to_u32().ok_or(Error::Numeric))
        .unwrap_or(Ok(default))
}

impl Profile {
    pub fn decode(data: &Values) -> Result<Self, Error> {
        Ok(Self {
            value: integer(data, "PROLONG_VALUE", u32::MAX)?,
            offset: integer(data, "PROLONG_OFFSET", 8191)?,
            counter: integer(data, "PROLONG_CYCLIC_COUNTER", 0)?,
            update: integer(data, "PROLONG_UPDATE", 0)?,
            path: u8::try_from(integer(data, "PROLONG_PATH_INDEX", 0)?)
                .map_err(|_| Error::Numeric)?,
            profile_type: u8::try_from(integer(data, "PROLONG_PROFILE_TYPE", 31)?)
                .map_err(|_| Error::Numeric)?,
        })
    }

    pub fn classify(self) -> Option<(EventType, f64, u8)> {
        if self.profile_type != 16 {
            return None;
        }
        let kind = u8::try_from(self.value & 15).ok()?;
        let speed = self.value >> 4;
        if self.value > 0
            && self.value <= 511
            && kind == 7
            && self.offset == 0
            && speed > 1
            && speed <= 31
        {
            return Some((EventType::SpeedZone, f64::from((speed - 1) * 5), kind));
        }
        if self.offset == 0 || self.offset > 2500 {
            return None;
        }
        if self.value == 6 {
            return Some((EventType::Bump, 0., 6));
        }
        if self.value == 0
            || self.value > 511
            || ![0, 1, 2].contains(&kind)
            || speed <= 1
            || speed > 31
        {
            return None;
        }
        Some((EventType::Camera, f64::from((speed - 1) * 5), kind))
    }
}

/// State a `route=2` discards inside a measured section. Restored only when
/// the same path returns quickly with the same limit and a continuous average.
pub(super) struct Reroute {
    timestamp: u64,
    reset: u64,
    path: u8,
    limit: f64,
    average: f64,
    map_source: Option<f64>,
    events: Vec<Event>,
    previews: Vec<super::speedcam::Preview>,
    camera_event: Option<Event>,
    speed_zone: Option<f64>,
    school_start: Option<f64>,
    gate: super::section_average::RouteGate,
}

/// `(SPEED_LIMIT, POS_RANGE_AVG_SPEED)` of an active stock section.
fn section_signals(input: &Input<'_>) -> Option<(f64, f64)> {
    if !(input.fresh_stock_signal(input.position_timestamp, 0)
        && input.fresh_stock_signal(input.hda_timestamp, 0))
    {
        return None;
    }
    let limit = *input.hda?.get("SPEED_LIMIT")?;
    let average = *input.position?.get("POS_RANGE_AVG_SPEED")?;
    (limit > 30. && limit < 255. && average > 0. && average < 511. && average.fract() == 0.)
        .then_some((limit, average))
}

fn map_source(input: &Input<'_>) -> Option<f64> {
    input.hda.and_then(|h| h.get("MapSource")).copied()
}

struct Segment {
    pub route: u8,
    pub path: u8,
    pub road: u8,
    pub offset: u16,
}

impl Segment {
    pub fn decode(data: &Values) -> Result<Option<Self>, Error> {
        let mut raw = 0u64;
        let signals = [
            "BYTE_1", "BYTE_2", "BYTE_3", "BYTE_4", "BYTE_5", "BYTE_6", "BYTE_7", "BYTE_8",
        ];
        for (index, signal) in signals.iter().enumerate() {
            let byte = data
                .get(*signal)
                .copied()
                .unwrap_or(0.)
                .to_u64()
                .ok_or(Error::Numeric)?;
            raw = raw.wrapping_add(byte << (index * 8));
        }
        // Empty legacy segments and wrapped EV4 segments supply no route evidence.
        if raw == u64::MAX {
            return Ok(None);
        }
        Ok(Some(Self {
            route: u8::try_from((raw >> 22) & 3).map_err(|_| Error::Numeric)?,
            path: u8::try_from((raw >> 13) & 63).map_err(|_| Error::Numeric)?,
            road: u8::try_from((raw >> 24) & 7).map_err(|_| Error::Numeric)?,
            offset: u16::try_from(raw & 0x1fff).map_err(|_| Error::Numeric)?,
        }))
    }
}

impl Reroute {
    fn returns(&self, path: u8, input: &Input<'_>) -> bool {
        path == self.path
            && input.segment_timestamp.saturating_sub(self.timestamp) <= REROUTE_RESTORE_NS
            && map_source(input) == self.map_source
            && section_signals(input).is_some_and(|(limit, average)| {
                limit == self.limit && (average - self.average).abs() <= REROUTE_AVERAGE_KPH
            })
    }
}

impl Navigation {
    pub fn profile_allowed(&self, kind: EventType, profile: Profile) -> bool {
        if self.mode == 0 {
            return false;
        }
        let route = self.mode == 3 || (self.mode == 2 && kind == EventType::Bump);
        !route || (self.route_state == 1 && self.route_path == Some(profile.path))
    }

    pub fn add_event(&mut self, kind: EventType, speed: f64, subtype: u8, offset: u32) {
        self.add_event_on_path(kind, speed, subtype, offset, self.route_path.unwrap_or(0));
    }

    pub fn add_event_on_path(
        &mut self,
        kind: EventType,
        speed: f64,
        subtype: u8,
        offset: u32,
        path: u8,
    ) {
        let target = self.total_distance + f64::from(offset);
        if let Some(event) = self.events.iter_mut().find(|event| {
            event.kind == kind
                && event.speed == speed
                && event.subtype == subtype
                && (event.target - target).abs() < 20.
        }) {
            // Keep the original deduplication and cancellation policy. An
            // ambiguous path cannot provide evidence for section relaxation.
            if event.path != path {
                event.path = u8::MAX;
            }
            event.target = target;
            return;
        }
        self.events.push(Event {
            cancelled: false,
            id: self.next_event,
            kind,
            speed,
            subtype,
            target,
            path,
        });
        self.next_event += 1;
        self.events.sort_by(|a, b| a.target.total_cmp(&b.target));
        self.events.truncate(32);
    }

    pub fn update_route(&mut self, input: &Input<'_>) -> Result<(), Error> {
        let announcement = match input.segment {
            Some(data)
                if input.segment_timestamp > self.segment_timestamp
                    && (self.ev4 || input.segment_size == 8) =>
            {
                Segment::decode(data)?
            }
            _ => None,
        };
        if let Some(segment) = &announcement {
            self.segment_timestamp = input.segment_timestamp;
            let previous = (self.route_state, self.route_path);
            self.route_state = segment.route;
            self.route_path = if [0, 1].contains(&segment.route) {
                Some(segment.path)
            } else {
                None
            };
            let pending = self.reroute.take();
            if segment.route == 2 {
                // Repeated announcements keep the state from the first search.
                self.reroute = pending
                    .filter(|r| {
                        input.segment_timestamp.saturating_sub(r.timestamp) <= REROUTE_RESTORE_NS
                    })
                    .or_else(|| self.reroute_snapshot(input, previous));
                self.route_reset_timestamp = input.segment_timestamp;
                let controlled = self.controlled_access(input);
                self.clear_events_with_controlled(controlled);
                self.clear_speed_zone();
                self.clear_school();
            } else if let Some(reroute) =
                pending.filter(|r| segment.route == 1 && r.returns(segment.path, input))
            {
                self.restore_reroute(reroute);
            } else if self.mode >= 2
                && (segment.route != 1 || (previous.0 == 1 && previous.1 != Some(segment.path)))
            {
                self.clear_route_filtered();
            }
        }
        let age = i128::from(input.last_update) - i128::from(self.segment_timestamp);
        if self.mode >= 2
            && self.route_state == 1
            && !(0..=i128::from(ROUTE_TIMEOUT_NS)).contains(&age)
        {
            self.route_state = 0;
            self.route_path = None;
            self.clear_route_filtered();
            self.road_segments.clear();
        }
        self.update_road_class(input, announcement);
        Ok(())
    }

    fn reroute_snapshot(&self, input: &Input<'_>, previous: (u8, Option<u8>)) -> Option<Reroute> {
        let (1, Some(path)) = previous else {
            return None;
        };
        if self.wrapped || self.ev4 || self.mode == 0 {
            return None;
        }
        let (limit, average) = section_signals(input)?;
        Some(Reroute {
            timestamp: input.segment_timestamp,
            reset: self.route_reset_timestamp,
            path,
            limit,
            average,
            map_source: map_source(input),
            events: self.events.clone(),
            previews: self.camera_policy.previews.clone(),
            camera_event: self.camera_event.clone(),
            speed_zone: self.speed_zone_active.then_some(self.speed_zone_speed),
            school_start: self.school_active.then_some(self.school_start_distance),
            gate: self.stock_section.route_gate(),
        })
    }

    /// Treat the search as if it never happened. Anything announced during
    /// the search stays; a restored lower limit can only add restrictions.
    fn restore_reroute(&mut self, reroute: Reroute) {
        let same = |a: &Event, b: &Event| {
            a.kind == b.kind
                && a.speed == b.speed
                && a.subtype == b.subtype
                && (a.target - b.target).abs() < 20.
        };
        // A hazard first announced during the search has no path evidence.
        if self.events.iter().any(|current| {
            current.kind == EventType::Camera
                && !reroute.events.iter().any(|prior| same(prior, current))
        }) || self.camera_policy.previews.iter().any(|current| {
            !reroute.previews.iter().any(|prior| {
                (prior.kind, prior.speed, prior.flagged)
                    == (current.kind, current.speed, current.flagged)
                    && (prior.target - current.target).abs() < 20.
            })
        }) || !self.stock_section.restore_route_gate(reroute.gate)
        {
            return;
        }
        self.route_reset_timestamp = reroute.reset;
        let mut events = reroute.events;
        for current in std::mem::take(&mut self.events) {
            if let Some(prior) = events.iter_mut().find(|prior| same(prior, &current)) {
                // Never lengthen an approach; keep the original identity.
                prior.target = prior.target.min(current.target);
                prior.cancelled |= current.cancelled;
            } else {
                events.push(current);
            }
        }
        events.sort_by(|a, b| a.target.total_cmp(&b.target));
        events.truncate(32);
        self.events = events;
        if self.camera_event.is_none() {
            self.camera_event = reroute
                .camera_event
                .filter(|cached| self.events.iter().any(|e| e.id == cached.id));
        }
        for preview in reroute.previews {
            if !self.camera_policy.previews.iter().any(|p| {
                (p.kind, p.speed, p.flagged) == (preview.kind, preview.speed, preview.flagged)
                    && (p.target - preview.target).abs() < 20.
            }) {
                self.camera_policy.previews.push(preview);
            }
        }
        if let (false, Some(speed)) = (self.speed_zone_active, reroute.speed_zone) {
            self.speed_zone_active = true;
            self.speed_zone_speed = speed;
        }
        if let (false, Some(start)) = (self.school_active, reroute.school_start) {
            self.school_active = true;
            self.school_start_distance = start;
        }
        self.reroute_restored = true;
    }

    fn update_road_class(&mut self, input: &Input<'_>, announcement: Option<Segment>) {
        let distance = self.total_distance;
        let previous = self.road_progress.replace((input.last_update, distance));
        let motion_valid = input.forward_motion
            && !input.pt_timeout
            && distance.is_finite()
            && previous.is_none_or(|(timestamp, previous_distance)| {
                input.last_update.checked_sub(timestamp).is_some_and(|age| {
                    age <= ROUTE_TIMEOUT_NS
                        && distance >= previous_distance
                        && (age > 0 || distance == previous_distance)
                })
            });
        let position_stale = input.position_timestamp != 0
            && input
                .last_update
                .checked_sub(input.position_timestamp)
                .is_none_or(|age| age > POSITION_TIMEOUT_NS);
        if !motion_valid || position_stale {
            self.road_segments.clear();
        }
        if let Some(segment) = announcement {
            if segment.route == 2 || (segment.route <= 1 && self.road_path != Some(segment.path)) {
                self.road_segments.clear();
                self.road_path = Some(segment.path);
            }
            let fresh = input
                .last_update
                .checked_sub(input.segment_timestamp)
                .is_some_and(|age| age <= ROUTE_TIMEOUT_NS);
            if motion_valid && fresh && segment.road != 7 && segment.offset < 8191 {
                if segment.offset == 0 {
                    self.road_class = segment.road;
                    self.road_segments.retain(|(start, _)| *start > distance);
                } else if !position_stale && segment.route <= 1 {
                    // The offset is relative to this announcement's odometer, not
                    // to the next update. Keep only the nearest announced starts.
                    let start = distance + f64::from(segment.offset);
                    if let Some(entry) = self
                        .road_segments
                        .iter_mut()
                        .find(|(other, _)| (*other - start).abs() < 5.)
                    {
                        *entry = (start, segment.road);
                    } else {
                        self.road_segments.push((start, segment.road));
                    }
                    self.road_segments.sort_by(|a, b| a.0.total_cmp(&b.0));
                    self.road_segments.truncate(MAX_ROAD_SEGMENTS);
                }
            }
        }
        let reached = self
            .road_segments
            .partition_point(|(start, _)| *start <= distance);
        if reached > 0 {
            self.road_class = self.road_segments[reached - 1].1;
            self.road_segments.drain(..reached);
        }
    }
}
