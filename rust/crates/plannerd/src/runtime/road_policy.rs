//! Suspension requires explicit, current route metadata; absent categories do not count.
use super::views::Views;
use crate::Error;
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::state::State;

/// Unreadable route data never suspends the traffic light stop.
pub(super) fn suspended(views: &Views<'_>, now: f64) -> bool {
    read(views, now).unwrap_or(false)
}
fn read(views: &Views<'_>, now: f64) -> Result<bool, Error> {
    let status = service(views.0, "carrotNavi");
    if !status.fresh(now, 2.) {
        return Ok(false);
    }
    let event = views.0.topic("carrotNavi")?.event()?;
    let navi = match event.which()? {
        event::CarrotNavi(value) => value?,
        _ => return Ok(false),
    };
    let lane = navi.get_lane_current()?;
    let lane_meta = lane.get_meta()?;
    let navigation = navi.get_navigation_status()?;
    Ok(RoadPolicy {
        service: status,
        schema_version: navi.get_schema_version(),
        connected: navi.get_connected(),
        session_id: navi.get_session_id()?.to_str()?,
        navigation_present: navigation.get_meta()?.get_present(),
        off_route: navigation.get_off_route(),
        lane_present: lane_meta.get_present(),
        road_category_valid: lane.get_road_category_valid(),
        road_category: u8::try_from(lane.get_road_category()).unwrap_or(u8::MAX),
        received_mono_ns: lane_meta.get_received_mono_time_nanos(),
    }
    .suspended(now))
}
fn service(state: &State, name: &str) -> Service {
    state.topic(name).map_or(Service::default(), |t| Service {
        seen: t.seen,
        valid: t.valid,
        alive: t.alive,
        receive_time: t.receive_time,
    })
}
#[derive(Clone, Copy, Debug, Default)]
struct Service {
    seen: bool,
    valid: bool,
    alive: bool,
    receive_time: f64,
}
impl Service {
    fn fresh(self, now: f64, max_age: f64) -> bool {
        self.seen
            && self.valid
            && self.alive
            && (0. ..=max_age).contains(&(now - self.receive_time))
    }
}
#[derive(Debug, Default)]
struct RoadPolicy<'a> {
    service: Service,
    schema_version: u16,
    connected: bool,
    session_id: &'a str,
    navigation_present: bool,
    off_route: bool,
    lane_present: bool,
    road_category_valid: bool,
    road_category: u8,
    received_mono_ns: u64,
}
impl RoadPolicy<'_> {
    fn suspended(&self, now: f64) -> bool {
        self.service.fresh(now, 2.)
            && self.schema_version == 1
            && self.connected
            && !self.session_id.is_empty()
            && !(self.navigation_present && self.off_route)
            && self.lane_present
            && self.road_category_valid
            && matches!(self.road_category, 0 | 1)
            && self.received_mono_ns > 0
            && (0. ..=10.).contains(&(now - self.received_mono_ns as f64 / 1e9))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn explicit_fresh_category_required_and_route_departure_cancels() {
        let mut policy = RoadPolicy {
            service: Service {
                seen: true,
                alive: true,
                valid: true,
                receive_time: 20.,
            },
            schema_version: 1,
            connected: true,
            session_id: "route",
            lane_present: true,
            road_category_valid: true,
            received_mono_ns: 19_000_000_000,
            ..RoadPolicy::default()
        };
        assert!(policy.suspended(20.));
        policy.road_category_valid = false;
        assert!(!policy.suspended(20.));
        policy.road_category_valid = true;
        policy.off_route = true;
        assert!(policy.suspended(20.));
        policy.navigation_present = true;
        assert!(!policy.suspended(20.));
        policy.off_route = false;
        assert!(!policy.suspended(22.01));
    }
}
