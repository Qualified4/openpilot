//! N16 navigation input for eGPU and Jetlink models: carrot's
//! `map_client.MapInput` `navigation` half. Subscribed only while such a
//! graph is connected: navInstructionCarrot is invalid without a route and
//! must not join modeld's ordinary input checks.
//!
//! Without an external route, the stock navigation's ADASIS city turn
//! (carState `vehicleNaviTurn*`, source 2) fills the same input as one
//! `turn left|right` maneuver. The map half (`nav_map`) stays zero.
use crate::Error;
use openpilot_cereal::{car_capnp::car_state, custom_capnp::carrot_man, log_capnp::event};
use openpilot_mapsd::output::DEMAND_PATH;
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options as SubscriberOptions, Topic},
};
use openpilot_modeld::navigation::{navigation_input, Maneuver, NAVIGATION_LEN};
use std::time::Duration;

/// card reports the ADASIS receiver as source 2.
const ADASIS_SOURCE: u8 = 2;
/// card holds a passed turn down to -35 m; inside that the turn is held at 0 m
/// (carrot-man `vehicle_turn.rs` HOLD_END_M).
const HOLD_END_M: f32 = -35.;
/// carrot-man `vehicle_turn.rs` MAX_DISTANCE_M, so ATC and this input start together.
const MAX_DISTANCE_M: f32 = 2500.;
const CAR_STATE_FRESH_S: f64 = 0.35;
const CARROT_MAN_FRESH_S: f64 = 1.;

/// carState's stock-navigation turn plus carrot-man's view of external navigation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StockTurn {
    pub source: u8,
    pub info: i8,
    pub distance: f32,
    pub fresh: bool,
    pub external_active: bool,
}

impl StockTurn {
    pub fn read(
        car: &Topic,
        car_state: car_state::Reader<'_>,
        carrot: &Topic,
        carrot_man: carrot_man::Reader<'_>,
        now: f64,
    ) -> Self {
        Self {
            source: car_state.get_vehicle_navi_turn_source(),
            info: car_state.get_vehicle_navi_turn_info(),
            distance: car_state.get_vehicle_navi_turn_distance(),
            fresh: fresh(
                car.valid && car.alive,
                now - car.receive_time,
                CAR_STATE_FRESH_S,
            ),
            // A silent carrot-man proves nothing: stay off the stock turn.
            external_active: !fresh(
                carrot.seen && carrot.valid,
                now - carrot.receive_time,
                CARROT_MAN_FRESH_S,
            ) || external_navigation(
                carrot_man
                    .get_navi_owner()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or("x"),
                carrot_man.get_active_carrot(),
                carrot_man.get_n_go_pos_dist(),
                carrot_man.get_x_turn_info(),
                car_state.get_vehicle_navi_turn_info(),
            ),
        }
    }
}

/// `indicator.rs` `fresh`: valid (and alive) and received within `limit` s.
fn fresh(ok: bool, age: f64, limit: f64) -> bool {
    ok && (0. ..limit).contains(&age)
}

/// carrot-man's ATC `external` (`carrot-man/src/serv/tick.rs:212-215`) read back
/// from carrotMan:
/// - `navi_active` is `naviOwner != ""` (`wire.rs:119-121`, `serv/projection.rs:25`).
/// - `active_count > 0 || active_kisa_count > 0` (incl. KISA) is a pre-override
///   `active_carrot` of 1 or 2 (`serv/tick.rs:62-73`); the legacy SDI override to
///   3/4/5 needs `external_active` (`serv/tick.rs:154-170`), but 4/5/6 also come
///   from the vehicle camera/school/section overrides without external navigation
///   (`serv/tick.rs:180-207`), so only 1..=3 is taken as proof.
/// - `goal_distance > 0` is `nGoPosDist > 0` (`wire.rs:104`).
/// - `turn_info >= 0` is `xTurnInfo >= 0` (`wire.rs:73-76`), except that with no
///   external navigation ATC publishes the ADASIS side there (`vehicle_turn`, only
///   when `!external`): an `xTurnInfo` equal to the stock side is not proof, and
///   it points the same way, so desire and this input cannot disagree.
///
/// The ambiguous 4/5/6 case without a turn, goal or owner leaves no external turn
/// for desire, so it cannot set desire and this input against each other.
pub fn external_navigation(
    owner: &str,
    active_carrot: i32,
    goal_distance: i32,
    turn_info: i32,
    stock_info: i8,
) -> bool {
    !owner.is_empty()
        || (1..=3).contains(&active_carrot)
        || goal_distance > 0
        || (turn_info >= 0 && turn_info != i32::from(stock_info))
}

/// The ADASIS fallback alone: one turn, or zeros.
pub fn stock_input(stock: StockTurn) -> [f32; NAVIGATION_LEN] {
    let modifier = match stock.info {
        1 => "left",
        2 => "right",
        _ => return [0.; NAVIGATION_LEN],
    };
    let distance = stock.distance;
    if stock.external_active
        || !stock.fresh
        || stock.source != ADASIS_SOURCE
        || !distance.is_finite()
        || distance <= HOLD_END_M
        || distance > MAX_DISTANCE_M
    {
        return [0.; NAVIGATION_LEN];
    }
    let distance = if distance <= 0. { 0. } else { distance };
    navigation_input(
        [Maneuver {
            distance,
            kind: "turn",
            modifier,
        }],
        0.,
    )
}

/// `external` is the external route's input when its instruction is fresh,
/// valid and non-empty; it wins even when zero (a passed maneuver).
pub fn select(external: Option<[f32; NAVIGATION_LEN]>, stock: StockTurn) -> [f32; NAVIGATION_LEN] {
    external.unwrap_or_else(|| stock_input(stock))
}

/// An external read error stays an error (zeroed by the caller) before the
/// stock turn is read: a broken subscriber never lets ADASIS through alone.
fn combine(
    external: Result<Option<[f32; NAVIGATION_LEN]>, Error>,
    stock: impl FnOnce() -> StockTurn,
) -> Result<[f32; NAVIGATION_LEN], Error> {
    Ok(select(external?, stock()))
}

#[derive(Default)]
pub struct NavigationInput {
    subscriber: Option<SubMaster>,
    demand_at: f64,
}

impl NavigationInput {
    /// Zeros unless `wanted`; then the external route, else the stock turn.
    /// `stock` is only built when wanted. An Err (subscriber or message) is
    /// zeroed by the caller, the ADASIS turn included.
    pub fn update(
        &mut self,
        wanted: bool,
        speed: f64,
        stock: impl FnOnce() -> StockTurn,
    ) -> Result<[f32; NAVIGATION_LEN], Error> {
        if !wanted {
            self.subscriber = None;
            return Ok([0.; NAVIGATION_LEN]);
        }
        combine(self.external(speed), stock)
    }

    fn external(&mut self, speed: f64) -> Result<Option<[f32; NAVIGATION_LEN]>, Error> {
        let subscriber = match &mut self.subscriber {
            Some(subscriber) => subscriber,
            None => self.subscriber.insert(SubMaster::for_runtime(
                &["navInstructionCarrot"],
                SubscriberOptions::default(),
            )?),
        };
        subscriber.update(Duration::ZERO)?;
        let now = crate::clock::monotonic();
        if now - self.demand_at >= 1. {
            self.demand_at = now;
            let _ = std::fs::write(DEMAND_PATH, b"1");
        }
        let topic = subscriber.state.topic("navInstructionCarrot")?;
        let age = now - topic.receive_time;
        if !topic.seen || !topic.valid || !(0. ..2.).contains(&age) {
            return Ok(None);
        }
        let event::Which::NavInstructionCarrot(instruction) = topic.event()?.which()? else {
            return Ok(None);
        };
        let maneuvers = instruction?.get_all_maneuvers()?;
        if maneuvers.is_empty() {
            return Ok(None);
        }
        let mut owned = Vec::with_capacity(maneuvers.len() as usize);
        for maneuver in maneuvers.iter() {
            owned.push((
                maneuver.get_distance(),
                maneuver.get_type()?.to_str().unwrap_or("").to_owned(),
                maneuver.get_modifier()?.to_str().unwrap_or("").to_owned(),
            ));
        }
        let traveled = (speed.max(0.) * age) as f32;
        Ok(Some(navigation_input(
            owned.iter().map(|(distance, kind, modifier)| Maneuver {
                distance: *distance,
                kind,
                modifier,
            }),
            traveled,
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEFT: usize = 15;
    const RIGHT: usize = 10;
    const DIST: usize = NAVIGATION_LEN - 1;
    const ZERO: [f32; NAVIGATION_LEN] = [0.; NAVIGATION_LEN];

    fn turn(info: i8, distance: f32) -> StockTurn {
        StockTurn {
            source: 2,
            info,
            distance,
            fresh: true,
            external_active: false,
        }
    }

    fn only(index: usize, distance: f32) -> [f32; NAVIGATION_LEN] {
        let mut expected = ZERO;
        expected[index] = 1.;
        expected[DIST] = distance;
        expected
    }

    #[test]
    fn unwanted_is_zero_unsubscribed_and_never_reads_stock() {
        let mut navigation = NavigationInput::default();
        let result = navigation
            .update(false, 10., || panic!("stock read while unwanted"))
            .unwrap();
        assert_eq!(result, ZERO);
        assert!(navigation.subscriber.is_none());
    }

    #[test]
    fn external_route_wins_even_when_zero() {
        let stock = turn(1, 50.);
        let external = only(RIGHT, 0.8);
        assert_eq!(select(Some(external), stock), external);
        assert_eq!(select(Some(ZERO), stock), ZERO);
        assert_eq!(select(None, stock), only(LEFT, 0.5));
    }

    #[test]
    fn kisa_active_blocks_stock_while_instruction_is_invalid() {
        // KISA: navInstructionCarrot published invalid (wire.rs:162, 212), carrotMan
        // activeCarrot 2 (tick.rs:62).
        let external_active = external_navigation("", 2, 0, -1, 1);
        assert!(external_active);
        let stock = StockTurn {
            external_active,
            ..turn(1, 120.)
        };
        assert_eq!(select(None, stock), ZERO);
    }

    #[test]
    fn external_navigation_matches_carrot_man_fields() {
        assert!(!external_navigation("", 0, 0, -1, -1));
        assert!(external_navigation("tmap_legacy", 0, 0, -1, -1));
        assert!(external_navigation("", 1, 0, -1, -1));
        assert!(external_navigation("", 3, 0, -1, -1));
        assert!(external_navigation("", 0, 1200, -1, -1));
        // External right turn while stock says left.
        assert!(external_navigation("", 5, 0, 2, 1));
        // ATC echo of the stock side, vehicle camera override.
        assert!(!external_navigation("", 5, 0, 1, 1));
        assert!(!external_navigation("", 6, 0, -1, 2));
    }

    #[test]
    fn stock_turn_maps_left_and_right() {
        assert_eq!(stock_input(turn(1, 120.)), only(LEFT, 1.2));
        assert_eq!(stock_input(turn(2, 120.)), only(RIGHT, 1.2));
        assert_eq!(stock_input(turn(2, 2500.)), only(RIGHT, 25.));
    }

    #[test]
    fn passed_turn_holds_zero_metres_until_card_drops_it() {
        let held = stock_input(turn(1, -10.));
        assert_eq!(held, only(LEFT, 0.));
        assert_eq!(held[DIST].to_bits(), 0f32.to_bits());
        assert_eq!(stock_input(turn(1, -0.)), only(LEFT, 0.));
        assert_eq!(stock_input(turn(1, -0.))[DIST].to_bits(), 0f32.to_bits());
        assert_eq!(stock_input(turn(1, -34.9)), only(LEFT, 0.));
        assert_eq!(stock_input(turn(1, -35.)), ZERO);
        assert_eq!(stock_input(turn(1, -35.1)), ZERO);
    }

    #[test]
    fn everything_else_is_zero() {
        for info in [-1, 0, 3, 4, 5, 6, 7, 8, 9, 10] {
            assert_eq!(stock_input(turn(info, 120.)), ZERO, "info {info}");
        }
        for source in [0, 1, 3] {
            assert_eq!(
                stock_input(StockTurn {
                    source,
                    ..turn(1, 120.)
                }),
                ZERO
            );
        }
        for distance in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 2500.1] {
            assert_eq!(stock_input(turn(1, distance)), ZERO, "distance {distance}");
        }
        assert_eq!(
            stock_input(StockTurn {
                fresh: false,
                ..turn(1, 120.)
            }),
            ZERO
        );
    }

    #[test]
    fn external_error_is_an_error_without_reading_stock() {
        let failed = combine(Err(Error::Contract("test")), || panic!("stock read"));
        assert!(failed.is_err());
        assert_eq!(failed.unwrap_or(ZERO), ZERO);
        assert_eq!(
            combine(Ok(None), || turn(2, 30.)).unwrap(),
            only(RIGHT, 0.3)
        );
    }

    #[test]
    fn freshness() {
        assert!(fresh(true, 0.34, CAR_STATE_FRESH_S));
        assert!(!fresh(true, 0.36, CAR_STATE_FRESH_S));
        assert!(!fresh(false, 0.1, CAR_STATE_FRESH_S));
        assert!(!fresh(true, -0.1, CAR_STATE_FRESH_S));
        assert!(!fresh(true, f64::NAN, CAR_STATE_FRESH_S));
    }
}
