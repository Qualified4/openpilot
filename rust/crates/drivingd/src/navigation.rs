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
                carrot_man
                    .get_navi_lifecycle()
                    .ok()
                    .and_then(|s| s.to_str().ok())
                    .unwrap_or(""),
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

/// The only ownerless `naviLifecycle` carrot-man publishes with no external
/// navigation (`carrot-man/src/wire.rs` `lifecycle`). Anything else ownerless,
/// "connected" or an unexpected or unreadable value, keeps the stock turn off.
const IDLE: &str = "idle";

/// carrot-man's ATC `external` (`carrot-man/src/serv/tick.rs:212-215`) read back
/// from carrotMan:
/// - `navi_active` is `naviOwner != ""` (`wire.rs`, `serv/projection.rs:25`).
/// - `active_count > 0 || active_kisa_count > 0` (incl. KISA), and a turn or
///   goal navd filled into `nav` on the tick those counters reach 0, are
///   `naviLifecycle == "connected"` without an owner (`wire.rs` `lifecycle`,
///   from carrot-man's own `external`). Any ownerless value other than "idle"
///   blocks (fail-closed).
///   `activeCarrot` cannot say it: the vehicle bump/school/section overrides
///   (`serv/tick.rs:193-207`) replace KISA's 2 with 5/6/4, and the same 4/5/6 come
///   from the stock navigation alone. 1..=3 still counts as proof.
/// - `goal_distance > 0` is `nGoPosDist > 0`.
/// - `turn_info >= 0` is `xTurnInfo >= 0`, except that with no external
///   navigation ATC publishes the ADASIS side there (`vehicle_turn`, only when
///   `!external`). An `xTurnInfo` equal to the stock side is that echo: while any
///   source is connected, or navd refills the turn after the reset, the
///   lifecycle already blocks.
pub fn external_navigation(
    owner: &str,
    lifecycle: &str,
    active_carrot: i32,
    goal_distance: i32,
    turn_info: i32,
    stock_info: i8,
) -> bool {
    !owner.is_empty()
        || lifecycle != IDLE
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
    const CONNECTED: &str = "connected";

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
        // KISA: navInstructionCarrot invalid, no owner, activeCarrot 2 or, after
        // the vehicle bump/section/school override, 5/4/6.
        for active_carrot in [2, 4, 5, 6] {
            for turn_info in [-1, 1, 2] {
                let external_active =
                    external_navigation("", CONNECTED, active_carrot, 0, turn_info, 1);
                assert!(external_active, "{active_carrot} {turn_info}");
                let stock = StockTurn {
                    external_active,
                    ..turn(1, 120.)
                };
                assert_eq!(select(None, stock), ZERO);
            }
        }
    }

    #[test]
    fn stock_alone_passes_through_vehicle_overrides() {
        // Stock school zone 6, bump 5, section 4 with nothing connected.
        for active_carrot in [0, 4, 5, 6] {
            for turn_info in [-1, 1] {
                let external_active =
                    external_navigation("", "idle", active_carrot, 0, turn_info, 1);
                assert!(!external_active, "{active_carrot} {turn_info}");
                let stock = StockTurn {
                    external_active,
                    ..turn(1, 120.)
                };
                assert_eq!(select(None, stock), only(LEFT, 1.2));
            }
        }
    }

    #[test]
    fn external_navigation_matches_carrot_man_fields() {
        assert!(!external_navigation("", "idle", 0, 0, -1, -1));
        assert!(external_navigation("tmap_legacy", "guiding", 0, 0, -1, -1));
        assert!(external_navigation("tmap_legacy", "idle", 0, 0, -1, -1));
        assert!(external_navigation("", CONNECTED, 0, 0, -1, -1));
        assert!(external_navigation("", "idle", 1, 0, -1, -1));
        assert!(external_navigation("", "idle", 3, 0, -1, -1));
        assert!(external_navigation("", "idle", 0, 1200, -1, -1));
        // A turn the other way than stock.
        assert!(external_navigation("", "idle", 5, 0, 2, 1));
        assert!(external_navigation("", "idle", 0, 0, 2, 1));
        assert!(external_navigation("", "idle", 0, 0, 1, -1));
        // ATC echo of the stock side with nothing connected.
        assert!(!external_navigation("", "idle", 5, 0, 1, 1));
        assert!(!external_navigation("", "idle", 0, 0, 2, 2));
        // The same direction while connected is still blocked: a KISA or
        // external turn agreeing in side may be another junction.
        assert!(external_navigation("", CONNECTED, 6, 0, 1, 1));
        assert!(external_navigation("", CONNECTED, 0, 0, 2, 2));
        // An unreadable lifecycle reads as "" (StockTurn::read) and blocks.
        assert!(external_navigation("", "", 6, 0, -1, 1));
    }

    #[test]
    fn stock_alone_passes_left_and_right() {
        // No navd, no KISA: carrot-man publishes "idle", activeCarrot 0/4/5/6,
        // and xTurnInfo is the ADASIS echo or -1.
        for stock_info in [1_i8, 2] {
            for active_carrot in [0, 4, 5, 6] {
                for turn_info in [-1, i32::from(stock_info)] {
                    let external_active =
                        external_navigation("", IDLE, active_carrot, 0, turn_info, stock_info);
                    assert!(!external_active, "{stock_info} {active_carrot} {turn_info}");
                    let stock = StockTurn {
                        external_active,
                        ..turn(stock_info, 120.)
                    };
                    let picked = select(None, stock);
                    assert_ne!(picked, ZERO, "{stock_info} {active_carrot}");
                    assert_eq!(picked, stock_input(turn(stock_info, 120.)));
                }
            }
        }
    }

    #[test]
    fn ownerless_lifecycle_other_than_idle_blocks() {
        for lifecycle in ["guiding", "stopped", "arrived", "unknown", ""] {
            for stock_info in [1_i8, 2] {
                assert!(
                    external_navigation("", lifecycle, 6, 0, i32::from(stock_info), stock_info),
                    "{lifecycle:?} {stock_info}"
                );
            }
        }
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
