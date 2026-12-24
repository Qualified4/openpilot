use super::{
    bump_crossing::{self, Limit},
    speed::{countdown, current_speed},
    turn::turn_mapping,
    CarState, CarrotServ, TickInput,
};
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct Decision {
    pub desired_speed: f64,
    pub source: String,
    pub atc_type: String,
    pub route_speed: f64,
    pub vturn_speed: f64,
    pub published_road_limit: f64,
    pub rear_holding: bool,
    pub rear_remaining: f64,
    pub vehicle_display: (bool, i64, bool),
    pub vehicle_available: bool,
    pub safety_rejection: String,
    pub decel_provider: String,
    pub debug_text: String,
    pub position_speed: f64,
    /// Stock-navigation ADASIS turn published as `xTurnInfo`/`xDistToTurn` for this tick only.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub vehicle_turn: Option<(i64, f64)>,
    /// This tick's ATC `external`: external navigation owns the turn, so
    /// `naviLifecycle` stays off "idle" (`wire.rs` `lifecycle`).
    #[serde(skip)]
    pub external_navigation: bool,
    /// Number of the bump crossing that sets this speed, once the front wheels are over: its
    /// braking is over.
    #[serde(skip)]
    pub bump_released: Option<u32>,
}

impl CarrotServ {
    pub fn tick(&mut self, input: TickInput) -> Decision {
        let car = input.car.as_ref().filter(|_| input.selfdrive_alive);
        let (v_ego, delta) = if let Some(car) = car {
            let delta = input.distance_traveled - self.speed.total_distance;
            self.speed.total_distance = input.distance_traveled;
            (car.v_ego, delta)
        } else {
            (0., 0.)
        };
        self.gps.bearing = self.update_gps(&input.gps, (v_ego, input.now));
        self.nav.speed_distance = (self.nav.speed_distance - delta).max(-1000.);
        if self.settings.control_mode <= 0
            || (self.nav.speed_type == 22 && self.settings.control_mode < 2)
            || (self.nav.speed_type == 7 && self.settings.control_mode < 3)
        {
            self.disabled_safety = self.safety_identity();
            self.nav.speed_type = -1;
            self.nav.speed_limit = 0.;
            self.nav.speed_distance = 0.;
        }
        self.nav.x_turn_distance -= delta;
        self.nav.x_next_turn_distance -= delta;
        self.nav.active_count = (self.nav.active_count - 1).max(0);
        self.nav.active_sdi_count = (self.nav.active_sdi_count - 1).max(0);
        self.nav.active_kisa_count = (self.nav.active_kisa_count - 1).max(0);
        let navigation_changed = self.update_external();
        if !self.speed.external_active {
            if let Some(car) = car.filter(|c| c.speed_limit > 0.) {
                self.nav.road_limit = car.speed_limit;
            }
        }
        let road_changed = self.nav.road_limit != self.nav.last_road_limit;
        self.nav.last_road_limit = self.nav.road_limit;
        self.nav.active_carrot = if self.nav.active_kisa_count > 0 {
            2
        } else if self.nav.active_count > 0 {
            if self.nav.active_sdi_count > 0 {
                2
            } else {
                1
            }
        } else {
            0
        };
        let external_navigation = self.nav.active_carrot > 0;
        let mut limit_speed = 200.;
        if self.settings.road_limit_offset >= 0.
            && self.nav.active_carrot >= 2
            && (!self.has_control || self.road_limit_valid)
            && self.nav.road_limit >= 30.
        {
            let offset = if self.settings.is_metric {
                self.settings.road_limit_offset
            } else {
                self.settings.road_limit_offset * 0.621371192237334
            };
            limit_speed = self.nav.road_limit + offset;
        }
        if self.nav.active_carrot <= 1 {
            self.nav.speed_type = -1;
            self.nav.turn_info = -1;
            self.nav.next_turn_info = -1;
            self.nav.sdi_type = -1;
            self.nav.block_type = -1;
            self.nav.secondary_block_type = -1;
            self.nav.turn_type = -1;
            self.nav.next_turn_type = -1;
            self.nav.road_category = 8;
            self.nav.goal_distance = 0.;
        }
        let mut debug_text = String::new();
        if self.nav.active_carrot <= 1 || self.nav.active_kisa_count > 0 {
            if let Some(instruction) = &input.nav_instruction {
                self.nav.goal_distance = instruction.distance_remaining.trunc();
                self.nav.goal_time = instruction.time_remaining.trunc();
                if self.nav.active_kisa_count <= 0 && instruction.speed_limit > 0. {
                    self.nav.road_limit =
                        (instruction.speed_limit * 3.6).round_ties_even().max(30.);
                }
                self.nav.x_turn_distance = instruction.maneuver_distance.trunc();
                self.nav.main_text = instruction.primary_text.clone();
                self.main_text_python_json = None;
                self.nav.turn_info = -1;
                for kind in [
                    12, 16, 1000, 1001, 1002, 1003, 1006, 1007, 13, 19, 102, 105, 112, 115, 101,
                    104, 111, 114, 7, 44, 17, 75, 76, 118, 6, 43, 73, 74, 123, 124, 117, 131, 132,
                    140, 141, 133, 134, 135, 136, 137, 138, 139, 142, 14, 201, 51, 52, 53, 54, 55,
                    153, 154, 249,
                ] {
                    let mapping = turn_mapping(kind, true);
                    if mapping.0 == instruction.kind && mapping.1 == instruction.modifier {
                        self.nav.turn_info = mapping.2;
                        break;
                    }
                }
                let display = if self.settings.is_metric {
                    self.nav.road_limit
                } else {
                    self.nav.road_limit * 0.621371192237334
                };
                debug_text = format!(
                    "{display:.0},{},{} ",
                    instruction.kind, instruction.modifier
                );
            }
        }
        let (rear_speed, rear_remaining) = self.rear_camera(car, delta);
        if self.nav.speed_type < 0
            || (!matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance < -250.)
        {
            self.nav.speed_type = -1;
            self.nav.speed_distance = 0.;
            self.nav.speed_limit = 0.;
        }
        if self.nav.turn_info < 0 || self.nav.x_turn_distance < -50. {
            if self.nav.x_turn_distance > 0. {
                self.nav.x_turn_distance = 0.;
            }
            self.nav.turn_info = -1;
            self.nav.x_next_turn_distance = 0.;
            self.nav.next_turn_info = -1;
        }
        let mut sdi_speed = 250.;
        let legacy = self.speed.external_active
            && self.nav.speed_limit > 0.
            && (self.nav.speed_distance > 0. || matches!(self.nav.speed_type, 100 | 101))
            && self.nav.active_carrot > 0
            && (self.nav.speed_type != 22 || self.bump_active(self.nav.speed_distance));
        if legacy {
            let safe_sec = if self.nav.speed_type == 22 {
                self.settings.bump_time
            } else {
                self.settings.control_end
            };
            sdi_speed = 250_f64.min(current_speed(
                self.nav.speed_distance,
                (self.nav.speed_limit, safe_sec),
                self.settings.deceleration,
            ));
            self.nav.active_carrot = if self.nav.speed_type == 22 { 5 } else { 3 };
            if self.nav.speed_type == 4
                || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            {
                sdi_speed = self.nav.speed_limit;
                self.nav.active_carrot = 4;
            }
        }
        let mut vehicle_camera = 250.;
        let mut vehicle_bump = 250.;
        let mut school = 250.;
        let mut section = 250.;
        let bump_limit = match car {
            Some(car) => self.bump_crossing.update(&bump_crossing::Sample {
                now: input.now,
                pose: input.pose,
                odometer: input.distance_traveled,
                bump: self.vehicle_bump(car).then_some(car.speed_bump_distance),
                v_ego: car.v_ego,
                ego_kph: cluster_kph(car),
            }),
            None => {
                self.bump_crossing.pause();
                Limit::Full
            }
        };
        // Past the rear wheels' impact the bump is gone for everything below, the display included.
        let crossed = car
            .filter(|_| bump_limit == Limit::Ended)
            .map(|car| CarState {
                speed_bump_distance: 0.,
                ..car.clone()
            });
        let car = crossed.as_ref().or(car);
        if let Some(car) = car {
            let cap = self.section_target(car, input.now);
            // Only replace the persistent section warning, never point limits.
            let section_floor = car.speed_limit_distance == 1.
                && cap.is_some_and(|v| v > car.vehicle_navi_speed * self.settings.safety_factor);
            if self.vehicle_camera(car) && !section_floor {
                vehicle_camera = current_speed(
                    car.speed_limit_distance,
                    (
                        car.speed_limit * self.settings.safety_factor,
                        self.settings.control_end,
                    ),
                    self.settings.deceleration,
                );
            }
            let vehicle_camera_points = self.vehicle_camera_points_speed(car);
            vehicle_camera = vehicle_camera.min(vehicle_camera_points);
            if self.vehicle_bump(car) {
                vehicle_bump = current_speed(
                    car.speed_bump_distance,
                    (self.settings.bump_speed, self.settings.bump_time),
                    self.settings.deceleration,
                );
                if let Limit::AtLeast(kph) = bump_limit {
                    vehicle_bump = vehicle_bump.max(kph);
                }
                self.nav.active_carrot = 5;
            }
            if self.vehicle_school(car) {
                school = 30.;
                self.nav.active_carrot = 6;
            }
            if self.vehicle_section(car) {
                section = cap.unwrap_or(car.vehicle_navi_speed * self.settings.safety_factor);
                self.nav.active_carrot = 4;
            }
        }
        // After the `active_carrot <= 1` reset and the stale-turn cleanup above, so a turn
        // left in `nav` means external navigation owns it.
        let external = self.speed.external_active
            || external_navigation
            || self.nav.turn_info >= 0
            || self.nav.goal_distance > 0.;
        let vehicle_turn = self.vehicle_turn.apply(
            input.now,
            input.distance_traveled,
            car,
            external,
            self.settings.auto_turn_control,
        );
        let mut atc = self.auto_turn((self.nav.turn_info, self.nav.x_turn_distance), car, true);
        if let Some(turn) = vehicle_turn {
            atc = self.auto_turn((turn.turn_info, turn.distance), car, false);
        }
        let mut next_atc = self.auto_turn(
            (self.nav.next_turn_info, self.nav.x_next_turn_distance),
            car,
            false,
        );
        if !matches!(self.settings.auto_turn_control, 2 | 3) {
            atc.desired = 250.;
            next_atc.desired = 250.;
        }
        if !matches!(self.settings.auto_turn_control, 1 | 2) {
            atc.kind = "none".into();
        }
        let rear_holding = rear_speed < 250. && rear_speed <= sdi_speed;
        sdi_speed = sdi_speed.min(rear_speed);
        if rear_holding {
            self.nav.active_carrot = 3;
        }
        let sdi_source = if rear_holding {
            "cam"
        } else {
            match self.nav.speed_type {
                22 => "bump",
                4 => "section",
                100 => "police",
                101 => "waze",
                _ => "cam",
            }
        };
        let mut candidates = vec![
            (atc.desired, "atc"),
            (next_atc.desired, "atc2"),
            (sdi_speed, sdi_source),
            (vehicle_camera, "hda"),
            (vehicle_bump, "hda_bump"),
            (school, "school"),
            (section, "hda_section"),
            (limit_speed, "road"),
        ];
        if matches!(self.settings.turn_speed_mode, 1 | 2) {
            candidates.push((
                input
                    .vision_speed
                    .abs()
                    .max(self.settings.curve_lower_limit),
                "vturn",
            ));
        }
        let route_speed = (input.route_speed * self.settings.map_turn_factor)
            .max(self.settings.curve_lower_limit);
        if (self.settings.turn_speed_mode == 2
            && self.nav.x_turn_distance > -500.
            && self.nav.x_turn_distance < 500.)
            || matches!(self.settings.turn_speed_mode, 3 | 4)
        {
            candidates.push((route_speed, "route"));
        }
        if let Some((ego, turning, aligned)) = self.corner_floor(car, input.now, input.vision_speed)
        {
            release_curve_limits(&mut candidates, ego, turning, aligned);
        }
        // Keep the pedal override scoped to its own source. A newly
        // introduced point must not lift another, independent limit.
        let slowest_other = |own: &[&str]| {
            candidates
                .iter()
                .filter(|(_, source)| !own.contains(source))
                .copied()
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap_or((250., "none"))
        };
        let camera_cap = car
            .filter(|c| !c.vehicle_navi_camera_points.is_empty() && self.point_control(c))
            .map(|_| slowest_other(&["hda", "hda_section"]));
        // While the pedal is down the driver sets the speed over every limit.
        let bump_cap = car
            .filter(|c| !c.gas_pressed)
            .map(|_| slowest_other(&["hda_bump"]));
        let (desired, source) = candidates
            .into_iter()
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((250., "none"));
        let (desired_speed, source) = if let Some(car) = car {
            self.gas_floor(car, desired, source, road_changed, input.now)
        } else {
            (desired, source.into())
        };
        let independent_cap = match self.speed.last_source.as_str() {
            "hda" | "hda_section" => camera_cap,
            "hda_bump" => bump_cap,
            _ => None,
        };
        let (desired_speed, source) = match independent_cap {
            Some((limit, name)) if source == "gas" && desired_speed > limit => (limit, name.into()),
            _ => (desired_speed, source),
        };
        if car.is_some() {
            debug_text.push_str(&format!("route={route_speed:.1}"));
        }
        let (left_speed, speed_distance, speed_rearmed, left_turn, turn_distance, turn_rearmed) =
            if self.settings.countdown_mode > 0 {
                let distance = self.countdown_distance(car);
                let previous = (
                    self.speed.speed_countdown_distance,
                    self.speed.left_speed_seconds,
                );
                // A nearby point may be inside the regular rearm threshold.
                // Do not inherit zero seconds from a passed virtual warning.
                let close_handoff = previous == (1., 0)
                    && distance > 1.
                    && distance - 1. <= 20_f64.max(v_ego * 2.)
                    && car.is_some_and(|c| self.trusted_distance(c).is_some());
                let (speed, sd, sr) = countdown(
                    distance,
                    if close_handoff { (0., 100) } else { previous },
                    v_ego,
                );
                let (turn, td, tr) = countdown(
                    self.nav.x_turn_distance,
                    (
                        self.speed.turn_countdown_distance,
                        self.speed.left_turn_seconds,
                    ),
                    v_ego,
                );
                (speed, sd, sr, turn, td, tr)
            } else {
                (100, 0., false, 100, 0., false)
            };
        self.speed.speed_countdown_distance = speed_distance;
        self.speed.turn_countdown_distance = turn_distance;
        self.speed.left_speed_seconds = left_speed;
        self.speed.left_turn_seconds = left_turn;
        self.countdown_alert(
            if navigation_changed || speed_rearmed || turn_rearmed {
                100
            } else {
                left_speed.min(left_turn)
            },
            &source,
            v_ego * 3.6,
        );
        self.update_command();
        let selection = self.projected.as_ref().map(|p| &p.selection);
        let owner = selection.and_then(|s| s.snapshot.as_ref());
        let road_limit = if owner.is_some_and(|s| s.source == crate::sources::Source::NaverV1)
            && !self.road_limit_valid
        {
            0.
        } else {
            self.nav.road_limit
        };
        let safety_rejection = selection
            .and_then(|s| {
                crate::sources::safety::navigation_safety(
                    s,
                    crate::sources::safety::SafetyPolicy {
                        mode: self.settings.control_mode,
                        safety_factor: self.settings.safety_factor,
                        bump_speed_kph: self.settings.bump_speed,
                    },
                )
                .1
            })
            .unwrap_or(if owner.is_some() && !self.external_safety() {
                "passed"
            } else {
                ""
            })
            .into();
        let provider = if matches!(
            source.as_str(),
            "hda" | "hda_bump" | "hda_section" | "school"
        ) {
            "hda"
        } else if owner.is_some()
            && matches!(
                source.as_str(),
                "cam" | "bump" | "section" | "navi" | "atc" | "atc2" | "route"
            )
        {
            owner.map_or("none", |s| s.source.name())
        } else if source == "vturn" {
            "vision"
        } else {
            "none"
        };
        Decision {
            bump_released: self.bump_crossing.announced(source == "hda_bump"),
            desired_speed,
            source,
            atc_type: atc.kind,
            route_speed,
            vturn_speed: input.vision_speed,
            published_road_limit: road_limit,
            rear_holding,
            rear_remaining,
            vehicle_display: self.vehicle_display(car),
            vehicle_available: car.is_some_and(|c| c.vehicle_navi_available),
            safety_rejection,
            decel_provider: provider.into(),
            debug_text,
            position_speed: v_ego * 3.6,
            vehicle_turn: vehicle_turn.map(|turn| (turn.turn_info, turn.distance)),
            external_navigation: external,
        }
    }
}

fn cluster_kph(car: &CarState) -> f64 {
    let ratio = if car.v_clu_ratio > 0.5 && car.v_clu_ratio <= 1.2 {
        car.v_clu_ratio
    } else {
        1.
    };
    car.v_ego * 3.6 / ratio
}

const PEAK_DEG: f64 = 45.;
const STRAIGHT_DEG: f64 = 15.;
const UNWIND: f64 = 0.8;

fn release_curve_limits(candidates: &mut [(f64, &str)], ego: f64, turning: bool, aligned: bool) {
    for (speed, source) in candidates {
        if (*source == "vturn" && aligned)
            || (turning && matches!(*source, "route" | "atc" | "atc2"))
        {
            *speed = speed.max(ego);
        }
    }
}

impl CarrotServ {
    /// (cluster speed, still unwinding, vision agrees with this corner).
    fn corner_floor(
        &mut self,
        car: Option<&CarState>,
        now: f64,
        vision_speed: f64,
    ) -> Option<(f64, bool, bool)> {
        let continuous = self
            .corner_last_tick
            .is_none_or(|prior| now > prior && now - prior <= 0.5);
        self.corner_last_tick = now.is_finite().then_some(now);
        let car = car.filter(|car| {
            !car.corner_exit_inhibited
                && car.steering_angle_deg.is_finite()
                && car.v_ego.is_finite()
                && car.v_ego >= 0.
        });
        let Some(car) = car.filter(|_| now.is_finite() && continuous) else {
            self.corner_peak = 0.;
            self.corner_exit_direction = None;
            return None;
        };
        let angle = car.steering_angle_deg;
        let prior_peak = self.corner_peak;
        if prior_peak * angle < 0. {
            self.corner_peak = if angle.abs() < STRAIGHT_DEG {
                0.
            } else {
                angle
            };
            self.corner_exit_direction = None;
            return None;
        }

        let ego = cluster_kph(car);
        if !ego.is_finite() {
            self.corner_peak = 0.;
            self.corner_exit_direction = None;
            return None;
        }
        if angle.abs() < STRAIGHT_DEG {
            self.corner_peak = 0.;
            // Keep the floor until the filtered, same-direction candidate catches up.
            let hold = self
                .corner_exit_direction
                .is_some_and(|direction| direction * vision_speed < 0. && vision_speed.abs() < ego);
            if !hold {
                self.corner_exit_direction = None;
            }
            return hold.then_some((ego, false, true));
        }

        if angle.abs() > prior_peak.abs() {
            self.corner_peak = angle;
        }
        let peak = self.corner_peak;
        let turning = peak.abs() >= PEAK_DEG && angle.abs() < UNWIND * peak.abs();
        let aligned = turning && peak * vision_speed < 0.;
        self.corner_exit_direction = aligned.then(|| peak.signum());
        turning.then_some((ego, true, aligned))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::serv::settings::Settings;

    fn serv() -> CarrotServ {
        CarrotServ::new(Settings {
            bump_speed: 25.,
            bump_time: 1.,
            bump_end_distance: 2.,
            control_end: 9.,
            rear_hold_distance: 100.,
            control_mode: 2,
            vehicle_can_control: 1,
            school_control: false,
            camera_control_mode: 1,
            safety_factor: 1.,
            deceleration: 0.5,
            countdown_mode: 0,
            turn_speed_mode: 1,
            map_turn_factor: 1.,
            auto_turn_speed: 40.,
            auto_turn_map_change: 0,
            auto_turn_control: 0,
            auto_turn_end: 6.,
            curve_lower_limit: 30.,
            is_metric: true,
            road_limit_offset: -1.,
            curve_factor: 0.8,
            language: "ko".into(),
        })
    }

    fn car(angle: f64) -> CarState {
        CarState {
            v_ego: 10.,
            steering_angle_deg: angle,
            ..CarState::default()
        }
    }

    fn section_car(distance: f64) -> CarState {
        CarState {
            speed_limit: 70.,
            speed_limit_distance: distance,
            vehicle_navi_active: true,
            vehicle_navi_section_active: true,
            vehicle_navi_speed: 70.,
            vehicle_navi_section_cap: 80.85,
            vehicle_navi_exclude_virtual_1m: false,
            vehicle_navi_camera_points: vec![crate::serv::VehicleCameraPoint {
                speed_limit: 70.,
                distance,
            }],
            v_clu_ratio: 1.,
            v_cruise: 80.,
            ..car(0.)
        }
    }
    fn section_tick(service: &mut CarrotServ, car: CarState, vision: f64) -> Decision {
        service.settings.safety_factor = 1.05;
        service.tick(TickInput {
            now: 1.,
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: vision,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
            car: Some(car),
        })
    }
    #[test]
    fn nav779_eco_and_cruise_bounds() {
        let mut car = section_car(1995.);
        for (cruise, expected) in [
            (80., 80.),
            (90., 80.85),
            (65., 73.5),
            (255., 73.5),
            (f64::NAN, 73.5),
        ] {
            car.v_cruise = cruise;
            let d = section_tick(&mut serv(), car.clone(), 250.);
            assert_eq!(d.desired_speed, expected);
            if cruise == 80. {
                for eco in [0., 2.] {
                    assert_eq!((cruise + eco).min(d.desired_speed), 80.);
                }
            }
        }
    }

    #[test]
    fn nav779_protection_survives_section_dropout_and_respects_pedal_mode() {
        let mut car = section_car(30.);
        car.vehicle_navi_camera_points[0].speed_limit = 60.;
        car.v_ego = 25.;
        car.vehicle_navi_section_cap = 0.;
        car.vehicle_navi_exclude_virtual_1m = false;
        for mode in [1, 2] {
            let mut s = serv();
            s.settings.camera_control_mode = mode;
            let mut c = car.clone();
            assert_eq!(section_tick(&mut s, c.clone(), 250.).desired_speed, 63.);
            c.vehicle_navi_active = false;
            c.vehicle_navi_section_active = false;
            c.speed_limit_distance = 0.;
            assert_eq!(section_tick(&mut s, c.clone(), 250.).desired_speed, 63.);
            c.gas_pressed = true;
            assert_eq!(
                section_tick(&mut s, c, 250.).desired_speed,
                if mode == 1 { 63. } else { 90. }
            );
        }
    }

    #[test]
    fn nav779_r2_preserve_warning_and_countdown() {
        let mut s = serv();
        s.settings.countdown_mode = 1;
        let mut car = section_car(29.8);
        car.vehicle_navi_camera_points[0].speed_limit = 60.;
        let matched = section_tick(&mut s, car.clone(), 250.);
        assert_eq!(
            (matched.desired_speed, matched.vehicle_display),
            (63., (true, 70, true))
        );
        assert_eq!(s.speed.speed_countdown_distance, 29.8);
        car.speed_limit_distance = 1.;
        car.vehicle_navi_section_cap = 0.;
        car.vehicle_navi_exclude_virtual_1m = false;
        let unmatched = section_tick(&mut s, car.clone(), 250.);
        assert_eq!(
            (unmatched.desired_speed, unmatched.vehicle_display),
            (63., (true, 70, true))
        );
        assert_eq!(s.speed.speed_countdown_distance, 1.);
        car.vehicle_navi_active = false;
        car.vehicle_navi_section_active = false;
        car.speed_limit_distance = 0.;
        let reset = section_tick(&mut s, car, 250.);
        assert_eq!(
            (reset.desired_speed, reset.vehicle_display),
            (63., (false, 0, false))
        );
        assert_eq!(s.speed.speed_countdown_distance, 0.);
    }

    #[test]
    fn school_display_does_not_override_camera_or_section_without_control() {
        let mut s = serv();
        let mut c = CarState {
            school_zone_active: true,
            speed_limit: 30.,
            speed_limit_distance: 50.,
            ..car(0.)
        };
        s.speed.school_suppressed = true;
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (31.5, "hda"));
        assert!(!s.speed.school_suppressed);
        assert_ne!(s.nav.active_carrot, 6);
        c.speed_limit_distance = 0.;
        assert!(section_tick(&mut s, c.clone(), 250.).desired_speed > 30.);
        s.settings.school_control = true;
        let d = section_tick(&mut s, c, 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (30., "school"));
        assert_eq!(s.nav.active_carrot, 6);

        s.settings.school_control = false;
        let mut section = section_car(1995.);
        section.school_zone_active = true;
        assert_eq!(s.trusted_distance(&section), Some(1995.));
        let d = section_tick(&mut s, section.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (80., "hda_section"));
        assert_eq!(d.vehicle_display, (true, 70, true));
        section.vehicle_navi_camera_points[0].distance = 30.;
        let d = section_tick(&mut s, section, 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (73.5, "hda"));
    }

    #[test]
    fn section_point_preserves_warning_and_other_caps() {
        let mut c = section_car(1995.);
        let mut s = serv();
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!(d.vehicle_display, (true, 70, true));
        assert_eq!((d.desired_speed, d.source.as_str()), (80., "hda_section"));
        let d = section_tick(&mut s, c.clone(), 76.);
        assert_eq!((d.desired_speed, d.source.as_str()), (76., "vturn"));
        c.vehicle_navi_camera_points
            .push(crate::serv::VehicleCameraPoint {
                speed_limit: 60.,
                distance: 30.,
            });
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (63., "hda"));
        assert_eq!(c.speed_limit_distance, 1995.);
        c.speed_bump_distance = 5.;
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (25., "hda_bump"));
        c.school_zone_active = true;
        s.settings.school_control = true;
        c.speed_bump_distance = 0.;
        let d = section_tick(&mut s, c, 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (30., "school"));
    }
    #[test]
    fn section_floor_uses_card_cap_and_preserves_independent_limits() {
        let mut c = section_car(1.);
        c.vehicle_navi_camera_points.clear();
        c.vehicle_navi_speed = 110.;
        c.speed_limit = 110.;
        c.v_cruise = 130.;
        c.vehicle_navi_section_cap = 127.05;
        let d = section_tick(&mut serv(), c.clone(), 250.);
        assert_eq!(
            (d.desired_speed, d.source.as_str()),
            (127.05, "hda_section")
        );
        c.v_cruise = 120.;
        assert_eq!(
            section_tick(&mut serv(), c.clone(), 250.).desired_speed,
            120.
        );
        assert_eq!(section_tick(&mut serv(), c.clone(), 92.).desired_speed, 92.);
        c.speed_limit = 80.;
        assert_eq!(
            section_tick(&mut serv(), c.clone(), 250.).desired_speed,
            84.
        );
        c.speed_limit = 100.;
        c.vehicle_navi_speed = 100.;
        // A cap below the base is not a raise: the base holds.
        c.vehicle_navi_section_cap = 103.;
        assert_eq!(
            section_tick(&mut serv(), c.clone(), 250.).desired_speed,
            105.
        );
        c.vehicle_navi_section_cap = 100.;
        assert_eq!(section_tick(&mut serv(), c, 250.).desired_speed, 105.);
    }

    fn raised_car() -> CarState {
        let mut c = section_car(1.);
        c.vehicle_navi_camera_points.clear();
        c.vehicle_navi_speed = 110.;
        c.speed_limit = 110.;
        c.v_cruise = 130.;
        c.vehicle_navi_section_cap = 127.05;
        c
    }
    fn tick_at(service: &mut CarrotServ, car: CarState, now: f64) -> Decision {
        service.settings.safety_factor = 1.05;
        service.tick(TickInput {
            now,
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
            car: Some(car),
        })
    }
    /// A raised service whose card cap has just been withdrawn.
    fn withdrawn() -> (CarrotServ, CarState) {
        let mut s = serv();
        let c = raised_car();
        assert_eq!(tick_at(&mut s, c.clone(), 10.).desired_speed, 127.05);
        let mut off = c;
        off.vehicle_navi_section_cap = 0.;
        (s, off)
    }

    #[test]
    fn a_withdrawn_raise_falls_to_the_base_at_one_kph_per_second() {
        let (mut s, off) = withdrawn();
        let mut previous = 127.05;
        let mut now = 10.;
        while now < 25. {
            now += 0.05;
            let d = tick_at(&mut s, off.clone(), now);
            assert!(d.desired_speed <= previous + 1e-9, "rose at {now}");
            assert!(
                previous - d.desired_speed <= 0.05 + 1e-9,
                "fell fast at {now}"
            );
            assert!(d.desired_speed >= 115.5 - 1e-9);
            previous = d.desired_speed;
            if now < 20. {
                assert!((d.desired_speed - (127.05 - (now - 10.))).abs() < 1e-6);
                assert_eq!(d.source, "hda_section");
            }
        }
        assert_eq!(previous, 115.5);
        assert!(s.speed.section_release.is_none());
        // A returning cap takes over at once.
        let d = tick_at(&mut s, raised_car(), now + 0.05);
        assert_eq!(d.desired_speed, 127.05);
    }

    #[test]
    fn a_withdrawn_raise_yields_at_once_to_safety_limits() {
        // A forward camera point keeps its own deceleration.
        let (mut s, mut c) = withdrawn();
        c.speed_limit_distance = 300.;
        c.vehicle_navi_camera_points = vec![crate::serv::VehicleCameraPoint {
            speed_limit: 110.,
            distance: 150.,
        }];
        let point = s.vehicle_camera_points_speed(&c);
        assert!(point < 120.);
        let d = tick_at(&mut s, c, 10.05);
        assert_eq!((d.desired_speed, d.source.as_str()), (point, "hda"));
        // A lower new limit.
        let (mut s, mut c) = withdrawn();
        c.vehicle_navi_speed = 100.;
        c.speed_limit = 100.;
        assert_eq!(tick_at(&mut s, c, 10.05).desired_speed, 105.);
        // The section ends.
        let (mut s, mut c) = withdrawn();
        c.vehicle_navi_section_active = false;
        assert_eq!(tick_at(&mut s, c, 10.05).desired_speed, 115.5);
        // A real one-metre point below the section limit.
        let (mut s, mut c) = withdrawn();
        c.speed_limit = 80.;
        assert_eq!(tick_at(&mut s, c, 10.05).desired_speed, 84.);
        // A school zone under school control.
        let (mut s, mut c) = withdrawn();
        s.settings.school_control = true;
        c.school_zone_active = true;
        assert_eq!(tick_at(&mut s, c, 10.05).desired_speed, 30.);
        // A tick gap.
        let (mut s, c) = withdrawn();
        assert_eq!(tick_at(&mut s, c, 11.5).desired_speed, 115.5);
    }

    #[test]
    fn section_bad_points_and_inactive_section_never_hide_warning() {
        for distance in [0., -1., f64::NAN, f64::INFINITY, 0.5, 1.] {
            let mut c = section_car(distance);
            c.speed_limit_distance = 1.;
            let d = section_tick(&mut serv(), c, 250.);
            assert_eq!((d.desired_speed, d.source.as_str()), (73.5, "hda"));
        }
        let mut c = section_car(1995.);
        c.speed_limit_distance = 1.;
        c.vehicle_navi_camera_points.clear();
        c.vehicle_navi_section_cap = 0.;
        assert_eq!(section_tick(&mut serv(), c, 250.).desired_speed, 73.5);
        let mut c = section_car(30.);
        c.speed_limit_distance = 1.;
        c.vehicle_navi_section_active = false;
        c.vehicle_navi_camera_points[0].speed_limit = 40.;
        assert_eq!(section_tick(&mut serv(), c, 250.).desired_speed, 73.5);
    }
    #[test]
    fn section_countdown_rearms_and_independent_curve_survives_gas() {
        let mut s = serv();
        s.settings.countdown_mode = 1;
        let mut c = section_car(60.);
        s.speed.left_speed_seconds = 0;
        s.speed.speed_countdown_distance = 1.;
        section_tick(&mut s, c.clone(), 250.);
        // A new target clears the previous voice cue for one cycle.
        assert_eq!(s.speed.left_speed_seconds, 100);
        section_tick(&mut s, c.clone(), 250.);
        assert_eq!(s.speed.left_speed_seconds, 5);
        c.speed_limit_distance = 50.;
        c.vehicle_navi_camera_points[0].distance = 50.;
        section_tick(&mut s, c.clone(), 250.);
        assert_eq!(s.speed.carrot_left_seconds, 4);
        c.speed_limit_distance = 1.;
        assert_eq!(s.countdown_distance(Some(&c)), 1.);
        s.settings.camera_control_mode = 2;
        c.gas_pressed = true;
        c.v_ego = 25.;
        let d = section_tick(&mut s, c, 76.);
        assert_eq!((d.desired_speed, d.source.as_str()), (76., "vturn"));
    }

    #[test]
    fn a_signed_apex_resets_without_a_sample_between_opposing_corners() {
        for sign in [1., -1.] {
            let mut serv = serv();
            for (index, (angle, turns)) in [
                (100., false),
                (16., true),
                (-17., false),
                (-50., false),
                (-75., false),
                (-59., true),
            ]
            .into_iter()
            .enumerate()
            {
                let offset = index as f64 * 0.05;
                let floor = serv.corner_floor(
                    Some(&car(sign * angle)),
                    offset,
                    -sign * angle.signum() * 30.,
                );
                assert_eq!(
                    floor.is_some_and(|(_, turning, aligned)| turning && aligned),
                    turns
                );
            }
        }
    }

    #[test]
    fn strict_release_boundary_and_straight_line_handoff() {
        let mut serv = serv();
        assert_eq!(serv.corner_floor(Some(&car(45.)), 0., -30.), None);
        assert_eq!(serv.corner_floor(Some(&car(36.)), 0.05, -30.), None);
        assert_eq!(
            serv.corner_floor(Some(&car(35.99)), 0.1, -30.),
            Some((36., true, true))
        );
        assert_eq!(serv.corner_floor(Some(&car(36.)), 0.15, -30.), None);
        assert_eq!(
            serv.corner_floor(Some(&car(15.)), 0.2, -31.),
            Some((36., true, true))
        );
        assert_eq!(
            serv.corner_floor(Some(&car(14.99)), 0.25, -33.),
            Some((36., false, true))
        );
        assert_eq!(
            serv.corner_floor(Some(&car(0.)), 0.3, -35.),
            Some((36., false, true))
        );
        assert_eq!(serv.corner_floor(Some(&car(0.)), 0.35, -36.), None);
        assert_eq!(serv.corner_floor(Some(&car(0.)), 0.4, -35.), None);
    }

    #[test]
    fn opposite_model_angle_and_sensor_gaps_clear_the_straight_floor() {
        let mut serv = serv();
        assert_eq!(serv.corner_floor(Some(&car(80.)), 0., -30.), None);
        assert_eq!(
            serv.corner_floor(Some(&car(60.)), 0.05, -30.),
            Some((36., true, true))
        );
        assert_eq!(
            serv.corner_floor(Some(&car(50.)), 0.1, 30.),
            Some((36., true, false))
        );
        assert_eq!(serv.corner_floor(Some(&car(10.)), 0.15, 30.), None);
        let stopped = CarState {
            corner_exit_inhibited: true,
            ..car(70.)
        };
        serv.corner_floor(Some(&car(80.)), 0.20, -30.);
        assert_eq!(serv.corner_floor(Some(&stopped), 0.25, -30.), None);
        assert_eq!(serv.corner_floor(Some(&car(30.)), 0.30, -30.), None);
        serv.corner_floor(Some(&car(80.)), 0.35, -30.);
        assert_eq!(serv.corner_floor(Some(&car(40.)), 1., -30.), None);
    }

    #[test]
    fn corner_limits_do_not_raise_safety_and_road_candidates() {
        let safety = [
            (21., "hda"),
            (22., "cam"),
            (25., "hda_bump"),
            (26., "bump"),
            (27., "section"),
            (28., "hda_section"),
            (29., "school"),
            (30., "road"),
        ];
        let mut output = Vec::from(safety);
        output.extend([(23., "vturn"), (24., "route"), (25., "atc"), (26., "atc2")]);
        release_curve_limits(&mut output, 36., true, true);
        assert_eq!(output[..safety.len()], safety);
        assert_eq!(
            output[safety.len()..],
            [(36., "vturn"), (36., "route"), (36., "atc"), (36., "atc2")]
        );
        assert_eq!(
            output.into_iter().min_by(|a, b| a.0.total_cmp(&b.0)),
            Some((21., "hda"))
        );

        let mut serv = serv();
        let tick = |time, angle| TickInput {
            now: time,
            car: Some(CarState {
                speed_limit: 20.,
                speed_limit_distance: 5.,
                ..car(angle)
            }),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: -30.,
            route_speed: 300.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        };
        let before = serv.tick(tick(0., 50.));
        let after = serv.tick(tick(0.05, 35.));
        assert_eq!(before.source, "hda");
        assert_eq!(after.source, "hda");
        assert_eq!(before.desired_speed, after.desired_speed);
    }

    fn adasis(time: f64, odo: f64, info: i8, distance: f64) -> TickInput {
        TickInput {
            now: time,
            car: Some(CarState {
                v_ego: 10.,
                vehicle_navi_turn_info: info,
                vehicle_navi_turn_distance: distance,
                vehicle_navi_turn_source: 2,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: odo,
            vision_speed: 0.,
            route_speed: 0.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        }
    }

    #[test]
    fn auto_turn_control_gates_adasis_kind_and_speed() {
        for (mode, kind, slowed, shown) in [
            (0, "none", false, false),
            (1, "atc right", false, true),
            (2, "atc right", true, true),
            (3, "none", true, true),
        ] {
            let mut serv = serv();
            serv.settings.turn_speed_mode = 0;
            serv.settings.auto_turn_control = mode;
            serv.tick(adasis(0., 0., 2, 300.));
            let decision = serv.tick(adasis(0.05, 200., 2, 100.));
            assert_eq!(decision.atc_type, kind, "mode {mode}");
            assert_eq!(decision.source == "atc", slowed, "mode {mode}");
            assert_eq!(decision.desired_speed < 200., slowed, "mode {mode}");
            assert_eq!(
                decision.vehicle_turn,
                shown.then_some((2, 100.)),
                "mode {mode}"
            );
            // Odometry alone moves `x_turn_distance`; ADASIS never writes `nav`.
            assert_eq!((serv.nav.turn_info, serv.nav.x_turn_distance), (-1, -200.));
        }
    }

    #[test]
    fn adasis_never_lingers_into_external_navigation() {
        for external in 0..3 {
            let mut serv = serv();
            serv.settings.turn_speed_mode = 0;
            serv.settings.auto_turn_control = 2;
            serv.tick(adasis(0., 0., 1, 300.));
            let decision = serv.tick(adasis(0.05, 270., 1, 30.));
            assert_eq!(decision.atc_type, "turn left");
            assert_eq!(decision.source, "atc");
            match external {
                0 => serv.nav.active_kisa_count = 100,
                1 => {
                    serv.nav.active_count = 100;
                    serv.nav.active_sdi_count = 100;
                }
                _ => serv.nav.active_count = 100,
            }
            for tick in 2..40 {
                let time = f64::from(tick) * 0.05;
                let decision = serv.tick(adasis(time, 270. + time * 10., 1, 30. - time * 10.));
                assert_eq!(decision.atc_type, "none", "external {external}");
                assert_eq!(
                    (decision.desired_speed, decision.source.as_str()),
                    (200., "road"),
                    "external {external}"
                );
                assert_eq!(decision.vehicle_turn, None);
            }
        }
    }

    #[test]
    fn an_unguided_drive_matches_source_zero() {
        let mut guided = serv();
        let mut plain = serv();
        guided.settings.auto_turn_control = 2;
        plain.settings.auto_turn_control = 2;
        for tick in 0..200 {
            let time = f64::from(tick) * 0.05;
            let a = guided.tick(adasis(time, time * 10., -1, 0.));
            let mut input = adasis(time, time * 10., -1, 0.);
            input.car.as_mut().unwrap().vehicle_navi_turn_source = 0;
            let b = plain.tick(input);
            assert_eq!(
                serde_json::to_string(&a).unwrap(),
                serde_json::to_string(&b).unwrap()
            );
        }
    }
    #[test]
    fn r3_average_crossings_keep_countdown_continuous() {
        let mut s = serv();
        s.settings.countdown_mode = 1;
        for (distance, cap, seconds) in [(100., 80.85, 9), (90., 0., 8), (80., 80.85, 7)] {
            let mut c = section_car(distance);
            c.vehicle_navi_section_cap = cap;
            let d = section_tick(&mut s, c, 250.);
            assert_eq!(d.vehicle_display, (true, 70, true));
            assert_eq!(s.speed.left_speed_seconds, seconds);
            assert_eq!(s.speed.speed_countdown_distance, distance);
            assert_eq!(d.desired_speed, 73.5);
        }
    }
    #[test]
    fn r3_mixed_invalid_point_preserves_single_warning() {
        let mut c = section_car(1995.);
        c.speed_limit_distance = 1.;
        c.vehicle_navi_camera_points
            .push(crate::serv::VehicleCameraPoint {
                distance: f64::NAN,
                speed_limit: 60.,
            });
        let mut s = serv();
        assert_eq!(s.countdown_distance(Some(&c)), 1.);
        let d = section_tick(&mut s, c, 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (73.5, "hda"));
    }
    #[test]
    fn r4_close_handoff_does_not_inherit_zero_seconds() {
        let mut s = serv();
        s.settings.countdown_mode = 1;
        s.speed.speed_countdown_distance = 1.;
        s.speed.left_speed_seconds = 0;
        let mut c = section_car(20.);
        section_tick(&mut s, c.clone(), 250.);
        assert_eq!(
            (s.speed.speed_countdown_distance, s.speed.left_speed_seconds),
            (20., 1)
        );
        c.speed_limit_distance = 10.;
        c.vehicle_navi_camera_points[0].distance = 10.;
        section_tick(&mut s, c, 250.);
        assert_eq!(s.speed.carrot_left_seconds, 0);
    }
    #[test]
    fn b1_1m_warning_preserves_decel_display_countdown_and_recovers_on_clear() {
        let mut s = serv();
        s.settings.countdown_mode = 1;
        // Continuous 1 m warning: even if legacy flag/cap were set, 70/80.85 must stay <= 73.5.
        let mut c = section_car(1995.);
        c.v_cruise = 90.;
        c.speed_limit_distance = 1.;
        c.vehicle_navi_exclude_virtual_1m = true;
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (73.5, "hda"));
        assert_eq!(d.vehicle_display, (true, 70, true));
        assert_eq!(s.speed.speed_countdown_distance, 1.);

        // Lower registered 60 km/h point still decelerates to 63.0 during 1 m warning.
        c.vehicle_navi_camera_points
            .push(crate::serv::VehicleCameraPoint {
                speed_limit: 60.,
                distance: 30.,
            });
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (63., "hda"));
        assert_eq!(d.vehicle_display, (true, 70, true));

        // Warning clears to forward registered camera (> 1 m): normal cap 80.85 resumes.
        c.vehicle_navi_camera_points.pop();
        c.speed_limit_distance = 1995.;
        c.vehicle_navi_exclude_virtual_1m = false;
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (80.85, "hda_section"));
        c.v_cruise = 80.;
        let d = section_tick(&mut s, c.clone(), 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (80., "hda_section"));

        // Outside section: legacy 73.5 limit preserved.
        c.vehicle_navi_section_active = false;
        c.speed_limit_distance = 1.;
        let d = section_tick(&mut s, c, 250.);
        assert_eq!((d.desired_speed, d.source.as_str()), (73.5, "hda"));
    }
}
