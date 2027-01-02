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
            if input.navi_curve_speed.is_finite()
                && input.navi_curve_speed.abs() < crate::curve::NO_LIMIT_KPH
            {
                candidates.push((
                    input
                        .navi_curve_speed
                        .abs()
                        .max(self.settings.curve_lower_limit),
                    "ncurve",
                ));
            }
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
        if let Some((ego, turning, aligned, navi_aligned)) =
            self.corner_floor_with_navi(car, input.now, input.vision_speed, input.navi_curve_speed)
        {
            release_curve_limits(&mut candidates, ego, turning, aligned);
            if navi_aligned {
                for (speed, source) in &mut candidates {
                    if *source == "ncurve" {
                        *speed = speed.max(ego);
                    }
                }
            }
        }
        // CHECK-2 §2 / 04ee/18 K7: Rate-limit the actually emitted `ncurve` candidate after
        // corner_floor (<= 3.24 km/h/s below ego) for same-direction transitions, and forbid
        // re-descent once guidance has ended (route_state 0 or 3). Above ego, navi_curve.rs
        // already handles ceiling snapping and 14.4 km/h/s approach. Opposite-direction
        // S-curves are unclamped; camera/safety candidates are untouched.
        if let Some((speed, _)) = candidates.iter_mut().find(|(_, src)| *src == "ncurve") {
            let dir = input.navi_curve_speed.signum();
            let guidance_ended =
                car.is_some_and(|c| matches!(c.vehicle_navi_curve_route_state, 0 | 3));
            if let Some((prev_t, prev_kph, prev_dir)) = self.navi_curve_emitted {
                let dt = input.now - prev_t;
                if dt > 0. && dt <= 0.5 && prev_dir * dir > 0. {
                    if guidance_ended {
                        *speed = speed.max(prev_kph);
                    } else if *speed < prev_kph {
                        let ego = car.map_or(0., cluster_kph);
                        if *speed < ego {
                            let floor = prev_kph.min(ego) - 3.24 * dt;
                            *speed = speed.max(floor);
                        }
                    }
                }
            }
            self.navi_curve_emitted = Some((input.now, *speed, dir));
        } else {
            self.navi_curve_emitted = None;
        }
        // Keep the pedal override scoped to its own source. A newly
        // introduced or independent limit must not be lifted by another source's pedal floor.
        let slowest_other = |own: &[&str]| {
            candidates
                .iter()
                .filter(|(_, source)| !own.contains(source))
                .copied()
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap_or((250., "none"))
        };
        let (desired, source) = candidates
            .iter()
            .copied()
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((250., "none"));
        let (desired_speed, source) = if let Some(car) = car {
            const LIFT_HDA: u8 = 1 << 0;
            const LIFT_HDA_SECTION: u8 = 1 << 1;
            const LIFT_HDA_BUMP: u8 = 1 << 2;
            const LIFT_SCHOOL: u8 = 1 << 3;
            let lift_bit = |s: &str| match s {
                "hda" => LIFT_HDA,
                "hda_section" => LIFT_HDA_SECTION,
                "hda_bump" => LIFT_HDA_BUMP,
                "school" => LIFT_SCHOOL,
                _ => 0,
            };
            let gas_rising = car.gas_pressed && !self.speed.event_gas_pressed;
            let ego_kph = car.v_ego * 3.6;
            if !car.gas_pressed || car.brake_pressed || car.v_ego < 0.1 || road_changed {
                self.gas_lifted_limits = 0;
            } else {
                let mut present = 0u8;
                let mut newly_lifted = 0u8;
                for &(lim, s) in &candidates {
                    let b = lift_bit(s);
                    if b != 0 {
                        present |= b;
                        if gas_rising
                            && lim <= 150.
                            && lim < ego_kph
                            && (s == "hda_bump" || self.settings.camera_control_mode == 2)
                        {
                            newly_lifted |= b;
                        }
                    }
                }
                if gas_rising {
                    self.gas_lifted_limits = newly_lifted;
                } else {
                    self.gas_lifted_limits &= present;
                }
            }
            let (lifted_speed, lifted_source) =
                self.gas_floor(car, desired, source, road_changed, input.now);
            if lifted_source == "gas" {
                let own: &[&str] = match self.speed.last_source.as_str() {
                    "hda" | "hda_section" => &["hda", "hda_section"],
                    other => &[other],
                };
                let cap_when_pressed =
                    matches!(self.speed.last_source.as_str(), "hda" | "hda_section")
                        && !car.vehicle_navi_camera_points.is_empty()
                        && self.point_control(car);
                if !car.gas_pressed || cap_when_pressed {
                    let (limit, name) = slowest_other(own);
                    if lifted_speed > limit {
                        (limit, name.into())
                    } else {
                        (lifted_speed, lifted_source)
                    }
                } else if self.speed.last_source != "hda_bump" {
                    // CHECK-2 §1 / CHECK-3 §1: While the pedal is down over a liftable curve/turn
                    // candidate, any independent limit that was NOT itself lifted at pedal press
                    // onset (e.g. mode-1 hda/hda_section/school, external cam/section/police, or a
                    // bump/mode-2 camera introduced after pedal onset) must not be overridden.
                    let (limit, name) = candidates
                        .iter()
                        .filter(|(_, s)| !own.contains(s))
                        .filter(|(_, s)| {
                            matches!(*s, "cam" | "section" | "police")
                                || (matches!(*s, "hda" | "hda_section" | "school")
                                    && (self.settings.camera_control_mode != 2
                                        || (self.gas_lifted_limits & lift_bit(s)) == 0))
                                || (*s == "hda_bump"
                                    && (self.gas_lifted_limits & LIFT_HDA_BUMP) == 0)
                        })
                        .copied()
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .unwrap_or((250., "none"));
                    if lifted_speed > limit {
                        (limit, name.into())
                    } else {
                        (lifted_speed, lifted_source)
                    }
                } else {
                    (lifted_speed, lifted_source)
                }
            } else {
                (lifted_speed, lifted_source)
            }
        } else {
            self.gas_lifted_limits = 0;
            (desired, source.into())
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
            "hda" | "hda_bump" | "hda_section" | "school" | "ncurve"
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

fn track_corner_exit(
    exit_direction: &mut Option<f64>,
    peak: f64,
    straight: bool,
    turning: bool,
    ego: f64,
    curve_speed: f64,
) -> bool {
    if straight {
        // Keep the floor until the filtered, same-direction candidate catches up.
        let hold = exit_direction
            .is_some_and(|direction| direction * curve_speed < 0. && curve_speed.abs() < ego);
        if !hold {
            *exit_direction = None;
        }
        hold
    } else {
        let aligned = turning && peak * curve_speed < 0.;
        *exit_direction = aligned.then(|| peak.signum());
        aligned
    }
}

impl CarrotServ {
    #[cfg(test)]
    fn corner_floor(
        &mut self,
        car: Option<&CarState>,
        now: f64,
        vision_speed: f64,
    ) -> Option<(f64, bool, bool)> {
        self.corner_floor_with_navi(car, now, vision_speed, crate::curve::NO_LIMIT_KPH)
            .map(|(ego, turning, aligned, _)| (ego, turning, aligned))
    }

    /// (cluster speed, still unwinding, vision agrees with this corner, navi agrees with this corner).
    fn corner_floor_with_navi(
        &mut self,
        car: Option<&CarState>,
        now: f64,
        vision_speed: f64,
        navi_curve_speed: f64,
    ) -> Option<(f64, bool, bool, bool)> {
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
            self.navi_corner_exit_direction = None;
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
            self.navi_corner_exit_direction = None;
            return None;
        }

        let ego = cluster_kph(car);
        if !ego.is_finite() {
            self.corner_peak = 0.;
            self.corner_exit_direction = None;
            self.navi_corner_exit_direction = None;
            return None;
        }
        if angle.abs() < STRAIGHT_DEG {
            self.corner_peak = 0.;
            let v_hold = track_corner_exit(
                &mut self.corner_exit_direction,
                0.,
                true,
                false,
                ego,
                vision_speed,
            );
            let n_hold = track_corner_exit(
                &mut self.navi_corner_exit_direction,
                0.,
                true,
                false,
                ego,
                navi_curve_speed,
            );
            return (v_hold || n_hold).then_some((ego, false, v_hold, n_hold));
        }

        if angle.abs() > prior_peak.abs() {
            self.corner_peak = angle;
        }
        let peak = self.corner_peak;
        let turning = peak.abs() >= PEAK_DEG && angle.abs() < UNWIND * peak.abs();
        let aligned = track_corner_exit(
            &mut self.corner_exit_direction,
            peak,
            false,
            turning,
            ego,
            vision_speed,
        );
        let navi_aligned = track_corner_exit(
            &mut self.navi_corner_exit_direction,
            peak,
            false,
            turning,
            ego,
            navi_curve_speed,
        );
        turning.then_some((ego, true, aligned, navi_aligned))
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
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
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
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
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
    fn section_target_suppresses_one_kph_chatter_around_limit_and_raised_cap() {
        let base_car = |limit: f64| {
            let mut c = section_car(1.);
            c.vehicle_navi_camera_points.clear();
            c.vehicle_navi_speed = limit;
            c.speed_limit = limit;
            c.v_cruise = limit + 30.;
            c.vehicle_navi_section_cap = 0.;
            c
        };
        let trunc_changes = |speeds: &[i64]| -> usize {
            speeds.windows(2).filter(|w| w[0] != w[1]).count()
        };

        // 1) Limit 100 (base 105.0): average oscillates 105 <-> 104 (cap 0 <-> 106.0).
        let mut s = serv();
        let mut c = base_car(100.);
        let mut emitted = Vec::new();
        for i in 0..40 {
            c.vehicle_navi_section_cap = if i % 2 == 0 { 0. } else { 106. };
            let d = tick_at(&mut s, c.clone(), 10. + f64::from(i) * 0.25);
            emitted.push(d.desired_speed.trunc() as i64);
        }
        assert_eq!(trunc_changes(&emitted), 0);
        assert!(emitted.iter().all(|&v| v == 105));

        // 2) Limit 70 (base 73.5): average oscillates 74 <-> 73 (cap 0 <-> 74.0).
        let mut s = serv();
        let mut c = base_car(70.);
        let mut emitted = Vec::new();
        for i in 0..40 {
            c.vehicle_navi_section_cap = if i % 2 == 0 { 0. } else { 74. };
            let d = tick_at(&mut s, c.clone(), 10. + f64::from(i) * 0.25);
            emitted.push(d.desired_speed.trunc() as i64);
        }
        assert_eq!(trunc_changes(&emitted), 0);
        assert!(emitted.iter().all(|&v| v == 73));

        // 3) Raised cap oscillates 109 <-> 108 (average 101 <-> 102): single drop 109 -> 108, 0 bounces.
        let mut s = serv();
        let mut c = base_car(100.);
        c.vehicle_navi_section_cap = 109.;
        let first = tick_at(&mut s, c.clone(), 10.);
        assert_eq!(first.desired_speed, 109.);
        let mut emitted = Vec::new();
        for i in 1..=40 {
            c.vehicle_navi_section_cap = if i % 2 == 1 { 108. } else { 109. };
            let d = tick_at(&mut s, c.clone(), 10. + f64::from(i) * 0.25);
            emitted.push(d.desired_speed.trunc() as i64);
        }
        assert_eq!(trunc_changes(&emitted), 0);
        assert!(emitted.iter().all(|&v| v == 108));

        // 4) Release boundary: 107 -> 106 -> 0 (release 105.95) -> 106 -> 0 never bounces back to 106.
        let mut s = serv();
        let mut c = base_car(100.);
        c.vehicle_navi_section_cap = 107.;
        assert_eq!(tick_at(&mut s, c.clone(), 10.00).desired_speed.trunc() as i64, 107);
        c.vehicle_navi_section_cap = 106.;
        assert_eq!(tick_at(&mut s, c.clone(), 10.05).desired_speed.trunc() as i64, 106);
        let mut emitted = Vec::new();
        for i in 0..20 {
            c.vehicle_navi_section_cap = if i % 2 == 0 { 0. } else { 106. };
            let d = tick_at(&mut s, c.clone(), 10.10 + f64::from(i) * 0.05);
            emitted.push(d.desired_speed.trunc() as i64);
        }
        assert_eq!(trunc_changes(&emitted), 0);
        assert!(emitted.iter().all(|&v| v == 105));
    }

    #[test]
    fn section_target_preserves_clear_raises_drops_and_cruise_adjustments() {
        let mut s = serv();
        let mut c = section_car(1.);
        c.vehicle_navi_camera_points.clear();
        c.vehicle_navi_speed = 100.;
        c.speed_limit = 100.;
        c.v_cruise = 130.;

        // Clear margin above base (>= 1.5 km/h) raises immediately.
        c.vehicle_navi_section_cap = 107.;
        assert_eq!(tick_at(&mut s, c.clone(), 10.0).desired_speed, 107.);
        // Further clear margin (+2 km/h) raises immediately.
        c.vehicle_navi_section_cap = 109.;
        assert_eq!(tick_at(&mut s, c.clone(), 10.5).desired_speed, 109.);
        // Downward correction drops immediately even for 1 km/h.
        c.vehicle_navi_section_cap = 108.;
        assert_eq!(tick_at(&mut s, c.clone(), 11.0).desired_speed, 108.);
        c.vehicle_navi_section_cap = 106.;
        assert_eq!(tick_at(&mut s, c.clone(), 11.5).desired_speed, 106.);
        // Clear raise again (+4 km/h) takes effect immediately.
        c.vehicle_navi_section_cap = 110.;
        assert_eq!(tick_at(&mut s, c.clone(), 12.0).desired_speed, 110.);
        // Driver +1 km/h cruise adjustment under an active higher cap is not blocked.
        c.v_cruise = 108.;
        assert_eq!(tick_at(&mut s, c.clone(), 12.5).desired_speed, 108.);
        c.v_cruise = 109.;
        assert_eq!(tick_at(&mut s, c.clone(), 13.0).desired_speed, 109.);
    }

    #[test]
    fn section_target_reacts_immediately_to_entry_exit_and_limit_change() {
        let mut s = serv();
        let mut c = section_car(1.);
        c.vehicle_navi_camera_points.clear();
        c.vehicle_navi_speed = 100.;
        c.speed_limit = 100.;
        c.v_cruise = 130.;

        // Immediate entry with clear headroom.
        c.vehicle_navi_section_cap = 110.;
        let d = tick_at(&mut s, c.clone(), 10.0);
        assert_eq!((d.desired_speed, d.source.as_str()), (110., "hda_section"));

        // Immediate reaction to speed limit change (100 -> 80, base 84).
        c.vehicle_navi_speed = 80.;
        c.speed_limit = 80.;
        c.vehicle_navi_section_cap = 0.;
        let d = tick_at(&mut s, c.clone(), 10.05);
        assert_eq!((d.desired_speed, d.source.as_str()), (84., "hda"));

        // Immediate raise in new section when headroom is clear.
        c.vehicle_navi_section_cap = 88.;
        let d = tick_at(&mut s, c.clone(), 10.10);
        assert_eq!((d.desired_speed, d.source.as_str()), (88., "hda_section"));

        // Immediate exit when section ends.
        c.vehicle_navi_section_active = false;
        c.speed_limit_distance = 0.;
        c.vehicle_navi_section_cap = 0.;
        let d = tick_at(&mut s, c, 10.15);
        assert_eq!((d.desired_speed, d.source.as_str()), (200., "road"));
        assert!(s.speed.section_release.is_none());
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
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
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
            navi_curve_speed: crate::curve::NO_LIMIT_KPH,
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

    #[test]
    fn navi_curve_is_separate_candidate_and_preserves_vision_vturn_speed() {
        let mut s = serv();
        let make = |vision: f64, navi: f64| TickInput {
            now: 1.,
            car: Some(car(0.)),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: vision,
            navi_curve_speed: navi,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        };
        // Navi slower than camera: desired_speed uses navi ("ncurve", provider "hda"),
        // while vturn_speed stays pure camera (250.0) so lateral lane offset / lane-line switch is unchanged.
        let d = s.tick(make(250., -55.));
        assert_eq!(d.desired_speed, 55.);
        assert_eq!(d.source, "ncurve");
        assert_eq!(d.decel_provider, "hda");
        assert_eq!(d.vturn_speed.to_bits(), 250.0_f64.to_bits());

        // Camera slower than navi: camera wins ("vturn", provider "vision").
        let d2 = s.tick(make(-45., -55.));
        assert_eq!(d2.desired_speed, 45.);
        assert_eq!(d2.source, "vturn");
        assert_eq!(d2.decel_provider, "vision");
        assert_eq!(d2.vturn_speed.to_bits(), (-45.0_f64).to_bits());

        // Navi inactive (NO_LIMIT_KPH): bit-identical to camera-only.
        let d3 = s.tick(make(-62., crate::curve::NO_LIMIT_KPH));
        assert_eq!(d3.desired_speed.to_bits(), 62.0_f64.to_bits());
        assert_eq!(d3.vturn_speed.to_bits(), (-62.0_f64).to_bits());
        assert_eq!(d3.source, "vturn");
    }

    #[test]
    fn check1_pedal_release_preserves_independent_camera_and_bump_limits() {
        let run_seq = |mode: u8| {
            let mut s = serv();
            s.settings.turn_speed_mode = 1;
            s.settings.camera_control_mode = 1;
            s.settings.safety_factor = 1.;
            s.settings.bump_speed = 25.;
            s.settings.bump_time = 1.;
            let pedals = [false, true, true, false, false];
            let mut out = Vec::new();
            for (idx, &gas) in pedals.iter().enumerate() {
                let mut c = CarState {
                    v_ego: 25.,
                    v_clu_ratio: 1.,
                    v_cruise: 100.,
                    gas_pressed: gas,
                    can_valid: true,
                    ..CarState::default()
                };
                if mode == 1 || mode == 2 {
                    c.speed_limit = 70.;
                    if mode == 1 || idx >= 2 {
                        c.speed_limit_distance = 60.;
                    }
                }
                if mode == 3 && idx >= 2 {
                    c.speed_bump_distance = 170.;
                }
                let d = s.tick(TickInput {
                    now: 1. + idx as f64 * 0.05,
                    car: Some(c),
                    selfdrive_alive: true,
                    distance_traveled: idx as f64 * 1.25,
                    vision_speed: 250.,
                    navi_curve_speed: -45.,
                    route_speed: 250.,
                    gps: Default::default(),
                    nav_instruction: None,
                    pose: None,
                });
                out.push((d.desired_speed, d.source));
            }
            out
        };
        // Standalone curve: 45 -> 90 -> 90 -> 90 -> 90
        let alone = run_seq(0);
        assert_eq!(alone[0], (45., "ncurve".into()));
        assert_eq!(alone[3], (90., "gas".into()));
        assert_eq!(alone[4], (90., "gas".into()));
        // Case 1: 60 m 70 km/h camera from tick 1 -> after release both ticks must be 70 hda
        let cam_start = run_seq(1);
        assert_eq!(cam_start[3], (70., "hda".into()));
        assert_eq!(cam_start[4], (70., "hda".into()));
        // Case 2: same camera appearing on tick 3 -> after release both ticks must be 70 hda
        let cam_mid = run_seq(2);
        assert_eq!(cam_mid[3], (70., "hda".into()));
        assert_eq!(cam_mid[4], (70., "hda".into()));
        // Case 3: 170 m bump appearing on tick 3 -> after release both ticks must be ~52.328 hda_bump
        let bump_mid = run_seq(3);
        assert_eq!(bump_mid[3].1, "hda_bump");
        assert!((bump_mid[3].0 - 52.328).abs() < 0.01, "{}", bump_mid[3].0);
        assert_eq!(bump_mid[4].1, "hda_bump");
        assert!((bump_mid[4].0 - 52.328).abs() < 0.01, "{}", bump_mid[4].0);
    }

    #[test]
    fn check2_corner_exit_holds_navi_curve_through_straight_and_keeps_opposite_s_curve() {
        let mut s = serv();
        let mut vision = -60.;
        let mut navi = -45.;
        for step in 0..=16 {
            let angle = 80. - step as f64 * 5.;
            let d = s.tick(TickInput {
                now: 1. + step as f64 * 0.05,
                car: Some(CarState {
                    v_ego: 20.,
                    v_clu_ratio: 1.,
                    steering_angle_deg: angle,
                    ..CarState::default()
                }),
                selfdrive_alive: true,
                distance_traveled: step as f64,
                vision_speed: vision,
                navi_curve_speed: navi,
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                pose: None,
            });
            // Unwinding (<= 60 deg) through straight (10 deg, 0 deg) must hold 72 km/h without dropping to 50.04.
            if angle <= 60. {
                assert!(
                    (d.desired_speed - 72.).abs() < 1e-6,
                    "angle={angle} got {} ({})",
                    d.desired_speed,
                    d.source
                );
            }
            vision = (vision + 0.36).min(0.);
            navi = (navi + 0.36).min(0.);
        }
        // S-curve: opposite-direction curve (+45 right) while exiting left curve must remain active.
        let s_curve = s.tick(TickInput {
            now: 1.85,
            car: Some(CarState {
                v_ego: 20.,
                v_clu_ratio: 1.,
                steering_angle_deg: 0.,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: 17.,
            vision_speed: 250.,
            navi_curve_speed: 45.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        });
        assert_eq!(s_curve.desired_speed, 45.);
        assert_eq!(s_curve.source, "ncurve");
    }

    #[test]
    fn check2_reentry_rate_limited_and_guidance_end_never_redescends() {
        // CHECK-2 §2: Re-entering a same-direction bend (12 -> 16 deg) after corner_floor hold
        // must descend at <= 3.24 km/h/s (0.162 km/h per 50 ms), never jumping 54 -> 42.291.
        let mut s = serv();
        let make = |t: f64, angle: f64, navi: f64, route_state: u8| TickInput {
            now: t,
            car: Some(CarState {
                v_ego: 15., // 54 km/h
                v_clu_ratio: 1.,
                steering_angle_deg: angle,
                vehicle_navi_curve_route_state: route_state,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: t * 15.,
            vision_speed: 250.,
            navi_curve_speed: navi,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        };
        // Unwind from 64 deg to 12 deg while holding left navi curve at 54 km/h.
        let mut t = 1.0;
        for step in 0..=13 {
            let angle = 64. - step as f64 * 4.;
            let d = s.tick(make(t, angle, -44.721, 1));
            if angle <= 48. {
                assert!((d.desired_speed - 54.).abs() < 1e-6);
            }
            t += 0.05;
        }
        // Re-steer to 16 deg with lower internal target -42.291: must drop by at most 0.162 km/h!
        let reenter = s.tick(make(t, 16., -42.291, 1));
        assert!(
            reenter.desired_speed >= 54. - 0.162 - 1e-6,
            "re-entry dropped too fast: {}",
            reenter.desired_speed
        );
        assert_eq!(reenter.source, "ncurve");

        // Same setup, but guidance ended (route_state == 0) while releasing: must NOT re-descend at 16 deg!
        let mut s2 = serv();
        let mut t2 = 1.0;
        for step in 0..=13 {
            let angle = 64. - step as f64 * 4.;
            s2.tick(make(t2, angle, -50.643, 0));
            t2 += 0.05;
        }
        let ended = s2.tick(make(t2, 16., -50.643, 0));
        assert!(
            ended.desired_speed >= 54. - 1e-6,
            "ended guidance must not re-descend: {}",
            ended.desired_speed
        );
    }

    #[test]
    fn check2_pedal_down_never_overrides_mode1_camera_or_late_bump() {
        // CHECK-2 §1: Even while gas_pressed == true over ncurve=45, mode-1 hda=70 must stay 70 hda
        // (never 90 gas), and a late bump appearing on tick 3 (no rising edge) must stay hda_bump.
        let mut s = serv();
        s.settings.camera_control_mode = 1;
        s.settings.safety_factor = 1.;
        let tick = |s: &mut CarrotServ, idx: usize, gas: bool, bump: f64| {
            s.tick(TickInput {
                now: 1. + idx as f64 * 0.05,
                car: Some(CarState {
                    v_ego: 25.,
                    v_clu_ratio: 1.,
                    v_cruise: 100.,
                    speed_limit: 70.,
                    speed_limit_distance: if bump > 0. { 0. } else { 60. },
                    speed_bump_distance: bump,
                    gas_pressed: gas,
                    can_valid: true,
                    ..CarState::default()
                }),
                selfdrive_alive: true,
                distance_traveled: idx as f64 * 1.25,
                vision_speed: 250.,
                navi_curve_speed: -45.,
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                pose: None,
            })
        };
        assert_eq!(tick(&mut s, 0, false, 0.).source, "ncurve");
        let pressed = tick(&mut s, 1, true, 0.);
        assert_eq!(
            (pressed.desired_speed, pressed.source.as_str()),
            (70., "hda")
        );
        let held = tick(&mut s, 2, true, 0.);
        assert_eq!((held.desired_speed, held.source.as_str()), (70., "hda"));

        let mut sb = serv();
        sb.settings.camera_control_mode = 1;
        sb.settings.bump_speed = 25.;
        sb.settings.bump_time = 1.;
        assert_eq!(tick(&mut sb, 0, false, 0.).source, "ncurve");
        // Tick 1: gas pressed over ncurve alone (no bump yet) -> 90 gas
        let t1 = sb.tick(TickInput {
            now: 1.05,
            car: Some(CarState {
                v_ego: 25.,
                v_clu_ratio: 1.,
                v_cruise: 100.,
                gas_pressed: true,
                can_valid: true,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: 1.25,
            vision_speed: 250.,
            navi_curve_speed: -45.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            pose: None,
        });
        assert_eq!((t1.desired_speed, t1.source.as_str()), (90., "gas"));
        // Tick 2: bump appears while gas is already held (no rising edge) -> hda_bump must win!
        let t2 = tick(&mut sb, 2, true, 170.);
        assert_eq!(t2.source, "hda_bump");
        assert!((t2.desired_speed - 52.328).abs() < 0.01);
    }

    #[test]
    fn check2_336_pedal_combinations_never_exceed_no_navi_target() {
        // CHECK-2 §1 / CHECK-3 §1: Exact 336 combinations (2 modes x 2 speeds x 3 vision x 2 route
        // x 7 limits x 2 navi, 5 ticks each = 1,680 ticks) compared against frozen baseline commit
        // 03bb76849 (milli-km/h for all 168 no-navi sequences x 5 ticks = 840 ticks).
        // Requirements:
        // - 0 ticks higher than baseline (both no-navi and navi=-45)
        // - While pedal is down (no-navi): <= 52 ticks lower than baseline (21 ticks restored from 73)
        // - Release ticks (no-navi): 160 ticks lower than baseline (restored independent limits)
        // - Mode-2 hda=70 + vturn=-40 holds 90 gas through tick 2 (40 -> 90 -> 90, not 70)
        // - 130 m bump + vturn=-40 holds 90 gas through tick 2 (40 -> 90 -> 90, not 47.115)
        const BASE_03BB76849_MILLI_KPH: [i32; 840] = [
            40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600,
            57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600,
            57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000,
            57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600,
            57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600,
            40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 60000, 60000,
            60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000,
            60000, 60000, 60000, 52328, 52328, 52328, 50000, 50000, 50000, 50000, 50000, 50000,
            50000, 50000, 50000, 50000, 47115, 57600, 57600, 57600, 57600, 50000, 57600, 57600,
            57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600,
            50000, 57600, 57600, 57600, 57600, 50000, 50000, 50000, 50000, 50000, 50000, 50000,
            50000, 50000, 50000, 47115, 57600, 57600, 50000, 50000, 200000, 200000, 200000, 200000,
            200000, 70000, 70000, 70000, 70000, 70000, 200000, 200000, 70000, 70000, 70000, 200000,
            200000, 52328, 52328, 52328, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000,
            50000, 50000, 47115, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600,
            50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600,
            57600, 57600, 57600, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000,
            50000, 47115, 57600, 57600, 50000, 50000, 40000, 90000, 90000, 90000, 90000, 40000,
            90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000,
            90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000,
            40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000,
            90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000,
            90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000,
            90000, 90000, 90000, 90000, 60000, 90000, 90000, 90000, 90000, 60000, 90000, 90000,
            90000, 90000, 60000, 90000, 90000, 90000, 90000, 60000, 90000, 52328, 52328, 52328,
            50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 47115, 90000,
            90000, 60000, 60000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000,
            90000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000,
            50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 47115, 90000, 90000,
            50000, 50000, 200000, 200000, 200000, 200000, 200000, 70000, 70000, 70000, 70000,
            70000, 200000, 200000, 70000, 70000, 70000, 200000, 200000, 52328, 52328, 52328, 50000,
            50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 47115, 90000, 90000,
            90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000,
            50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000, 50000,
            50000, 50000, 50000, 50000, 50000, 50000, 50000, 50000, 47115, 90000, 90000, 50000,
            50000, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000,
            57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600,
            57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600,
            40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600,
            57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600,
            57600, 40000, 57600, 57600, 57600, 57600, 40000, 57600, 57600, 57600, 57600, 60000,
            60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000, 60000,
            60000, 60000, 60000, 60000, 52328, 52328, 52328, 50000, 57600, 57600, 57600, 57600,
            50000, 57600, 57600, 57600, 57600, 47115, 57600, 57600, 57600, 57600, 50000, 57600,
            57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600,
            57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000,
            57600, 57600, 57600, 57600, 47115, 57600, 57600, 50000, 50000, 200000, 200000, 200000,
            200000, 200000, 70000, 70000, 70000, 70000, 70000, 200000, 200000, 70000, 70000, 70000,
            200000, 200000, 52328, 52328, 52328, 50000, 57600, 57600, 57600, 57600, 50000, 57600,
            57600, 57600, 57600, 47115, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600,
            57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000,
            57600, 57600, 57600, 57600, 50000, 57600, 57600, 57600, 57600, 50000, 57600, 57600,
            57600, 57600, 47115, 57600, 57600, 50000, 50000, 40000, 90000, 90000, 90000, 90000,
            40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000,
            90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000,
            90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000,
            90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000,
            90000, 90000, 40000, 90000, 90000, 90000, 90000, 40000, 90000, 90000, 90000, 90000,
            40000, 90000, 90000, 90000, 90000, 60000, 90000, 90000, 90000, 90000, 60000, 90000,
            90000, 90000, 90000, 60000, 90000, 90000, 90000, 90000, 60000, 90000, 52328, 52328,
            52328, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 47115,
            90000, 90000, 60000, 60000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000,
            90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000,
            50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 47115, 90000,
            90000, 50000, 50000, 200000, 200000, 200000, 200000, 200000, 70000, 90000, 90000,
            90000, 90000, 200000, 200000, 70000, 70000, 70000, 200000, 200000, 52328, 52328, 52328,
            50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 47115, 90000,
            90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000,
            90000, 50000, 90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 50000,
            90000, 90000, 90000, 90000, 50000, 90000, 90000, 90000, 90000, 47115, 90000, 90000,
            50000, 50000,
        ];

        let run_one = |mode: i64, v_ego: f64, vision: f64, route: f64, lim: u8, navi: f64| {
            let mut s = serv();
            s.settings.turn_speed_mode = 2;
            s.settings.camera_control_mode = mode;
            s.settings.safety_factor = 1.;
            s.settings.bump_speed = 25.;
            s.settings.bump_time = 1.;
            s.nav.x_turn_distance = 100.;
            let pedals = [false, true, true, false, false];
            let mut out = Vec::with_capacity(5);
            for (idx, &gas) in pedals.iter().enumerate() {
                let mut c = CarState {
                    v_ego,
                    v_clu_ratio: 1.,
                    v_cruise: 100.,
                    gas_pressed: gas,
                    can_valid: true,
                    vehicle_navi_available: true,
                    ..CarState::default()
                };
                match lim {
                    1 => {
                        c.speed_limit = 70.;
                        c.speed_limit_distance = 60.;
                    }
                    2 => {
                        c.speed_limit = 70.;
                        if idx >= 2 {
                            c.speed_limit_distance = 60.;
                        }
                    }
                    3 => {
                        if idx >= 2 {
                            c.speed_bump_distance = 170.;
                        }
                    }
                    4 => {
                        c.speed_limit = 50.;
                        c.speed_limit_distance = 60.;
                    }
                    5 => {
                        c.vehicle_navi_active = true;
                        c.vehicle_navi_section_active = true;
                        c.vehicle_navi_speed = 50.;
                    }
                    6 => {
                        c.speed_bump_distance = 130.;
                    }
                    _ => {}
                }
                let d = s.tick(TickInput {
                    now: 1. + idx as f64 * 0.05,
                    car: Some(c),
                    selfdrive_alive: true,
                    distance_traveled: idx as f64 * v_ego * 0.05,
                    vision_speed: vision,
                    navi_curve_speed: navi,
                    route_speed: route,
                    gps: Default::default(),
                    nav_instruction: None,
                    pose: None,
                });
                out.push((d.desired_speed, d.source));
            }
            out
        };

        // Explicit CHECK-3 §1 hold-preservation cases (21 ticks restored):
        let mode2_hda = run_one(2, 25., -40., 250., 1, 250.);
        assert!((mode2_hda[0].0 - 40.).abs() < 1e-6);
        assert!((mode2_hda[1].0 - 90.).abs() < 1e-6 && mode2_hda[1].1 == "gas");
        assert!((mode2_hda[2].0 - 90.).abs() < 1e-6 && mode2_hda[2].1 == "gas");
        assert!((mode2_hda[3].0 - 70.).abs() < 1e-6 && mode2_hda[3].1 == "hda");

        let bump130 = run_one(2, 25., -40., 250., 6, 250.);
        assert!((bump130[0].0 - 40.).abs() < 1e-6);
        assert!((bump130[1].0 - 90.).abs() < 1e-6 && bump130[1].1 == "gas");
        assert!((bump130[2].0 - 90.).abs() < 1e-6 && bump130[2].1 == "gas");
        assert!(bump130[3].0 < 50. && bump130[3].1 == "hda_bump");

        let mut higher = 0usize;
        let mut no_navi_lower = [0usize; 5];
        let mut seq_idx = 0usize;
        for mode in [1i64, 2] {
            for v_ego in [16., 25.] {
                for vision in [-40., -60., 250.] {
                    for route in [250., 50.] {
                        for lim in 0..7u8 {
                            let no_navi = run_one(mode, v_ego, vision, route, lim, 250.);
                            let with_navi = run_one(mode, v_ego, vision, route, lim, -45.);
                            for tick in 0..5 {
                                let base_kph =
                                    BASE_03BB76849_MILLI_KPH[seq_idx * 5 + tick] as f64 / 1000.;
                                if no_navi[tick].0 > base_kph + 2e-3 {
                                    higher += 1;
                                }
                                if with_navi[tick].0 > base_kph + 2e-3 {
                                    higher += 1;
                                }
                                if no_navi[tick].0 < base_kph - 2e-3 {
                                    no_navi_lower[tick] += 1;
                                }
                            }
                            seq_idx += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(higher, 0, "exceeded baseline 03bb76849 on {higher} ticks");
        assert_eq!(
            no_navi_lower[0], 0,
            "initial non-pedal tick must match baseline"
        );
        let down_lower = no_navi_lower[1] + no_navi_lower[2];
        assert!(
            down_lower <= 52,
            "expected <= 52 lower ticks while pedal down (got {down_lower}: press={}, hold={})",
            no_navi_lower[1],
            no_navi_lower[2]
        );
        assert_eq!(
            no_navi_lower[3] + no_navi_lower[4],
            160,
            "expected 160 lower ticks across release ticks"
        );
    }
}
