//! Final stock-navigation input consumption and section-average policy.
use super::{
    section_average::SectionAverage, speedcam::SpeedcamPolicy, EventType, Navigation, Output,
};
use crate::brands::hyundai::{parameters::setting_int, Error};
use openpilot_cereal::car_capnp::car_state::button_event::Type;
use openpilot_params::Params;

#[derive(serde::Deserialize, serde::Serialize)]
pub struct Config {
    pub mobile_decel: bool,
    pub skip_box: bool,
    pub skip_mobile: bool,
    pub skip_unknown: bool,
    pub cancel_bump: bool,
    pub bump_decel: bool,
    pub bump_speed: f64,
    pub bump_time: f64,
    pub bump_end: f64,
    pub decel_rate: f64,
    pub section_control: bool,
    pub safety_factor: f64,
    pub long_press: i64,
}
#[derive(Default, serde::Deserialize, serde::Serialize)]
pub struct Policy {
    pub section: SectionAverage,
    pub accel_swallow: bool,
    pub gas_count: u32,
    pub gas_consumed: bool,
    pub input_consumed: bool,
    pub decel_count: u32,
    pub decel_hold: bool,
    pub decel_long_fired: bool,
    pub time: f64,
}
#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
pub struct Context {
    pub accel_rising: bool,
    pub gas_tap: bool,
    pub engaged: bool,
    pub cruise_kph: f64,
    pub v_ego: f64,
    pub cluster_ratio: f64,
}
impl Config {
    pub fn read(params: &Params, cameras: &mut SpeedcamPolicy) -> Result<Self, Error> {
        let mobile_decel = setting_int(params, "AutoNaviSpeedCtrlMode")? >= 3;
        let cancel = params.get_bool("VehicleNaviDecelCancel")?;
        let skip_box = cancel && params.get_bool("VehicleNaviDecelCancelBox")?;
        let skip_mobile = cancel && params.get_bool("VehicleNaviDecelCancelMobileZone")?;
        let cancel_bump = cancel && params.get_bool("VehicleNaviDecelCancelBump")?;
        let skip_unknown = cancel && params.get_bool("VehicleNaviDecelCancelUnknown")?;
        cameras.early_lead = cancel && params.get_bool("VehicleNaviDecelCancelEarlyWarning")?;
        Ok(Self {
            mobile_decel,
            skip_box,
            skip_mobile,
            skip_unknown,
            cancel_bump,
            bump_decel: setting_int(params, "AutoNaviSpeedCtrlMode")? >= 2,
            bump_speed: f64::from(setting_int(params, "AutoNaviSpeedBumpSpeed")?),
            bump_time: f64::from(setting_int(params, "AutoNaviSpeedBumpTime")?),
            bump_end: f64::from(
                setting_int(params, "AutoNaviSpeedBumpEndDistance")?.clamp(0, 5000),
            ) * 0.01,
            decel_rate: f64::from(setting_int(params, "AutoNaviSpeedDecelRate")?) * 0.01,
            section_control: params.get_bool("VehicleNaviSectionAvgControl")?,
            safety_factor: f64::from(setting_int(params, "AutoNaviSpeedSafetyFactor")?) * 0.01,
            long_press: i64::from(setting_int(params, "CruiseButtonLongDelay")?),
        })
    }
}
impl Policy {
    pub fn gas_tap(&mut self, pressed: bool) -> bool {
        if pressed {
            self.gas_count = self.gas_count.saturating_add(1);
            return false;
        }
        let tap = 0 < self.gas_count && self.gas_count < 40;
        self.gas_count = 0;
        tap
    }
    pub fn decel_long_press(&mut self, button: u8, config: &Config) -> bool {
        if button != 2 {
            self.decel_count = 0;
            return false;
        }
        self.decel_count = self.decel_count.saturating_add(1);
        i64::from(self.decel_count) == config.long_press + 1
    }
    pub fn consume(&mut self, c: Context) {
        self.input_consumed = true;
        self.accel_swallow = c.accel_rising;
        self.gas_consumed = c.gas_tap && !c.accel_rising;
    }
    pub fn camera(
        &mut self,
        nav: &mut Navigation,
        output: &Output,
        camera: bool,
        warning: (bool, f64),
        c: Context,
        config: &Config,
    ) -> Result<bool, Error> {
        self.gas_consumed = false;
        self.input_consumed = false;
        // A passed section warning cannot consume a gas tap or RES+.
        if nav.wrapped || nav.mode == 0 || nav.section_warning == super::SectionWarning::Passed {
            nav.camera_policy.reset_warning();
            return Ok(camera);
        }
        if !warning.1.is_finite() {
            return Err(Error::Numeric);
        }
        let allow_cancel = !stock_section_active(nav, output, config);
        let (suppress, consume) = nav.camera_policy.update(
            warning.0,
            warning.1.round_ties_even(),
            nav.total_distance,
            allow_cancel && c.engaged && c.v_ego > 5. && (c.accel_rising || c.gas_tap),
            config.mobile_decel,
            config.skip_box,
            config.skip_mobile,
            config.skip_unknown && !output.section_active,
        );
        if consume {
            self.consume(c);
        }
        Ok(!suppress && camera)
    }
    pub fn bump_target(&self, distance: f64, config: &Config) -> f64 {
        let safe = config.bump_speed / 3.6;
        let decel_dist = distance - safe * config.bump_time;
        if decel_dist <= 0. {
            return config.bump_speed;
        }
        config
            .bump_speed
            .max(250_f64.min((safe.powf(2.) + 2. * config.decel_rate * decel_dist).sqrt() * 3.6))
    }
    pub fn bump(&mut self, nav: &mut Navigation, output: &mut Output, c: Context, config: &Config) {
        if nav.wrapped || nav.mode == 0 {
            return;
        }
        let live: Vec<_> = nav
            .events
            .iter()
            .enumerate()
            .filter(|(_, e)| {
                e.kind == EventType::Bump && e.target > nav.total_distance && !e.cancelled
            })
            .map(|(i, _)| i)
            .collect();
        output.bump_distance = live
            .first()
            .map_or(0., |i| nav.events[*i].target - nav.total_distance);
        if live.is_empty()
            || !config.cancel_bump
            || !config.bump_decel
            || stock_section_active(nav, output, config)
            || self.input_consumed
            || !(c.accel_rising || c.gas_tap)
            || !c.engaged
            || c.v_ego <= 5.
        {
            return;
        }
        let distance = output.bump_distance;
        if distance <= config.bump_end || self.bump_target(distance, config) >= c.cruise_kph {
            return;
        }
        nav.events[live[0]].cancelled = true;
        output.bump_distance = live
            .get(1)
            .map_or(0., |i| nav.events[*i].target - nav.total_distance);
        self.consume(c);
    }
    pub fn section(
        &mut self,
        nav: &Navigation,
        output: &mut Output,
        c: Context,
        long_press: bool,
        config: &Config,
    ) {
        self.time += 0.01;
        if !nav.ev4 {
            self.section.reset();
            return;
        }
        let active = !nav.wrapped
            && config.section_control
            && nav.mode != 0
            && output.section_active
            && output.speed > 0.;
        let speed = if active {
            output.speed.round_ties_even()
        } else {
            0.
        };
        self.section
            .update(active, speed, self.time, nav.total_distance);
        if !active {
            return;
        }
        if !self.section.unlocked
            && !self.input_consumed
            && (c.accel_rising || c.gas_tap)
            && c.engaged
            && c.v_ego > 5.
            && c.cruise_kph > speed * config.safety_factor
        {
            self.section.unlock();
            self.consume(c);
        } else if self.section.unlocked && long_press {
            self.section.lock();
        }
        if !self.section.unlocked {
            return;
        }
        let ratio = if c.cluster_ratio > 0.5 {
            c.cluster_ratio
        } else {
            1.
        };
        let speed_allowed = self.section.allowance_kph(self.time, nav.total_distance)
            / super::section_average::DISTANCE_SCALE
            / ratio
            / config.safety_factor.max(0.5);
        if speed_allowed > speed {
            output.speed = speed_allowed;
        }
        output.speed_limit_distance = nav
            .events
            .iter()
            .filter(|e| {
                e.kind == EventType::Camera && e.speed == speed && e.target > nav.total_distance
            })
            .map(|e| e.target - nav.total_distance)
            .reduce(f64::min)
            .unwrap_or(0.);
    }
    pub fn filter_buttons(
        &mut self,
        events: Vec<(bool, Type)>,
        long_press: bool,
    ) -> Vec<(bool, Type)> {
        let mut kept = Vec::new();
        if long_press && self.decel_hold {
            self.decel_long_fired = true;
        }
        for (pressed, kind) in events {
            if self.accel_swallow && kind == Type::AccelCruise {
                if !pressed {
                    self.accel_swallow = false;
                }
                continue;
            }
            if kind != Type::DecelCruise {
                kept.push((pressed, kind));
            } else if pressed {
                if self.section.unlocked {
                    self.decel_hold = true;
                    self.decel_long_fired = false;
                } else {
                    kept.push((pressed, kind));
                }
            } else if self.decel_hold {
                if !self.decel_long_fired {
                    kept.extend([(true, Type::DecelCruise), (pressed, kind)]);
                }
                self.decel_hold = false;
            } else {
                kept.push((pressed, kind));
            }
        }
        kept
    }
}

fn stock_section_active(nav: &Navigation, output: &Output, config: &Config) -> bool {
    !nav.wrapped && !nav.ev4 && config.section_control && nav.mode != 0 && output.section_active
}

impl Navigation {
    // The status distance is an estimate, not a camera ID. Reject a still
    // forward status or an offset outside the existing camera match window.
    pub(super) fn passed_status_matches(&self) -> bool {
        self.camera_status_target
            .zip(self.camera_target)
            .is_some_and(|(status, target)| {
                status < self.total_distance
                    && (target - status).abs() <= super::STATUS_MATCH_METERS
            })
    }

    fn unmatched_preview(&self, points: &[super::Event], controlled: bool) -> bool {
        self.camera_policy.previews.iter().any(|preview| {
            // Mirror update_events' controlled-access filter only for
            // ordinary 30 km/h camera events. Preserve ambiguous warnings.
            if controlled && preview.speed == 30 && !preview.flagged && preview.kind <= 2 {
                return false;
            }
            let ahead = preview.target - self.total_distance;
            ahead >= 0.
                && (preview.flagged
                    || preview.kind == 3
                    || !points.iter().any(|point| {
                        point.speed == f64::from(preview.speed)
                            && (point.target - preview.target).abs() < 20.
                    }))
        })
    }

    /// Keep the original speed and warning distance intact for old readers.
    pub fn publish_section(
        &mut self,
        input: &super::Input<'_>,
        output: &Output,
        config: &Config,
        camera: bool,
        mut car: openpilot_cereal::car_capnp::car_state::Builder<'_>,
    ) -> Result<(), Error> {
        self.raise_block = None;
        if self.ev4 || self.wrapped {
            return Ok(());
        }
        if !config.section_control {
            self.stock_section.clear_history(input);
            self.stock_section.disabled_at = input.last_update;
            return Ok(());
        }
        let controlled = self.controlled_access(input);
        let enabled = self.mode != 0
            && output.active
            && output.section_active
            && !output.school_zone
            && camera
            && !(controlled && output.speed_limit == 30.);
        let mut stock = std::mem::take(&mut self.stock_section);
        let valid = stock.observe(self, input, output, enabled);
        self.stock_section = stock;
        let route_expired = self.mode >= 2
            && input
                .last_update
                .checked_sub(self.segment_timestamp)
                .is_none_or(|age| age > super::profile::ROUTE_TIMEOUT_NS);
        let live = enabled
            && input.position_timestamp > self.stock_section.disabled_at
            && input.hda_timestamp > self.stock_section.disabled_at
            && self.segment_timestamp > self.stock_section.disabled_at
            && ((self.profile_timestamp > self.stock_section.disabled_at
                && self.profile_timestamp > self.route_reset_timestamp)
                // A passed final point may have no successor profile for minutes.
                || (output.speed_limit_distance == 1.
                    && self.stock_section.recovered_after_points())
                || (output.speed_limit_distance <= 1.
                    && input.profile_timestamp == 0
                    && self.profile_timestamp == 0))
            && self.route_state == 1
            && self.segment_timestamp > self.route_reset_timestamp
            && self.segment_timestamp <= input.last_update
            && !route_expired;
        let mut points = if live {
            self.forward_cameras(controlled).cloned().collect()
        } else {
            Vec::new()
        };
        if self.mode == 0 || route_expired {
            self.stock_section.clear_protection();
            return Ok(());
        }
        let retained = !output.school_zone
            && self.stock_section.protect(
                self.total_distance,
                output.speed,
                controlled,
                &mut points,
            );
        if !points.is_empty() {
            let mut list = car.reborrow().init_vehicle_navi_camera_points(
                u32::try_from(points.len()).map_err(|_| Error::Numeric)?,
            );
            for (idx, point) in points.iter().enumerate() {
                let (speed, distance) = (point.speed, point.target - self.total_distance);
                let mut item = list
                    .reborrow()
                    .get(u32::try_from(idx).map_err(|_| Error::Numeric)?);
                item.set_speed_limit(super::super::state_fields::float32(speed)?);
                item.set_distance(super::super::state_fields::float32(distance)?);
            }
        }
        if !enabled || self.stock_section.blocked() == Some("frame") {
            return Ok(());
        }
        let Some(average) = input.stock_average(output.speed, 0) else {
            return Ok(());
        };
        // Only a low average raises the target; a high average keeps the base.
        let Some(cap) =
            super::section_average::stock_cap(output.speed, average, config.safety_factor)
        else {
            return Ok(());
        };
        self.raise_block = self.raise_blocked(input, output, (retained, live, valid), &points);
        if self.raise_block.is_none() {
            car.set_vehicle_navi_section_cap(cap);
        }
        Ok(())
    }

    /// The first gate that keeps a raise cap off, for the carlog diagnostic.
    fn raise_blocked(
        &self,
        input: &super::Input<'_>,
        output: &Output,
        (retained, live, valid): (bool, bool, bool),
        points: &[super::Event],
    ) -> Option<&'static str> {
        let controlled = self.controlled_access(input);
        if retained {
            return Some("retained");
        }
        if !valid {
            return Some(self.stock_section.blocked().unwrap_or("section"));
        }
        if !live {
            return Some("live");
        }
        if input.position_timestamp <= self.route_reset_timestamp
            || input.hda_timestamp <= self.route_reset_timestamp
        {
            return Some("reset");
        }
        if self.unmatched_preview(points, controlled) {
            return Some("preview");
        }
        if self.events.iter().any(|e| {
            e.kind == EventType::Camera && e.path == u8::MAX && e.target >= self.total_distance
        }) || self
            .camera_event
            .as_ref()
            .is_some_and(|event| Some(event.path) != self.route_path)
        {
            return Some("path");
        }
        if points.iter().any(|e| e.target - self.total_distance <= 1.)
            || !output.speed_limit_distance.is_finite()
            || output.speed_limit_distance < 1.
        {
            return Some("distance");
        }
        // The entry warning can persist for the entire measured section.
        // Require both the estimated warning and any tracked camera to be
        // behind us. A real approaching point still owns its deceleration.
        if output.speed_limit_distance == 1. {
            if output.speed_limit != output.speed
                || self.camera_speed != output.speed
                || input.hda.and_then(|h| h.get("MapSource")) != Some(&2.)
                || !self
                    .camera_status_target
                    .is_some_and(|t| t.is_finite() && t < self.total_distance)
                || self
                    .camera_target
                    .is_some_and(|t| !t.is_finite() || t >= self.total_distance)
                || points.iter().any(|p| p.speed < output.speed)
            {
                return Some("floor");
            }
        } else if points.is_empty()
            || self.virtual_1m_floor
            || !self.camera_target.is_some_and(|target| {
                target.is_finite()
                    && self.events.iter().any(|e| {
                        e.kind == EventType::Camera
                            && !e.cancelled
                            && Some(e.path) == self.route_path
                            && e.target == target
                    })
            })
        {
            return Some("point");
        }
        None
    }
}
