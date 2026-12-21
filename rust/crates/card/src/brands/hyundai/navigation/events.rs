use super::{EventType, Input, Navigation, Output, Profile, SectionWarning, POSITION_TIMEOUT_NS};
use crate::brands::hyundai::Error;

impl Navigation {
    fn update_section_warning(
        &mut self,
        input: &Input<'_>,
        section: bool,
        event: Option<&super::Event>,
    ) {
        use SectionWarning::{Active, FirstZero, Idle, Passed};

        if section {
            self.section_warning = if self.camera_speed > 30. && self.camera_speed < 255. {
                Active
            } else {
                Idle
            };
            return;
        }
        if matches!(self.section_warning, Idle | Passed) {
            return;
        }
        // Only retire a continuous 0x4A3 warning whose estimate and current
        // profile have both been passed. A newer profile can move it ahead.
        let passed = self.speed_zone_active
            && self.camera_speed == self.speed_zone_speed
            && self
                .camera_status_target
                .is_some_and(|t| t <= self.total_distance)
            && event
                .is_some_and(|e| e.speed == self.camera_speed && e.target <= self.total_distance);
        if !passed
            || !input.fresh_stock_signal(input.hda_timestamp, self.route_reset_timestamp)
            || !self
                .stock_section
                .valid_end(input, self.route_reset_timestamp)
        {
            self.section_warning = Idle;
        } else if let FirstZero(ts) = self.section_warning {
            // Many card cycles can share one 0x4B4 frame.
            if input.position_timestamp > ts {
                self.section_warning = Passed;
            }
        } else {
            self.section_warning = FirstZero(input.position_timestamp);
        }
    }

    pub fn update_events(
        &mut self,
        input: &Input<'_>,
        output: &mut Output,
        camera: bool,
        section_control: bool,
    ) -> Result<bool, Error> {
        output.bump_distance = 0.;
        output.school_zone = false;
        output.active = false;
        output.section_active = false;
        output.speed = 0.;
        if self.wrapped {
            self.pv5_section(input)?;
        }
        let hda = self.ev4 && input.hda_timestamp > 0;
        self.available =
            self.available || input.profile_timestamp > 0 || hda || self.speed_zone_active;
        output.available = self.available;
        self.camera_target = None;
        let camera_speed = if camera { output.speed_limit } else { 0. };
        if !section_control || self.mode == 0 || camera_speed != self.camera_speed {
            self.section_warning = SectionWarning::Idle;
        }
        if camera_speed != self.camera_speed {
            self.camera_status_target = if camera_speed > 0. {
                Some(self.total_distance + camera_speed * self.distance_time)
            } else {
                None
            };
            self.camera_speed = camera_speed;
        }
        let position_seen = input.position_timestamp > 0;
        let position_age = i128::from(input.last_update) - i128::from(input.position_timestamp);
        let recent = position_seen && (0..=i128::from(POSITION_TIMEOUT_NS)).contains(&position_age);
        let range = if recent {
            input
                .position
                .and_then(|data| data.get("POS_RANGE_AVG_SPEED"))
                .copied()
                .unwrap_or(0.)
                .trunc()
        } else {
            0.
        };
        let section = range > 0. && range < 511.;
        self.update_route(input)?;
        let controlled_access = self.controlled_access(input);
        let school_status = camera && output.speed_limit == 30. && !controlled_access;
        if self.school_active
            && (!school_status || self.total_distance - self.school_start_distance >= 1000.)
        {
            self.clear_school();
        }
        let display_only = self.mode == 0 && !self.school_control;
        if let Some(data) = input.profile {
            let timestamp = input.profile_timestamp;
            // Reading a profile for display must not consume it for camera/section control.
            let last = if display_only {
                self.school_profile_timestamp
            } else {
                self.profile_timestamp
            };
            if timestamp > last {
                let profile = match Profile::decode(data) {
                    Err(_) if display_only => return Ok(false),
                    result => result?,
                };
                let event = profile.classify();
                if timestamp > self.school_profile_timestamp {
                    self.school_profile_timestamp = timestamp;
                    if !self.wrapped && timestamp > self.route_reset_timestamp {
                        if let Some((EventType::SpeedZone, speed, _)) = event {
                            self.school_active = speed == 30. && school_status;
                            self.school_start_distance = self.total_distance;
                        }
                    }
                }
                if display_only {
                    return Ok(false);
                }
                self.profile_timestamp = timestamp;
                if !self.wrapped
                    && timestamp <= self.route_reset_timestamp
                    && self
                        .stock_section
                        .note_discarded_profile(profile, controlled_access)
                {
                    // A lost hazard cannot be restored with the section.
                    self.reroute = None;
                }
                if profile.profile_type == 16
                    && !self.wrapped
                    && timestamp > self.route_reset_timestamp
                {
                    self.camera_policy.add_preview(
                        profile.value,
                        f64::from(profile.offset),
                        self.total_distance,
                    );
                }
                if let Some((kind, speed, subtype)) = event {
                    if timestamp > self.route_reset_timestamp {
                        match kind {
                            EventType::SpeedZone => {
                                if !self.wrapped
                                    && self.profile_allowed(EventType::Camera, profile)
                                    && speed > 30.
                                {
                                    self.speed_zone_active = true;
                                    self.speed_zone_speed = speed;
                                }
                            }
                            EventType::Camera | EventType::Bump => {
                                if self.profile_allowed(kind, profile)
                                    && (!controlled_access
                                        || (kind != EventType::Bump
                                            && !(kind == EventType::Camera && speed == 30.)))
                                {
                                    self.add_event_on_path(
                                        kind,
                                        speed,
                                        subtype,
                                        profile.offset,
                                        profile.path,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        if display_only {
            return Ok(false);
        }
        let mut status_event = self.camera_event.clone().map(|cached| {
            self.events
                .iter()
                .find(|event| event.id == cached.id)
                .cloned()
                .unwrap_or(cached)
        });
        if section_control && !self.ev4 && !self.wrapped && self.mode != 0 {
            self.update_section_warning(input, section, status_event.as_ref());
        }
        let section = section || matches!(self.section_warning, SectionWarning::FirstZero(_));
        if position_seen {
            if !section || self.mode == 0 || (output.speed_limit > 0. && output.speed_limit <= 30.)
            {
                self.clear_speed_zone();
            } else if output.speed_limit > 30. && output.speed_limit < 255. {
                self.speed_zone_active = true;
                self.speed_zone_speed = output.speed_limit;
            }
        }
        let minimum = self.total_distance - 30.;
        self.events.retain(|event| {
            event.target >= minimum
                && (!controlled_access
                    || (event.kind != EventType::Bump
                        && !(event.kind == EventType::Camera && event.speed == 30.)))
        });
        // Leave the forward profile list intact, even for a same-limit successor.
        let camera = camera && self.section_warning != SectionWarning::Passed;
        if self.wrapped {
            if status_event
                .as_ref()
                .is_some_and(|cached| !self.events.iter().any(|event| event.id == cached.id))
            {
                status_event = None;
            }
            if status_event.is_none() && camera {
                status_event = self
                    .events
                    .iter()
                    .find(|event| {
                        event.kind == EventType::Camera
                            && event.speed == camera_speed
                            && event.target > self.total_distance
                            && event.target
                                <= self.camera_status_target.unwrap_or(self.total_distance)
                                    + super::STATUS_MATCH_METERS
                    })
                    .cloned();
            }
            self.camera_event = status_event;
        } else if camera {
            if let Some(cached) = &status_event {
                if cached.speed != camera_speed {
                    self.events.retain(|event| event.id != cached.id);
                    status_event = None;
                }
            }
            if status_event.is_none() {
                status_event = self
                    .events
                    .iter()
                    .find(|event| {
                        event.kind == EventType::Camera
                            && event.speed == camera_speed
                            && event.target >= self.total_distance - 30.
                            && event.target
                                <= self.camera_status_target.unwrap_or(self.total_distance)
                                    + super::STATUS_MATCH_METERS
                    })
                    .cloned();
            }
            self.camera_event = status_event;
        } else if let Some(cached) = status_event {
            self.events.retain(|event| event.id != cached.id);
            self.camera_event = None;
        }
        let bump = self.events.iter().find(|event| {
            event.target > self.total_distance && event.kind == EventType::Bump && !event.cancelled
        });
        if let Some(event) = bump {
            output.bump_distance = event.target - self.total_distance;
        }
        let has_bump = bump.is_some();
        if self.speed_zone_active && !self.wrapped && !position_seen && !camera {
            self.clear_speed_zone();
        }
        if !camera && self.school_active {
            self.clear_school();
        }
        if self.school_control && self.school_active && !controlled_access {
            output.school_zone = true;
            output.speed_limit = 30.;
            if self.mode != 0 {
                output.active = true;
                output.speed = 30.;
            }
            return Ok(false);
        }
        if self.mode != 0 && self.speed_zone_active {
            output.active = true;
            output.section_active = true;
            output.speed = self.speed_zone_speed;
        }
        let target = if self.wrapped {
            if camera {
                self.camera_event.clone()
            } else {
                None
            }
        } else if camera {
            self.camera_event.clone()
        } else {
            self.events
                .iter()
                .find(|event| event.kind == EventType::Camera && event.target > self.total_distance)
                .cloned()
        };
        let mut has_camera = false;
        if let Some(event) = target {
            self.camera_target = Some(event.target);
            output.speed_limit = event.speed;
            output.active = true;
            if output.speed <= 0. {
                output.speed = event.speed;
            }
            has_camera = true;
        }
        if has_bump {
            output.active = true;
        }
        Ok(has_camera)
    }
}

// Use the same position timeout as update_events.
// Require a fresh HDA limit as well: a cached speed zone is not a new limit.
impl Input<'_> {
    pub(super) fn fresh_stock_signal(&self, stamp: u64, reset_ns: u64) -> bool {
        !self.pt_timeout
            && stamp > reset_ns
            && self
                .last_update
                .checked_sub(stamp)
                .is_some_and(|age| age <= POSITION_TIMEOUT_NS)
    }

    pub(super) fn stock_average(&self, limit: f64, reset_ns: u64) -> Option<f64> {
        if !(self.metric
            && self.forward_motion
            && self.fresh_stock_signal(self.position_timestamp, reset_ns)
            && self.fresh_stock_signal(self.hda_timestamp, reset_ns)
            && limit > 30.
            && limit < 255.
            && self.hda?.get("SPEED_LIMIT")? == &limit)
        {
            return None;
        }
        let average = *self.position?.get("POS_RANGE_AVG_SPEED")?;
        (average > 0. && average < 511. && average.fract() == 0.).then_some(average)
    }
}
