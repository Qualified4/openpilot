use super::pedals::CancelTimer;
use super::{CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::car_capnp::car_state::{self, button_event::Type as Button};

fn name(button: Button) -> &'static str {
    match button {
        Button::Unknown => "unknown",
        Button::LeftBlinker => "leftBlinker",
        Button::RightBlinker => "rightBlinker",
        Button::AccelCruise => "accelCruise",
        Button::DecelCruise => "decelCruise",
        Button::Cancel => "cancel",
        Button::Lkas => "lkas",
        Button::AltButton2 => "altButton2",
        Button::MainCruise => "mainCruise",
        Button::SetCruise => "setCruise",
        Button::ResumeCruise => "resumeCruise",
        Button::GapAdjustCruise => "gapAdjustCruise",
        Button::LfaButton => "lfaButton",
        Button::PaddleLeft => "paddleLeft",
        Button::PaddleRight => "paddleRight",
    }
}
fn long_speed(speed: Number, button: Button) -> Number {
    let remainder = speed.value.rem_euclid(10.);
    speed.with_value(if button == Button::AccelCruise {
        speed.value + 10. - remainder
    } else {
        speed.value - 10. + (-remainder).rem_euclid(10.)
    })
}
impl CruiseCarrot {
    fn prepare_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        speed: Number,
        voice_accel: bool,
    ) -> Result<(Number, Button, bool), Error> {
        let mut speed = speed;
        let mut button = Button::Unknown;
        let mut gap_release = false;
        if self.hdp_supported
            && !cs.get_can_valid()
            && self.s.button_prev == u16::from(Button::GapAdjustCruise)
        {
            self.s.button_cnt = 0;
            self.s.long_pressed = false;
        }
        let events: Vec<(Button, bool)> = if voice_accel {
            vec![(Button::AccelCruise, true), (Button::AccelCruise, false)]
        } else {
            cs.get_button_events()?
                .iter()
                .map(|b| Ok((b.get_type()?, b.get_pressed())))
                .collect::<Result<_, Error>>()?
        };
        if self.s.button_cnt > 0 {
            self.s.button_cnt += 1;
            if [
                u16::from(Button::AccelCruise),
                u16::from(Button::DecelCruise),
            ]
            .contains(&self.s.button_prev)
                && cs.get_cruise_speed_big_step()
            {
                self.s.button_big_step = true;
            }
        }
        for &(bt, pressed) in &events {
            if bt == Button::Cancel
                && pressed
                && self.s.button_prev == u16::from(Button::GapAdjustCruise)
            {
                self.s.button_cnt = 0;
                self.s.long_pressed = false;
            }
            if [Button::PaddleLeft, Button::PaddleRight].contains(&bt) && pressed {
                button = bt;
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                continue;
            }
            if pressed
                && self.s.button_cnt == 0
                && (bt != Button::GapAdjustCruise || !self.hdp_supported || cs.get_can_valid())
                && [
                    Button::AccelCruise,
                    Button::DecelCruise,
                    Button::GapAdjustCruise,
                    Button::Cancel,
                    Button::LfaButton,
                ]
                .contains(&bt)
            {
                self.s.button_cnt = 1;
                self.s.button_prev = u16::from(bt);
                self.s.button_big_step = !voice_accel
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                    && cs.get_cruise_speed_big_step();
                self.s.button_long_time = if bt == Button::GapAdjustCruise && self.hdp_supported {
                    70
                } else {
                    i64::from(self.s._cruise_button_long_delay)
                        + if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                            0
                        } else {
                            30
                        }
                };
            } else if !pressed && self.s.button_cnt > 0 && u16::from(bt) == self.s.button_prev {
                if bt == Button::GapAdjustCruise
                    && self.hdp_supported
                    && !self.s.long_pressed
                    && self.s.button_cnt > 70
                {
                    button = bt;
                    gap_release = true;
                } else if bt == Button::Cancel {
                    button = bt;
                } else if self.s.button_big_step
                    && !self.s.long_pressed
                    && [Button::AccelCruise, Button::DecelCruise].contains(&bt)
                {
                    speed = long_speed(speed, bt);
                    button = bt;
                } else if !self.s.long_pressed {
                    if bt == Button::AccelCruise {
                        let unit = f64::from(self.s._cruise_speed_unit_basic)
                            * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value + 0.01) / unit).ceil() * unit)
                        } else {
                            Number::float(((speed.value + 0.01) / unit).ceil() * unit)
                        };
                    } else if bt == Button::DecelCruise {
                        let raw = if [1, 2, 3].contains(&self.s._cruise_button_mode) {
                            self.s._cruise_speed_unit
                        } else {
                            self.s._cruise_speed_unit_basic
                        };
                        let unit = f64::from(raw) * if self.s.is_metric { 1. } else { 1.609344 };
                        if unit == 0. {
                            return Err(Error::Numeric);
                        }
                        speed = if self.s.is_metric {
                            Number::int(((speed.value - 0.01) / unit).floor() * unit)
                        } else {
                            Number::float(((speed.value - 0.01) / unit).floor() * unit)
                        };
                    }
                    button = bt;
                }
                self.s.long_pressed = false;
                self.s.button_cnt = 0;
                self.s.button_big_step = false;
            }
        }
        if self.s.button_cnt > self.s.button_long_time {
            self.s.long_pressed = true;
            let bt = Button::try_from(self.s.button_prev)?;
            if [Button::AccelCruise, Button::DecelCruise].contains(&bt) {
                speed = long_speed(speed, bt);
                button = bt;
                if self.s.button_long_time == 0 {
                    return Err(Error::Numeric);
                }
                self.s.button_cnt = self.s.button_cnt.rem_euclid(self.s.button_long_time);
            } else if self.s.button_cnt < self.s.button_long_time + 2 {
                button = bt;
            }
        }
        if button != Button::Cancel {
            for &(bt, pressed) in &events {
                if !pressed && [Button::SetCruise, Button::ResumeCruise].contains(&bt) {
                    return Ok((speed, bt, false));
                }
            }
        }
        Ok((speed, button, self.s.long_pressed || gap_release))
    }
    fn carrot_command(
        &mut self,
        mut speed: Number,
        mut button: Button,
        mut long: bool,
    ) -> Result<(Number, Button, bool), Error> {
        if self.s.carrot_cmd_index_last != self.s.carrot_cmd_index {
            self.s.carrot_cmd_index_last = self.s.carrot_cmd_index;
            self.prints.push(format!(
                "Carrot command(cruise.py): {} {}",
                self.s.carrot_cmd, self.s.carrot_arg
            ));
            match (self.s.carrot_cmd.as_str(), self.s.carrot_arg.as_str()) {
                ("CRUISE", "OFF") => self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "ON") => self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (carrot command)",
                    false,
                    false,
                ),
                ("CRUISE", "GO") => {
                    if button == Button::Unknown {
                        button = Button::AccelCruise;
                        long = false;
                        self.add_log("Cruise accelCruise (carrot command)");
                    }
                }
                ("CRUISE", "STOP") => {
                    speed = Number::int(5.);
                    self.s._cruise_speed_initialized = false;
                    self.add_log("Cruise stop (carrot command)");
                }
                ("SPEED", "UP") => {
                    speed = self.auto_speed_up(speed);
                    self.add_log("Cruise speed up (carrot command)");
                }
                ("SPEED", "DOWN") => {
                    if speed.value > 20. {
                        speed = speed.sub_int(10.);
                        self.add_log("Cruise speed downup (carrot command)");
                    }
                }
                ("SPEED", arg) => {
                    // carrot's `int(self.carrot_arg)` raised on a non-numeric
                    // argument and took card (and vehicle control) down; a
                    // malformed remote command is ignored instead.
                    if let Some(value) = super::integer::command_speed(arg).ok().flatten() {
                        speed = Number::int(value);
                        self.add_log(&format!("Cruise speed set to {speed} (carrot command)"));
                    }
                }
                _ => (),
            }
        }
        Ok((speed, button, long))
    }
    pub(super) fn update_buttons(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        speed: Number,
        now: f64,
    ) -> Result<Number, Error> {
        let voice = {
            let minimum = self.s._cruise_speed_min.max(if self.pcm_cruise {
                30.
            } else {
                self.s._cruise_speed_min
            });
            let current = speed.value;
            let allowed = self.assistant_speed_valid
                && cs.get_can_valid()
                && enabled
                && self.long_active
                && self.openpilot_longitudinal
                && cs.get_cruise_state()?.get_available()
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
                && !(cs.get_brake_pressed()
                    || cs.get_gas_pressed()
                    || !cs.get_button_events()?.is_empty()
                    || self.s.button_cnt != 0
                    || self.s._hold_interlock_active)
                && self.s._soft_hold_active == 0
                && minimum <= current
                && current <= self.s._cruise_speed_max
                && !(self.pcm_cruise
                    && (self.s.speed_from_pcm == 1
                        || (self.s.speed_from_pcm == 3 && self.brand == "toyota")))
                && self.s.carrot_cmd_index_last == self.s.carrot_cmd_index;
            self.assistant_speed
                .read(now, allowed, current, minimum, self.s._cruise_speed_max)
        };
        let voice_accel = voice.as_ref().is_some_and(|v| v.action == "speed_up");
        let (button_speed, button, long) = self.prepare_buttons(cs, speed, voice_accel)?;
        let (mut speed, button, long) = self.carrot_command(speed, button, long)?;
        if let Some(target) = voice.as_ref().and_then(|v| v.target) {
            speed = Number::float(target);
            self.s._pause_auto_speed_up = true;
            self.s._v_cruise_kph_at_brake = Number::int(0.);
        }
        if [
            Button::AccelCruise,
            Button::DecelCruise,
            Button::SetCruise,
            Button::ResumeCruise,
        ]
        .contains(&button)
        {
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            if self.s.auto_cruise_control_cancel_timer > 0 {
                self.add_log(&format!(
                    "AutoCruiseControl cancel timer RESET {}",
                    name(button)
                ));
                self.s.auto_cruise_control_cancel_timer = 0;
            }
            if self.s._cruise_cancel_state {
                self.add_log(&format!("Cruise Cancel state RESET {}", name(button)));
                self.s._cruise_cancel_state = false;
            }
        }
        if !long {
            match button {
                Button::SetCruise | Button::ResumeCruise => {
                    self.s._lat_enabled = true;
                    self.s._soft_hold_active = 0;
                    self.s._cruise_ready = false;
                    self.s.carrot_cruise_active = false;
                    self.s._pause_auto_speed_up = button == Button::SetCruise;
                    if button == Button::SetCruise {
                        speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                    } else if self.s._v_cruise_kph_at_brake.value > 0. {
                        speed = self.s._v_cruise_kph_at_brake;
                    } else if !self.s._cruise_speed_initialized {
                        speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                    }
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                    self.s._cruise_speed_initialized = true;
                }
                Button::AccelCruise => {
                    self.s._lat_enabled = true;
                    self.s._pause_auto_speed_up = false;
                    if self.s._soft_hold_active > 0 {
                        self.s._soft_hold_active = 0;
                    } else if self.s.carrot_cruise_active {
                        self.s._v_cruise_kph_at_brake = Number::int(0.);
                    } else if self.s._cruise_ready
                        || !enabled
                        || cs.get_cruise_state()?.get_standstill()
                    {
                        if self.s._v_cruise_kph_at_brake.value > 0. {
                            speed = speed.max(self.s._v_cruise_kph_at_brake);
                            self.s._v_cruise_kph_at_brake = Number::int(0.);
                            self.s._cruise_speed_initialized = true;
                        } else if !self.s._cruise_speed_initialized {
                            speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                            self.s._cruise_speed_initialized = true;
                            self.add_log(&format!("{speed} Cruise resume from current speed"));
                        }
                    } else {
                        self.s._v_cruise_kph_at_brake = Number::int(0.);
                        speed = if self.s._cruise_button_mode == 0 {
                            button_speed
                        } else {
                            self.desired(speed)?
                        };
                    }
                    self.s._cruise_speed_initialized = true;
                    self.s.carrot_cruise_active = false;
                }
                Button::DecelCruise => {
                    self.s._lat_enabled = true;
                    self.s._pause_auto_speed_up = true;
                    if self.s._soft_hold_active > 0 {
                        self.control(
                            -1,
                            CancelTimer::Bypass,
                            "Cruise off,softhold mode (decelCruise)",
                            false,
                            false,
                        );
                    } else if self.s._cruise_ready {
                        self.s._paddle_decel_active = true;
                    } else if !enabled
                        || (self.s.v_ego_kph_set > speed.value + 2.
                            && [2, 3].contains(&self.s._cruise_button_mode))
                    {
                        speed = Number::int(self.s.v_ego_kph_set.max(self.s._cruise_speed_min));
                    } else if [0, 1].contains(&self.s._cruise_button_mode) {
                        speed = button_speed;
                    } else if self.s.v_ego_kph_set < 1. {
                        self.s.carrot_cruise_active = true;
                    } else if self.s.v_ego_kph_set > self.s._cruise_speed_min
                        && speed.value > self.s.v_ego_kph_set
                    {
                        speed = Number::int(self.s.v_ego_kph_set);
                    } else {
                        self.s.carrot_cruise_active = true;
                    }
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                    self.s._cruise_speed_initialized = true;
                }
                Button::GapAdjustCruise => {
                    let maximum = match self.int("LongitudinalPersonalityMax")? {
                        3 => 3,
                        4 => 4,
                        _ => 3,
                    };
                    let requested = self.int("CruiseGapLevels")?;
                    let mut levels = if requested > 0 {
                        requested.max(2).min(maximum)
                    } else {
                        maximum
                    };
                    if !self.openpilot_longitudinal {
                        levels = maximum;
                    }
                    let personality = if self.openpilot_longitudinal
                        || cs.get_pcm_cruise_gap() == 0
                        || levels < maximum
                    {
                        let current = self.int("LongitudinalPersonality")?;
                        if 0 < current && current < levels {
                            current - 1
                        } else {
                            levels - 1
                        }
                    } else {
                        (i32::from(cs.get_pcm_cruise_gap()) - 1).clamp(0, maximum - 1)
                    };
                    self.put("LongitudinalPersonality", personality.to_string());
                }
                Button::LfaButton => {
                    match self.s._lfa_button_mode {
                        0 => {
                            self.s._lat_enabled = !self.s._lat_enabled;
                            // carrot's `"Lateral " + "enabled" if ... else "disabled"`
                            // dropped the prefix by precedence.
                            self.add_log(if self.s._lat_enabled {
                                "Lateral enabled"
                            } else {
                                "Lateral disabled"
                            });
                        }
                        2 => self.s.carrot_cruise_active = true,
                        _ => self.s._paddle_decel_active = true,
                    };
                    self.prints.push("lfaButton".to_owned());
                }
                Button::Cancel => {
                    self.s._paddle_decel_active = false;
                    if self.s._cancel_button_mode == 1 {
                        self.s._lat_enabled = false;
                        self.add_log("Lateral disabled");
                    }
                    self.s._cruise_cancel_state = true;
                }
                Button::Unknown
                | Button::LeftBlinker
                | Button::RightBlinker
                | Button::Lkas
                | Button::AltButton2
                | Button::MainCruise
                | Button::PaddleLeft
                | Button::PaddleRight => (),
            }
        } else {
            match button {
                Button::AccelCruise => {
                    speed = button_speed;
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                }
                Button::DecelCruise => {
                    self.s._pause_auto_speed_up = true;
                    speed = button_speed;
                    self.s._v_cruise_kph_at_brake = Number::int(0.);
                }
                Button::GapAdjustCruise if self.hdp_supported => {
                    self.hdp_requested = !self.hdp_requested;
                    self.put("HdpEnabled", u8::from(self.hdp_requested).to_string());
                }
                Button::GapAdjustCruise | Button::LfaButton => {}
                Button::Cancel => {
                    self.s._cruise_cancel_state = true;
                    self.s._lat_enabled = false;
                    self.s._paddle_decel_active = false;
                    self.add_log("Lateral disabled");
                }
                Button::Unknown
                | Button::LeftBlinker
                | Button::RightBlinker
                | Button::Lkas
                | Button::AltButton2
                | Button::MainCruise
                | Button::SetCruise
                | Button::ResumeCruise
                | Button::PaddleLeft
                | Button::PaddleRight => (),
            }
        }
        if self.s._paddle_mode > 0 && [Button::PaddleLeft, Button::PaddleRight].contains(&button) {
            if self.s._paddle_mode == 3 {
                self.s.carrot_cruise_active = true;
            } else {
                self.control(
                    -2,
                    CancelTimer::Bypass,
                    "Cruise off & Ready (paddle)",
                    false,
                    false,
                );
                if self.s._paddle_mode == 2 {
                    self.s._paddle_decel_active = true;
                }
            }
        } else if self.s._paddle_decel_active && !enabled {
            self.control(
                1,
                CancelTimer::Bypass,
                "Cruise on (paddle decel)",
                false,
                false,
            );
        }
        let updated = self.update_cruise_state(cs, enabled, speed)?;
        if ![Button::SetCruise, Button::ResumeCruise].contains(&button) {
            speed = updated;
        }
        Ok(speed)
    }
}

#[cfg(test)]
mod tests {
    use super::{Button, Number};

    #[test]
    fn gap_has_a_fixed_boundary_and_does_not_reread_pending_writes() {
        use openpilot_cereal::car_capnp::car_state;
        for delay in [30, 100] {
            let mut c = super::super::pedals::tests::cruise();
            c.s._cruise_button_long_delay = delay;
            let mut msg = capnp::message::Builder::new_default();
            let mut cs = msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            let mut requested = false;
            for frames in [23, 29, 30, 31, 69, 70, 71, 80, 300] {
                for frame in 0..=frames {
                    if frame == 0 || frame == frames {
                        let mut event = cs.reborrow().init_button_events(1).get(0);
                        event.set_type(Button::GapAdjustCruise);
                        event.set_pressed(frame == 0);
                    } else {
                        cs.reborrow().init_button_events(0);
                    }
                    c.update_buttons(
                        cs.reborrow_as_reader(),
                        true,
                        Number::int(80.),
                        frame as f64 * 0.01,
                    )
                    .unwrap();
                }
                let writes = c.take_param_writes();
                assert_eq!(writes.len(), 1, "frames={frames}");
                if frames >= 70 {
                    requested = !requested;
                    assert_eq!(
                        writes[0],
                        (
                            "HdpEnabled".to_string(),
                            vec![if requested { b'1' } else { b'0' }]
                        )
                    );
                } else {
                    assert_eq!(writes[0].0, "LongitudinalPersonality");
                }
            }
        }
    }
    #[test]
    fn long_gap_and_lfa_consume_release_without_a_short_press() {
        use openpilot_cereal::car_capnp::car_state;
        for button in [Button::GapAdjustCruise, Button::LfaButton] {
            let mut c = super::super::pedals::tests::cruise();
            c.s._cruise_button_long_delay = 30;
            c.s._lfa_button_mode = 0;
            let lateral = c.s._lat_enabled;
            let mut msg = capnp::message::Builder::new_default();
            let mut cs = msg.init_root::<car_state::Builder>();
            cs.set_can_valid(true);
            for frame in 0..=150 {
                if frame == 0 || frame == 150 {
                    let mut event = cs.reborrow().init_button_events(1).get(0);
                    event.set_type(button);
                    event.set_pressed(frame == 0);
                } else {
                    cs.reborrow().init_button_events(0);
                }
                c.update_buttons(
                    cs.reborrow_as_reader(),
                    true,
                    Number::int(80.),
                    frame as f64 * 0.01,
                )
                .unwrap();
                let threshold = if button == Button::GapAdjustCruise {
                    70
                } else {
                    60
                };
                assert_eq!(c.s.long_pressed, (threshold..150).contains(&frame));
                assert_eq!(c.s._lat_enabled, lateral);
                let writes = c.take_param_writes();
                if button == Button::GapAdjustCruise && frame == 70 {
                    assert_eq!(writes, vec![("HdpEnabled".into(), b"1".to_vec())]);
                } else {
                    assert!(writes.is_empty());
                }
            }
        }
    }

    #[test]
    fn a_malformed_speed_command_is_ignored_instead_of_failing_the_frame() {
        let mut c = super::super::pedals::tests::cruise();
        for (arg, expected) in [("RESET", 80.), ("", 80.), ("120", 120.), ("250", 80.)] {
            c.s.carrot_cmd = "SPEED".into();
            c.s.carrot_arg = arg.into();
            c.s.carrot_cmd_index += 1;
            let (speed, _, _) = c
                .carrot_command(Number::int(80.), Button::Unknown, false)
                .unwrap_or_else(|e| panic!("{arg:?}: {e:?}"));
            assert_eq!(speed.value, expected, "{arg:?}");
        }
    }

    #[test]
    fn r5_section_buttons_and_pedals_reach_cruise_speed_across_12_conditions() {
        use crate::brands::hyundai::{
            navigation::{
                policy::{Config, Context, Policy},
                EventType, Input, Navigation, Output,
            },
            wire::Values,
        };
        use openpilot_cereal::car_capnp::car_state;

        fn cfg() -> Config {
            Config {
                mobile_decel: true,
                skip_box: true,
                skip_mobile: true,
                skip_unknown: true,
                cancel_bump: true,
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
        fn scene(wrapped: bool, ev4: bool) -> (Navigation, Output) {
            let dir = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(dir.path(), "d").unwrap();
            params.put("VehicleSpeedCameraDistanceTime", b"61").unwrap();
            params.put("VehicleNaviCanControl", b"1").unwrap();
            params.put("VehicleNaviSchoolZoneControl", b"0").unwrap();
            let mut nav = Navigation::new(wrapped, ev4, &params).unwrap();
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
        fn signals(avg: f64, link: f64) -> (Values, Values) {
            (
                Values::from([
                    ("SPEED_LIMIT".into(), 70.),
                    ("MapSource".into(), 2.),
                    ("LinkClass".into(), link),
                ]),
                Values::from([("POS_RANGE_AVG_SPEED".into(), avg)]),
            )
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
        fn make_cruise() -> super::CruiseCarrot {
            let mut c = super::super::pedals::tests::cruise();
            c.s.is_metric = true;
            c.s._cruise_button_mode = 0;
            c.s._cruise_speed_unit_basic = 1;
            c.s._cruise_speed_unit = 1;
            c.s._cruise_button_long_delay = 2;
            c.s._cruise_speed_initialized = true;
            c.s._gas_tok_timer = 40;
            c.s.v_ego_kph_set = 72.;
            c
        }
        #[allow(clippy::too_many_arguments)]
        fn step(
            cruise: &mut super::CruiseCarrot,
            nav: &mut Navigation,
            pol: &mut Policy,
            o: &mut Output,
            inp: &Input<'_>,
            config: &Config,
            raw_events: Vec<(bool, Button)>,
            held_button: u8,
            gas_pressed: bool,
            engaged: bool,
            speed: Number,
            now: f64,
        ) -> (Number, (f64, bool, u32), bool) {
            let accel_rising = raw_events
                .iter()
                .any(|(pressed, kind)| *pressed && *kind == Button::AccelCruise);
            let gas_tap = pol.gas_tap(gas_pressed);
            let ctx = Context {
                accel_rising,
                gas_tap,
                engaged,
                cruise_kph: speed.value,
                v_ego: 20.,
                cluster_ratio: 1.,
            };
            let camera = pol
                .camera(nav, o, true, (true, o.speed_limit), ctx, config)
                .unwrap();
            pol.bump(nav, o, ctx, config);
            let long_press = pol.decel_long_press(held_button, config);
            pol.section(nav, o, ctx, long_press, config);
            let mut msg = capnp::message::Builder::new_default();
            let mut cs = msg.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.set_v_ego(20.);
            cs.set_gas_pressed(gas_pressed);
            cs.reborrow().init_cruise_state().set_available(true);
            nav.publish_section(inp, o, config, camera, cs.reborrow())
                .unwrap();
            let filtered = pol.filter_buttons(raw_events, long_press);
            let mut list = cs.reborrow().init_button_events(filtered.len() as u32);
            for (idx, &(pressed, kind)) in filtered.iter().enumerate() {
                let mut item = list.reborrow().get(idx as u32);
                item.set_pressed(pressed);
                item.set_type(kind);
            }
            cruise.set_speedcam_gas_tok_consumed(pol.gas_consumed);
            let reader = cs.into_reader();
            let pub_out = (
                reader.get_vehicle_navi_section_cap(),
                reader.get_vehicle_navi_exclude_virtual1m(),
                reader.get_vehicle_navi_camera_points().unwrap().len(),
            );
            cruise.prepare_brake_gas(reader).unwrap();
            let next_speed = cruise.update_buttons(reader, engaged, speed, now).unwrap();
            (next_speed, pub_out, camera)
        }

        let config = cfg();
        let (h, p) = signals(70., 0.);
        let inp = input(&h, &p);

        // 1. Section active (cap=77): + short, long, repeat adjust set speed directly.
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            let mut pol = Policy::default();
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise)],
                1,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, out), (90., (77., false, 1)));
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(false, Button::AccelCruise)],
                0,
                false,
                true,
                s,
                1.02,
            );
            assert_eq!((s.value, out), (91., (77., false, 1)));
            let (mut s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise)],
                1,
                false,
                true,
                s,
                1.03,
            );
            for k in 1..=4 {
                let (ns, out, _) = step(
                    &mut cruise,
                    &mut nav,
                    &mut pol,
                    &mut o,
                    &inp,
                    &config,
                    vec![],
                    1,
                    false,
                    true,
                    s,
                    1.03 + 0.01 * f64::from(k),
                );
                s = ns;
                assert_eq!(out, (77., false, 1));
            }
            assert_eq!(s.value, 110.);
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(false, Button::AccelCruise)],
                0,
                false,
                true,
                s,
                1.08,
            );
            assert_eq!(s.value, 110.);
        }

        // 2. Section active (cap=77): - short, long, repeat adjust set speed directly without locking.
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            let mut pol = Policy::default();
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::DecelCruise)],
                2,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, out), (90., (77., false, 1)));
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(false, Button::DecelCruise)],
                0,
                false,
                true,
                s,
                1.02,
            );
            assert_eq!((s.value, out), (89., (77., false, 1)));
            let (mut s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::DecelCruise)],
                2,
                false,
                true,
                s,
                1.03,
            );
            for k in 1..=4 {
                let (ns, out, _) = step(
                    &mut cruise,
                    &mut nav,
                    &mut pol,
                    &mut o,
                    &inp,
                    &config,
                    vec![],
                    2,
                    false,
                    true,
                    s,
                    1.03 + 0.01 * f64::from(k),
                );
                s = ns;
                assert_eq!(out, (77., false, 1));
            }
            assert_eq!(s.value, 70.);
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(false, Button::DecelCruise)],
                0,
                false,
                true,
                s,
                1.08,
            );
            assert_eq!((s.value, out), (70., (77., false, 1)));
        }

        // 3. Section active, high average (avg=74) publishes no cap: + and - still adjust set speed normally.
        {
            let (h74, p74) = signals(74., 0.);
            let inp74 = input(&h74, &p74);
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            let mut pol = Policy::default();
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp74,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, out.0), (91., 0.));
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp74,
                &config,
                vec![(true, Button::DecelCruise), (false, Button::DecelCruise)],
                0,
                false,
                true,
                s,
                1.02,
            );
            assert_eq!((s.value, out.0), (90., 0.));
        }

        // 4. Overlap: section + box/mobile camera -> + is not consumed, camera stays active, set speed rises.
        for kind in [2u32, 3u32] {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            nav.camera_policy
                .add_preview((15 << 4) | kind, 427., nav.total_distance);
            let mut pol = Policy::default();
            let (s, _, camera) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert!(camera && !pol.input_consumed && !pol.accel_swallow);
            assert_eq!(s.value, 91.);
        }

        // 5. Overlap: section + speed bump -> + and gas tap not consumed, bump stays active, set speed rises.
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            nav.add_event(EventType::Bump, 0., 0, 50);
            let mut pol = Policy::default();
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, o.bump_distance), (91., 50.));
            assert!(
                !pol.input_consumed
                    && nav
                        .events
                        .iter()
                        .any(|e| e.kind == EventType::Bump && !e.cancelled)
            );
            let _ = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![],
                0,
                true,
                true,
                s,
                1.02,
            );
            let _ = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![],
                0,
                false,
                true,
                s,
                1.03,
            );
            assert!(!pol.gas_consumed && o.bump_distance == 50.);
        }

        // 6. Pedal tap during active section reaches CruiseCarrot (_gas_tok == true).
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            let mut pol = Policy::default();
            let _ = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![],
                0,
                true,
                true,
                Number::int(90.),
                1.01,
            );
            let (_, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![],
                0,
                false,
                true,
                Number::int(90.),
                1.02,
            );
            assert_eq!(out, (77., false, 1));
            assert!(!pol.gas_consumed && cruise.s._gas_tok);
        }

        // 7. Pause (engaged=false) / Cancel / Resume during section pass through unchanged.
        {
            let mut cruise = make_cruise();
            cruise.s._v_cruise_kph_at_brake = Number::int(95.);
            let (mut nav, mut o) = scene(false, false);
            let mut pol = Policy::default();
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::Cancel), (false, Button::Cancel)],
                0,
                false,
                false,
                Number::int(80.),
                1.01,
            );
            assert_eq!((s.value, cruise.s._cruise_cancel_state), (72., true));
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                false,
                s,
                1.02,
            );
            assert_eq!(s.value, 95.);
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::DecelCruise), (false, Button::DecelCruise)],
                0,
                false,
                false,
                s,
                1.03,
            );
            assert_eq!(s.value, 72.);
        }

        // 8. Setting OFF (section_control=false): I1 & legacy box camera cancel preserved.
        {
            let mut off = cfg();
            off.section_control = false;
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            nav.camera_policy
                .add_preview((15 << 4) | 2, 427., nav.total_distance);
            let mut pol = Policy::default();
            let (s, out, camera) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &off,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert!(!camera && pol.input_consumed);
            assert_eq!((s.value, out), (90., (0., false, 0)));
        }

        // 9. Outside section (section_active=false): box camera & bump cancel preserved.
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            o.section_active = false;
            nav.camera_policy
                .add_preview((15 << 4) | 2, 427., nav.total_distance);
            let mut pol = Policy::default();
            let (s, out, camera) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert!(!camera && pol.input_consumed);
            assert_eq!((s.value, out), (90., (0., false, 0)));
        }

        // 10. Existing exception: mobile_decel=false suppresses mobile without consuming +.
        {
            let mut moff = cfg();
            moff.mobile_decel = false;
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            nav.camera_policy
                .add_preview((15 << 4) | 3, 427., nav.total_distance);
            let mut pol = Policy::default();
            let (s, out, camera) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &moff,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert!(!camera && !pol.input_consumed);
            assert_eq!((s.value, out), (91., (0., false, 0)));
        }

        // 11. Existing exception: school zone / controlled-access 30 suppresses cap while +/- pass through.
        {
            let (hc, pc) = signals(70., 1.);
            let inpc = input(&hc, &pc);
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, false);
            o.school_zone = true;
            let mut pol = Policy::default();
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inpc,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, out), (91., (0., false, 0)));
            o.school_zone = false;
            o.speed_limit = 30.;
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inpc,
                &config,
                vec![(true, Button::DecelCruise), (false, Button::DecelCruise)],
                0,
                false,
                true,
                s,
                1.02,
            );
            assert_eq!((s.value, out), (90., (0., false, 0)));
        }

        // 12. Existing exception: EV4 keeps legacy unlock/lock; PV5 (wrapped) stays unchanged.
        {
            let mut cruise = make_cruise();
            let (mut nav, mut o) = scene(false, true);
            let mut pol = Policy::default();
            let (s, out, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert!(pol.section.unlocked && pol.input_consumed);
            assert_eq!(
                (s.value, o.speed_limit_distance, out),
                (90., 1995., (0., false, 0))
            );
            let (mut s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(true, Button::DecelCruise)],
                2,
                false,
                true,
                s,
                1.02,
            );
            for k in 1..=2 {
                let (ns, _, _) = step(
                    &mut cruise,
                    &mut nav,
                    &mut pol,
                    &mut o,
                    &inp,
                    &config,
                    vec![],
                    2,
                    false,
                    true,
                    s,
                    1.02 + 0.01 * f64::from(k),
                );
                s = ns;
            }
            let (s, _, _) = step(
                &mut cruise,
                &mut nav,
                &mut pol,
                &mut o,
                &inp,
                &config,
                vec![(false, Button::DecelCruise)],
                0,
                false,
                true,
                s,
                1.05,
            );
            assert!(!pol.section.unlocked && s.value == 90.);

            let mut pv5_cruise = make_cruise();
            let (mut pv5, mut pv5_o) = scene(true, false);
            let mut pv5_pol = Policy::default();
            let (s, out, _) = step(
                &mut pv5_cruise,
                &mut pv5,
                &mut pv5_pol,
                &mut pv5_o,
                &inp,
                &config,
                vec![(true, Button::AccelCruise), (false, Button::AccelCruise)],
                0,
                false,
                true,
                Number::int(90.),
                1.01,
            );
            assert_eq!((s.value, out), (91., (0., false, 0)));
        }
    }

    #[test]
    fn a_speed_step_outside_the_menu_is_the_installed_one() {
        use openpilot_cereal::car_capnp::car_state;
        let root = tempfile::tempdir().unwrap();
        let mut c = super::super::pedals::tests::cruise();
        c.params = openpilot_params::Params::open(root.path(), "d").unwrap();
        c.params.put("CruiseButtonLongDelay", b"50").unwrap();
        for (stored, steps) in [
            (None, (1, 10)),
            (Some("0"), (1, 10)),
            (Some("-5"), (1, 10)),
            (Some("101"), (1, 10)),
            (Some("5"), (5, 5)),
        ] {
            if let Some(stored) = stored {
                for key in ["CruiseSpeedUnitBasic", "CruiseSpeedUnit"] {
                    c.params.put(key, stored.as_bytes()).unwrap();
                }
            }
            c.s.frame = 0;
            c.update_params(true).unwrap();
            let read = (c.s._cruise_speed_unit_basic, c.s._cruise_speed_unit);
            assert_eq!(read, steps, "{stored:?}");
            // Short press+release of AccelCruise and DecelCruise must not return Error::Numeric.
            c.s.button_long_time = 50;
            for bt in [Button::AccelCruise, Button::DecelCruise] {
                for (t, pressed) in [(1.0, true), (1.01, false)] {
                    let mut msg = capnp::message::Builder::new_default();
                    let mut cs = msg.init_root::<car_state::Builder<'_>>();
                    cs.set_can_valid(true);
                    cs.set_v_ego(20.);
                    cs.reborrow().init_cruise_state().set_available(true);
                    let mut list = cs.reborrow().init_button_events(1);
                    list.reborrow().get(0).set_pressed(pressed);
                    list.reborrow().get(0).set_type(bt);
                    let reader = cs.into_reader();
                    let _ = c.update_buttons(reader, true, Number::int(60.), t).unwrap();
                }
            }
        }
    }
}
