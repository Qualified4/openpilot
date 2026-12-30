use super::{CruiseCarrot, Number};
use crate::core::Error;
use openpilot_cereal::car_capnp::car_state;

#[derive(Clone, Copy)]
pub(super) enum CancelTimer {
    Bypass,
    Immediate,
    Traffic,
    Braking,
}
impl CancelTimer {
    fn frames(self) -> i64 {
        match self {
            Self::Bypass => -100,
            Self::Immediate => 0,
            Self::Traffic => 300,
            Self::Braking => 500,
        }
    }
}

impl CruiseCarrot {
    pub(super) fn control(
        &mut self,
        enable: i16,
        timer: CancelTimer,
        reason: &str,
        allow_cancel: bool,
        manual: bool,
    ) {
        if enable > 0 && !self.s._cruise_available {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Cruise unavailable"));
            return;
        }
        if enable > 0 && self.s._steering_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Steering angle interlock active"));
            return;
        }
        if enable > 0 && self.s._hold_interlock_active {
            self.s._activate_cruise = 0;
            self.add_log(&format!("{reason} > Brake hold interlock active"));
            return;
        }
        if self.s._cruise_cancel_state && !allow_cancel {
            self.add_log(&format!("{reason} > Cancel state"));
        } else if enable > 0 && self.s._cancel_timer > 0 && timer.frames() >= 0 {
            self.add_log(&format!("{reason} > Canceled"));
        } else {
            if !manual && self.s.auto_cruise_control == 0. && enable != 0 {
                self.s._soft_hold_active = 0;
                return;
            }
            if !manual && self.s.auto_cruise_control_cancel_timer > 0 && enable != 0 {
                self.add_log(&format!("{reason} > timer Canceled"));
                self.s._soft_hold_active = 0;
                return;
            }
            self.s._activate_cruise = enable;
            self.s._cancel_timer = timer.frames();
            self.add_log(reason);
        }
    }
    pub(super) fn prepare_brake_gas(&mut self, cs: car_state::Reader<'_>) -> Result<(), Error> {
        if cs.get_gas_pressed() {
            let start = self.s._gas_pressed_count <= 0;
            let cancel = start && self.s._soft_hold_active > 0 && self.s._cruise_cancel_state;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._gas_pressed_count = (self.s._gas_pressed_count + 1).max(1);
            self.s._gas_pressed_count_last = self.s._gas_pressed_count;
            self.s._gas_pressed_value = if self.s._gas_pressed_count > 1 {
                f64::from(cs.get_gas()).max(self.s._gas_pressed_value)
            } else {
                f64::from(cs.get_gas())
            };
            self.s._gas_tok = false;
            self.s._soft_hold_active = 0;
            if cancel {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (cancel soft hold released)",
                    true,
                    false,
                );
            } else if start && self.s.disengage_on_accelerator {
                self.s._cruise_ready = false;
                self.s.carrot_cruise_active = false;
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas pressed)",
                    false,
                    false,
                );
            }
        } else {
            self.s._gas_tok = 0 < self.s._gas_pressed_count
                && self.s._gas_pressed_count < self.s._gas_tok_timer
                && !self.s.speedcam_gas_tok_consumed;
            self.s._gas_pressed_count = (self.s._gas_pressed_count - 1).min(-1);
            if self.s._gas_pressed_count < -1 {
                self.s._gas_pressed_count_last = 0;
                self.s._gas_tok = false;
            }
        }
        if cs.get_brake_pressed() {
            self.s._cruise_ready = false;
            self.s._paddle_decel_active = false;
            self.s._paddle_resume_kph = 0.;
            self.s._brake_pressed_count = (self.s._brake_pressed_count + 1).max(1);
            if self.s._brake_pressed_count == 1 && self.s.enabled_last {
                self.s._v_cruise_kph_at_brake = self.s.v_cruise_kph;
                self.add_log(&format!("{} Cruise speed at brake", self.s.v_cruise_kph));
            }
            let available = cs.get_cruise_state()?.get_available()
                && self.s.auto_cruise_control != 0.
                && !self.pcm_cruise
                && self.s.auto_cruise_control_cancel_timer == 0
                && (!self.s._cruise_cancel_state || self.s.soft_hold_on_cancel);
            self.s._soft_hold_count = if available
                && cs.get_v_ego() < 0.1
                && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            {
                self.s._soft_hold_count + 1
            } else {
                0
            };
            self.s._soft_hold_active = if available && self.s._soft_hold_count > 60 {
                1
            } else {
                0
            };
        } else {
            self.s._soft_hold_count = 0;
            self.s._brake_pressed_count = (self.s._brake_pressed_count - 1).min(-1);
        }
        Ok(())
    }
    // Run after button handling so the release still sees the down-edge intent.
    // Pedal override can change E2eStopped and longActive before release.
    pub(super) fn track_standstill_tap(
        &mut self,
        cs: car_state::Reader<'_>,
        engaged: bool,
        now: f64,
    ) -> Result<(), Error> {
        let pending = match self.s._gas_pressed_count {
            1 => cs.get_standstill() && self.s.x_state == 5,
            2.. => self.s.standstill_tap_pending,
            _ => false,
        };
        self.s.standstill_tap_pending = pending
            && engaged
            && self.s._cruise_available
            && !self.s._cruise_cancel_state
            && self.s._activate_cruise >= 0
            && !self.s.disengage_on_accelerator
            && !self.s._hold_interlock_active
            && !cs.get_brake_pressed()
            && cs.get_can_valid()
            && !cs.get_can_timeout()
            && cs.get_gear_shifter()? == car_state::GearShifter::Drive
            && now.is_finite()
            && now > 0.
            && !cs
                .get_button_events()?
                .iter()
                .any(|b| matches!(b.get_type(), Ok(car_state::button_event::Type::Cancel)));
        Ok(())
    }

    pub(super) fn update_cruise_state(
        &mut self,
        cs: car_state::Reader<'_>,
        enabled: bool,
        mut speed: Number,
    ) -> Result<Number, Error> {
        let ego = Number::int(self.s.v_ego_kph_set);
        let v = f64::from(cs.get_v_ego());
        if !enabled {
            self.s._paddle_resume_kph = 0.;
        }
        if !enabled {
            if self.s._brake_pressed_count == -1 && self.s._soft_hold_active > 0 {
                self.s._soft_hold_active = 2;
                self.control(
                    1,
                    CancelTimer::Bypass,
                    "Cruise on (soft hold)",
                    self.s.soft_hold_on_cancel,
                    false,
                );
            } else if self.params.get_bool("ActivateCruiseAfterBrake")? {
                self.put("ActivateCruiseAfterBrake", "0".to_owned());
                self.control(1, CancelTimer::Bypass, "Cruise on (brake)", false, false);
            } else if self.s.v_cruise_kph.value < ego.value {
                self.s.v_cruise_kph = ego;
            }
        }
        if !self.s.disengage_on_accelerator
            && self.s._gas_tok
            && ego.value >= self.s.auto_gas_tok_speed
        {
            if !enabled {
                self.control(1, CancelTimer::Bypass, "Cruise on (gas tok)", false, false);
                if ego.value > speed.value {
                    speed = ego;
                }
            } else if !self.s.standstill_tap_pending {
                speed = self.desired(speed)?;
            }
        } else if self.s._gas_pressed_count == -1 {
            if 0. < self.s.d_rel && self.s.d_rel < v * 0.8 {
                if v < 1. {
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (safe speed)",
                        false,
                        false,
                    );
                } else {
                    self.control(
                        -1,
                        CancelTimer::Immediate,
                        "Cruise off (lead car too close)",
                        false,
                        false,
                    );
                }
            } else if ego.value < self.s.auto_gas_cancel_speed {
                self.control(
                    -1,
                    CancelTimer::Immediate,
                    "Cruise off (gas speed)",
                    false,
                    false,
                );
            } else if self.s.x_state == 3 {
                speed = ego.min(speed);
                self.control(
                    -1,
                    CancelTimer::Traffic,
                    "Cruise off (traffic sign)",
                    false,
                    false,
                );
            } else if !cs.get_left_blinker()
                && !cs.get_right_blinker()
                && !self.s.disengage_on_accelerator
                && ego.value >= self.s.auto_gas_tok_speed
                && !enabled
            {
                speed = ego.min(speed);
                self.control(
                    1,
                    if self.s.a_target > 0. {
                        CancelTimer::Bypass
                    } else {
                        CancelTimer::Immediate
                    },
                    "Cruise on (gas pressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count == -1 && self.s._soft_hold_active == 0 {
            if !cs.get_left_blinker() && !cs.get_right_blinker() {
                if ego.value > self.s.auto_gas_tok_speed {
                    speed = ego;
                    self.control(
                        1,
                        if self.s.a_target > 0. {
                            CancelTimer::Bypass
                        } else {
                            CancelTimer::Immediate
                        },
                        "Cruise on (speed)",
                        false,
                        false,
                    );
                } else if cs.get_steering_angle_deg().abs() < 20. {
                    if [3, 5].contains(&self.s.x_state) {
                        if self.s.x_state == 3 {
                            speed = ego;
                        }
                        self.control(
                            1,
                            CancelTimer::Immediate,
                            "Cruise on (traffic sign)",
                            false,
                            false,
                        );
                    } else if 0. < self.s.d_rel && self.s.d_rel < 20. {
                        self.control(
                            1,
                            if ego.value < 1. {
                                CancelTimer::Bypass
                            } else {
                                CancelTimer::Immediate
                            },
                            "Cruise on (lead car)",
                            false,
                            false,
                        );
                    }
                }
            }
        } else if self.s._brake_pressed_count < 0 && self.s._gas_pressed_count < 0 {
            if !enabled {
                if self.s.d_rel > 0. && v > 0.02 {
                    let safe = self.s.d_rel - v.powi(2) / 3. - self.s.v_rel.powi(2) / 3.;
                    if cs.get_steering_angle_deg().abs() <= 70. {
                        if safe < 4. {
                            self.control(1, CancelTimer::Bypass, "Cruise on (fcw)", false, false);
                        } else if self.s.d_rel < self.s.cruise_on_dist {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (fcw dist)",
                                false,
                                false,
                            );
                        } else {
                            self.add_log(&format!(
                                "leadCar d={:.1},v={:.1},{v:.1}, {safe:.1}",
                                self.s.d_rel, self.s.v_rel
                            ));
                        }
                    }
                }
                if !cs.get_left_blinker() && !cs.get_right_blinker() {
                    if self.s.desired_speed < ego.value {
                        self.control(
                            1,
                            CancelTimer::Bypass,
                            "Cruise on (desired speed)",
                            false,
                            false,
                        );
                    }
                    if self.s._cruise_ready {
                        if self.s.x_state == 3 {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (traffic sign)",
                                false,
                                false,
                            );
                        } else if self.s.d_rel > 0. {
                            self.control(
                                1,
                                CancelTimer::Immediate,
                                "Cruise on (lead car)",
                                false,
                                false,
                            );
                        }
                    }
                }
            } else if self.s._paddle_decel_active && self.s._paddle_mode == 2 {
                // PaddleMode 2: hand the paddle stop to the traffic-light
                // stop (xState 3 slowing, 5 stopped) or to a (nearly) stopped
                // lead and keep the driver's set speed; a hand-off at a stop
                // otherwise left the 5 km/h floor, and any moving lead
                // cancelled the stop request.
                if matches!(self.s.x_state, 3 | 5) || (self.s.d_rel > 0. && v + self.s.v_rel < 1.) {
                    self.s._paddle_decel_active = false;
                    if v > 0.5 {
                        // Still rolling: hold the current speed into the
                        // stop; the set speed returns once stopped.
                        self.s._paddle_resume_kph = speed.value;
                        self.s._paddle_resume_cnt = 0;
                        speed = ego;
                    }
                }
            } else if self.s._paddle_decel_active && (self.s.x_state == 3 || self.s.d_rel > 0.) {
                self.s._paddle_decel_active = false;
                speed = ego;
            } else if self.s._paddle_resume_kph > 0. {
                // Give the set speed back once stopped, or when the light has
                // not asked for a stop for 1 s (green before we stopped).
                self.s._paddle_resume_cnt = if matches!(self.s.x_state, 3 | 5) {
                    0
                } else {
                    self.s._paddle_resume_cnt + 1
                };
                if v < 0.1 || self.s._paddle_resume_cnt > 100 {
                    if self.s._paddle_resume_kph > speed.value {
                        speed = Number::int(self.s._paddle_resume_kph);
                    }
                    self.s._paddle_resume_kph = 0.;
                }
            }
        }
        if self.s._gas_pressed_count > self.s._gas_tok_timer {
            if cs.get_a_ego() < -0.5 {
                self.control(
                    -1,
                    CancelTimer::Braking,
                    "Cruise off (gas pressed while braking)",
                    false,
                    false,
                );
            }
            if ego.value > speed.value && self.s.auto_gas_sync_speed != 0 {
                speed = ego;
            }
        }
        if self.s._gas_pressed_count == 1 || v < 0.1 {
            self.s._pause_auto_speed_up = false;
            if self.s._gas_pressed_count == 1 && v < 0.1 {
                self.control(
                    -1,
                    CancelTimer::Bypass,
                    "Cruise off (gasPressed)",
                    false,
                    false,
                );
            }
        } else if self.s._brake_pressed_count > 0 {
            self.s._pause_auto_speed_up = true;
        }
        Ok(self.auto_speed_up(speed))
    }
    pub(super) fn update_cluster_limit(&mut self, v_ego: f64) {
        /// Distance (m) the cluster speed-limit sign (CCNC 0x162) is held after it blanks
        /// at pull-outs/junctions (distance-only: a stop never expires it, joongyu01 5b3e53d77).
        const CLUSTER_SIGN_HOLD_M: f64 = 150.;
        let sign = self.s.cluster_speed_limit_raw_kph;
        if sign > 0. {
            self.s.cluster_limit_kph = sign.round();
            self.s.cluster_limit_hold_m = CLUSTER_SIGN_HOLD_M;
        } else if self.s.cluster_limit_hold_m > 0. {
            // update runs at 100 Hz (DT_CTRL = 0.01 s).
            self.s.cluster_limit_hold_m -= v_ego.max(0.) * 0.01;
            if self.s.cluster_limit_hold_m <= 0. {
                self.s.cluster_limit_hold_m = 0.;
                self.s.cluster_limit_kph = 0.;
            }
        }
    }
    pub(super) fn live_road_limit(&self, car_speed_limit: f64) -> f64 {
        let live = car_speed_limit > 0. || self.s.road_limit_live;
        if live && self.s.n_road_limit_speed > 0. {
            return self.s.n_road_limit_speed;
        }
        self.s.cluster_limit_kph
    }
    pub(super) fn auto_speed_up(&mut self, mut speed: Number) -> Number {
        if !self.s._pause_auto_speed_up && self.s.apply_model_speed != 0. {
            let model = self.s.model_v_kph * self.s.apply_model_speed.abs();
            // joongyu01 bc8ab1bf6: cap with live stock/navi limit, else the held cluster
            // sign (0x162); only when both are unknown fall back to carrot_serv's last value.
            let cap_limit = if self.s.speed_up_limit > 0. {
                self.s.speed_up_limit
            } else {
                self.s.n_road_limit_speed
            };
            // carrot capped with `nRoadLimitSpeed * 1.1` unconditionally; with no
            // road limit (0) a negative ApplyModelSpeed set the cruise speed to 0,
            // i.e. the minimum. Without a limit only the model speed applies.
            let apply = if cap_limit > 0. {
                model.min(cap_limit * 1.1)
            } else if self.s.apply_model_speed < 0. {
                model
            } else {
                0.
            };
            if self.s.apply_model_speed < 0. {
                speed = Number::float(model.min(apply));
            } else if speed.value < apply {
                speed = Number::float(apply);
            }
        }
        let limit = self.s.n_road_limit_speed * self.s.auto_speed_upto_road_speed_limit;
        if limit < 1. {
            return speed;
        }
        if self.s.auto_road_speed_limit_offset > 0 {
            self.s._v_cruise_kph_at_brake = Number::int(
                self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset),
            );
        }
        if !self.s._pause_auto_speed_up
            && self.s.v_lead_kph + 5. > speed.value
            && speed.value < limit
            && self.s.d_rel < 60.
        {
            speed = Number::float((speed.value + 5.).min(limit));
        } else if self.s.auto_road_speed_adjust < 0.
            && self.s.n_road_limit_speed != self.s.n_road_limit_speed_last
        {
            speed = if self.s.auto_road_speed_limit_offset < 0 {
                Number::float(self.s.n_road_limit_speed * self.s.auto_navi_speed_safety_factor)
            } else {
                Number::int(
                    self.s.n_road_limit_speed + f64::from(self.s.auto_road_speed_limit_offset),
                )
            };
        } else if self.s.n_road_limit_speed < self.s.n_road_limit_speed_last
            && self.s.auto_road_speed_adjust > 0.
        {
            let limit = self.s.n_road_limit_speed * self.s.auto_road_speed_adjust
                + speed.value * (1. - self.s.auto_road_speed_adjust);
            self.add_log(&format!("AutoSpeed change {speed} -> {limit:.1}"));
            speed = speed.min(Number::float(limit));
        }
        self.s.road_limit_kph = limit;
        self.s.n_road_limit_speed_last = self.s.n_road_limit_speed;
        speed
    }
    pub(super) fn desired(&self, mut speed: Number) -> Result<Number, Error> {
        if self.s._cruise_button_mode == 3 {
            if let Some(next) = self
                .s
                ._cruise_speed_table
                .iter()
                .find(|&&v| speed.value < v)
            {
                speed = Number::float(*next);
            } else {
                let unit = f64::from(self.s._cruise_speed_unit);
                if unit == 0. {
                    return Err(Error::Numeric);
                }
                speed = Number::float(((speed.value / unit).floor() + 1.) * unit);
            }
        } else if speed.value < 30. {
            speed = Number::int(30.);
        } else {
            if self.s._cruise_speed_unit == 0 {
                return Err(Error::Numeric);
            }
            if self.s._cruise_speed_unit > 0 {
                let mut next = 40;
                while next < 160 {
                    if speed.value < f64::from(next) {
                        speed = Number::int(f64::from(next));
                        break;
                    }
                    next += self.s._cruise_speed_unit;
                }
            }
        }
        Ok(speed)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::{
        assistant_speed::AssistantSpeed, number::Number, state::CruiseState, CruiseCarrot,
    };

    pub(in crate::cruise) fn cruise() -> CruiseCarrot {
        let root = std::env::temp_dir().join(format!("card-cruise-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        CruiseCarrot {
            s: CruiseState::new(0, false, false),
            params: openpilot_params::Params::open(&root, "d").unwrap(),
            hdp_supported: true,
            hdp_requested: false,
            pcm_cruise: false,
            brand: "hyundai".into(),
            fingerprint: String::new(),
            openpilot_longitudinal: true,
            assistant_speed: AssistantSpeed::new(0.),
            assistant_speed_valid: false,
            long_active: false,
            writes: Vec::new(),
            prints: Vec::new(),
        }
    }

    #[test]
    fn only_a_tap_started_at_an_e2e_stop_preserves_set_speed() {
        use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
        use openpilot_messaging::state::State;

        for (stopped, plan, expected) in [(true, 5, 70.), (true, 2, 80.), (false, 5, 80.)] {
            let mut c = cruise();
            c.s.frame = 1;
            c.s.cruise_state_available_last = true;
            c.s.v_cruise_kph = Number::int(70.);
            c.s._cruise_speed_unit = 10;
            c.s.auto_gas_tok_speed = 0.;
            let mut sm = State::new(&crate::core::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
            for (i, gas) in [true, true, false, true, false].into_iter().enumerate() {
                let now = 10. + i as f64 * 0.01;
                let mut control = capnp::message::Builder::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                let mut cc = event.init_car_control();
                cc.set_enabled(true);
                cc.set_long_active(!gas);
                sm.update(now, &[capnp::serialize::write_message_to_words(&control)])
                    .unwrap();
                c.s.x_state = if i == 0 { plan } else { 2 };
                cs.set_standstill(i == 0 && stopped);
                cs.set_gas_pressed(gas);
                c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                    .unwrap();
                if !gas {
                    assert_eq!(
                        c.s.v_cruise_kph.value,
                        if i == 2 { expected } else { expected + 10. }
                    );
                    assert!(!c.s.standstill_tap_pending);
                }
            }
        }
    }

    #[test]
    fn interrupted_standstill_tap_cannot_rearm_while_pressed() {
        use openpilot_cereal::car_capnp::car_state;

        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_standstill(true);
        cs.set_gas_pressed(true);
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        for interruption in ["cancel", "brake", "disabled", "timeout"] {
            let mut c = cruise();
            c.s.x_state = 5;
            c.s._cruise_available = true;
            for frame in 1..=3 {
                c.s._gas_pressed_count = frame;
                c.s._cruise_cancel_state = frame == 2 && interruption == "cancel";
                cs.set_brake_pressed(frame == 2 && interruption == "brake");
                cs.set_can_timeout(frame == 2 && interruption == "timeout");
                let enabled = frame != 2 || interruption != "disabled";
                c.track_standstill_tap(cs.reborrow_as_reader(), enabled, 10.)
                    .unwrap();
                assert_eq!(c.s.standstill_tap_pending, frame == 1, "{interruption}");
            }
        }
    }

    #[test]
    fn gap_release_cycles_op_personality_with_stale_camera_gap() {
        use crate::core::StateTail;
        use openpilot_cereal::car_capnp::car_state;
        use openpilot_messaging::state::{Options, State};

        let mut c = cruise();
        c.params.put("LongitudinalPersonalityMax", b"4").unwrap();
        c.params.put("CruiseGapLevels", b"4").unwrap();
        c.params.put("LongitudinalPersonality", b"1").unwrap();
        let sm = State::new(
            &[
                "carControl",
                "carrotMan",
                "longitudinalPlan",
                "radarState",
                "drivingModelData",
            ],
            Options::default(),
        )
        .unwrap();
        let mut msg = capnp::message::Builder::new_default();
        let mut cs = msg.init_root::<car_state::Builder>();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.reborrow().init_cruise_state().set_available(true);
        let mut now = 1.;
        for (op_long, pcm_gap, expected) in [
            (true, 2, b"0"),
            (true, 1, b"3"),
            (true, 4, b"2"),
            (true, 3, b"1"),
            (true, 2, b"0"),
            (false, 3, b"2"),
            (false, 9, b"3"),
        ] {
            c.openpilot_longitudinal = op_long;
            cs.set_pcm_cruise_gap(pcm_gap);
            for pressed in [true, false] {
                let mut event = cs.reborrow().init_button_events(1).get(0);
                event.set_type(car_state::button_event::Type::GapAdjustCruise);
                event.set_pressed(pressed);
                now += 0.01;
                StateTail::update(&mut c, cs.reborrow(), &sm, true, now).unwrap();
                let writes = c.take_param_writes();
                if pressed {
                    assert!(writes.is_empty());
                } else {
                    assert_eq!(
                        writes,
                        vec![(String::from("LongitudinalPersonality"), expected.to_vec())]
                    );
                    c.params.put(&writes[0].0, &writes[0].1).unwrap();
                }
            }
        }
    }

    #[test]
    fn a_negative_model_speed_without_a_road_limit_follows_the_model() {
        let mut c = cruise();
        c.s.apply_model_speed = -1.;
        c.s.model_v_kph = 72.;
        c.s.n_road_limit_speed = 0.;
        // carrot computed min(model, 0) here: the set speed collapsed to 0.
        assert_eq!(c.auto_speed_up(Number::float(100.)).value, 72.);
        c.s.n_road_limit_speed = 50.;
        assert!((c.auto_speed_up(Number::float(100.)).value - 55.).abs() < 1e-9);
        // A positive ratio still never raises the speed without a road limit.
        c.s.apply_model_speed = 1.;
        c.s.n_road_limit_speed = 0.;
        assert_eq!(c.auto_speed_up(Number::float(40.)).value, 40.);
    }

    #[test]
    fn cluster_sign_is_held_150m_distance_only_and_caps_model_speed_up() {
        let mut c = cruise();
        c.s.cluster_speed_limit_raw_kph = 50.;
        c.update_cluster_limit(10.);
        assert_eq!(c.s.cluster_limit_kph, 50.);

        // Blanks while stopped: 1000 ticks never expire it.
        c.s.cluster_speed_limit_raw_kph = 0.;
        for _ in 0..1000 {
            c.update_cluster_limit(0.);
        }
        assert_eq!(c.s.cluster_limit_kph, 50.);

        // 149 m at 10 m/s (100 Hz) still held; past 150 m expires.
        for _ in 0..1490 {
            c.update_cluster_limit(10.);
        }
        assert_eq!(c.s.cluster_limit_kph, 50.);
        for _ in 0..20 {
            c.update_cluster_limit(10.);
        }
        assert_eq!(c.s.cluster_limit_kph, 0.);

        // New sign replaces immediately.
        c.s.cluster_speed_limit_raw_kph = 40.;
        c.update_cluster_limit(10.);
        assert_eq!(c.s.cluster_limit_kph, 40.);

        // bc8ab1bf6 cases: stale carrot_serv vs cluster sign vs live limit.
        for (road, sign, live, car_limit, expected) in [
            (30., 50., false, 0., 55.),
            (60., 30., false, 0., 33.),
            (60., 0., false, 0., 66.),
            (40., 60., true, 0., 44.),
            (40., 60., false, 40., 44.),
        ] {
            c.s.apply_model_speed = 1.1;
            c.s.model_v_kph = 100.;
            c.s.n_road_limit_speed = road;
            c.s.road_limit_live = live;
            c.s.cluster_limit_kph = sign;
            c.s.speed_up_limit = c.live_road_limit(car_limit);
            assert!(
                (c.auto_speed_up(Number::float(20.)).value - expected).abs() < 1e-9,
                "road={road} sign={sign} live={live} car={car_limit}"
            );
        }
    }
}
