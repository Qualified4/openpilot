use super::{
    CarrotPlanner, DrivingMode, HeldStop, Input, Parameters, PlannerMode, TrafficState, XState,
};
use crate::{
    driving_mode::TrafficSample,
    following::{self, FollowingInput},
    traffic_stop::ModelLeadInput,
    Error,
};
use openpilot_control_policy::math::{maximum, minimum};

/// Frames (20 Hz) a red stop outlives its last red reading (bin9208 03782e4e6).
/// Prevents a single phantom red frame during a slow parking-lot crawl from
/// holding a stop indefinitely without fresh red evidence.
pub(super) const RED_EVIDENCE_FRAMES: u64 = 60;
/// A slow roll this close to the stop line keeps the stop without a fresh red
/// (carrot 00d9cae3b: the model planned "go" 2 m before a red line).
pub(super) const SLOW_ROLL_LINE: f64 = 5.;

impl CarrotPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        cruise_kph: f64,
        mode: PlannerMode,
        parameters: &mut impl Parameters,
        clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
    ) -> Result<f64, Error> {
        self.update_with_signals(input, cruise_kph, mode, parameters, clock, mono_clock, None)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_with_signals(
        &mut self,
        input: &Input<'_>,
        cruise_kph: f64,
        mode: PlannerMode,
        parameters: &mut impl Parameters,
        clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        mut signals: Option<&mut dyn super::SignalSource>,
    ) -> Result<f64, Error> {
        let suspended = match signals.as_deref_mut() {
            Some(source) => source.policy()?,
            None => false,
        };
        self.signal_policy(input, suspended);
        self.signal_lead_present = input.radar.lead_one.status;
        self.parameters_update(parameters)?;
        self.detector.update(&TrafficSample {
            valid: input.mode_checks,
            dt: 0.05,
            ego_speed: input.car.v_ego,
            lead: input.radar.lead_one,
        });
        if self.config.automatic_mode > 0 && !self.disable_auto {
            self.driving_mode = self.detector.mode(self.config.automatic_mode);
        }
        self.lead_response = self.driving_mode.lead_response(following::response_for_gap(
            self.config.response_base,
            &self.config.response_overrides,
            input.personality,
        ));
        self.update_desire(input)?;
        self.events.clear();
        self.soft_hold_active = input.car.soft_hold_active;
        // The guard may have injected E2eStopped on the previous cycle. Retiring its
        // latch must retire that injected state too, before the normal model/lead
        // state machine runs again. Explicit driver holds retain ownership.
        if self.x_state != XState::E2eStopped {
            self.signal_stop_owned = false;
        }
        if crate::signal::start::departed_signal_stop(input.car.v_ego)
            && (self.signal_stop_owned || self.start_guard.holding())
            && self.x_state == XState::E2eStopped
            && self.soft_hold_active == 0
            && self.user_stop_distance < 0.
            && !self.carrot_stay_stop
        {
            self.x_state = XState::E2eCruise;
            self.actual_stop_distance = 0.;
            self.stopping_count = 0;
            self.signal_stop_owned = false;
        }
        self.comfort_brake = 2.4 * self.driving_mode.comfort_brake_factor();
        [self.safe_factor, self.follow_factor] = self.driving_mode.factors();
        let cruise_kph = self.eco_control(input.car.v_ego_cluster * 3.6, cruise_kph);
        let (cruise_kph, atc_active) = self.navigation(
            input,
            input.current_navigation(mono_clock),
            cruise_kph,
            clock,
        );
        self.atc_active = atc_active;
        let mut cruise = cruise_kph * (1. / 3.6);
        if input.car.v_clu_ratio > 0.5 {
            cruise *= input.car.v_clu_ratio;
        }
        self.fake_cruise_distance = 0.;
        let position = *input
            .model
            .position
            .x
            .get(31)
            .ok_or(Error::Contract("missing traffic stop horizon"))?;
        let previous_traffic = self.traffic_state;
        // carrot 00d9cae3b red-light slow-roll hold + bin9208 03782e4e6 60-frame cap:
        // while a red stop rolls to the line below 3 m/s, a green/off frame does
        // not end it as long as red was read within the last 3 s (60 frames) or
        // the car is within 5 m of the stop line.
        let approaching = self.x_state == XState::E2eStop;
        if self.signal_detection_suspended {
            self.traffic_state = TrafficState::Off;
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
        } else {
            self.check_stopping(input, cruise)?;
        }
        let detecting = !self.signal_detection_suspended
            && self.driving_mode != DrivingMode::High
            && self.config.traffic_light_mode != 0;
        if !detecting {
            self.traffic_state = TrafficState::Off;
        }
        // Counted from the model's own reading, before the start guard below
        // can force Red: a guard hold must not keep slow-roll hold alive.
        if self.traffic_state == TrafficState::Red {
            self.frames_since_red = 0;
        } else {
            self.frames_since_red = self.frames_since_red.saturating_add(1);
        }
        let red_recent = self.frames_since_red <= RED_EVIDENCE_FRAMES;
        let near_line = self.stop_distance <= SLOW_ROLL_LINE;
        let stop_hold = approaching && input.car.v_ego < 3. && (red_recent || near_line);
        // Off is not a go: a stop being approached keeps its target through it, at
        // any speed, for as long as the last red reading counts as evidence. Every
        // Off frame used to drop the target although releasing the stop itself
        // needs a steady green (route 000004ed, segment 64: a red light, the model
        // still planned a stop, and the car sped up again).
        let off_hold =
            detecting && approaching && self.traffic_state == TrafficState::Off && red_recent;
        let [stop_raw, stop_rl] =
            self.model_stop(position, input.car.v_ego, (approaching, off_hold))?;
        let mut stop_model = stop_rl;
        let start_read = match signals.as_deref_mut() {
            Some(source) => Some(source.start()?),
            None => None,
        };
        let lead = input.radar.lead_one;
        let lead_follow = super::signal::lead_in_stop_range(lead.status, lead.d_rel, stop_raw);
        let start_hold = self.signal_start(input, start_read.as_ref(), lead_follow);
        if let (Some(source), Some(decision)) = (signals.as_deref_mut(), &self.start_decision) {
            source.record_start(decision, input.car.v_ego, stop_rl)?;
        }
        if input.car.gas_pressed || input.car.brake_pressed {
            self.user_stop_distance = -1.;
        }
        if start_hold {
            self.signal_stop_owned = true;
            self.x_state = XState::E2eStopped;
            self.actual_stop_distance = 0.;
            stop_model = 0.;
            self.stopping_count = self.stopping_count.max(10);
            cruise = 0.;
            self.traffic_state = TrafficState::Red;
        } else {
            self.transition(
                input,
                &mut cruise,
                [stop_raw, stop_rl],
                &mut stop_model,
                (previous_traffic, stop_hold, off_hold),
                clock,
            )?;
        }
        // The slow-roll hold keeps its stop target through off/green frames.
        let target_kept = match self.traffic_state {
            TrafficState::Red => true,
            TrafficState::Off => stop_hold || off_hold,
            TrafficState::Green => stop_hold,
        };
        if !target_kept || !self.stopping() {
            stop_model = 1000.;
        }
        if self.user_stop_distance >= 0. && !start_hold {
            self.signal_stop_owned = false;
            if self.signal_detection_suspended {
                stop_model = 0.;
            }
            self.user_stop_distance = maximum(0., self.user_stop_distance - input.car.v_ego * 0.05);
            self.actual_stop_distance = self.user_stop_distance;
            self.x_state = if self.user_stop_distance > 0. {
                XState::E2eStop
            } else {
                XState::E2eStopped
            };
        }
        self.mode = if start_hold {
            PlannerMode::Acc
        } else if mode == PlannerMode::Acc && self.x_state == XState::E2ePrepare {
            PlannerMode::Blended
        } else {
            mode
        };
        self.actual_stop_distance = maximum(0., self.actual_stop_distance - input.car.v_ego * 0.05);
        if stop_model == 1000. {
            self.actual_stop_distance = 0.;
        } else if self.actual_stop_distance > 0. {
            stop_model = 0.;
        }
        if self.stopping() {
            self.stop_x_rate_limited = Some(stop_raw);
        }
        let stop = maximum(stop_model + self.actual_stop_distance, 0.);
        let lead = if self.stopping() && !input.radar.lead_one.status {
            input.model.leads_v3.first()
        } else {
            None
        };
        let first = |values: &[f64]| values.first().copied().unwrap_or(f64::NAN);
        self.traffic_stop_model_lead_offset = self.matcher.update(&ModelLeadInput {
            stop_active: self.stopping() && stop < 300.,
            allow_confirmation: self.traffic_state == TrafficState::Red && input.car.v_ego > 0.3,
            active_lead: input.radar.lead_one.status,
            stop_distance: stop,
            lead_probability: lead.map_or(f64::NAN, |lead| lead.prob),
            lead_distance: lead.map_or(f64::NAN, |lead| first(&lead.x) - 1.52),
            lead_velocity: lead.map_or(f64::NAN, |lead| first(&lead.v)),
            lead_x_std: lead.map_or(f64::NAN, |lead| first(&lead.x_std)),
            lead_y_std: lead.map_or(f64::NAN, |lead| first(&lead.y_std)),
            lead_v_std: lead.map_or(f64::NAN, |lead| first(&lead.v_std)),
        })?;
        if self.stopping() && stop < 300. {
            let soft = maximum(stop - 1., 0.);
            cruise = minimum(cruise, maximum(0., 2. * self.comfort_brake * soft).sqrt());
        }
        self.cruise_speed = cruise;
        self.stop_distance = stop;
        let prepare_read = match signals.as_deref_mut() {
            Some(source) => Some(source.prepare()?),
            None => None,
        };
        self.signal_prepare(input, prepare_read);
        if let (Some(source), Some(decision)) = (signals, &self.prepare_decision) {
            source.record_prepare(decision)?;
        }
        Ok(cruise_kph)
    }

    /// Filtered distance of the model's path end: [raw, limited on the way down].
    fn model_stop(
        &mut self,
        position: f64,
        speed: f64,
        (approaching, off_hold): (bool, bool),
    ) -> Result<[f64; 2], Error> {
        // Only the stop that is still being approached can be resumed. A red that
        // cannot be that stop starts from its own frames, not from the gap's.
        let held = self.held_stop.take().filter(|_| approaching);
        if off_hold {
            let mut held = held.unwrap_or_else(|| HeldStop {
                filters: (self.stop_filter.clone(), self.stop_filter2.clone()),
                distance: self.x_stop,
                driven: 0.,
            });
            held.driven += speed * 0.05;
            self.held_stop = Some(held);
        } else if let (Some(held), TrafficState::Red) = (held, self.traffic_state) {
            (self.stop_filter, self.stop_filter2) = held.resume(position).unwrap_or_default();
            self.stop_x_rate_limited = None;
        }
        self.stop_filter.push(position);
        self.stop_filter2.push(self.stop_filter.median()?);
        self.x_stop = self.stop_filter2.mean()?;
        let raw = self.x_stop;
        let limited = match self.stop_x_rate_limited {
            None => raw,
            Some(previous) if raw > previous => raw,
            Some(previous) => maximum(previous - (speed * 0.05 + 0.5), raw),
        };
        self.stop_x_rate_limited = Some(limited);
        Ok([raw, limited])
    }

    pub fn following_time(
        &mut self,
        personality: crate::types::Personality,
        speed: f64,
        acceleration: f64,
    ) -> Result<f64, Error> {
        self.following.update(
            FollowingInput {
                personality,
                speed,
                acceleration,
                mode_factor: self.follow_factor,
            },
            &self.config.gaps,
        )
    }

    /// What `following_time` is about to return, without advancing its ramps.
    pub fn next_following_time(
        &self,
        personality: crate::types::Personality,
        speed: f64,
        acceleration: f64,
    ) -> Result<f64, Error> {
        self.following.clone().update(
            FollowingInput {
                personality,
                speed,
                acceleration,
                mode_factor: self.follow_factor,
            },
            &self.config.gaps,
        )
    }

    pub fn stopping(&self) -> bool {
        matches!(self.x_state, XState::E2eStop | XState::E2eStopped)
    }
}
