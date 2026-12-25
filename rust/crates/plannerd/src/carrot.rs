use crate::{
    car_state::CarState,
    driving_mode::{DrivingMode, DrivingModeDetector},
    following::{FollowingTime, GapParameters},
    lane_change_gap::{Plan, Tracker},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    traffic_stop::TrafficStopModelLeadMatcher,
    types::{Personality, PlannerMode},
    window::Window,
    Error,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::{Deserialize, Serialize};

mod config;
mod desire;
mod navigation;
mod signal;
mod traffic;
mod update;
pub use config::Config;
pub use signal::{PrepareRead, SignalSource, Signals, StartRead};

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub enum XState {
    Lead,
    Cruise,
    E2eCruise,
    E2eStop,
    E2ePrepare,
    E2eStopped,
    E2eStopPrepare,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TrafficState {
    Off,
    Red,
    Green,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(rename_all = "camelCase", default, deny_unknown_fields)]
pub struct Navigation {
    pub atc_type: String,
    pub traffic_state: i32,
    pub active_carrot: i32,
    pub x_dist_to_turn: f64,
    pub desired_speed: f64,
    /// `desired_speed` comes from the vision curve.
    pub vision_curve: bool,
    /// Number of the speed bump crossing that set `desired_speed`, once the front wheels are over.
    pub bump_released: Option<u32>,
}

/// carrot-man `decelReason`.
pub fn bump_released(reason: &str) -> Option<u32> {
    reason.strip_prefix("bump_front_over:")?.parse().ok()
}

/// The stop point as of the last red frame, while Off frames are bridged.
#[derive(Debug)]
struct HeldStop {
    filters: (Window<3>, Window<15>),
    distance: f64,
    driven: f64,
}

impl HeldStop {
    /// How much farther than the filtered stop one red frame can read the same
    /// stop: 8.5 m at the 95th percentile, 60-90 m ahead, over 21 logged approaches.
    const READING_SCATTER: f64 = 10.;

    /// The filters moved closer by the distance driven, unless a red reading of
    /// `position` is too far ahead of that point to be the same stop.
    fn resume(mut self, position: f64) -> Option<(Window<3>, Window<15>)> {
        if position > self.distance - self.driven + Self::READING_SCATTER {
            return None;
        }
        self.filters.0.shift(-self.driven);
        self.filters.1.shift(-self.driven);
        Some(self.filters)
    }
}

pub struct Input<'a> {
    pub car: &'a CarState,
    pub model: &'a Model,
    pub radar: &'a Radar,
    pub personality: Personality,
    pub navigation: Option<&'a Navigation>,
    pub navigation_receive_time: Option<f64>,
    pub mode_checks: bool,
    pub lane_valid: bool,
    pub model_ns: u64,
    pub radar_ns: u64,
    pub pose_ns: u64,
    pub pose_valid: bool,
    pub yaw_rate: f64,
}

#[derive(Debug)]
pub struct CarrotPlanner {
    pub config: Config,
    pub frame: u64,
    params_count: u32,
    pub driving_mode: DrivingMode,
    driving_mode_last: DrivingMode,
    disable_auto: bool,
    detector: DrivingModeDetector,
    pub safe_factor: f64,
    pub follow_factor: f64,
    pub lead_response: i32,
    pub following: FollowingTime,
    pub traffic_state: TrafficState,
    pub x_state: XState,
    stop_filter: Window<3>,
    stop_filter2: Window<15>,
    held_stop: Option<HeldStop>,
    velocity_filter: Window<10>,
    pub fake_cruise_distance: f64,
    pub x_stop: f64,
    pub actual_stop_distance: f64,
    stopping_count: u32,
    traffic_starting_count: u32,
    pub user_stop_distance: f64,
    start_sign_count: u64,
    stop_sign_count: u64,
    /// Camera frames (20 Hz) since the model last read a red stop (`u64::MAX`: none yet).
    frames_since_red: u64,
    pub comfort_brake: f64,
    pub soft_hold_active: i32,
    pub lane_change_active: bool,
    pub lane_change_gap: Plan,
    lane_change_tracker: Tracker,
    lane_change_model_ns: u64,
    pub desire_state: f64,
    pub desire_state_count: u64,
    traffic_state_carrot: i32,
    carrot_stay_stop: bool,
    pub eco_target_speed: f64,
    pub active_carrot: i32,
    pub distance_to_turn: f64,
    pub atc_type: String,
    pub atc_active: bool,
    /// The vision curve sets the cruise target.
    pub vision_curve: bool,
    stop_x_rate_limited: Option<f64>,
    matcher: TrafficStopModelLeadMatcher,
    pub traffic_stop_model_lead_offset: f64,
    last_event_time: f64,
    pub events: Vec<EventName>,
    pub cruise_speed: f64,
    pub stop_distance: f64,
    pub mode: PlannerMode,
    pub signal_detection_suspended: bool,
    pub signal_observation_color: u8,
    pub signal_green_active: bool,
    pub signal_lead_present: bool,
    pub start_decision: Option<crate::signal::start::Decision>,
    pub prepare_decision: Option<crate::signal::prepare::Decision>,
    pub prepare_control_active: bool,
    start_guard: crate::signal::start::Guard,
    signal_stop_owned: bool,
    stop_prepare: crate::signal::prepare::Prepare,
}

impl CarrotPlanner {
    pub fn new(parameters: &mut impl Parameters) -> Result<Self, Error> {
        let driving_mode = DrivingMode::from_setting(parameters.integer("MyDrivingMode")?);
        let config = Config {
            automatic_mode: parameters.integer("MyDrivingModeAuto")?,
            ..Config::default()
        };
        Ok(Self {
            config,
            frame: 0,
            params_count: 0,
            driving_mode,
            driving_mode_last: driving_mode,
            disable_auto: false,
            detector: DrivingModeDetector::default(),
            safe_factor: 1.,
            follow_factor: 1.,
            lead_response: 0,
            following: FollowingTime::default(),
            traffic_state: TrafficState::Off,
            x_state: XState::Cruise,
            stop_filter: Window::default(),
            stop_filter2: Window::default(),
            held_stop: None,
            velocity_filter: Window::default(),
            fake_cruise_distance: 0.,
            x_stop: 0.,
            actual_stop_distance: 0.,
            stopping_count: 0,
            traffic_starting_count: 0,
            user_stop_distance: -1.,
            start_sign_count: 0,
            stop_sign_count: 0,
            frames_since_red: u64::MAX,
            comfort_brake: 2.4,
            soft_hold_active: 0,
            lane_change_active: false,
            lane_change_gap: Plan::default(),
            lane_change_tracker: Tracker::default(),
            lane_change_model_ns: 0,
            desire_state: 0.,
            desire_state_count: 0,
            traffic_state_carrot: 0,
            carrot_stay_stop: false,
            eco_target_speed: 0.,
            active_carrot: 0,
            distance_to_turn: 0.,
            atc_type: String::new(),
            atc_active: false,
            vision_curve: false,
            stop_x_rate_limited: None,
            matcher: TrafficStopModelLeadMatcher::default(),
            traffic_stop_model_lead_offset: 0.,
            last_event_time: 0.,
            events: Vec::new(),
            cruise_speed: 0.,
            stop_distance: 0.,
            mode: PlannerMode::Acc,
            signal_detection_suspended: false,
            signal_observation_color: 0,
            signal_green_active: false,
            signal_lead_present: false,
            start_decision: None,
            prepare_decision: None,
            prepare_control_active: false,
            start_guard: crate::signal::start::Guard::default(),
            signal_stop_owned: false,
            stop_prepare: crate::signal::prepare::Prepare::default(),
        })
    }

    /// `teslaTrafficStopTakeover` / `teslaTrafficStopWarning`, added every
    /// cycle as carrot's `events.add` does.
    pub fn add_tesla_event(&mut self, takeover: bool, _clock: &mut impl FnMut() -> f64) {
        let event = if takeover {
            EventName::TeslaTrafficStopTakeover
        } else {
            EventName::TeslaTrafficStopWarning
        };
        if !self.events.contains(&event) {
            self.insert_event(event);
        }
    }

    fn add_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        let now = clock();
        if now - self.last_event_time > 5. {
            self.insert_event(event);
            self.last_event_time = now;
        }
    }

    fn insert_event(&mut self, event: EventName) {
        let index = self
            .events
            .partition_point(|value| u16::from(*value) <= u16::from(event));
        self.events.insert(index, event);
    }
    fn add_signal_event(&mut self, event: EventName, clock: &mut impl FnMut() -> f64) {
        if !self.signal_lead_present {
            self.add_event(event, clock);
        }
    }
    fn insert_signal_event(&mut self, event: EventName) {
        if !self.signal_lead_present {
            self.insert_event(event);
        }
    }
}

impl<'a> Input<'a> {
    pub fn current_navigation(&self, clock: &mut impl FnMut() -> f64) -> Option<&'a Navigation> {
        let navigation = self.navigation?;
        if let Some(received) = self.navigation_receive_time {
            let age = clock() - received;
            if !(0. ..=1.).contains(&age) {
                return None;
            }
        }
        (0. < navigation.desired_speed && navigation.desired_speed <= 250.).then_some(navigation)
    }
}

#[cfg(test)]
mod signal_refresh_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }
    #[test]
    fn lead_mutes_only_signal_notices_without_consuming_cooldown() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.signal_lead_present = true;
        let mut calls = 0;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || {
            calls += 1;
            10.
        });
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.is_empty());
        assert_eq!(calls, 0);
        planner.signal_lead_present = false;
        planner.add_signal_event(EventName::TrafficSignGreen, &mut || 10.);
        planner.insert_signal_event(EventName::AudioRefuse);
        assert!(planner.events.contains(&EventName::TrafficSignGreen));
        assert!(planner.events.contains(&EventName::AudioRefuse));
    }
    #[test]
    fn lead_handover_requires_positive_finite_range_and_strict_stop_boundary() {
        for (present, distance, stop, expected) in [
            (true, 11.999, 10., true),
            (true, 12., 10., false),
            (true, 0., 10., false),
            (true, -1., 10., false),
            (false, 5., 10., false),
            (true, f64::NAN, 10., false),
            (true, 5., f64::INFINITY, false),
            (true, f64::INFINITY, 10., false),
        ] {
            assert_eq!(
                super::signal::lead_in_stop_range(present, distance, stop),
                expected
            );
        }
    }
    #[test]
    fn following_lead_temporarily_removes_veto_without_erasing_red_memory() {
        use crate::signal::transport::Context;
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        planner.x_state = XState::E2eStopped;
        let car = CarState::default();
        let model = Model::default();
        let radar = Radar::default();
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        for i in 0..=4 {
            let t = f64::from(i) * 0.2;
            let read = StartRead {
                context: Context {
                    now: t,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":i,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"red"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), false);
        }
        assert!(planner.start_decision.as_ref().unwrap().hold);
        for (t, following) in [(1., true), (1.2, true), (1.4, false)] {
            let read = StartRead {
                context: Context {
                    now: t,
                    enabled: true,
                    valid: true,
                    drive: true,
                },
                observation: Some(
                    serde_json::json!({"timestamp":t,"frame_id":t*1000.,"session":"camera","tracks":[{"box":[640,250,680,270],"raw":"unknown"}]}),
                ),
            };
            planner.signal_start(&input, Some(&read), following);
            let decision = planner.start_decision.as_ref().unwrap();
            assert_eq!(decision.hold, !following);
            assert!(!decision.released && !decision.green_confirmed);
            assert_eq!(planner.start_guard.snapshot()["hold"], true);
            if following {
                assert!(!decision.warn);
                assert_eq!(planner.start_guard.snapshot()["warned"], false);
            }
        }
    }
}

#[cfg(test)]
mod stop_release_tests {
    use super::*;
    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }
    #[test]
    fn only_a_binding_vision_curve_marks_the_cruise_target_as_a_curve() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let (car, model, radar) = (CarState::default(), Model::default(), Radar::default());
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        let mut limited = |navigation: Option<(f64, bool)>| {
            let navigation = navigation.map(|(desired_speed, vision_curve)| Navigation {
                atc_type: String::new(),
                traffic_state: 0,
                active_carrot: 0,
                x_dist_to_turn: 0.,
                desired_speed,
                vision_curve,
                bump_released: None,
            });
            let (cruise, _) = planner.navigation(&input, navigation.as_ref(), 100., &mut || 100.);
            (cruise, planner.vision_curve)
        };
        assert_eq!(limited(Some((80., true))), (80., true));
        assert_eq!(limited(Some((80., false))), (80., false));
        assert_eq!(limited(Some((120., true))), (100., false));
        assert_eq!(limited(Some((80., true))), (80., true));
        assert_eq!(limited(None), (100., false));
    }

    fn curve_observation(
        car: &CarState,
        x: f64,
        y: f64,
        end_speed: f64,
        lead: Option<f64>,
        suspended: bool,
    ) -> Result<(TrafficState, XState), Error> {
        use crate::signal::{prepare::Geometry, priority::Candidate, transport::Context};
        struct NoGeometry;
        impl Geometry for NoGeometry {
            fn range(&mut self, _: [f64; 4], _: bool) -> Option<[f64; 2]> {
                None
            }
            fn alignment(&mut self, _: &Candidate) -> Option<[f64; 2]> {
                None
            }
            fn night(&self) -> bool {
                false
            }
        }
        let mut model = Model::default();
        model.position.x = vec![x; 33];
        model.position.y = vec![y; 33];
        model.velocity.x = vec![car.v_ego, end_speed - 1.];
        let mut radar = Radar::default();
        if let Some(distance) = lead {
            radar.lead_one.status = true;
            radar.lead_one.d_rel = distance;
        }
        let input = Input {
            car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        let context = Context {
            now: 100.,
            enabled: false,
            valid: false,
            drive: true,
        };
        let mut signals = Signals {
            suspended,
            start: context.clone(),
            prepare: context,
            start_observation: None,
            prepare_observation: None,
            prepare_actuate: false,
            turning: false,
            geometry: &mut NoGeometry,
        };
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        planner.x_state = XState::E2eCruise;
        // Fill the 10-frame average with a different last sample, to distinguish
        // the filtered threshold from the instantaneous end speed.
        for _ in 0..8 {
            planner.velocity_filter.push(end_speed);
        }
        planner.velocity_filter.push(end_speed + 1.);
        planner.update_with_signals(
            &input,
            70.,
            PlannerMode::Blended,
            &mut Settings,
            &mut || 100.,
            &mut || 100.,
            Some(&mut signals),
        )?;
        Ok((planner.traffic_state, planner.x_state))
    }

    #[test]
    fn wider_curve_needs_a_stop_below_three_and_strict_lateral_bounds() -> Result<(), Error> {
        let car = CarState {
            v_ego: 17.8,
            ..Default::default()
        };
        for side in [-1., 1.] {
            for (offset, speed, stops) in [
                (0., 6., true),
                (4.999, 6., true),
                (5., 6., false),
                (5., 1., true),
                (12., 1., true),
                (12., 2.99, true),
                (12., 3., false),
                (12., 6., false),
                (14.999, 1., true),
                (15., 1., false),
                (20., 1., false),
            ] {
                let y = side * offset;
                let (traffic, state) = curve_observation(&car, 100., y, speed, None, false)?;
                assert_eq!(traffic == TrafficState::Red, stops, "{y} {speed}");
                assert_eq!(state == XState::E2eStop, stops, "{y} {speed}");
            }
            // The same 12 m offset is exactly 15% at 80 m.
            assert_eq!(
                curve_observation(&car, 80., side * 12., 1., None, false)?.0,
                TrafficState::Off
            );
        }
        Ok(())
    }

    #[test]
    fn curve_entry_keeps_speed_distance_steering_and_lead_guards() -> Result<(), Error> {
        use TrafficState::{Off, Red};
        use XState::{E2eCruise, E2eStop, Lead};
        let mut car = CarState::default();
        for (kph, x, expected) in [
            (0.99, 100., Off),
            (1., 100., Red),
            (59., 119.99, Red),
            (59., 120., Off),
            (80., 149.99, Red),
            (80., 150., Off),
            (81.99, 100., Red),
            (82., 100., Off),
        ] {
            car.v_ego = kph / 3.6;
            assert_eq!(
                curve_observation(&car, x, 12., 1., None, false)?.0,
                expected,
                "{kph} {x}"
            );
        }
        car.v_ego = 17.8;
        for (angle, expected) in [
            (-50., E2eCruise),
            (-49.99, E2eStop),
            (49.99, E2eStop),
            (50., E2eCruise),
        ] {
            car.steering_angle_deg = angle;
            assert_eq!(
                curve_observation(&car, 100., 12., 1., None, false)?,
                (Red, expected)
            );
        }
        car.steering_angle_deg = 0.;
        for (lead, suspended, expected) in [
            (None, false, (Red, E2eStop)),
            (None, true, (Off, E2eCruise)),
            (Some(103.), false, (Off, Lead)),
            (Some(103.01), false, (Red, Lead)),
        ] {
            assert_eq!(
                curve_observation(&car, 100., 12., 1., lead, suspended)?,
                expected
            );
        }
        car.a_ego = -1.01;
        assert_eq!(
            curve_observation(&car, 100., 12., 1., None, false)?,
            (Off, E2eCruise)
        );
        Ok(())
    }

    /// One stop approached at 14 m/s through `frames` of (path end x, path end
    /// y, end speed). Returns (traffic state, state, stop distance) per frame.
    fn approach(
        settings: &mut impl Parameters,
        frames: &[(f64, f64, f64)],
    ) -> Result<Vec<(TrafficState, XState, f64)>, Error> {
        approach_with_lead(settings, frames, None)
    }

    /// `approach` with a lead 15 m ahead on one frame.
    fn approach_with_lead(
        settings: &mut impl Parameters,
        frames: &[(f64, f64, f64)],
        lead_frame: Option<usize>,
    ) -> Result<Vec<(TrafficState, XState, f64)>, Error> {
        let car = CarState {
            v_ego: 14.,
            ..Default::default()
        };
        let mut radar = Radar::default();
        radar.lead_one.d_rel = 15.;
        let mut planner = CarrotPlanner::new(settings)?;
        let mut t = 100.;
        frames
            .iter()
            .enumerate()
            .map(|(i, &(x, y, end))| {
                t += 0.05;
                radar.lead_one.status = lead_frame == Some(i);
                let mut model = Model::default();
                model.position.x = vec![x; 33];
                model.position.y = vec![y; 33];
                model.velocity.x = vec![14., end];
                let input = Input {
                    car: &car,
                    model: &model,
                    radar: &radar,
                    personality: Personality::Standard,
                    navigation: None,
                    navigation_receive_time: None,
                    mode_checks: false,
                    lane_valid: false,
                    model_ns: 0,
                    radar_ns: 0,
                    pose_ns: 0,
                    pose_valid: false,
                    yaw_rate: 0.,
                };
                planner.update(
                    &input,
                    70.,
                    PlannerMode::Acc,
                    settings,
                    &mut || t,
                    &mut || t,
                )?;
                Ok((
                    planner.traffic_state,
                    planner.x_state,
                    planner.stop_distance,
                ))
            })
            .collect()
    }

    #[test]
    fn a_stop_keeps_its_target_through_frames_that_read_neither_red_nor_go() -> Result<(), Error> {
        // Route 000004ed segment 64: the model kept planning a stop, but on the
        // curved approach the path end moved past the lateral bound for 18 frames.
        let mut frames = vec![(80., 4., 3.5); 20];
        frames.extend([(95., 6., 3.5); 18]);
        frames.extend([(66., 4., 3.5); 5]);
        let seen = approach(&mut Settings, &frames)?;
        let before = seen[19].2;
        assert_eq!(
            (seen[19].0, seen[19].1),
            (TrafficState::Red, XState::E2eStop)
        );
        for (i, &(traffic, state, stop)) in seen[20..38].iter().enumerate() {
            assert_eq!(
                (traffic, state),
                (TrafficState::Off, XState::E2eStop),
                "{i}"
            );
            // The line comes closer by what the car drove; the farther path is ignored.
            #[allow(clippy::cast_precision_loss)]
            let expected = before - 0.7 * (i + 1) as f64;
            assert!((stop - expected).abs() < 1e-6, "{i} {stop} {expected}");
        }
        // The gap's 95 m paths must not have entered the distance red resumes with.
        assert_eq!(seen[38].0, TrafficState::Red);
        // Model distances are scaled by about 0.85 at this speed, so the resumed
        // stop may differ from the driven distance by that much of 12.6 m.
        for &(_, _, stop) in &seen[38..] {
            assert!((stop - seen[37].2).abs() < 2.5, "{stop} {}", seen[37].2);
        }
        Ok(())
    }

    #[test]
    fn a_red_that_cannot_be_the_held_stop_starts_from_its_own_distance() -> Result<(), Error> {
        // (path end at the held stop, Off frames at 14 m/s, path end of the next red)
        for (held, gap, next) in [
            (15., 35, 50.), // the held line is already behind the car
            (30., 50, 28.), // so is this one, though the red is not farther than it was
            (45., 57, 50.), // about to be reached
            (30., 20, 60.), // still ahead, but the red is much farther
        ] {
            let mut frames = vec![(held, 0., 3.5); 20];
            frames.extend(vec![(95., 6., 3.5); gap]);
            frames.extend([(next, 0., 3.5); 16]);
            let seen = approach(&mut Settings, &frames)?;
            assert!(seen[20 + gap - 1].2 < held, "{held}");
            for (i, &(traffic, state, stop)) in seen[20 + gap..].iter().enumerate() {
                assert_eq!((traffic, state), (TrafficState::Red, XState::E2eStop));
                assert!((0.8 * next..next).contains(&stop), "{held} {i} {stop}");
            }
        }
        Ok(())
    }

    #[test]
    fn one_far_reading_of_the_held_stop_does_not_push_it_back() -> Result<(), Error> {
        // Route 00000479 segment 18: one Off frame, then a red 8 m farther.
        let mut frames = vec![(80., 0., 3.5); 20];
        frames.extend([(95., 6., 3.5), (88., 0., 3.5)]);
        let seen = approach(&mut Settings, &frames)?;
        assert_eq!(
            (seen[20].0, seen[21].0),
            (TrafficState::Off, TrafficState::Red)
        );
        assert!(seen[21].2 < seen[20].2 + 0.5, "{:?}", &seen[19..]);
        Ok(())
    }

    #[test]
    fn a_stop_that_was_left_does_not_shape_the_next_one() -> Result<(), Error> {
        // The lead ends the held stop; the next frame reads a red 80 m ahead.
        let mut frames = vec![(25., 0., 3.5); 20];
        frames.extend([(95., 6., 3.5); 11]);
        frames.extend([(80., 0., 3.5); 5]);
        let seen = approach_with_lead(&mut Settings, &frames, Some(30))?;
        assert!(seen[29].2 < 25.);
        assert_eq!(seen[30].1, XState::Lead);
        assert_eq!(
            (seen[31].0, seen[31].1),
            (TrafficState::Red, XState::E2eStop)
        );
        for &(_, _, stop) in &seen[31..] {
            assert!(stop > 60., "{stop}");
        }
        Ok(())
    }

    #[test]
    fn a_held_target_ends_with_go_with_old_red_evidence_and_with_detection_off() -> Result<(), Error>
    {
        let red = [(80., 0., 0.); 20];
        // The model reads go: the end speed average passes 5 m/s, then five frames.
        let mut frames = red.to_vec();
        frames.extend([(140., 0., 14.); 30]);
        let seen = approach(&mut Settings, &frames)?;
        let green = seen
            .iter()
            .position(|s| s.0 == TrafficState::Green)
            .unwrap();
        assert!(seen[green - 1].2 < 80.);
        assert_eq!(seen[green].2, 1000.);
        // Released on the 20th go frame; green itself is the fifth.
        assert_eq!(seen[green + 14].1, XState::E2eStop);
        assert_eq!(seen[green + 15].1, XState::E2eCruise);

        // Neither red nor go: the last red frame is evidence for 60 frames.
        let mut frames = vec![(119., 0., 0.); 20];
        frames.extend([(140., 6., 4.); 70]);
        let seen = approach(&mut Settings, &frames)?;
        assert_eq!(seen[19].0, TrafficState::Red);
        assert!(seen[19 + 60].2 < 1000.);
        assert_eq!(seen[19 + 61].2, 1000.);

        struct DetectionOff;
        impl Parameters for DetectionOff {
            fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
                Ok(match key {
                    "MyDrivingMode" => 3,
                    _ => 0,
                })
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
        }
        // The setting is first read on the 10th frame, with the stop under way.
        let seen = approach(&mut DetectionOff, &red)?;
        assert_eq!(seen[8].0, TrafficState::Red);
        for &(traffic, state, stop) in &seen[9..] {
            assert_eq!(
                (traffic, state, stop),
                (TrafficState::Off, XState::E2eStop, 1000.)
            );
        }
        Ok(())
    }

    #[test]
    fn a_brief_green_does_not_release_a_stop_being_approached() {
        let mut planner = CarrotPlanner::new(&mut Settings).unwrap();
        let car = CarState {
            v_ego: 11.,
            ..CarState::default()
        };
        let (model, radar) = (Model::default(), Radar::default());
        let input = Input {
            car: &car,
            model: &model,
            radar: &radar,
            personality: Personality::Standard,
            navigation: None,
            navigation_receive_time: None,
            mode_checks: false,
            lane_valid: false,
            model_ns: 0,
            radar_ns: 0,
            pose_ns: 0,
            pose_valid: false,
            yaw_rate: 0.,
        };
        // carrot 00d9cae3b: rolling to a red line below 3 m/s, even a steady
        // green does not release the stop.
        for (count, hold, released) in [
            (5, false, false),
            (19, false, false),
            (20, false, true),
            (40, true, false),
        ] {
            planner.x_state = XState::E2eStop;
            planner.traffic_state = TrafficState::Green;
            planner.start_sign_count = count;
            let (mut cruise, mut stop_model) = (20., 50.);
            planner
                .transition(
                    &input,
                    &mut cruise,
                    [50., 50.],
                    &mut stop_model,
                    (TrafficState::Red, hold, false),
                    &mut || 100.,
                )
                .unwrap();
            assert_eq!(planner.x_state == XState::E2eCruise, released, "{count}");
        }
    }

    #[test]
    fn a_stop_without_fresh_red_is_released_and_a_crawl_can_go_on_green() -> Result<(), Error> {
        // bin9208 03782e4e6: a slow parking-lot crawl read red briefly, then
        // neither red nor green for >3 s, then green below 3 m/s.
        let speed = 2.;
        let car = CarState {
            v_ego: speed,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![40.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![speed, 0.];
        let mut crawl = red.clone();
        crawl.position.x.fill(140.);
        crawl.velocity.x[1] = 3.5;
        let mut go = crawl.clone();
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut t = 100.;
        let mut step = |p: &mut CarrotPlanner, model: &Model| -> Result<(), Error> {
            t += 0.05;
            let now = t;
            let input = Input {
                car: &car,
                model,
                radar: &radar,
                personality: Personality::Standard,
                navigation: None,
                navigation_receive_time: None,
                mode_checks: false,
                lane_valid: false,
                model_ns: 0,
                radar_ns: 0,
                pose_ns: 0,
                pose_valid: false,
                yaw_rate: 0.,
            };
            p.update(
                &input,
                30.,
                PlannerMode::Blended,
                &mut Settings,
                &mut || now,
                &mut || now,
            )?;
            Ok(())
        };
        for _ in 0..10 {
            step(&mut planner, &red)?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        let mut since_red = 0_u64;
        let mut released = false;
        for _ in 0..80 {
            step(&mut planner, &crawl)?;
            since_red = if planner.traffic_state == TrafficState::Red {
                0
            } else {
                since_red + 1
            };
            assert_ne!(planner.traffic_state, TrafficState::Green);
            if since_red > update::RED_EVIDENCE_FRAMES {
                assert_eq!(planner.stop_distance, 1000., "{since_red}");
                released = true;
            }
        }
        assert!(released);
        for _ in 0..40 {
            step(&mut planner, &go)?;
            assert_eq!(planner.stop_distance, 1000.);
        }
        assert_eq!(planner.x_state, XState::E2eCruise);
        Ok(())
    }

    #[test]
    fn a_slow_roll_next_to_the_line_still_holds_without_fresh_red() -> Result<(), Error> {
        // carrot 00d9cae3b: the model planned "go" 2 m before a red line.
        let speed = 0.5;
        let car = CarState {
            v_ego: speed,
            ..CarState::default()
        };
        let radar = Radar::default();
        let mut red = Model::default();
        red.position.x = vec![4.; 33];
        red.position.y = vec![0.; 33];
        red.velocity.x = vec![speed, 0.];
        let mut go = red.clone();
        go.position.x.fill(140.);
        go.velocity.x[1] = 12.;
        let mut planner = CarrotPlanner::new(&mut Settings)?;
        let mut t = 100.;
        let mut step = |p: &mut CarrotPlanner, model: &Model| -> Result<(), Error> {
            t += 0.05;
            let now = t;
            let input = Input {
                car: &car,
                model,
                radar: &radar,
                personality: Personality::Standard,
                navigation: None,
                navigation_receive_time: None,
                mode_checks: false,
                lane_valid: false,
                model_ns: 0,
                radar_ns: 0,
                pose_ns: 0,
                pose_valid: false,
                yaw_rate: 0.,
            };
            p.update(
                &input,
                30.,
                PlannerMode::Blended,
                &mut Settings,
                &mut || now,
                &mut || now,
            )?;
            Ok(())
        };
        for _ in 0..10 {
            step(&mut planner, &red)?;
        }
        assert_eq!(planner.x_state, XState::E2eStop);
        assert!(planner.stop_distance <= update::SLOW_ROLL_LINE);
        for _ in 0..80 {
            step(&mut planner, &go)?;
            assert_eq!(planner.x_state, XState::E2eStop);
            assert!(planner.stop_distance <= update::SLOW_ROLL_LINE);
        }
        assert!(planner.frames_since_red > update::RED_EVIDENCE_FRAMES);
        assert!(planner.start_sign_count >= 20);
        Ok(())
    }
}
