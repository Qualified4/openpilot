use super::{event, Inputs, State, TOPICS};
use openpilot_messaging::state::Options;

const NOW: f64 = 1.0;
const TOPIC_NAMES: [&str; 3] = ["carState", "selfdriveState", "carControl"];

#[derive(Default)]
struct Vehicle {
    standstill: bool,
    steering: bool,
    enabled: bool,
    active: bool,
    lateral: bool,
    longitudinal: bool,
}

impl Vehicle {
    fn message(&self, topic: &str, valid: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(valid);
        match topic {
            "carState" => {
                let mut car = root.init_car_state();
                car.set_v_ego(if self.standstill { 0.0 } else { 20.0 });
                car.set_standstill(self.standstill);
                car.set_steering_pressed(self.steering);
            }
            "selfdriveState" => {
                let mut selfdrive = root.init_selfdrive_state();
                selfdrive.set_enabled(self.enabled);
                selfdrive.set_active(self.active);
            }
            "carControl" => {
                let mut control = root.init_car_control();
                control.set_lat_active(self.lateral);
                control.set_long_active(self.longitudinal);
            }
            _ => unreachable!(),
        }
        capnp::serialize::write_message_to_words(&message)
    }

    fn state(&self) -> State {
        let mut state = State::new(TOPICS, Options::default()).unwrap();
        state
            .update(NOW, &TOPIC_NAMES.map(|name| self.message(name, true)))
            .unwrap();
        state
    }
}

fn allowed(state: &State, now: f64) -> bool {
    Inputs::read(state)
        .unwrap()
        .egpu_may_join(state, now)
        .unwrap()
}

#[test]
fn moving_requires_all_four_flags_off() {
    assert!(allowed(&Vehicle::default().state(), NOW));
    for vehicle in [
        Vehicle {
            enabled: true,
            ..Default::default()
        },
        Vehicle {
            active: true,
            ..Default::default()
        },
        Vehicle {
            lateral: true,
            ..Default::default()
        },
        Vehicle {
            longitudinal: true,
            ..Default::default()
        },
    ] {
        assert!(!allowed(&vehicle.state(), NOW));
    }
    assert!(!crate::recovery::may_join(
        NOW, [true; 3], [NOW; 3], false, 20., false
    ));
}

#[test]
fn stopped_or_driver_steering_allows_engaged_handover() {
    for (standstill, steering, speed) in [(true, false, 0.), (false, true, 20.)] {
        let vehicle = Vehicle {
            standstill,
            steering,
            enabled: true,
            active: true,
            lateral: true,
            longitudinal: true,
        };
        assert!(allowed(&vehicle.state(), NOW));
        assert!(crate::recovery::may_join(
            NOW, [true; 3], [NOW; 3], standstill, speed, steering
        ));
    }
}

#[test]
fn each_topic_must_be_seen_valid_alive_and_fresh() {
    let vehicle = Vehicle::default();
    for name in TOPIC_NAMES {
        let others: Vec<_> = TOPIC_NAMES
            .iter()
            .filter(|&&n| n != name)
            .map(|n| vehicle.message(n, true))
            .collect();
        let mut state = State::new(TOPICS, Options::default()).unwrap();
        state.update(NOW - 0.02, &others).unwrap();
        assert!(!allowed(&state, NOW), "unseen {name}");
        state
            .update(NOW - 0.01, &[vehicle.message(name, false)])
            .unwrap();
        assert!(!allowed(&state, NOW), "invalid {name}");
        state.update(NOW, &[vehicle.message(name, true)]).unwrap();
        state.update(NOW + 0.125, &others).unwrap();
        assert!(!state.topic(name).unwrap().alive);
        assert!(!allowed(&state, NOW + 0.125), "dead {name}");

        // Simulation keeps received topics alive to isolate the age boundary.
        let mut state = State::new(
            TOPICS,
            Options {
                simulation: true,
                ..Default::default()
            },
        )
        .unwrap();
        state.update(NOW, &[vehicle.message(name, true)]).unwrap();
        state.update(NOW + 0.125, &others).unwrap();
        assert!(allowed(&state, NOW + 0.249), "fresh {name}");
        assert!(!allowed(&state, NOW + 0.25), "expired {name}");
        state
            .update(NOW + 0.25, &[vehicle.message(name, true)])
            .unwrap();
        assert!(!allowed(&state, NOW + 0.249), "future {name}");
    }
}

fn controls_state_message(valid: bool, curvature: f32) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_valid(valid);
    root.init_controls_state().set_curvature(curvature);
    capnp::serialize::write_message_to_words(&message)
}

#[test]
fn seed_curvature_requires_lat_inactive_and_live_valid_controls_state() {
    let inactive = Vehicle::default();
    let mut state = inactive.state();
    // Unseen controlsState must not seed.
    assert_eq!(
        Inputs::read(&state)
            .unwrap()
            .seed_curvature(&state)
            .unwrap(),
        None
    );

    // Valid, alive controlsState with latActive=false seeds exact f32 curvature.
    state
        .update(NOW, &[controls_state_message(true, 0.0125)])
        .unwrap();
    assert_eq!(
        Inputs::read(&state)
            .unwrap()
            .seed_curvature(&state)
            .unwrap(),
        Some(f64::from(0.0125_f32))
    );

    // Invalid controlsState must not seed.
    state
        .update(NOW + 0.01, &[controls_state_message(false, 0.02)])
        .unwrap();
    assert_eq!(
        Inputs::read(&state)
            .unwrap()
            .seed_curvature(&state)
            .unwrap(),
        None
    );

    // Non-finite curvature must not seed.
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        state
            .update(NOW + 0.02, &[controls_state_message(true, bad)])
            .unwrap();
        assert_eq!(
            Inputs::read(&state)
                .unwrap()
                .seed_curvature(&state)
                .unwrap(),
            None
        );
    }

    // Stale controlsState must not seed.
    state
        .update(NOW + 0.03, &[controls_state_message(true, 0.015)])
        .unwrap();
    state
        .update(NOW + 0.3, &[inactive.message("carControl", true)])
        .unwrap();
    assert!(!state.topic("controlsState").unwrap().alive);
    assert_eq!(
        Inputs::read(&state)
            .unwrap()
            .seed_curvature(&state)
            .unwrap(),
        None
    );

    // latActive=true must never seed (zero regression).
    let active = Vehicle {
        lateral: true,
        ..Default::default()
    };
    let mut active_state = active.state();
    active_state
        .update(NOW, &[controls_state_message(true, 0.03)])
        .unwrap();
    assert_eq!(
        Inputs::read(&active_state)
            .unwrap()
            .seed_curvature(&active_state)
            .unwrap(),
        None
    );
}

#[test]
fn signal_state_is_reported_only_for_a_new_plan() {
    let mut message = capnp::message::Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_valid(true);
    root.init_longitudinal_plan().set_x_state(3);
    let plan = capnp::serialize::write_message_to_words(&message);
    let mut state = State::new(TOPICS, Options::default()).unwrap();
    let read = |state: &State| {
        Inputs::read(state)
            .unwrap()
            .new_signal_state(state)
            .unwrap()
    };
    assert_eq!(read(&state), None);
    state.update(NOW, &[plan]).unwrap();
    assert_eq!(read(&state), Some(3));
    state.update(NOW + 0.05, &[]).unwrap();
    assert_eq!(read(&state), None);
}
