//! Keeps turn requests out of the driving model while the car stops for a signal.
//!
//! A turn request makes the model plan to go even at a red light, which released
//! the stop (route 000004e0 segment 8). Only the model input is gated; the
//! published `meta.desire`, the lamps and the cluster keep showing the turn.

/// Plan frames (20 Hz) without a signal stop before it counts as over. A lead or
/// one far reading takes xState out of a stop for a few frames at a time.
const RELEASE_FRAMES: u8 = 10;
/// `longitudinalPlan.xState`: approaching a signal stop, and standing at it.
const SIGNAL_STOP: [i32; 2] = [3, 5];

#[derive(Debug, Default)]
pub struct TurnGate {
    stopping: bool,
    frames_away: u8,
    sent: i32,
}

impl TurnGate {
    /// The desire to feed the model. `x_state` is `Some` only for a new plan:
    /// without one the last known state stands, so a silent plannerd cannot
    /// open the gate at a red light. The gas pedal always opens it.
    ///
    /// Only a new turn is held back. modeld pulses a desire on its first frame, so
    /// a turn sent before the stop puts nothing more into the model, and taking it
    /// back would pulse it again after the stop.
    pub fn update(&mut self, x_state: Option<i32>, gas_pressed: bool, desire: i32) -> i32 {
        match x_state {
            Some(state) if SIGNAL_STOP.contains(&state) => {
                self.stopping = true;
                self.frames_away = 0;
            }
            Some(_) => {
                self.frames_away = self.frames_away.saturating_add(1);
                self.stopping &= self.frames_away < RELEASE_FRAMES;
            }
            None => {}
        }
        self.stopping &= !gas_pressed;
        let new_turn = matches!(desire, 1 | 2) && desire != self.sent;
        self.sent = if new_turn && self.stopping { 0 } else { desire };
        self.sent
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_modeld::inputs::PolicyInputs;

    const CRUISE: Option<i32> = Some(2);
    const LEAD: Option<i32> = Some(0);
    const APPROACH: Option<i32> = Some(3);
    const STOPPED: Option<i32> = Some(5);
    const LEFT: i32 = 1;
    const RIGHT: i32 = 2;

    /// Frames, by index, on which the model really gets a turn pulse.
    fn pulses(frames: impl IntoIterator<Item = (Option<i32>, bool, i32)>) -> Vec<(usize, i32)> {
        let mut gate = TurnGate::default();
        let mut inputs = PolicyInputs::new(1).unwrap();
        let mut seen = Vec::new();
        for (i, (x_state, gas, desire)) in frames.into_iter().enumerate() {
            inputs.update(gate.update(x_state, gas, desire), false, 0., 0.);
            for turn in [LEFT, RIGHT] {
                if inputs.packed()[turn as usize] == 1. {
                    seen.push((i, turn));
                }
            }
        }
        seen
    }

    fn hold(x_state: Option<i32>, desire: i32, n: usize) -> Vec<(Option<i32>, bool, i32)> {
        vec![(x_state, false, desire); n]
    }

    #[test]
    fn a_turn_without_a_signal_stop_is_sent_at_once() {
        for x_state in [CRUISE, LEAD, None] {
            for turn in [LEFT, RIGHT] {
                let frames = [hold(x_state, 0, 3), hold(x_state, turn, 40)].concat();
                assert_eq!(pulses(frames), [(3, turn)]);
            }
        }
    }

    #[test]
    fn no_turn_is_sent_while_approaching_or_standing_at_a_signal() {
        for turn in [LEFT, RIGHT] {
            let frames = [
                hold(APPROACH, 0, 20),
                hold(APPROACH, turn, 80),
                hold(STOPPED, turn, 600),
            ];
            assert_eq!(pulses(frames.concat()), []);
        }
    }

    #[test]
    fn the_gas_pedal_sends_the_turn_once() {
        for stop in [APPROACH, STOPPED] {
            let mut frames = [hold(stop, LEFT, 30), hold(CRUISE, LEFT, 60)].concat();
            // plannerd leaves the stop one frame after the pedal.
            frames[28].1 = true;
            frames[29].1 = true;
            frames[30].1 = true;
            assert_eq!(pulses(frames), [(28, LEFT)]);
        }
    }

    #[test]
    fn a_green_release_sends_the_turn_once() {
        let frames = [hold(STOPPED, RIGHT, 30), hold(CRUISE, RIGHT, 60)].concat();
        assert_eq!(pulses(frames), [(39, RIGHT)]);
    }

    #[test]
    fn a_turn_signal_switched_off_during_the_stop_is_forgotten() {
        let frames = [
            hold(APPROACH, LEFT, 30),
            hold(STOPPED, 0, 30),
            hold(CRUISE, 0, 60),
        ];
        assert_eq!(pulses(frames.concat()), []);
    }

    #[test]
    fn a_flickering_state_does_not_let_the_turn_through() {
        // Route 000004e0 segment 8 left cruise for a lead two frames at a time.
        let mut frames = hold(APPROACH, RIGHT, 10);
        for other in [LEAD, CRUISE, LEAD] {
            frames.extend(hold(other, RIGHT, 9));
            frames.extend(hold(APPROACH, RIGHT, 1));
        }
        assert_eq!(pulses(frames), []);
    }

    #[test]
    fn a_turn_sent_before_the_stop_is_not_sent_again() {
        let frames = [
            hold(CRUISE, LEFT, 10),
            hold(APPROACH, LEFT, 40),
            hold(STOPPED, LEFT, 40),
            hold(CRUISE, LEFT, 40),
        ];
        assert_eq!(pulses(frames.concat()), [(0, LEFT)]);
        // The other side, or the same side switched on again, is a new request.
        let frames = [
            hold(CRUISE, LEFT, 10),
            hold(APPROACH, RIGHT, 10),
            hold(APPROACH, 0, 10),
            hold(APPROACH, LEFT, 10),
            hold(CRUISE, LEFT, 40),
        ];
        assert_eq!(pulses(frames.concat()), [(0, LEFT), (49, LEFT)]);
    }

    #[test]
    fn a_silent_or_restarted_plannerd_keeps_the_stop_until_it_reports_otherwise() {
        let mut frames = [hold(APPROACH, LEFT, 5), hold(None, LEFT, 100)].concat();
        assert_eq!(pulses(frames.clone()), []);
        frames.extend(hold(Some(1), LEFT, 20));
        assert_eq!(pulses(frames.clone()), [(114, LEFT)]);
        frames.truncate(100);
        frames[90].1 = true;
        assert_eq!(pulses(frames), [(90, LEFT)]);
    }

    #[test]
    fn lane_changes_pass_during_a_signal_stop() {
        let mut gate = TurnGate::default();
        for desire in [0, 3, 3, 0, 4, 0] {
            assert_eq!(gate.update(APPROACH, false, desire), desire);
        }
    }
}
