//! ui_state.Device brightness and wakefulness; emits ordered hardware effects.
use crate::state::UiState;
use num_traits::ToPrimitive;
use serde::Serialize;
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "snake_case", tag = "kind", content = "value")]
pub enum Effect {
    Brightness(i32),
    DisplayPower(bool),
    InteractiveTimeout,
}
#[derive(Clone, Copy)]
pub struct Input {
    pub now: f64,
    pub left_down: bool,
    pub brightness_worker_busy: bool,
}
#[derive(Clone, Copy)]
pub struct Config {
    pub big: bool,
    pub pc: bool,
    pub mici: bool,
    pub target_fps: i32,
}
#[derive(Serialize)]
pub struct Device {
    pub awake: bool,
    pub interaction_time: f64,
    pub override_interactive_timeout: Option<i32>,
    pub offroad_brightness: i32,
    pub last_brightness: i32,
    pub brightness_filter: f64,
    pub brightness_timer: i32,
    ignition: bool,
    previous_timed_out: bool,
    big: bool,
    pc: bool,
    default_brightness: i32,
    alpha: f64,
}
impl Device {
    pub fn new(config: Config) -> Self {
        let Config {
            big,
            pc,
            mici,
            target_fps,
        } = config;
        let brightness = if mici { 65 } else { 50 };
        let dt = 1.0 / f64::from(target_fps);
        Self {
            awake: true,
            interaction_time: -1.0,
            override_interactive_timeout: None,
            offroad_brightness: brightness,
            last_brightness: 0,
            brightness_filter: f64::from(brightness),
            brightness_timer: 20,
            ignition: false,
            previous_timed_out: false,
            big,
            pc,
            default_brightness: brightness,
            alpha: dt / (2.0 + dt),
        }
    }
    pub fn timeout(&self, ignition: bool) -> i32 {
        self.override_interactive_timeout.unwrap_or(if ignition {
            if self.big {
                10
            } else {
                5
            }
        } else {
            30
        })
    }
    pub fn set_override_timeout(&mut self, timeout: Option<i32>, now: f64, ignition: bool) {
        self.override_interactive_timeout = timeout;
        self.reset_timeout(now, ignition);
    }
    pub fn reset_interactive_timeout(&mut self, now: f64, ignition: bool) {
        self.reset_timeout(now, ignition);
        self.brightness_timer = 20;
    }
    fn reset_timeout(&mut self, now: f64, ignition: bool) {
        self.interaction_time = now + f64::from(self.timeout(ignition));
    }
    pub fn set_offroad_brightness(&mut self, brightness: Option<i32>) {
        self.offroad_brightness = brightness.unwrap_or(self.default_brightness).clamp(0, 100);
    }
    pub fn update(&mut self, state: &UiState, input: Input) -> Vec<Effect> {
        if self.interaction_time <= 0.0 {
            self.reset_timeout(input.now, state.ignition);
        }
        let mut effects = Vec::new();
        // Source computes brightness using the previous awake state before the wake transition.
        let mut clipped = f64::from(self.offroad_brightness);
        let mut auto_min = 0.0;
        if state.started && state.light_sensor >= 0.0 {
            let light = state.light_sensor;
            let cie = if light <= 8.0 {
                light / 903.3
            } else {
                ((light + 16.0) / 116.0).powf(3.0)
            };
            let ratio = state.slow.show_brightness_ratio;
            if ratio <= 0.0 {
                clipped = (100.0 * cie).clamp(3.0, 100.0);
                if ratio == 0.0 && self.awake {
                    auto_min = f64::from(state.slow.onroad_auto_brightness_min.clamp(0, 100));
                    if auto_min > 0.0 {
                        clipped = clipped.clamp(auto_min, 100.0);
                    }
                }
            } else {
                clipped = (100.0 * cie).clamp(10.0, 100.0);
                if self.brightness_timer <= 0 {
                    clipped *= ratio;
                } else {
                    self.brightness_timer -= 1;
                }
            }
        } else {
            self.brightness_timer = 20;
        }
        self.brightness_filter = (1.0 - self.alpha) * self.brightness_filter + self.alpha * clipped;
        if auto_min > 0.0 {
            self.brightness_filter = self.brightness_filter.clamp(auto_min, 100.0);
        }
        // Python round is ties-to-even. Values are bounded by UI brightness parameters.
        let brightness = if self.awake {
            self.brightness_filter
                .round_ties_even()
                .to_i32()
                .unwrap_or(0)
        } else {
            0
        };
        if brightness != self.last_brightness && !input.brightness_worker_busy {
            effects.push(Effect::Brightness(brightness));
            self.last_brightness = brightness;
        }
        let ignition_off = !state.ignition && self.ignition;
        self.ignition = state.ignition;
        if ignition_off || input.left_down {
            self.reset_timeout(input.now, state.ignition);
            self.brightness_timer = 20;
        }
        let timed_out = input.now > self.interaction_time;
        if timed_out && !self.previous_timed_out {
            effects.push(Effect::InteractiveTimeout);
        }
        self.previous_timed_out = timed_out;
        let awake = state.ignition || !timed_out || self.pc;
        if awake != self.awake {
            self.awake = awake;
            effects.push(Effect::DisplayPower(awake));
        }
        effects
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_params::Params;

    fn dark_drive(minimum: i32) -> (Device, UiState, Input) {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        params.put("ShowCustomBrightness", b"0").unwrap();
        params
            .put("OnroadAutoBrightnessMin", minimum.to_string().as_bytes())
            .unwrap();
        let mut state = UiState::new(&params, 0.0, Default::default()).unwrap();
        state.started = true;
        state.ignition = true;
        state.light_sensor = 0.0;
        let device = Device::new(Config {
            big: false,
            pc: false,
            mici: false,
            target_fps: 20,
        });
        let input = Input {
            now: 0.0,
            left_down: false,
            brightness_worker_busy: false,
        };
        (device, state, input)
    }

    #[test]
    fn auto_brightness_follows_one_cie_curve() {
        for min in [-1, 0, 5, 10, 30] {
            let (mut device, mut state, input) = dark_drive(min);
            for (exposure, cie_target) in [
                (0.0, 100.0_f64),
                (15.0, 66.007024),
                (30.0, 40.749416),
                (50.0, 18.418652),
                (60.0, 11.250974),
                (80.0, 3.0),
                (100.0, 3.0),
            ] {
                state.light_sensor = 100.0 - exposure;
                let target = cie_target.max(f64::from(min));
                device.brightness_filter = 100.0;
                device.update(&state, input);
                let expected = (1.0 - device.alpha) * 100.0 + device.alpha * target;
                assert!((device.brightness_filter - expected).abs() < 1e-7);
                for _ in 0..500 {
                    device.update(&state, input);
                }
                assert_eq!(f64::from(device.last_brightness), target.round_ties_even());
            }
        }
    }

    #[test]
    fn floor_applies_to_target_and_first_output() {
        for (setting, floor) in [
            (3, 3),
            (5, 5),
            (9, 9),
            (10, 10),
            (30, 30),
            (90, 90),
            (110, 100),
        ] {
            let (mut device, state, input) = dark_drive(setting);
            device.brightness_filter = 100.0;
            device.update(&state, input);
            assert_eq!(
                device.brightness_filter,
                (1.0 - device.alpha) * 100.0 + device.alpha * f64::from(floor)
            );
            device.brightness_filter = 1.0;
            device.update(&state, input);
            assert_eq!(device.last_brightness, floor);
            assert_eq!(device.brightness_filter, f64::from(floor));
        }
    }

    #[test]
    fn manual_brightness_uses_existing_clamp_and_timer() {
        let (mut device, mut state, input) = dark_drive(90);
        for (light, target) in [(0.0, 10.0), (100.0, 100.0)] {
            state.light_sensor = light;
            for percent in 1..=100 {
                let ratio = f64::from(percent) / 100.0;
                state.slow.show_brightness_ratio = ratio;
                device.brightness_timer = 1;
                device.brightness_filter = 50.0;
                device.update(&state, input);
                let expected = (1.0 - device.alpha) * 50.0 + device.alpha * target;
                assert_eq!(device.brightness_filter, expected);
                assert_eq!(device.brightness_timer, 0);
                device.update(&state, input);
                assert_eq!(
                    device.brightness_filter,
                    (1.0 - device.alpha) * expected + device.alpha * (target * ratio)
                );
            }
        }
    }

    #[test]
    fn floor_only_applies_to_awake_onroad_auto() {
        let (mut device, mut state, input) = dark_drive(90);
        device.awake = false;
        device.last_brightness = 90;
        let effects = device.update(&state, input);
        assert!(matches!(
            effects.as_slice(),
            [Effect::Brightness(0), Effect::DisplayPower(true)]
        ));
        assert_eq!(device.last_brightness, 0);
        assert!(device.brightness_filter < 90.0);

        state.slow.show_brightness_ratio = 0.0;
        device.set_offroad_brightness(Some(25));
        for (started, light) in [(false, 0.0), (true, -1.0)] {
            state.started = started;
            state.light_sensor = light;
            device.brightness_filter = 25.0;
            device.update(&state, input);
            assert_eq!(device.last_brightness, 25);
            assert_eq!(device.brightness_timer, 20);
        }
    }

    #[test]
    fn reset_interactive_timeout_wakes_sleeping_offroad_device() {
        let dir = tempfile::tempdir().unwrap();
        let params = Params::open(dir.path(), "d").unwrap();
        let state = UiState::new(&params, 0.0, Default::default()).unwrap();
        let mut device = Device::new(Config {
            big: false,
            pc: false,
            mici: true,
            target_fps: 20,
        });
        let _ = device.update(
            &state,
            Input {
                now: 1.0,
                left_down: false,
                brightness_worker_busy: false,
            },
        );
        let sleep_effects = device.update(
            &state,
            Input {
                now: 40.0,
                left_down: false,
                brightness_worker_busy: false,
            },
        );
        assert!(!device.awake);
        assert!(sleep_effects
            .iter()
            .any(|e| matches!(e, Effect::DisplayPower(false))));

        device.reset_interactive_timeout(41.0, false);
        let wake_effects = device.update(
            &state,
            Input {
                now: 41.05,
                left_down: false,
                brightness_worker_busy: false,
            },
        );
        assert!(device.awake);
        assert!(wake_effects
            .iter()
            .any(|e| matches!(e, Effect::DisplayPower(true))));
    }
}
