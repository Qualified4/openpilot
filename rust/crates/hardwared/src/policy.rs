use crate::fan::FanController;
use openpilot_runtime_core::filters::FirstOrderFilter;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Default, Deserialize)]
#[serde(default)]
pub struct Input {
    pub now: f64,
    pub frame: i64,
    pub panda_updated: bool,
    pub panda_present: bool,
    pub panda_receive_time: f64,
    pub ignition: bool,
    pub in_car: bool,
    pub cycle_requested: bool,
    pub offroad_temperature: f64,
    pub pmic_temperature: f64,
    pub startup: BTreeMap<String, bool>,
    pub booted: bool,
    pub tesla: bool,
    pub brightness: f64,
}
#[derive(Debug, Serialize)]
pub struct Output {
    pub started: bool,
    pub started_ts: Option<f64>,
    pub thermal: u16,
    pub max_temperature: f64,
    pub offroad_temperature: f64,
    pub fan: i32,
    pub power_save: bool,
    pub power_save_changed: bool,
    pub temperature_alert: bool,
    pub reset_engaged: bool,
    pub rising_edge: bool,
    pub should_start: bool,
    pub startup_changed: bool,
    pub block_duration: Option<f64>,
}
pub struct Policy {
    pub ignition: bool,
    pub in_car: bool,
    pub started_ts: Option<f64>,
    pub off_ts: Option<f64>,
    pub started_seen: bool,
    pub thermal: u16,
    pub count: u64,
    pub onroad: BTreeMap<String, bool>,
    pub startup: BTreeMap<String, bool>,
    pub startup_previous: BTreeMap<String, bool>,
    blocked_ts: Option<f64>,
    cycle_frame: i64,
    temperature_good: bool,
    booted: bool,
    previous_start: bool,
    power_save: bool,
    all_filter: FirstOrderFilter,
    offroad_filter: FirstOrderFilter,
    mici: bool,
    fan: FanController,
}
impl Policy {
    pub fn new(device: &str) -> Self {
        Self {
            ignition: false,
            in_car: false,
            started_ts: None,
            off_ts: None,
            started_seen: false,
            thermal: u16::from(device != "mici"),
            mici: device == "mici",
            count: 0,
            onroad: BTreeMap::new(),
            startup: BTreeMap::new(),
            startup_previous: BTreeMap::new(),
            blocked_ts: None,
            cycle_frame: 0,
            temperature_good: true,
            booted: false,
            previous_start: false,
            power_save: false,
            all_filter: FirstOrderFilter::new(0., 5., 0.5, false),
            offroad_filter: FirstOrderFilter::new(0., 5., 0.5, false),
            fan: FanController::new(2, device),
        }
    }
    /// Panda polling runs at 10 Hz; expensive updates run at 2 Hz and on ignition edges.
    pub fn poll(&mut self, input: &Input) -> (bool, bool) {
        if input.cycle_requested {
            self.cycle_frame = input.frame;
        }
        let mut timed_out = false;
        if input.panda_updated && input.panda_present {
            self.ignition = input.ignition;
            self.in_car = input.in_car;
        } else if input.now - input.panda_receive_time > 5. && self.ignition {
            self.ignition = false;
            timed_out = true;
        }
        self.onroad.insert("ignition".into(), self.ignition);
        self.onroad.insert(
            "not_onroad_cycle".into(),
            input.frame - self.cycle_frame >= 10,
        );
        self.onroad
            .insert("device_temp_good".into(), self.temperature_good);
        let edge = self.started_ts.is_some() != self.onroad.values().all(|v| *v);
        (input.frame % 5 == 0 || edge, timed_out)
    }
    pub fn booted(&self) -> bool {
        self.booted
    }
    pub fn step(&mut self, input: &Input) -> Output {
        let off = self.offroad_filter.update(input.offroad_temperature);
        let all = self
            .all_filter
            .update(input.offroad_temperature.max(input.pmic_temperature));
        let fan = self.fan.update(all, self.ignition);
        let off_five = self.started_ts.is_none()
            && (!self.started_seen || self.off_ts.is_none_or(|t| input.now - t > 300.));
        let offroad_limit = if self.mici { 85. } else { 75. };
        if off_five && off > offroad_limit {
            self.thermal = 3;
        } else if self.mici {
            // Keep the existing cereal ordinals, skipping yellow in both directions.
            self.thermal = match self.thermal {
                0 if all > 100. => 2,
                2 if all < 92. => 0,
                2 if all > 107. => 3,
                3 if all < 98. => 2,
                status => status,
            };
        } else {
            let (low, high) = match self.thermal {
                0 => (None, Some(80.)),
                1 => (Some(75.), Some(96.)),
                2 => (Some(88.), Some(107.)),
                _ => (Some(94.), None),
            };
            if low.is_some_and(|v| all < v) {
                self.thermal -= 1;
            } else if high.is_some_and(|v| all > v) {
                self.thermal += 1;
            }
        }
        self.startup = input.startup.clone();
        self.booted |= input.booted;
        self.startup.insert("device_booted".into(), self.booted);
        self.startup
            .insert("device_temp_engageable".into(), self.thermal < 2);
        self.temperature_good = self.thermal < 3;
        self.onroad
            .insert("device_temp_good".into(), self.temperature_good);
        let mut start = self.onroad.values().all(|v| *v);
        if self.started_ts.is_none() {
            start &= self.startup.values().all(|v| *v);
        }
        let reset_engaged = start != self.previous_start || self.count == 0;
        let power_save = !input.tesla && !self.ignition && input.brightness < 1e-3;
        let power_save_changed = power_save != self.power_save || self.count == 0;
        self.power_save = power_save;
        let mut block_duration = None;
        let mut startup_changed = false;
        if start {
            self.off_ts = None;
            if self.started_ts.is_none() {
                self.started_ts = Some(input.now);
                self.started_seen = true;
                block_duration = self.blocked_ts.map(|ts| input.now - ts);
            }
            self.blocked_ts = None;
        } else {
            if self.ignition && self.startup != self.startup_previous {
                startup_changed = true;
                self.startup_previous = self.startup.clone();
                self.blocked_ts = Some(input.now);
            }
            self.started_ts = None;
            if self.off_ts.is_none() {
                self.off_ts = Some(input.now);
            }
        }
        let rising_edge = start && !self.previous_start;
        self.previous_start = start;
        self.count += 1;
        let temperature_alert = self.thermal >= 2 && self.ignition;
        Output {
            started: self.started_ts.is_some(),
            started_ts: self.started_ts,
            thermal: self.thermal,
            max_temperature: all,
            offroad_temperature: off,
            fan: if temperature_alert { 100 } else { fan },
            power_save,
            power_save_changed,
            temperature_alert,
            reset_engaged,
            rising_edge,
            should_start: start,
            startup_changed,
            block_duration,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(device: &str, status: u16, temp: f64, ignition: bool) -> Output {
        let mut policy = Policy::new(device);
        policy.thermal = status;
        let input = Input {
            frame: 10,
            panda_updated: true,
            panda_present: true,
            ignition,
            pmic_temperature: temp,
            booted: true,
            ..Input::default()
        };
        policy.poll(&input);
        policy.step(&input)
    }

    #[test]
    fn mici_skips_yellow_and_preserves_hysteresis() {
        assert_eq!(Policy::new("mici").thermal, 0);
        for (status, temp, expected) in [
            (0, 100., 0),
            (0, 100.1, 2),
            (2, 92., 2),
            (2, 91.9, 0),
            (2, 107., 2),
            (2, 107.1, 3),
            (3, 98., 3),
            (3, 97.9, 2),
        ] {
            assert_eq!(sample("mici", status, temp, true).thermal, expected);
        }
        for device in ["tici", "tizi", "pc"] {
            assert_eq!(Policy::new(device).thermal, 1);
            assert_eq!(sample(device, 0, 81., true).thermal, 1);
            assert_eq!(sample(device, 1, 97., true).thermal, 2);
            assert_eq!(sample(device, 2, 87., true).thermal, 1);
            assert_eq!(sample(device, 3, 93., true).thermal, 2);
        }
        for (device, temp, critical) in [
            ("mici", 85., false),
            ("mici", 85.1, true),
            ("tizi", 75.1, true),
        ] {
            let output = Policy::new(device).step(&Input {
                offroad_temperature: temp,
                ..Input::default()
            });
            assert_eq!(output.thermal == 3, critical);
        }
    }

    #[test]
    fn mici_device_tree_and_wire_preserve_onroad_red_then_stop_at_critical() {
        let root = tempfile::tempdir().unwrap();
        let tree = root.path().join("sys/firmware/devicetree/base");
        std::fs::create_dir_all(&tree).unwrap();
        std::fs::write(tree.join("model"), b"comma mici\0").unwrap();
        let config = crate::host::Config {
            root: root.path().to_owned(),
            board: true,
            agnos: true,
            launcher: Default::default(),
            cycles: None,
        };
        let device = config.hardware().get_device_type().unwrap();
        assert_eq!(device, "mici");
        let mut policy = Policy::new(&device);
        policy.started_ts = Some(1.);
        let input = Input {
            frame: 10,
            panda_updated: true,
            panda_present: true,
            ignition: true,
            pmic_temperature: 108.,
            ..Input::default()
        };
        for (status, started) in [(2, true), (3, false)] {
            policy.poll(&input);
            let output = policy.step(&input);
            let (bytes, _) = crate::wire::device(
                &serde_json::json!({
                    "thermalStatus": output.thermal, "fanSpeedPercentDesired": output.fan,
                    "started": output.started
                }),
                1.,
            )
            .unwrap();
            let message = capnp::serialize::read_message_from_flat_slice(
                &mut bytes.as_slice(),
                Default::default(),
            )
            .unwrap();
            use openpilot_cereal::log_capnp::event;
            let event::Which::DeviceState(device) = message
                .get_root::<event::Reader<'_>>()
                .unwrap()
                .which()
                .unwrap()
            else {
                panic!("deviceState expected")
            };
            let state = device.unwrap();
            assert_eq!(u16::from(state.get_thermal_status().unwrap()), status);
            assert_eq!(state.get_started(), started);
            assert_eq!(state.get_fan_speed_percent_desired(), 100);
        }
    }

    #[test]
    fn only_ignition_with_temperature_alert_overrides_fan() {
        for (status, temp) in [(0, 101.), (2, 108.)] {
            let blocked = sample("mici", status, temp, true);
            assert!(blocked.temperature_alert && !blocked.started);
            assert_eq!(blocked.fan, 100);
            let parked = sample("mici", status, temp, false);
            assert!(!parked.temperature_alert);
            assert!(parked.fan <= 30);
        }
        let normal = sample("mici", 0, 70., true);
        assert!(normal.started && !normal.temperature_alert);
        assert!(normal.fan < 100);
    }
}
