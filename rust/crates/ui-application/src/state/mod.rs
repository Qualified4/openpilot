//! ui_state.py state/transition ordering, separate from graphics and hardware effects.
mod input;
pub mod messages;
pub(crate) mod parameters;
use crate::{cache::TimedCache, params::Read, Error};
pub use input::{ControlState, Input, Panda};
use openpilot_jetlink::status::StartupProgress;
pub use parameters::{CarConfig, ModelStatus, RealtimeParams, SlowParams};
use serde::Serialize;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    #[default]
    Disengaged,
    Engaged,
    Override,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Transition {
    Engaged,
    Offroad,
}
#[derive(Serialize)]
pub struct UiState {
    pub status: Status,
    pub personality: i32,
    pub lat_active: bool,
    pub started_frame: i64,
    pub started_time: f64,
    pub started: bool,
    pub ignition: bool,
    pub recording_audio: bool,
    pub panda_type: u16,
    pub light_sensor: f64,
    pub is_release: bool,
    pub realtime: TimedCache<RealtimeParams>,
    pub slow: SlowParams,
    pub param_update_time: f64,
    /// Percent of the eGPU start in progress; none when drivingd reports none.
    #[serde(skip)]
    pub egpu_progress: Option<u8>,
    #[serde(skip)]
    egpu_report: Option<StartupProgress>,
    #[serde(skip)]
    egpu_progress_time: f64,
    pub engaged: bool,
    engaged_previous: bool,
    started_previous: bool,
    /// Set by a screen drawn this frame that animates faster than the base rate (the mici face).
    #[serde(skip)]
    pub fast_frame: bool,
}
impl UiState {
    pub fn new(params: &impl Read, now: f64, models: ModelStatus) -> Result<Self, Error> {
        let mut realtime = TimedCache::new(RealtimeParams::default());
        realtime.refresh(now, || RealtimeParams::read(params));
        let is_release = params.boolean("IsReleaseBranch")?;
        let mut slow = SlowParams::default();
        slow.refresh(params, models)?;
        Ok(Self {
            status: Status::Disengaged,
            personality: 1,
            lat_active: false,
            started_frame: 0,
            started_time: 0.0,
            started: false,
            ignition: false,
            recording_audio: false,
            panda_type: 0,
            light_sensor: -1.0,
            is_release,
            realtime,
            slow,
            param_update_time: now,
            egpu_progress: None,
            egpu_report: None,
            egpu_progress_time: f64::NEG_INFINITY,
            engaged: false,
            engaged_previous: false,
            started_previous: false,
            fast_frame: false,
        })
    }
    pub fn update(
        &mut self,
        input: &Input,
        params: &impl Read,
        models: ModelStatus,
    ) -> Result<Vec<Transition>, Error> {
        if input.panda_updated {
            if let Some(first) = input.pandas.first() {
                self.panda_type = first.panda_type;
                if self.panda_type != 0 {
                    self.ignition = input
                        .pandas
                        .iter()
                        .any(|p| p.ignition_line || p.ignition_can);
                }
            }
        } else if input.frame - input.panda_receive_frame > 5 * i64::from(input.fps) {
            self.panda_type = 0;
        }
        if input.wide_updated {
            if input.exposure_percent.is_finite() {
                self.light_sensor = (100.0 - input.exposure_percent).max(0.0);
            }
        } else if !input.wide_alive || !input.wide_valid {
            self.light_sensor = -1.0;
        }
        self.started = input.device_started && self.ignition;
        self.realtime
            .refresh(input.now, || RealtimeParams::read(params));
        self.recording_audio = self.realtime.value.record_audio && self.started;
        if self.started && input.selfdrive_updated {
            self.status = match input.control_state {
                ControlState::PreEnabled | ControlState::Overriding => Status::Override,
                ControlState::Disabled | ControlState::Enabled | ControlState::SoftDisabling => {
                    if input.enabled {
                        Status::Engaged
                    } else {
                        Status::Disengaged
                    }
                }
            };
            self.lat_active = input.lat_active;
        }
        self.engaged = self.started && input.enabled;
        let mut transitions = Vec::new();
        if self.engaged != self.engaged_previous {
            transitions.push(Transition::Engaged);
            self.engaged_previous = self.engaged;
        }
        if self.started != self.started_previous || input.frame == 1 {
            if self.started {
                self.status = Status::Disengaged;
                self.started_frame = input.frame;
                self.started_time = input.now;
            }
            transitions.push(Transition::Offroad);
            self.started_previous = self.started;
        }
        if input.now - self.param_update_time > 5.0 {
            self.slow.refresh(params, models)?;
            self.param_update_time = input.now;
        }
        Ok(transitions)
    }
    /// Reads the eGPU start's report once a second, and only while it loads. A
    /// report expires by its own time, also between two reads.
    pub fn refresh_egpu_progress(
        &mut self,
        now: f64,
        read: impl FnOnce() -> Option<StartupProgress>,
    ) {
        if !self.slow.usbgpu_loading {
            self.egpu_report = None;
            self.egpu_progress_time = f64::NEG_INFINITY;
        } else if now - self.egpu_progress_time >= 1.0 {
            self.egpu_report = read();
            self.egpu_progress_time = now;
            if self.egpu_report.is_some_and(|report| report.percent == 100) {
                // Handed over: the loading flag clears with the first eGPU frame.
                self.param_update_time = 0.0;
            }
        }
        self.egpu_progress = self
            .egpu_report
            .filter(|report| report.fresh(now))
            .map(|report| report.percent);
    }
}

#[cfg(test)]
mod light_sensor_tests {
    use super::*;
    use openpilot_params::Params;

    #[test]
    fn non_finite_exposure_percent_is_ignored_without_becoming_zero() {
        let root = tempfile::tempdir().expect("tempdir");
        let params = Params::open(root.path(), "d").expect("params");
        let mut ui = UiState::new(&params, 0.0, ModelStatus::default()).expect("ui");
        let base = Input {
            wide_updated: true,
            wide_alive: true,
            wide_valid: true,
            exposure_percent: 0.5,
            ..Input::default()
        };
        ui.update(&base, &params, ModelStatus::default())
            .expect("valid update");
        assert!((ui.light_sensor - 99.5).abs() < 1e-6);

        let nan_in = Input {
            exposure_percent: f64::NAN,
            ..base.clone()
        };
        ui.update(&nan_in, &params, ModelStatus::default())
            .expect("nan update");
        assert!(
            (ui.light_sensor - 99.5).abs() < 1e-6,
            "NaN exposure must be ignored instead of turning into 0.0"
        );

        let inf_in = Input {
            exposure_percent: f64::INFINITY,
            ..base
        };
        ui.update(&inf_in, &params, ModelStatus::default())
            .expect("inf update");
        assert!((ui.light_sensor - 99.5).abs() < 1e-6);
    }
}

#[cfg(test)]
mod egpu_progress_tests {
    use super::*;
    use openpilot_params::Params;

    #[test]
    fn progress_is_read_once_a_second_only_while_the_egpu_loads() {
        let root = tempfile::tempdir().expect("tempdir");
        let params = Params::open(root.path(), "d").expect("params");
        let mut ui = UiState::new(&params, 100.0, ModelStatus::default()).expect("ui");
        ui.refresh_egpu_progress(100.0, || panic!("read while not loading"));
        assert_eq!(ui.egpu_progress, None);
        ui.slow.usbgpu_loading = true;
        let report = |percent, updated| Some(StartupProgress { percent, updated });
        ui.refresh_egpu_progress(100.1, || report(20, 100.0));
        ui.refresh_egpu_progress(101.0, || panic!("read twice within a second"));
        assert_eq!(ui.egpu_progress, Some(20));
        // A report that stopped (drivingd gone) does not keep its last number.
        ui.refresh_egpu_progress(101.2, || None);
        assert_eq!(ui.egpu_progress, None);
        // Handed over: the flags are read again on the next update.
        ui.refresh_egpu_progress(102.3, || report(100, 102.2));
        assert!(102.3 - ui.param_update_time > 5.0);
        ui.slow.usbgpu_loading = false;
        ui.refresh_egpu_progress(102.4, || panic!("read while not loading"));
        assert_eq!(ui.egpu_progress, None);
    }
    #[test]
    fn a_report_expires_three_seconds_after_drivingd_wrote_it_not_after_the_read() {
        let root = tempfile::tempdir().expect("tempdir");
        let params = Params::open(root.path(), "d").expect("params");
        let mut ui = UiState::new(&params, 100.0, ModelStatus::default()).expect("ui");
        ui.slow.usbgpu_loading = true;
        let report = StartupProgress {
            percent: 64,
            updated: 100.0,
        };
        // Last read at 2.9 s of age; the next one is not due before 103.9.
        ui.refresh_egpu_progress(102.9, || Some(report));
        assert_eq!(ui.egpu_progress, Some(64));
        ui.refresh_egpu_progress(102.99, || panic!("read twice within a second"));
        assert_eq!(ui.egpu_progress, Some(64));
        for now in [103.0, 103.5, 103.8] {
            ui.refresh_egpu_progress(now, || panic!("read twice within a second"));
            assert_eq!(ui.egpu_progress, None, "{now}");
        }
    }
}
