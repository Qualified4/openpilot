use super::{config::Config, parameters};
use crate::Error;
use openpilot_params::Params;
use openpilot_road_viewer_diag::{Blocking, Device, DiagResult, Event, Snapshot};
use std::{
    fs,
    process::{Command, Stdio},
};
#[path = "upload_build.rs"]
mod build;
#[path = "upload_snapshot.rs"]
mod snapshot;

pub struct Upload<'a> {
    pub config: &'a Config,
    pub params: &'a Params,
}
impl Upload<'_> {
    pub fn capture(&self) -> bool {
        let result = (|| {
            let path = self.config.data_root.join("media/tmux.log");
            match fs::remove_file(&path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => return Err(e.into()),
            }
            let output = fs::File::create(&path)?;
            let status = Command::new("tmux")
                .args(["capture-pane", "-pq", "-S-1000"])
                .stdout(output)
                .stderr(Stdio::piped())
                .output()?
                .status;
            if !status.success() {
                return Err(Error::Contract("tmux capture failed"));
            }
            // Evidence only: a report without it is still a report.
            let summary = build::summary(
                &self.config.data_root.join("openpilot-build"),
                std::time::SystemTime::now(),
            );
            if !summary.is_empty() {
                use std::io::Write;
                if let Ok(mut file) = fs::OpenOptions::new().append(true).open(&path) {
                    let _ = file.write_all(summary.as_bytes());
                }
            }
            let _ = snapshot::backup(&self.config.data_root);
            Ok::<_, Error>(())
        })();
        if let Err(e) = result {
            eprintln!("carrot_man TMUX creation error: {e}");
            false
        } else {
            true
        }
    }
    pub fn save_toggles(&self) {
        if let Err(e) = snapshot::toggles(self.params, &self.config.data_root) {
            eprintln!("carrot_man save_toggle_values: {e}");
        }
    }
    fn tmux_log(&self) -> Option<String> {
        fs::read(self.config.data_root.join("media/tmux.log"))
            .ok()
            .map(|bytes| String::from_utf8_lossy(&bytes).into_owned())
    }
    fn device(&self) -> Device {
        let text = |key| Some(parameters::text(self.params, key));
        Device {
            branch: text("GitBranch"),
            commit: text("GitCommit"),
            car_name: text("CarName"),
        }
    }
    fn road_viewer(&self) -> Blocking {
        Blocking {
            credentials: self
                .config
                .web_settings
                .with_file_name("road_viewer_secret.json"),
        }
    }
    /// ccnc-hda1 #280 `send_road_viewer_event`: the tmux capture goes to the paired Road Viewer only.
    pub fn road_viewer_event(&self, kind: &str, event_id: Option<&str>) -> DiagResult {
        let tmux = self.tmux_log().unwrap_or_default();
        match Event::new(kind, &tmux, None, event_id, None, &self.device()) {
            Some(event) => self.road_viewer().send_event(&event),
            None => DiagResult {
                error: "invalid_event_kind".into(),
                ..DiagResult::default()
            },
        }
    }
    /// ccnc-hda1 #280 `send_road_viewer_snapshot` (onroad 60 s): settings and tmux to Road Viewer.
    pub fn road_viewer_snapshot(&self, snapshot_id: Option<&str>, trigger: &str) -> DiagResult {
        let toggles = snapshot::toggle_values(self.params);
        let tmux = self.tmux_log();
        match Snapshot::new(
            toggles,
            None,
            snapshot_id,
            trigger,
            tmux.as_deref(),
            &self.device(),
        ) {
            Some(snapshot) => self.road_viewer().send_snapshot(&snapshot),
            None => DiagResult {
                error: "invalid_snapshot_trigger".into(),
                ..DiagResult::default()
            },
        }
    }
}
pub fn new_id() -> String {
    uuid::Uuid::new_v4().simple().to_string()
}

#[cfg(test)]
#[path = "upload_tests.rs"]
mod tests;
