//! Health-verified update trial readiness gate for the native manager.
//!
//! Signals the launcher once initialization has completed, `hardwared` is
//! publishing valid recent `deviceState` (even at ~1.33 Hz when disconnected
//! from a vehicle harness / NOBOARD), every required core offroad process has
//! stayed alive with an unchanged PID for the continuous hold window, and
//! `openpilot-ui` has rendered its first frame with a matching PID.
use crate::Error;
use openpilot_process_supervision::ProcessState;
use std::{
    collections::{BTreeMap, VecDeque},
    fs,
    io::Write,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

pub const TRIAL_READY_ENV: &str = "CARROT_TRIAL_READY_FILE";
pub const UI_READY_ENV: &str = "CARROT_UI_READY_FILE";
pub const DEFAULT_HOLD_DURATION: Duration = Duration::from_secs(10);

pub const CORE_TRIAL_PROCESSES: &[&str] =
    &["ui", "hardwared", "pandad", "cweb_push", "carrot_server"];

#[derive(Debug)]
pub struct TrialHealth {
    ready_file: Option<PathBuf>,
    ui_ready_file: Option<PathBuf>,
    hold_duration: Duration,
    boot_lock_released: bool,
    stable_since: Option<Instant>,
    observed_pids: BTreeMap<String, i32>,
    ready_written: bool,
    diagnostics: Diagnostics,
}

/// Timeline of the gate, so a timed-out trial names when and why the hold
/// window last restarted, not only the condition seen at the deadline.
#[derive(Debug, Default)]
struct Diagnostics {
    start: Option<Instant>,
    holds: u32,
    resets: u32,
    last_reset: Option<(String, u64)>,
    last_kind: String,
    history: VecDeque<String>,
}

impl Diagnostics {
    fn seconds(&self, now: Instant) -> u64 {
        self.start
            .map_or(0, |start| now.saturating_duration_since(start).as_secs())
    }

    fn reset(&mut self, now: Instant, reason: &str) {
        self.resets += 1;
        self.last_reset = Some((
            reason.chars().take(RESET_REASON_LIMIT).collect(),
            self.seconds(now),
        ));
    }

    /// `t=NNs <state> | last reset <reason> @t=NNs | holds H resets R`.
    fn summary(&self, now: Instant, unmet: &str) -> String {
        let mut text = format!("t={}s {unmet}", self.seconds(now));
        if let Some((reason, at)) = &self.last_reset {
            text.push_str(&format!(" | last reset {reason} @t={at}s"));
        }
        text.push_str(&format!(" | holds {} resets {}", self.holds, self.resets));
        text
    }

    /// Appends one line when the kind of state changes; returns whether it did.
    fn transition(
        &mut self,
        now: Instant,
        state: &str,
        required: &[String],
        states: &[ProcessState],
    ) -> bool {
        let kind = if state.starts_with(HOLDING) {
            HOLDING.to_owned()
        } else {
            state.to_owned()
        };
        if kind == self.last_kind {
            return false;
        }
        self.last_kind = kind;
        let pids = required
            .iter()
            .map(|name| {
                let pid = states
                    .iter()
                    .find(|state| state.name == *name)
                    .filter(|state| state.running)
                    .map_or_else(|| "-".to_owned(), |state| state.pid.to_string());
                format!("{name}={pid}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let line = format_unmet(&format!("t={}s {state} | {pids}", self.seconds(now)));
        if self.history.len() == HISTORY_LINES {
            self.history.pop_front();
        }
        self.history.push_back(line);
        true
    }
}

const HOLDING: &str = "holding stable";
const RESET_REASON_LIMIT: usize = 48;
/// Lines kept in `trial-history`, oldest first.
pub const HISTORY_LINES: usize = 20;

impl Default for TrialHealth {
    fn default() -> Self {
        Self::new(None, None, DEFAULT_HOLD_DURATION)
    }
}

impl TrialHealth {
    pub fn new(
        ready_file: Option<PathBuf>,
        ui_ready_file: Option<PathBuf>,
        hold_duration: Duration,
    ) -> Self {
        Self {
            ready_file,
            ui_ready_file,
            hold_duration,
            boot_lock_released: false,
            stable_since: None,
            observed_pids: BTreeMap::new(),
            ready_written: false,
            diagnostics: Diagnostics::default(),
        }
    }

    pub fn from_env() -> Self {
        let ready_file = std::env::var_os(TRIAL_READY_ENV)
            .filter(|value| !value.is_empty())
            .map(PathBuf::from);
        // Remove the manager-only trial file env so child processes cannot write it.
        // Keep CARROT_UI_READY_FILE in the environment so openpilot-ui inherits it.
        std::env::remove_var(TRIAL_READY_ENV);
        let ui_ready_file = std::env::var_os(UI_READY_ENV)
            .filter(|value| !value.is_empty())
            .map(PathBuf::from);
        Self::new(ready_file, ui_ready_file, DEFAULT_HOLD_DURATION)
    }

    pub fn mark_boot_lock_released(&mut self) {
        self.boot_lock_released = true;
    }

    pub fn is_committed(&self) -> bool {
        self.ready_written
    }

    fn revoke_and_reset(&mut self, ready_path: &Path, now: Instant, reason: &str) {
        if self.ready_written {
            let _ = fs::remove_file(ready_path);
            self.ready_written = false;
        }
        if self.stable_since.is_some() {
            self.diagnostics.reset(now, reason);
        }
        self.stable_since = None;
        self.observed_pids.clear();
    }

    pub fn observe(
        &mut self,
        now: Instant,
        device_state_recent: bool,
        required: &[String],
        states: &[ProcessState],
    ) -> Result<bool, Error> {
        let Some(ready_path) = self.ready_file.clone() else {
            return Ok(false);
        };
        self.diagnostics.start.get_or_insert(now);
        let committed = self.ready_written;
        let (result, unmet) =
            match self.step(&ready_path, now, device_state_recent, required, states) {
                Ok(Some(unmet)) => (Ok(false), Some(unmet)),
                Ok(None) => (Ok(!committed && self.ready_written), None),
                Err(error) => {
                    let unmet = format!("commit error: {error}");
                    (Err(error), Some(unmet))
                }
            };
        let state = unmet.as_deref().unwrap_or("ready");
        if self.diagnostics.transition(now, state, required, states) {
            write_history(&ready_path, &self.diagnostics.history);
        }
        let summary = unmet.map(|unmet| self.diagnostics.summary(now, &unmet));
        record_unmet(&ready_path, summary.as_deref());
        result
    }

    /// Advances the gate; `Some` names the condition still unmet, `None`
    /// means readiness is (or already was) committed.
    fn step(
        &mut self,
        ready_path: &Path,
        now: Instant,
        device_state_recent: bool,
        required: &[String],
        states: &[ProcessState],
    ) -> Result<Option<String>, Error> {
        let unmet = if !self.boot_lock_released {
            Some("boot lock not released".to_owned())
        } else if !device_state_recent {
            Some("deviceState not recent".to_owned())
        } else if required.is_empty() {
            Some("no required processes".to_owned())
        } else {
            None
        };
        if let Some(unmet) = unmet {
            self.revoke_and_reset(ready_path, now, &unmet);
            return Ok(Some(unmet));
        }

        let mut current_pids = BTreeMap::new();
        for name in required {
            let Some(state) = states.iter().find(|state| state.name == *name) else {
                let unmet = format!("{name} not started");
                self.revoke_and_reset(ready_path, now, &unmet);
                return Ok(Some(unmet));
            };
            if !state.running || !state.should_be_running || state.pid <= 0 {
                let unmet = format!(
                    "{name} not running (pid {}, exit {})",
                    state.pid, state.exit_code
                );
                self.revoke_and_reset(ready_path, now, &unmet);
                return Ok(Some(unmet));
            }
            current_pids.insert(name.clone(), state.pid);
        }

        if let Some(ui_path) = self.ui_ready_file.as_deref() {
            let ui_pid = current_pids.get("ui").copied();
            if !ui_ready_valid(ui_path, ui_pid) {
                let unmet = format!("UI first frame missing (ui pid {})", ui_pid.unwrap_or(0));
                self.revoke_and_reset(ready_path, now, &unmet);
                return Ok(Some(unmet));
            }
        }

        if self.observed_pids != current_pids {
            // A process started or restarted with a new PID: revoke any prior
            // readiness marker and restart the continuous hold window.
            let unmet = format!(
                "unstable: {}",
                restarted(&self.observed_pids, &current_pids)
            );
            self.revoke_and_reset(ready_path, now, &unmet);
            self.observed_pids = current_pids;
            self.stable_since = Some(now);
            self.diagnostics.holds += 1;
            return Ok(Some(unmet));
        }

        if self.ready_written {
            return Ok(None);
        }

        let since = *self.stable_since.get_or_insert(now);
        let held = now.saturating_duration_since(since);
        if held < self.hold_duration {
            return Ok(Some(format!(
                "{HOLDING} {}s of {}s",
                held.as_secs(),
                self.hold_duration.as_secs()
            )));
        }

        write_ready_atomic(
            ready_path,
            std::process::id(),
            current_pids.get("ui").copied(),
        )?;
        self.ready_written = true;
        Ok(None)
    }
}

/// Where the manager leaves the last unmet readiness condition, beside the
/// trial-ready file, so the launcher can name it when the trial times out.
pub fn unmet_path(ready_path: &Path) -> PathBuf {
    ready_path.with_file_name("trial-unmet")
}

/// Upper bound of a recorded unmet condition, so the rollback reason keeps it.
pub const UNMET_LIMIT: usize = 160;

/// Where the manager keeps the gate's last [`HISTORY_LINES`] state changes,
/// beside the trial-ready file, so the launcher can keep them on a rollback.
pub fn history_path(ready_path: &Path) -> PathBuf {
    ready_path.with_file_name("trial-history")
}

fn write_history(ready_path: &Path, history: &VecDeque<String>) {
    let mut text = String::new();
    for line in history {
        text.push_str(line);
        text.push('\n');
    }
    let _ = write_atomic(&history_path(ready_path), text.as_bytes());
}

fn record_unmet(ready_path: &Path, unmet: Option<&str>) {
    let path = unmet_path(ready_path);
    let Some(unmet) = unmet else {
        let _ = fs::remove_file(path);
        return;
    };
    let text = format_unmet(unmet);
    if fs::read_to_string(&path).is_ok_and(|old| old == text) {
        return;
    }
    // Replaced whole, so a launcher reading it at the deadline never sees a
    // truncated or empty condition.
    let _ = write_atomic(&path, text.as_bytes());
}

fn write_atomic(path: &Path, contents: &[u8]) -> Result<(), Error> {
    let parent = path
        .parent()
        .ok_or(Error::Contract("trial unmet path has no parent"))?;
    let mut temp = tempfile::NamedTempFile::new_in(parent)?;
    temp.write_all(contents)?;
    temp.persist(path).map_err(|error| error.error)?;
    Ok(())
}

/// One printable line of at most [`UNMET_LIMIT`] characters.
pub fn format_unmet(unmet: &str) -> String {
    unmet
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .take(UNMET_LIMIT)
        .collect()
}

/// The processes that appeared or changed PID, as `name pid old->new`.
fn restarted(before: &BTreeMap<String, i32>, after: &BTreeMap<String, i32>) -> String {
    after
        .iter()
        .filter(|(name, pid)| before.get(*name) != Some(pid))
        .map(|(name, pid)| match before.get(name) {
            Some(old) => format!("{name} pid {old}->{pid}"),
            None => format!("{name} pid {pid}"),
        })
        .collect::<Vec<_>>()
        .join(", ")
}

fn ui_ready_valid(path: &Path, expected_pid: Option<i32>) -> bool {
    let Some(expected_pid) = expected_pid.filter(|&pid| pid > 0) else {
        return false;
    };
    if !path.is_file() {
        return false;
    }
    let Ok(text) = fs::read_to_string(path) else {
        return false;
    };
    let Some(value) = text.trim().strip_prefix("pid=") else {
        return false;
    };
    let Ok(parsed_pid) = value.parse::<u32>() else {
        return false;
    };
    i32::try_from(parsed_pid).ok() == Some(expected_pid)
}

fn write_ready_atomic(path: &Path, pid: u32, ui_pid: Option<i32>) -> Result<(), Error> {
    let parent = path
        .parent()
        .ok_or(Error::Contract("trial ready path has no parent"))?;
    let mut temp = tempfile::NamedTempFile::new_in(parent)?;
    writeln!(temp, "pid={pid}")?;
    if let Some(ui_pid) = ui_pid.filter(|&p| p > 0) {
        writeln!(temp, "ui_pid={ui_pid}")?;
    }
    temp.as_file().sync_all()?;
    temp.persist(path).map_err(|error| error.error)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn proc_state(name: &str, pid: i32, running: bool) -> ProcessState {
        ProcessState {
            name: name.into(),
            pid,
            running,
            should_be_running: true,
            exit_code: 0,
        }
    }

    fn core_required() -> Vec<String> {
        CORE_TRIAL_PROCESSES.iter().map(|s| (*s).into()).collect()
    }

    fn healthy_states(ui_pid: i32) -> Vec<ProcessState> {
        vec![
            proc_state("ui", ui_pid, true),
            proc_state("hardwared", 102, true),
            proc_state("pandad", 103, true),
            proc_state("cweb_push", 104, true),
            proc_state("carrot_server", 105, true),
        ]
    }

    #[test]
    fn writes_trial_ready_after_all_four_conditions_hold_for_10s() {
        let dir = tempfile::tempdir().unwrap();
        let ready = dir.path().join("trial-ready");
        let ui_ready = dir.path().join("ui-first-frame");
        fs::write(&ui_ready, "pid=101\n").unwrap();

        let mut health =
            TrialHealth::new(Some(ready.clone()), Some(ui_ready), Duration::from_secs(10));
        let required = core_required();
        let states = healthy_states(101);
        let t0 = Instant::now();

        // Condition (a): before initialize_main / boot lock release, never writes.
        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert!(!health
            .observe(t0 + Duration::from_secs(15), true, &required, &states)
            .unwrap());
        assert!(!ready.exists());

        health.mark_boot_lock_released();

        // Condition (b): missing recent deviceState blocks readiness.
        assert!(!health
            .observe(t0 + Duration::from_secs(16), false, &required, &states)
            .unwrap());
        assert!(!ready.exists());

        // Start stable hold at t = 20s (low-frequency recent deviceState passes).
        let hold_start = t0 + Duration::from_secs(20);
        assert!(!health
            .observe(hold_start, true, &required, &states)
            .unwrap());
        assert!(!health
            .observe(
                hold_start + Duration::from_secs(9),
                true,
                &required,
                &states
            )
            .unwrap());
        assert!(!ready.exists());

        // At 10s continuous hold, writes once atomically.
        assert!(health
            .observe(
                hold_start + Duration::from_secs(10),
                true,
                &required,
                &states
            )
            .unwrap());
        assert!(ready.is_file());
        assert_eq!(
            fs::read_to_string(&ready).unwrap(),
            format!("pid={}\nui_pid=101\n", std::process::id())
        );

        // Subsequent healthy observations keep the file without rewriting.
        assert!(!health
            .observe(
                hold_start + Duration::from_secs(12),
                true,
                &required,
                &states
            )
            .unwrap());
        assert!(ready.is_file());
    }

    #[test]
    fn revokes_trial_ready_if_ui_crashes_after_ready_written() {
        let dir = tempfile::tempdir().unwrap();
        let ready = dir.path().join("trial-ready");
        let ui_ready = dir.path().join("ui-first-frame");
        fs::write(&ui_ready, "pid=101\n").unwrap();

        let mut health = TrialHealth::new(
            Some(ready.clone()),
            Some(ui_ready.clone()),
            Duration::from_secs(10),
        );
        health.mark_boot_lock_released();
        let required = core_required();
        let t0 = Instant::now();

        assert!(!health
            .observe(t0, true, &required, &healthy_states(101))
            .unwrap());
        assert!(health
            .observe(
                t0 + Duration::from_secs(10),
                true,
                &required,
                &healthy_states(101)
            )
            .unwrap());
        assert!(ready.is_file());

        // UI dies and restarts with new PID 202 before confirm_trial finishes.
        fs::write(&ui_ready, "pid=202\n").unwrap();
        assert!(!health
            .observe(
                t0 + Duration::from_secs(11),
                true,
                &required,
                &healthy_states(202)
            )
            .unwrap());
        assert!(
            !ready.exists(),
            "trial-ready must be unlinked immediately when UI restarts"
        );
        assert!(!health.is_committed());

        // Must earn a fresh 10s hold with the new PID.
        assert!(!health
            .observe(
                t0 + Duration::from_secs(20),
                true,
                &required,
                &healthy_states(202)
            )
            .unwrap());
        assert!(!ready.exists());
        assert!(health
            .observe(
                t0 + Duration::from_secs(21),
                true,
                &required,
                &healthy_states(202)
            )
            .unwrap());
        assert!(ready.is_file());
    }

    #[test]
    fn rejects_missing_malformed_or_mismatched_ui_pid_marker() {
        let dir = tempfile::tempdir().unwrap();
        let ready = dir.path().join("trial-ready");
        let ui_ready = dir.path().join("ui-first-frame");

        let mut health = TrialHealth::new(
            Some(ready.clone()),
            Some(ui_ready.clone()),
            Duration::from_secs(10),
        );
        health.mark_boot_lock_released();
        let required = core_required();
        let states = healthy_states(101);
        let t0 = Instant::now();

        // Missing file, empty file, missing pid=, unparseable pid=, multi-line junk, wrong pid: all must fail.
        for (idx, content) in [
            None,
            Some(""),
            Some("ready=1\n"),
            Some("pid=notanumber\n"),
            Some("pid=bad\npid=101\n"),
            Some("junk\npid=101\n"),
            Some("pid=101\nextra\n"),
            Some("pid=99\n"),
        ]
        .into_iter()
        .enumerate()
        {
            if let Some(body) = content {
                fs::write(&ui_ready, body).unwrap();
            }
            let ts = t0 + Duration::from_secs((idx as u64) * 15);
            assert!(!health.observe(ts, true, &required, &states).unwrap());
            assert!(!ready.exists(), "case {idx} must not pass");
        }

        // Valid matching PID starts the 10s hold window.
        fs::write(&ui_ready, "pid=101\n").unwrap();
        let start = t0 + Duration::from_secs(100);
        assert!(!health.observe(start, true, &required, &states).unwrap());
        assert!(health
            .observe(start + Duration::from_secs(10), true, &required, &states)
            .unwrap());
        assert!(ready.is_file());
    }

    #[test]
    fn records_the_last_unmet_condition_for_a_timed_out_trial() {
        let dir = tempfile::tempdir().unwrap();
        let ready = dir.path().join("trial-ready");
        let ui_ready = dir.path().join("ui-first-frame");
        let unmet = unmet_path(&ready);
        let read = || fs::read_to_string(&unmet).unwrap();
        let mut health = TrialHealth::new(
            Some(ready.clone()),
            Some(ui_ready.clone()),
            Duration::from_secs(10),
        );
        let required = core_required();
        let mut states = healthy_states(101);
        let t0 = Instant::now();

        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert_eq!(read(), "t=0s boot lock not released | holds 0 resets 0");
        health.mark_boot_lock_released();
        assert!(!health.observe(t0, false, &required, &states).unwrap());
        assert_eq!(read(), "t=0s deviceState not recent | holds 0 resets 0");
        states[2].running = false;
        states[2].exit_code = -9;
        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert_eq!(
            read(),
            "t=0s pandad not running (pid 103, exit -9) | holds 0 resets 0"
        );
        states.remove(2);
        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert_eq!(read(), "t=0s pandad not started | holds 0 resets 0");
        let states = healthy_states(101);
        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert_eq!(
            read(),
            "t=0s UI first frame missing (ui pid 101) | holds 0 resets 0"
        );
        fs::write(&ui_ready, "pid=101\n").unwrap();
        assert!(!health.observe(t0, true, &required, &states).unwrap());
        assert!(read().starts_with("t=0s unstable: carrot_server pid 105, cweb_push pid 104"));
        assert!(read().ends_with(" | holds 1 resets 0"));
        let mut restarted = states.clone();
        restarted[1].pid = 202;
        let t1 = t0 + Duration::from_secs(3);
        assert!(!health.observe(t1, true, &required, &restarted).unwrap());
        assert_eq!(
            read(),
            "t=3s unstable: hardwared pid 102->202 | last reset unstable: hardwared pid 102->202 @t=3s | holds 2 resets 1"
        );
        assert!(!health
            .observe(t1 + Duration::from_secs(4), true, &required, &restarted)
            .unwrap());
        assert_eq!(
            read(),
            "t=7s holding stable 4s of 10s | last reset unstable: hardwared pid 102->202 @t=3s | holds 2 resets 1"
        );
        assert!(health
            .observe(t1 + Duration::from_secs(10), true, &required, &restarted)
            .unwrap());
        assert!(
            !unmet.exists(),
            "a committed trial leaves no unmet condition"
        );
        let mut left: Vec<_> = fs::read_dir(dir.path())
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(
            left,
            ["trial-history", "trial-ready", "ui-first-frame"],
            "no temporary files remain"
        );
        assert!(!health
            .observe(t1 + Duration::from_secs(11), true, &required, &restarted)
            .unwrap());

        let long = format!("x\n{}", "y".repeat(400));
        let line = format_unmet(&long);
        assert_eq!(line.chars().count(), UNMET_LIMIT);
        assert!(line.starts_with("x y"));
    }

    #[test]
    fn keeps_a_timeline_that_names_each_hold_restart() {
        let dir = tempfile::tempdir().unwrap();
        let ready = dir.path().join("trial-ready");
        let ui_ready = dir.path().join("ui-first-frame");
        fs::write(&ui_ready, "pid=101\n").unwrap();
        let unmet = unmet_path(&ready);
        let read = || fs::read_to_string(&unmet).unwrap();
        let mut health =
            TrialHealth::new(Some(ready.clone()), Some(ui_ready), Duration::from_secs(10));
        health.mark_boot_lock_released();
        let required = core_required();
        let states = healthy_states(101);
        let t0 = Instant::now();
        let at = |s: u64| t0 + Duration::from_secs(s);

        // deviceState flaps every 8s: the hold never finishes, and each
        // restart is counted and named with the second it happened.
        for cycle in 0..6u64 {
            let base = cycle * 9;
            assert!(!health.observe(at(base), true, &required, &states).unwrap());
            assert!(!health
                .observe(at(base + 8), true, &required, &states)
                .unwrap());
            assert!(read().starts_with(&format!("t={}s holding stable 8s of 10s", base + 8)));
            assert!(!health
                .observe(
                    at(base + 9) - Duration::from_millis(500),
                    false,
                    &required,
                    &states
                )
                .unwrap());
        }
        assert!(!health.observe(at(54), true, &required, &states).unwrap());
        assert!(!health.observe(at(54), true, &required, &states).unwrap());
        assert_eq!(
            read(),
            "t=54s holding stable 0s of 10s | last reset deviceState not recent @t=53s | holds 7 resets 6"
        );

        let history = fs::read_to_string(history_path(&ready)).unwrap();
        let lines: Vec<_> = history.lines().collect();
        assert_eq!(lines.len(), HISTORY_LINES, "bounded to the newest lines");
        assert_eq!(
            lines.last().copied(),
            Some("t=54s holding stable 0s of 10s | ui=101 hardwared=102 pandad=103 cweb_push=104 carrot_server=105")
        );
        assert!(lines.contains(&"t=53s deviceState not recent | ui=101 hardwared=102 pandad=103 cweb_push=104 carrot_server=105"));
        assert!(lines.iter().all(|line| line.chars().count() <= UNMET_LIMIT));
    }
}
