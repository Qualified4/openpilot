//! USB eGPU delivery and recovery status.
use serde::Serialize;
use serde_json::{json, Value};
use std::{fs, io::Read, path::Path};
pub const RECOVERY_STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Badge {
    pub text: String,
    pub style: String,
}
impl Badge {
    fn new(text: impl Into<String>, style: &str) -> Self {
        Self {
            text: text.into(),
            style: style.into(),
        }
    }
}
fn numeric(value: &Value) -> Option<f64> {
    value
        .as_f64()
        .or_else(|| value.as_bool().map(|value| if value { 1. } else { 0. }))
}
pub fn read_json(path: &Path) -> Value {
    fs::read(path)
        .ok()
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({}))
}
/// Written within the last 3 s. Callers sample `now` before reading, so a
/// concurrent atomic replacement can carry a timestamp up to that read later
/// than `now` (carrot d3268a253); such a report is fresh, not stale. Status
/// files live in /dev/shm, so no earlier boot's clock can appear here.
pub fn fresh(value: &Value, now: f64) -> bool {
    numeric(&value["updated"]).is_some_and(|updated| (-1. ..3.).contains(&(now - updated)))
}
/// A recovery report is a few hundred bytes.
pub const MAX_RECOVERY_BYTES: u64 = 8 << 10;
/// The report's bytes, or none when it is larger than that or not a regular
/// file. Never follows a link, waits on a pipe or reads past the limit, so the
/// UI thread can call it.
#[must_use]
pub fn read_recovery_bytes(path: &Path) -> Option<Vec<u8>> {
    use rustix::fs::{open, Mode, OFlags};
    let flags = OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::NONBLOCK | OFlags::CLOEXEC;
    let file = fs::File::from(open(path, flags, Mode::empty()).ok()?);
    let metadata = file.metadata().ok()?;
    if !metadata.is_file() || metadata.len() > MAX_RECOVERY_BYTES {
        return None;
    }
    let mut bytes = Vec::new();
    // It may still grow after the size check.
    file.take(MAX_RECOVERY_BYTES + 1)
        .read_to_end(&mut bytes)
        .ok()?;
    (bytes.len() as u64 <= MAX_RECOVERY_BYTES).then_some(bytes)
}
fn read_fresh_recovery(path: &Path, now: f64) -> Value {
    read_recovery_bytes(path)
        .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
        .filter(|value| value.is_object() && fresh(value, now))
        .unwrap_or_else(|| json!({}))
}
pub fn read_recovery(path: &Path, now: f64) -> Value {
    let value = read_fresh_recovery(path, now);
    if matches!(
        value["state"].as_str(),
        Some("waiting" | "recovering" | "ready" | "stopped")
    ) {
        value
    } else {
        json!({})
    }
}
/// Percent of the eGPU start in progress, with the time drivingd reported it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StartupProgress {
    pub percent: u8,
    pub updated: f64,
}
impl StartupProgress {
    /// The same 3 s as `fresh`, counted from the report and not from its read.
    #[must_use]
    pub fn fresh(&self, now: f64) -> bool {
        (-1. ..3.).contains(&(now - self.updated))
    }
}
/// 100 right after the handover; none between attempts, after a stop, from an
/// older build or from a stale report.
#[must_use]
pub fn read_startup_progress(path: &Path, now: f64) -> Option<StartupProgress> {
    let value = read_fresh_recovery(path, now);
    let percent = u8::try_from(value["progress"].as_u64()?).ok()?;
    (percent <= 100).then_some(StartupProgress {
        percent,
        updated: numeric(&value["updated"])?,
    })
}
pub fn read_delivery(cache: &Path) -> Value {
    let value = read_json(&cache.join("status.json"));
    if numeric(&value["schema_version"]) == Some(1.)
        && matches!(
            value["state"].as_str(),
            Some(
                "checking"
                    | "downloading"
                    | "verifying"
                    | "ready"
                    | "waiting_for_ignition"
                    | "compiling"
                    | "compiled"
                    | "error"
                    | "waiting_for_network"
                    | "installing"
                    | "installed"
            )
        )
    {
        value
    } else {
        json!({})
    }
}
pub fn recovery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting" | "recovering" => Badge::new("eGPU RETRY", "loading"),
        "ready" => Badge::new("eGPU READY", "ready"),
        "stopped" => Badge::new("eGPU ERROR", "error"),
        _ => return None,
    })
}
pub fn delivery_badge(value: &Value) -> Option<Badge> {
    Some(match value["state"].as_str()? {
        "waiting_for_network" => Badge::new(
            if value["error_code"] == "clock" {
                "eGPU CLOCK"
            } else {
                "eGPU NET"
            },
            "loading",
        ),
        "downloading" | "verifying" | "installing" => Badge::new("eGPU SETUP", "loading"),
        "installed" => Badge::new("eGPU NEXT", "ready"),
        "error" => Badge::new(
            if value["error_code"] == "rejected" {
                "eGPU FILE"
            } else {
                "eGPU ERROR"
            },
            "error",
        ),
        _ => return None,
    })
}
#[cfg(test)]
mod freshness_tests {
    use super::fresh;
    use serde_json::json;

    #[test]
    fn a_report_written_after_the_reader_sampled_its_clock_is_fresh() {
        // carrot d3268a253: the read follows the clock sample, so `updated`
        // can be slightly newer than `now`.
        assert!(fresh(&json!({"updated": 100.2}), 100.));
        assert!(fresh(&json!({"updated": 100.}), 102.9));
        assert!(!fresh(&json!({"updated": 100.}), 103.));
        assert!(!fresh(&json!({"updated": 105.}), 100.));
        assert!(!fresh(&json!({}), 100.));
    }
}
#[cfg(test)]
mod startup_progress_tests {
    use super::*;

    #[test]
    fn only_a_fresh_whole_percent_is_shown() {
        let file = tempfile::NamedTempFile::new().unwrap();
        let at = |progress: Value, now: f64| {
            let report = json!({"state": "recovering", "updated": 50., "progress": progress});
            fs::write(file.path(), report.to_string()).unwrap();
            read_startup_progress(file.path(), now).map(|progress| progress.percent)
        };
        assert_eq!(at(json!(64), 51.), Some(64));
        assert_eq!(at(json!(100), 51.), Some(100));
        // An earlier drivingd's report is stale three seconds after it stopped.
        assert_eq!(at(json!(64), 53.), None);
        for odd in [json!(null), json!(101), json!(-1), json!(6.4), json!("64")] {
            assert_eq!(at(odd, 51.), None);
        }
        fs::write(file.path(), r#"{"state":"recovering","updated":50}"#).unwrap();
        assert_eq!(read_startup_progress(file.path(), 51.), None);
        assert_eq!(read_startup_progress(Path::new("/absent"), 51.), None);
    }

    #[test]
    fn oversized_linked_and_special_reports_are_refused_without_waiting() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("report.json");
        let report = r#"{"state":"recovering","updated":50,"progress":64}"#;
        let limit = usize::try_from(MAX_RECOVERY_BYTES).unwrap();
        let shown = |path: &Path| {
            (
                read_startup_progress(path, 51.).map(|progress| progress.percent),
                read_recovery(path, 51.)["state"].as_str().is_some(),
            )
        };
        // Valid JSON on both sides of the limit: only the size differs.
        fs::write(&path, format!("{report:<limit$}")).unwrap();
        assert_eq!(shown(&path), (Some(64), true));
        fs::write(&path, format!("{report:<0$}", limit + 1)).unwrap();
        assert_eq!(shown(&path), (None, false));

        fs::write(&path, report).unwrap();
        let link = root.path().join("link.json");
        std::os::unix::fs::symlink(&path, &link).unwrap();
        assert_eq!(shown(&link), (None, false));
        let pipe = root.path().join("pipe.json");
        rustix::fs::mknodat(
            rustix::fs::CWD,
            &pipe,
            rustix::fs::FileType::Fifo,
            rustix::fs::Mode::RUSR | rustix::fs::Mode::WUSR,
            0,
        )
        .unwrap();
        assert_eq!(shown(&pipe), (None, false));
        assert_eq!(shown(root.path()), (None, false));
    }
}
