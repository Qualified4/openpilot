//! Atomic optional-model status with the original one-second progress throttle.
use super::Error;
use crate::model::Manifest;
use serde::{Deserialize, Serialize};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Checking,
    Downloading,
    Verifying,
    Ready,
    WaitingForIgnition,
    Compiling,
    Compiled,
    Error,
    WaitingForNetwork,
    Installing,
    Installed,
}

#[derive(Serialize, Deserialize)]
pub struct Status {
    schema_version: u32,
    pub state: Phase,
    pub started_at: f64,
    pub updated_at: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub model_id: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sha256: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub downloaded_bytes: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub total_bytes: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retry_count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retry_in_seconds: Option<u32>,
    /// Kernel boot the status was written in, so a reader can tell a
    /// previous boot's state apart. Absent in older files.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub boot_id: Option<String>,
}

const BOOT_ID: &str = "/proc/sys/kernel/random/boot_id";

/// The trimmed contents of `path`, or `None` when unreadable or blank.
fn boot_id_from(path: &Path) -> Option<String> {
    let text = fs::read_to_string(path).ok()?;
    let text = text.trim();
    (!text.is_empty()).then(|| text.to_owned())
}

pub fn read(cache: &Path) -> Option<Status> {
    let bytes = fs::read(cache.join("status.json")).ok()?;
    let value: Status = serde_json::from_slice(&bytes).ok()?;
    (value.schema_version == 1).then_some(value)
}

pub struct Values<'a> {
    pub model: Option<&'a Manifest>,
    pub downloaded: Option<u64>,
    pub detail: Option<&'a str>,
}

#[derive(Default)]
pub struct Extra {
    pub error_code: Option<&'static str>,
    pub retry_count: Option<u32>,
    pub retry_in_seconds: Option<u32>,
}

pub fn write(
    cache: &Path,
    phase: Phase,
    values: Values<'_>,
    now: f64,
    started: Option<f64>,
) -> Result<Status, Error> {
    write_extended(cache, phase, values, now, started, Extra::default())
}

pub fn write_extended(
    cache: &Path,
    phase: Phase,
    values: Values<'_>,
    now: f64,
    started: Option<f64>,
    extra: Extra,
) -> Result<Status, Error> {
    let started_at = started.unwrap_or_else(|| {
        read(cache)
            .filter(|previous| previous.state == phase && previous.started_at != 0.0)
            .map_or(now, |previous| previous.started_at)
    });
    let value = Status {
        schema_version: 1,
        state: phase,
        started_at,
        updated_at: now,
        model_id: values.model.map(|model| model.model_id.clone()),
        sha256: values.model.map(|model| model.sha256.clone()),
        downloaded_bytes: values.downloaded,
        total_bytes: values.model.map(|model| model.size),
        detail: values.detail.map(str::to_owned),
        error_code: extra.error_code.map(str::to_owned),
        retry_count: extra.retry_count,
        retry_in_seconds: extra.retry_in_seconds,
        boot_id: boot_id_from(Path::new(BOOT_ID)),
    };
    fs::create_dir_all(cache)?;
    let mut staging = tempfile::Builder::new()
        .prefix(".status-")
        .suffix(".json")
        .tempfile_in(cache)?;
    serde_json::to_writer(&mut staging, &value)?;
    staging.write_all(b"\n")?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(cache.join("status.json"))
        .map_err(|error| error.error)?;
    Ok(value)
}

pub struct Reporter {
    cache: PathBuf,
    last_write: Duration,
    started_at: f64,
}
impl Reporter {
    #[must_use]
    pub fn new(cache: &Path, wall_time: f64) -> Self {
        Self {
            cache: cache.to_path_buf(),
            last_write: Duration::ZERO,
            started_at: wall_time,
        }
    }

    pub fn error(
        &mut self,
        phase: Phase,
        values: Values<'_>,
        class: super::delivery_error::Classification,
        attempt: u32,
        delay: u32,
        wall_time: f64,
    ) -> Result<Status, Error> {
        self.started_at = wall_time;
        write_extended(
            &self.cache,
            phase,
            values,
            wall_time,
            Some(wall_time),
            Extra {
                error_code: Some(class.code),
                retry_count: Some(attempt),
                retry_in_seconds: Some(delay),
            },
        )
    }

    pub fn update(
        &mut self,
        phase: Phase,
        values: Values<'_>,
        force: bool,
        monotonic: Duration,
        wall_time: f64,
    ) -> Result<Option<Status>, Error> {
        if !force && monotonic.saturating_sub(self.last_write) < Duration::from_secs(1) {
            return Ok(None);
        }
        self.last_write = monotonic;
        if phase != Phase::Downloading {
            self.started_at = wall_time;
        }
        write(&self.cache, phase, values, wall_time, Some(self.started_at)).map(Some)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boot_id_is_trimmed_and_blank_or_missing_is_unknown() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("boot_id");
        assert_eq!(boot_id_from(&path), None);
        fs::write(&path, " \n").unwrap();
        assert_eq!(boot_id_from(&path), None);
        fs::write(&path, "abc-123\n").unwrap();
        assert_eq!(boot_id_from(&path).as_deref(), Some("abc-123"));
    }

    #[test]
    fn status_records_this_boot_and_reads_files_without_one() {
        let dir = tempfile::tempdir().unwrap();
        let written = write(
            dir.path(),
            Phase::Error,
            Values {
                model: None,
                downloaded: None,
                detail: Some("x"),
            },
            10.0,
            None,
        )
        .unwrap();
        assert_eq!(written.boot_id, boot_id_from(Path::new(BOOT_ID)));
        let stored = read(dir.path()).unwrap();
        assert_eq!(stored.boot_id, written.boot_id);

        // A status.json from before boot_id existed still reads.
        fs::write(
            dir.path().join("status.json"),
            r#"{"schema_version":1,"state":"error","started_at":1.0,"updated_at":2.0,"detail":"old"}"#,
        )
        .unwrap();
        let legacy = read(dir.path()).unwrap();
        assert_eq!((legacy.state, legacy.boot_id), (Phase::Error, None));
    }
}
