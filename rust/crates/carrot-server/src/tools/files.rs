use super::{
    context::{Context, Reply},
    runner::Failure,
};
use crate::{
    dashcam::{runtime_state_from_backend, BulkGuard, RuntimeState},
    params::Backend,
    screenrecord::writers::Writers,
    Error, Value,
};
use std::{
    fs,
    path::{Path, PathBuf},
};

/// Why nothing may be deleted now, or the driving state to judge entries by.
fn deletable(context: &Context, params: &Backend) -> Result<RuntimeState, Reply> {
    let engaged = (context.engaged)();
    let state = runtime_state_from_backend(params, engaged);
    let (status, error, code) = if engaged {
        (409, "driving assistance is engaged", "DELETE_ENGAGED")
    } else if state.state_unavailable {
        (
            503,
            "the driving state could not be read",
            "DELETE_STATE_UNKNOWN",
        )
    } else {
        return Ok(state);
    };
    Err(Reply {
        status,
        value: Value::object([
            ("ok", Value::Bool(false)),
            ("error", Value::text(error)),
            ("error_code", Value::text(code)),
        ]),
    })
}

pub(super) fn delete(context: &Context, logs: bool) -> Result<Reply, Failure> {
    let params = match crate::system::fresh::reopen(context.config.params.as_ref())? {
        Some(params) => Backend::native(params, PathBuf::new()),
        None => Backend::memory(PathBuf::new()),
    };
    if let Err(refused) = deletable(context, &params) {
        return Ok(refused);
    }
    context.progress(if logs { "delete logs" } else { "delete videos" }, 1, 1)?;
    let path = if logs {
        &context.config.paths.logs
    } else {
        &context.config.paths.videos
    };
    let mut entries = Vec::new();
    if path.is_dir() {
        for entry in fs::read_dir(path).map_err(|error| crate::state::io_error(error, path))? {
            entries.push(entry.map_err(Error::from)?.path());
        }
    }
    // Both scans run after the listing: whatever starts recording later has a
    // new name, which is not in it.
    let segments = BulkGuard::scan(if logs { &entries } else { &[] });
    let writers = Writers::scan(if logs {
        &[]
    } else {
        std::slice::from_ref(path)
    });
    let (mut deleted, mut skipped, mut failed) = (0usize, 0usize, 0usize);
    let mut refused = None;
    for (index, full) in entries.iter().enumerate() {
        let state = match deletable(context, &params) {
            Ok(state) => state,
            Err(reply) => {
                skipped += entries.len() - index;
                refused = Some(reply);
                break;
            }
        };
        let name = full
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        let Ok(kind) = fs::symlink_metadata(full).map(|metadata| metadata.file_type()) else {
            continue;
        };
        if !logs && (name.starts_with('.') || kind.is_dir()) {
            continue;
        }
        let kept = if logs {
            segments
                .keeps(full, &state)
                .map_err(|error| error.to_string())
        } else {
            Ok(writers.contains(full))
        };
        let result = match kept {
            Ok(true) => {
                skipped += 1;
                context.append(&format!("skipped (recording or locked): {name}"))?;
                continue;
            }
            Ok(false) if kind.is_dir() => fs::remove_dir_all(full),
            Ok(false) if kind.is_file() || kind.is_symlink() => fs::remove_file(full),
            Ok(false) => continue,
            Err(error) => Err(std::io::Error::other(error)),
        };
        match result {
            Ok(()) => {
                deleted += 1;
                context.append(&format!("deleted: {name}"))?;
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => {
                failed += 1;
                context.append(&format!(
                    "delete error: {}",
                    crate::state::io_error(error, full)
                ))?;
            }
        }
    }
    let counts = [
        ("deleted", Value::integer(deleted)),
        ("skipped", Value::integer(skipped)),
        ("failed", Value::integer(failed)),
    ];
    let mut reply = refused.unwrap_or_else(|| {
        if failed == 0 {
            return Reply::ok(Value::object([("ok", Value::Bool(true))]));
        }
        Reply {
            status: 500,
            value: Value::object([
                ("ok", Value::Bool(false)),
                (
                    "error",
                    Value::text(&format!("{failed} could not be deleted")),
                ),
                ("error_code", Value::text("DELETE_INCOMPLETE")),
                ("error_detail", Value::text(&failed.to_string())),
            ]),
        }
    });
    let summary = match (skipped, failed) {
        (_, 1..) => "tools_delete_failed",
        (1.., 0) => "tools_delete_skipped",
        (0, 0) => "tools_delete_done",
    };
    let out = format!(
        "deleted {}: {deleted}, skipped: {skipped}, failed: {failed}",
        if logs { "entries" } else { "files" }
    );
    for (key, value) in [
        ("out", Value::text(&out)),
        ("summary_key", Value::text(summary)),
        ("summary_vars", Value::object(counts.clone())),
    ]
    .into_iter()
    .chain(counts)
    {
        crate::json_fields::set(&mut reply.value, key, value)?;
    }
    Ok(reply)
}
pub(super) fn backup(context: &Context) -> Result<Reply, Failure> {
    let Some(params) = crate::system::fresh::reopen(context.config.params.as_ref())? else {
        return Ok(Reply::error(500, "Params/ParamKeyType not available"));
    };
    context.progress("backup settings", 1, 1)?;
    let backend = crate::params::Backend::native(
        params,
        context
            .config
            .paths
            .history
            .parent()
            .unwrap_or(Path::new("."))
            .into(),
    );
    let values = backend.backup_values()?;
    let count = match &values {
        Value::Object(fields) => fields.len(),
        _ => 0,
    };
    let path = &context.config.paths.backup;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|error| crate::state::io_error(error, parent))?;
    }
    let Value::Object(fields) = &values else {
        return Err(Error::Source("backup values must be a mapping".into()).into());
    };
    let mut encoded = String::from("{\n");
    for (index, (key, value)) in fields.iter().enumerate() {
        if index > 0 {
            encoded.push_str(",\n");
        }
        encoded.push_str("  ");
        encoded.push_str(&crate::state_json::utf8_text(key, "")?);
        encoded.push_str(": ");
        match value {
            Value::Text(points) => encoded.push_str(&crate::state_json::utf8_text(points, "")?),
            value => encoded.push_str(&value.encode().map_err(Error::from)?),
        }
    }
    encoded.push_str("\n}");
    fs::write(path, encoded).map_err(|error| crate::state::io_error(error, path))?;
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        ("out", Value::text(&format!("backup saved ({count} keys)"))),
        ("file", Value::text("/download/params_backup.json")),
    ])))
}
pub(super) fn send_tmux(context: &Context) -> Result<Reply, Failure> {
    context.progress("send tmux", 1, 1)?;
    let params = crate::system::fresh::reopen(context.config.params.as_ref())?
        .ok_or_else(|| Error::Source("Params unavailable".into()))?;
    let state = context
        .config
        .paths
        .history
        .parent()
        .unwrap_or(Path::new("."));
    let mut backend = crate::params::Backend::native(params, state.into());
    backend.put("CarrotException", &Value::text("tmux_send"), None)?;
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        ("out", Value::text("tmux send triggered")),
    ])))
}
pub(super) fn calibration(context: &Context) -> Result<Reply, Failure> {
    context.progress("reset calibration", 1, 1)?;
    let mut messages = Vec::new();
    for path in &context.config.paths.calibration {
        let message = match fs::remove_file(path) {
            Ok(()) => Some(format!("removed {}", path.display())),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
            Err(error) => Some(format!(
                "error removing {}: {}",
                path.display(),
                crate::state::io_error(error, path)
            )),
        };
        if let Some(message) = message {
            context.append(&message)?;
            messages.push(message);
        }
    }
    let output = if context.streaming() || messages.is_empty() {
        "calibration reset".into()
    } else {
        messages.join("\n")
    };
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        ("out", Value::text(&output)),
    ])))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::git_force_sync::tests::context;
    use std::{
        path::PathBuf,
        time::{Duration, SystemTime},
    };

    fn segment(root: &Path, name: &str, files: &[&str], age: u64) -> PathBuf {
        let directory = root.join("logs").join(name);
        fs::create_dir_all(&directory).unwrap();
        for file in files {
            fs::write(directory.join(file), b"data").unwrap();
        }
        let time = SystemTime::now() - Duration::from_secs(age);
        for path in files
            .iter()
            .map(|file| directory.join(file))
            .chain([directory.clone()])
        {
            fs::File::open(path).unwrap().set_modified(time).unwrap();
        }
        directory
    }
    fn count(reply: &Reply, key: &str) -> Option<i64> {
        use num_traits::ToPrimitive;
        reply.value.get(key).int().ok()?.to_i64()
    }

    #[test]
    fn deleting_all_logs_keeps_segments_that_are_being_recorded() {
        let temp = tempfile::tempdir().unwrap();
        let (context, _stop) = context(temp.path(), Some(b"1"), false);
        let params = context.config.params.as_ref().unwrap();
        params.put("CurrentRoute", b"0000042b--0123456789").unwrap();
        let old = segment(temp.path(), "0000042a--0123456789--0", &["rlog.zst"], 900);
        let recording = segment(
            temp.path(),
            "0000042b--0123456789--3",
            &["rlog", "rlog.lock"],
            0,
        );
        // Onroad, an old lock may still belong to a stalled writer.
        let locked = segment(
            temp.path(),
            "00000429--0123456789--0",
            &["rlog", "rlog.lock"],
            900,
        );
        let boot = segment(temp.path(), "boot", &["0000042b--0123456789.zst"], 0);

        let reply = delete(&context, true).unwrap();
        assert!(reply.value.get("ok").truth(), "{:?}", reply.value);
        assert!(!old.exists());
        assert!(!boot.exists());
        assert!(recording.join("rlog").is_file());
        assert!(locked.join("rlog").is_file());
        assert_eq!(count(&reply, "deleted"), Some(2));
        assert_eq!(count(&reply, "skipped"), Some(2));
        assert_eq!(count(&reply, "failed"), Some(0));
    }

    #[test]
    fn a_lock_left_by_a_power_cut_is_deleted_offroad_after_the_window() {
        let temp = tempfile::tempdir().unwrap();
        let (context, _stop) = context(temp.path(), Some(b"0"), false);
        let params = context.config.params.as_ref().unwrap();
        params.put("CurrentRoute", b"0000042b--0123456789").unwrap();
        let files = ["rlog", "rlog.lock"];
        let stale = segment(temp.path(), "0000042a--0123456789--0", &files, 121);
        let closing = segment(temp.path(), "0000042b--0123456789--1", &files, 30);
        // Same route as a segment written seconds ago: not a leftover yet.
        let sibling = segment(temp.path(), "0000042b--0123456789--0", &files, 121);
        let reply = delete(&context, true).unwrap();
        assert!(!stale.exists());
        assert!(closing.exists());
        assert!(sibling.exists());
        assert_eq!(count(&reply, "skipped"), Some(2));
    }

    #[test]
    fn an_engaged_or_unreadable_drive_refuses_both_deletions() {
        for (onroad, engaged, status) in [
            (Some(&b"1"[..]), true, 409),
            (Some(&b"0"[..]), true, 409),
            (None, false, 503),
        ] {
            let temp = tempfile::tempdir().unwrap();
            let (context, _stop) = context(temp.path(), onroad, engaged);
            let kept = segment(temp.path(), "0000042a--0123456789--0", &["rlog.zst"], 900);
            fs::create_dir_all(temp.path().join("videos")).unwrap();
            let video = temp.path().join("videos/a.mp4");
            fs::write(&video, b"video").unwrap();
            for logs in [true, false] {
                let reply = delete(&context, logs).unwrap();
                assert_eq!(reply.status, status);
                assert!(!reply.value.get("ok").truth());
            }
            assert!(kept.exists() && video.exists());
        }
    }

    #[test]
    fn deleting_all_videos_keeps_the_one_being_written() {
        let temp = tempfile::tempdir().unwrap();
        let (context, _stop) = context(temp.path(), Some(b"0"), false);
        let videos = temp.path().join("videos");
        fs::create_dir_all(&videos).unwrap();
        fs::write(videos.join("done.mp4"), b"video").unwrap();
        let _recorder = fs::File::create(videos.join("now.mp4")).unwrap();
        let reply = delete(&context, false).unwrap();
        assert!(!videos.join("done.mp4").exists());
        assert!(videos.join("now.mp4").exists());
        assert_eq!(count(&reply, "deleted"), Some(1));
        assert_eq!(count(&reply, "skipped"), Some(1));
    }

    #[test]
    fn an_entry_that_cannot_be_deleted_is_reported_as_a_failure() {
        use std::os::unix::fs::PermissionsExt;
        let temp = tempfile::tempdir().unwrap();
        let (context, _stop) = context(temp.path(), Some(b"0"), false);
        let stuck = segment(temp.path(), "0000042a--0123456789--0", &["rlog.zst"], 900);
        fs::set_permissions(&stuck, fs::Permissions::from_mode(0o500)).unwrap();
        let reply = delete(&context, true).unwrap();
        fs::set_permissions(&stuck, fs::Permissions::from_mode(0o700)).unwrap();
        assert!(!reply.value.get("ok").truth(), "{:?}", reply.value);
        assert_eq!(count(&reply, "failed"), Some(1));
    }
}
