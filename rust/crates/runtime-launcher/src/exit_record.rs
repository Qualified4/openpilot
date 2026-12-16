//! The launcher's last words for `launch_openpilot.sh`. A launcher that stops
//! with an error during an update trial rolls the update back, and the
//! rollback reason names why: the file named by [`ENV`] (a private per-run
//! `mktemp` file) gets the error or panic message, at most [`LIMIT`] bytes.
//! Recording never fails or blocks the launcher.
use std::{
    env,
    fs::{File, OpenOptions},
    io::Write as _,
    os::unix::fs::OpenOptionsExt,
    panic,
};

pub const ENV: &str = "CARROT_LAUNCH_EXIT_FILE";
pub const LIMIT: usize = 2048;

/// The record file, opened without following a symlink or blocking on a
/// FIFO; `None` unless it is a regular file.
fn open() -> Option<File> {
    let path = env::var_os(ENV).filter(|path| !path.is_empty())?;
    let flags = rustix::fs::OFlags::NOFOLLOW | rustix::fs::OFlags::NONBLOCK;
    let file = OpenOptions::new()
        .write(true)
        .create(true)
        .mode(0o600)
        .custom_flags(flags.bits() as i32)
        .open(path)
        .ok()?;
    file.metadata().ok()?.is_file().then_some(file)
}

fn write(file: File, message: &str) {
    let mut end = message.len().min(LIMIT);
    while !message.is_char_boundary(end) {
        end -= 1;
    }
    let mut file = file;
    if file.set_len(0).is_ok() {
        let _ = file.write_all(&message.as_bytes()[..end]);
    }
}

/// Writes `message`, cut to [`LIMIT`] bytes, replacing any earlier record.
pub fn record(message: &str) {
    if let Some(file) = open() {
        write(file, message);
    }
}

/// Like [`record`], but keeps a record already written (by a child launcher
/// whose detailed error this process would only summarize).
pub fn record_unless_present(message: &str) {
    if let Some(file) = open().filter(|file| file.metadata().is_ok_and(|m| m.len() == 0)) {
        write(file, message);
    }
}

/// Records every panic after the default hook has printed it.
pub fn record_panics() {
    let default = panic::take_hook();
    panic::set_hook(Box::new(move |info| {
        default(info);
        record(&format!("panic: {info}"));
    }));
}
