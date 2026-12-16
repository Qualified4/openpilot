#![forbid(unsafe_code)]
// Launcher output never panics. At shutdown (an AGNOS update reboots the
// device) the tmux pane holding stdout/stderr goes away first; std's
// println!/eprintln! would then panic with exit 101, which
// launch_openpilot.sh took for a failed update trial and rolled back.
macro_rules! println {
    ($($arg:tt)*) => {{
        use std::io::Write as _;
        let _ = writeln!(std::io::stdout(), $($arg)*);
    }};
}
macro_rules! eprintln {
    ($($arg:tt)*) => {{
        use std::io::Write as _;
        let _ = writeln!(std::io::stderr(), $($arg)*);
    }};
}

pub mod bootstrap;
pub mod exit_record;
pub mod handoff;
pub mod overlay;
pub mod package;
pub mod watchdog;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Process(#[from] openpilot_process_supervision::Error),
    #[error(transparent)]
    Version(#[from] openpilot_runtime_version::Error),
    #[error("runtime launcher: {0}")]
    Configuration(String),
}
