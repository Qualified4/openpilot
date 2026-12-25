//! Boot progress text. Installation never waits on the display: the spinner
//! pipe is non-blocking and a separate thread renders the current stage.
use std::{
    fs,
    io::Write,
    path::PathBuf,
    process::{Child, Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::Duration,
};

/// Best-effort UI bounded independently of the work it reports. A stalled
/// renderer cannot fill a pipe and block retries; it restarts at most once.
pub struct Spinner {
    binary: PathBuf,
    root: PathBuf,
    child: Option<Child>,
    attempts: u8,
}
impl Spinner {
    pub fn new(binary: PathBuf, root: PathBuf) -> Self {
        Self {
            binary,
            root,
            child: None,
            attempts: 0,
        }
    }
    fn start(&mut self) -> std::io::Result<()> {
        if self.attempts >= 2 {
            return Err(std::io::Error::other("spinner restart limit"));
        }
        self.attempts += 1;
        let mut command = Command::new(&self.binary);
        command
            .arg("--source-root")
            .arg(&self.root)
            .stdin(Stdio::piped());
        if let Some(libraries) = library_path(&self.binary) {
            command.env("LD_LIBRARY_PATH", libraries);
        }
        let child = command.spawn()?;
        let mut child = Some(child);
        let pipe = child
            .as_ref()
            .and_then(|c| c.stdin.as_ref())
            .ok_or_else(|| std::io::Error::other("spinner stdin missing"))?;
        let flags = rustix::fs::fcntl_getfl(pipe)?;
        rustix::fs::fcntl_setfl(pipe, flags | rustix::fs::OFlags::NONBLOCK)?;
        self.child = child.take();
        Ok(())
    }
    fn stop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
    /// Returns true while the spinner child process is currently running.
    pub fn is_alive(&mut self) -> bool {
        self.child
            .as_mut()
            .is_some_and(|child| matches!(child.try_wait(), Ok(None)))
    }
    /// Take the spinner off the screen so another UI can draw; a later
    /// `update` shows it again.
    pub fn hide(&mut self) {
        self.stop();
        self.attempts = 0;
    }
    pub fn update(&mut self, text: &str) {
        let _ = self.try_update(text);
    }
    /// Writes a status line to the spinner and returns true only if the write succeeded.
    /// Returns false immediately on WouldBlock (pipe full) or process start failure.
    pub fn try_update(&mut self, text: &str) -> bool {
        // The spinner shows one stdin line per frame and keeps a second line
        // that arrived in the same read buffered until the next write: send
        // the text as one line, and let a frame pass before the next one.
        // Keep each write within Linux PIPE_BUF, including the delimiter.
        let mut payload = text
            .replace('\n', ": ")
            .chars()
            .take(1000)
            .collect::<String>();
        payload.push('\n');
        for _ in 0..2 {
            let alive = self.is_alive();
            if !alive {
                self.stop();
                if self.start().is_err() {
                    return false;
                }
            }
            let result = self
                .child
                .as_mut()
                .and_then(|c| c.stdin.as_mut())
                .map(|p| p.write_all(payload.as_bytes()));
            match result {
                Some(Ok(())) => {
                    // The spinner draws at 20 frames per second.
                    thread::sleep(Duration::from_millis(80));
                    return true;
                }
                Some(Err(error)) if error.kind() == std::io::ErrorKind::WouldBlock => {
                    return false
                }
                _ => self.stop(),
            }
        }
        false
    }
}
impl Drop for Spinner {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The spinner dlopens its raylib plugin from the package's `bin/lib`, which
/// has no RUNPATH. Boot runs this before launch_openpilot.sh exports that
/// directory, so the spinner gets it here or it exits before drawing.
fn library_path(binary: &std::path::Path) -> Option<std::ffi::OsString> {
    let native = binary.parent()?.join("lib");
    if !native.is_dir() {
        return None;
    }
    let mut libraries = vec![native.clone()];
    if let Some(previous) = std::env::var_os("LD_LIBRARY_PATH") {
        libraries.extend(std::env::split_paths(&previous).filter(|path| path != &native));
    }
    std::env::join_paths(libraries).ok()
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) enum Stage {
    #[default]
    Checking,
    /// `partial` is the file currently being written; its size is added to
    /// `done_bytes` so progress moves during one long download.
    Downloading {
        files_done: usize,
        files_total: usize,
        done_bytes: u64,
        total_bytes: u64,
        partial: Option<PathBuf>,
        /// The whole package archive rather than changed files only.
        full: bool,
    },
    Extracting,
    Linking,
    Verifying,
}

impl Stage {
    pub(crate) fn text(&self) -> String {
        let detail = match self {
            Self::Checking => "checking release".to_owned(),
            Self::Downloading {
                files_done,
                files_total,
                done_bytes,
                total_bytes,
                partial,
                full,
            } => {
                let current = partial
                    .as_ref()
                    .and_then(|path| fs::metadata(path).ok())
                    .map_or(0, |metadata| metadata.len());
                let done = done_bytes.saturating_add(current).min(*total_bytes);
                let percent = if *total_bytes == 0 {
                    100
                } else {
                    u128::from(done) * 100 / u128::from(*total_bytes)
                };
                let megabytes = |bytes: u64| format!("{:.1}", bytes as f64 / 1_000_000.0);
                let (done, total) = (megabytes(done), megabytes(*total_bytes));
                if *full {
                    format!("downloading full package {percent}% ({done}/{total} MB)")
                } else {
                    format!("downloading changed files {files_done}/{files_total} {percent}% ({done}/{total} MB)")
                }
            }
            Self::Extracting => "extracting package".to_owned(),
            Self::Linking => "reusing unchanged files".to_owned(),
            Self::Verifying => "verifying files".to_owned(),
        };
        format!("Runtime update\n{detail}")
    }
}

/// Shares the current stage with a renderer thread. Without a spinner the
/// stage is still printed to the log whenever its text changes.
pub(crate) struct Progress {
    stage: Arc<Mutex<Stage>>,
    stopped: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
    producer: Option<openpilot_update_notify::Producer>,
}
impl Progress {
    pub(crate) fn start(
        spinner: Option<Spinner>,
        producer: Option<&openpilot_update_notify::Producer>,
    ) -> Self {
        let stage = Arc::new(Mutex::new(Stage::default()));
        let stopped = Arc::new(AtomicBool::new(false));
        let worker = {
            let stage = Arc::clone(&stage);
            let stopped = Arc::clone(&stopped);
            thread::spawn(move || render(&stage, &stopped, spinner))
        };
        Self {
            stage,
            stopped,
            worker: Some(worker),
            producer: producer.cloned(),
        }
    }
    pub(crate) fn set(&self, stage: Stage) {
        use openpilot_update_notify::{Component, Kind};
        if let Some(producer) = &self.producer {
            match &stage {
                Stage::Downloading {
                    done_bytes,
                    total_bytes,
                    partial,
                    full,
                    ..
                } => {
                    let mut event = producer.event(Kind::Download);
                    event.component = Some(if *full {
                        Component::FullArchive
                    } else {
                        Component::Delta
                    });
                    event.done = Some(*done_bytes);
                    event.total = Some(*total_bytes);
                    event.partial.clone_from(partial);
                    producer.send(event);
                }
                Stage::Extracting | Stage::Linking | Stage::Verifying => {
                    producer.emit(Kind::Verify)
                }
                Stage::Checking => (),
            }
        }
        if let Ok(mut current) = self.stage.lock() {
            *current = stage;
        }
    }
}
impl Drop for Progress {
    fn drop(&mut self) {
        self.stopped.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

fn render(stage: &Mutex<Stage>, stopped: &AtomicBool, mut spinner: Option<Spinner>) {
    let mut shown = String::new();
    let mut sent = std::time::Instant::now();
    while !stopped.load(Ordering::Relaxed) {
        let text = stage.lock().map(|stage| stage.text()).unwrap_or_default();
        let changed = text != shown;
        if changed {
            println!("Runtime install progress: {}", text.replace('\n', ": "));
        }
        // Resending the same step every second brings the screen up to date
        // when the spinner started late or held a line back.
        if changed || sent.elapsed() >= Duration::from_secs(1) {
            if let Some(spinner) = spinner.as_mut() {
                spinner.update(&text);
            }
            sent = std::time::Instant::now();
        }
        shown = text;
        thread::sleep(Duration::from_millis(250));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage_text_names_step_and_counts_partial_bytes() {
        let dir = tempfile::tempdir().unwrap();
        let partial = dir.path().join("part");
        fs::write(&partial, [0; 25]).unwrap();
        let stage = Stage::Downloading {
            files_done: 2,
            files_total: 5,
            done_bytes: 25,
            total_bytes: 100_000_000,
            partial: Some(partial),
            full: false,
        };
        assert_eq!(
            stage.text(),
            "Runtime update\ndownloading changed files 2/5 0% (0.0/100.0 MB)"
        );
        let stage = Stage::Downloading {
            files_done: 0,
            files_total: 1,
            done_bytes: 238_000_000,
            total_bytes: 476_000_000,
            partial: None,
            full: true,
        };
        assert_eq!(
            stage.text(),
            "Runtime update\ndownloading full package 50% (238.0/476.0 MB)"
        );
        assert_eq!(
            Stage::Extracting.text(),
            "Runtime update\nextracting package"
        );
        assert_eq!(Stage::Verifying.text(), "Runtime update\nverifying files");
    }

    #[test]
    fn spinner_finds_its_package_libraries_without_the_launch_environment() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let bin = dir.path().join("rust/bin");
        fs::create_dir_all(bin.join("lib")).unwrap();
        let seen = dir.path().join("seen");
        let script = bin.join("openpilot-spinner");
        fs::write(
            &script,
            format!(
                "#!/bin/sh\nprintf '%s' \"$LD_LIBRARY_PATH\" > {}\nexec cat > /dev/null\n",
                seen.display()
            ),
        )
        .unwrap();
        fs::set_permissions(&script, fs::Permissions::from_mode(0o755)).unwrap();
        let mut spinner = Spinner::new(script, dir.path().to_path_buf());
        spinner.update("Runtime update\nchecking release");
        let started = std::time::Instant::now();
        while !seen.is_file() && started.elapsed() < Duration::from_secs(5) {
            thread::sleep(Duration::from_millis(20));
        }
        thread::sleep(Duration::from_millis(50));
        let value = fs::read_to_string(&seen).unwrap();
        assert_eq!(
            std::env::split_paths(&value).next(),
            Some(bin.join("lib")),
            "{value}"
        );
        drop(spinner);
    }

    #[test]
    fn stalled_spinner_does_not_block_progress_updates() {
        // A renderer that never reads stdin must not stall the installer.
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let script = dir.path().join("spinner");
        fs::write(
            &script,
            "#!/bin/sh
exec sleep 30
",
        )
        .unwrap();
        fs::set_permissions(&script, fs::Permissions::from_mode(0o755)).unwrap();
        let mut spinner = Spinner::new(script, dir.path().to_path_buf());
        let started = std::time::Instant::now();
        let long = "x".repeat(900);
        let mut blocked = false;
        for _ in 0..200 {
            if !spinner.try_update(&long) {
                blocked = true;
                break;
            }
        }
        assert!(blocked, "full pipe must report try_update == false");
        assert!(spinner.child.is_some());
        drop(spinner);
        // About 70 writes fit in the pipe, each followed by one 80 ms frame.
        assert!(started.elapsed() < Duration::from_secs(15));
    }
}
