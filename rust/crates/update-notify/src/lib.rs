//! Best-effort local signals. Producers never open the outbox or wait for its owner.
#![deny(unsafe_code)]
use rustix::net::{
    sendto, socket_with, AddressFamily, SendFlags, SocketAddrUnix, SocketFlags, SocketType,
};
use serde::{Deserialize, Serialize};
use std::{
    ffi::OsStr,
    path::{Path, PathBuf},
    sync::atomic::{AtomicU32, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

pub const DIRECTORY: &str = ".update-notify";
pub const SOCKET: &str = "signals.sock";
pub const SENDER_MODE: &str = "--update-notify-only";
pub const CONTEXT_ENV: &str = "CARROT_UPDATE_NOTIFY_CONTEXT";
pub const MAX_SIGNAL_BYTES: usize = 4096;
pub const ROOT: &str = "/data/openpilot";

pub fn staging(root: &Path) -> PathBuf {
    root.parent()
        .unwrap_or(Path::new("/data"))
        .join("safe_staging")
}

pub fn is_sha(value: &str) -> bool {
    value.len() == 40 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

pub fn is_nonce(value: &str) -> bool {
    !value.is_empty() && value.len() <= 32 && value.bytes().all(|byte| byte.is_ascii_alphanumeric())
}

pub fn is_attempt(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 64
        && value
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-')
}

pub fn unix_seconds() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |value| value.as_secs())
}

pub fn trusted_seconds() -> Option<u64> {
    let now = unix_seconds();
    (now >= env!("UPDATE_BUILD_EPOCH").parse().ok()? && kernel_synchronized()).then_some(now)
}

#[allow(unsafe_code)]
fn kernel_synchronized() -> bool {
    // SAFETY: timex is a C structure of integers. modes=0 queries the clock
    // without changing it, and the kernel writes only to the supplied struct.
    let mut clock: libc::timex = unsafe { std::mem::zeroed() };
    let result = unsafe { libc::adjtimex(&mut clock) };
    result >= 0 && result != libc::TIME_ERROR && clock.status & libc::STA_UNSYNC == 0
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Trigger {
    CarrotWeb,
    AutoUpdate,
    SoftwareMenu,
    Boot,
    SshTransition,
    AutomaticRollback,
    ManualRollback,
}

impl Trigger {
    pub fn name(self) -> &'static str {
        match self {
            Self::CarrotWeb => "carrot_web",
            Self::AutoUpdate => "auto_update",
            Self::SoftwareMenu => "software_menu",
            Self::Boot => "boot",
            Self::SshTransition => "ssh_transition",
            Self::AutomaticRollback => "automatic_rollback",
            Self::ManualRollback => "manual_rollback",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        [
            Self::CarrotWeb,
            Self::AutoUpdate,
            Self::SoftwareMenu,
            Self::Boot,
            Self::SshTransition,
            Self::AutomaticRollback,
            Self::ManualRollback,
        ]
        .into_iter()
        .find(|trigger| trigger.name() == value)
    }

    pub fn source(self) -> &'static str {
        match self {
            Self::CarrotWeb => "web",
            Self::AutoUpdate | Self::SoftwareMenu => "auto",
            Self::SshTransition | Self::ManualRollback => "ssh",
            _ => "boot",
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Prepare,
    WaitingNetwork,
    Download,
    Verify,
    Prepared,
    Reboot,
    Exchange,
    Exchanged,
    Deferred,
    Rejected,
    ExchangeFailed,
    Stabilize,
    Stable,
    Failed,
    DiskSpace,
    ChecksumMismatch,
    Rollback,
    RolledBack,
    RollbackFailed,
    Takeover,
    Rescan,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Component {
    Git,
    BootstrapSpinner,
    Installer,
    Delta,
    FullArchive,
}

impl Component {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "git" => Some(Self::Git),
            "bootstrap_spinner" => Some(Self::BootstrapSpinner),
            "installer" => Some(Self::Installer),
            "delta" => Some(Self::Delta),
            "full_archive" => Some(Self::FullArchive),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Identity {
    pub previous: String,
    pub target: String,
    pub nonce: String,
}

impl Identity {
    pub fn valid(&self) -> bool {
        is_sha(&self.previous) && is_sha(&self.target) && is_nonce(&self.nonce)
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Observation {
    pub kind: Kind,
    pub trigger: Trigger,
    pub attempt: Option<String>,
    pub from: Option<String>,
    pub to: Option<String>,
    pub running: Option<String>,
    pub nonce: Option<String>,
    pub component: Option<Component>,
    pub partial: Option<PathBuf>,
    pub done: Option<u64>,
    pub total: Option<u64>,
    pub timestamp: Option<u64>,
}

impl Observation {
    pub fn new(kind: Kind, trigger: Trigger) -> Self {
        Self {
            kind,
            trigger,
            attempt: None,
            from: None,
            to: None,
            running: None,
            nonce: None,
            component: None,
            partial: None,
            done: None,
            total: None,
            timestamp: trusted_seconds(),
        }
    }

    pub fn identity(mut self, identity: &Identity) -> Self {
        self.from = Some(identity.previous.clone());
        self.to = Some(identity.target.clone());
        self.nonce = Some(identity.nonce.clone());
        self
    }

    pub fn send(&self, staging: &Path) {
        let Ok(address) = SocketAddrUnix::new(staging.join(DIRECTORY).join(SOCKET)) else {
            return;
        };
        let Ok(bytes) = serde_json::to_vec(self) else {
            return;
        };
        if bytes.len() > MAX_SIGNAL_BYTES {
            return;
        }
        if let Ok(socket) = socket_with(
            AddressFamily::UNIX,
            SocketType::DGRAM,
            SocketFlags::NONBLOCK | SocketFlags::CLOEXEC,
            None,
        ) {
            let _ = sendto(
                &socket,
                &bytes,
                SendFlags::DONTWAIT | SendFlags::NOSIGNAL,
                &address,
            );
        }
    }
}

#[derive(Clone)]
pub struct Producer {
    staging: PathBuf,
    pub attempt: Option<String>,
    pub trigger: Trigger,
    pub from: Option<String>,
    pub to: Option<String>,
}

impl Producer {
    pub fn new(staging: PathBuf, trigger: Trigger) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
        let attempt = format!(
            "{}-{}-{}-{}",
            std::process::id(),
            now.tv_sec,
            now.tv_nsec,
            NEXT.fetch_add(1, Ordering::Relaxed),
        );
        Self::with_context(staging, trigger, Some(attempt))
    }

    pub fn with_context(staging: PathBuf, trigger: Trigger, attempt: Option<String>) -> Self {
        Self {
            staging,
            trigger,
            attempt,
            from: None,
            to: None,
        }
    }

    pub fn from_context(staging: PathBuf, context: Option<&str>, default: Trigger) -> Self {
        let (trigger, attempt) = context
            .and_then(|value| value.split_once(':'))
            .map(|(trigger, attempt)| {
                (
                    Trigger::parse(trigger),
                    is_attempt(attempt).then(|| attempt.to_owned()),
                )
            })
            .unwrap_or_default();
        match attempt {
            Some(attempt) => Self::with_context(staging, trigger.unwrap_or(default), Some(attempt)),
            None => Self::new(staging, trigger.unwrap_or(default)),
        }
    }

    pub fn context(&self) -> String {
        format!(
            "{}:{}",
            self.trigger.name(),
            self.attempt.as_deref().unwrap_or_default()
        )
    }

    pub fn event(&self, kind: Kind) -> Observation {
        let mut event = Observation::new(kind, self.trigger);
        event.attempt.clone_from(&self.attempt);
        event.from.clone_from(&self.from);
        event.to.clone_from(&self.to);
        event
    }

    pub fn send(&self, event: Observation) {
        event.send(&self.staging);
    }

    pub fn emit(&self, kind: Kind) {
        self.send(self.event(kind));
    }

    pub fn report<T, E>(
        &self,
        result: Result<T, E>,
        failure: impl FnOnce(&E) -> Kind,
    ) -> Result<T, E> {
        if let Err(error) = &result {
            self.emit(failure(error));
        }
        result
    }
}

/// The only old checkout process allowed to survive native activation.
/// Both the executable and the explicit mode must match.
pub fn is_checkout_sender(process: &Path, root: &Path, executable: &Path) -> std::io::Result<bool> {
    if !executable.strip_prefix(root).is_ok_and(sender_binary) {
        return Ok(false);
    }
    sender_mode(process)
}

fn sender_binary(relative: &Path) -> bool {
    if relative == Path::new("rust/bin/openpilot-cweb-push") {
        return true;
    }
    let Ok(relative) = relative.strip_prefix("rust/.runtime-packages") else {
        return false;
    };
    let mut parts = relative.components();
    let Some(generation) = parts.next().and_then(|part| part.as_os_str().to_str()) else {
        return false;
    };
    let mut fields = generation.split('-');
    matches!((fields.next(), fields.next(), fields.next(), fields.next(), fields.next()),
        (Some("gen"), Some(sha), Some(hash), Some(nonce), None)
        if is_sha(sha) && hash.len() == 64 && hash.bytes().all(|b| b.is_ascii_hexdigit()) && is_nonce(nonce))
        && parts.as_path() == Path::new("rust/bin/openpilot-cweb-push")
}

fn sender_mode(process: &Path) -> std::io::Result<bool> {
    let args = std::fs::read(process.join("cmdline"))?;
    Ok(args.split(|byte| *byte == 0).nth(1) == Some(SENDER_MODE.as_bytes()))
}

pub fn is_moved_sender(pid: u32, root: &Path) -> bool {
    let process = PathBuf::from(format!("/proc/{pid}"));
    let Ok(executable) = std::fs::read_link(process.join("exe")) else {
        return false;
    };
    if is_checkout_sender(&process, root, &executable).unwrap_or(false) {
        return true;
    }
    executable
        .strip_prefix(staging(root))
        .ok()
        .is_some_and(|relative| {
            let mut parts = relative.components();
            parts.next().is_some_and(|part| {
                part.as_os_str()
                    .to_str()
                    .is_some_and(|part| part.strip_prefix("old_openpilot.").is_some_and(is_nonce))
            }) && sender_binary(parts.as_path())
                && sender_mode(&process).unwrap_or(false)
        })
}

pub fn reboot_requested(trigger: Trigger) {
    let root = std::env::var_os("OPENPILOT_ROOT").unwrap_or_else(|| ROOT.into());
    Observation::new(Kind::Reboot, trigger).send(&staging(Path::new(&root)));
}

pub fn start_sender(root: &Path) {
    let root = root.to_path_buf();
    let _ = std::thread::Builder::new()
        .name("update-notify-start".into())
        .spawn(move || {
            use std::{
                os::unix::process::CommandExt,
                process::{Command, Stdio},
            };
            if let Ok(mut child) = Command::new(root.join("rust/bin/openpilot-cweb-push"))
                .args([OsStr::new(SENDER_MODE), root.as_os_str()])
                .current_dir(root.parent().unwrap_or(Path::new("/data")))
                .process_group(0)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
            {
                let _ = child.wait();
            }
        });
}
