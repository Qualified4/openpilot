//! Stage source and its matching native package together; switch only at startup.
mod patch;
use crate::{activation::sync_directory, checkout_sha, identity, invalid, Options, Result};
use openpilot_update_notify::{
    self as notify, Component, Identity, Kind, Observation, Producer, Trigger,
};
pub use patch::{
    confirm_trial, confirm_trial_until, mark_trial_healthy, retry_legacy_cleanup, rollback_delta,
    trial_healthy,
};
use serde::{Deserialize, Serialize};
use std::{
    ffi::OsString,
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    process::Command,
};

const READY: &str = ".runtime-update-ready.json";
const JOURNAL: &str = ".runtime-update-journal.json";
/// Carrot Web recognizes this text and waits instead of reporting a failure.
const TRIAL_PENDING: &str = "another update is on trial; waiting for it to be confirmed";
const PENDING_PREFIX: &str = ".pending-update-";
const PENDING_NONCE_LENGTH: usize = 6;

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
struct Ready {
    schema: u32,
    previous_commit: String,
    target_commit: String,
    nonce: String,
}
impl Ready {
    fn validate(&self) -> Result<()> {
        if self.schema != 1
            || !identity::hex(&self.previous_commit, 40)
            || !identity::hex(&self.target_commit, 40)
            || self.nonce.is_empty()
            || self.nonce.len() > 32
            || !self.nonce.bytes().all(|b| b.is_ascii_alphanumeric())
        {
            return Err(invalid("invalid native update identity"));
        }
        Ok(())
    }
    fn backup(&self, staging: &Path) -> PathBuf {
        staging.join(format!("old_openpilot.{}", self.nonce))
    }
}

pub struct StageOptions {
    root: PathBuf,
    source: Option<PathBuf>,
    target: String,
    staging: Option<PathBuf>,
    _params: Option<PathBuf>,
    branch: Option<String>,
    detach: bool,
    ff_only: bool,
    allow_legacy_clone: bool,
    offline: Option<(PathBuf, PathBuf)>,
    reserve: u64,
}
impl StageOptions {
    pub fn parse(mut args: impl Iterator<Item = OsString>) -> Result<Self> {
        let mut root = None;
        let mut source = None;
        let mut target = None;
        let mut staging = None;
        let mut params = None;
        let mut branch = None;
        let mut detach = false;
        let mut ff_only = false;
        let mut allow_legacy_clone = false;
        let mut archive = None;
        let mut descriptor = None;
        let mut reserve = super::DEFAULT_RESERVE;
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--root") if root.is_none() => root = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--source") if source.is_none() => source = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--target") if target.is_none() => target = Some(text(super::value(&mut args)?)?),
                Some("--staging") if staging.is_none() => staging = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--params-root") if params.is_none() => params = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--branch") if branch.is_none() => branch = Some(text(super::value(&mut args)?)?),
                Some("--detach") if !detach => detach = true,
                Some("--allow-legacy-clone") => allow_legacy_clone = true,
                Some("--ff-only") if !ff_only => ff_only = true,
                Some("--archive") if archive.is_none() => archive = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--descriptor") if descriptor.is_none() => descriptor = Some(PathBuf::from(super::value(&mut args)?)),
                Some("--reserve-bytes") => reserve = text(super::value(&mut args)?)?.parse().map_err(|_| invalid("invalid reserve"))?,
                _ => return Err(invalid("usage: openpilot-runtime-install --stage-update --root ROOT --target REV [--source CHECKOUT] [--allow-legacy-clone] [--staging PATH] [--params-root PATH] [--branch NAME | --detach] [--archive PATH --descriptor PATH] [--reserve-bytes BYTES]")),
            }
        }
        if detach && branch.is_some() {
            return Err(invalid("--branch and --detach are mutually exclusive"));
        }
        let offline = match (archive, descriptor) {
            (Some(a), Some(d)) => Some((a, d)),
            (None, None) => None,
            _ => {
                return Err(invalid(
                    "--archive and --descriptor must be provided together",
                ))
            }
        };
        Ok(Self {
            root: root.ok_or_else(|| invalid("--root required"))?,
            source,
            target: target.ok_or_else(|| invalid("--target required"))?,
            staging,
            _params: params,
            branch,
            detach,
            ff_only,
            allow_legacy_clone,
            offline,
            reserve,
        })
    }
}

fn text(value: OsString) -> Result<String> {
    value
        .into_string()
        .map_err(|_| invalid("non UTF8 update argument"))
}
fn git_command(root: &Path) -> Command {
    let mut command = Command::new("git");
    command
        .args([
            "-c",
            "core.hooksPath=/dev/null",
            "-c",
            "core.fsmonitor=false",
        ])
        .env_remove("GIT_DIR")
        .env_remove("GIT_COMMON_DIR")
        .env_remove("GIT_WORK_TREE")
        .env_remove("GIT_INDEX_FILE")
        .env("GIT_LITERAL_PATHSPECS", "1")
        .env("GIT_NO_LAZY_FETCH", "1")
        .env("GIT_OPTIONAL_LOCKS", "0")
        .env("GIT_LFS_SKIP_SMUDGE", "1")
        .current_dir(root);
    command
}
fn output(command: &mut Command) -> Result<String> {
    let output = command.output()?;
    if !output.status.success() {
        return Err(invalid(format!(
            "native update Git command failed: {}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        )));
    }
    String::from_utf8(output.stdout).map_err(|_| invalid("Git returned non UTF8 output"))
}
fn git(root: &Path, args: &[&str]) -> Result<String> {
    output(git_command(root).args(args))
}
// Read user transport/tracking metadata without copying clone-specific core paths.
fn config_values(root: &Path, pattern: &str) -> Result<Vec<(String, String)>> {
    let output = git_command(root)
        .args(["config", "--local", "--null", "--get-regexp", pattern])
        .output()?;
    if output.status.code() == Some(1) {
        return Ok(Vec::new());
    }
    if !output.status.success() {
        return Err(invalid("cannot read configured update remotes"));
    }
    let text = String::from_utf8(output.stdout).map_err(|_| invalid("non UTF8 remote config"))?;
    text.split('\0')
        .filter(|entry| !entry.is_empty())
        .map(|entry| {
            let (key, value) = entry
                .split_once('\n')
                .ok_or_else(|| invalid("invalid remote config"))?;
            Ok((key.to_owned(), value.to_owned()))
        })
        .collect()
}
struct StagingLock(File);

impl Drop for StagingLock {
    fn drop(&mut self) {
        // A concurrent fork can briefly share the open file description until
        // exec closes its CLOEXEC descriptor. End our ownership immediately.
        let _ = self.0.unlock();
    }
}

fn acquire(staging: &Path) -> Result<StagingLock> {
    use std::os::unix::fs::OpenOptionsExt;
    let lock = OpenOptions::new()
        .custom_flags(rustix::fs::OFlags::NOFOLLOW.bits() as i32)
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .open(staging.join(".runtime-update.lock"))?;
    lock.try_lock()
        .map_err(|e| invalid(format!("native update transaction is busy: {e}")))?;
    Ok(StagingLock(lock))
}
fn pending_nonce(name: &str) -> Option<&str> {
    name.strip_prefix(PENDING_PREFIX).filter(|nonce| {
        nonce.len() == PENDING_NONCE_LENGTH && nonce.bytes().all(|b| b.is_ascii_alphanumeric())
    })
}
fn directory_identity(path: &Path) -> Result<(u64, u64)> {
    let metadata = fs::symlink_metadata(path)?;
    if !metadata.is_dir() {
        return Err(invalid(format!(
            "native checkout/staging must be a real directory: {}",
            path.display()
        )));
    }
    Ok((metadata.dev(), metadata.ino()))
}
fn unchanged_directory(path: &Path, expected: (u64, u64)) -> Result<()> {
    if directory_identity(path)? != expected {
        return Err(invalid(format!(
            "native update directory changed during verification: {}",
            path.display()
        )));
    }
    Ok(())
}

// A killed preparer cannot run TempDir::drop. The shared staging lock proves
// no cooperative preparer still owns these unpublished directories. Never follow
// a symlink, and leave ordinary files and complete rollback checkouts untouched.
fn clean_pending(staging: &Path) -> Result<()> {
    for entry in fs::read_dir(staging)? {
        let entry = entry?;
        if entry.file_name().to_str().and_then(pending_nonce).is_some()
            && entry.file_type()?.is_dir()
        {
            fs::remove_dir_all(entry.path())?;
        }
    }
    sync_directory(staging)
}

// Startup activates a prepared checkout only while HEAD is still its previous
// commit. After HEAD moved another way (a manual merge or reset) the update can
// never apply as prepared, but it holds gigabytes and would apply unexpectedly
// if HEAD ever returned. The staging lock is held, so no preparer owns it.
fn clean_unreachable(finalized: &Path, head: &str) -> Result<()> {
    let Ok(ready) = read_ready(finalized) else {
        return Ok(());
    };
    if ready.previous_commit == head {
        return Ok(());
    }
    println!(
        "Removing a prepared update for {} made on top of {}; the active checkout is now {head}",
        ready.target_commit, ready.previous_commit
    );
    directory_identity(finalized)?;
    fs::remove_dir_all(finalized)?;
    sync_directory(
        finalized
            .parent()
            .ok_or_else(|| invalid("staging has no parent"))?,
    )
}

fn write_json(path: &Path, ready: &Ready) -> Result<()> {
    let parent = path
        .parent()
        .ok_or_else(|| invalid("update marker has no parent"))?;
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    file.write_all(&serde_json::to_vec(ready)?)?;
    file.as_file().sync_all()?;
    file.persist(path).map_err(|e| e.error)?;
    sync_directory(parent)
}
fn read_ready(root: &Path) -> Result<Ready> {
    let ready: Ready = identity::read_json(&root.join(READY))?;
    ready.validate()?;
    Ok(ready)
}
fn verify(root: &Path, ready: &Ready) -> Result<()> {
    directory_identity(root)?;
    ready.validate()?;
    if checkout_sha(root)? != ready.target_commit {
        return Err(invalid("staged source does not match the verified target"));
    }
    if !fs::symlink_metadata(root.join(".git"))?.is_dir()
        || root.join(".git/objects/info/alternates").exists()
    {
        return Err(invalid("staged checkout must have independent Git objects"));
    }
    let changes = git(root, &["diff", "--name-only", "-z", "HEAD", "--"])?;
    for path in changes.split('\0').filter(|path| !path.is_empty()) {
        if !identity::source_asset(Path::new(path)) {
            return Err(invalid(format!("staged tracked source changed: {path}")));
        }
    }
    super::check_installed(root, &ready.target_commit)
}
fn tree_bytes(root: &Path) -> Result<u64> {
    let mut bytes = 0_u64;
    let mut pending = vec![root.to_path_buf()];
    while let Some(path) = pending.pop() {
        let metadata = fs::symlink_metadata(&path)?;
        if metadata.is_dir() {
            for entry in fs::read_dir(&path)? {
                pending.push(entry?.path());
            }
        } else {
            bytes = bytes
                .checked_add(metadata.len())
                .ok_or_else(|| invalid("source size overflow"))?;
        }
    }
    Ok(bytes)
}
fn sync_tree(root: &Path) -> Result<()> {
    let mut pending = vec![root.to_path_buf()];
    let mut directories = Vec::new();
    while let Some(path) = pending.pop() {
        let metadata = fs::symlink_metadata(&path)?;
        if metadata.is_dir() {
            for entry in fs::read_dir(&path)? {
                pending.push(entry?.path());
            }
            directories.push(path);
        } else if metadata.is_file() {
            File::open(path)?.sync_all()?;
        }
    }
    for directory in directories.iter().rev() {
        sync_directory(directory)?;
    }
    Ok(())
}

// Source exchange moves the old executable store to a rollback path. Its live
// daemons would no longer be provably same-store owners to the new bootstrap.
// The boot-locked launcher and the outbox-only sender can cross the exchange.
fn require_fresh_start(root: &Path) -> Result<()> {
    let root = root.canonicalize()?;
    let mut inaccessible = false;
    for entry in fs::read_dir("/proc")? {
        let entry = entry?;
        let Some(pid) = entry
            .file_name()
            .to_str()
            .and_then(|name| name.parse::<u32>().ok())
        else {
            continue;
        };
        let executable = match fs::read_link(entry.path().join("exe")) {
            Ok(path) => path,
            Err(error) if process_gone(&error) => continue,
            Err(error) if error.kind() == std::io::ErrorKind::PermissionDenied => {
                inaccessible = true;
                continue;
            }
            Err(error) => return Err(error.into()),
        };
        let raw = executable.as_os_str().as_encoded_bytes();
        let raw = raw.strip_suffix(b" (deleted)").unwrap_or(raw);
        let executable =
            Path::new(<std::ffi::OsStr as std::os::unix::ffi::OsStrExt>::from_bytes(raw));
        if !executable.starts_with(&root) {
            continue;
        }
        if pid == std::process::id()
            && executable
                .file_name()
                .is_some_and(|name| name == "openpilot-launch")
        {
            continue;
        }
        // The boot-locked launcher's own boot UI and recovery server: it stops
        // them itself before handing off to the exchanged checkout.
        if descends_from(pid, std::process::id())
            || !live_runtime_owner(&entry.path(), &root, executable)
        {
            continue;
        }
        return Err(invalid(format!(
            "live old runtime owner {pid} at {} prevents source exchange; reboot required",
            executable.display()
        )));
    }
    // Ordinary /proc access cannot establish the executable identity of another
    // security domain. Do not strand every startup on an unrelated OS process;
    // production activation remains a normal reboot, with the boot lock held.
    if inaccessible {
        eprintln!("native activation inventory could not inspect some OS processes; normal reboot boundary remains required");
    }
    Ok(())
}

fn process_gone(error: &std::io::Error) -> bool {
    error.kind() == std::io::ErrorKind::NotFound
        || error.raw_os_error() == Some(rustix::io::Errno::SRCH.raw_os_error())
}

fn live_runtime_owner(process: &Path, root: &Path, executable: &Path) -> bool {
    match notify::is_checkout_sender(process, root, executable) {
        Ok(true) => return false,
        Err(error) if process_gone(&error) => return false,
        _ => (),
    }
    // The executable link may have been read just before exit. A reaped
    // process has no stat file, while a zombie can still have a stat entry.
    match fs::read_to_string(process.join("stat")) {
        Ok(stat) => !stat.rsplit_once(')').is_some_and(|(_, rest)| {
            matches!(rest.split_whitespace().next(), Some("Z" | "X" | "x"))
        }),
        Err(error) => !process_gone(&error),
    }
}

fn parent(pid: u32) -> Option<u32> {
    let stat = fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    // "pid (comm) state ppid ...": comm may contain spaces and parentheses.
    stat.rsplit_once(')')?
        .1
        .split_whitespace()
        .nth(1)?
        .parse()
        .ok()
}

fn descends_from(pid: u32, ancestor: u32) -> bool {
    let mut current = pid;
    for _ in 0..64 {
        match parent(current) {
            Some(next) if next == ancestor => return true,
            Some(next) if next > 1 && next != current => current = next,
            _ => return false,
        }
    }
    false
}

/// Every live process started (directly or not) by this process.
pub fn own_descendants() -> Vec<u32> {
    let me = std::process::id();
    let Ok(entries) = fs::read_dir("/proc") else {
        return Vec::new();
    };
    entries
        .filter_map(|entry| entry.ok()?.file_name().to_str()?.parse::<u32>().ok())
        .filter(|&pid| pid != me && descends_from(pid, me))
        .collect()
}

/// Launcher services to stop after the exchange. The notification sender
/// and its marker-reading subprocesses belong to the next boot's outbox.
pub fn own_runtime_descendants(root: &Path) -> Vec<u32> {
    let owned = own_descendants();
    let senders: Vec<_> = owned
        .iter()
        .copied()
        .filter(|pid| notify::is_moved_sender(*pid, root))
        .collect();
    owned
        .into_iter()
        .filter(|pid| {
            !senders
                .iter()
                .any(|sender| pid == sender || descends_from(*pid, *sender))
        })
        .collect()
}

const REJECTED_PREFIX: &str = "rejected-";

/// The directory a startup that could not activate a prepared update moves it
/// to; updaters never prepare the same head again while it exists.
pub fn rejected_path(staging: &Path, target: &str) -> PathBuf {
    staging.join(format!("{REJECTED_PREFIX}{target}"))
}

/// Move a prepared update that failed to activate out of the startup path,
/// with its reason, so the current checkout and runtime keep booting.
/// Returns the rejected directory.
pub fn reject(root: &Path, staging: &Path, reason: &str) -> Result<PathBuf> {
    let _lock = acquire(staging)?;
    let journal = staging.join(JOURNAL);
    let finalized = staging.join("finalized");
    let ready = identity::read_json::<Ready>(&journal)
        .or_else(|_| read_ready(&finalized))
        .ok()
        .filter(|ready| ready.validate().is_ok());
    if patch::pending(staging)?.is_some() {
        return Err(invalid("update recovery is pending"));
    }
    let r = ready
        .as_ref()
        .ok_or_else(|| invalid("missing valid update identity; preserving candidate"))?;
    if finalized.join(".git").exists()
        && (checkout_sha(&finalized)? != r.target_commit
            || !patch::disposable_checkout(&finalized)?)
    {
        return Err(invalid(
            "previous checkout or local user data requires recovery",
        ));
    }
    if finalized.exists() && patch::mounted_below(&finalized)? {
        return Err(invalid("candidate has an active mount"));
    }
    let result: Result<_> = (|| {
        let rejected = patch::record_rejection(root, staging, r, reason)?;
        if journal.try_exists()? {
            write_json(&rejected.join(JOURNAL), r)?;
        }
        if finalized.try_exists()? {
            fs::remove_dir_all(&finalized)?;
        }
        if journal.try_exists()? {
            fs::remove_file(&journal)?;
        }
        sync_directory(staging)?;
        Ok(rejected)
    })();
    if let Some(ready) = ready {
        let kind = if result.is_ok() {
            Kind::Rejected
        } else {
            Kind::ExchangeFailed
        };
        let notify_staging = if staging.file_name().is_some_and(|name| name == "transition") {
            staging.parent().unwrap_or(staging)
        } else {
            staging
        };
        Observation::new(kind, Trigger::Boot)
            .identity(&identity(&ready))
            .send(notify_staging);
    }
    result
}

const INSTALLER_ASSET: &str = "openpilot-runtime-install";
const INSTALLER_MAX_BYTES: u64 = 16 * 1024 * 1024;

/// Install the candidate's runtime with the installer its own checkout pins
/// (`installer_sha=` in rust/tools/ensure_runtime.sh, the same trust anchor as
/// the boot path), so a release whose package format is newer than this
/// installer is still installed the way the release expects (delta, shared
/// blob store). This installer does it itself when the pin is this binary,
/// the package is offline, or the pinned installer cannot be fetched, does not
/// match, fails or predates `--reuse`. `publish_ready` verifies either result.
fn install_candidate(
    root: &Path,
    candidate: &Path,
    offline: Option<(PathBuf, PathBuf)>,
    reserve: u64,
    scratch: &Path,
    producer: &Producer,
    download: &impl super::Download,
) -> Result<()> {
    if offline.is_none() {
        match delegate(root, candidate, reserve, scratch, producer, download) {
            Ok(true) => return Ok(()),
            Ok(false) => {}
            Err(error) => {
                println!("Target installer not used ({error}); installing with this installer")
            }
        }
    }
    super::run_observed(
        &Options {
            root: candidate.to_path_buf(),
            check: false,
            offline,
            reserve_bytes: reserve,
            spinner: None,
            failure_file: None,
            reuse: vec![root.to_path_buf()],
        },
        download,
        Some(producer),
    )
}
fn pinned_installer(candidate: &Path) -> Result<Option<String>> {
    let script = match fs::read_to_string(candidate.join("rust/tools/ensure_runtime.sh")) {
        Ok(script) => script,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.into()),
    };
    Ok(script
        .lines()
        .find_map(|line| line.trim().strip_prefix("installer_sha="))
        .filter(|sha| identity::hex(sha, 64))
        .map(str::to_owned))
}
fn delegate(
    root: &Path,
    candidate: &Path,
    reserve: u64,
    scratch: &Path,
    producer: &Producer,
    download: &impl super::Download,
) -> Result<bool> {
    let Some(pinned) = pinned_installer(candidate)? else {
        return Ok(false);
    };
    if identity::digest(Path::new("/proc/self/exe"))? == pinned {
        return Ok(false);
    }
    let target = checkout_sha(candidate)?;
    let installer = scratch.join(INSTALLER_ASSET);
    let mut event = producer.event(Kind::Download);
    event.component = Some(Component::Installer);
    event.partial = Some(installer.clone());
    producer.send(event);
    download.download(
        &format!(
            "{}/runtime-{target}/{INSTALLER_ASSET}",
            super::transport::RELEASE_ROOT
        ),
        &installer,
        INSTALLER_MAX_BYTES,
    )?;
    let mut event = producer.event(Kind::Verify);
    event.component = Some(Component::Installer);
    producer.send(event);
    if identity::digest(&installer)? != pinned {
        return Err(invalid(
            "target installer SHA-256 does not match its checkout pin",
        ));
    }
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o700))?;
    }
    println!(
        "Installing the runtime with the target commit's installer {}",
        &pinned[..12]
    );
    let status = Command::new(&installer)
        .env(notify::CONTEXT_ENV, producer.context())
        .env("CARROT_UPDATE_NOTIFY_STAGING", notify::staging(root))
        .env(
            "CARROT_UPDATE_NOTIFY_PREVIOUS",
            producer.from.as_deref().unwrap_or_default(),
        )
        .env("CARROT_UPDATE_NOTIFY_DELEGATED", "1")
        .arg("--root")
        .arg(candidate)
        .arg("--reuse")
        .arg(root)
        .arg("--reserve-bytes")
        .arg(reserve.to_string())
        .status()?;
    if !status.success() {
        return Err(invalid(format!("target installer failed: {status}")));
    }
    Ok(true)
}

/// Prepare an immutable source/package pair without changing active HEAD or bins.
pub fn prepare(options: StageOptions, download: &impl super::Download) -> Result<String> {
    let root = options.root.canonicalize()?;
    let previous = checkout_sha(&root)?;
    let source = options
        .source
        .unwrap_or_else(|| root.clone())
        .canonicalize()?;
    let target = git(
        &source,
        &[
            "rev-parse",
            "--verify",
            "--end-of-options",
            &format!("{}^{{commit}}", options.target),
        ],
    )?
    .trim()
    .to_owned();
    if !identity::hex(&target, 40) {
        return Err(invalid("target is not an exact source commit"));
    }
    if options.ff_only {
        git(
            &source,
            &["merge-base", "--is-ancestor", &previous, &target],
        )?;
    }
    let remotes = config_values(&root, "^(remote|url)\\.")?;
    let branch = if options.detach {
        None
    } else {
        options.branch.or_else(|| {
            git(&root, &["branch", "--show-current"])
                .ok()
                .map(|branch| branch.trim().to_owned())
                .filter(|branch| !branch.is_empty())
        })
    };
    let reference = options
        .target
        .strip_prefix("refs/remotes/")
        .unwrap_or(&options.target);
    let remote_target = reference.split_once('/').filter(|(remote, _)| {
        remotes
            .iter()
            .any(|(key, _)| key == &format!("remote.{remote}.url"))
    });
    let tracking = branch.as_ref().and_then(|branch| {
        let remote = remote_target
            .map(|(remote, _)| remote.to_owned())
            .or_else(|| {
                git(
                    &root,
                    &["config", "--get", &format!("branch.{branch}.remote")],
                )
                .ok()
                .map(|v| v.trim().to_owned())
            })
            .unwrap_or_else(|| "origin".into());
        if remote != "."
            && !remotes
                .iter()
                .any(|(key, _)| key == &format!("remote.{remote}.url"))
        {
            return None;
        }
        let merge = remote_target
            .map(|(_, branch)| format!("refs/heads/{branch}"))
            .or_else(|| {
                git(
                    &root,
                    &["config", "--get", &format!("branch.{branch}.merge")],
                )
                .ok()
                .map(|v| v.trim().to_owned())
            })
            .unwrap_or_else(|| format!("refs/heads/{branch}"));
        Some((remote, merge))
    });
    let staging = options
        .staging
        .or_else(|| std::env::var_os("STAGING_ROOT").map(PathBuf::from))
        .unwrap_or_else(|| {
            root.parent()
                .unwrap_or(Path::new("/data"))
                .join("safe_staging")
        });
    fs::create_dir_all(&staging)?;
    let staging = staging.canonicalize()?;
    if staging.starts_with(&root)
        || root.starts_with(&staging)
        || fs::metadata(&root)?.dev() != fs::metadata(&staging)?.dev()
    {
        return Err(invalid(
            "source and staging must be separate directories on the same filesystem",
        ));
    }
    let _lock = acquire(&staging)?;
    if staging.join(JOURNAL).try_exists()? {
        return Err(invalid(
            "pending activation journal requires startup recovery",
        ));
    }
    patch::settle(&root, &staging)?;
    let capable = git(
        &source,
        &["show", &format!("{target}:rust/tools/ensure_runtime.sh")],
    )
    .is_ok_and(|script| script.lines().any(|line| line == "delta_update_schema=1"));
    let recoverable = fs::read_to_string(root.join("rust/tools/ensure_runtime.sh"))
        .is_ok_and(|script| script.lines().any(|line| line == "delta_update_schema=1"))
        && staging.file_name() != Some(std::ffi::OsStr::new("transition"));
    if capable && recoverable {
        let producer = stage_producer(&root, &previous, &target);
        producer.emit(Kind::Prepare);
        let result = patch::stage(
            &root,
            &source,
            &staging,
            &previous,
            &target,
            branch,
            tracking,
            options.offline.as_ref(),
            options.reserve,
            download,
        );
        if let Err(error) = &result {
            producer.emit(crate::notify_failure(error));
        }
        return result;
    }
    if !options.allow_legacy_clone {
        return Err(invalid(
            "target or active bootstrap does not support this delta recovery path; use --allow-legacy-clone for a full checkout",
        ));
    }
    clean_pending(&staging)?;
    let finalized = staging.join("finalized");
    clean_unreachable(&finalized, &previous)?;
    let previous_candidate = if finalized.try_exists()? {
        Some(directory_identity(&finalized)?)
    } else {
        None
    };
    if let Ok(ready) = read_ready(&finalized).and_then(|r| {
        if finalized.join(".git").exists() {
            Ok(r)
        } else {
            Err(invalid("delta stub"))
        }
    }) {
        let actual_branch = git(&finalized, &["branch", "--show-current"])?;
        let tracking_matches = branch.as_ref().is_none_or(|branch| {
            let actual = git(
                &finalized,
                &["config", "--get", &format!("branch.{branch}.remote")],
            )
            .ok()
            .map(|remote| {
                (
                    remote.trim().to_owned(),
                    git(
                        &finalized,
                        &["config", "--get", &format!("branch.{branch}.merge")],
                    )
                    .unwrap_or_default()
                    .trim()
                    .to_owned(),
                )
            });
            actual == tracking
        });
        if ready.target_commit == target
            && ready.previous_commit == previous
            && actual_branch.trim() == branch.as_deref().unwrap_or("")
            && config_values(&finalized, "^(remote|url)\\.")? == remotes
            && tracking_matches
            && verify(&finalized, &ready).is_ok()
        {
            return Ok(target);
        }
    }
    let producer = stage_producer(&root, &previous, &target);
    producer.emit(Kind::Prepare);
    let result = (|| {
        let common = PathBuf::from(
            git(
                &source,
                &["rev-parse", "--path-format=absolute", "--git-common-dir"],
            )?
            .trim(),
        );
        let source_bytes = git(&source, &["ls-tree", "-r", "-l", &target])?
            .lines()
            .try_fold(0_u64, |bytes, line| {
                let size = line
                    .split_whitespace()
                    .nth(3)
                    .and_then(|size| size.parse::<u64>().ok())
                    .unwrap_or(0);
                bytes
                    .checked_add(size)
                    .ok_or_else(|| invalid("source size overflow"))
            })?;
        super::ensure_space(
            &staging,
            options.reserve,
            tree_bytes(&common)?
                .checked_add(source_bytes)
                .ok_or_else(|| invalid("source size overflow"))?,
        )?;
        let pending = tempfile::Builder::new()
            .prefix(PENDING_PREFIX)
            .rand_bytes(PENDING_NONCE_LENGTH)
            .tempdir_in(&staging)?;
        let candidate = pending.path().join("checkout");
        let mut event = producer.event(Kind::Download);
        event.component = Some(Component::Git);
        producer.send(event);
        // Same line format as the install stages, for Carrot Web's progress.
        println!("Runtime install progress: Runtime update: preparing the checkout");
        output(
            git_command(&source)
                .args([
                    "clone",
                    "--no-hardlinks",
                    "--no-checkout",
                    "--dissociate",
                    "--",
                ])
                .arg(&source)
                .arg(&candidate),
        )?;
        // A local clone invents origin refs from local heads. They are not the
        // upstream branch inventory used by maintenance/UI, so replace that namespace
        // with the source's actual fetched remote refs before selecting a branch.
        git(&candidate, &["remote", "remove", "origin"])?;
        for (key, value) in &remotes {
            git(&candidate, &["config", "--local", "--add", key, value])?;
        }
        for (key, value) in config_values(&root, "^branch\\.")? {
            git(&candidate, &["config", "--local", "--add", &key, &value])?;
        }
        let upstreams = git(
            &source,
            &[
                "for-each-ref",
                "--format=%(objectname)%09%(refname)%09%(symref)",
                "refs/remotes/",
            ],
        )?;
        for symbolic in [false, true] {
            for line in upstreams.lines() {
                let fields: Vec<_> = line.split('\t').collect();
                if fields.len() != 3
                    || !identity::hex(fields[0], 40)
                    || !fields[1].starts_with("refs/remotes/")
                    || (!fields[2].is_empty() && !fields[2].starts_with("refs/remotes/"))
                {
                    return Err(invalid("invalid upstream branch identity"));
                }
                if symbolic && !fields[2].is_empty() {
                    git(&candidate, &["symbolic-ref", fields[1], fields[2]])?;
                } else if !symbolic && fields[2].is_empty() {
                    git(&candidate, &["update-ref", fields[1], fields[0]])?;
                }
            }
        }
        // Clone normally turns the other local branches into remote-tracking refs.
        // Keep the user's local branch names and commits in the new active checkout.
        let heads = git(
            &root,
            &[
                "for-each-ref",
                "--format=%(objectname)%09%(refname)",
                "refs/heads/",
            ],
        )?;
        for line in heads.lines() {
            let (sha, reference) = line
                .split_once('\t')
                .ok_or_else(|| invalid("invalid source branch reference"))?;
            if !identity::hex(sha, 40) || !reference.starts_with("refs/heads/") {
                return Err(invalid("invalid source branch identity"));
            }
            git(&candidate, &["update-ref", reference, sha])?;
        }

        // The durable selection stamp is generated state, not a local source edit.
        let mut exclude = OpenOptions::new()
            .create(true)
            .append(true)
            .open(candidate.join(".git/info/exclude"))?;
        writeln!(exclude, "\n/{READY}")?;
        drop(exclude);
        if let Some(branch) = &branch {
            git(&candidate, &["check-ref-format", "--branch", branch])?;
            git(&candidate, &["checkout", "-B", branch, &target])?;
            if let Some((remote, merge)) = &tracking {
                git(
                    &candidate,
                    &[
                        "config",
                        "--replace-all",
                        &format!("branch.{branch}.remote"),
                        remote,
                    ],
                )?;
                git(
                    &candidate,
                    &[
                        "config",
                        "--replace-all",
                        &format!("branch.{branch}.merge"),
                        merge,
                    ],
                )?;
            }
        } else {
            git(&candidate, &["checkout", "--detach", &target])?;
        }
        let offline = options.offline.or_else(|| {
            super::repair_package(&finalized, &target).or_else(|| {
                if target == previous {
                    super::repair_package(&root, &target)
                } else {
                    None
                }
            })
        });
        install_candidate(
            &root,
            &candidate,
            offline,
            options.reserve,
            pending.path(),
            &producer,
            download,
        )?;
        let nonce = pending
            .path()
            .file_name()
            .and_then(|s| s.to_str())
            .and_then(pending_nonce)
            .ok_or_else(|| invalid("invalid update transaction nonce"))?
            .to_owned();
        let ready = Ready {
            schema: 1,
            previous_commit: previous,
            target_commit: target.clone(),
            nonce,
        };
        producer.emit(Kind::Verify);
        publish_ready(&root, &candidate, &ready)?;
        if let Some(identity) = previous_candidate {
            unchanged_directory(&finalized, identity)?;
            rustix::fs::renameat_with(
                rustix::fs::CWD,
                &candidate,
                rustix::fs::CWD,
                &finalized,
                rustix::fs::RenameFlags::EXCHANGE,
            )
            .map_err(std::io::Error::from)?;
        } else {
            rustix::fs::renameat_with(
                rustix::fs::CWD,
                &candidate,
                rustix::fs::CWD,
                &finalized,
                rustix::fs::RenameFlags::NOREPLACE,
            )
            .map_err(std::io::Error::from)?;
        }
        sync_directory(pending.path())?;
        sync_directory(&staging)?;
        pending.close()?;
        sync_directory(&staging)?;
        prepared(&producer, &ready);
        Ok(target)
    })();
    producer.report(result, super::notify_failure)
}

fn stage_producer(root: &Path, previous: &str, target: &str) -> Producer {
    let context = std::env::var(notify::CONTEXT_ENV).ok();
    let mut producer = Producer::from_context(
        notify::staging(root),
        context.as_deref(),
        Trigger::SshTransition,
    );
    producer.from = Some(previous.into());
    producer.to = Some(target.into());
    producer
}

fn identity(ready: &Ready) -> Identity {
    Identity {
        previous: ready.previous_commit.clone(),
        target: ready.target_commit.clone(),
        nonce: ready.nonce.clone(),
    }
}

fn prepared(producer: &Producer, ready: &Ready) {
    let mut event = producer.event(Kind::Prepared).identity(&identity(ready));
    event.running = Some(ready.previous_commit.clone());
    producer.send(event);
}

fn publish_ready(root: &Path, candidate: &Path, ready: &Ready) -> Result<()> {
    verify(candidate, ready)?;
    if checkout_sha(root)? != ready.previous_commit {
        return Err(invalid("active source changed while preparing update"));
    }
    sync_tree(candidate)?;
    write_json(&candidate.join(READY), ready)?;
    File::create(candidate.join(".overlay_consistent"))?.sync_all()?;
    sync_directory(candidate)
}

/// Verify an independently finalized legacy updater checkout through the same
/// native package gate and durable selection stamp before startup activation.
pub fn adopt(options: StageOptions, download: &impl super::Download) -> Result<String> {
    let root = options.root.canonicalize()?;
    let staging = options
        .staging
        .or_else(|| std::env::var_os("STAGING_ROOT").map(PathBuf::from))
        .unwrap_or_else(|| {
            root.parent()
                .unwrap_or(Path::new("/data"))
                .join("safe_staging")
        })
        .canonicalize()?;
    if staging.starts_with(&root)
        || root.starts_with(&staging)
        || fs::metadata(&root)?.dev() != fs::metadata(&staging)?.dev()
    {
        return Err(invalid(
            "source and staging must be separate directories on the same filesystem",
        ));
    }
    let _lock = acquire(&staging)?;
    if staging.join(JOURNAL).try_exists()? {
        return Err(invalid(
            "pending activation journal requires startup recovery",
        ));
    }
    clean_pending(&staging)?;
    let candidate = staging.join("finalized");
    let target = checkout_sha(&candidate)?;
    let previous = checkout_sha(&root)?;
    if candidate.join(READY).try_exists()? {
        let ready = read_ready(&candidate)?;
        if ready.target_commit != target || ready.previous_commit != previous {
            return Err(invalid("another native update stamp already exists"));
        }
        verify(&candidate, &ready)?;
        return Ok(target);
    }
    let producer = stage_producer(&root, &previous, &target);
    producer.emit(Kind::Prepare);
    let result = (|| {
        match fs::remove_file(candidate.join(".overlay_consistent")) {
            Ok(()) => sync_directory(&candidate)?,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
            Err(error) => return Err(error.into()),
        }
        let scratch = tempfile::Builder::new()
            .prefix(PENDING_PREFIX)
            .rand_bytes(PENDING_NONCE_LENGTH)
            .tempdir_in(&staging)?;
        install_candidate(
            &root,
            &candidate,
            options.offline,
            options.reserve,
            scratch.path(),
            &producer,
            download,
        )?;
        drop(scratch);
        let token = tempfile::Builder::new()
            .prefix(".update-token-")
            .tempfile_in(&staging)?;
        let nonce = token
            .path()
            .file_name()
            .and_then(|name| name.to_str())
            .and_then(|name| name.strip_prefix(".update-token-"))
            .ok_or_else(|| invalid("invalid update token"))?
            .to_owned();
        let ready = Ready {
            schema: 1,
            previous_commit: previous,
            target_commit: target.clone(),
            nonce,
        };
        producer.emit(Kind::Verify);
        publish_ready(&root, &candidate, &ready)?;
        prepared(&producer, &ready);
        Ok(target)
    })();
    producer.report(result, super::notify_failure)
}

/// Called by the native launcher before starting children, under its boot lock.
/// Atomic exchange keeps a complete checkout at the normal startup path at every
/// crash point. No nonatomic rename fallback is permitted on other filesystems.
pub fn delta_pending(staging: &Path) -> Result<bool> {
    Ok(patch::pending(staging)?.is_some())
}

pub fn delta_trial_active(root: &Path, staging: &Path) -> Result<bool> {
    patch::active_trial_matches(root, staging)
}

pub fn requires_delta_boot(staging: &Path) -> Result<bool> {
    if delta_pending(staging)? {
        return Ok(true);
    }
    let dir = staging.join("finalized");
    if !dir.join(READY).is_file() {
        return Ok(false);
    }
    if !dir.join(".git").exists() {
        return Ok(true);
    }
    let ready = read_ready(&dir)?;
    ready.validate()?;
    Ok(staging
        .join("delta")
        .join(ready.nonce)
        .join("plan.json")
        .is_file())
}

pub fn activate(root: &Path, staging: &Path, _params: &Path) -> Result<bool> {
    if !staging.try_exists()? {
        return Ok(false);
    }
    let root_identity = directory_identity(root)?;
    let staging_identity = directory_identity(staging)?;
    let physical_root = root.canonicalize()?;
    let physical_staging = staging.canonicalize()?;
    if physical_root.starts_with(&physical_staging)
        || physical_staging.starts_with(&physical_root)
        || root_identity.0 != staging_identity.0
    {
        return Err(invalid(
            "source and staging must be separate real directories on the same filesystem",
        ));
    }
    let _lock = acquire(staging)?;
    if let Some(result) = patch::boot(root, staging)? {
        return Ok(result);
    }
    let journal = staging.join(JOURNAL);
    let finalized = staging.join("finalized");
    let pending = match fs::symlink_metadata(&journal) {
        Ok(metadata) if metadata.is_file() => Some(identity::read_json::<Ready>(&journal)?),
        Ok(_) => return Err(invalid("native update journal is not a regular file")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e.into()),
    };
    let recovering = pending.is_some();
    let ready = match pending {
        Some(ready) => ready,
        None => {
            if !finalized.join(READY).try_exists()? {
                return Ok(false);
            }
            read_ready(&finalized)?
        }
    };
    ready.validate()?;
    let notice = |kind, running| {
        let mut event = Observation::new(kind, Trigger::Boot).identity(&identity(&ready));
        event.running = running;
        event.send(&notify::staging(root));
    };
    let exchanged = read_ready(root).is_ok_and(|actual| actual == ready);
    if !exchanged {
        if checkout_sha(root)? != ready.previous_commit {
            if recovering {
                return Err(invalid(
                    "active source changed during native update recovery",
                ));
            }
            notice(Kind::Deferred, None);
            eprintln!("native update postponed: active source changed since staging");
            return Ok(false);
        }
        if read_ready(&finalized)? != ready {
            return Err(invalid("native update readiness does not match journal"));
        }
        let candidate_identity = directory_identity(&finalized)?;
        notice(Kind::Verify, Some(ready.previous_commit.clone()));
        verify(&finalized, &ready)?;
        require_fresh_start(root)?;
        if !recovering {
            write_json(&journal, &ready)?;
        }
        notice(Kind::Exchange, Some(ready.previous_commit.clone()));
        // Recheck namespace identity immediately before exchange. The owned
        // transaction/boot locks exclude cooperating writers; do not exchange a
        // checkout or staging path replaced during Git/package verification.
        unchanged_directory(root, root_identity)?;
        unchanged_directory(staging, staging_identity)?;
        unchanged_directory(&finalized, candidate_identity)?;
        rustix::fs::renameat_with(
            rustix::fs::CWD,
            root,
            rustix::fs::CWD,
            &finalized,
            rustix::fs::RenameFlags::EXCHANGE,
        )
        .map_err(std::io::Error::from)?;
        sync_directory(
            root.parent()
                .ok_or_else(|| invalid("active root has no parent"))?,
        )?;
        sync_directory(staging)?;
        // The exchange moved the directory verified above, unchanged by
        // identity, into place: confirm the swap instead of hashing it again.
        unchanged_directory(root, candidate_identity)?;
        if read_ready(root)? != ready || checkout_sha(root)? != ready.target_commit {
            return Err(invalid("exchanged checkout is not the verified update"));
        }
    } else {
        // Exchanged by an interrupted earlier boot: verify everything again.
        verify(root, &ready)?;
    }
    let backup = ready.backup(staging);
    if finalized.try_exists()? {
        if backup.try_exists()? || checkout_sha(&finalized)? != ready.previous_commit {
            return Err(invalid(
                "conflicting native update backup; preserving both checkouts",
            ));
        }
        fs::rename(&finalized, &backup)?;
        sync_directory(staging)?;
    } else if !backup.is_dir() {
        return Err(invalid("native update backup is missing"));
    }
    arm_trial(root, &backup, &ready)?;
    fs::remove_file(journal)?;
    sync_directory(staging)?;
    notice(Kind::Exchanged, Some(ready.target_commit.clone()));
    notice(Kind::Stabilize, Some(ready.target_commit.clone()));
    Ok(true)
}

/// Only an explicit zero from hardwared permits live trial cleanup.
/// Ignition is independent of selfdriveState.enabled.
pub fn confirmed_disengaged(
    data: &Path,
    prefix: std::result::Result<String, std::env::VarError>,
) -> bool {
    param_is_zero(data, prefix, "IsEngaged")
}

/// Keep aborting an unproven manager restricted to offroad.
pub fn confirmed_offroad(
    data: &Path,
    prefix: std::result::Result<String, std::env::VarError>,
) -> bool {
    param_is_zero(data, prefix, "IsOnroad")
}

fn param_is_zero(
    data: &Path,
    prefix: std::result::Result<String, std::env::VarError>,
    name: &str,
) -> bool {
    use std::env::VarError;
    let path = match prefix {
        Err(VarError::NotPresent) => data.join("params/d").join(name),
        Err(VarError::NotUnicode(_)) => return false,
        Ok(prefix) if prefix.is_empty() => data.join("params").join(name),
        Ok(prefix)
            if prefix.len() <= 100
                && prefix
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-')) =>
        {
            data.join("params").join(prefix).join(name)
        }
        Ok(_) => return false,
    };
    fs::read_to_string(path).is_ok_and(|value| value.trim() == "0")
}

/// `<data>/safe_staging/.update-trial`: the first boots of an exchanged
/// checkout are on trial until its manager has run for two minutes. While it is
/// there, launch_openpilot.sh hands a failed or repeated startup to
/// scripts/runtime_rollback.sh, which exchanges the previous checkout back.
pub fn trial_marker(root: &Path) -> PathBuf {
    root.parent()
        .unwrap_or(Path::new("/data"))
        .join("safe_staging/.update-trial")
}

fn arm_trial(root: &Path, backup: &Path, ready: &Ready) -> Result<()> {
    let marker = trial_marker(root);
    let parent = marker
        .parent()
        .ok_or_else(|| invalid("trial marker has no parent"))?;
    fs::create_dir_all(parent)?;
    let _ = fs::remove_file(parent.join(".update-trial.attempts"));
    let mut file = tempfile::NamedTempFile::new_in(parent)?;
    write!(
        file,
        "backup={}\nprevious={}\ntarget={}\n",
        backup.canonicalize()?.display(),
        ready.previous_commit,
        ready.target_commit
    )?;
    file.as_file().sync_all()?;
    file.persist(&marker).map_err(|e| e.error)?;
    sync_directory(parent)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn releasing_the_staging_lock_releases_inherited_descriptors() {
        let staging = tempfile::tempdir().unwrap();
        let guard = acquire(staging.path()).unwrap();
        let _inherited = guard.0.try_clone().unwrap();
        assert!(acquire(staging.path()).is_err());
        drop(guard);
        assert!(acquire(staging.path()).is_ok());
    }

    #[test]
    fn clean_pending_keeps_the_notification_outbox() {
        let temp = tempfile::tempdir().unwrap();
        let queue = temp.path().join(notify::DIRECTORY);
        fs::create_dir(&queue).unwrap();
        fs::write(queue.join("event-1-1.json"), b"queued").unwrap();
        let pending = temp.path().join(".pending-update-abc123");
        fs::create_dir(&pending).unwrap();

        clean_pending(temp.path()).unwrap();

        assert!(!pending.exists());
        assert_eq!(fs::read(queue.join("event-1-1.json")).unwrap(), b"queued");
    }

    #[test]
    fn changed_directory_identity_is_rejected_without_removing_either_checkout() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("root");
        let original = temp.path().join("original");
        fs::create_dir(&root).unwrap();
        fs::write(root.join("source"), "old source").unwrap();
        let identity = directory_identity(&root).unwrap();
        fs::rename(&root, &original).unwrap();
        fs::create_dir(&root).unwrap();
        fs::write(root.join("source"), "replacement source").unwrap();
        assert!(unchanged_directory(&root, identity).is_err());
        assert_eq!(
            fs::read_to_string(original.join("source")).unwrap(),
            "old source"
        );
        assert_eq!(
            fs::read_to_string(root.join("source")).unwrap(),
            "replacement source"
        );
    }
    #[test]
    fn rejected_update_leaves_the_startup_path_with_its_reason() {
        let temp = tempfile::tempdir().unwrap();
        let staging = &temp.path().join("staging");
        fs::create_dir(staging).unwrap();
        let finalized = staging.join("finalized");
        fs::create_dir(&finalized).unwrap();
        let ready = Ready {
            schema: 1,
            previous_commit: "a".repeat(40),
            target_commit: "c".repeat(40),
            nonce: "abc123".into(),
        };
        write_json(&finalized.join(READY), &ready).unwrap();
        write_json(&staging.join(JOURNAL), &ready).unwrap();
        let rejected = reject(temp.path(), staging, "Update not installed: test").unwrap();
        assert_eq!(rejected, rejected_path(staging, &"c".repeat(40)));
        assert!(!finalized.exists() && !staging.join(JOURNAL).exists());
        assert!(rejected.join(READY).is_file() && rejected.join(JOURNAL).is_file());
        assert_eq!(
            fs::read_to_string(rejected.join("reason.txt")).unwrap(),
            "Update not installed: test\n"
        );
        // Startup then sees nothing to activate.
        let root = temp.path().join("root");
        fs::create_dir(&root).unwrap();
        assert!(!activate(&root, staging, staging).unwrap());
    }
    #[test]
    fn exchange_puts_the_new_checkout_on_trial_with_the_previous_one() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let backup = temp
            .path()
            .join("safe_staging/transition/old_openpilot.abc123");
        fs::create_dir_all(&root).unwrap();
        fs::create_dir_all(&backup).unwrap();
        let ready = Ready {
            schema: 1,
            previous_commit: "a".repeat(40),
            target_commit: "c".repeat(40),
            nonce: "abc123".into(),
        };
        fs::write(
            temp.path().join("safe_staging/.update-trial.attempts"),
            "boot\n",
        )
        .unwrap();
        arm_trial(&root, &backup, &ready).unwrap();
        let marker = trial_marker(&root);
        assert_eq!(marker, temp.path().join("safe_staging/.update-trial"));
        // scripts/runtime_rollback.sh reads these lines with sed.
        assert_eq!(
            fs::read_to_string(&marker).unwrap(),
            format!(
                "backup={}\nprevious={}\ntarget={}\n",
                backup.canonicalize().unwrap().display(),
                "a".repeat(40),
                "c".repeat(40)
            )
        );
        assert!(!temp
            .path()
            .join("safe_staging/.update-trial.attempts")
            .exists());
    }
    #[test]
    fn process_that_exits_after_the_executable_read_does_not_block_exchange() {
        let process = tempfile::tempdir().unwrap();
        let root = Path::new("/data/openpilot");
        let sender = root.join("rust/bin/openpilot-cweb-push");
        let ordinary = root.join("rust/bin/openpilot-manager");
        // The inventory already has the executable path but procfs has removed
        // cmdline (the sender case) or stat (the ordinary owner case).
        assert!(!live_runtime_owner(process.path(), root, &sender));
        assert!(!live_runtime_owner(process.path(), root, &ordinary));
        assert!(process_gone(&std::io::Error::from_raw_os_error(
            rustix::io::Errno::SRCH.raw_os_error()
        )));

        fs::write(process.path().join("cmdline"), b"openpilot-cweb-push\0").unwrap();
        fs::write(process.path().join("stat"), "15 (name with )) S 1").unwrap();
        assert!(live_runtime_owner(process.path(), root, &sender));
        assert!(live_runtime_owner(process.path(), root, &ordinary));
        fs::write(process.path().join("stat"), "15 (name with )) Z 1").unwrap();
        assert!(!live_runtime_owner(process.path(), root, &ordinary));
    }

    #[test]
    fn own_children_are_not_live_old_runtime_owners() {
        let mut child = Command::new("sleep").arg("5").spawn().unwrap();
        assert!(own_descendants().contains(&child.id()));
        assert!(descends_from(child.id(), std::process::id()));
        assert!(!descends_from(std::process::id(), child.id()));
        child.kill().unwrap();
        child.wait().unwrap();
    }
    #[test]
    fn prepared_update_on_another_head_is_removed_and_matching_one_kept() {
        let temp = tempfile::tempdir().unwrap();
        let finalized = temp.path().join("finalized");
        let (a, b) = ("a".repeat(40), "b".repeat(40));
        // No ready marker: not a prepared update, left alone.
        fs::create_dir(&finalized).unwrap();
        clean_unreachable(&finalized, &a).unwrap();
        assert!(finalized.is_dir());
        let ready = Ready {
            schema: 1,
            previous_commit: a.clone(),
            target_commit: "c".repeat(40),
            nonce: "abc123".into(),
        };
        write_json(&finalized.join(READY), &ready).unwrap();
        // HEAD is still the previous commit: kept for activation.
        clean_unreachable(&finalized, &a).unwrap();
        assert!(finalized.join(READY).is_file());
        // HEAD moved elsewhere (manual merge): removed.
        clean_unreachable(&finalized, &b).unwrap();
        assert!(!finalized.exists());
    }
    struct Serve(Vec<u8>, std::sync::Mutex<Vec<String>>);
    impl crate::Download for Serve {
        fn download(&self, url: &str, destination: &Path, _max: u64) -> Result<()> {
            self.1.lock().unwrap().push(url.to_owned());
            fs::write(destination, &self.0)?;
            Ok(())
        }
    }
    fn pinned_candidate(pin: &str) -> tempfile::TempDir {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        fs::create_dir_all(root.join("rust/tools")).unwrap();
        fs::write(
            root.join("rust/tools/ensure_runtime.sh"),
            format!("#!/usr/bin/env bash\ninstaller_sha={pin}\n"),
        )
        .unwrap();
        for args in [
            &["init", "-q"][..],
            &[
                "-c",
                "user.name=t",
                "-c",
                "user.email=t@t",
                "commit",
                "-q",
                "--allow-empty",
                "-m",
                "t",
            ],
        ] {
            assert!(Command::new("git")
                .args(args)
                .current_dir(root)
                .status()
                .unwrap()
                .success());
        }
        temp
    }
    fn sha(bytes: &[u8]) -> String {
        use sha2::{Digest, Sha256};
        format!("{:x}", Sha256::digest(bytes))
    }
    #[test]
    fn target_installer_runs_as_child_with_reuse() {
        let scratch = tempfile::tempdir().unwrap();
        let log = scratch.path().join("args");
        let script = format!("#!/bin/sh\nprintf '%s\\n' \"$@\" > {}\n", log.display());
        let candidate = pinned_candidate(&sha(script.as_bytes()));
        let serve = Serve(script.into_bytes(), Default::default());
        let used = delegate(
            Path::new("/active"),
            candidate.path(),
            7,
            scratch.path(),
            &Producer::new(scratch.path().into(), Trigger::Boot),
            &serve,
        )
        .unwrap();
        assert!(used);
        let target = checkout_sha(candidate.path()).unwrap();
        assert_eq!(
            serve.1.lock().unwrap().as_slice(),
            [format!(
                "{}/runtime-{target}/openpilot-runtime-install",
                crate::transport::RELEASE_ROOT
            )]
        );
        let args = fs::read_to_string(log).unwrap();
        let expected = format!(
            "--root\n{}\n--reuse\n/active\n--reserve-bytes\n7\n",
            candidate.path().display()
        );
        assert_eq!(args, expected);
    }
    #[test]
    fn target_installer_with_wrong_bytes_is_not_run() {
        let scratch = tempfile::tempdir().unwrap();
        let candidate = pinned_candidate(&sha(b"expected"));
        let serve = Serve(b"#!/bin/sh\nexit 0\n".to_vec(), Default::default());
        let error = delegate(
            Path::new("/active"),
            candidate.path(),
            0,
            scratch.path(),
            &Producer::new(scratch.path().into(), Trigger::Boot),
            &serve,
        )
        .unwrap_err();
        assert!(error.to_string().contains("does not match"), "{error}");
    }
    #[test]
    fn same_installer_or_missing_pin_installs_in_process() {
        let scratch = tempfile::tempdir().unwrap();
        let own = identity::digest(Path::new("/proc/self/exe")).unwrap();
        let serve = Serve(Vec::new(), Default::default());
        let candidate = pinned_candidate(&own);
        assert!(!delegate(
            Path::new("/active"),
            candidate.path(),
            0,
            scratch.path(),
            &Producer::new(scratch.path().into(), Trigger::Boot),
            &serve
        )
        .unwrap());
        let bare = tempfile::tempdir().unwrap();
        assert!(!delegate(
            Path::new("/active"),
            bare.path(),
            0,
            scratch.path(),
            &Producer::new(scratch.path().into(), Trigger::Boot),
            &serve
        )
        .unwrap());
        assert!(serve.1.lock().unwrap().is_empty());
    }
    #[test]
    fn failing_target_installer_is_reported_for_fallback() {
        let scratch = tempfile::tempdir().unwrap();
        // An installer from before --reuse rejects the argument with exit 1.
        let script = b"#!/bin/sh\necho 'usage: openpilot-runtime-install' >&2\nexit 1\n".to_vec();
        let candidate = pinned_candidate(&sha(&script));
        let serve = Serve(script, Default::default());
        let error = delegate(
            Path::new("/active"),
            candidate.path(),
            0,
            scratch.path(),
            &Producer::new(scratch.path().into(), Trigger::Boot),
            &serve,
        )
        .unwrap_err();
        assert!(
            error.to_string().contains("target installer failed"),
            "{error}"
        );
    }
}
