mod activation;
mod archive;
mod delta;
#[cfg(test)]
mod delta_tests;
mod identity;
pub mod pack;
pub mod progress;
pub mod transaction;
mod transport;

use identity::{Descriptor, Manifest, MAX_JSON_BYTES};
use std::{
    fs::{self, File, OpenOptions},
    path::{Path, PathBuf},
    process::Command,
};
pub use transport::{CurlDownload, Download};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("{0}")]
    Invalid(String),
    /// The server answered that this asset does not exist (HTTP 404).
    #[error("runtime download failed: HTTP 404 for {0}")]
    NotFound(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
}
pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug)]
pub struct Options {
    pub root: PathBuf,
    pub check: bool,
    pub offline: Option<(PathBuf, PathBuf)>,
    pub reserve_bytes: u64,
    /// Boot spinner shown while installing (best effort, never blocks).
    pub spinner: Option<PathBuf>,
    /// Receives the one-line failure reason for the recovery screen.
    pub failure_file: Option<PathBuf>,
    /// Further checkouts whose generations may supply unchanged files.
    pub reuse: Vec<PathBuf>,
}
const DEFAULT_RESERVE: u64 = 2 * 1024 * 1024 * 1024;
pub(crate) const CACHED_ARCHIVE: &str = ".archive.tar.gz";

impl Options {
    pub fn parse(args: impl Iterator<Item = std::ffi::OsString>) -> Result<Self> {
        let mut args = args;
        let mut root = None;
        let mut archive = None;
        let mut descriptor = None;
        let mut check = false;
        let mut reserve_bytes = DEFAULT_RESERVE;
        let mut spinner = None;
        let mut failure_file = None;
        let mut reuse = Vec::new();
        while let Some(arg) = args.next() {
            match arg.to_str() {
                Some("--root") if root.is_none() => root = Some(PathBuf::from(value(&mut args)?)),
                Some("--archive") if archive.is_none() => archive = Some(PathBuf::from(value(&mut args)?)),
                Some("--descriptor") if descriptor.is_none() => descriptor = Some(PathBuf::from(value(&mut args)?)),
                Some("--reserve-bytes") => reserve_bytes = value(&mut args)?.to_str().ok_or_else(|| invalid("invalid reserve"))?.parse().map_err(|_| invalid("invalid reserve"))?,
                Some("--check") if !check => check = true,
                Some("--spinner") if spinner.is_none() => spinner = Some(PathBuf::from(value(&mut args)?)),
                Some("--failure-file") if failure_file.is_none() => failure_file = Some(PathBuf::from(value(&mut args)?)),
                Some("--reuse") => reuse.push(PathBuf::from(value(&mut args)?)),
                _ => return Err(invalid("usage: openpilot-runtime-install --root ROOT [--check | --archive PATH --descriptor PATH] [--reserve-bytes BYTES] [--spinner PATH] [--failure-file PATH] [--reuse CHECKOUT]...")),
            }
        }
        let offline = match (archive, descriptor) {
            (Some(a), Some(d)) if !check => Some((a, d)),
            (None, None) => None,
            _ => {
                return Err(invalid(
                    "--archive and --descriptor must be provided together without --check",
                ))
            }
        };
        Ok(Self {
            root: root.ok_or_else(|| invalid("--root is required"))?,
            check,
            offline,
            reserve_bytes,
            spinner,
            failure_file,
            reuse,
        })
    }
}
fn value(args: &mut impl Iterator<Item = std::ffi::OsString>) -> Result<std::ffi::OsString> {
    args.next()
        .ok_or_else(|| invalid("argument requires a value"))
}
pub fn invalid(message: impl Into<String>) -> Error {
    Error::Invalid(message.into())
}

pub fn run(options: &Options, download: &impl Download) -> Result<()> {
    use openpilot_update_notify::{self as notify, Producer, Trigger};
    if options.check {
        return run_observed(options, download, None);
    }
    let staging = std::env::var_os("CARROT_UPDATE_NOTIFY_STAGING")
        .map_or_else(|| notify::staging(&options.root), PathBuf::from);
    let context = std::env::var(notify::CONTEXT_ENV).ok();
    let mut producer = Producer::from_context(staging, context.as_deref(), Trigger::Boot);
    producer.from = std::env::var("CARROT_UPDATE_NOTIFY_PREVIOUS").ok();
    let delegated = std::env::var_os("CARROT_UPDATE_NOTIFY_DELEGATED").is_some();
    let result = run_observed(options, download, Some(&producer));
    if delegated {
        result
    } else {
        producer.report(result, notify_failure)
    }
}

fn notify_failure(error: &Error) -> openpilot_update_notify::Kind {
    use openpilot_update_notify::Kind;
    match error {
        Error::Io(error) if error.raw_os_error() == Some(28) => Kind::DiskSpace,
        Error::Invalid(reason)
            if reason.contains("free space") || reason.contains("disk space") =>
        {
            Kind::DiskSpace
        }
        Error::Invalid(reason) if reason.contains("SHA-256") => Kind::ChecksumMismatch,
        _ => Kind::Failed,
    }
}

fn open_package_lock_file(root: &Path) -> Result<File> {
    archive::real_directory(root, Path::new("rust"))?;
    use std::os::unix::fs::OpenOptionsExt;
    let flags = i32::try_from(rustix::fs::OFlags::NOFOLLOW.bits())
        .map_err(|_| invalid("unsupported no-follow flag"))?;
    let lock = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .custom_flags(flags)
        .open(root.join("rust/.runtime-install.lock"))?;
    Ok(lock)
}

fn package_lock(root: &Path) -> Result<File> {
    let lock = open_package_lock_file(root)?;
    rustix::fs::flock(&lock, rustix::fs::FlockOperation::LockExclusive)
        .map_err(std::io::Error::from)?;
    Ok(lock)
}

pub(crate) fn try_package_lock(root: &Path, deadline: std::time::Instant) -> Result<Option<File>> {
    let lock = open_package_lock_file(root)?;
    loop {
        match rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive) {
            Ok(()) => return Ok(Some(lock)),
            Err(error)
                if error == rustix::io::Errno::WOULDBLOCK || error == rustix::io::Errno::AGAIN =>
            {
                if std::time::Instant::now() >= deadline {
                    return Ok(None);
                }
                std::thread::sleep(std::time::Duration::from_millis(25));
            }
            Err(rustix::io::Errno::INTR) => {
                if std::time::Instant::now() >= deadline {
                    return Ok(None);
                }
            }
            Err(error) => return Err(std::io::Error::from(error).into()),
        }
    }
}

fn run_observed(
    options: &Options,
    download: &impl Download,
    producer: Option<&openpilot_update_notify::Producer>,
) -> Result<()> {
    let root = options.root.canonicalize()?;
    let sha = checkout_sha(&root)?;
    let _lock = package_lock(&root)?;
    activation::recover(&root)?;
    if check_installed(&root, &sha).is_ok() {
        if root.join("rust/.runtime-packages").try_exists()? {
            activation::clean_orphans(&root)?;
        }
        return Ok(());
    }
    if options.check {
        return check_installed(&root, &sha);
    }
    let producer = producer.cloned().map(|mut producer| {
        producer.to = Some(sha.clone());
        producer
    });
    // Before the first network request: the release check is already on screen.
    let progress = progress::Progress::start(
        options
            .spinner
            .as_ref()
            .filter(|binary| binary.is_file())
            .map(|binary| progress::Spinner::new(binary.clone(), root.clone())),
        producer.as_ref(),
    );
    ensure_space(&root, options.reserve_bytes, MAX_JSON_BYTES)?;
    let packages = archive::real_directory(&root, Path::new("rust/.runtime-packages"))?;
    activation::clean_pending(&packages)?;
    let staging = tempfile::Builder::new()
        .prefix(".pending-")
        .tempdir_in(&packages)?;
    let descriptor_path = staging.path().join(".runtime-release.json");
    let base = format!("{}/runtime-{sha}", transport::RELEASE_ROOT);
    match &options.offline {
        Some((_, descriptor)) => copy_bounded(descriptor, &descriptor_path, MAX_JSON_BYTES)?,
        None => download.download(
            &format!("{base}/runtime-release.json"),
            &descriptor_path,
            MAX_JSON_BYTES,
        )?,
    }
    let descriptor: Descriptor = identity::read_json(&descriptor_path)?;
    descriptor.validate(&sha)?;
    if descriptor.delta_only() && options.offline.is_some() {
        return Err(invalid("delta-only release requires the online blob store"));
    }
    let source_growth = descriptor.archive.unpacked_bytes.min(128 * 1024 * 1024);
    let growth = descriptor
        .archive
        .bytes
        .checked_add(descriptor.archive.unpacked_bytes)
        .and_then(|n| n.checked_add(source_growth))
        .ok_or_else(|| invalid("package size overflow"))?;
    ensure_space(&root, options.reserve_bytes, growth)?;
    let mut staging = staging;
    let mut delta_installed = false;
    if options.offline.is_none() {
        let mut reuse = vec![root.clone()];
        reuse.extend(options.reuse.iter().cloned());
        // Legacy releases embed the index; newer ones publish runtime-delta.json
        // (absent on releases without a delta index: full package).
        let attempt = (|| {
            if !descriptor.blobs.is_empty() {
                return delta::install(
                    &root,
                    &reuse,
                    staging.path(),
                    &descriptor,
                    delta::Source::Release,
                    download,
                    &progress,
                );
            }
            let index_path = staging.path().join(".runtime-delta.json");
            download.download(
                &format!("{base}/{}", delta::INDEX_ASSET),
                &index_path,
                MAX_JSON_BYTES,
            )?;
            let index: identity::DeltaIndex = identity::read_json(&index_path)?;
            fs::remove_file(&index_path)?;
            index.validate(&descriptor)?;
            delta::install(
                &root,
                &reuse,
                staging.path(),
                &descriptor,
                delta::Source::Store(&index),
                download,
                &progress,
            )
        })();
        match attempt {
            Ok(summary) => {
                println!(
                    "Runtime delta install: reused {} files, downloaded {} files ({} bytes)",
                    summary.reused_files, summary.downloaded_files, summary.downloaded_bytes
                );
                delta_installed = true;
            }
            Err(error) if descriptor.delta_only() => {
                return Err(invalid(format!(
                    "delta-only release has no full archive fallback: {error}"
                )));
            }
            Err(error) => {
                eprintln!("Runtime delta install unavailable; using the full package: {error}");
                let descriptor_bytes = fs::read(&descriptor_path)?;
                staging = tempfile::Builder::new()
                    .prefix(".pending-")
                    .tempdir_in(&packages)?;
                fs::write(
                    staging.path().join(".runtime-release.json"),
                    descriptor_bytes,
                )?;
            }
        }
    }
    if !delta_installed {
        let archive_path = staging.path().join(CACHED_ARCHIVE);
        progress.set(progress::Stage::Downloading {
            files_done: 0,
            files_total: 1,
            done_bytes: 0,
            total_bytes: descriptor.archive.bytes,
            partial: Some(archive_path.clone()),
            full: true,
        });
        match &options.offline {
            Some((archive, _)) => copy_bounded(archive, &archive_path, descriptor.archive.bytes)?,
            None => download.download(
                &format!("{base}/{}", descriptor.archive.name),
                &archive_path,
                descriptor.archive.bytes,
            )?,
        }
        if let Some(producer) = &producer {
            let mut event = producer.event(openpilot_update_notify::Kind::Verify);
            event.component = Some(openpilot_update_notify::Component::FullArchive);
            producer.send(event);
        }
        if fs::metadata(&archive_path)?.len() != descriptor.archive.bytes
            || identity::digest(&archive_path)? != descriptor.archive.sha256
        {
            return Err(invalid("archive bytes or SHA-256 mismatch"));
        }
        if options.offline.is_none() {
            println!(
                "Runtime full install: downloaded the full package ({} bytes)",
                descriptor.archive.bytes
            );
        }
        progress.set(progress::Stage::Extracting);
        // Keep exactly this generation's verified compressed package for offline
        // repair. The space reservation above already includes these bytes; normal
        // generation cleanup also retires the cache with its owning generation.
        archive::extract(&archive_path, staging.path(), &descriptor)?;
    }
    progress.set(progress::Stage::Verifying);
    identity::verify_generation(staging.path(), &descriptor)?;
    activation::activate(&root, staging, &descriptor)?;
    check_installed(&root, &sha)?;
    delta::clean_store(&root);
    Ok(())
}

/// One line for the recovery screen; the full error stays in the log.
pub fn write_failure(path: &Path, error: &Error) {
    let line: String = error
        .to_string()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
        .chars()
        .take(300)
        .collect();
    if let Err(write) = fs::write(path, format!("{line}\n")) {
        eprintln!("runtime installer failure note {}: {write}", path.display());
    }
}

/// Only reuse a complete, regular, exact-source archive; active executables may
/// be damaged, which is precisely why repair must not depend on their hashes.
pub(crate) fn repair_package(root: &Path, sha: &str) -> Option<(PathBuf, PathBuf)> {
    let read = || -> Result<(PathBuf, PathBuf)> {
        let generation = activation::active_generation(root)?;
        let descriptor_path = generation.join(".runtime-release.json");
        let archive_path = generation.join(CACHED_ARCHIVE);
        if !fs::symlink_metadata(&descriptor_path)?.is_file()
            || !fs::symlink_metadata(&archive_path)?.is_file()
        {
            return Err(invalid("offline repair cache must contain regular files"));
        }
        let descriptor: Descriptor = identity::read_json(&descriptor_path)?;
        descriptor.validate(sha)?;
        let expected_prefix = format!("gen-{sha}-{}-", descriptor.archive.sha256);
        if !generation
            .file_name()
            .and_then(|s| s.to_str())
            .is_some_and(|s| s.starts_with(&expected_prefix))
            || fs::metadata(&archive_path)?.len() != descriptor.archive.bytes
            || identity::digest(&archive_path)? != descriptor.archive.sha256
        {
            return Err(invalid("offline repair cache identity or digest mismatch"));
        }
        Ok((archive_path, descriptor_path))
    };
    match read() {
        Ok(package) => Some(package),
        Err(Error::Io(error)) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => {
            eprintln!("Local repair package unavailable: {error}");
            None
        }
    }
}

pub(crate) fn checkout_sha(root: &Path) -> Result<String> {
    let output = Command::new("git")
        .args(["rev-parse", "--verify", "HEAD"])
        .current_dir(root)
        .output()?;
    let sha = String::from_utf8(output.stdout)
        .map_err(|_| invalid("git returned non-UTF8 SHA"))?
        .trim()
        .to_owned();
    if !output.status.success() || !identity::hex(&sha, 40) {
        return Err(invalid("checkout has no valid full source SHA"));
    }
    Ok(sha)
}

fn check_installed(root: &Path, sha: &str) -> Result<()> {
    let manifest: Manifest = identity::read_json(&root.join("rust/runtime-manifest.json"))?;
    manifest.validate(sha)?;
    if fs::symlink_metadata(root.join("rust/.runtime-active")).is_err() {
        return identity::verify_files(root, &manifest);
    }
    let generation = activation::active_generation(root)?;
    let descriptor: Descriptor = identity::read_json(&generation.join(".runtime-release.json"))?;
    descriptor.validate(sha)?;
    for (path, expected) in [
        ("rust/bin", generation.join("rust/bin")),
        (
            "rust/runtime-manifest.json",
            generation.join("rust/runtime-manifest.json"),
        ),
    ] {
        if root.join(path).canonicalize()? != expected.canonicalize()? {
            return Err(invalid("runtime paths do not refer to active generation"));
        }
    }
    // `rust/bin` and the manifest are the generation's own files, so hashing
    // the generation covers them; hash only the checkout's other assets again.
    identity::verify_generation(&generation, &descriptor)?;
    identity::verify_files_outside_bin(root, &manifest)
}

fn ensure_space(root: &Path, reserve: u64, growth: u64) -> Result<()> {
    let stat = rustix::fs::statvfs(root).map_err(std::io::Error::from)?;
    let available = stat
        .f_bavail
        .checked_mul(stat.f_frsize)
        .ok_or_else(|| invalid("available space overflow"))?;
    let needed = reserve
        .checked_add(growth)
        .ok_or_else(|| invalid("required space overflow"))?;
    if available < needed {
        return Err(invalid(format!("insufficient disk space: {available} available, {needed} required; user data was not removed")));
    }
    Ok(())
}

pub(crate) fn copy_bounded(source: &Path, dest: &Path, max: u64) -> Result<()> {
    use std::io::Read;
    let mut input =
        File::open(source)?.take(max.checked_add(1).ok_or_else(|| invalid("size overflow"))?);
    let mut output = File::create(dest)?;
    if std::io::copy(&mut input, &mut output)? > max {
        return Err(invalid("input exceeds declared size limit"));
    }
    output.sync_all()?;
    Ok(())
}
