//! Delta install: files whose SHA-256 already exists in an installed
//! generation are hard-linked; only the rest are downloaded as per-file
//! release assets. Only archive-backed releases permit a full fallback.
//!
//! Downloaded files stay in `BLOB_STORE` only after they pass SHA-256, so an
//! interrupted run resumes with the remaining files and ends with the same
//! generation. The store is removed after a successful activation.
use crate::{
    activation::{sync_directory, valid_name},
    archive::real_directory,
    copy_bounded,
    identity::{self, Blob, DeltaIndex, Descriptor, Manifest, MAX_JSON_BYTES},
    invalid,
    progress::{Progress, Stage},
    transport::{Download, RELEASE_ROOT},
    Result,
};
use flate2::read::GzDecoder;
use std::{
    collections::{BTreeMap, HashMap},
    fs::{self, File},
    io::Read,
    os::unix::fs::PermissionsExt,
    panic::{catch_unwind, AssertUnwindSafe},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Mutex,
    },
    thread,
};

const MAX_PARALLEL_DOWNLOADS: usize = 4;
pub(crate) const BLOB_STORE: &str = "rust/.runtime-packages/.delta-blobs";
pub(crate) const MANIFEST_ASSET: &str = "runtime-manifest.json";
pub(crate) const INDEX_ASSET: &str = "runtime-delta.json";

/// The per-file index and where its blobs are downloaded from.
#[derive(Clone, Copy)]
pub(crate) enum Source<'a> {
    /// Legacy layout (0817ebb46, b7966234a): index in the descriptor, blobs
    /// in the commit release.
    Release,
    /// `runtime-delta.json`: blobs in the shared store, one release per shard.
    Store(&'a DeltaIndex),
}
impl<'a> Source<'a> {
    fn blobs(self, descriptor: &'a Descriptor) -> &'a [Blob] {
        match self {
            Source::Release => &descriptor.blobs,
            Source::Store(index) => &index.blobs,
        }
    }
    fn url(self, base: &str, blob: &Blob) -> String {
        match self {
            Source::Release => format!("{base}/{}", blob.asset()),
            Source::Store(index) => format!(
                "{RELEASE_ROOT}/{}/{}",
                index.store.tag(&blob.sha256),
                blob.asset()
            ),
        }
    }
}

#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Summary {
    pub reused_files: usize,
    pub downloaded_files: usize,
    pub downloaded_bytes: u64,
    pub need_bytes: u64,
}

pub(crate) fn mode(executable: bool) -> u32 {
    if executable {
        0o755
    } else {
        0o644
    }
}

pub(crate) fn install(
    root: &Path,
    reuse: &[PathBuf],
    staging: &Path,
    descriptor: &Descriptor,
    source: Source<'_>,
    download: &impl Download,
    progress: &Progress,
) -> Result<Summary> {
    install_reserved(
        root, reuse, staging, descriptor, source, download, progress, 0,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn install_reserved(
    root: &Path,
    reuse: &[PathBuf],
    staging: &Path,
    descriptor: &Descriptor,
    source: Source<'_>,
    download: &impl Download,
    progress: &Progress,
    reserve: u64,
) -> Result<Summary> {
    let index = source.blobs(descriptor);
    let base = format!("{RELEASE_ROOT}/runtime-{}", descriptor.source_commit);
    if index.is_empty() {
        return Err(invalid("release has no per-file delta index"));
    }
    real_directory(staging, Path::new("rust"))?;
    let manifest_path = staging.join("rust/runtime-manifest.json");
    download.download(
        &format!("{base}/{MANIFEST_ASSET}"),
        &manifest_path,
        MAX_JSON_BYTES,
    )?;
    if identity::digest(&manifest_path)? != descriptor.manifest_sha256 {
        return Err(invalid("release manifest SHA-256 mismatch"));
    }
    let manifest: Manifest = identity::read_json(&manifest_path)?;
    manifest.validate(&descriptor.source_commit)?;
    let blobs: HashMap<&str, &Blob> = index
        .iter()
        .map(|blob| (blob.sha256.as_str(), blob))
        .collect();
    // sha256 -> (blob, mode of the first path using it)
    let mut needed: BTreeMap<&str, (&Blob, u32)> = BTreeMap::new();
    let mut unpacked = fs::metadata(&manifest_path)?.len();
    for artifact in &manifest.files {
        let blob = blobs
            .get(artifact.sha256.as_str())
            .ok_or_else(|| invalid(format!("delta index lacks {}", artifact.path.display())))?;
        unpacked = unpacked
            .checked_add(blob.bytes)
            .ok_or_else(|| invalid("delta size overflow"))?;
        needed
            .entry(artifact.sha256.as_str())
            .or_insert((blob, mode(artifact.executable)));
    }
    if unpacked != descriptor.archive.unpacked_bytes {
        return Err(invalid("delta index size differs from sealed package"));
    }
    let store = root.join(BLOB_STORE);
    progress.set(Stage::Linking);
    let mut local = local_files(&store, reuse, &needed)?;
    let mut missing: Vec<_> = needed
        .iter()
        .filter(|(sha, _)| !local.contains_key(**sha))
        .map(|(_, &(blob, mode))| (blob, mode))
        .collect();
    let total_bytes = missing
        .iter()
        .try_fold(0_u64, |sum, (blob, _)| sum.checked_add(blob.packed_bytes))
        .ok_or_else(|| invalid("delta download size overflow"))?;
    // All packed and unpacked sizes bound concurrent .part and .tmp files,
    // plus one overflow-detection byte in either phase of each active job.
    let mut growth = total_bytes
        .checked_add(missing.len().min(MAX_PARALLEL_DOWNLOADS) as u64)
        .ok_or_else(|| invalid("delta size overflow"))?;
    for (blob, _) in &missing {
        growth = growth
            .checked_add(blob.bytes)
            .ok_or_else(|| invalid("delta size overflow"))?;
    }
    if reserve > 0 {
        // Also allow for the immutable patch and rollback copies of packaged
        // source assets; the Git tree may contain only tiny LFS pointers.
        for file in manifest
            .files
            .iter()
            .filter(|f| identity::source_asset(&f.path))
        {
            let old = fs::symlink_metadata(root.join(&file.path)).map_or(0, |m| m.len());
            growth = growth
                .checked_add(blobs[file.sha256.as_str()].bytes)
                .and_then(|n| n.checked_add(old))
                .ok_or_else(|| invalid("asset size overflow"))?;
        }
    }
    let store = real_directory(root, Path::new(BLOB_STORE))?;
    clean_partials(&store)?;
    crate::ensure_space(&store, reserve, growth)?;
    let (downloaded_files, downloaded_bytes) = download_missing(
        &store,
        &mut missing,
        total_bytes,
        source,
        &base,
        download,
        |stage| progress.set(stage),
    )?;
    let summary = Summary {
        need_bytes: growth,
        reused_files: needed.len() - downloaded_files,
        downloaded_files,
        downloaded_bytes,
    };
    local.extend(
        missing
            .iter()
            .map(|(blob, _)| (blob.sha256.clone(), store.join(&blob.sha256))),
    );
    progress.set(Stage::Linking);
    for artifact in &manifest.files {
        let source = local
            .get(&artifact.sha256)
            .ok_or_else(|| invalid("delta source vanished"))?;
        let destination = staging.join(&artifact.path);
        let parent = artifact
            .path
            .parent()
            .ok_or_else(|| invalid("artifact has no parent"))?;
        real_directory(staging, parent)?;
        place(source, &destination, mode(artifact.executable))?;
    }
    Ok(summary)
}

pub(super) fn download_missing(
    store: &Path,
    missing: &mut [(&Blob, u32)],
    total_bytes: u64,
    source: Source<'_>,
    base: &str,
    download: &impl Download,
    publish: impl Fn(Stage) + Sync,
) -> Result<(usize, u64)> {
    if missing.is_empty() {
        return Ok((0, 0));
    }
    missing.sort_unstable_by(|(a, _), (b, _)| {
        b.packed_bytes
            .cmp(&a.packed_bytes)
            .then_with(|| a.sha256.cmp(&b.sha256))
    });
    let missing = &*missing;
    let next = AtomicUsize::new(0);
    let failed = AtomicBool::new(false);
    let first_error = Mutex::new(None);
    let completed = Mutex::new((0, 0));
    let report = |(files_done, done_bytes)| {
        publish(Stage::Downloading {
            files_done,
            files_total: missing.len(),
            done_bytes,
            total_bytes,
            partial: None,
            full: false,
        })
    };
    let fail = |error| {
        if !failed.swap(true, Ordering::SeqCst) {
            *first_error.lock().unwrap() = Some(error);
        }
    };
    report((0, 0));
    thread::scope(|scope| {
        for _ in 0..missing.len().min(MAX_PARALLEL_DOWNLOADS) {
            let worker = thread::Builder::new().spawn_scoped(scope, || {
                let result = catch_unwind(AssertUnwindSafe(|| {
                    while !failed.load(Ordering::SeqCst) {
                        let index = next.fetch_add(1, Ordering::Relaxed);
                        let Some(&(blob, mode)) = missing.get(index) else {
                            break;
                        };
                        // A different worker may have failed while we claimed this index.
                        if failed.load(Ordering::SeqCst) {
                            break;
                        }
                        fetch(
                            store,
                            &source.url(base, blob),
                            blob,
                            mode,
                            download,
                            &failed,
                        )?;
                        let mut done = completed.lock().unwrap();
                        done.0 += 1;
                        done.1 += blob.packed_bytes;
                        report(*done);
                    }
                    Ok(())
                }));
                match result {
                    Ok(Ok(())) => (),
                    Ok(Err(error)) => fail(error),
                    Err(_) => fail(invalid("delta download worker panicked")),
                }
            });
            if let Err(error) = worker {
                fail(error.into());
                break;
            }
        }
    });
    if let Some(error) = first_error.into_inner().unwrap() {
        return Err(error);
    }
    Ok(completed.into_inner().unwrap())
}

/// Existing files are candidates only after their bytes match the sealed
/// SHA-256 again; a damaged local copy is downloaded instead.
fn local_files(
    store: &Path,
    reuse: &[PathBuf],
    needed: &BTreeMap<&str, (&Blob, u32)>,
) -> Result<HashMap<String, PathBuf>> {
    let mut candidates: BTreeMap<String, Vec<PathBuf>> = BTreeMap::new();
    for sha in needed.keys() {
        candidates
            .entry((*sha).to_owned())
            .or_default()
            .push(store.join(sha));
    }
    for root in reuse {
        let generations = root.join("rust/.runtime-packages");
        let Ok(entries) = fs::read_dir(&generations) else {
            continue;
        };
        for entry in entries.flatten() {
            let generation = entry.path();
            let named = entry.file_name().to_str().is_some_and(valid_name);
            if !named || !entry.file_type().is_ok_and(|kind| kind.is_dir()) {
                continue;
            }
            let Ok(manifest) =
                identity::read_json::<Manifest>(&generation.join("rust/runtime-manifest.json"))
            else {
                continue;
            };
            for artifact in manifest.files {
                if identity::allowed_artifact(&artifact.path) {
                    if let Some(paths) = candidates.get_mut(&artifact.sha256) {
                        paths.push(generation.join(&artifact.path));
                    }
                }
            }
        }
    }
    let mut found = HashMap::new();
    for (sha, paths) in candidates {
        let (blob, _) = needed[sha.as_str()];
        if let Some(path) = paths.into_iter().find(|path| matches(path, blob)) {
            found.insert(sha, path);
        }
    }
    Ok(found)
}

fn matches(path: &Path, blob: &Blob) -> bool {
    fs::symlink_metadata(path).is_ok_and(|m| m.is_file() && m.len() == blob.bytes)
        && identity::digest(path).is_ok_and(|digest| digest == blob.sha256)
}

fn fetch(
    store: &Path,
    url: &str,
    blob: &Blob,
    mode: u32,
    download: &impl Download,
    cancelled: &AtomicBool,
) -> Result<()> {
    let files = Partials {
        part: store.join(format!(".part-{}", blob.sha256)),
        unpacked: store.join(format!(".tmp-{}", blob.sha256)),
    };
    download.download_cancellable(url, &files.part, blob.packed_bytes, cancelled)?;
    if fs::metadata(&files.part)?.len() != blob.packed_bytes {
        return Err(invalid(format!("{} size mismatch", blob.asset())));
    }
    let bound = blob
        .bytes
        .checked_add(1)
        .ok_or_else(|| invalid("blob size overflow"))?;
    let mut input = GzDecoder::new(File::open(&files.part)?).take(bound);
    let mut output = File::create(&files.unpacked)?;
    let written = std::io::copy(&mut input, &mut output)?;
    output.sync_all()?;
    if written != blob.bytes || identity::digest(&files.unpacked)? != blob.sha256 {
        return Err(invalid(format!(
            "downloaded file SHA-256 mismatch: {}",
            blob.asset()
        )));
    }
    fs::set_permissions(&files.unpacked, fs::Permissions::from_mode(mode))?;
    fs::rename(&files.unpacked, store.join(&blob.sha256))?;
    sync_directory(store)
}

struct Partials {
    part: PathBuf,
    unpacked: PathBuf,
}

impl Drop for Partials {
    fn drop(&mut self) {
        for path in [&self.part, &self.unpacked] {
            match fs::remove_file(path) {
                Ok(()) => (),
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
                Err(error) => eprintln!("delta partial cleanup {}: {error}", path.display()),
            }
        }
    }
}

/// A hard link shares the inode, so it is used only when the mode matches.
pub(crate) fn place(source: &Path, destination: &Path, mode: u32) -> Result<()> {
    if fs::metadata(source)?.permissions().mode() & 0o7777 == mode
        && fs::hard_link(source, destination).is_ok()
    {
        return Ok(());
    }
    copy_bounded(source, destination, fs::metadata(source)?.len())?;
    fs::set_permissions(destination, fs::Permissions::from_mode(mode))?;
    Ok(())
}

fn clean_partials(store: &Path) -> Result<()> {
    for entry in fs::read_dir(store)? {
        let entry = entry?;
        let partial = entry
            .file_name()
            .to_str()
            .is_some_and(|name| name.starts_with(".part-") || name.starts_with(".tmp-"));
        if partial && entry.file_type()?.is_file() {
            fs::remove_file(entry.path())?;
        }
    }
    Ok(())
}

/// Called after activation; verified blobs are then held by the generation.
pub(crate) fn clean_store(root: &Path) {
    match fs::remove_dir_all(root.join(BLOB_STORE)) {
        Ok(()) => (),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
        Err(error) => eprintln!("delta store cleanup: {error}"),
    }
}
