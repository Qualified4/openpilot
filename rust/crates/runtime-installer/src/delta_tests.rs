//! Delta install against real sealed packages built by `pack::run`.
use crate::{
    activation, delta::BLOB_STORE, identity, pack, run, transport, Download, Options, Result,
};
use flate2::{write::GzEncoder, Compression};
use std::{
    fs,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    process::Command,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Condvar, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

fn git(root: &Path, args: &[&str]) -> String {
    let output = Command::new("git")
        .args(["-c", "user.name=t", "-c", "user.email=t@t"])
        .args(args)
        .current_dir(root)
        .output()
        .unwrap();
    assert!(output.status.success(), "{output:?}");
    String::from_utf8(output.stdout).unwrap().trim().to_owned()
}

fn commit(root: &Path) -> String {
    git(root, &["commit", "--allow-empty", "-q", "-m", "release"]);
    git(root, &["rev-parse", "HEAD"])
}

fn elf(tag: &str) -> Vec<u8> {
    let mut bytes = vec![0_u8; 64];
    bytes[..7].copy_from_slice(b"\x7fELF\x02\x01\x01");
    bytes[18..20].copy_from_slice(&183_u16.to_le_bytes());
    bytes[20..24].copy_from_slice(&1_u32.to_le_bytes());
    bytes[52..54].copy_from_slice(&64_u16.to_le_bytes());
    bytes.extend_from_slice(tag.as_bytes());
    bytes
}

const BINARIES: [&str; 16] = [
    "openpilot-launch",
    "openpilot-runtime-install",
    "openpilot-manager",
    "openpilot-process-child",
    "openpilot-reboot",
    "openpilot-startup-recovery",
    "openpilot-carrot-recovery",
    "openpilot-carrot-web-watchdog",
    "openpilot-carrot-server",
    "openpilot-agnos",
    "openpilot-agnos-updater",
    "openpilot-text-window",
    "openpilot-usbgpu-model",
    "openpilot-bootlog",
    "openpilot-usbgpu-worker",
    "openpilot-usbgpu-probe",
];

/// Package members for one release; `changed` binaries get new bytes.
fn members(version: &str, changed: &[&str]) -> Vec<(String, Vec<u8>, bool)> {
    let mut files: Vec<_> = BINARIES
        .iter()
        .map(|name| {
            let tag = if changed.contains(name) {
                version
            } else {
                "base"
            };
            (
                format!("rust/bin/{name}"),
                elf(&format!("{name}-{tag}")),
                true,
            )
        })
        .collect();
    files.push((
        "rust/bin/usbgpu-assets/model.bin".into(),
        format!(
            "weights-{}",
            if changed.contains(&"assets") {
                version
            } else {
                "base"
            }
        )
        .repeat(1000)
        .into_bytes(),
        false,
    ));
    files
}

fn manifest_data(sha: &str, files: &[(String, Vec<u8>, bool)]) -> Vec<u8> {
    let manifest = serde_json::json!({
        "schema": 1,
        "source_commit": sha,
        "agnos_version": "19.8-carrot-bt1",
        "files": files.iter().map(|(path, data, executable)| serde_json::json!({
            "path": path,
            "sha256": format!("{:x}", <sha2::Sha256 as sha2::Digest>::digest(data)),
            "executable": executable,
        })).collect::<Vec<_>>(),
    });
    serde_json::to_vec_pretty(&manifest).unwrap()
}

/// Seals a package exactly like the release recipe, then indexes it.
fn release(sha: &str, files: &[(String, Vec<u8>, bool)], indexed: bool) -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    let manifest = manifest_data(sha, files);
    let name = format!("openpilot-rust-{sha}-aarch64.tar.gz");
    let mut builder = tar::Builder::new(GzEncoder::new(
        fs::File::create(dir.path().join(&name)).unwrap(),
        Compression::fast(),
    ));
    let mut unpacked = manifest.len() as u64;
    let mut append = |path: &str, data: &[u8], mode: u32| {
        let mut header = tar::Header::new_gnu();
        header.set_size(data.len() as u64);
        header.set_mode(mode);
        header.set_cksum();
        builder.append_data(&mut header, path, data).unwrap();
    };
    for (path, data, executable) in files {
        append(path, data, if *executable { 0o755 } else { 0o644 });
        unpacked += data.len() as u64;
    }
    append("rust/runtime-manifest.json", &manifest, 0o644);
    builder.into_inner().unwrap().finish().unwrap();
    fs::write(dir.path().join("runtime-manifest.json"), &manifest).unwrap();
    let archive = dir.path().join(&name);
    let descriptor = serde_json::json!({
        "schema": 1,
        "source_commit": sha,
        "architecture": "aarch64",
        "agnos_version": "19.8-carrot-bt1",
        "manifest_sha256": format!("{:x}", <sha2::Sha256 as sha2::Digest>::digest(&manifest)),
        "archive": {
            "name": name,
            "sha256": identity::digest(&archive).unwrap(),
            "bytes": fs::metadata(&archive).unwrap().len(),
            "unpacked_bytes": unpacked,
        },
    });
    fs::write(
        dir.path().join("runtime-release.json"),
        serde_json::to_vec(&descriptor).unwrap(),
    )
    .unwrap();
    if indexed {
        pack::run(dir.path(), dir.path(), identity::BlobStore::CURRENT).unwrap();
    }
    dir
}

/// Rewrites an indexed release into the 0817ebb46/b7966234a layout: the
/// index sits in `runtime-release.json` and there is no `runtime-delta.json`.
fn legacy(dir: &Path) {
    let index: serde_json::Value =
        serde_json::from_slice(&fs::read(dir.join("runtime-delta.json")).unwrap()).unwrap();
    let path = dir.join("runtime-release.json");
    let mut descriptor: serde_json::Value =
        serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    descriptor["blobs"] = index["blobs"].clone();
    fs::write(&path, serde_json::to_vec(&descriptor).unwrap()).unwrap();
    fs::remove_file(dir.join("runtime-delta.json")).unwrap();
}

fn blob_name(data: &[u8]) -> String {
    format!("blob-{:x}.gz", <sha2::Sha256 as sha2::Digest>::digest(data))
}

/// Serves one release directory by asset name and records every request.
struct Mirror {
    dir: PathBuf,
    requests: Mutex<Vec<String>>,
    /// `<release tag>/<asset>` per request.
    urls: Mutex<Vec<String>>,
    fail_blobs_after: Option<usize>,
    fail_archive: bool,
    corrupt: Option<String>,
    missing: Option<String>,
}
impl Mirror {
    fn new(dir: &Path) -> Self {
        Self {
            dir: dir.to_path_buf(),
            requests: Mutex::default(),
            urls: Mutex::default(),
            fail_blobs_after: None,
            fail_archive: false,
            corrupt: None,
            missing: None,
        }
    }
    /// Release tags blobs were requested from.
    fn blob_tags(&self) -> Vec<String> {
        self.urls
            .lock()
            .unwrap()
            .iter()
            .filter(|u| u.contains("/blob-"))
            .map(|u| u.split('/').next().unwrap().to_owned())
            .collect()
    }
    fn blobs(&self) -> usize {
        self.requests
            .lock()
            .unwrap()
            .iter()
            .filter(|n| n.starts_with("blob-"))
            .count()
    }
    fn archive(&self) -> bool {
        self.requests
            .lock()
            .unwrap()
            .iter()
            .any(|n| n.ends_with(".tar.gz"))
    }
}
impl Download for Mirror {
    fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
        let name = url.rsplit('/').next().unwrap().to_owned();
        let path = url.strip_prefix(transport::RELEASE_ROOT).unwrap();
        self.urls
            .lock()
            .unwrap()
            .push(path.trim_start_matches('/').to_owned());
        let mut requests = self.requests.lock().unwrap();
        requests.push(name.clone());
        let fail_blob = name.starts_with("blob-")
            && self.fail_blobs_after.is_some_and(|n| {
                requests
                    .iter()
                    .filter(|asset| asset.starts_with("blob-"))
                    .count()
                    > n
            });
        drop(requests);
        if self.missing.as_deref() == Some(name.as_str()) {
            return Err(crate::invalid("simulated 404"));
        }
        if fail_blob {
            return Err(crate::invalid("simulated interruption"));
        }
        if name.ends_with(".tar.gz") && self.fail_archive {
            return Err(crate::invalid("simulated network loss"));
        }
        let mut data = fs::read(self.dir.join(&name))?;
        if self.corrupt.as_deref() == Some(name.as_str()) {
            let middle = data.len() / 2;
            data[middle] ^= 0xff;
        }
        if data.len() as u64 > max_bytes {
            return Err(crate::invalid("too large"));
        }
        fs::write(destination, data)?;
        Ok(())
    }
}

fn options(root: &Path) -> Options {
    Options {
        root: root.to_path_buf(),
        check: false,
        offline: None,
        reserve_bytes: 0,
        spinner: None,
        failure_file: None,
        reuse: Vec::new(),
    }
}

fn checkout() -> tempfile::TempDir {
    let root = tempfile::tempdir().unwrap();
    git(root.path(), &["init", "-q"]);
    root
}

/// Installs v1 in full and returns the checkout plus the v1 manifest files.
fn installed() -> (tempfile::TempDir, Vec<(String, Vec<u8>, bool)>) {
    let root = checkout();
    let sha = commit(root.path());
    let files = members("v1", &[]);
    let published = release(&sha, &files, false);
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert!(mirror.archive());
    (root, files)
}

fn assert_installed(root: &Path, files: &[(String, Vec<u8>, bool)]) {
    for (path, data, _) in files {
        assert_eq!(&fs::read(root.join(path)).unwrap(), data, "{path}");
    }
    let mut check = options(root);
    check.check = true;
    run(&check, &Mirror::new(Path::new("/nonexistent"))).unwrap();
    assert!(!root.join(BLOB_STORE).exists(), "delta store retained");
}

/// A schema-1 installer sees the usual descriptor and shared index. Neither
/// the release nor the comparison directory contains a full runtime archive.
#[test]
fn sparse_release_repairs_one_file_and_bootstraps_from_store() {
    let (root, old) = installed();
    let base = release(&git(root.path(), &["rev-parse", "HEAD"]), &old, true);
    let store = identity::BlobStore::CURRENT;
    let index: identity::DeltaIndex =
        identity::read_json(&base.path().join("runtime-delta.json")).unwrap();
    let mut sizes: std::collections::BTreeMap<_, _> = index
        .blobs
        .into_iter()
        .map(|b| (b.sha256, b.packed_bytes))
        .collect();
    let sha = commit(root.path());
    let files = members("new", &["openpilot-launch", "openpilot-manager"]);
    let target = tempfile::tempdir().unwrap();
    let overlay = tempfile::tempdir().unwrap();
    for (path, data, _) in files.iter().filter(|entry| !old.contains(entry)) {
        let dst = overlay.path().join(path);
        fs::create_dir_all(dst.parent().unwrap()).unwrap();
        fs::write(dst, data).unwrap();
    }
    let dir = target.path();
    fs::write(
        dir.join("runtime-manifest.json"),
        manifest_data(&sha, &files),
    )
    .unwrap();
    let report = pack::from_dir(dir, dir, overlay.path(), base.path(), store, &sizes).unwrap();
    assert_eq!(report.files, files.len());
    assert_eq!(
        fs::read_dir(dir)
            .unwrap()
            .filter(|f| f
                .as_ref()
                .unwrap()
                .file_name()
                .to_string_lossy()
                .starts_with("blob-"))
            .count(),
        2
    );
    let desc: identity::Descriptor =
        identity::read_json(&dir.join("runtime-release.json")).unwrap();
    desc.validate(&sha).unwrap();
    assert!(!dir.join(desc.archive.name).exists());
    let mirror = Mirror::new(dir);
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 2);
    assert!(!mirror.archive());
    assert_installed(root.path(), &files);

    // Put unchanged store objects within reach of the mirror for a clean
    // installation, then damage one local file and repair only that object.
    for h in sizes.keys() {
        let asset = format!("blob-{h}.gz");
        fs::copy(base.path().join(&asset), dir.join(asset)).unwrap();
    }
    let fresh = checkout();
    git(
        fresh.path(),
        &["fetch", "-q", root.path().to_str().unwrap(), &sha],
    );
    git(fresh.path(), &["checkout", "-q", "--detach", &sha]);
    let clean = Mirror::new(dir);
    run(&options(fresh.path()), &clean).unwrap();
    assert_eq!(clean.blobs(), files.len());
    assert!(!clean.archive());
    assert_installed(fresh.path(), &files);
    let generation = activation::active_generation(fresh.path()).unwrap();
    fs::write(generation.join("rust/bin/openpilot-reboot"), elf("damaged")).unwrap();
    let repair = Mirror::new(dir);
    run(&options(fresh.path()), &repair).unwrap();
    assert_eq!(repair.blobs(), 1);
    assert!(!repair.archive());
    assert_installed(fresh.path(), &files);

    // A second sparse release has no changed inputs. Missing store objects
    // must stop publication; an absent online index must not trigger a 404
    // for an archive that was never created.
    let next = tempfile::tempdir().unwrap();
    let next_sha = commit(root.path());
    fs::write(
        next.path().join("runtime-manifest.json"),
        manifest_data(&next_sha, &files),
    )
    .unwrap();
    let empty = tempfile::tempdir().unwrap();
    let seal = |sizes: &std::collections::BTreeMap<String, u64>| {
        pack::from_dir(next.path(), next.path(), empty.path(), dir, store, sizes)
    };
    assert!(seal(&sizes).is_err());
    let index: identity::DeltaIndex = identity::read_json(&dir.join("runtime-delta.json")).unwrap();
    sizes.extend(index.blobs.into_iter().map(|b| (b.sha256, b.packed_bytes)));
    seal(&sizes).unwrap();
    let mut broken = Mirror::new(next.path());
    broken.missing = Some("runtime-delta.json".into());
    let err = run(&options(root.path()), &broken).unwrap_err();
    assert!(err.to_string().contains("no full archive fallback"));
    assert!(!broken.archive());
    let clean = Mirror::new(next.path());
    run(&options(root.path()), &clean).unwrap();
    assert_eq!(clean.blobs(), 0);
    assert!(!clean.archive());
}

#[test]
fn unchanged_release_downloads_no_files() {
    let (root, files) = installed();
    let sha = commit(root.path());
    let published = release(&sha, &files, true);
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 0);
    assert!(!mirror.archive());
    assert_installed(root.path(), &files);
}

#[test]
fn one_changed_binary_downloads_one_file_and_links_the_rest() {
    let (root, _) = installed();
    let unchanged = root.path().join("rust/bin/openpilot-manager");
    let before = fs::metadata(&unchanged).unwrap().ino();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-carrot-server"]);
    let published = release(&sha, &files, true);
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 1);
    assert!(!mirror.archive());
    // The unchanged executable is the same inode, hard-linked from v1.
    assert_eq!(fs::metadata(&unchanged).unwrap().ino(), before);
    assert_installed(root.path(), &files);
}

#[test]
fn all_changed_files_are_downloaded() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let mut changed: Vec<&str> = BINARIES.to_vec();
    changed.push("assets");
    let files = members("v2", &changed);
    let published = release(&sha, &files, true);
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), files.len());
    assert!(!mirror.archive());
    assert_installed(root.path(), &files);
}

#[test]
fn damaged_download_is_rejected_and_full_package_installs() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-manager"]);
    let published = release(&sha, &files, true);
    let changed = blob_name(&files[2].1);
    let mut mirror = Mirror::new(published.path());
    mirror.corrupt = Some(changed);
    run(&options(root.path()), &mirror).unwrap();
    assert!(mirror.archive(), "full package fallback not used");
    assert_installed(root.path(), &files);
}

#[test]
fn damaged_local_file_is_downloaded_instead_of_linked() {
    let (root, files) = installed();
    // Damage v1's copy of an executable that v2 does not change.
    let generation = activation::active_generation(root.path()).unwrap();
    fs::write(generation.join("rust/bin/openpilot-reboot"), elf("damaged")).unwrap();
    let sha = commit(root.path());
    let published = release(&sha, &files, true);
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 1);
    assert_installed(root.path(), &files);
}

#[test]
fn interrupted_delta_resumes_with_remaining_files() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let changed = [
        "openpilot-manager",
        "openpilot-launch",
        "openpilot-reboot",
        "assets",
    ];
    let files = members("v2", &changed);
    let published = release(&sha, &files, true);
    let mut first = Mirror::new(published.path());
    first.fail_blobs_after = Some(2);
    first.fail_archive = true;
    assert!(run(&options(root.path()), &first).is_err());
    let kept = fs::read_dir(root.path().join(BLOB_STORE)).unwrap().count();
    assert_eq!(kept, 2, "verified downloads must survive the interruption");
    let second = Mirror::new(published.path());
    run(&options(root.path()), &second).unwrap();
    assert_eq!(second.blobs(), changed.len() - 2);
    assert!(!second.archive());
    assert_installed(root.path(), &files);
}

struct ParallelDownload<F>(F);

impl<F> Download for ParallelDownload<F>
where
    F: Fn(&str, &Path, &AtomicBool) -> Result<()> + Sync,
{
    fn download(&self, _: &str, _: &Path, _: u64) -> Result<()> {
        unreachable!("blob workers use the cancellable entry point");
    }

    fn download_cancellable(
        &self,
        url: &str,
        destination: &Path,
        _: u64,
        cancelled: &AtomicBool,
    ) -> Result<()> {
        (self.0)(url.rsplit('/').next().unwrap(), destination, cancelled)
    }
}

#[derive(Default)]
struct FirstBatch {
    requests: Mutex<Vec<String>>,
    ready: Condvar,
}

impl FirstBatch {
    fn arrive(&self, name: &str) {
        let mut requests = self.requests.lock().unwrap();
        requests.push(name.to_owned());
        if requests.len() == 4 {
            self.ready.notify_all();
        }
        let (_requests, timeout) = self
            .ready
            .wait_timeout_while(requests, Duration::from_secs(3), |jobs| jobs.len() < 4)
            .unwrap();
        assert!(!timeout.timed_out(), "four downloads did not overlap");
    }
}

fn parallel_blobs(padding: &[usize]) -> (tempfile::TempDir, Vec<identity::Blob>) {
    use std::io::Write;

    let assets = tempfile::tempdir().unwrap();
    let blobs = padding
        .iter()
        .enumerate()
        .map(|(id, &size)| {
            let bytes = vec![id as u8; size + 1];
            let asset = blob_name(&bytes);
            let mut encoder = GzEncoder::new(Vec::new(), Compression::none());
            encoder.write_all(&bytes).unwrap();
            let packed = encoder.finish().unwrap();
            fs::write(assets.path().join(&asset), &packed).unwrap();
            identity::Blob {
                sha256: asset[5..69].to_owned(),
                bytes: bytes.len() as u64,
                packed_bytes: packed.len() as u64,
            }
        })
        .collect();
    (assets, blobs)
}

fn parallel_install(
    store: &Path,
    blobs: &[identity::Blob],
    download: &impl Download,
    publish: impl Fn(crate::progress::Stage) + Sync,
) -> Result<(usize, u64)> {
    let mut missing: Vec<_> = blobs.iter().map(|blob| (blob, 0o644)).collect();
    crate::delta::download_missing(
        store,
        &mut missing,
        blobs.iter().map(|blob| blob.packed_bytes).sum(),
        crate::delta::Source::Release,
        "http://localhost/runtime-test",
        download,
        publish,
    )
}

fn measured_parallelism(files: usize) -> usize {
    let (assets, blobs) = parallel_blobs(&vec![20; files]);
    let store = tempfile::tempdir().unwrap();
    let batch = FirstBatch::default();
    let active = AtomicUsize::new(0);
    let peak = AtomicUsize::new(0);
    let download = ParallelDownload(|name: &str, path: &Path, _: &AtomicBool| {
        let count = active.fetch_add(1, Ordering::SeqCst) + 1;
        peak.fetch_max(count, Ordering::SeqCst);
        batch.arrive(name);
        let copied = fs::copy(assets.path().join(name), path);
        active.fetch_sub(1, Ordering::SeqCst);
        copied?;
        Ok(())
    });
    assert_eq!(
        parallel_install(store.path(), &blobs, &download, |_| {})
            .unwrap()
            .0,
        files
    );
    assert_eq!(batch.requests.lock().unwrap().len(), files);
    peak.into_inner()
}

#[test]
fn four_blobs_download_simultaneously() {
    assert_eq!(measured_parallelism(4), 4);
}

#[test]
fn twelve_blob_downloads_stay_within_four_workers() {
    assert_eq!(measured_parallelism(12), 4);
}

#[test]
fn largest_blobs_start_first_and_completion_progress_is_exact() {
    use crate::progress::Stage;

    let (assets, blobs) = parallel_blobs(&[8, 60, 110, 60, 90, 60, 20, 1, 3]);
    let store = tempfile::tempdir().unwrap();
    let batch = FirstBatch::default();
    let download = ParallelDownload(|name: &str, path: &Path, _: &AtomicBool| {
        batch.arrive(name);
        fs::copy(assets.path().join(name), path)?;
        Ok(())
    });
    let progress = Mutex::new(Vec::new());
    let total: u64 = blobs.iter().map(|blob| blob.packed_bytes).sum();
    let summary = parallel_install(store.path(), &blobs, &download, |stage| {
        let Stage::Downloading {
            files_done,
            files_total,
            done_bytes,
            total_bytes,
            ..
        } = stage
        else {
            panic!("unexpected stage {stage:?}");
        };
        assert_eq!((files_total, total_bytes), (blobs.len(), total));
        progress.lock().unwrap().push((files_done, done_bytes));
    })
    .unwrap();
    assert_eq!(summary, (blobs.len(), total));

    let mut tied = [blobs[1].asset(), blobs[3].asset(), blobs[5].asset()];
    tied.sort_unstable();
    let mut expected = [
        blobs[2].asset(),
        blobs[4].asset(),
        tied[0].clone(),
        tied[1].clone(),
    ];
    expected.sort_unstable();
    let mut first = batch.requests.lock().unwrap()[..4].to_vec();
    first.sort_unstable();
    assert_eq!(
        first, expected,
        "initial worker entry order within the batch is unspecified"
    );

    let progress = progress.into_inner().unwrap();
    assert_eq!(progress.len(), blobs.len() + 1);
    assert_eq!(progress[0], (0, 0));
    assert_eq!(progress.last(), Some(&summary));
    let mut increments = Vec::new();
    for pair in progress.windows(2) {
        assert_eq!(pair[1].0, pair[0].0 + 1);
        increments.push(pair[1].1.checked_sub(pair[0].1).unwrap());
    }
    increments.sort_unstable();
    let mut packed_sizes: Vec<_> = blobs.iter().map(|blob| blob.packed_bytes).collect();
    packed_sizes.sort_unstable();
    assert_eq!(increments, packed_sizes);
}

fn assert_partial_cleanup_on_failure(panic_in_worker: bool) {
    let (assets, blobs) = parallel_blobs(&[40; 12]);
    let store = tempfile::tempdir().unwrap();
    let bad = blobs.iter().map(identity::Blob::asset).min().unwrap();
    let wrong = blobs.iter().map(identity::Blob::asset).max().unwrap();
    let batch = FirstBatch::default();
    let download = ParallelDownload(|name: &str, path: &Path, cancelled: &AtomicBool| {
        fs::write(path, b"partial")?;
        batch.arrive(name);
        if name == bad {
            if panic_in_worker {
                fs::write(
                    path.with_file_name(format!(".tmp-{}", &name[5..69])),
                    b"partial",
                )?;
                panic!("simulated download panic");
            }
            fs::copy(assets.path().join(&wrong), path)?;
            return Ok(());
        }
        let until = Instant::now() + Duration::from_secs(3);
        while !cancelled.load(Ordering::SeqCst) {
            assert!(Instant::now() < until, "worker did not signal cancellation");
            thread::sleep(Duration::from_millis(1));
        }
        Err(crate::invalid("cancelled sibling"))
    });
    let error = parallel_install(store.path(), &blobs, &download, |_| {})
        .unwrap_err()
        .to_string();
    assert!(
        error.contains(if panic_in_worker {
            "worker panicked"
        } else {
            "SHA-256 mismatch"
        }),
        "{error}"
    );
    assert_eq!(
        batch.requests.lock().unwrap().len(),
        4,
        "queued blobs must stay unclaimed"
    );
    assert_eq!(fs::read_dir(store.path()).unwrap().count(), 0);
}

#[test]
fn sha_mismatch_cancels_queued_downloads_and_cleans_partials() {
    assert_partial_cleanup_on_failure(false);
}

#[test]
fn worker_panic_cancels_queued_downloads_and_cleans_partials() {
    assert_partial_cleanup_on_failure(true);
}

#[test]
fn release_without_index_or_manifest_uses_full_package() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-manager"]);
    let plain = release(&sha, &files, false);
    let mirror = Mirror::new(plain.path());
    run(&options(root.path()), &mirror).unwrap();
    assert!(mirror.archive());
    assert_eq!(mirror.blobs(), 0);
    assert_installed(root.path(), &files);

    let sha = commit(root.path());
    let files = members("v3", &["openpilot-launch"]);
    let published = release(&sha, &files, true);
    fs::remove_file(published.path().join("runtime-manifest.json")).unwrap();
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert!(mirror.archive());
    assert_installed(root.path(), &files);
}

#[test]
fn failure_note_is_one_bounded_line() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("failure");
    crate::write_failure(
        &path,
        &crate::invalid(format!("network\nunavailable {}", "x".repeat(400))),
    );
    let text = fs::read_to_string(&path).unwrap();
    assert_eq!(text.lines().count(), 1);
    assert!(text.starts_with("network unavailable "));
    assert!(text.trim_end().chars().count() <= 300);
}

/// One end-to-end pass over real curl and a local HTTP server.
#[test]
fn delta_install_over_local_http() {
    use std::{
        io::{BufRead, BufReader, Write},
        net::TcpListener,
    };
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-carrot-server", "assets"]);
    let published = release(&sha, &files, true);
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    let served = published.path().to_path_buf();
    let log = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let server_log = std::sync::Arc::clone(&log);
    std::thread::spawn(move || {
        for stream in listener.incoming() {
            let mut stream = stream.unwrap();
            let mut reader = BufReader::new(&stream);
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            let mut header = String::new();
            while reader.read_line(&mut header).is_ok_and(|n| n > 0) && header != "\r\n" {
                header.clear();
            }
            let name = line
                .split_whitespace()
                .nth(1)
                .unwrap_or("/")
                .rsplit('/')
                .next()
                .unwrap()
                .to_owned();
            server_log.lock().unwrap().push(name.clone());
            let response = match fs::read(served.join(&name)) {
                Ok(body) => [
                    format!(
                        "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        body.len()
                    )
                    .into_bytes(),
                    body,
                ]
                .concat(),
                Err(_) => {
                    b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
                        .to_vec()
                }
            };
            let _ = stream.write_all(&response);
        }
    });
    struct Http(String);
    impl Download for Http {
        fn download(&self, url: &str, destination: &Path, max_bytes: u64) -> Result<()> {
            let path = url.strip_prefix(transport::RELEASE_ROOT).unwrap();
            let budget = transport::NetworkBudget::new(std::time::Duration::from_secs(30));
            transport::curl_download(
                &format!("{}{path}", self.0),
                destination,
                max_bytes,
                false,
                &budget,
                None,
            )
        }
    }
    run(&options(root.path()), &Http(format!("http://{address}"))).unwrap();
    let requests = log.lock().unwrap().clone();
    assert_eq!(
        requests.iter().filter(|n| n.starts_with("blob-")).count(),
        2,
        "{requests:?}"
    );
    assert!(!requests.iter().any(|n| n.ends_with(".tar.gz")));
    assert_installed(root.path(), &files);
}

#[test]
fn blobs_come_from_the_shared_store_shard() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-carrot-server"]);
    let published = release(&sha, &files, true);
    // The commit release keeps the sealed descriptor: no index inside.
    let descriptor: identity::Descriptor =
        identity::read_json(&published.path().join("runtime-release.json")).unwrap();
    assert!(descriptor.blobs.is_empty());
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    let changed = <sha2::Sha256 as sha2::Digest>::digest(&files[8].1);
    let changed = format!("{changed:x}");
    assert_eq!(files[8].0, "rust/bin/openpilot-carrot-server");
    assert_eq!(
        mirror.blob_tags(),
        vec![identity::BlobStore::CURRENT.tag(&changed)]
    );
    assert!(mirror.blob_tags()[0].starts_with("runtime-blobs-1-"));
    assert!(!mirror.archive());
    assert_installed(root.path(), &files);
}

#[test]
fn legacy_indexed_descriptor_still_installs_from_its_release() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-manager"]);
    let published = release(&sha, &files, true);
    legacy(published.path());
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blob_tags(), vec![format!("runtime-{sha}")]);
    assert!(!mirror
        .requests
        .lock()
        .unwrap()
        .iter()
        .any(|n| n == "runtime-delta.json"));
    assert!(!mirror.archive());
    assert_installed(root.path(), &files);
}

#[test]
fn missing_store_blob_falls_back_to_full_package() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-manager"]);
    let published = release(&sha, &files, true);
    let mut mirror = Mirror::new(published.path());
    mirror.missing = Some(blob_name(&files[2].1));
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 1);
    assert!(mirror.archive(), "full package fallback not used");
    assert_installed(root.path(), &files);
}

#[test]
fn index_of_another_package_is_refused() {
    let (root, _) = installed();
    let sha = commit(root.path());
    let files = members("v2", &["openpilot-manager"]);
    let published = release(&sha, &files, true);
    let path = published.path().join("runtime-delta.json");
    let mut index: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    index["archive_sha256"] = serde_json::json!("0".repeat(64));
    fs::write(&path, serde_json::to_vec(&index).unwrap()).unwrap();
    let mirror = Mirror::new(published.path());
    run(&options(root.path()), &mirror).unwrap();
    assert_eq!(mirror.blobs(), 0);
    assert!(mirror.archive());
    assert_installed(root.path(), &files);
}

/// Installers up to 4fce2440 parse the descriptor with these exact fields and
/// `deny_unknown_fields`; 0817ebb46/b7966234a add only `blobs`. The commit
/// release's descriptor must stay readable by both.
#[test]
fn older_installers_still_parse_the_commit_release_descriptor() {
    // Copied from 4fce2440 identity.rs: the installer on devices that refused
    // b7966234a's indexed descriptor with "unknown field `blobs`".
    #[derive(serde::Deserialize)]
    #[serde(deny_unknown_fields)]
    #[allow(dead_code)]
    struct Pre0817 {
        schema: u32,
        source_commit: String,
        architecture: String,
        agnos_version: String,
        manifest_sha256: String,
        archive: Pre0817Archive,
    }
    #[derive(serde::Deserialize)]
    #[serde(deny_unknown_fields)]
    #[allow(dead_code)]
    struct Pre0817Archive {
        name: String,
        sha256: String,
        bytes: u64,
        unpacked_bytes: u64,
    }
    // The legacy indexed layout is exactly what those installers refuse.
    let root = checkout();
    let sha = commit(root.path());
    let legacy_release = release(&sha, &members("v1", &[]), true);
    legacy(legacy_release.path());
    let error = serde_json::from_slice::<Pre0817>(
        &fs::read(legacy_release.path().join("runtime-release.json")).unwrap(),
    )
    .err()
    .unwrap()
    .to_string();
    assert!(error.contains("unknown field `blobs`"), "{error}");
    let root = checkout();
    let sha = commit(root.path());
    let published = release(&sha, &members("v1", &[]), true);
    let bytes = fs::read(published.path().join("runtime-release.json")).unwrap();
    serde_json::from_slice::<Pre0817>(&bytes).unwrap();
    let current: identity::Descriptor = serde_json::from_slice(&bytes).unwrap();
    assert!(
        current.blobs.is_empty(),
        "b7966234a installer would look for blobs in the commit release"
    );
}

#[test]
fn shard_tag_is_the_leading_hex_of_the_hash() {
    let store = identity::BlobStore::CURRENT;
    assert_eq!(
        store.tag(&format!("0{}", "1".repeat(63))),
        "runtime-blobs-1-0"
    );
    assert_eq!(store.tag(&"f".repeat(64)), "runtime-blobs-1-f");
    assert_eq!(store.shards(), 16);
    let wide = identity::BlobStore {
        generation: 2,
        shard_digits: 2,
    };
    assert_eq!(
        wide.tag(&format!("a7{}", "0".repeat(62))),
        "runtime-blobs-2-a7"
    );
    assert_eq!(wide.shards(), 256);
    for bad in [
        identity::BlobStore {
            generation: 0,
            shard_digits: 1,
        },
        identity::BlobStore {
            generation: 1,
            shard_digits: 0,
        },
        identity::BlobStore {
            generation: 1,
            shard_digits: 3,
        },
    ] {
        assert!(bad.validate().is_err(), "{bad:?}");
    }
}

#[test]
fn one_shard_holds_at_most_the_release_asset_limit() {
    let store = identity::BlobStore::CURRENT;
    let shas: Vec<String> = (0..=identity::RELEASE_ASSET_LIMIT)
        .map(|n| format!("7{n:063x}"))
        .collect();
    let refs: Vec<&str> = shas.iter().map(String::as_str).collect();
    let limit = identity::RELEASE_ASSET_LIMIT;
    let counts = pack::shard_counts(store, &refs[..limit]).unwrap();
    assert_eq!(counts["runtime-blobs-1-7"], limit);
    let error = pack::shard_counts(store, &refs).unwrap_err().to_string();
    assert!(
        error.contains("runtime-blobs-1-7 would hold 1001"),
        "{error}"
    );
}

#[test]
fn source_transaction_and_rollback_continue_when_notifications_cannot_be_saved() {
    use openpilot_update_notify::{self as notify, Kind, Producer, Trigger};
    use std::os::unix::{fs::PermissionsExt, net::UnixDatagram};

    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("openpilot");
    let staging = notify::staging(&root);
    let queue = staging.join(notify::DIRECTORY);
    fs::create_dir_all(root.join("rust")).unwrap();
    fs::create_dir_all(&queue).unwrap();
    git(&root, &["init", "-q"]);
    let previous = commit(&root);
    fs::write(root.join("new"), "candidate only").unwrap();
    git(&root, &["add", "new"]);
    let target = commit(&root);
    git(&root, &["reset", "--hard", &previous]);
    let package = release(&target, &members("target", &["openpilot-launch"]), false);
    let download = Mirror::new(package.path());

    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../scripts/runtime_rollback.sh");
    let test_bins = temp.path().join("test-bins");
    fs::create_dir(&test_bins).unwrap();
    for command in ["sudo", "sync"] {
        std::os::unix::fs::symlink("/bin/true", test_bins.join(command)).unwrap();
    }
    let rollback_path = std::env::join_paths(
        std::iter::once(test_bins).chain(std::env::split_paths(&std::env::var_os("PATH").unwrap())),
    )
    .unwrap();

    for fault in ["no_socket", "full_socket_readonly_outbox"] {
        let socket_file = queue.join(notify::SOCKET);
        let _socket = if fault == "no_socket" {
            None
        } else {
            // The notification owner cannot persist anything here, and its
            // queue is saturated before the first real installer signal.
            let socket = UnixDatagram::bind(&socket_file).unwrap();
            let producer = Producer::new(staging.clone(), Trigger::Boot);
            for _ in 0..512 {
                producer.emit(Kind::Prepare);
            }
            fs::set_permissions(&queue, fs::Permissions::from_mode(0o500)).unwrap();
            Some(socket)
        };
        let started = std::time::Instant::now();
        let options = crate::transaction::StageOptions::parse(
            [
                "--root".into(),
                root.clone().into_os_string(),
                "--target".into(),
                target.clone().into(),
                "--allow-legacy-clone".into(),
                "--reserve-bytes".into(),
                "0".into(),
            ]
            .into_iter(),
        )
        .unwrap();
        assert_eq!(
            crate::transaction::prepare(options, &download).unwrap(),
            target
        );
        assert!(crate::transaction::activate(&root, &staging, &staging).unwrap());
        assert_eq!(git(&root, &["rev-parse", "HEAD"]), target);
        let trial = crate::transaction::trial_marker(&root);
        let last = trial.with_file_name(".update-last");
        fs::write(&last, "stale marker").unwrap();
        fs::create_dir_all(root.join("scripts")).unwrap();
        let copied_script = root.join("scripts/runtime_rollback.sh");
        fs::copy(&script, &copied_script).unwrap();
        let output = Command::new("bash")
            .arg(copied_script)
            .env("PATH", &rollback_path)
            .output()
            .unwrap();
        assert!(output.status.success(), "{:?}", output.status);
        assert_eq!(git(&root, &["rev-parse", "HEAD"]), previous);
        assert!(!last.exists());
        assert!(staging
            .join(format!("rejected-{target}/reason.txt"))
            .is_file());
        assert!(started.elapsed() < std::time::Duration::from_secs(5));
        if _socket.is_some() {
            fs::set_permissions(&queue, fs::Permissions::from_mode(0o700)).unwrap();
        }
    }
}

mod checkout_delta {
    use super::*;
    use crate::transaction::{self, StageOptions};
    use std::os::unix::fs::{symlink, PermissionsExt};

    struct Fixture {
        data: tempfile::TempDir,
        root: PathBuf,
        staging: PathBuf,
        previous: String,
        commits: Vec<String>,
    }
    impl Fixture {
        fn new() -> Self {
            let data = tempfile::tempdir().unwrap();
            let root = data.path().join("openpilot");
            let staging = data.path().join("safe_staging");
            fs::create_dir_all(root.join("rust/tools")).unwrap();
            fs::create_dir_all(data.path().join("params/d")).unwrap();
            fs::write(data.path().join("params/d/IsEngaged"), "0").unwrap();
            git(&root, &["init", "-q", "-b", "main"]);
            fs::create_dir(root.join("scripts")).unwrap();
            fs::copy(
                Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../scripts/runtime_rollback.sh"),
                root.join("scripts/runtime_rollback.sh"),
            )
            .unwrap();
            fs::set_permissions(
                root.join("scripts/runtime_rollback.sh"),
                fs::Permissions::from_mode(0o755),
            )
            .unwrap();
            fs::write(
                root.join("rust/tools/ensure_runtime.sh"),
                "#!/bin/sh\ndelta_update_schema=1\n",
            )
            .unwrap();
            fs::set_permissions(
                root.join("rust/tools/ensure_runtime.sh"),
                fs::Permissions::from_mode(0o755),
            )
            .unwrap();
            fs::write(root.join("launch_openpilot.sh"), "#!/bin/sh\n").unwrap();
            fs::set_permissions(
                root.join("launch_openpilot.sh"),
                fs::Permissions::from_mode(0o755),
            )
            .unwrap();
            fs::write(root.join("version"), "0").unwrap();
            fs::write(root.join("removed"), "old").unwrap();
            symlink("old", root.join("link")).unwrap();
            git(&root, &["add", "."]);
            let previous = commit(&root);
            let mut commits = Vec::new();
            for i in 1..=3 {
                fs::write(root.join("version"), i.to_string()).unwrap();
                fs::set_permissions(
                    root.join("version"),
                    fs::Permissions::from_mode(if i % 2 == 1 { 0o755 } else { 0o644 }),
                )
                .unwrap();
                fs::remove_file(root.join("link")).unwrap();
                symlink(format!("v{i}"), root.join("link")).unwrap();
                fs::write(root.join(format!("added{i}")), "new").unwrap();
                if i == 1 {
                    fs::remove_file(root.join("removed")).unwrap();
                }
                git(&root, &["add", "-A"]);
                commits.push(commit(&root));
            }
            git(&root, &["reset", "--hard", &previous]);
            let package = release(&previous, &members("base", &[]), false);
            run(&options(&root), &Mirror::new(package.path())).unwrap();
            Self {
                data,
                root,
                staging,
                previous,
                commits,
            }
        }
        fn stage(&self, target: &str, reserve: u64) -> Result<String> {
            stage(&self.root, target, reserve)
        }
        fn boot(&self) -> bool {
            transaction::activate(&self.root, &self.staging, self.data.path()).unwrap()
        }
        fn confirm(&self) {
            let marker = fs::read_to_string(self.staging.join(".update-trial")).unwrap();
            assert!(transaction::confirm_trial(&self.root, &marker, || true).unwrap());
        }
        fn delta(&self) -> PathBuf {
            fs::read_dir(self.staging.join("delta"))
                .unwrap()
                .next()
                .unwrap()
                .unwrap()
                .path()
        }
        fn child(&self, cut: &str, action: &str, expected: i32) {
            let out = self.child_command(cut, action).output().unwrap();
            assert_eq!(out.status.code(), Some(expected), "{out:?}");
        }
        fn child_command(&self, cut: &str, action: &str) -> Command {
            let mut cmd = Command::new(std::env::current_exe().unwrap());
            cmd.args([
                "--exact",
                "delta_tests::checkout_delta::child_boot",
                "--nocapture",
            ])
            .env("TMPDIR", self.data.path())
            .env("GIT_TRACE2_EVENT", self.data.path().join("git-trace"))
            .env("DELTA_TEST_ROOT", &self.root)
            .env("DELTA_TEST_CUT", cut)
            .env("DELTA_TEST_ACTION", action)
            .env("CARROT_DELTA_BOOT", "1");
            cmd
        }
        fn check_old(&self, index: &[u8]) {
            assert_eq!(git(&self.root, &["rev-parse", "HEAD"]), self.previous);
            assert_eq!(fs::read(self.root.join(".git/index")).unwrap(), index);
            assert_eq!(
                fs::read_link(self.root.join("link")).unwrap(),
                Path::new("old")
            );
            assert_eq!(
                fs::metadata(self.root.join("version")).unwrap().mode() & 0o777,
                0o644
            );
            assert_eq!(fs::read(self.root.join("version")).unwrap(), b"0");
            assert_eq!(fs::read(self.root.join("removed")).unwrap(), b"old");
            assert!(!self.root.join("added1").exists());
            assert!(git(&self.root, &["diff", "--name-only", "HEAD"]).is_empty());
        }
    }
    fn stage(root: &Path, target: &str, reserve: u64) -> Result<String> {
        let mut files = members(target, &["openpilot-launch"]);
        for name in identity::SOURCE_ASSETS {
            files.push((name.into(), target.as_bytes().to_vec(), false));
        }
        let rel = release(target, &files, true);
        let args = [
            "--root".into(),
            root.to_owned().into_os_string(),
            "--target".into(),
            target.into(),
            "--reserve-bytes".into(),
            reserve.to_string().into(),
        ];
        transaction::prepare(
            StageOptions::parse(args.into_iter())?,
            &Mirror::new(rel.path()),
        )
    }
    #[test]
    fn child_boot() {
        let Some(root) = std::env::var_os("DELTA_TEST_ROOT").map(PathBuf::from) else {
            return;
        };
        let staging = root.parent().unwrap().join("safe_staging");
        let action = std::env::var("DELTA_TEST_ACTION").unwrap();
        if let Some(target) = action.strip_prefix("stage=") {
            stage(&root, target, 0).unwrap();
            return;
        }
        if action == "launcher-check" {
            let manifest = openpilot_runtime_package::Manifest::read(&root).unwrap();
            manifest.verify_identity(&root).unwrap();
            manifest
                .verify(&root, &["rust/bin/openpilot-launch"])
                .unwrap();
        } else if action == "confirm" {
            let marker = fs::read_to_string(staging.join(".update-trial")).unwrap();
            assert!(transaction::confirm_trial(&root, &marker, || true).unwrap());
        } else if action == "confirm-interrupted" {
            let marker = fs::read_to_string(staging.join(".update-trial")).unwrap();
            assert!(!transaction::confirm_trial(&root, &marker, || true).unwrap());
        } else if action == "rollback" {
            transaction::rollback_delta(&root, &staging, "returned by hand").unwrap();
        } else {
            transaction::activate(&root, &staging, &staging).unwrap();
        }
    }
    /// A commit nobody published a release for.
    struct Unpublished;
    impl Download for Unpublished {
        fn download(&self, url: &str, _: &Path, _: u64) -> Result<()> {
            Err(crate::Error::NotFound(url.into()))
        }
    }
    fn stage_from(f: &Fixture, target: &str, download: &impl Download) -> Result<String> {
        let args = [
            "--root".into(),
            f.root.clone().into_os_string(),
            "--target".into(),
            target.into(),
            "--ff-only".into(),
            "--reserve-bytes".into(),
            "0".into(),
        ];
        transaction::prepare(StageOptions::parse(args.into_iter())?, download)
    }
    /// Commits `paths` on top of the running commit, as a fetch would bring them.
    fn incoming(f: &Fixture, paths: &[&str]) -> String {
        let head = git(&f.root, &["rev-parse", "HEAD"]);
        for path in paths {
            let file = f.root.join(path);
            fs::create_dir_all(file.parent().unwrap()).unwrap();
            fs::write(file, format!("on top of {head}")).unwrap();
            git(&f.root, &["add", path]);
        }
        let target = commit(&f.root);
        git(&f.root, &["reset", "-q", "--hard", &head]);
        target
    }
    /// What each boot checks before it starts the manager, with no network:
    /// the script's own HEAD comparison, the launcher's package policy and
    /// the installer.
    fn assert_boots_without_install(f: &Fixture, head: &str) {
        let root = f.root.as_path();
        assert_eq!(git(root, &["rev-parse", "HEAD"]), head);
        assert!(git(root, &["status", "--porcelain", "-uno"]).is_empty());
        let script = fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../launch_openpilot.sh"),
        )
        .unwrap();
        let read_manifest = script
            .lines()
            .find(|line| line.trim_start().starts_with("_manifest_sha="))
            .unwrap();
        let out = Command::new("bash")
            .args([
                "-c",
                &format!("{read_manifest}\nprintf %s \"$_manifest_sha\""),
            ])
            .env("RUST_LAUNCH_ROOT", root)
            .output()
            .unwrap();
        assert_eq!(String::from_utf8(out.stdout).unwrap(), head);
        // A boot is a new process, and the launcher reads HEAD once in each.
        f.child("", "launcher-check", 0);
        run(&options(root), &Unpublished).unwrap();
    }
    #[test]
    fn unpublished_documentation_commits_update_without_a_download() {
        let f = Fixture::new();
        let binary = |root: &Path| fs::metadata(root.join("rust/bin/openpilot-launch")).unwrap();
        let inode = binary(&f.root).ino();
        // The second update starts from a generation that was itself resealed.
        for paths in [
            &["README.md", "docs/user/ko/settings.md"][..],
            &["docs/assets/a.png"],
        ] {
            let target = incoming(&f, paths);
            assert_eq!(stage_from(&f, &target, &Unpublished).unwrap(), target);
            // Until the next boot the running pair is untouched, and asking
            // again keeps the prepared update.
            let nonce = f.delta();
            stage_from(&f, &target, &Unpublished).unwrap();
            assert_eq!(f.delta(), nonce);
            assert_ne!(git(&f.root, &["rev-parse", "HEAD"]), target);
            assert!(f.boot());
            assert_boots_without_install(&f, &target);
            for path in paths {
                assert!(f.root.join(path).is_file());
            }
            assert_eq!(binary(&f.root).ino(), inode);
            f.confirm();
            assert!(!f.boot(), "nothing is left to exchange");
            assert_boots_without_install(&f, &target);
        }
        // A later release installs on top of it as usual.
        let next = incoming(&f, &["version"]);
        f.stage(&next, 0).unwrap();
        assert!(f.boot());
        assert_boots_without_install(&f, &next);
    }
    #[test]
    fn an_unpublished_documentation_commit_rolls_back_to_the_previous_pair() {
        let f = Fixture::new();
        let target = incoming(&f, &["README.md"]);
        stage_from(&f, &target, &Unpublished).unwrap();
        assert!(f.boot());
        transaction::rollback_delta(&f.root, &f.staging, "returned by hand").unwrap();
        assert_boots_without_install(&f, &f.previous);
        assert!(!f.root.join("README.md").exists());
    }
    #[test]
    fn an_unpublished_commit_that_touches_the_runtime_is_refused() {
        let f = Fixture::new();
        for path in [
            "rust/crates/card/src/lib.rs",
            "rust/crates/can/README.md",
            "openpilot/cereal/log.capnp",
            "openpilot/selfdrive/carrot/web/index.html",
            "opendbc_repo/README.md",
            "panda/board/main.c",
            "documents/a.md",
            "RELEASES.md",
        ] {
            let target = incoming(&f, &["README.md", "docs/a.md", path]);
            let error = stage_from(&f, &target, &Unpublished)
                .unwrap_err()
                .to_string();
            assert!(error.contains("404") && error.contains(path), "{error}");
            assert!(!f.boot());
            assert_boots_without_install(&f, &f.previous);
        }
        // Moving a runtime file into docs/ removes it from the runtime.
        fs::create_dir_all(f.root.join("docs")).unwrap();
        git(&f.root, &["mv", "version", "docs/version"]);
        let moved = commit(&f.root);
        git(&f.root, &["reset", "-q", "--hard", &f.previous]);
        assert!(stage_from(&f, &moved, &Unpublished).is_err());
    }
    #[test]
    fn a_documentation_commit_waits_when_the_release_cannot_be_checked() {
        struct Offline;
        impl Download for Offline {
            fn download(&self, _: &str, _: &Path, _: u64) -> Result<()> {
                Err(crate::invalid("network unavailable"))
            }
        }
        let f = Fixture::new();
        let target = incoming(&f, &["README.md"]);
        assert!(stage_from(&f, &target, &Offline).is_err());
        assert!(!f.boot());
    }
    #[test]
    fn three_updates_leave_only_active_generation() {
        let f = Fixture::new();
        for target in &f.commits {
            f.child("", &format!("stage={target}"), 0);
            assert!(!f.staging.join("finalized/.git").exists());
            assert!(f.boot());
            assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), *target);
            // Include an unrelated inactive generation left by an older updater.
            let leftover = format!("gen-{}-{}-orphan", "a".repeat(40), "b".repeat(64));
            let store = f.root.join("rust/.runtime-packages");
            fs::create_dir(store.join(&leftover)).unwrap();
            fs::write(store.join(".pins").join(leftover), b"").unwrap();
            f.child("committed-cleanup", "confirm", 86);
            f.child("committed-cleanup", "boot", 86);
            f.child("", "boot", 0);
            assert_eq!(fs::read_dir(store.join(".pins")).unwrap().count(), 0);
            assert_eq!(fs::read_dir(f.staging.join("delta")).unwrap().count(), 0);
            assert!(!f.staging.join(".update-last").exists());
            assert!(!f.staging.join("finalized").exists());
            assert!(!fs::read_dir(&f.staging).unwrap().flatten().any(|e| e
                .file_name()
                .to_string_lossy()
                .starts_with("old_openpilot.")));
            assert_eq!(
                fs::read_dir(f.root.join("rust/.runtime-packages"))
                    .unwrap()
                    .flatten()
                    .filter(|e| e.file_name().to_string_lossy().starts_with("gen-"))
                    .count(),
                1
            );
        }
        let trace = fs::read_to_string(f.data.path().join("git-trace")).unwrap();
        assert!(trace.contains("diff-tree"));
        for line in trace.lines() {
            let event: serde_json::Value = serde_json::from_str(line).unwrap();
            if let Some(args) = event["argv"].as_array() {
                assert!(!args.iter().any(|a| a == "clone"));
            }
        }
    }
    #[test]
    fn interrupted_apply_and_repeated_interrupted_rollback() {
        for point in [
            "A1",
            "A2",
            "before-file-rename",
            "before-A3",
            "after-A3",
            "R1",
        ] {
            let f = Fixture::new();
            f.stage(&f.commits[0], 0).unwrap();
            let index = fs::read(f.root.join(".git/index")).unwrap();
            if point == "R1" {
                assert!(f.boot());
                f.child(point, "rollback", 86);
            } else {
                f.child(point, "boot", 86);
            }
            for _ in 0..2 {
                f.child("R1", "boot", 86);
            }
            f.child("", "boot", 0);
            f.child("", "boot", 0);
            f.check_old(&index);
        }
    }
    #[test]
    fn prepared_git_writer_dies_and_exact_locks_are_recovered() {
        // Give this fixture a private process table so concurrent Git fixtures
        // cannot legitimately hold up recovery.
        let exe = std::env::current_exe().unwrap();
        if std::env::var_os("DELTA_PRIVATE_PROC").is_none() {
            let out = Command::new("unshare")
                .args(["--user", "--map-root-user", "--pid", "--fork", "--mount-proc"])
                .arg(exe)
                .args(["--exact", "delta_tests::checkout_delta::prepared_git_writer_dies_and_exact_locks_are_recovered", "--nocapture"])
                .env("DELTA_PRIVATE_PROC", "1").output().unwrap();
            assert!(out.status.success(), "{out:?}");
            return;
        }
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        let index = fs::read(f.root.join(".git/index")).unwrap();
        f.child("git-prepared", "boot", 86);
        let lock = f.root.join(".git/refs/heads/main.lock");
        assert!(lock.exists());
        let unrelated = f.root.join(".git/other.lock");
        fs::write(&unrelated, "foreign").unwrap();
        let held = fs::File::open(&lock).unwrap();
        f.child("", "boot", 101);
        assert!(lock.exists());
        drop(held);
        f.child("", "boot", 0);
        f.child("", "boot", 0);
        f.check_old(&index);
        assert!(!lock.exists());
        assert_eq!(fs::read(unrelated).unwrap(), b"foreign");
    }
    #[test]
    fn third_boot_recovers_only_idle_registered_trial_locks() {
        if std::env::var_os("DELTA_PRIVATE_PROC").is_none() {
            let out = Command::new("unshare")
                .args(["--user", "--map-root-user", "--pid", "--fork", "--mount-proc"])
                .arg(std::env::current_exe().unwrap())
                .args(["--exact", "delta_tests::checkout_delta::third_boot_recovers_only_idle_registered_trial_locks", "--nocapture"])
                .env("DELTA_PRIVATE_PROC", "1").output().unwrap();
            assert!(out.status.success(), "{out:?}");
            return;
        }
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        let index = fs::read(f.root.join(".git/index")).unwrap();
        assert!(f.boot());
        f.child("", "boot", 0);
        f.child("", "boot", 0);
        let gd = f.root.join(".git");
        let names = [
            "HEAD.lock",
            "index.lock",
            "refs/heads/main.lock",
            "other.lock",
        ];
        for name in names {
            fs::write(gd.join(name), b"lock").unwrap();
        }
        let held = fs::File::open(gd.join("HEAD.lock")).unwrap();
        f.child("", "boot", 101);
        assert!(gd.join("HEAD.lock").exists());
        drop(held);
        f.child("", "boot", 0);
        f.check_old(&index);
        for name in &names[..3] {
            assert!(!gd.join(name).exists());
        }
        assert_eq!(fs::read(gd.join("other.lock")).unwrap(), b"lock");
    }

    #[test]
    fn skipped_releases_replace_only_after_publication() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        let first = f.delta();
        let marker = f.staging.join("finalized/.runtime-update-ready.json");
        let bytes = fs::read(&marker).unwrap();
        assert!(f.stage(&f.commits[2], 1 << 60).is_err());
        assert_eq!(fs::read(&marker).unwrap(), bytes);
        assert!(first.exists());
        f.stage(&f.commits[2], 0).unwrap();
        assert!(!first.exists());
        assert_eq!(fs::read_dir(f.staging.join("delta")).unwrap().count(), 1);
        let plan: serde_json::Value =
            serde_json::from_slice(&fs::read(f.delta().join("plan.json")).unwrap()).unwrap();
        assert_eq!(plan["previous"], f.previous);
        assert_eq!(plan["target"], f.commits[2]);
        assert!(f.boot());
        f.confirm();
    }
    #[test]
    fn power_loss_on_each_side_of_ready_publication() {
        for (cut, selected) in [("before-publish", 0), ("after-publish", 2)] {
            let f = Fixture::new();
            f.stage(&f.commits[0], 0).unwrap();
            f.child(cut, &format!("stage={}", f.commits[2]), 86);
            assert!(f.boot());
            assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[selected]);
            f.confirm();
            assert_eq!(fs::read_dir(f.staging.join("delta")).unwrap().count(), 0);
        }
    }
    #[test]
    fn manual_and_third_boot_rollback_offline() {
        for manual in [true, false] {
            let f = Fixture::new();
            f.stage(&f.commits[0], 0).unwrap();
            for n in 0..8 {
                fs::create_dir(f.staging.join(format!("rejected-{n:040x}"))).unwrap();
            }
            let index = fs::read(f.root.join(".git/index")).unwrap();
            assert!(f.boot());
            if manual {
                let started = std::time::Instant::now();
                f.child("", "rollback", 0);
                eprintln!("manual rollback {:?} (host fixture)", started.elapsed());
            } else {
                for _ in 0..3 {
                    f.child("", "boot", 0);
                }
            }
            f.check_old(&index);
            assert_eq!(
                fs::read_dir(&f.staging)
                    .unwrap()
                    .flatten()
                    .filter(|e| e.file_name().to_string_lossy().starts_with("rejected-"))
                    .count(),
                8
            );
        }
    }
    #[test]
    fn guarded_boot_paths_collisions_and_unique_assets() {
        let f = Fixture::new();
        let name = f.root.join("added1");
        fs::write(&name, "user").unwrap();
        assert!(f.stage(&f.commits[0], 0).is_err());
        assert_eq!(fs::read(&name).unwrap(), b"user");
        fs::remove_file(name).unwrap();
        f.stage(&f.commits[0], 0).unwrap();
        let plan: serde_json::Value =
            serde_json::from_slice(&fs::read(f.delta().join("plan.json")).unwrap()).unwrap();
        for path in identity::SOURCE_ASSETS {
            assert_eq!(
                plan["entries"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter(|e| e["path"] == path && e["is_source_asset"] == true)
                    .count(),
                1
            );
        }
        git(&f.root, &["rm", "launch_openpilot.sh"]);
        let bad = commit(&f.root);
        git(&f.root, &["reset", "--hard", &f.previous]);
        assert!(f.stage(&bad, 0).is_err());
        assert!(f.root.join("launch_openpilot.sh").is_file());
    }
    #[test]
    fn rollback_preserves_changed_addition_and_untracked_directory_contents() {
        let f = Fixture::new();
        git(&f.root, &["rm", "version"]);
        fs::create_dir(f.root.join("version")).unwrap();
        fs::write(f.root.join("version/child"), "nested").unwrap();
        git(&f.root, &["add", "version/child"]);
        let target = commit(&f.root);
        git(&f.root, &["reset", "--hard", &f.previous]);
        f.stage(&target, 0).unwrap();
        let nonce = f.delta().file_name().unwrap().to_owned();
        let index = fs::read(f.root.join(".git/index")).unwrap();
        assert!(f.boot());
        fs::write(f.root.join("version/child"), "edited").unwrap();
        fs::create_dir(f.root.join("version/__pycache__")).unwrap();
        fs::write(f.root.join("version/__pycache__/x.pyc"), "local").unwrap();
        f.child("R1", "rollback", 86);
        f.child("", "boot", 0);
        f.check_old(&index);
        let saved = f.staging.join(format!("preserved-{target}")).join(nonce);
        assert_eq!(
            fs::read(saved.join("added/version/child")).unwrap(),
            b"edited"
        );
        assert_eq!(
            fs::read(saved.join("directories/version/__pycache__/x.pyc")).unwrap(),
            b"local"
        );
    }

    #[test]
    fn rejection_prune_error_does_not_hold_rollback_journal() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        let journal = f.delta().join("journal.json");
        let index = fs::read(f.root.join(".git/index")).unwrap();
        assert!(f.boot());
        // Git returns a non-UTF8 path while pruning this oversized legacy checkout.
        let old = f.staging.join(format!("rejected-{}", "f".repeat(40)));
        fs::create_dir(&old).unwrap();
        git(&old, &["init", "-q"]);
        commit(&old);
        use std::os::unix::ffi::OsStrExt;
        let user_file = old.join(std::ffi::OsStr::from_bytes(b"local-\xff"));
        fs::write(&user_file, vec![0; 128 * 1024]).unwrap();
        transaction::rollback_delta(&f.root, &f.staging, "test").unwrap();
        assert!(user_file.is_file());
        assert!(old.is_dir());
        assert!(!journal.exists());
        f.check_old(&index);
    }

    #[test]
    fn committed_legacy_cleanup_error_keeps_retry_marker_only() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        let journal = f.delta().join("journal.json");
        assert!(f.boot());
        let transition = f.staging.join("transition");
        fs::write(&transition, "invalid cleanup directory").unwrap();
        f.confirm();
        assert!(!journal.exists());
        assert!(f.staging.join(".legacy-cleanup-pending").is_file());
        fs::remove_file(transition).unwrap();
        assert!(!transaction::retry_legacy_cleanup(&f.root).unwrap());
    }

    #[test]
    fn disengaged_cleanup_skips_ignored_outputs_and_preserves_user_files() {
        let f = Fixture::new();
        let backup = f.staging.join("old_openpilot.abc123");
        fs::create_dir_all(&backup).unwrap();
        git(&backup, &["init", "-q"]);
        fs::write(backup.join(".gitignore"), "*.br\n*.gz\n*.pyc\n").unwrap();
        git(&backup, &["add", ".gitignore"]);
        commit(&backup);
        for name in ["app.br", "app.gz", "cache.pyc", "user.txt"] {
            fs::write(backup.join(name), "saved").unwrap();
        }
        fs::write(f.staging.join(".legacy-cleanup-pending"), "1").unwrap();
        assert!(transaction::retry_legacy_cleanup(&f.root).unwrap());
        assert_eq!(fs::read(backup.join("user.txt")).unwrap(), b"saved");
        fs::remove_file(backup.join("user.txt")).unwrap();
        assert!(!transaction::retry_legacy_cleanup(&f.root).unwrap());
        assert!(!backup.exists());
    }

    #[test]
    fn file_directory_transitions_survive_repeated_rollback() {
        let f = Fixture::new();
        git(&f.root, &["rm", "version"]);
        fs::create_dir(f.root.join("version")).unwrap();
        fs::write(f.root.join("version/child"), "nested").unwrap();
        git(&f.root, &["add", "version/child"]);
        let target = commit(&f.root);
        git(&f.root, &["reset", "--hard", &f.previous]);
        f.stage(&target, 0).unwrap();
        let index = fs::read(f.root.join(".git/index")).unwrap();
        f.child("A2", "boot", 86);
        f.child("R1", "boot", 86);
        f.child("", "boot", 0);
        f.check_old(&index);
    }
    /// Run the unmodified pre-release host CLI with a local curl stand-in.
    /// Only the three metadata assets and the changed store blob are served.
    #[test]
    #[ignore = "requires DELTA_STORE_INSTALLER built from the previous shared-store release"]
    fn previous_store_cli_stages_sparse_release() {
        let installer = std::env::var_os("DELTA_STORE_INSTALLER").expect("previous installer");
        let f = Fixture::new();
        let target = &f.commits[0];
        let base = release(&f.previous, &members("base", &[]), true);
        let index: identity::DeltaIndex =
            identity::read_json(&base.path().join("runtime-delta.json")).unwrap();
        let sizes = index
            .blobs
            .into_iter()
            .map(|b| (b.sha256, b.packed_bytes))
            .collect();
        let files = members(target, &["openpilot-launch"]);
        let overlay = f.data.path().join("overlay");
        fs::create_dir_all(overlay.join("rust/bin")).unwrap();
        let (path, data, _) = &files[0];
        fs::write(overlay.join(path), data).unwrap();
        let dir = f.data.path().join("release");
        fs::create_dir(&dir).unwrap();
        fs::write(
            dir.join("runtime-manifest.json"),
            manifest_data(target, &files),
        )
        .unwrap();
        pack::from_dir(
            &dir,
            &dir,
            &overlay,
            base.path(),
            identity::BlobStore::CURRENT,
            &sizes,
        )
        .unwrap();
        let curl = dir.join("curl");
        fs::write(
            &curl,
            r#"#!/bin/sh
set -eu
for arg do
    case "$arg" in
        https://*/releases/download/*)
            name=${arg##*/}
            echo "$name" >> "$MIRROR/requests"
            exec cat "$MIRROR/$name"
            ;;
    esac
done
exit 1
"#,
        )
        .unwrap();
        fs::set_permissions(&curl, fs::Permissions::from_mode(0o755)).unwrap();
        let paths = std::env::join_paths(
            std::iter::once(dir.clone())
                .chain(std::env::split_paths(&std::env::var_os("PATH").unwrap())),
        )
        .unwrap();
        let output = Command::new(installer)
            .env("PATH", paths)
            .env("MIRROR", &dir)
            .args(["--stage-update", "--root"])
            .arg(&f.root)
            .args(["--target", target, "--reserve-bytes", "0"])
            .output()
            .unwrap();
        assert!(output.status.success(), "{output:?}");
        let requests = fs::read_to_string(dir.join("requests")).unwrap();
        assert_eq!(requests.lines().count(), 4, "{requests}");
        assert!(requests.lines().any(|name| name == blob_name(data)));
        assert!(!requests.contains(".tar.gz"));
        assert!(f.boot());
        assert_installed(&f.root, &files);
        f.confirm();
    }

    #[test]
    #[ignore = "release qualification uses the pinned baseline and new host executables"]
    fn legacy_installer_cli_and_compact_rollback() {
        // The local release qualification additionally supplies the unmodified
        // baseline executable. Regular crate tests exercise the same ABI below.
        let installer = std::env::var_os("DELTA_BASE_INSTALLER").expect("baseline installer");
        let current = std::env::var_os("DELTA_CURRENT_INSTALLER").unwrap();
        for rollback in [true, false] {
            let f = Fixture::new();
            let target = &f.commits[0];
            let rel = release(target, &members(target, &["openpilot-launch"]), false);
            let archive = rel
                .path()
                .join(format!("openpilot-rust-{target}-aarch64.tar.gz"));
            let descriptor = rel.path().join("runtime-release.json");
            let run = |cmd: &mut Command| {
                let out = cmd.output().unwrap();
                assert!(out.status.success(), "{out:?}");
            };
            run(Command::new(&installer)
                .arg("--stage-update")
                .arg("--root")
                .arg(&f.root)
                .arg("--target")
                .arg(target)
                .arg("--archive")
                .arg(&archive)
                .arg("--descriptor")
                .arg(&descriptor)
                .args(["--reserve-bytes", "0"]));
            // Exercise the target installer's normal activation ABI against the
            // old installer's staged checkout, without a release server.
            let candidate = f.staging.join("finalized");
            fs::remove_file(candidate.join("rust/.runtime-active")).unwrap();
            run(Command::new(&current)
                .arg("--root")
                .arg(&candidate)
                .arg("--reuse")
                .arg(&f.root)
                .args(["--reserve-bytes", "0"])
                .arg("--archive")
                .arg(&archive)
                .arg("--descriptor")
                .arg(&descriptor));
            assert!(candidate.join("rust/.runtime-active").is_dir());
            run(Command::new(&current)
                .arg("--root")
                .arg(f.staging.join("finalized"))
                .arg("--reuse")
                .arg(&f.root)
                .args(["--reserve-bytes", "0", "--check"]));
            run(Command::new(&installer)
                .args(["--activate-update", "--root"])
                .arg(&f.root)
                .arg("--staging")
                .arg(&f.staging));
            fs::write(f.staging.join(".update-last"), "stale marker").unwrap();
            if rollback {
                let script = Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../../scripts/runtime_rollback.sh");
                fs::create_dir_all(f.root.join("scripts")).unwrap();
                let dest = f.root.join("scripts/runtime_rollback.sh");
                fs::copy(script, &dest).unwrap();
                // The legacy shell must discard deployed, ignored web assets too.
                fs::write(f.root.join(".git/info/exclude"), "*.br\n*.gz\n").unwrap();
                fs::write(f.root.join("page.br"), "packed").unwrap();
                fs::write(f.root.join("page.gz"), "packed").unwrap();
                let bin = f.data.path().join("test-bin");
                fs::create_dir(&bin).unwrap();
                symlink("/bin/true", bin.join("sudo")).unwrap();
                let path = std::env::join_paths(
                    std::iter::once(bin)
                        .chain(std::env::split_paths(&std::env::var_os("PATH").unwrap())),
                )
                .unwrap();
                use rustix::fs::inotify::{self, CreateFlags, ReadFlags, WatchFlags};
                let fd = inotify::init(CreateFlags::NONBLOCK | CreateFlags::CLOEXEC).unwrap();
                inotify::add_watch(&fd, &f.staging, WatchFlags::DELETE | WatchFlags::MOVED_FROM)
                    .unwrap();
                run(Command::new("bash").arg(&dest).env("PATH", path));
                let mut bytes = [std::mem::MaybeUninit::uninit(); 4096];
                let mut reader = inotify::Reader::new(fd, &mut bytes);
                let mut deleted = false;
                let mut exchanged = false;
                while let Ok(event) = reader.next() {
                    let file = event
                        .file_name()
                        .and_then(|n| n.to_str().ok())
                        .unwrap_or("");
                    if file == ".update-last" && event.events().contains(ReadFlags::DELETE) {
                        deleted = true;
                    }
                    if file.starts_with("old_openpilot.")
                        && event.events().contains(ReadFlags::MOVED_FROM)
                    {
                        assert!(deleted);
                        exchanged = true;
                    }
                }
                assert!(exchanged);
                assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.previous);
                let rejected = f.staging.join(format!("rejected-{target}"));
                assert_eq!(fs::read_dir(rejected).unwrap().count(), 2);
            } else {
                f.confirm();
            }
            assert!(!f.staging.join(".update-trial").exists());
            assert!(!f.staging.join(".update-last").exists());
            assert!(!fs::read_dir(&f.staging).unwrap().flatten().any(|e| e
                .file_name()
                .to_string_lossy()
                .starts_with("old_openpilot.")));
        }
    }
    fn engaged(f: &Fixture, value: &str) {
        fs::write(f.data.path().join("params/d/IsEngaged"), value).unwrap();
    }
    fn mark_healthy(f: &Fixture) {
        let marker = fs::read_to_string(f.staging.join(".update-trial")).unwrap();
        let deadline = Instant::now() + Duration::from_secs(1);
        assert!(transaction::mark_trial_healthy(&f.root, &marker, deadline, || true).unwrap());
        assert!(transaction::trial_healthy(&f.root).unwrap());
    }
    #[test]
    fn boots_that_only_ever_drive_keep_the_update_and_accept_the_next() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        f.child("", "boot", 0);
        engaged(&f, "1");
        for drive in 0..3 {
            f.child("", "boot", 0);
            assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[0]);
            if drive == 0 {
                let dir = f.delta();
                mark_healthy(&f);
                // Nothing is removed while driving, not even on a repeat.
                mark_healthy(&f);
                assert!(dir.join("backup/COMPLETE").is_file());
                assert!(dir.join("new").is_dir());
                let store = f.root.join("rust/.runtime-packages");
                assert_eq!(fs::read_dir(store.join(".pins")).unwrap().count(), 2);
            } else {
                assert!(!f.staging.join(".update-trial").exists());
                assert_eq!(fs::read_dir(f.staging.join("delta")).unwrap().count(), 0);
            }
        }
        assert!(!f
            .staging
            .join(format!("rejected-{}", f.commits[0]))
            .exists());
        engaged(&f, "0");
        f.stage(&f.commits[1], 0).unwrap();
        assert!(f.boot());
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[1]);
    }
    #[test]
    fn staging_finishes_a_healthy_trial_onroad_only_when_disengaged() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        let refused = |f: &Fixture| {
            let error = f.stage(&f.commits[1], 0).unwrap_err().to_string();
            assert!(error.contains("another update is on trial"), "{error}");
            assert!(f.delta().join("backup/COMPLETE").is_file());
        };
        fs::write(f.data.path().join("params/d/IsOnroad"), "1").unwrap();
        refused(&f);
        engaged(&f, "1");
        mark_healthy(&f);
        refused(&f);
        fs::remove_file(f.data.path().join("params/d/IsEngaged")).unwrap();
        refused(&f);
        engaged(&f, "unknown");
        refused(&f);
        engaged(&f, "0");
        f.stage(&f.commits[1], 0).unwrap();
        assert!(!f.staging.join(".update-trial").exists());
        assert!(f.boot());
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[1]);
        f.confirm();
    }
    fn journal_state(f: &Fixture) -> String {
        let journal: serde_json::Value =
            identity::read_json(&f.delta().join("journal.json")).unwrap();
        journal["state"].as_str().unwrap().to_owned()
    }
    #[test]
    fn a_drive_that_starts_while_waiting_for_the_locks_stops_the_cleanup() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        let marker = fs::read_to_string(f.staging.join(".update-trial")).unwrap();
        // `alive` runs with both locks held, after the caller read "disengaged".
        let confirmed = transaction::confirm_trial(&f.root, &marker, || {
            engaged(&f, "1");
            true
        });
        assert!(!confirmed.unwrap());
        assert_eq!(journal_state(&f), "TRIAL");
        assert!(f.delta().join("backup/COMPLETE").is_file());

        mark_healthy(&f);
        engaged(&f, "0");
        let lock = fs::File::options()
            .write(true)
            .open(f.root.join("rust/.runtime-install.lock"))
            .unwrap();
        lock.lock().unwrap();
        thread::scope(|scope| {
            let staged = scope.spawn(|| f.stage(&f.commits[1], 0));
            thread::sleep(Duration::from_millis(1500));
            engaged(&f, "1");
            lock.unlock().unwrap();
            let error = staged.join().unwrap().unwrap_err().to_string();
            assert!(error.contains("another update is on trial"), "{error}");
        });
        assert_eq!(journal_state(&f), "HEALTHY");
        assert!(f.delta().join("backup/COMPLETE").is_file());
    }
    #[test]
    fn a_drive_that_starts_during_the_cleanup_pauses_it_until_disengaged() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        let out = f
            .child_command("", "confirm-interrupted")
            .env("DELTA_TEST_DRIVE_AFTER", "new")
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(journal_state(&f), "COMMITTED");
        assert!(!f.delta().join("new").exists());
        assert!(f.delta().join("backup/COMPLETE").is_file());
        let generations = || {
            fs::read_dir(f.root.join("rust/.runtime-packages"))
                .unwrap()
                .flatten()
                .filter(|e| e.file_name().to_string_lossy().starts_with("gen-"))
                .count()
        };
        assert_eq!(generations(), 2);
        assert!(transaction::trial_healthy(&f.root).unwrap());
        assert!(f.stage(&f.commits[1], 0).is_err());
        assert!(f.delta().join("backup/COMPLETE").is_file());

        engaged(&f, "0");
        f.confirm();
        assert_eq!(generations(), 1);
        assert!(!f.staging.join(".update-trial").exists());
        f.stage(&f.commits[1], 0).unwrap();
    }
    #[test]
    fn a_healthy_journal_that_disagrees_changes_nothing_and_still_boots() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        mark_healthy(&f);
        let untouched = || {
            assert!(f.stage(&f.commits[1], 0).is_err());
            for _ in 0..3 {
                f.child("", "boot", 0);
            }
            assert_eq!(journal_state(&f), "HEALTHY");
            assert!(f.delta().join("backup/COMPLETE").is_file());
            assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[0]);
        };

        let marker = f.staging.join(".update-trial");
        let ours = fs::read_to_string(&marker).unwrap();
        let other = ours.replace("nonce=", "nonce=other");
        fs::write(&marker, &other).unwrap();
        untouched();
        assert!(transaction::confirm_trial(&f.root, &other, || true).is_err());
        assert_eq!(fs::read_to_string(&marker).unwrap(), other);
        fs::write(&marker, &ours).unwrap();

        let plan_path = f.delta().join("plan.json");
        let plan = fs::read(&plan_path).unwrap();
        let mut changed: serde_json::Value = serde_json::from_slice(&plan).unwrap();
        changed["branch"] = "main".into();
        changed["previous"] = "d".repeat(40).into();
        fs::write(&plan_path, changed.to_string()).unwrap();
        untouched();
        fs::write(&plan_path, plan).unwrap();

        let active = f.root.join("rust/.runtime-active");
        let new = fs::read_link(&active).unwrap();
        let old = fs::read_dir(f.root.join("rust/.runtime-packages"))
            .unwrap()
            .flatten()
            .map(|e| Path::new(".runtime-packages").join(e.file_name()))
            .find(|p| p.to_string_lossy().contains("/gen-") && *p != new)
            .unwrap();
        fs::remove_file(&active).unwrap();
        symlink(&old, &active).unwrap();
        untouched();
        fs::remove_file(&active).unwrap();
        symlink(&new, &active).unwrap();

        f.child("", "boot", 0);
        assert!(!marker.exists());
        f.stage(&f.commits[1], 0).unwrap();
    }
    #[test]
    fn a_healthy_trial_returns_by_hand_but_not_automatically() {
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        engaged(&f, "1");
        mark_healthy(&f);
        // The script ends a real return with `sudo reboot`: never reach the host's.
        let bin = f.data.path().join("stub-bin");
        let called = f.data.path().join("sudo-called");
        fs::create_dir(&bin).unwrap();
        fs::write(
            bin.join("sudo"),
            format!("#!/bin/sh\ntouch '{}'\n", called.display()),
        )
        .unwrap();
        fs::set_permissions(bin.join("sudo"), fs::Permissions::from_mode(0o755)).unwrap();
        let out = Command::new("bash")
            .arg(f.root.join("scripts/runtime_rollback.sh"))
            .args(["--auto", "the updated version stopped"])
            .env("PATH", format!("{}:/usr/bin:/bin", bin.display()))
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        assert!(!called.exists());
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[0]);
        assert!(transaction::trial_healthy(&f.root).unwrap());
        transaction::rollback_delta(&f.root, &f.staging, "returned by hand").unwrap();
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.previous);
    }
    #[test]
    fn stable_notice_and_deferred_disengaged_cleanup() {
        use openpilot_update_notify::{Kind, Observation, DIRECTORY, SOCKET};
        let f = Fixture::new();
        f.stage(&f.commits[0], 0).unwrap();
        assert!(f.boot());
        let backup = f.staging.join("old_openpilot.XyZ123");
        fs::create_dir(&backup).unwrap();
        git(&backup, &["init", "-q"]);
        commit(&backup);
        let engaged = f.data.path().join("params/d/IsEngaged");
        fs::write(&engaged, "1").unwrap();
        let queue = f.staging.join(DIRECTORY);
        fs::create_dir_all(&queue).unwrap();
        let socket = std::os::unix::net::UnixDatagram::bind(queue.join(SOCKET)).unwrap();
        socket
            .set_read_timeout(Some(std::time::Duration::from_secs(1)))
            .unwrap();
        mark_healthy(&f);
        let mut buf = [0; 8192];
        let n = socket.recv(&mut buf).unwrap();
        let event: Observation = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(event.kind, Kind::Stable);
        assert_eq!(event.to.as_ref(), Some(&f.commits[0]));
        assert!(backup.is_dir());
        fs::write(&engaged, "0").unwrap();
        // An edited checkout is not disposable yet, so its cleanup stays pending.
        fs::write(backup.join("edited"), "").unwrap();
        f.confirm();
        assert!(!f.staging.join(".update-last").exists());
        assert!(backup.is_dir());
        assert!(f.staging.join(".legacy-cleanup-pending").is_file());
        fs::remove_file(backup.join("edited")).unwrap();
        fs::write(&engaged, "1").unwrap();
        assert!(transaction::retry_legacy_cleanup(&f.root).unwrap());
        assert!(backup.is_dir());
        fs::write(engaged, "0").unwrap();
        assert!(!transaction::retry_legacy_cleanup(&f.root).unwrap());
        assert!(!backup.exists());
    }
    #[test]
    fn legacy_confirm_retires_backup_when_disengaged() {
        let f = Fixture::new();
        let backup = f.staging.join("old_openpilot.abc123");
        fs::create_dir_all(&backup).unwrap();
        git(&backup, &["init", "-q"]);
        commit(&backup);
        let marker = format!(
            "backup={}\nprevious={}\ntarget={}\n",
            backup.display(),
            f.commits[0],
            f.previous
        );
        fs::write(f.staging.join(".update-trial"), &marker).unwrap();
        fs::write(f.staging.join(".update-last"), "stale").unwrap();
        assert!(!transaction::confirm_trial(&f.root, &marker, || false).unwrap());
        assert!(transaction::confirm_trial(&f.root, &marker, || true).unwrap());
        assert!(!backup.exists());
        assert!(!f.staging.join(".update-last").exists());
    }

    fn stage_without_source_assets(root: &Path, target: &str) -> Result<String> {
        let files = members(target, &["openpilot-launch"]);
        let rel = release(target, &files, true);
        let args = [
            "--root".into(),
            root.to_owned().into_os_string(),
            "--target".into(),
            target.into(),
            "--reserve-bytes".into(),
            "0".into(),
        ];
        transaction::prepare(
            StageOptions::parse(args.into_iter())?,
            &Mirror::new(rel.path()),
        )
    }

    fn debug_index_stat(root: &Path, path: &str) -> (u64, u64) {
        let out = git(root, &["ls-files", "--debug", "--", path]);
        let mut ino = None;
        let mut size = None;
        for line in out.lines() {
            for part in line.split('\t') {
                let trimmed = part.trim();
                if let Some(rest) = trimmed.strip_prefix("ino: ") {
                    ino = rest.split_whitespace().next().and_then(|v| v.parse().ok());
                } else if let Some(rest) = trimmed.strip_prefix("size: ") {
                    size = rest.split_whitespace().next().and_then(|v| v.parse().ok());
                }
            }
        }
        (ino.expect(&out), size.expect(&out))
    }

    #[test]
    fn delta_index_preserves_unchanged_stat_and_refreshes_changed_entries() {
        let f = Fixture::new();
        // Add an unchanged file and a mode-only changed file on top of base fixture.
        fs::write(f.root.join("unchanged.txt"), "steady content\n").unwrap();
        fs::write(f.root.join("mode_only.sh"), "#!/bin/sh\necho hi\n").unwrap();
        fs::set_permissions(
            f.root.join("mode_only.sh"),
            fs::Permissions::from_mode(0o644),
        )
        .unwrap();
        git(&f.root, &["add", "unchanged.txt", "mode_only.sh"]);
        let prev = commit(&f.root);
        let base_pkg = release(&prev, &members("base", &[]), false);
        run(&options(&f.root), &Mirror::new(base_pkg.path())).unwrap();

        fs::write(f.root.join("version"), "modified").unwrap();
        fs::set_permissions(
            f.root.join("mode_only.sh"),
            fs::Permissions::from_mode(0o755),
        )
        .unwrap();
        fs::write(f.root.join("added_new.txt"), "fresh").unwrap();
        fs::remove_file(f.root.join("removed")).unwrap();
        git(
            &f.root,
            &["add", "version", "mode_only.sh", "added_new.txt", "removed"],
        );
        let target = commit(&f.root);
        git(&f.root, &["reset", "--hard", &prev]);

        let before_stat = debug_index_stat(&f.root, "unchanged.txt");
        assert_ne!(before_stat.0, 0);
        assert_ne!(before_stat.1, 0);
        let live_index = f.root.join(".git/index");
        let before_bytes = fs::read(&live_index).unwrap();
        let before_ino = fs::symlink_metadata(&live_index).unwrap().ino();

        stage_without_source_assets(&f.root, &target).unwrap();
        assert!(f.boot());

        // Backup index is an independent copy (not hardlinked) with exact original bytes and SHA-256.
        let delta_dir = f.delta();
        let backup_idx = delta_dir.join("backup/git/index");
        assert_eq!(fs::read(&backup_idx).unwrap(), before_bytes);
        assert_ne!(fs::symlink_metadata(&backup_idx).unwrap().ino(), before_ino);
        let backup_sha = fs::read_to_string(delta_dir.join("backup/git/index.sha256")).unwrap();
        assert_eq!(backup_sha.trim(), identity::digest(&backup_idx).unwrap());

        // Git preserves the unchanged entry and refreshes stat for installed files.
        assert_eq!(debug_index_stat(&f.root, "unchanged.txt"), before_stat);
        for path in ["version", "added_new.txt", "mode_only.sh"] {
            let stat = fs::metadata(f.root.join(path)).unwrap();
            assert_eq!(
                debug_index_stat(&f.root, path),
                (stat.ino() & u64::from(u32::MAX), stat.len())
            );
        }
        assert!(git(&f.root, &["ls-files", "--", "removed"]).is_empty());
        assert!(git(&f.root, &["diff", "--name-only", "HEAD"]).is_empty());

        // Rollback restores exact original index bytes.
        transaction::rollback_delta(&f.root, &f.staging, "verify rollback").unwrap();
        assert_eq!(fs::read(&live_index).unwrap(), before_bytes);
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), prev);
    }

    const PAST_RTC_SECONDS: u64 = 1_785_251_099;
    const CLOCK_TEST_PATHS: [&str; 4] = ["keep.txt", "newest.txt", "version", "added1"];

    enum DeltaRefresh {
        Normal,
        BrokenFilter,
        NoRewrite,
    }

    fn use_past_rtc_for_delta(refresh: DeltaRefresh) -> (Fixture, Vec<u8>, std::time::SystemTime) {
        let f = Fixture::new();
        let real_git = Command::new("sh")
            .args(["-c", "command -v git"])
            .output()
            .unwrap();
        assert!(real_git.status.success());
        let git_shim = f.data.path().join("git");
        // Only override the filesystem mtimes produced by delta publication.
        fs::write(
            &git_shim,
            r#"#!/bin/sh
set -eu
case "${GIT_INDEX_FILE-}: $* " in
  */target-index:*" --refresh "*)
    if [ "$DELTA_SKIP_REFRESH" = 1 ]; then exit 0; fi
    ;;
esac
"$DELTA_REAL_GIT" "$@"
case "${GIT_INDEX_FILE-}: $* " in
  */target-index:*" read-tree "*)
    touch -m -d "@$DELTA_PAST_RTC" -- "$GIT_INDEX_FILE" version added1
    ;;
  */target-index:*" --refresh "*)
    touch -m -d "@$DELTA_PAST_RTC" -- "$GIT_INDEX_FILE"
    ;;
esac
"#,
        )
        .unwrap();
        fs::set_permissions(&git_shim, fs::Permissions::from_mode(0o755)).unwrap();
        let future =
            std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1_893_456_000);
        let keep = f.root.join("keep.txt");
        fs::write(&keep, b"abc").unwrap();
        fs::File::open(&keep).unwrap().set_modified(future).unwrap();
        let newest = f.root.join("newest.txt");
        fs::write(&newest, b"most recent").unwrap();
        fs::File::open(&newest)
            .unwrap()
            .set_modified(future + std::time::Duration::from_secs(7))
            .unwrap();
        git(&f.root, &["add", "keep.txt", "newest.txt"]);
        let previous = commit(&f.root);
        let package = release(&previous, &members("base", &[]), false);
        run(&options(&f.root), &Mirror::new(package.path())).unwrap();
        fs::write(f.root.join("version"), b"1").unwrap();
        fs::write(f.root.join("added1"), b"new").unwrap();
        git(&f.root, &["add", "version", "added1"]);
        let target = commit(&f.root);
        git(&f.root, &["reset", "--hard", &previous]);
        git(&f.root, &["update-index", "--index-version=4"]);
        let index = f.root.join(".git/index");
        let file = fs::File::open(&index).unwrap();
        file.set_modified(future).unwrap();
        let original = fs::read(&index).unwrap();
        stage_without_source_assets(&f.root, &target).unwrap();
        if matches!(refresh, DeltaRefresh::BrokenFilter) {
            fs::write(f.root.join(".git/info/attributes"), b"added1 filter=lfs\n").unwrap();
            // Simulate a failing filter that also damages the index it sees.
            git(
                &f.root,
                &[
                    "config",
                    "filter.lfs.process",
                    r#"printf corrupt > "$GIT_INDEX_FILE"; false"#,
                ],
            );
            git(&f.root, &["config", "filter.lfs.required", "true"]);
        }
        let path = std::iter::once(f.data.path().to_path_buf())
            .chain(std::env::split_paths(&std::env::var_os("PATH").unwrap()).collect::<Vec<_>>());
        let real_git = String::from_utf8(real_git.stdout).unwrap();
        let out = f
            .child_command("", "boot")
            .env("DELTA_REAL_GIT", real_git.trim())
            .env("DELTA_PAST_RTC", PAST_RTC_SECONDS.to_string())
            .env(
                "DELTA_SKIP_REFRESH",
                if matches!(refresh, DeltaRefresh::NoRewrite) {
                    "1"
                } else {
                    "0"
                },
            )
            .env("PATH", std::env::join_paths(path).unwrap())
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        if matches!(refresh, DeltaRefresh::BrokenFilter) {
            let output = [out.stdout, out.stderr].concat();
            assert!(String::from_utf8_lossy(&output).contains("Git delta stat refresh failed"));
        }
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), target);
        (f, original, future)
    }

    fn quiet_checkout_diff(root: &Path) -> Option<i32> {
        Command::new("git")
            .args(["--no-optional-locks", "diff", "--quiet", "HEAD", "--"])
            .current_dir(root)
            .status()
            .unwrap()
            .code()
    }

    #[test]
    fn delta_index_retains_seed_when_stat_refresh_fails_or_skips_write() {
        for refresh in [DeltaRefresh::BrokenFilter, DeltaRefresh::NoRewrite] {
            let (f, _, backup_mtime) = use_past_rtc_for_delta(refresh);
            let delta = f.delta();
            let live = f.root.join(".git/index");
            assert_eq!(
                fs::read(&live).unwrap(),
                fs::read(delta.join("target-index")).unwrap()
            );
            assert_eq!(
                fs::metadata(&live).unwrap().modified().unwrap(),
                backup_mtime + std::time::Duration::from_secs(9)
            );
            assert_eq!(debug_index_stat(&f.root, "version"), (0, 0));
            for path in ["keep.txt", "newest.txt"] {
                let stat = fs::metadata(f.root.join(path)).unwrap();
                assert_eq!(
                    debug_index_stat(&f.root, path),
                    (stat.ino() & u64::from(u32::MAX), stat.len())
                );
            }
            assert!(!fs::read_dir(delta)
                .unwrap()
                .flatten()
                .any(|entry| { entry.file_name().to_string_lossy().starts_with(".tmp") }));
        }
    }

    #[test]
    fn delta_index_publishes_after_preserved_and_old_rtc_mtimes() {
        let (f, _, backup_mtime) = use_past_rtc_for_delta(DeltaRefresh::Normal);
        let past_rtc =
            std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(PAST_RTC_SECONDS);
        assert_eq!(
            fs::metadata(f.delta().join("target-index"))
                .unwrap()
                .modified()
                .unwrap(),
            past_rtc
        );
        assert_eq!(
            fs::metadata(f.delta().join("backup/git/index"))
                .unwrap()
                .modified()
                .unwrap(),
            backup_mtime
        );
        let index_mtime = fs::metadata(f.root.join(".git/index"))
            .unwrap()
            .modified()
            .unwrap();
        assert!(index_mtime >= backup_mtime + std::time::Duration::from_secs(1));
        for path in CLOCK_TEST_PATHS {
            let expected = match path {
                "keep.txt" => backup_mtime,
                "newest.txt" => backup_mtime + std::time::Duration::from_secs(7),
                _ => past_rtc,
            };
            let stat = fs::metadata(f.root.join(path)).unwrap();
            assert_eq!(stat.modified().unwrap(), expected);
            let debug = git(&f.root, &["ls-files", "--debug", "--", path]);
            assert!(
                debug.contains(&format!("mtime: {}:{}", stat.mtime(), stat.mtime_nsec())),
                "{debug}"
            );
            assert!(index_mtime > expected);
        }
    }

    #[test]
    fn delta_index_dirty_check_avoids_content_opens_and_index_writes() {
        use rustix::fs::inotify::{self, CreateFlags, Reader, WatchFlags};
        let (f, _, _) = use_past_rtc_for_delta(DeltaRefresh::Normal);
        let index = f.root.join(".git/index");
        let before = fs::metadata(&index).unwrap();
        let original = fs::read(&index).unwrap();
        let inotify = inotify::init(CreateFlags::NONBLOCK | CreateFlags::CLOEXEC).unwrap();
        for path in CLOCK_TEST_PATHS {
            inotify::add_watch(&inotify, f.root.join(path), WatchFlags::OPEN).unwrap();
        }
        inotify::add_watch(
            &inotify,
            &index,
            WatchFlags::MODIFY | WatchFlags::ATTRIB | WatchFlags::DELETE_SELF,
        )
        .unwrap();
        assert_eq!(quiet_checkout_diff(&f.root), Some(0));
        let mut buf = [std::mem::MaybeUninit::uninit(); 1024];
        let mut events = Reader::new(&inotify, &mut buf);
        assert_eq!(events.next().unwrap_err(), rustix::io::Errno::AGAIN);
        let after = fs::metadata(&index).unwrap();
        assert_eq!(after.ino(), before.ino());
        assert_eq!(after.modified().unwrap(), before.modified().unwrap());
        assert_eq!(fs::read(&index).unwrap(), original);

        // A stale index timestamp must make the same observer see the bug.
        let past_rtc =
            std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(PAST_RTC_SECONDS);
        fs::File::open(&index)
            .unwrap()
            .set_modified(past_rtc)
            .unwrap();
        while events.next().is_ok() {}
        assert_eq!(quiet_checkout_diff(&f.root), Some(0));
        assert!(events
            .next()
            .unwrap()
            .events()
            .contains(inotify::ReadFlags::OPEN));
    }

    #[test]
    fn delta_index_detects_same_size_edit_and_restores_backup() {
        let (f, original, original_mtime) = use_past_rtc_for_delta(DeltaRefresh::Normal);
        let keep = f.root.join("keep.txt");
        fs::write(&keep, b"abd").unwrap();
        fs::File::open(&keep)
            .unwrap()
            .set_modified(original_mtime)
            .unwrap();
        assert_eq!(quiet_checkout_diff(&f.root), Some(1));
        transaction::rollback_delta(&f.root, &f.staging, "restore index after RTC regression")
            .unwrap();
        let index = f.root.join(".git/index");
        assert_eq!(fs::read(&index).unwrap(), original);
        assert_eq!(
            fs::metadata(&index).unwrap().modified().unwrap(),
            original_mtime
        );
        assert_eq!(fs::read(&keep).unwrap(), b"abd");
        assert_eq!(quiet_checkout_diff(&f.root), Some(1));
    }

    #[test]
    fn delta_index_accepts_skip_hash_and_preserves_racy_mtime_and_fallbacks() {
        // 1. All-zero checksum (index.skipHash=true) must be accepted, not rejected as corrupt.
        let f = Fixture::new();
        fs::write(f.root.join("keep.txt"), "same-len-a").unwrap();
        git(&f.root, &["add", "keep.txt"]);
        let prev = commit(&f.root);
        let base_pkg = release(&prev, &members("base", &[]), false);
        run(&options(&f.root), &Mirror::new(base_pkg.path())).unwrap();
        fs::write(f.root.join("version"), "next").unwrap();
        git(&f.root, &["add", "version"]);
        let target = commit(&f.root);
        git(&f.root, &["reset", "--hard", &prev]);

        let live_index = f.root.join(".git/index");
        let mut raw = fs::read(&live_index).unwrap();
        let len = raw.len();
        raw[len - 20..].fill(0);
        fs::write(&live_index, &raw).unwrap();

        // Set live index mtime equal to keep.txt mtime (racy-clean boundary).
        let keep_mtime = fs::metadata(f.root.join("keep.txt"))
            .unwrap()
            .modified()
            .unwrap();
        let idx_file = fs::OpenOptions::new()
            .write(true)
            .open(&live_index)
            .unwrap();
        idx_file
            .set_times(fs::FileTimes::new().set_modified(keep_mtime))
            .unwrap();
        drop(idx_file);

        stage_without_source_assets(&f.root, &target).unwrap();
        assert!(f.boot());
        let backup_mtime = fs::metadata(f.delta().join("backup/git/index"))
            .unwrap()
            .modified()
            .unwrap();
        assert_eq!(backup_mtime, keep_mtime);
        assert!(git(&f.root, &["diff", "--name-only", "HEAD"]).is_empty());
        f.confirm();

        // 2. skip-worktree triggers conservative empty private index fallback safely.
        let f2 = Fixture::new();
        fs::write(f2.root.join("keep.txt"), "alpha").unwrap();
        git(&f2.root, &["add", "keep.txt"]);
        let prev2 = commit(&f2.root);
        let base_pkg2 = release(&prev2, &members("base", &[]), false);
        run(&options(&f2.root), &Mirror::new(base_pkg2.path())).unwrap();
        fs::write(f2.root.join("version"), "v2").unwrap();
        git(&f2.root, &["add", "version"]);
        let target2 = commit(&f2.root);
        git(&f2.root, &["reset", "--hard", &prev2]);
        git(&f2.root, &["update-index", "--skip-worktree", "keep.txt"]);
        let before_idx2 = fs::read(f2.root.join(".git/index")).unwrap();
        stage_without_source_assets(&f2.root, &target2).unwrap();
        assert!(f2.boot());
        // Conservative path clears stat for all entries including keep.txt.
        assert_eq!(debug_index_stat(&f2.root, "keep.txt"), (0, 0));
        transaction::rollback_delta(&f2.root, &f2.staging, "restore skip-worktree").unwrap();
        assert_eq!(fs::read(f2.root.join(".git/index")).unwrap(), before_idx2);
    }

    #[test]
    fn delta_index_interrupted_private_seed_points_roll_back_cleanly() {
        for point in [
            "before-private-index-copy",
            "before-read-tree",
            "before-index-publish",
            "after-A3",
        ] {
            let f = Fixture::new();
            stage_without_source_assets(&f.root, &f.commits[0]).unwrap();
            let index = fs::read(f.root.join(".git/index")).unwrap();
            f.child(point, "boot", 86);
            f.child("", "boot", 0);
            f.child("", "boot", 0);
            f.check_old(&index);
        }
    }

    #[test]
    fn delta_index_rejects_corrupt_live_or_backup_and_supports_legacy_journal() {
        // 1. Corrupt live index before backup is rejected cleanly without applying.
        let f = Fixture::new();
        stage_without_source_assets(&f.root, &f.commits[0]).unwrap();
        let live_index = f.root.join(".git/index");
        let mut corrupt = fs::read(&live_index).unwrap();
        let last = corrupt.len() - 1;
        corrupt[last] ^= 0x55;
        fs::write(&live_index, &corrupt).unwrap();
        assert!(!f.boot());
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.previous);
        assert!(f
            .staging
            .join(format!("rejected-{}/reason.txt", f.commits[0]))
            .is_file());

        // 2. Missing or corrupt backup index after APPLYING refuses rollback and preserves journal.
        for tamper in ["missing", "corrupt_with_sha", "corrupt_legacy"] {
            let f = Fixture::new();
            stage_without_source_assets(&f.root, &f.commits[0]).unwrap();
            f.child("A1", "boot", 86);
            let delta = f.delta();
            let backup_idx = delta.join("backup/git/index");
            let backup_sha = delta.join("backup/git/index.sha256");
            match tamper {
                "missing" => fs::remove_file(&backup_idx).unwrap(),
                "corrupt_with_sha" => {
                    let mut bytes = fs::read(&backup_idx).unwrap();
                    bytes[0] ^= 0xff;
                    fs::write(&backup_idx, bytes).unwrap();
                }
                "corrupt_legacy" => {
                    fs::remove_file(&backup_sha).unwrap();
                    let mut bytes = fs::read(&backup_idx).unwrap();
                    let last = bytes.len() - 1;
                    bytes[last] ^= 0xff;
                    fs::write(&backup_idx, bytes).unwrap();
                }
                _ => unreachable!(),
            }
            assert!(transaction::activate(&f.root, &f.staging, f.data.path()).is_err());
            assert!(delta.join("journal.json").is_file());
        }

        // 3. Legacy journal (no index.sha256, valid backup/git/index) rolls back cleanly.
        let f = Fixture::new();
        stage_without_source_assets(&f.root, &f.commits[0]).unwrap();
        let orig_index = fs::read(f.root.join(".git/index")).unwrap();
        f.child("A1", "boot", 86);
        fs::remove_file(f.delta().join("backup/git/index.sha256")).unwrap();
        assert!(f.boot());
        f.check_old(&orig_index);
    }

    #[test]
    fn split_index_with_immediate_expiry_preserves_sharedindex_and_rolls_back() {
        let f = Fixture::new();
        git(&f.root, &["config", "core.splitIndex", "true"]);
        git(&f.root, &["config", "splitIndex.sharedIndexExpire", "now"]);
        // Force Git to materialize a split index + sharedindex.<hex>.
        git(&f.root, &["update-index", "--split-index"]);
        let git_dir = f.root.join(".git");
        let shared_files: Vec<(String, Vec<u8>)> = fs::read_dir(&git_dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter_map(|e| {
                let name = e.file_name().into_string().ok()?;
                if name.starts_with("sharedindex.") {
                    let bytes = fs::read(e.path()).ok()?;
                    Some((name, bytes))
                } else {
                    None
                }
            })
            .collect();
        assert!(
            !shared_files.is_empty(),
            "expected Git to create sharedindex.* under core.splitIndex=true"
        );
        let orig_index = fs::read(git_dir.join("index")).unwrap();
        let orig_gen = activation::active_generation(&f.root)
            .unwrap()
            .file_name()
            .unwrap()
            .to_os_string();

        stage_without_source_assets(&f.root, &f.commits[0]).unwrap();
        // Activate update: private read-tree must use -c core.splitIndex=false so sharedindex.* is never expired.
        assert!(f.boot());
        assert_eq!(git(&f.root, &["rev-parse", "HEAD"]), f.commits[0]);
        assert!(git(&f.root, &["diff-index", "--cached", "--quiet", "HEAD"]).is_empty());
        for (name, bytes) in &shared_files {
            assert_eq!(
                fs::read(git_dir.join(name)).unwrap(),
                *bytes,
                "activate must not expire/delete existing {name}"
            );
            assert_eq!(
                fs::read(f.delta().join("backup/git").join(name)).unwrap(),
                *bytes,
                "backup must preserve {name}"
            );
        }

        // Even if live sharedindex.* disappears during trial, rollback restores it from backup!
        for (name, _) in &shared_files {
            fs::remove_file(git_dir.join(name)).unwrap();
        }
        transaction::rollback_delta(&f.root, &f.staging, "split-index-rollback-test").unwrap();
        f.check_old(&orig_index);
        assert_eq!(
            activation::active_generation(&f.root)
                .unwrap()
                .file_name()
                .unwrap(),
            orig_gen
        );
        for (name, bytes) in &shared_files {
            assert_eq!(
                fs::read(git_dir.join(name)).unwrap(),
                *bytes,
                "rollback must restore {name}"
            );
        }
        // Live split index + restored sharedindex must validate cleanly with Git.
        assert!(git(&f.root, &["diff-index", "--cached", "--quiet", "HEAD"]).is_empty());

        // Non-regular sharedindex.* (symlink) is rejected cleanly before mutating checkout.
        let f2 = Fixture::new();
        stage_without_source_assets(&f2.root, &f2.commits[0]).unwrap();
        std::os::unix::fs::symlink(
            f2.root.join(".git/index"),
            f2.root
                .join(".git/sharedindex.0123456789abcdef0123456789abcdef01234567"),
        )
        .unwrap();
        assert!(!f2.boot());
        assert_eq!(git(&f2.root, &["rev-parse", "HEAD"]), f2.previous);
    }
}
