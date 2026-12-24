//! Device-local validation receipts bound to the actual native execution provider.
use super::{catalog::Catalog, sha256, sha256_bytes, sha256_reader, Error};
use serde::{Deserialize, Serialize};
use std::{
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::Path,
};

pub const RECEIPT_SCHEMA: u32 = 3;
const MAX_RECEIPT_BYTES: u64 = 64 * 1024;
const RECEIPT_FILE: &str = "boot_validation.json";
/// Hashes already checked, kept apart from `RECEIPT_FILE`: a USB failure says
/// nothing about the files.
const INTEGRITY_FILE: &str = "boot_integrity.json";
const INTEGRITY_SCHEMA: u32 = 1;
const RECEIPT_LOCK: &str = ".boot-validation.lock";

#[derive(Serialize, Deserialize)]
pub struct Device {
    pub device: String,
    pub machine_id: String,
    pub os: String,
    pub kernel: String,
    pub machine: String,
}
impl Device {
    pub fn read(root: &Path) -> Result<Self, Error> {
        let device = fs::read_to_string(root.join("sys/firmware/devicetree/base/model"))?;
        Ok(Self {
            device: device
                .trim_matches('\0')
                .split("comma ")
                .last()
                .unwrap_or("")
                .to_owned(),
            machine_id: fs::read_to_string(root.join("etc/machine-id"))?
                .trim()
                .to_owned(),
            os: fs::read_to_string(root.join("VERSION"))?.trim().to_owned(),
            kernel: fs::read_to_string(root.join("proc/sys/kernel/osrelease"))?
                .trim()
                .to_owned(),
            machine: std::env::consts::ARCH.into(),
        })
    }
}

#[must_use]
pub fn cameras(device: &str) -> Vec<[u32; 2]> {
    match device {
        "mici" => vec![[1344, 760]],
        "tici" | "tizi" => vec![[1928, 1208]],
        _ => vec![[1928, 1208], [1344, 760]],
    }
}

pub struct Provider<'a> {
    pub worker: &'a Path,
    pub runner: &'a Path,
    pub manifest_sha256: &'a str,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FileStamp {
    pub role: String,
    pub sha256: String,
    pub bytes: u64,
    pub dev: u64,
    pub ino: u64,
    pub size: u64,
    pub mtime_sec: i64,
    pub mtime_nsec: i64,
    pub ctime_sec: i64,
    pub ctime_nsec: i64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Receipt {
    pub schema: u32,
    pub key: String,
    pub pickle: FileStamp,
    pub runtime: FileStamp,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Integrity {
    schema: u32,
    pickle: FileStamp,
    runtime: FileStamp,
}

pub(super) fn sync_dir(dir: &Path) -> std::io::Result<()> {
    File::open(dir)?.sync_all()
}

/// Short per-model lock serializing receipt publication, invalidation and
/// failure/rejection updates. Never hold across smoke or downloads.
pub(super) fn with_receipt_lock<T, E>(
    root: &Path,
    f: impl FnOnce() -> Result<T, E>,
) -> Result<T, E>
where
    E: From<std::io::Error>,
{
    let lock_file = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .open(root.join(RECEIPT_LOCK))?;
    lock_file.lock()?;
    let result = f();
    let _ = lock_file.unlock();
    result
}

fn remove_unlocked(root: &Path, name: &str) -> std::io::Result<()> {
    match fs::remove_file(root.join(name)) {
        Ok(()) => sync_dir(root),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(error),
    }
}

/// The GPU check has to run again. The checked hashes stay.
pub(super) fn invalidate_receipt_unlocked(root: &Path) -> std::io::Result<()> {
    remove_unlocked(root, RECEIPT_FILE)
}

/// Neither the GPU check nor the checked hashes hold any more.
pub(super) fn invalidate_unlocked(root: &Path) -> std::io::Result<()> {
    remove_unlocked(root, INTEGRITY_FILE)?;
    invalidate_receipt_unlocked(root)
}

pub fn invalidate(root: &Path) -> Result<(), Error> {
    if !root.is_dir() {
        return Ok(());
    }
    with_receipt_lock(root, || -> Result<(), Error> {
        invalidate_unlocked(root)?;
        Ok(())
    })
}

fn open_regular_nofollow(path: &Path) -> std::io::Result<(File, fs::Metadata)> {
    let link_meta = fs::symlink_metadata(path)?;
    if !link_meta.is_file() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "expected regular file",
        ));
    }
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(rustix::fs::OFlags::NOFOLLOW.bits() as i32)
        .open(path)?;
    let meta = file.metadata()?;
    if !meta.is_file() || meta.dev() != link_meta.dev() || meta.ino() != link_meta.ino() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "file identity changed while opening",
        ));
    }
    Ok((file, meta))
}

fn stamp_from_meta(
    meta: &fs::Metadata,
    role: &str,
    expected_sha: &str,
    expected_bytes: u64,
) -> FileStamp {
    FileStamp {
        role: role.to_owned(),
        sha256: expected_sha.to_owned(),
        bytes: expected_bytes,
        dev: meta.dev(),
        ino: meta.ino(),
        size: meta.size(),
        mtime_sec: meta.mtime(),
        mtime_nsec: meta.mtime_nsec(),
        ctime_sec: meta.ctime(),
        ctime_nsec: meta.ctime_nsec(),
    }
}

pub fn live_stamp(
    path: &Path,
    role: &str,
    expected_sha: &str,
    expected_bytes: u64,
) -> Option<FileStamp> {
    let (_, meta) = open_regular_nofollow(path).ok()?;
    if meta.len() != expected_bytes {
        return None;
    }
    Some(stamp_from_meta(&meta, role, expected_sha, expected_bytes))
}

#[cfg(test)]
thread_local! {
    pub(super) static FULL_HASHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub fn verify_and_stamp(
    path: &Path,
    role: &str,
    expected_sha: &str,
    expected_bytes: u64,
) -> Result<FileStamp, Error> {
    let (mut file, before_meta) = open_regular_nofollow(path).map_err(|error| {
        if error.kind() == std::io::ErrorKind::InvalidData {
            Error::Invalid(format!("{role} artifact is not a regular file: {error}"))
        } else {
            Error::Io(error)
        }
    })?;
    if before_meta.len() != expected_bytes {
        return Err(Error::Invalid(format!("{role} artifact size mismatch")));
    }
    let before = stamp_from_meta(&before_meta, role, expected_sha, expected_bytes);
    #[cfg(test)]
    FULL_HASHES.with(|n| n.set(n.get() + 1));
    let actual_sha = sha256_reader(&mut file)?;
    if actual_sha != expected_sha {
        return Err(Error::Invalid(format!("{role} artifact sha256 mismatch")));
    }
    let after_meta = file.metadata()?;
    let after = stamp_from_meta(&after_meta, role, expected_sha, expected_bytes);
    let path_meta = fs::symlink_metadata(path)?;
    if !path_meta.is_file()
        || path_meta.dev() != after.dev
        || path_meta.ino() != after.ino
        || before != after
    {
        return Err(Error::Invalid(format!(
            "{role} artifact changed during verification"
        )));
    }
    Ok(after)
}

fn read_record<T: serde::de::DeserializeOwned>(path: &Path) -> Option<T> {
    let (file, meta) = open_regular_nofollow(path).ok()?;
    if meta.len() == 0 || meta.len() > MAX_RECEIPT_BYTES {
        return None;
    }
    let mut bytes = Vec::with_capacity(usize::try_from(meta.len()).ok()?);
    use std::io::Read;
    file.take(MAX_RECEIPT_BYTES + 1)
        .read_to_end(&mut bytes)
        .ok()?;
    if bytes.len() as u64 > MAX_RECEIPT_BYTES {
        return None;
    }
    serde_json::from_slice(&bytes).ok()
}

fn write_record(root: &Path, name: &str, value: &impl Serialize) -> Result<(), Error> {
    let mut staging = tempfile::Builder::new()
        .prefix("boot-validation-")
        .tempfile_in(root)?;
    serde_json::to_writer(&mut staging, value)?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(root.join(name))
        .map_err(|error| error.error)?;
    sync_dir(root)?;
    Ok(())
}

fn live_stamps(root: &Path, catalog: &Catalog) -> Option<(FileStamp, FileStamp)> {
    Some((
        live_stamp(
            &root.join("model.pkl"),
            "pickle",
            &catalog.pickle.sha256,
            catalog.pickle.size,
        )?,
        live_stamp(
            &root.join("runtime.tar.gz"),
            "runtime",
            &catalog.runtime.sha256,
            catalog.runtime.size,
        )?,
    ))
}

/// The files are the ones hashed before, by the same stamps as `cached_generic`.
pub(super) fn cached_integrity(root: &Path, catalog: &Catalog) -> Option<(FileStamp, FileStamp)> {
    let saved: Integrity = read_record(&root.join(INTEGRITY_FILE))?;
    let live = live_stamps(root, catalog)?;
    (saved.schema == INTEGRITY_SCHEMA && (saved.pickle, saved.runtime) == live).then_some(live)
}

pub(super) fn save_integrity(
    root: &Path,
    pickle: &FileStamp,
    runtime: &FileStamp,
) -> Result<(), Error> {
    with_receipt_lock(root, || {
        write_record(
            root,
            INTEGRITY_FILE,
            &Integrity {
                schema: INTEGRITY_SCHEMA,
                pickle: pickle.clone(),
                runtime: runtime.clone(),
            },
        )
    })
}

pub fn read_receipt(root: &Path) -> Option<Receipt> {
    let receipt: Receipt = read_record(&root.join(RECEIPT_FILE))?;
    if receipt.schema != RECEIPT_SCHEMA
        || receipt.pickle.role != "pickle"
        || receipt.runtime.role != "runtime"
    {
        return None;
    }
    Some(receipt)
}

/// Unknown device/OS identity disables reuse, preserving the source fallback.
///
/// # Errors
/// Missing or unreadable provider inputs must not issue a reusable receipt.
pub fn key(
    model: &Path,
    device: &Device,
    provider: &Provider<'_>,
) -> Result<Option<String>, Error> {
    if !matches!(device.device.as_str(), "mici" | "tici" | "tizi")
        || device.machine_id.is_empty()
        || device.os.is_empty()
    {
        return Ok(None);
    }
    let catalog = if crate::local_artifact::is_local(model) {
        crate::local_artifact::validation::identity(model)?
    } else {
        super::packaged::identity(model)?
    };
    let identity = serde_json::json!({"schema":2,"catalog":catalog,"device":device,"camera_sizes":cameras(&device.device),
        "provider":{"kind":"native-usbgpu","worker_sha256":sha256(provider.worker)?,"runner_sha256":sha256(provider.runner)?,
            "assets_manifest_sha256":provider.manifest_sha256}});
    Ok(Some(sha256_bytes(&serde_json::to_vec(&identity)?)))
}

pub fn cached_generic(model: &Path, catalog: &Catalog, key: Option<&str>) -> bool {
    let Some(key) = key else {
        return false;
    };
    if crate::local_artifact::is_local(model) {
        return false;
    }
    let Some(root) = model.parent() else {
        return false;
    };
    if root.join("rejected").exists() {
        return false;
    }
    let Some(receipt) = read_receipt(root) else {
        return false;
    };
    if receipt.key != key {
        return false;
    }
    live_stamps(root, catalog).is_some_and(|live| (receipt.pickle, receipt.runtime) == live)
}

pub fn cached(model: &Path, key: Option<&str>) -> bool {
    let Some(key) = key else {
        return false;
    };
    if crate::local_artifact::is_local(model) {
        return crate::local_artifact::validation::cached(model, key);
    }
    let Some(root) = model.parent() else {
        return false;
    };
    if root.join("rejected").exists() {
        return false;
    }
    // Generic downloaded catalogs require a schema-3 receipt with matching file stamps.
    if let Ok(bytes) = fs::read(root.join("installed.json")) {
        if let Ok(value) = serde_json::from_slice::<serde_json::Value>(&bytes) {
            if let (Some(digest), Some(url)) = (
                value["pickle"]["sha256"].as_str(),
                value["catalog_url"].as_str(),
            ) {
                if let Ok(catalog) = Catalog::parse(&bytes, digest, url) {
                    if catalog.generic {
                        return cached_generic(model, &catalog, Some(key));
                    }
                }
            }
        }
    }
    // Packaged native-only installs (without generic installed.json) retain v1 key receipt.
    let Ok(bytes) = fs::read(root.join(RECEIPT_FILE)) else {
        return false;
    };
    serde_json::from_slice::<serde_json::Value>(&bytes)
        .is_ok_and(|value| value == serde_json::json!({"key":key}))
}

fn failure_recorded_since(root: &Path, earliest: f64) -> bool {
    let Ok(bytes) = fs::read(root.join("last_failure.json")) else {
        return false;
    };
    serde_json::from_slice::<serde_json::Value>(&bytes)
        .ok()
        .and_then(|v| v["time"].as_f64())
        .is_some_and(|t| t >= earliest)
}

pub fn save_generic(
    model: &Path,
    catalog: &Catalog,
    key: Option<&str>,
    pickle: &FileStamp,
    runtime: &FileStamp,
    attempt_started: f64,
) -> Result<(), Error> {
    let Some(key) = key else {
        return Ok(());
    };
    let root = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    with_receipt_lock(root, || -> Result<(), Error> {
        if root.join("rejected").exists() || failure_recorded_since(root, attempt_started) {
            return Ok(());
        }
        let Some((live_pickle, live_runtime)) = live_stamps(root, catalog) else {
            return Ok(());
        };
        if &live_pickle != pickle || &live_runtime != runtime {
            return Ok(());
        }
        let receipt = Receipt {
            schema: RECEIPT_SCHEMA,
            key: key.to_owned(),
            pickle: live_pickle,
            runtime: live_runtime,
        };
        write_record(root, RECEIPT_FILE, &receipt)
    })
}

pub fn save(model: &Path, key: Option<&str>) -> Result<(), Error> {
    let Some(key) = key else {
        return Ok(());
    };
    if crate::local_artifact::is_local(model) {
        return Ok(crate::local_artifact::validation::save(model, key)?);
    }
    let root = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    with_receipt_lock(root, || -> Result<(), Error> {
        if root.join("rejected").exists() {
            return Ok(());
        }
        write_record(root, RECEIPT_FILE, &serde_json::json!({"key":key}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model_delivery::{failure, sha256_bytes, Sha256Hasher};
    use serde_json::json;
    use std::os::unix::fs::symlink;
    use std::path::PathBuf;

    fn sample_catalog(root: &Path, pickle_data: &[u8], runtime_data: &[u8]) -> (PathBuf, Catalog) {
        let p_sha = sha256_bytes(pickle_data);
        let r_sha = sha256_bytes(runtime_data);
        let r_dir = format!("runtime-{}", &r_sha[..16]);
        fs::create_dir_all(root.join(&r_dir)).unwrap();
        let model = root.join("model.pkl");
        fs::write(&model, pickle_data).unwrap();
        fs::write(root.join("runtime.tar.gz"), runtime_data).unwrap();
        let value = json!({
            "catalog_url": "https://models.example/m/precompiled.json",
            "format": "comma-generic-onnx",
            "protocol": 1,
            "model_sha256": p_sha,
            "gpu_arch": "gfx1200",
            "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": pickle_data.len(), "sha256": p_sha},
            "runtime": {"url": "runtime.tar.gz", "size": runtime_data.len(), "sha256": r_sha},
            "runtime_directory": r_dir,
        });
        let bytes = serde_json::to_vec(&value).unwrap();
        fs::write(root.join("installed.json"), &bytes).unwrap();
        let catalog = Catalog::parse(&bytes, &p_sha, "https://models.example/m/precompiled.json")
            .unwrap();
        (model, catalog)
    }

    fn sample_device() -> Device {
        Device {
            device: "tizi".into(),
            machine_id: "0123456789abcdef".into(),
            os: "19.8-carrot-bt1".into(),
            kernel: "5.10.0".into(),
            machine: "aarch64".into(),
        }
    }

    #[test]
    fn ring_sha256_checksum_parity_and_multichunk_order() {
        assert_eq!(
            sha256_bytes(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_bytes(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        let mut h1 = Sha256Hasher::new();
        h1.update(b"part1-");
        h1.update(b"part2-");
        h1.update(&vec![0xAB; 65537]);
        let mut combined = b"part1-part2-".to_vec();
        combined.extend(vec![0xAB; 65537]);
        assert_eq!(h1.finish_hex(), sha256_bytes(&combined));
    }

    #[test]
    fn schema3_receipt_detects_v1_corrupt_symlink_same_len_mtime_restore_rename_binary_change_and_races() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("model");
        fs::create_dir_all(&root).unwrap();
        let worker = dir.path().join("worker");
        let runner = dir.path().join("runner");
        fs::write(&worker, b"worker-v1").unwrap();
        fs::write(&runner, b"runner-v1").unwrap();

        let (model, catalog) = sample_catalog(&root, b"pickle-payload-01", b"runtime-payload-01");
        let dev = sample_device();
        let provider = Provider {
            worker: &worker,
            runner: &runner,
            manifest_sha256: &"a".repeat(64),
        };
        let k1 = key(&model, &dev, &provider).unwrap().unwrap();

        // 1. Legacy v1 {"key":...} is a cache miss for generic catalogs.
        fs::write(root.join(RECEIPT_FILE), serde_json::to_vec(&json!({"key": k1})).unwrap())
            .unwrap();
        assert!(!cached_generic(&model, &catalog, Some(&k1)));
        assert!(!cached(&model, Some(&k1)));

        // 2. Partial/corrupt JSON, unknown schema, oversized, symlink receipt are all cache misses.
        for bad in [
            b"{partial".as_slice(),
            br#"{"schema":99,"key":"x"}"#,
            &vec![b' '; (MAX_RECEIPT_BYTES as usize) + 10],
        ] {
            fs::write(root.join(RECEIPT_FILE), bad).unwrap();
            assert!(!cached_generic(&model, &catalog, Some(&k1)));
        }
        let target_file = dir.path().join("other.json");
        fs::write(&target_file, b"{}").unwrap();
        fs::remove_file(root.join(RECEIPT_FILE)).unwrap();
        symlink(&target_file, root.join(RECEIPT_FILE)).unwrap();
        assert!(!cached_generic(&model, &catalog, Some(&k1)));
        fs::remove_file(root.join(RECEIPT_FILE)).unwrap();

        // 3. Valid verify_and_stamp + save_generic produces a schema-3 cache hit.
        let p_stamp =
            verify_and_stamp(&model, "pickle", &catalog.pickle.sha256, catalog.pickle.size)
                .unwrap();
        let r_stamp = verify_and_stamp(
            &root.join("runtime.tar.gz"),
            "runtime",
            &catalog.runtime.sha256,
            catalog.runtime.size,
        )
        .unwrap();
        save_generic(&model, &catalog, Some(&k1), &p_stamp, &r_stamp, 100.0).unwrap();
        assert!(cached_generic(&model, &catalog, Some(&k1)));
        assert!(cached(&model, Some(&k1)));
        let parsed = read_receipt(&root).unwrap();
        assert_eq!(parsed.schema, RECEIPT_SCHEMA);

        // 4. Provider binary change changes key -> cache miss.
        fs::write(&worker, b"worker-v2").unwrap();
        let k2 = key(&model, &dev, &provider).unwrap().unwrap();
        assert_ne!(k1, k2);
        assert!(!cached_generic(&model, &catalog, Some(&k2)));
        fs::write(&worker, b"worker-v1").unwrap();
        assert!(cached_generic(&model, &catalog, Some(&k1)));

        // 5. Same-length overwrite with mtime restored changes ctime -> cache miss!
        let orig_mtime = fs::metadata(&model).unwrap().modified().unwrap();
        std::thread::sleep(std::time::Duration::from_millis(10));
        let mut f = OpenOptions::new().write(true).open(&model).unwrap();
        f.write_all(b"pickle-payload-99").unwrap();
        f.set_times(fs::FileTimes::new().set_modified(orig_mtime))
            .unwrap();
        drop(f);
        assert!(!cached_generic(&model, &catalog, Some(&k1)));
        // verify_and_stamp also catches the checksum mismatch!
        assert!(
            verify_and_stamp(&model, "pickle", &catalog.pickle.sha256, catalog.pickle.size)
                .is_err()
        );

        // Restore valid pickle & receipt.
        fs::write(&model, b"pickle-payload-01").unwrap();
        let p_stamp2 =
            verify_and_stamp(&model, "pickle", &catalog.pickle.sha256, catalog.pickle.size)
                .unwrap();
        save_generic(&model, &catalog, Some(&k1), &p_stamp2, &r_stamp, 100.0).unwrap();
        assert!(cached_generic(&model, &catalog, Some(&k1)));

        // 6. Rename-replace of runtime.tar.gz changes inode -> cache miss!
        let tmp_rt = root.join("runtime.tar.gz.new");
        fs::write(&tmp_rt, b"runtime-payload-01").unwrap();
        fs::rename(&tmp_rt, root.join("runtime.tar.gz")).unwrap();
        assert!(!cached_generic(&model, &catalog, Some(&k1)));

        // 7. Race: saving stale stamps after file replacement must NOT publish a receipt.
        invalidate(&root).unwrap();
        assert!(!root.join(RECEIPT_FILE).exists());
        save_generic(&model, &catalog, Some(&k1), &p_stamp2, &r_stamp, 100.0).unwrap();
        assert!(
            !root.join(RECEIPT_FILE).exists(),
            "stale runtime stamp must not publish receipt"
        );

        // 8. Symlink artifact is rejected by both cached_generic and verify_and_stamp.
        let real_pkl = dir.path().join("real.pkl");
        fs::write(&real_pkl, b"pickle-payload-01").unwrap();
        fs::remove_file(&model).unwrap();
        symlink(&real_pkl, &model).unwrap();
        assert!(!cached_generic(&model, &catalog, Some(&k1)));
        assert!(
            verify_and_stamp(&model, "pickle", &catalog.pickle.sha256, catalog.pickle.size)
                .is_err()
        );
        fs::remove_file(&model).unwrap();
        fs::write(&model, b"pickle-payload-01").unwrap();

        // 9. Failure record invalidates receipt and prevents stale receipt publication.
        let p_stamp3 =
            verify_and_stamp(&model, "pickle", &catalog.pickle.sha256, catalog.pickle.size)
                .unwrap();
        let r_stamp3 = verify_and_stamp(
            &root.join("runtime.tar.gz"),
            "runtime",
            &catalog.runtime.sha256,
            catalog.runtime.size,
        )
        .unwrap();
        save_generic(&model, &catalog, Some(&k1), &p_stamp3, &r_stamp3, 100.0).unwrap();
        assert!(root.join(RECEIPT_FILE).exists());
        let _ = failure::record_with_worker(
            &model,
            "simulated failure",
            failure::Kind::Detail,
            "boot_validation",
            200.0,
            None,
        )
        .unwrap();
        assert!(!root.join(RECEIPT_FILE).exists());
        // Attempting to publish receipt from earlier attempt_started=150.0 (< 200.0) must be ignored.
        save_generic(&model, &catalog, Some(&k1), &p_stamp3, &r_stamp3, 150.0).unwrap();
        assert!(!root.join(RECEIPT_FILE).exists());
    }
}
