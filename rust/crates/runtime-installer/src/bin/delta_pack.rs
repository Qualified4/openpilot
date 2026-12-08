//! Release tool:
//! `openpilot-runtime-delta-pack [--store-generation N] [--store-sizes FILE] ARTIFACTS OUT`
//! writes the per-file assets, `runtime-delta.json` and `delta-assets.txt` (store tag, asset).
//! `--delta-bytes OLD_MANIFEST INDEX` prints what a device holding the old
//! package downloads.
//! `--verify-store-sizes INDEX STORE_SIZES` is the publish gate: it lists every
//! blob of INDEX that is missing from the store listing or has another size,
//! and exits non-zero if there is one.
//!
//! `--store-sizes` takes the store's current assets, one
//! `<blob-<sha256>.gz | sha256> <size>` per line (spaces or a tab; blank lines
//! and `#` comments skipped). A blob already in the store keeps the store's
//! size in the index, because the store's bytes may come from another gzip
//! encoder and the installer only accepts a download of exactly
//! `packed_bytes`. Its local blob is removed and it is listed in
//! `delta-store-reused.txt` (`<tag>\t<asset>\t<size>`); `delta-assets.txt`
//! still lists every blob.
//!
//! This lives in the binary, not in `pack`, so the library linked into
//! `openpilot-runtime-install` stays byte-identical.
use openpilot_runtime_installer::{pack, Result};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

const INDEX_ASSET: &str = "runtime-delta.json";
const REUSED_ASSETS: &str = "delta-store-reused.txt";
const USAGE: &str = "usage: openpilot-runtime-delta-pack [--store-generation N] [--store-sizes FILE] ARTIFACTS OUT \
                     | --delta-bytes OLD_MANIFEST INDEX | --verify-store-sizes INDEX STORE_SIZES";

fn main() {
    let args: Vec<PathBuf> = std::env::args_os().skip(1).map(Into::into).collect();
    let result = match args.as_slice() {
        [flag, old, index] if flag.as_os_str() == "--delta-bytes" => pack::delta_bytes(old, index)
            .map(|(files, bytes)| println!("delta_files={files} delta_bytes={bytes}")),
        [flag, index, sizes] if flag.as_os_str() == "--verify-store-sizes" => {
            verify_cli(index, sizes)
        }
        _ => pack_cli(&args),
    };
    if let Err(error) = result {
        eprintln!("runtime delta pack: {error}");
        std::process::exit(1);
    }
}

fn usage() -> ! {
    eprintln!("{USAGE}");
    std::process::exit(2);
}

fn pack_cli(args: &[PathBuf]) -> Result<()> {
    let mut store = pack::BlobStore::CURRENT;
    let mut store_sizes = None;
    let mut generation_set = false;
    let mut rest = args;
    loop {
        match rest {
            [flag, value, tail @ ..]
                if flag.as_os_str() == "--store-generation" && !generation_set =>
            {
                let Some(generation) = value.to_str().and_then(|g| g.parse().ok()) else {
                    eprintln!("runtime delta pack: store generation must be a number");
                    std::process::exit(2);
                };
                store.generation = generation;
                generation_set = true;
                rest = tail;
            }
            [flag, value, tail @ ..]
                if flag.as_os_str() == "--store-sizes" && store_sizes.is_none() =>
            {
                store_sizes = Some(read_store_sizes(value)?);
                rest = tail;
            }
            [artifacts, out] if !artifacts.to_string_lossy().starts_with("--") => {
                let report = pack::run(artifacts, out, store)?;
                let (reused, packed_bytes) = match &store_sizes {
                    Some(sizes) => keep_store_sizes(out, store, sizes)?,
                    None => (0, report.packed_bytes),
                };
                println!(
                    "files={} blobs={} packed_bytes={packed_bytes} store_generation={} fullest_shard={}{}",
                    report.files,
                    report.blobs,
                    store.generation,
                    report.fullest_shard,
                    match store_sizes {
                        Some(_) => format!(" reused_blobs={reused}"),
                        None => String::new(),
                    }
                );
                return Ok(());
            }
            _ => usage(),
        }
    }
}

fn verify_cli(index: &Path, sizes: &Path) -> Result<()> {
    let (checked, mismatches) = verify_store_sizes(index, &read_store_sizes(sizes)?)?;
    for m in &mismatches {
        match m.store {
            Some(store) => println!(
                "size_mismatch\t{}\tindex={}\tstore={store}",
                m.asset, m.index
            ),
            None => println!("missing\t{}\tindex={}\tstore=-", m.asset, m.index),
        }
    }
    println!("checked={checked} mismatches={}", mismatches.len());
    if !mismatches.is_empty() {
        eprintln!("runtime delta pack: index and store sizes differ; do not publish");
        std::process::exit(1);
    }
    Ok(())
}

fn invalid(message: String) -> openpilot_runtime_installer::Error {
    openpilot_runtime_installer::Error::Invalid(message)
}

/// Packed size of each blob already in the store, by SHA-256.
type StoreSizes = BTreeMap<String, u64>;

fn read_store_sizes(path: &Path) -> Result<StoreSizes> {
    let text = fs::read_to_string(path)?;
    let mut sizes = StoreSizes::new();
    for (number, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let bad = |why: &str| invalid(format!("{}:{}: {why}: {line}", path.display(), number + 1));
        let mut fields = line.split_whitespace();
        let (Some(name), Some(size), None) = (fields.next(), fields.next(), fields.next()) else {
            return Err(bad("expected `<blob> <size>`"));
        };
        let sha = name
            .strip_prefix("blob-")
            .and_then(|n| n.strip_suffix(".gz"))
            .unwrap_or(name);
        if sha.len() != 64 || !sha.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
            return Err(bad("not blob-<sha256>.gz or a lowercase SHA-256"));
        }
        let Some(size) = size.parse::<u64>().ok().filter(|s| *s > 0) else {
            return Err(bad("size is not a positive integer"));
        };
        if sizes.insert(sha.to_owned(), size).is_some() {
            return Err(bad("blob listed twice"));
        }
    }
    Ok(sizes)
}

/// `runtime-delta.json` as `pack::run` writes it; unknown fields are refused
/// so a format change cannot be dropped silently when it is rewritten.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Index {
    schema: u32,
    source_commit: String,
    manifest_sha256: String,
    archive_sha256: String,
    store: pack::BlobStore,
    blobs: Vec<Blob>,
}
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Blob {
    sha256: String,
    bytes: u64,
    packed_bytes: u64,
}
impl Blob {
    fn asset(&self) -> String {
        format!("blob-{}.gz", self.sha256)
    }
}

/// Rewrites `out/runtime-delta.json` so blobs in `sizes` carry the store's
/// size, removes their local files and lists them in `delta-store-reused.txt`.
/// Returns the reused count and the index's new packed total.
fn keep_store_sizes(
    out: &Path,
    store: pack::BlobStore,
    sizes: &StoreSizes,
) -> Result<(usize, u64)> {
    let path = out.join(INDEX_ASSET);
    let mut index: Index = serde_json::from_slice(&fs::read(&path)?)?;
    if index.store != store {
        return Err(invalid(
            "index store differs from the requested store".into(),
        ));
    }
    let mut reused = fs::File::create(out.join(REUSED_ASSETS))?;
    let mut count = 0;
    for blob in &mut index.blobs {
        let Some(&size) = sizes.get(&blob.sha256) else {
            continue;
        };
        blob.packed_bytes = size;
        fs::remove_file(out.join(blob.asset()))?;
        writeln!(
            reused,
            "{}\t{}\t{size}",
            store.tag(&blob.sha256),
            blob.asset()
        )?;
        count += 1;
    }
    reused.sync_all()?;
    let mut text = serde_json::to_vec_pretty(&index)?;
    text.push(b'\n');
    let temporary = tempfile::NamedTempFile::new_in(out)?;
    fs::write(temporary.path(), text)?;
    temporary.persist(&path).map_err(|e| e.error)?;
    Ok((count, index.blobs.iter().map(|b| b.packed_bytes).sum()))
}

/// An index blob whose store size is absent (`store: None`) or different.
#[derive(Debug, PartialEq, Eq)]
struct SizeMismatch {
    asset: String,
    index: u64,
    store: Option<u64>,
}

/// Every blob of `index` (`runtime-delta.json` or a legacy indexed
/// descriptor) checked against the store listing.
fn verify_store_sizes(index: &Path, sizes: &StoreSizes) -> Result<(usize, Vec<SizeMismatch>)> {
    #[derive(Deserialize)]
    struct Blobs {
        blobs: Vec<Blob>,
    }
    let index: Blobs = serde_json::from_slice(&fs::read(index)?)?;
    let mismatches = index
        .blobs
        .iter()
        .filter_map(|blob| {
            let store = sizes.get(&blob.sha256).copied();
            (store != Some(blob.packed_bytes)).then(|| SizeMismatch {
                asset: blob.asset(),
                index: blob.packed_bytes,
                store,
            })
        })
        .collect();
    Ok((index.blobs.len(), mismatches))
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};
    use sha2::{Digest, Sha256};

    fn sha(data: &[u8]) -> String {
        format!("{:x}", Sha256::digest(data))
    }

    /// A sealed package like the release recipe's: archive, manifest, descriptor.
    fn sealed(files: &[(String, Vec<u8>)]) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        let commit = "a".repeat(40);
        let manifest = serde_json::to_vec_pretty(&serde_json::json!({
            "schema": 1,
            "source_commit": commit,
            "agnos_version": "19.8-carrot-bt1",
            "files": files.iter().map(|(path, data)| serde_json::json!({
                "path": path, "sha256": sha(data), "executable": true,
            })).collect::<Vec<_>>(),
        }))
        .unwrap();
        let name = format!("openpilot-rust-{commit}-aarch64.tar.gz");
        let archive = dir.path().join(&name);
        let mut builder = tar::Builder::new(GzEncoder::new(
            fs::File::create(&archive).unwrap(),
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
        for (path, data) in files {
            append(path, data, 0o755);
            unpacked += data.len() as u64;
        }
        append("rust/runtime-manifest.json", &manifest, 0o644);
        builder.into_inner().unwrap().finish().unwrap();
        fs::write(dir.path().join("runtime-manifest.json"), &manifest).unwrap();
        let descriptor = serde_json::json!({
            "schema": 1,
            "source_commit": commit,
            "architecture": "aarch64",
            "agnos_version": "19.8-carrot-bt1",
            "manifest_sha256": sha(&manifest),
            "archive": {
                "name": name,
                "sha256": sha(&fs::read(&archive).unwrap()),
                "bytes": fs::metadata(&archive).unwrap().len(),
                "unpacked_bytes": unpacked,
            },
        });
        fs::write(
            dir.path().join("runtime-release.json"),
            serde_json::to_vec(&descriptor).unwrap(),
        )
        .unwrap();
        dir
    }

    /// What a manifest must hold (binaries and GPU assets), as small fake ELFs.
    fn files() -> Vec<(String, Vec<u8>)> {
        [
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
            "usbgpu-assets/model.bin",
        ]
        .iter()
        .map(|name| {
            let mut elf = b"\x7fELF\x02\x01\x01".to_vec();
            elf.extend(name.repeat(50).into_bytes());
            (format!("rust/bin/{name}"), elf)
        })
        .collect()
    }

    fn packed(out: &Path) -> BTreeMap<String, u64> {
        index(out)
            .blobs
            .into_iter()
            .map(|blob| (blob.sha256, blob.packed_bytes))
            .collect()
    }

    fn index(out: &Path) -> Index {
        serde_json::from_slice(&fs::read(out.join(INDEX_ASSET)).unwrap()).unwrap()
    }

    fn write(dir: &Path, name: &str, text: &str) -> PathBuf {
        let path = dir.join(name);
        fs::write(&path, text).unwrap();
        path
    }

    #[test]
    fn stored_blobs_keep_the_store_size_and_new_blobs_the_packed_size() {
        let files = files();
        let a = sha(&files[0].1);
        let package = sealed(&files);
        let plain = tempfile::tempdir().unwrap();
        pack::run(package.path(), plain.path(), pack::BlobStore::CURRENT).unwrap();
        let packed = packed(plain.path());

        let out = tempfile::tempdir().unwrap();
        let store = pack::BlobStore::CURRENT;
        pack::run(package.path(), out.path(), store).unwrap();
        // The store holds `a` as another encoder packed it: 7 bytes larger.
        let sizes = StoreSizes::from([(a.clone(), packed[&a] + 7)]);
        let (reused, total) = keep_store_sizes(out.path(), store, &sizes).unwrap();
        assert_eq!((reused, total), (1, packed.values().sum::<u64>() + 7));

        let rewritten = index(out.path());
        let by_sha: BTreeMap<_, _> = rewritten
            .blobs
            .iter()
            .map(|blob| (blob.sha256.clone(), blob.packed_bytes))
            .collect();
        assert_eq!(by_sha[&a], packed[&a] + 7);
        assert!(!out.path().join(format!("blob-{a}.gz")).exists());
        for (path, data) in &files[1..] {
            let b = sha(data);
            assert_eq!(by_sha[&b], packed[&b], "{path} keeps its packed size");
            let new_blob = out.path().join(format!("blob-{b}.gz"));
            assert_eq!(fs::metadata(&new_blob).unwrap().len(), packed[&b]);
        }
        assert_eq!(
            fs::read_to_string(out.path().join(REUSED_ASSETS)).unwrap(),
            format!("{}\tblob-{a}.gz\t{}\n", store.tag(&a), packed[&a] + 7)
        );
        // delta-assets.txt keeps naming every blob of the index.
        assert_eq!(
            fs::read(out.path().join("delta-assets.txt")).unwrap(),
            fs::read(plain.path().join("delta-assets.txt")).unwrap()
        );
        // Everything but the packed size matches the plain index.
        let plain_index = index(plain.path());
        assert_eq!(
            (
                &rewritten.source_commit,
                &rewritten.manifest_sha256,
                &rewritten.archive_sha256
            ),
            (
                &plain_index.source_commit,
                &plain_index.manifest_sha256,
                &plain_index.archive_sha256
            )
        );

        // After the new blobs are uploaded the rewritten index passes the
        // gate; the listing mixes both name forms and separators.
        let mut listing = String::from("# store after upload\n");
        for (n, (sha, size)) in by_sha.iter().enumerate() {
            listing += &if n % 2 == 0 {
                format!("blob-{sha}.gz\t{size}\n")
            } else {
                format!("{sha} {size}\n")
            };
        }
        let listing = write(out.path(), "store.txt", &listing);
        let (checked, mismatches) = verify_store_sizes(
            &out.path().join(INDEX_ASSET),
            &read_store_sizes(&listing).unwrap(),
        )
        .unwrap();
        assert_eq!((checked, mismatches), (files.len(), vec![]));
    }

    #[test]
    fn gate_reports_missing_blobs_and_one_byte_differences() {
        let files = files();
        let (a, b) = (sha(&files[0].1), sha(&files[1].1));
        let package = sealed(&files);
        let out = tempfile::tempdir().unwrap();
        pack::run(package.path(), out.path(), pack::BlobStore::CURRENT).unwrap();
        let packed = packed(out.path());
        let index_path = out.path().join(INDEX_ASSET);
        assert_eq!(
            verify_store_sizes(&index_path, &packed).unwrap(),
            (files.len(), vec![])
        );

        // `a` is one byte larger in the store and `b` is not there.
        let mut sizes = packed.clone();
        *sizes.get_mut(&a).unwrap() += 1;
        sizes.remove(&b);
        // Store blobs outside the index do not matter.
        sizes.insert("f".repeat(64), 9);
        let (checked, mut mismatches) = verify_store_sizes(&index_path, &sizes).unwrap();
        mismatches.sort_by(|x, y| x.asset.cmp(&y.asset));
        let mut want = vec![
            SizeMismatch {
                asset: format!("blob-{a}.gz"),
                index: packed[&a],
                store: Some(packed[&a] + 1),
            },
            SizeMismatch {
                asset: format!("blob-{b}.gz"),
                index: packed[&b],
                store: None,
            },
        ];
        want.sort_by(|x, y| x.asset.cmp(&y.asset));
        assert_eq!((checked, mismatches), (files.len(), want));
    }

    #[test]
    fn gate_reads_a_legacy_indexed_descriptor() {
        let dir = tempfile::tempdir().unwrap();
        let blob = "c".repeat(64);
        let descriptor = serde_json::json!({
            "schema": 1, "source_commit": "a".repeat(40),
            "blobs": [{"sha256": blob, "bytes": 10, "packed_bytes": 30}],
        });
        let path = write(dir.path(), "runtime-release.json", &descriptor.to_string());
        let sizes = StoreSizes::from([(blob.clone(), 30)]);
        assert_eq!(verify_store_sizes(&path, &sizes).unwrap(), (1, vec![]));
        let sizes = StoreSizes::from([(blob, 29)]);
        assert_eq!(verify_store_sizes(&path, &sizes).unwrap().1.len(), 1);
    }

    #[test]
    fn store_listing_accepts_both_names_and_refuses_bad_lines() {
        let dir = tempfile::tempdir().unwrap();
        let a = "0".repeat(64);
        let b = "1".repeat(64);
        let good = write(
            dir.path(),
            "good.txt",
            &format!("\n# comment\nblob-{a}.gz 100\n  {b}\t200  \n"),
        );
        assert_eq!(
            read_store_sizes(&good).unwrap(),
            StoreSizes::from([(a.clone(), 100), (b.clone(), 200)])
        );
        for (text, why) in [
            (format!("blob-{a}.gz 1\n{a} 1\n"), "listed twice"),
            (format!("blob-{a}.gz\n"), "expected"),
            (format!("blob-{a}.gz 1 extra\n"), "expected"),
            (format!("blob-{a}.gz 0\n"), "positive integer"),
            (format!("blob-{a}.gz -1\n"), "positive integer"),
            (format!("blob-{a}.gz 12k\n"), "positive integer"),
            (format!("blob-{a} 1\n"), "lowercase SHA-256"),
            (format!("{} 1\n", "A".repeat(64)), "lowercase SHA-256"),
            (format!("{} 1\n", "0".repeat(63)), "lowercase SHA-256"),
        ] {
            let path = write(dir.path(), "bad.txt", &text);
            let error = read_store_sizes(&path).unwrap_err().to_string();
            assert!(error.contains(why), "{text:?}: {error}");
        }
    }

    #[test]
    fn rewrite_refuses_another_store_generation() {
        let files = files();
        let package = sealed(&files);
        let out = tempfile::tempdir().unwrap();
        pack::run(package.path(), out.path(), pack::BlobStore::CURRENT).unwrap();
        let other = pack::BlobStore {
            generation: pack::BlobStore::CURRENT.generation + 1,
            ..pack::BlobStore::CURRENT
        };
        let sizes = StoreSizes::from([(sha(&files[0].1), 5)]);
        assert!(keep_store_sizes(out.path(), other, &sizes).is_err());
        assert!(out
            .path()
            .join(format!("blob-{}.gz", sha(&files[0].1)))
            .exists());
    }
}
