//! Release side of delta installs: split a sealed package into per-file
//! `blob-<sha256>.gz` assets for the shared store and write their index,
//! `runtime-delta.json`. The archive path preserves existing releases.
//! The sparse path seals a target manifest without a full archive.
//!
//! `delta-assets.txt` lists `<store release tag>\t<asset>` per blob; the
//! upload script takes the tag from here and never computes shards itself.
pub use crate::identity::BlobStore;
use crate::{
    delta::{INDEX_ASSET, MANIFEST_ASSET},
    identity::{self, Blob, DeltaIndex, Descriptor, Manifest, RELEASE_ASSET_LIMIT},
    invalid, Result,
};
use flate2::{read::MultiGzDecoder, write::GzEncoder, Compression};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::{Read, Write},
    path::Path,
};

#[derive(Debug, Default)]
pub struct Report {
    pub files: usize,
    pub blobs: usize,
    pub packed_bytes: u64,
    /// Most blobs one store shard receives from this package.
    pub fullest_shard: usize,
}

/// Blob count per store release tag. A single package must fit every shard
/// on its own; the upload script adds what the store already holds.
pub fn shard_counts(store: BlobStore, shas: &[&str]) -> Result<BTreeMap<String, usize>> {
    let mut counts = BTreeMap::new();
    for sha in shas {
        *counts.entry(store.tag(sha)).or_insert(0) += 1;
    }
    if let Some((tag, count)) = counts.iter().find(|(_, n)| **n > RELEASE_ASSET_LIMIT) {
        return Err(invalid(format!(
            "{tag} would hold {count} blobs, over the {RELEASE_ASSET_LIMIT}-asset release limit; use more shard digits"
        )));
    }
    Ok(counts)
}

struct Hashing<W> {
    inner: W,
    digest: Sha256,
    bytes: u64,
}
impl<W: Write> Write for Hashing<W> {
    fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
        let n = self.inner.write(data)?;
        self.digest.update(&data[..n]);
        self.bytes += n as u64;
        Ok(n)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}

fn compress(
    input: &mut impl Read,
    out: &Path,
    level: Compression,
) -> Result<(tempfile::NamedTempFile, Blob)> {
    let temporary = tempfile::NamedTempFile::new_in(out)?;
    let blob = {
        let mut writer = Hashing {
            inner: GzEncoder::new(temporary.as_file(), level),
            digest: Sha256::new(),
            bytes: 0,
        };
        std::io::copy(input, &mut writer)?;
        writer.inner.finish()?.sync_all()?;
        Blob {
            sha256: format!("{:x}", writer.digest.finalize()),
            bytes: writer.bytes,
            packed_bytes: temporary.as_file().metadata()?.len(),
        }
    };
    Ok((temporary, blob))
}

/// Reads `artifacts/{runtime-release.json, runtime-manifest.json, <archive>}`
/// and writes the blobs, `runtime-delta.json` and `delta-assets.txt` into `out`.
pub fn run(artifacts: &Path, out: &Path, store: BlobStore) -> Result<Report> {
    store.validate()?;
    let descriptor: Descriptor = identity::read_json(&artifacts.join("runtime-release.json"))?;
    if !descriptor.blobs.is_empty() {
        return Err(invalid(
            "descriptor is not the sealed one (already indexed)",
        ));
    }
    descriptor.validate(&descriptor.source_commit)?;
    let manifest_path = artifacts.join(MANIFEST_ASSET);
    if identity::digest(&manifest_path)? != descriptor.manifest_sha256 {
        return Err(invalid("manifest differs from descriptor"));
    }
    let manifest: Manifest = identity::read_json(&manifest_path)?;
    manifest.validate(&descriptor.source_commit)?;
    let archive = artifacts.join(&descriptor.archive.name);
    if fs::metadata(&archive)?.len() != descriptor.archive.bytes
        || identity::digest(&archive)? != descriptor.archive.sha256
    {
        return Err(invalid("archive differs from descriptor"));
    }
    fs::create_dir_all(out)?;
    let wanted: BTreeSet<&str> = manifest.files.iter().map(|f| f.sha256.as_str()).collect();
    let mut blobs: BTreeMap<String, Blob> = BTreeMap::new();
    let mut report = Report::default();
    let mut tar = tar::Archive::new(MultiGzDecoder::new(File::open(&archive)?));
    for entry in tar.entries()? {
        let mut entry = entry?;
        let path = entry.path()?.into_owned();
        if !entry.header().entry_type().is_file() || path == Path::new("rust/runtime-manifest.json")
        {
            continue;
        }
        report.files += 1;
        let (temporary, blob) = compress(&mut entry, out, Compression::default())?;
        let sha256 = blob.sha256.clone();
        if !wanted.contains(sha256.as_str()) {
            return Err(invalid(format!(
                "archive member absent from manifest: {}",
                path.display()
            )));
        }
        if blobs.contains_key(&sha256) {
            continue;
        }
        temporary
            .persist(out.join(blob.asset()))
            .map_err(|e| e.error)?;
        report.packed_bytes += blob.packed_bytes;
        blobs.insert(sha256, blob);
    }
    if wanted.iter().any(|sha| !blobs.contains_key(*sha)) {
        return Err(invalid("manifest file absent from archive"));
    }
    write_index(out, store, descriptor, blobs, report)
}

/// Seal a sparse runtime directory against a verified shared-store base.
/// The caller writes the target manifest and supplies files absent from the
/// store. Never infer unpacked lengths from a gzip trailer or from paths.
pub fn from_dir(
    artifacts: &Path,
    out: &Path,
    root: &Path,
    base: &Path,
    store: BlobStore,
    sizes: &BTreeMap<String, u64>,
) -> Result<Report> {
    store.validate()?;
    let mut descriptor: Descriptor = identity::read_json(&base.join("runtime-release.json"))?;
    descriptor.validate(&descriptor.source_commit)?;
    let prior: DeltaIndex = identity::read_json(&base.join(INDEX_ASSET))?;
    prior.validate(&descriptor)?;
    if prior.store != store || !descriptor.blobs.is_empty() {
        return Err(invalid("base is not from the requested shared store"));
    }
    let old_path = base.join(MANIFEST_ASSET);
    if identity::digest(&old_path)? != descriptor.manifest_sha256 {
        return Err(invalid("base manifest differs from descriptor"));
    }
    let old: Manifest = identity::read_json(&old_path)?;
    old.validate(&descriptor.source_commit)?;
    let cached: BTreeMap<_, _> = prior
        .blobs
        .into_iter()
        .map(|b| (b.sha256.clone(), b))
        .collect();
    let old_len = unpacked_size(&old_path, &old, &cached)?;
    if descriptor.archive.unpacked_bytes != old_len {
        return Err(invalid("base index size differs from sealed package"));
    }

    let path = artifacts.join(MANIFEST_ASSET);
    let manifest: Manifest = identity::read_json(&path)?;
    manifest.validate(&manifest.source_commit)?;
    fs::create_dir_all(out)?;
    let mut blobs = BTreeMap::new();
    let mut missing = BTreeMap::new();
    for entry in &manifest.files {
        let sha = &entry.sha256;
        if let Some(&packed_bytes) = sizes.get(sha) {
            let bytes = if let Some(blob) = cached.get(sha) {
                if blob.packed_bytes != packed_bytes {
                    return Err(invalid(format!("store size changed for {sha}")));
                }
                blob.bytes
            } else {
                let input = root.join(&entry.path);
                if identity::digest(&input)? != *sha {
                    return Err(invalid(format!(
                        "input differs from manifest: {}",
                        input.display()
                    )));
                }
                fs::metadata(input)?.len()
            };
            blobs.insert(
                sha.clone(),
                Blob {
                    sha256: sha.clone(),
                    bytes,
                    packed_bytes,
                },
            );
        } else {
            let input = root.join(&entry.path);
            if input.is_file() {
                missing.insert(sha, input);
            }
        }
    }
    // Bounded parallelism and one encoder per distinct content hash.
    let jobs: Vec<_> = missing.into_iter().collect();
    for chunk in jobs.chunks(4) {
        std::thread::scope(|scope| -> Result<()> {
            let handles: Vec<_> = chunk
                .iter()
                .map(|(sha, input)| {
                    scope.spawn(move || -> Result<Blob> {
                        let (temporary, blob) =
                            compress(&mut File::open(input)?, out, Compression::fast())?;
                        if blob.sha256 != **sha {
                            return Err(invalid(format!(
                                "input differs from manifest: {}",
                                input.display()
                            )));
                        }
                        temporary
                            .persist_noclobber(out.join(blob.asset()))
                            .map_err(|e| e.error)?;
                        Ok(blob)
                    })
                })
                .collect();
            for handle in handles {
                let blob = handle
                    .join()
                    .map_err(|_| invalid("gzip worker panicked"))??;
                blobs.insert(blob.sha256.clone(), blob);
            }
            Ok(())
        })?;
    }
    descriptor.source_commit = manifest.source_commit.clone();
    descriptor.manifest_sha256 = identity::digest(&path)?;
    // Schema 1 requires a canonical filename, positive length and digest.
    // A one-byte gzip archive is impossible. Bind its identity to the manifest.
    descriptor.archive = identity::Archive {
        name: format!("openpilot-rust-{}-aarch64.tar.gz", descriptor.source_commit),
        sha256: descriptor.manifest_sha256.clone(),
        bytes: 1,
        unpacked_bytes: unpacked_size(&path, &manifest, &blobs)?,
    };
    descriptor.validate(&descriptor.source_commit)?;
    let report = Report {
        files: manifest.files.len(),
        packed_bytes: blobs.values().map(|b| b.packed_bytes).sum(),
        ..Report::default()
    };
    let data = serde_json::to_vec_pretty(&descriptor)?;
    let report = write_index(out, store, descriptor, blobs, report)?;
    fs::write(artifacts.join("runtime-release.json"), data)?;
    Ok(report)
}

fn unpacked_size(path: &Path, manifest: &Manifest, blobs: &BTreeMap<String, Blob>) -> Result<u64> {
    manifest
        .files
        .iter()
        .try_fold(fs::metadata(path)?.len(), |sum, file| {
            let blob = blobs.get(&file.sha256).ok_or_else(|| {
                invalid(format!(
                    "missing store blob or input for {}",
                    file.path.display()
                ))
            })?;
            sum.checked_add(blob.bytes)
                .ok_or_else(|| invalid("delta size overflow"))
        })
}

fn write_index(
    out: &Path,
    store: BlobStore,
    descriptor: Descriptor,
    blobs: BTreeMap<String, Blob>,
    mut report: Report,
) -> Result<Report> {
    report.blobs = blobs.len();
    let shas: Vec<&str> = blobs.keys().map(String::as_str).collect();
    report.fullest_shard = shard_counts(store, &shas)?.into_values().max().unwrap_or(0);
    let index = DeltaIndex {
        schema: 1,
        source_commit: descriptor.source_commit.clone(),
        manifest_sha256: descriptor.manifest_sha256.clone(),
        archive_sha256: descriptor.archive.sha256.clone(),
        store,
        blobs: blobs.into_values().collect(),
    };
    index.validate(&descriptor)?;
    let mut text = serde_json::to_vec_pretty(&index)?;
    text.push(b'\n');
    if text.len() as u64 > identity::MAX_JSON_BYTES {
        return Err(invalid("delta index exceeds installer size limit"));
    }
    fs::write(out.join(INDEX_ASSET), text)?;
    let mut assets = File::create(out.join("delta-assets.txt"))?;
    for blob in &index.blobs {
        writeln!(assets, "{}\t{}", store.tag(&blob.sha256), blob.asset())?;
    }
    Ok(report)
}

/// Bytes a device holding `old` downloads for `new`: packed sizes of blobs
/// whose SHA-256 is not already present. `index` is a `runtime-delta.json`
/// or a legacy indexed descriptor.
pub fn delta_bytes(old_manifest: &Path, index: &Path) -> Result<(usize, u64)> {
    #[derive(serde::Deserialize)]
    struct Blobs {
        blobs: Vec<Blob>,
    }
    let mut bytes = Vec::new();
    File::open(old_manifest)?.read_to_end(&mut bytes)?;
    let old: Manifest = serde_json::from_slice(&bytes)?;
    let have: BTreeSet<_> = old.files.iter().map(|f| f.sha256.as_str()).collect();
    let index: Blobs = identity::read_json(index)?;
    let missing: Vec<_> = index
        .blobs
        .iter()
        .filter(|blob| !have.contains(blob.sha256.as_str()))
        .collect();
    Ok((missing.len(), missing.iter().map(|b| b.packed_bytes).sum()))
}
