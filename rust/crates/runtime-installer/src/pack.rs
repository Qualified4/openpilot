//! Release side of delta installs: split a sealed package into per-file
//! `blob-<sha256>.gz` assets for the shared store and write their index,
//! `runtime-delta.json`. The sealed archive, manifest and descriptor are not
//! changed, so full installs and older installers keep working.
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
    descriptor.validate(&descriptor.source_commit.clone())?;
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
        let temporary = tempfile::NamedTempFile::new_in(out)?;
        let (sha256, bytes) = {
            let mut writer = Hashing {
                inner: GzEncoder::new(temporary.as_file(), Compression::default()),
                digest: Sha256::new(),
                bytes: 0,
            };
            std::io::copy(&mut entry, &mut writer)?;
            writer.inner.finish()?.sync_all()?;
            (format!("{:x}", writer.digest.finalize()), writer.bytes)
        };
        if !wanted.contains(sha256.as_str()) {
            return Err(invalid(format!(
                "archive member absent from manifest: {}",
                path.display()
            )));
        }
        if blobs.contains_key(&sha256) {
            continue;
        }
        let blob = Blob {
            sha256: sha256.clone(),
            bytes,
            packed_bytes: temporary.as_file().metadata()?.len(),
        };
        temporary
            .persist(out.join(blob.asset()))
            .map_err(|e| e.error)?;
        report.packed_bytes += blob.packed_bytes;
        blobs.insert(sha256, blob);
    }
    if wanted.iter().any(|sha| !blobs.contains_key(*sha)) {
        return Err(invalid("manifest file absent from archive"));
    }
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
