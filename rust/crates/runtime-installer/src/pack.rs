//! Release side of delta installs: split a sealed package into per-file
//! `blob-<sha256>.gz` assets and add their index to `runtime-release.json`.
//! The sealed archive and manifest are not changed, so full installs and
//! older descriptors keep working.
use crate::{
    delta::MANIFEST_ASSET,
    identity::{self, Blob, Descriptor, Manifest},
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
/// and writes the blobs plus the indexed descriptor into `out`.
pub fn run(artifacts: &Path, out: &Path) -> Result<Report> {
    let mut descriptor: Descriptor = identity::read_json(&artifacts.join("runtime-release.json"))?;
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
    descriptor.blobs = blobs.into_values().collect();
    descriptor.validate(&descriptor.source_commit.clone())?;
    let mut text = serde_json::to_vec_pretty(&descriptor)?;
    text.push(b'\n');
    fs::write(out.join("runtime-release.json"), text)?;
    let mut assets = File::create(out.join("delta-assets.txt"))?;
    for blob in &descriptor.blobs {
        writeln!(assets, "{}", blob.asset())?;
    }
    Ok(report)
}

/// Bytes a device holding `old` downloads for `new`: packed sizes of blobs
/// whose SHA-256 is not already present.
pub fn delta_bytes(old_manifest: &Path, descriptor: &Path) -> Result<(usize, u64)> {
    let mut bytes = Vec::new();
    File::open(old_manifest)?.read_to_end(&mut bytes)?;
    let old: Manifest = serde_json::from_slice(&bytes)?;
    let have: BTreeSet<_> = old.files.iter().map(|f| f.sha256.as_str()).collect();
    let descriptor: Descriptor = identity::read_json(descriptor)?;
    let missing: Vec<_> = descriptor
        .blobs
        .iter()
        .filter(|blob| !have.contains(blob.sha256.as_str()))
        .collect();
    Ok((missing.len(), missing.iter().map(|b| b.packed_bytes).sum()))
}
