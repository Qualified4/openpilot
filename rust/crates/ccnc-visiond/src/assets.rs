use anyhow::{ensure, Context, Result};
use sha2::{Digest, Sha256};
use std::path::{Path, PathBuf};

#[cfg(target_arch = "aarch64")]
const MANIFEST: &str = include_str!("../assets.sha256");
#[cfg(target_arch = "x86_64")]
const MANIFEST: &str = include_str!("../assets-x86_64.sha256");
#[cfg(not(any(target_arch = "aarch64", target_arch = "x86_64")))]
const MANIFEST: &str = "";

pub fn verify(dir: &Path) -> Result<PathBuf> {
    ensure!(!MANIFEST.is_empty(), "unsupported CCNC vision architecture");
    verify_manifest(dir, MANIFEST)?.context("missing ORT library in embedded asset manifest")
}

pub fn verify_kind(dir: &Path) -> Result<()> {
    verify_manifest(dir, include_str!("../assets-kind.sha256"))?;
    Ok(())
}

pub fn verify_mnn(dir: &Path) -> Result<()> {
    ensure!(cfg!(target_arch = "aarch64"), "no pinned MNN host runtime");
    verify_manifest(dir, include_str!("../assets-mnn-aarch64.sha256"))?;
    Ok(())
}

fn verify_manifest(dir: &Path, manifest: &str) -> Result<Option<PathBuf>> {
    let mut library = None;
    for line in manifest.lines() {
        let (expected, name) = line.split_once("  ").expect("embedded asset manifest");
        let path = dir.join(name);
        let mut file =
            std::fs::File::open(&path).with_context(|| format!("open {}", path.display()))?;
        let mut digest = Sha256::new();
        std::io::copy(&mut file, &mut digest)
            .with_context(|| format!("verify {}", path.display()))?;
        ensure!(
            format!("{:x}", digest.finalize()) == expected,
            "SHA-256 mismatch for {}",
            path.display()
        );
        if name.starts_with("libonnxruntime.so.") {
            library = Some(path.canonicalize()?);
        }
    }
    Ok(library)
}
