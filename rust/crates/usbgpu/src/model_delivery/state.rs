use super::{download_fallible, DownloadKind, Error, Event};
use crate::model::Manifest;
use serde::{Deserialize, Serialize};
use std::{
    fs,
    io::{Read, Write},
    path::{Path, PathBuf},
};

pub use crate::model::DEFAULT_MANIFEST_URL;

#[must_use]
pub fn legacy_manifest() -> Manifest {
    Manifest {
        model_id: "comma-pr38932-cinque-v3-892fc3a1-e758b96d".into(),
        filename: "big_driving_tinygrad.pkl".into(),
        size: 776_634_338,
        sha256: "e758b96df27858ea97122d18554930d04f9f8bda417417074edfb3a72b008d0b".into(),
        url:
            "https://upload.shind0.synology.me/models/comma4-big-cinque-v3/big_driving_tinygrad.pkl"
                .into(),
    }
}

/// Previous retrained MDM remains readable for existing native assets and explicit selection.
#[must_use]
pub fn retrained_manifest() -> Manifest {
    Manifest {
        model_id: "comma-pr39047-mdm-retrained-6f4c0faf-256f2178".into(),
        filename: "big_driving_tinygrad.pkl".into(),
        size: 799_942_179,
        sha256: "256f2178366479a211933701c03518621ed3970289e6a8a43e5a2bcb15e55b5f".into(),
        url: "https://upload.shind0.synology.me/models/comma4-big-mdm-8d736683/big_driving_tinygrad.pkl".into(),
    }
}

/// Latest upstream MD v3 selection (8864280c); internal/DM/Jetlink are unchanged.
#[must_use]
pub fn pinned_manifest() -> Manifest {
    Manifest {
        model_id: "comma-pr39087-md-v3-e86b58dc-d4c7a3fc".into(),
        filename: "big_driving_tinygrad.pkl".into(),
        size: 799_941_965,
        sha256: "d4c7a3fcfc95813826ca871a80bea18df833aacb2eb6f5333e25a01e65b1a422".into(),
        url: "https://upload.shind0.synology.me/models/comma4-big-md-v3-1365126a/big_driving_tinygrad.pkl".into(),
    }
}

#[must_use]
pub fn known_manifest(digest: &str) -> Option<Manifest> {
    [pinned_manifest(), retrained_manifest(), legacy_manifest()]
        .into_iter()
        .find(|model| model.sha256 == digest)
}
pub const RETRAINED_MANIFEST_URL: &str =
    "https://upload.shind0.synology.me/models/comma4-big-mdm-8d736683/manifest.json";
pub const LEGACY_MANIFEST_URL: &str =
    "https://upload.shind0.synology.me/models/comma4-big-cinque-v3/manifest.json";
#[must_use]
pub fn source_manifest(url: &str) -> Option<Manifest> {
    if let Some(model) = crate::library::current().catalog_manifest(url) {
        return Some(model);
    }
    match url {
        DEFAULT_MANIFEST_URL => Some(pinned_manifest()),
        LEGACY_MANIFEST_URL => Some(legacy_manifest()),
        RETRAINED_MANIFEST_URL => Some(retrained_manifest()),
        _ => None,
    }
}

pub fn fetch_manifest(agent: &ureq::Agent, url: &str) -> Result<Manifest, Error> {
    if let Some(model) = source_manifest(url) {
        return Ok(model);
    }
    let response = agent
        .get(url)
        .header("Accept", "application/json")
        .header("Accept-Encoding", "identity")
        .header("User-Agent", "carrot-modeld/1")
        .call()?;
    if !response.status().is_success() {
        return Err(Error::HttpStatus {
            code: response.status().as_u16(),
            message: format!("manifest HTTP {}", response.status()),
        });
    }
    let mut bytes = Vec::new();
    response
        .into_body()
        .into_reader()
        .take(65537)
        .read_to_end(&mut bytes)?;
    parse_manifest(&bytes, url)
}

pub fn parse_manifest(bytes: &[u8], url: &str) -> Result<Manifest, Error> {
    if bytes.len() > 65536 {
        return Err(Error::Invalid("model manifest is too large".into()));
    }
    let raw: serde_json::Value = serde_json::from_slice(bytes)?;
    if !raw.is_object() {
        return Err(Error::Invalid(
            "model manifest must be a JSON object".into(),
        ));
    }
    let mut value: Manifest = serde_json::from_value(raw)?;
    if !value.resolve_url(url) {
        return Err(Error::Invalid("invalid model manifest".into()));
    }
    Ok(value)
}

#[derive(Default, Serialize, Deserialize)]
pub struct State {
    pub active: Option<Manifest>,
    pub previous: Option<Manifest>,
}
impl State {
    pub fn read(cache: &Path) -> Result<Self, Error> {
        let bytes = match fs::read(cache.join("state.json")) {
            Ok(bytes) => bytes,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                return Ok(Self::default());
            }
            Err(error) => return Err(error.into()),
        };
        let result = serde_json::from_slice::<serde_json::Value>(&bytes)
            .ok()
            .filter(|raw| {
                raw.is_object()
                    && ["active", "previous"]
                        .iter()
                        .all(|key| raw[key].is_null() || raw[key].is_object())
            })
            .and_then(|raw| serde_json::from_value::<Self>(raw).ok())
            .map(|mut state| {
                let active = state
                    .active
                    .as_mut()
                    .is_none_or(|value| value.resolve_url(DEFAULT_MANIFEST_URL));
                let previous = state
                    .previous
                    .as_mut()
                    .is_none_or(|value| value.resolve_url(DEFAULT_MANIFEST_URL));
                if active && previous {
                    state
                } else {
                    Self::default()
                }
            });
        match result {
            Some(state)
                if state.active.as_ref().is_none_or(Manifest::validate)
                    && state.previous.as_ref().is_none_or(Manifest::validate) =>
            {
                Ok(state)
            }
            Some(_) | None => Ok(Self::default()),
        }
    }
    fn write(&self, cache: &Path) -> Result<(), Error> {
        let mut staging = tempfile::Builder::new()
            .prefix(".state-")
            .suffix(".json")
            .tempfile_in(cache)?;
        serde_json::to_writer_pretty(&mut staging, self)?;
        staging.write_all(b"\n")?;
        staging.flush()?;
        staging.as_file().sync_all()?;
        staging
            .persist(cache.join("state.json"))
            .map_err(|error| error.error)?;
        Ok(())
    }
}

/// Bind a verified selection to its explicit catalog, even when content is unchanged.
pub fn bind_manifest(cache: &Path, model: &Manifest, manifest_url: &str) -> Result<(), Error> {
    if !model.validate() {
        return Err(Error::Invalid("invalid model manifest".into()));
    }
    let mut state = State::read(cache)?;
    state.active = Some(model.clone());
    let mut value = serde_json::to_value(state)?;
    value["manifest_url"] = serde_json::Value::String(manifest_url.to_owned());
    let mut staging = tempfile::Builder::new()
        .prefix(".state-")
        .suffix(".json")
        .tempfile_in(cache)?;
    serde_json::to_writer_pretty(&mut staging, &value)?;
    staging.write_all(b"\n")?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(cache.join("state.json"))
        .map_err(|error| error.error)?;
    Ok(())
}

/// A precompiled model whose top-level cache copy is gone still has its verified
/// pickle under `precompiled/<sha>/model.pkl`. Publish it at `target` without a
/// network request (a boot with no DNS yet must not wait on a download of a
/// file already on disk): every path component must be a real directory or
/// regular file (no symlinks), the hard link goes to a temporary name, and only
/// a link whose SHA-256 matches is renamed into place. Anything else removes
/// the temporary link and returns false, so the download proceeds as before.
fn reuse_installed_pickle(
    model: &Manifest,
    cache: &Path,
    target: &Path,
    observe: &mut impl FnMut(Event) -> Result<(), Error>,
) -> Result<bool, Error> {
    if !model.precompiled_only() {
        return Ok(false);
    }
    let precompiled = cache.join("precompiled");
    let root = precompiled.join(&model.sha256);
    for dir in [&precompiled, &root] {
        match dir.symlink_metadata() {
            Ok(meta) if meta.is_dir() => {}
            Ok(_) => {
                eprintln!(
                    "eGPU reuse skipped: {} not a plain directory",
                    dir.display()
                );
                return Ok(false);
            }
            Err(error) => {
                eprintln!("eGPU reuse skipped: {}: {error}", dir.display());
                return Ok(false);
            }
        }
    }
    link_verified(&root.join("model.pkl"), target, model, observe)
}

pub(super) fn link_verified(
    installed: &Path,
    target: &Path,
    model: &Manifest,
    observe: &mut impl FnMut(Event) -> Result<(), Error>,
) -> Result<bool, Error> {
    Ok(link_reuse(installed, target, model, observe)? == Reuse::Linked)
}

/// What became of reusing an installed pickle for `target`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Reuse {
    Linked,
    Missing,
    /// Not a regular file of the model's size, or another SHA-256.
    Mismatch,
    /// The hard link could not be made (another filesystem, permissions).
    LinkFailed,
}

/// `target`'s staging link: unique per call, so concurrent boot and
/// background reuse never remove or rename each other's link. Links a crashed
/// process left behind are removed first, so they never accumulate.
fn reuse_staging(target: &Path) -> std::io::Result<PathBuf> {
    static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let name = target
        .file_name()
        .ok_or_else(|| std::io::Error::from(std::io::ErrorKind::InvalidInput))?
        .to_string_lossy()
        .into_owned();
    let parent = target.parent().unwrap_or(Path::new("."));
    let legacy = format!("{name}.reuse");
    let prefix = format!("{name}.reuse.");
    if let Ok(entries) = fs::read_dir(parent) {
        for entry in entries.flatten() {
            let file = entry.file_name().to_string_lossy().into_owned();
            let stale = file == legacy
                || file
                    .strip_prefix(&prefix)
                    .and_then(|rest| rest.split('.').next())
                    .and_then(|pid| pid.parse::<u32>().ok())
                    .is_some_and(|pid| !Path::new(&format!("/proc/{pid}")).exists());
            if stale {
                match fs::remove_file(entry.path()) {
                    Ok(()) => {}
                    Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                    Err(error) => return Err(error),
                }
            }
        }
    }
    Ok(parent.join(format!(
        "{prefix}{}.{}",
        std::process::id(),
        NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
    )))
}

pub(super) fn link_reuse(
    installed: &Path,
    target: &Path,
    model: &Manifest,
    observe: &mut impl FnMut(Event) -> Result<(), Error>,
) -> Result<Reuse, Error> {
    if installed
        .symlink_metadata()
        .is_err_and(|error| error.kind() == std::io::ErrorKind::NotFound)
    {
        return Ok(Reuse::Missing);
    }
    if !matching_size(installed, model.size) {
        return Ok(Reuse::Mismatch);
    }
    let staging = reuse_staging(target)?;
    if let Err(error) = fs::hard_link(installed, &staging) {
        eprintln!(
            "installed eGPU pickle not reused: {} -> {}: {error}",
            installed.display(),
            target.display()
        );
        return Ok(Reuse::LinkFailed);
    }
    let verified = (|| -> Result<bool, Error> {
        observe(Event::Verifying)?;
        if !matching_size(&staging, model.size)
            || !super::packaged::digest_cache::verified(&staging, model)?
        {
            eprintln!(
                "eGPU reuse skipped: {} SHA-256 mismatch or file changed",
                installed.display()
            );
            return Ok(false);
        }
        Ok(true)
    })();
    match verified {
        // rename(2) is a no-op when both names already link the same inode,
        // so the staging name can survive a successful rename: unlink it.
        Ok(true) => match fs::rename(&staging, target) {
            Ok(()) => {
                match fs::remove_file(&staging) {
                    Ok(()) => {}
                    Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                    Err(error) => return Err(error.into()),
                }
                Ok(Reuse::Linked)
            }
            Err(error) => {
                let _ = fs::remove_file(&staging);
                Err(error.into())
            }
        },
        Ok(false) => {
            fs::remove_file(&staging)?;
            Ok(Reuse::Mismatch)
        }
        Err(error) => {
            let _ = fs::remove_file(&staging);
            Err(error)
        }
    }
}

fn matching_size(path: &Path, size: u64) -> bool {
    match path.symlink_metadata() {
        Ok(meta) if !meta.is_file() => {
            eprintln!("eGPU cache: {} not a regular file", path.display())
        }
        Ok(meta) if meta.len() != size => eprintln!(
            "eGPU cache: {} size {} expected {size}",
            path.display(),
            meta.len()
        ),
        Ok(_) => return true,
        Err(error) => eprintln!("eGPU cache: {}: {error}", path.display()),
    }
    false
}

/// Download and atomically select a verified model, retaining the previous model.
pub fn ensure(
    agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    progress: &mut impl FnMut(u64, u64),
) -> Result<(PathBuf, bool), Error> {
    ensure_observed(agent, model, cache, &mut |event| match event {
        Event::Progress { downloaded, total } => progress(downloaded, total),
        Event::Verifying => {}
    })
}

pub fn ensure_observed(
    agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    observe: &mut impl FnMut(Event),
) -> Result<(PathBuf, bool), Error> {
    ensure_fallible(agent, model, cache, &mut |event| {
        observe(event);
        Ok(())
    })
}

pub fn ensure_fallible(
    agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    observe: &mut impl FnMut(Event) -> Result<(), Error>,
) -> Result<(PathBuf, bool), Error> {
    if !model.validate() {
        return Err(Error::Invalid("invalid model manifest".into()));
    }
    fs::create_dir_all(cache)?;
    let state = State::read(cache)?;
    let target = cache.join(model.cache_filename());
    let changed = state
        .active
        .as_ref()
        .is_none_or(|active| active.sha256 != model.sha256);
    // Keep the warm active path cheap. Native admission verifies the
    // installed pickle (or its staged link) before it can be selected.
    if !changed && matching_size(&target, model.size) {
        return Ok((target, false));
    }
    let cached = if changed && model.precompiled_only() && matching_size(&target, model.size) {
        observe(Event::Verifying)?;
        let valid = super::packaged::digest_cache::verified(&target, model)?;
        if !valid {
            eprintln!("eGPU cache: {} SHA-256 mismatch", target.display());
        }
        valid
    } else {
        false
    };
    let target = if cached || reuse_installed_pickle(model, cache, &target, observe)? {
        target
    } else {
        download_fallible(
            agent,
            &model.url,
            &target,
            model.size,
            &model.sha256,
            DownloadKind::Model,
            observe,
        )?
    };
    if changed {
        let previous = match state.active {
            Some(active) if cache.join(active.cache_filename()).is_file() => Some(active),
            Some(_) | None => state.previous,
        };
        let next = State {
            active: Some(model.clone()),
            previous,
        };
        next.write(cache)?;
        for entry in fs::read_dir(cache)? {
            let entry = entry?;
            let name = entry.file_name();
            let name = name.to_string_lossy();
            if name.starts_with("big_driving_supercombo-")
                && name.ends_with(".onnx")
                && name != model.cache_filename()
                && next
                    .previous
                    .as_ref()
                    .is_none_or(|item| name != item.cache_filename())
            {
                fs::remove_file(entry.path())?;
            }
        }
    }
    Ok((target, changed))
}

#[cfg(test)]
mod reuse_tests {
    use super::*;

    #[test]
    fn each_reuse_stages_its_own_link_and_clears_dead_ones() {
        let directory = tempfile::tempdir().unwrap();
        let target = directory.path().join("model.pkl");
        let legacy = directory.path().join("model.pkl.reuse");
        let dead = directory
            .path()
            .join(format!("model.pkl.reuse.{}.0", u32::MAX));
        let live = directory.path().join("model.pkl.reuse.1.0"); // init is alive
        for stale in [&legacy, &dead, &live] {
            fs::write(stale, b"x").unwrap();
        }
        let first = reuse_staging(&target).unwrap();
        let second = reuse_staging(&target).unwrap();
        assert_ne!(first, second);
        assert!(first
            .to_string_lossy()
            .contains(&format!(".reuse.{}.", std::process::id())));
        assert!(!legacy.exists() && !dead.exists());
        assert!(live.exists(), "another live process's link is left alone");
    }

    #[test]
    fn reusing_the_same_inode_leaves_no_staging_link() {
        use std::os::unix::fs::MetadataExt;
        let directory = tempfile::tempdir().unwrap();
        let data = b"same-inode-pickle";
        let model = Manifest {
            model_id: "m".into(),
            filename: "big_driving_tinygrad.pkl".into(),
            size: data.len() as u64,
            sha256: crate::model_delivery::sha256_bytes(data),
            url: "https://models.example/m/big_driving_tinygrad.pkl".into(),
        };
        let source = directory.path().join("source.pkl");
        let target = directory.path().join("model.pkl");
        fs::write(&source, data).unwrap();
        fs::hard_link(&source, &target).unwrap();
        assert_eq!(
            link_reuse(&source, &target, &model, &mut |_| Ok(())).unwrap(),
            Reuse::Linked
        );
        assert_eq!(
            fs::metadata(&target).unwrap().ino(),
            fs::metadata(&source).unwrap().ino()
        );
        let mut names = fs::read_dir(directory.path())
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect::<Vec<_>>();
        names.sort();
        assert_eq!(names, ["model.pkl", "source.pkl"]);
    }
}
