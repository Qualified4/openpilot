use super::{
    archive, assets, catalog::Catalog, download_fallible, packaged, sha256, DownloadKind, Error,
    Event,
};
use crate::{model::Manifest, worker_artifact::Binding};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

fn marker(root: &Path, model: &Manifest) -> Result<Option<Catalog>, Error> {
    let bytes = match fs::read(root.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.into()),
    };
    let value: serde_json::Value = match serde_json::from_slice(&bytes) {
        Ok(value) => value,
        Err(_) => return Ok(None),
    };
    // An install written before `catalog_url` was recorded names its catalog
    // only implicitly: the precompiled.json beside the model, as `catalog_url`
    // derives it. The catalog is still fully parsed against the model digest.
    let url = match value["catalog_url"].as_str() {
        Some(url) => url.to_owned(),
        None => match catalog_url(model) {
            Ok(url) => url,
            Err(_) => return Ok(None),
        },
    };
    match Catalog::parse(&bytes, &model.sha256, &url) {
        Ok(catalog) => Ok(Some(catalog)),
        Err(Error::Invalid(_) | Error::Json(_)) => Ok(None),
        Err(error) => Err(error),
    }
}

/// The worker binding of an installed catalog: the verified native companion
/// package, or none for a repository-catalog `python_only` model, which only
/// carrot's precompiled_worker.py runs (the pickle and runtime stay verified).
/// The repository pin and bundled companions win over the installed catalog,
/// which then stays only for carrot's Python worker fallback.
fn package(catalog: &Catalog, assets: &Path, pickle: &Path) -> Result<Binding, Error> {
    if let Some(binding) =
        crate::worker_artifact::pinned_native(pickle, assets, &catalog.pickle.sha256)?
    {
        return Ok(binding);
    }
    if !catalog.generic {
        return Err(Error::Invalid(
            "native comma-run-model companions/runtime adapter unavailable".into(),
        ));
    }
    if crate::library::python_only_model(&catalog.pickle.sha256) {
        return Ok(Binding::python_only(assets, &catalog.pickle.sha256));
    }
    let root = assets.canonicalize()?;
    let package = assets::validate(&root, &catalog.pickle.sha256, catalog.pickle.size)?;
    if catalog.value["model_checkpoint"] != package.checkpoint {
        return Err(Error::Invalid(
            "native model checkpoint differs from precompiled catalog".into(),
        ));
    }
    Ok(Binding::from_verified_package(
        package,
        &catalog.pickle.sha256,
    ))
}

pub(super) struct BootVerified {
    pub path: PathBuf,
    pub catalog: Catalog,
    pub binding: Binding,
}

/// Present-level check for an already-installed generic catalog model, used
/// exclusively by `--prepare-for-startup` right before `--boot` performs full
/// companion + receipt/artifact admission.
pub(super) fn listed_generic(model: &Manifest, cache: &Path) -> Result<Option<PathBuf>, Error> {
    let root = root(model, cache);
    let Some(catalog) = marker(&root, model)? else {
        return Ok(None);
    };
    if !catalog.generic {
        return Ok(None);
    }
    present(&root, &catalog)
}

/// Inspect an already-installed generic catalog model for `boot::prepare`,
/// validating the companion package exactly once and returning its binding so
/// `boot::prepare` does not call `assets::validate` a second time.
pub(super) fn inspect_boot_generic(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
) -> Result<Option<BootVerified>, Error> {
    let root = root(model, cache);
    let Some(catalog) = marker(&root, model)? else {
        return Ok(None);
    };
    let Some(path) = present(&root, &catalog)? else {
        return Ok(None);
    };
    let pkg = match package(&catalog, assets, &path) {
        Ok(pkg) => pkg,
        Err(error) => {
            let _ = super::validation::invalidate(&root);
            return Err(error);
        }
    };
    Ok(Some(BootVerified {
        path,
        catalog,
        binding: pkg,
    }))
}

pub fn catalog_url(model: &Manifest) -> Result<String, Error> {
    crate::model::resolve(&model.url, "precompiled.json")
        .map_err(|error| Error::Invalid(error.to_string()))
}

/// Where a model's precompiled artifacts and quarantine live.
#[must_use]
pub fn root(model: &Manifest, cache: &Path) -> PathBuf {
    cache.join("precompiled").join(&model.sha256)
}

/// Why a catalog-pinned pickle cannot run on bundled native companions, or
/// `None` when it is a candidate. Cheap: no checksums.
fn bundled_skip(model: &Manifest, dir: &Path, assets: &Path) -> Result<Option<String>, Error> {
    if !model.precompiled_only() {
        return Ok(Some("not_precompiled".into()));
    }
    if crate::library::python_only_model(&model.sha256) {
        return Ok(Some("python_only".into()));
    }
    if dir.join("rejected").exists() {
        return Ok(Some("rejected".into()));
    }
    if std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|v| v == "0") {
        return Ok(Some("native_disabled".into()));
    }
    let companions = assets.join("models").join(&model.sha256);
    for file in ["manifest.json", "model.hcq.json", "model.hcq-meta.json"] {
        if !companions.join(file).is_file() {
            return Ok(Some(format!("missing_asset:{file}")));
        }
    }
    if dir.join("native-provider.json").exists() {
        return Ok(Some("native_provider_install".into()));
    }
    Ok(match packaged::catalog_model(&dir.join("model.pkl"))? {
        None => Some("not_in_catalog".into()),
        Some(pin) if pin.size != model.size => {
            Some(format!("size_mismatch:{}!={}", model.size, pin.size))
        }
        Some(_) => None,
    })
}

/// A fully installed Python fallback is optional for catalog-pinned native
/// models. Keep rejection, pickle integrity, and worker admission mandatory.
/// Silent: the reason is logged only when delivery goes to the network.
pub(super) fn bundled(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    publish: bool,
) -> Result<Option<PathBuf>, Error> {
    Ok(bundled_check(model, cache, assets, publish)?.ok())
}

/// `parent` as a real directory (never through a symlink), created only when
/// `publish` and absent. Boot and background may race to create it.
fn real_directory(parent: &Path, publish: bool) -> Result<bool, Error> {
    match parent.symlink_metadata() {
        Ok(meta) => return Ok(meta.is_dir()),
        Err(error) if error.kind() != std::io::ErrorKind::NotFound => return Err(error.into()),
        Err(_) if !publish => return Ok(false),
        Err(_) => {}
    }
    match fs::create_dir(parent) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
        Err(error) => return Err(error.into()),
    }
    Ok(parent.symlink_metadata()?.is_dir())
}

/// The bundled pickle, or why it is not usable.
fn bundled_check(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    publish: bool,
) -> Result<Result<PathBuf, String>, Error> {
    let dir = root(model, cache);
    let path = dir.join("model.pkl");
    if let Some(reason) = bundled_skip(model, &dir, assets)? {
        return Ok(Err(reason));
    }
    for parent in [cache.join("precompiled"), dir] {
        if !real_directory(&parent, publish)? {
            return Ok(Err(format!("not_directory:{}", parent.display())));
        }
    }
    if !packaged::digest_cache::verified(&path, model)? {
        if !publish {
            return Ok(Err(format!("unverified_weights:{}", path.display())));
        }
        let source = cache.join(model.cache_filename());
        let reason = match super::state::link_reuse(&source, &path, model, &mut |_| Ok(()))? {
            super::state::Reuse::Linked => None,
            super::state::Reuse::Missing => Some("missing_weights"),
            super::state::Reuse::Mismatch => Some("corrupt_weights"),
            super::state::Reuse::LinkFailed => Some("link_failed"),
        };
        if let Some(reason) = reason {
            let target = if path.symlink_metadata().is_ok() {
                format!("corrupt_target:{};", path.display())
            } else {
                String::new()
            };
            return Ok(Err(format!("{target}{reason}:{}", source.display())));
        }
    }
    let binding = crate::worker_artifact::bind(&path, assets, &model.sha256)?;
    if !binding.native() {
        return Ok(Err("bind_not_native".into()));
    }
    Ok(Ok(path))
}

thread_local! {
    /// Why the bundled pickle was last skipped on this thread, by model
    /// SHA-256; logged by [`ensure_original`] right before it goes to the
    /// network, so a skip that never leads there stays quiet.
    static SKIPPED: std::cell::RefCell<Option<(String, String)>> =
        const { std::cell::RefCell::new(None) };
}

/// The bundled pickle for boot and background delivery, or why not (an I/O
/// or catalog error is a reason too). The reason is kept for [`take_skip`].
pub(super) fn bundled_or_reason(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
) -> Result<PathBuf, String> {
    let result = bundled_check(model, cache, assets, true)
        .unwrap_or_else(|error| Err(format!("error:{error}")));
    SKIPPED.with(|skipped| {
        *skipped.borrow_mut() = result
            .as_ref()
            .err()
            .map(|reason| (model.sha256.clone(), reason.clone()));
    });
    result
}

/// The pending skip reason for `model`, cleared once taken.
pub(super) fn take_skip(model: &Manifest) -> Option<String> {
    SKIPPED.with(|skipped| {
        let mut skipped = skipped.borrow_mut();
        match skipped.take() {
            Some((sha, reason)) if sha == model.sha256 => Some(reason),
            other => {
                *skipped = other;
                None
            }
        }
    })
}

/// The installed model.pkl is present but does not verify (truncated,
/// overwritten, or left by an older install) — as opposed to merely missing.
/// Hashes only on this failure path; a verified pickle is cached by stamp.
pub(super) fn damaged(model: &Manifest, cache: &Path) -> bool {
    let path = root(model, cache).join("model.pkl");
    path.symlink_metadata().is_ok()
        && !packaged::digest_cache::verified(&path, model).unwrap_or(false)
}

/// Check native readiness without treating a Python import as an execution provider.
pub fn installed(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    if let Some(path) = installed_runtime(model, cache, assets)? {
        return Ok(Some(path));
    }
    bundled(model, cache, assets, false)
}

// Background delivery still installs the optional Python fallback.
pub(super) fn installed_runtime(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
) -> Result<Option<PathBuf>, Error> {
    let root = root(model, cache);
    let Some(catalog) = marker(&root, model)? else {
        if native_worker_forced() {
            return packaged::installed(model, cache, assets);
        }
        return Ok(None);
    };
    let Some(path) = present(&root, &catalog)? else {
        return Ok(None);
    };
    package(&catalog, assets, &path)?;
    Ok(Some(path))
}

/// `installed` without checksumming the native companions: the files ccnc-hda1's
/// precompiled_model.installed() looks at. For status shown every few seconds; loading still uses `installed`.
pub fn listed(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    let root = root(model, cache);
    if bundled_skip(model, &root, assets)?.is_none()
        && root
            .join("model.pkl")
            .symlink_metadata()
            .is_ok_and(|m| m.is_file() && m.len() == model.size)
    {
        return Ok(Some(root.join("model.pkl")));
    }
    let Some(catalog) = marker(&root, model)? else {
        if native_worker_forced() {
            return packaged::installed(model, cache, assets);
        }
        return Ok(None);
    };
    if !catalog.generic {
        return Ok(None);
    }
    present(&root, &catalog)
}

fn present(root: &Path, catalog: &Catalog) -> Result<Option<PathBuf>, Error> {
    if root.join("rejected").exists() {
        return Ok(None);
    }
    let path = root.join("model.pkl");
    if !path.is_file() || path.metadata()?.len() != catalog.pickle.size {
        return Ok(None);
    }
    let directory = format!("runtime-{}", &catalog.runtime.sha256[..16]);
    if catalog.value["runtime_directory"] != directory || !root.join(&directory).is_dir() {
        return Ok(None);
    }
    Ok(Some(path))
}

/// Install the original catalog's verified artifacts plus existing native companions.
/// Missing native support retains downloaded data and leaves the internal model selected.
pub fn ensure(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64),
) -> Result<Option<PathBuf>, Error> {
    ensure_fallible(
        catalog_agent,
        artifact_agent,
        model,
        cache,
        assets,
        &mut |done, total| {
            progress(done, total);
            Ok(())
        },
    )
}

pub fn ensure_fallible(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64) -> Result<(), Error>,
) -> Result<Option<PathBuf>, Error> {
    let native = native_worker_forced();
    let dir = root(model, cache);
    let existing = match installed_runtime(model, cache, assets) {
        Ok(value) => value,
        Err(error) => {
            let _ = super::validation::invalidate(&dir);
            return Err(error);
        }
    };
    if let Some(existing) = existing {
        let root = existing
            .parent()
            .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
        match marker(root, model)? {
            Some(catalog) => {
                if sha256(&existing)? == catalog.pickle.sha256
                    && sha256(&root.join("runtime.tar.gz"))? == catalog.runtime.sha256
                {
                    return Ok(Some(existing));
                }
                let _ = super::validation::invalidate(root);
            }
            None if native => return packaged::ensure(model, cache, assets),
            // A native-package install has no carrot runtime: install carrot's
            // artifacts so its own worker runs the model (client::python_worker).
            None => {}
        }
    }
    if native && packaged::present(assets, model)? {
        return packaged::ensure(model, cache, assets);
    }
    ensure_original(
        catalog_agent,
        artifact_agent,
        model,
        cache,
        assets,
        progress,
    )
    .map(|opt| opt.map(|v| v.path))
}

pub(super) fn ensure_original_for_boot(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64) -> Result<(), Error>,
) -> Result<Option<BootVerified>, Error> {
    ensure_original(
        catalog_agent,
        artifact_agent,
        model,
        cache,
        assets,
        progress,
    )
}

/// USBGPU_NATIVE_WORKER=1 keeps the Rust native eGPU runtime and its packages.
fn native_worker_forced() -> bool {
    std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|value| value == "1")
}

/// carrot's precompiled.json artifacts: model.pkl, the pinned tinygrad runtime
/// and installed.json, exactly as carrot-wip installs them.
fn ensure_original(
    catalog_agent: &ureq::Agent,
    artifact_agent: &ureq::Agent,
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    progress: &mut impl FnMut(u64, u64) -> Result<(), Error>,
) -> Result<Option<BootVerified>, Error> {
    let url = catalog_url(model)?;
    if let Some(reason) = take_skip(model) {
        eprintln!(
            "eGPU bundled HCQ skipped, fetching from the network: model={} sha={} reason={reason}",
            model.model_id,
            &model.sha256[..model.sha256.len().min(16)]
        );
    }
    let catalog = Catalog::fetch(catalog_agent, &model.sha256, url.as_str())?;
    let root = root(model, cache);
    let rejected = root.join("rejected");
    if rejected.is_file() && fs::read_to_string(&rejected)? == catalog.pickle.sha256 {
        if !super::failure::retry_rejection(
            &root,
            &catalog.pickle.sha256,
            &super::failure::boot_identity(),
        ) {
            return Ok(None);
        }
        super::validation::invalidate(&root)?;
    }
    fs::create_dir_all(&root)?;
    let path = root.join("model.pkl");
    let original = cache.join(model.cache_filename());
    if catalog.generic
        && !path.exists()
        && original.is_file()
        && original.metadata()?.len() == catalog.pickle.size
        && sha256(&original)? == model.sha256
    {
        if let Err(link_error) = fs::hard_link(&original, &path) {
            eprintln!(
                "optional model hard link unavailable; copying verified artifact: {link_error}"
            );
            fs::copy(&original, &path)?;
        }
    }
    for (artifact, target) in [
        (&catalog.pickle, path.clone()),
        (&catalog.runtime, root.join("runtime.tar.gz")),
    ] {
        let mut observe = |event| match event {
            Event::Progress { downloaded, total } if target == path => progress(downloaded, total),
            Event::Progress { .. } | Event::Verifying => Ok(()),
        };
        download_fallible(
            artifact_agent,
            &artifact.url,
            &target,
            artifact.size,
            &artifact.sha256,
            DownloadKind::Precompiled,
            &mut observe,
        )?;
    }
    let directory = format!("runtime-{}", &catalog.runtime.sha256[..16]);
    archive::install(&root.join("runtime.tar.gz"), &root.join(&directory))?;
    let pkg = match package(&catalog, assets, &path) {
        Ok(pkg) => pkg,
        Err(error) => {
            let _ = super::validation::invalidate(&root);
            return Err(error);
        }
    };
    let mut value = catalog.value.clone();
    value["runtime_directory"] = serde_json::json!(directory);
    value["catalog_url"] = serde_json::json!(url.as_str());
    let mut staging = tempfile::Builder::new()
        .prefix(".installed-")
        .tempfile_in(&root)?;
    serde_json::to_writer_pretty(&mut staging, &value)?;
    staging.flush()?;
    staging.as_file().sync_all()?;
    staging
        .persist(root.join("installed.json"))
        .map_err(|error| error.error)?;
    match fs::remove_file(rejected) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(error.into()),
    }
    Ok(Some(BootVerified {
        path,
        catalog,
        binding: pkg,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const DIGEST: &str = "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960";

    /// A generic precompiled install whose catalog passes `Catalog::parse`, without native companions.
    fn install(cache: &Path) -> (Manifest, PathBuf) {
        let model = Manifest {
            model_id: "test".into(),
            filename: "model.onnx".into(),
            size: 1,
            sha256: DIGEST.into(),
            url: "https://models.example/m/model.onnx".into(),
        };
        let root = root(&model, cache);
        let runtime = "0".repeat(64);
        fs::create_dir_all(root.join(format!("runtime-{}", &runtime[..16]))).unwrap();
        fs::write(root.join("model.pkl"), b"model").unwrap();
        let value = json!({
            "catalog_url": "https://models.example/m/precompiled.json",
            "format": "comma-generic-onnx", "protocol": 1, "model_sha256": DIGEST,
            "gpu_arch": "gfx1200", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": 5, "sha256": DIGEST},
            "runtime": {"url": "runtime.tar.gz", "size": 1, "sha256": runtime},
            "runtime_directory": format!("runtime-{}", &runtime[..16]),
        });
        fs::write(root.join("installed.json"), value.to_string()).unwrap();
        (model, root)
    }

    /// An install recorded before `catalog_url` was written is still listed
    /// offline: its catalog URL is the precompiled.json beside the model.
    #[test]
    fn an_install_without_a_recorded_catalog_url_is_still_listed() {
        let directory = tempfile::tempdir().unwrap();
        let cache = directory.path().join("cache");
        let (model, root) = install(&cache);
        let mut value: serde_json::Value =
            serde_json::from_slice(&fs::read(root.join("installed.json")).unwrap()).unwrap();
        value.as_object_mut().unwrap().remove("catalog_url");
        fs::write(root.join("installed.json"), value.to_string()).unwrap();
        assert_eq!(
            listed_generic(&model, &cache).unwrap(),
            Some(root.join("model.pkl"))
        );
        // The derived catalog is still checked against the model digest.
        value["model_sha256"] = json!("c".repeat(64));
        value["pickle"]["sha256"] = json!("c".repeat(64));
        fs::write(root.join("installed.json"), value.to_string()).unwrap();
        assert_eq!(listed_generic(&model, &cache).unwrap(), None);
    }

    #[test]
    fn status_reads_the_installed_files_and_loading_still_checks_the_companions() {
        let directory = tempfile::tempdir().unwrap();
        let (cache, assets) = (
            directory.path().join("cache"),
            directory.path().join("assets"),
        );
        fs::create_dir_all(&assets).unwrap();
        let (model, root) = install(&cache);
        assert_eq!(
            listed(&model, &cache, &assets).unwrap(),
            Some(root.join("model.pkl"))
        );
        // No native companions in `assets`: loading refuses the install.
        assert!(installed(&model, &cache, &assets).is_err());
        // The same file checks as before: a quarantine or a partial pickle is not ready.
        fs::write(root.join("rejected"), DIGEST).unwrap();
        assert_eq!(listed(&model, &cache, &assets).unwrap(), None);
        fs::remove_file(root.join("rejected")).unwrap();
        fs::write(root.join("model.pkl"), b"mod").unwrap();
        assert_eq!(listed(&model, &cache, &assets).unwrap(), None);
    }

    #[test]
    fn an_existing_python_only_cache_with_another_runtime_is_not_installed() {
        let directory = tempfile::tempdir().unwrap();
        let (cache, assets) = (
            directory.path().join("cache"),
            directory.path().join("assets"),
        );
        fs::create_dir_all(&assets).unwrap();
        let (model, root) = install(&cache);
        // The repository pins a different runtime than the cached installed.json.
        crate::library::mark_python_only_for_test(DIGEST, Some((&"1".repeat(64), 1)));
        assert_eq!(installed(&model, &cache, &assets).unwrap(), None);
        assert_eq!(listed(&model, &cache, &assets).unwrap(), None);
        assert!(
            root.join("installed.json").is_file(),
            "the cache itself is untouched"
        );
    }

    #[test]
    fn an_existing_python_only_cache_with_its_pinned_runtime_is_installed() {
        let directory = tempfile::tempdir().unwrap();
        let (cache, assets) = (
            directory.path().join("cache"),
            directory.path().join("assets"),
        );
        fs::create_dir_all(&assets).unwrap();
        let (model, root) = install(&cache);
        crate::library::mark_python_only_for_test(DIGEST, Some((&"0".repeat(64), 1)));
        assert_eq!(
            listed(&model, &cache, &assets).unwrap(),
            Some(root.join("model.pkl"))
        );
    }

    /// A local model server that records every request path and answers
    /// `precompiled.json` with `catalog`; anything else gets a 404.
    fn model_server(catalog: Vec<u8>) -> (String, std::sync::Arc<std::sync::Mutex<Vec<String>>>) {
        use std::io::{BufRead, BufReader, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let base = format!(
            "http://127.0.0.1:{}/m",
            listener.local_addr().unwrap().port()
        );
        let requests = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let seen = requests.clone();
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let mut stream = stream.unwrap();
                let mut reader = BufReader::new(stream.try_clone().unwrap());
                let mut first = String::new();
                reader.read_line(&mut first).unwrap();
                loop {
                    let mut line = String::new();
                    if reader.read_line(&mut line).unwrap() == 0 || line == "\r\n" {
                        break;
                    }
                }
                let path = first
                    .split_whitespace()
                    .nth(1)
                    .unwrap_or_default()
                    .to_string();
                seen.lock().unwrap().push(path.clone());
                let (status, body) = if path.ends_with("/precompiled.json") {
                    ("200 OK", catalog.clone())
                } else {
                    ("404 Not Found", Vec::new())
                };
                let mut reply = format!(
                    "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body.len()
                )
                .into_bytes();
                reply.extend_from_slice(&body);
                stream.write_all(&reply).unwrap();
            }
        });
        (base, requests)
    }

    fn deliver(base: &str, cache: &Path, assets: &Path) -> Result<Option<BootVerified>, Error> {
        let model = Manifest {
            model_id: "ft2".into(),
            filename: "big_driving_tinygrad.pkl".into(),
            size: 748_018_990,
            sha256: DIGEST.into(),
            url: format!("{base}/big_driving_tinygrad.pkl"),
        };
        let agent = super::super::test_http_agent(5);
        ensure_original(&agent, &agent, &model, cache, assets, &mut |_, _| Ok(()))
    }

    #[test]
    fn an_unreadable_repository_catalog_stops_delivery_before_any_request() {
        let directory = tempfile::tempdir().unwrap();
        let (cache, assets) = (
            directory.path().join("cache"),
            directory.path().join("assets"),
        );
        let repository = directory.path().join("repo");
        let catalogs = repository.join("openpilot/selfdrive/modeld/model_catalog");
        fs::create_dir_all(&catalogs).unwrap();
        let (base, requests) = model_server(b"{}".to_vec());
        crate::library::set_repository_for_test(Some(repository));
        // Missing, then corrupt: both refuse before the model server is asked.
        let missing = deliver(&base, &cache, &assets).err().unwrap();
        fs::write(catalogs.join("catalog.json"), b"{not json").unwrap();
        let corrupt = deliver(&base, &cache, &assets).err().unwrap();
        crate::library::set_repository_for_test(None);
        for error in [missing, corrupt] {
            assert!(error.to_string().contains("repository catalog"), "{error}");
        }
        assert!(
            requests.lock().unwrap().is_empty(),
            "{:?}",
            requests.lock().unwrap()
        );
        assert!(!cache.join("precompiled").exists(), "nothing was installed");
    }

    #[test]
    fn a_python_only_model_offered_in_another_format_and_runtime_is_refused_before_download() {
        let directory = tempfile::tempdir().unwrap();
        let (cache, assets) = (
            directory.path().join("cache"),
            directory.path().join("assets"),
        );
        crate::library::mark_python_only_for_test(DIGEST, Some((&"0".repeat(64), 1)));
        // A legacy (non-generic) catalog that would otherwise parse, with another runtime.
        let legacy = json!({
            "protocol": 1, "format": "comma-run-model", "onnx_sha256": DIGEST,
            "gpu_arch": "gfx1200", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": 5, "sha256": "2".repeat(64)},
            "runtime": {"url": "runtime.tar.gz", "size": 7, "sha256": "3".repeat(64)},
        });
        let (base, requests) = model_server(legacy.to_string().into_bytes());
        let error = deliver(&base, &cache, &assets).err().unwrap();
        assert!(
            error.to_string().contains("generic precompiled format"),
            "{error}"
        );
        // The same runtime offered as generic is refused by the pin instead.
        let mut generic = legacy.clone();
        generic["format"] = json!("comma-generic-onnx");
        generic["model_sha256"] = json!(DIGEST);
        generic["pickle"]["sha256"] = json!(DIGEST);
        let (base_generic, generic_requests) = model_server(generic.to_string().into_bytes());
        let error = deliver(&base_generic, &cache, &assets).err().unwrap();
        assert!(error.to_string().contains("repository pin"), "{error}");
        for seen in [requests, generic_requests] {
            assert_eq!(
                *seen.lock().unwrap(),
                ["/m/precompiled.json"],
                "only the catalog"
            );
        }
        let root = cache.join("precompiled").join(DIGEST);
        assert!(
            !root.exists(),
            "no archive download and no runtime-* extraction"
        );
    }

    mod bundled {
        use super::*;
        use std::os::unix::fs::MetadataExt;

        const DATA: &[u8] = b"bundled-hcq-pickle";

        struct Fixture {
            _temp: tempfile::TempDir,
            repo: PathBuf,
            cache: PathBuf,
            assets: PathBuf,
            model: Manifest,
        }

        /// A catalog-pinned pickle with (empty) bundled companions and its
        /// verified weights in `cache/<cache_filename>` only.
        fn fixture() -> Fixture {
            let temp = tempfile::tempdir().unwrap();
            let model = Manifest {
                model_id: "bcm".into(),
                filename: "big_driving_tinygrad.pkl".into(),
                size: DATA.len() as u64,
                sha256: super::super::super::sha256_bytes(DATA),
                url: "https://models.example/m/big_driving_tinygrad.pkl".into(),
            };
            let (repo, cache, assets) = (
                temp.path().join("repo"),
                temp.path().join("cache"),
                temp.path().join("assets"),
            );
            let companions = assets.join("models").join(&model.sha256);
            fs::create_dir_all(&companions).unwrap();
            for file in ["manifest.json", "model.hcq.json", "model.hcq-meta.json"] {
                fs::write(companions.join(file), b"{}").unwrap();
            }
            fs::create_dir_all(&cache).unwrap();
            fs::write(cache.join(model.cache_filename()), DATA).unwrap();
            let fixture = Fixture {
                _temp: temp,
                repo,
                cache,
                assets,
                model,
            };
            fixture.catalog(json!({ "egpu": fixture.model }));
            fixture
        }

        impl Fixture {
            fn catalog(&self, entry: serde_json::Value) {
                let dir = self.repo.join("openpilot/selfdrive/modeld/model_catalog");
                fs::create_dir_all(&dir).unwrap();
                fs::write(
                    dir.join("catalog.json"),
                    json!({ "bcm": entry }).to_string(),
                )
                .unwrap();
                crate::library::set_repository_for_test(Some(self.repo.clone()));
            }
            fn check(&self, publish: bool) -> Result<Result<PathBuf, String>, Error> {
                bundled_check(&self.model, &self.cache, &self.assets, publish)
            }
            fn reason(&self, publish: bool) -> String {
                self.check(publish).unwrap().unwrap_err()
            }
        }

        #[test]
        fn every_skip_has_a_named_reason() {
            let f = fixture();
            let dir = root(&f.model, &f.cache);
            assert_eq!(
                f.reason(false),
                format!("not_directory:{}", f.cache.join("precompiled").display())
            );
            fs::create_dir_all(&dir).unwrap();
            assert_eq!(
                f.reason(false),
                format!("unverified_weights:{}", dir.join("model.pkl").display())
            );

            let mut pin = f.model.clone();
            pin.size += 1;
            f.catalog(json!({ "egpu": pin }));
            assert_eq!(
                f.reason(false),
                format!("size_mismatch:{}!={}", f.model.size, pin.size)
            );
            f.catalog(json!({ "egpu": { "sha256": "0".repeat(64) } }));
            assert_eq!(f.reason(false), "not_in_catalog");
            f.catalog(json!({ "egpu": f.model }));

            fs::remove_file(
                f.assets
                    .join("models")
                    .join(&f.model.sha256)
                    .join("model.hcq.json"),
            )
            .unwrap();
            assert_eq!(f.reason(false), "missing_asset:model.hcq.json");
            fs::write(
                f.assets
                    .join("models")
                    .join(&f.model.sha256)
                    .join("model.hcq.json"),
                b"{}",
            )
            .unwrap();

            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("rejected"), &f.model.sha256).unwrap();
            assert_eq!(f.reason(true), "rejected");
            fs::remove_file(dir.join("rejected")).unwrap();

            let mut onnx = f.model.clone();
            onnx.filename = "model.onnx".into();
            assert_eq!(
                bundled_check(&onnx, &f.cache, &f.assets, true)
                    .unwrap()
                    .unwrap_err(),
                "not_precompiled"
            );

            fs::write(dir.join("native-provider.json"), b"{}").unwrap();
            assert_eq!(f.reason(true), "native_provider_install");
            fs::remove_file(dir.join("native-provider.json")).unwrap();

            crate::library::mark_python_only_for_test(&f.model.sha256, None);
            assert_eq!(f.reason(true), "python_only");
        }

        #[test]
        fn publish_hard_links_the_cached_weights_before_admission() {
            let f = fixture();
            let source = f.cache.join(f.model.cache_filename());
            fs::remove_file(&source).unwrap();
            assert_eq!(
                f.reason(true),
                format!("missing_weights:{}", source.display())
            );
            fs::write(&source, DATA).unwrap();
            // The fake companions fail worker admission, after the link is in place.
            assert!(f.check(true).is_err());
            let pickle = root(&f.model, &f.cache).join("model.pkl");
            assert_eq!(
                fs::metadata(&pickle).unwrap().ino(),
                fs::metadata(&source).unwrap().ino()
            );
            assert_eq!(fs::read(&source).unwrap(), DATA);
            // Both copies stay readable for the next boot, which reuses model.pkl.
            assert!(packaged::digest_cache::verified(&pickle, &f.model).unwrap());
        }

        #[test]
        fn concurrent_boot_and_background_both_create_the_directory() {
            for _ in 0..16 {
                let f = std::sync::Arc::new(fixture());
                fs::remove_file(f.cache.join(f.model.cache_filename())).unwrap();
                let barrier = std::sync::Arc::new(std::sync::Barrier::new(4));
                let threads = (0..4)
                    .map(|_| {
                        let (f, barrier) = (f.clone(), barrier.clone());
                        std::thread::spawn(move || {
                            crate::library::set_repository_for_test(Some(f.repo.clone()));
                            barrier.wait();
                            f.check(true).map_err(|error| error.to_string())
                        })
                    })
                    .collect::<Vec<_>>();
                for thread in threads {
                    let reason = thread.join().unwrap().unwrap().unwrap_err();
                    assert!(reason.starts_with("missing_weights:"), "{reason}");
                }
                assert!(root(&f.model, &f.cache).is_dir());
            }
        }

        #[test]
        fn a_bundled_error_keeps_the_network_path_open() {
            let f = fixture();
            // An unreadable repository catalog is an error, not a skip.
            fs::write(
                f.repo
                    .join("openpilot/selfdrive/modeld/model_catalog/catalog.json"),
                b"{not json",
            )
            .unwrap();
            assert!(bundled(&f.model, &f.cache, &f.assets, true).is_err());
            assert!(bundled_or_reason(&f.model, &f.cache, &f.assets)
                .unwrap_err()
                .starts_with("error:"));
            crate::library::set_repository_for_test(None);
        }

        #[test]
        fn python_only_is_decided_before_the_bundled_assets() {
            let f = fixture();
            fs::remove_dir_all(f.assets.join("models")).unwrap();
            crate::library::mark_python_only_for_test(&f.model.sha256, None);
            assert_eq!(f.reason(true), "python_only");
        }

        #[test]
        fn corrupt_cached_weights_are_named_and_never_linked() {
            let f = fixture();
            let source = f.cache.join(f.model.cache_filename());
            let mut bad = DATA.to_vec();
            bad[0] ^= 1;
            fs::write(&source, &bad).unwrap();
            assert_eq!(
                f.reason(true),
                format!("corrupt_weights:{}", source.display())
            );
            fs::write(&source, b"short").unwrap();
            assert_eq!(
                f.reason(true),
                format!("corrupt_weights:{}", source.display())
            );
            assert!(!root(&f.model, &f.cache).join("model.pkl").exists());
        }

        #[test]
        fn a_symlinked_cache_directory_is_refused_and_not_created_through() {
            let f = fixture();
            let elsewhere = f.cache.parent().unwrap().join("elsewhere");
            fs::create_dir_all(&elsewhere).unwrap();
            std::os::unix::fs::symlink(&elsewhere, f.cache.join("precompiled")).unwrap();
            assert_eq!(
                f.reason(true),
                format!("not_directory:{}", f.cache.join("precompiled").display())
            );
            assert!(fs::read_dir(&elsewhere).unwrap().next().is_none());
        }
    }
}
