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
fn package(catalog: &Catalog, assets: &Path) -> Result<Binding, Error> {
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
    let pkg = match package(&catalog, assets) {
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

fn bundled_candidate(model: &Manifest, dir: &Path, assets: &Path) -> Result<bool, Error> {
    let companions = assets.join("models").join(&model.sha256);
    Ok(model.precompiled_only()
        && !dir.join("rejected").exists()
        && !std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|v| v == "0")
        && ["manifest.json", "model.hcq.json", "model.hcq-meta.json"]
            .iter()
            .all(|file| companions.join(file).is_file())
        && packaged::catalog_model(&dir.join("model.pkl"))?
            .is_some_and(|pin| pin.size == model.size))
}

/// A fully installed Python fallback is optional for catalog-pinned native
/// models. Keep rejection, pickle integrity, and worker admission mandatory.
pub(super) fn bundled(
    model: &Manifest,
    cache: &Path,
    assets: &Path,
    publish: bool,
) -> Result<Option<PathBuf>, Error> {
    let dir = root(model, cache);
    let path = dir.join("model.pkl");
    if !bundled_candidate(model, &dir, assets)? {
        return Ok(None);
    }
    for parent in [cache.join("precompiled"), dir] {
        if publish && !parent.try_exists()? {
            fs::create_dir(&parent)?;
        }
        if !parent.symlink_metadata().is_ok_and(|meta| meta.is_dir()) {
            return Ok(None);
        }
    }
    if !packaged::digest_cache::verified(&path, model)? {
        if !publish {
            return Ok(None);
        }
        let source = cache.join(model.cache_filename());
        if !super::state::link_verified(&source, &path, model, &mut |_| Ok(()))? {
            return Ok(None);
        }
    }
    let binding = crate::worker_artifact::bind(&path, assets, &model.sha256)?;
    Ok(binding.native().then_some(path))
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
    package(&catalog, assets)?;
    Ok(Some(path))
}

/// `installed` without checksumming the native companions: the files ccnc-hda1's
/// precompiled_model.installed() looks at. For status shown every few seconds; loading still uses `installed`.
pub fn listed(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    let root = root(model, cache);
    if bundled_candidate(model, &root, assets)?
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
    let pkg = match package(&catalog, assets) {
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
}
