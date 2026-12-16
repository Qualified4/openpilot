use crate::{
    model_delivery::{assets, catalog::Catalog, known_manifest, packaged, sha256, Error},
    worker::{Info, Metadata},
};
use std::{
    fs,
    path::{Path, PathBuf},
};

pub struct Artifact {
    pub assets: PathBuf,
    pub descriptor: Vec<u8>,
    pub warp: Vec<u8>,
    pub info: Info,
    pub manifest_sha256: String,
}

pub struct Binding {
    root: PathBuf,
    manifest_sha256: String,
    model_sha256: String,
}
/// The binding identity of a `python_only` catalog model: it has no native
/// companion manifest, and only carrot's precompiled_worker.py runs it.
pub const PYTHON_ONLY_MANIFEST: &str = "python-only";

impl Binding {
    pub(crate) fn from_verified_package(package: assets::Package, model_sha256: &str) -> Self {
        Self {
            root: package.root,
            manifest_sha256: package.manifest_sha256,
            model_sha256: model_sha256.into(),
        }
    }
    pub(crate) fn python_only(root: &Path, model_sha256: &str) -> Self {
        Self {
            root: root.to_path_buf(),
            manifest_sha256: PYTHON_ONLY_MANIFEST.into(),
            model_sha256: model_sha256.into(),
        }
    }
    /// Verified native HCQ companions back this binding (not `python_only`).
    #[must_use]
    pub fn native(&self) -> bool {
        self.manifest_sha256 != PYTHON_ONLY_MANIFEST
    }
    #[must_use]
    pub fn root(&self) -> &Path {
        &self.root
    }
    #[must_use]
    pub fn manifest_sha256(&self) -> &str {
        &self.manifest_sha256
    }
    /// The selected model SHA-256 this binding was checked against.
    #[must_use]
    pub fn model_sha256(&self) -> &str {
        &self.model_sha256
    }
}

struct Identity {
    digest: String,
    bytes: u64,
    package: assets::Package,
}

/// The installed catalog of a downloaded (generic or native) model, if any.
fn installed_catalog(model: &Path) -> Result<Option<Catalog>, Error> {
    let Some(directory) = model.parent() else {
        return Ok(None);
    };
    let bytes = match fs::read(directory.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.into()),
    };
    let value: serde_json::Value = serde_json::from_slice(&bytes)?;
    let (Some(digest), Some(url)) = (
        value["pickle"]["sha256"].as_str(),
        value["catalog_url"].as_str(),
    ) else {
        return Ok(None);
    };
    Catalog::parse(&bytes, digest, url).map(Some)
}

/// The repository-catalog pin of the bundled native model at `model`
/// (`precompiled/<sha>/model.pkl`, not `python_only`, no native-provider
/// install) with its validated companions, unless USBGPU_NATIVE_WORKER=0.
/// The pin and the bundled companions are the native identity: an
/// installed.json left by carrot's Python worker (older format or another
/// checkpoint) only serves that worker's fallback and never blocks native binding.
/// `None` when no native pin applies; the validation result otherwise, so a
/// caller validates the companions once and never retries them another way.
type Pinned = Option<Result<(crate::model::Manifest, assets::Package), Error>>;

fn pinned_package(model: &Path, root: &Path) -> Pinned {
    if std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|value| value == "0") {
        return None;
    }
    let pin = packaged::catalog_model(model).ok().flatten()?;
    Some(
        root.canonicalize()
            .map_err(Error::from)
            .and_then(|root| assets::validate(&root, &pin.sha256, pin.size))
            .map(|package| (pin, package)),
    )
}

/// [`pinned_package`] as a native binding for `expected`.
pub(crate) fn pinned_native(
    model: &Path,
    root: &Path,
    expected: &str,
) -> Result<Option<Binding>, Error> {
    match pinned_package(model, root) {
        None => Ok(None),
        Some(Err(error)) => Err(error),
        Some(Ok((pin, package))) => {
            Ok((pin.sha256 == expected).then(|| Binding::from_verified_package(package, expected)))
        }
    }
}

/// carrot's Python install beside `model` may serve as the fallback worker
/// only when the repository catalog pins a runtime (`runtime_sha256`) for the
/// selected model, its installed.json passes the catalog check against that
/// pin and names the selected model, and its runtime directory is the one
/// extracted for that runtime. A model without a pin (LS2) runs natively only.
pub(crate) fn python_fallback(model: &Path, expected: Option<&str>) -> bool {
    let Ok(Some(catalog)) = installed_catalog(model) else {
        return false;
    };
    if expected.is_some_and(|expected| selected_identity(&catalog, expected).is_err()) {
        return false;
    }
    let digest = expected.unwrap_or(&catalog.pickle.sha256);
    let Ok(Some(pin)) = crate::library::python_only_runtime_pin(digest) else {
        return false;
    };
    if pin.sha256 != catalog.runtime.sha256 || pin.size != catalog.runtime.size {
        return false;
    }
    let directory = format!("runtime-{}", &catalog.runtime.sha256[..16]);
    catalog.value["runtime_directory"] == directory
        && model
            .parent()
            .is_some_and(|parent| parent.join(&directory).is_dir())
}

/// The installed catalog model is generic and marked `python_only` in the
/// repository catalog (by its verified pickle hash, never by the server).
fn python_only(model: &Path) -> Result<bool, Error> {
    Ok(installed_catalog(model)?.is_some_and(|catalog| {
        catalog.generic && crate::library::python_only_model(&catalog.pickle.sha256)
    }))
}

/// installed.json must name the independently selected model, both as its
/// pickle and as its `model_sha256`; a self-consistent but different install
/// never binds.
fn selected_identity(catalog: &Catalog, expected: &str) -> Result<(), Error> {
    if catalog.pickle.sha256 != expected
        || catalog.value["model_sha256"]
            .as_str()
            .is_some_and(|digest| digest != expected)
    {
        return Err(Error::Invalid(
            "installed model differs from the selected model".into(),
        ));
    }
    Ok(())
}

fn package(model: &Path, root: &Path, pinned: Pinned) -> Result<Identity, Error> {
    match pinned {
        Some(Ok((pin, package))) => {
            return Ok(Identity {
                digest: pin.sha256,
                bytes: pin.size,
                package,
            })
        }
        Some(Err(error)) => return Err(error),
        None => {}
    }
    let directory = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    let bytes = match fs::read(directory.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            if let Some(pin) = packaged::catalog_model(model)? {
                let package = assets::validate(&root.canonicalize()?, &pin.sha256, pin.size)?;
                return Ok(Identity {
                    digest: pin.sha256,
                    bytes: pin.size,
                    package,
                });
            }
            let package = packaged::worker_package(model, root)?;
            let identity = packaged::identity(model)?;
            let digest = identity["model_sha256"]
                .as_str()
                .ok_or_else(|| Error::Invalid("native model identity missing".into()))?;
            let pinned = known_manifest(digest)
                .ok_or_else(|| Error::Invalid("native model identity unknown".into()))?;
            return Ok(Identity {
                digest: pinned.sha256,
                bytes: pinned.size,
                package,
            });
        }
        Err(error) => return Err(error.into()),
    };
    let value: serde_json::Value = serde_json::from_slice(&bytes)?;
    let digest = value["pickle"]["sha256"]
        .as_str()
        .ok_or_else(|| Error::Invalid("installed model hash missing".into()))?;
    let url = value["catalog_url"]
        .as_str()
        .ok_or_else(|| Error::Invalid("installed catalog URL missing".into()))?;
    let catalog = Catalog::parse(&bytes, digest, url)?;
    if !catalog.generic {
        return Err(Error::Invalid(
            "native comma-run-model companion/queue adapter unavailable".into(),
        ));
    }
    let root = root.canonicalize()?;
    let package = assets::validate(&root, &catalog.pickle.sha256, catalog.pickle.size)?;
    if catalog.value["model_checkpoint"] != package.checkpoint {
        return Err(Error::Invalid("precompiled checkpoint mismatch".into()));
    }
    Ok(Identity {
        digest: catalog.pickle.sha256,
        bytes: catalog.pickle.size,
        package,
    })
}

/// Bind the installed model at `model` to its asset package, checked against
/// `expected_model_sha256`: the selected model's SHA-256 from the repository
/// catalog or the boot manifest, never from installed.json itself.
///
/// # Errors
/// A model whose installed identity or file differs from the selected model,
/// or whose companions fail validation, is refused.
pub fn bind(model: &Path, root: &Path, expected_model_sha256: &str) -> Result<Binding, Error> {
    let model_sha256 = expected_model_sha256.to_owned();
    if crate::local_artifact::is_local(model) {
        let package =
            crate::local_artifact::Package::open(model, root, Some(expected_model_sha256))?;
        return Ok(Binding {
            root: package.assets,
            manifest_sha256: package.manifest_sha256,
            model_sha256,
        });
    }
    match pinned_package(model, root) {
        Some(Ok((pin, package))) => {
            if pin.sha256 != expected_model_sha256 || model.metadata()?.len() != pin.size {
                return Err(Error::Invalid(
                    "installed model differs from the selected model".into(),
                ));
            }
            return Ok(Binding::from_verified_package(
                package,
                expected_model_sha256,
            ));
        }
        Some(Err(error)) => return Err(error),
        None => {}
    }
    if python_only(model)? {
        let catalog = installed_catalog(model)?
            .ok_or_else(|| Error::Invalid("python_only model catalog missing".into()))?;
        selected_identity(&catalog, expected_model_sha256)?;
        // No native worker re-hashes a python_only pickle before it runs.
        if model.metadata()?.len() != catalog.pickle.size || sha256(model)? != expected_model_sha256
        {
            return Err(Error::Invalid("precompiled PKL checksum mismatch".into()));
        }
        return Ok(Binding {
            root: root.to_path_buf(),
            manifest_sha256: PYTHON_ONLY_MANIFEST.into(),
            model_sha256,
        });
    }
    if let Some(catalog) = installed_catalog(model)? {
        selected_identity(&catalog, expected_model_sha256)?;
    }
    let Identity {
        digest,
        bytes,
        package,
    } = package(model, root, None)?;
    if digest != expected_model_sha256 || model.metadata()?.len() != bytes {
        return Err(Error::Invalid(
            "installed model differs from the selected model".into(),
        ));
    }
    Ok(Binding {
        root: package.root,
        manifest_sha256: package.manifest_sha256,
        model_sha256,
    })
}

/// Hash the selected PKL and verify all native companions before opening a GPU.
///
/// # Errors
/// Missing/corrupt assets, a changed PKL or inconsistent catalog/metadata reject
/// the load. Adjacent unverified descriptors/firmware never override this package.
pub fn prepare(
    model: &Path,
    root: &Path,
    camera: [u32; 2],
    expected: Option<&str>,
) -> Result<Artifact, Error> {
    let pinned = pinned_package(model, root);
    if pinned.is_none() && python_only(model)? {
        return Err(Error::Invalid(
            "python_only eGPU model has no native worker; carrot's precompiled_worker.py runs it"
                .into(),
        ));
    }
    let Identity {
        digest,
        bytes,
        package,
    } = package(model, root, pinned)?;
    if expected.is_some_and(|expected| expected != package.manifest_sha256) {
        return Err(Error::Invalid(
            "native asset manifest differs from validated binding".into(),
        ));
    }
    if model.metadata()?.len() != bytes || sha256(model)? != digest {
        return Err(Error::Invalid("precompiled PKL checksum mismatch".into()));
    }
    let metadata: Metadata = serde_json::from_slice(&fs::read(&package.metadata)?)?;
    let info = Info::new(metadata, camera)?;
    Ok(Artifact {
        warp: fs::read(
            package
                .root
                .join(format!("warp-gfx1200-{}x{}.json", camera[0], camera[1])),
        )?,
        assets: package.root,
        descriptor: fs::read(package.descriptor)?,
        info,
        manifest_sha256: package.manifest_sha256,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model_delivery::sha256_bytes;
    use serde_json::json;

    /// An installed generic catalog model and an asset root without companions.
    fn install(dir: &Path) -> (PathBuf, PathBuf, String) {
        let pickle = b"python-only-pickle";
        let digest = sha256_bytes(pickle);
        let runtime = "0".repeat(64);
        let root = dir.join("precompiled").join(&digest);
        fs::create_dir_all(root.join(format!("runtime-{}", &runtime[..16]))).unwrap();
        fs::write(root.join("model.pkl"), pickle).unwrap();
        let installed = json!({
            "catalog_url": "https://github.com/Qualified4/openpilot/releases/download/egpu-ft2-v1/precompiled.json",
            "format": "comma-generic-onnx", "protocol": 1, "model_sha256": digest,
            "serialization": "persistent-buffer-v1",
            "gpu_arch": "gfx1200", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "big_driving_tinygrad.pkl", "size": pickle.len(), "sha256": digest},
            "runtime": {"url": "precompiled-runtime.tar.gz", "size": 1, "sha256": runtime},
            "runtime_directory": format!("runtime-{}", &runtime[..16]),
        });
        fs::write(root.join("installed.json"), installed.to_string()).unwrap();
        let assets = dir.join("assets");
        fs::create_dir_all(&assets).unwrap();
        (root.join("model.pkl"), assets, digest)
    }

    fn mark_python_only(digest: &str) {
        crate::library::mark_python_only_for_test(digest, Some((&"0".repeat(64), 1)));
    }

    #[test]
    fn python_only_model_binds_for_the_python_worker_and_the_native_worker_refuses_it() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        mark_python_only(&digest);
        let binding = bind(&model, &assets, &digest).unwrap();
        assert_eq!(binding.manifest_sha256(), PYTHON_ONLY_MANIFEST);
        assert_eq!(binding.model_sha256(), digest);
        assert_eq!(binding.root(), assets);
        let refused = prepare(&model, &assets, [1344, 760], None).err().unwrap();
        assert!(refused.to_string().contains("python_only"), "{refused}");
    }

    #[test]
    fn an_unmarked_model_still_needs_its_native_companions() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        assert!(bind(&model, &assets, &digest).is_err());
        let refused = prepare(&model, &assets, [1344, 760], None).err().unwrap();
        assert!(!refused.to_string().contains("python_only"), "{refused}");
    }

    #[test]
    fn python_only_is_read_from_the_repository_catalog_not_the_server() {
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let library = crate::library::Library::for_runtime(&repo);
        assert!(
            library.python_only("5235c4f41e4066fb78a56c827fd819dee16838c5d235396e6f862dd7eb574cf1")
        );
        for (key, entry) in library.available().unwrap() {
            let digest = entry["egpu"]["sha256"].as_str().unwrap();
            let python_only = ["fairy-tale-1-1", "fairy-tale-2"];
            assert_eq!(
                library.python_only(digest),
                python_only.contains(&key.as_str()),
                "{key}"
            );
        }
        // A server-side flag in the installed catalog is ignored.
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        let path = model.with_file_name("installed.json");
        let mut value: serde_json::Value =
            serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        value["python_only"] = json!(true);
        fs::write(&path, value.to_string()).unwrap();
        assert!(bind(&model, &assets, &digest).is_err());
    }

    /// Rewrite the install as another self-consistent python_only model.
    fn reinstall_as(model: &Path, pickle: &[u8]) -> String {
        let digest = sha256_bytes(pickle);
        fs::write(model, pickle).unwrap();
        let path = model.with_file_name("installed.json");
        let mut value: serde_json::Value =
            serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        value["model_sha256"] = json!(digest);
        value["pickle"]["sha256"] = json!(digest);
        value["pickle"]["size"] = json!(pickle.len());
        fs::write(&path, value.to_string()).unwrap();
        digest
    }

    #[test]
    fn a_self_consistent_install_of_another_model_does_not_bind_to_the_selection() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, selected) = install(dir.path());
        mark_python_only(&selected);
        let other = reinstall_as(&model, b"another-python-only-pickle");
        mark_python_only(&other);
        // installed.json and the PKL agree with each other, not with the selection.
        assert!(bind(&model, &assets, &other).is_ok());
        let refused = bind(&model, &assets, &selected).err().unwrap();
        assert!(refused.to_string().contains("selected model"), "{refused}");
    }

    #[test]
    fn an_installed_python_only_model_with_an_unpinned_runtime_does_not_bind() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        crate::library::mark_python_only_for_test(&digest, Some((&"1".repeat(64), 1)));
        let refused = bind(&model, &assets, &digest).err().unwrap();
        assert!(refused.to_string().contains("repository pin"), "{refused}");
    }

    #[test]
    fn a_python_only_pickle_that_differs_from_its_install_does_not_bind() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        mark_python_only(&digest);
        fs::write(&model, b"python-only-pickle-changed").unwrap();
        let refused = bind(&model, &assets, &digest).err().unwrap();
        assert!(refused.to_string().contains("checksum"), "{refused}");
    }
}
