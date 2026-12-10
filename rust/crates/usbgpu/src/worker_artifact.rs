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
}
/// The binding identity of a `python_only` catalog model: it has no native
/// companion manifest, and only carrot's precompiled_worker.py runs it.
pub const PYTHON_ONLY_MANIFEST: &str = "python-only";

impl Binding {
    pub(crate) fn from_verified_package(package: assets::Package) -> Self {
        Self {
            root: package.root,
            manifest_sha256: package.manifest_sha256,
        }
    }
    pub(crate) fn python_only(root: &Path) -> Self {
        Self {
            root: root.to_path_buf(),
            manifest_sha256: PYTHON_ONLY_MANIFEST.into(),
        }
    }
    #[must_use]
    pub fn root(&self) -> &Path {
        &self.root
    }
    #[must_use]
    pub fn manifest_sha256(&self) -> &str {
        &self.manifest_sha256
    }
}

struct Identity {
    digest: String,
    bytes: u64,
    package: assets::Package,
}

/// The installed catalog model is generic and marked `python_only` in the
/// repository catalog (by its verified pickle hash, never by the server).
fn python_only(model: &Path) -> Result<bool, Error> {
    let Some(directory) = model.parent() else {
        return Ok(false);
    };
    let bytes = match fs::read(directory.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(false),
        Err(error) => return Err(error.into()),
    };
    let value: serde_json::Value = serde_json::from_slice(&bytes)?;
    let (Some(digest), Some(url)) = (
        value["pickle"]["sha256"].as_str(),
        value["catalog_url"].as_str(),
    ) else {
        return Ok(false);
    };
    let catalog = Catalog::parse(&bytes, digest, url)?;
    Ok(catalog.generic && crate::library::python_only_model(&catalog.pickle.sha256))
}

fn package(model: &Path, root: &Path) -> Result<Identity, Error> {
    let directory = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    let bytes = match fs::read(directory.join("installed.json")) {
        Ok(bytes) => bytes,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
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

pub fn bind(model: &Path, root: &Path) -> Result<Binding, Error> {
    if crate::local_artifact::is_local(model) {
        let package = crate::local_artifact::Package::open(model, root, None)?;
        return Ok(Binding {
            root: package.assets,
            manifest_sha256: package.manifest_sha256,
        });
    }
    if python_only(model)? {
        return Ok(Binding::python_only(root));
    }
    let Identity { package, .. } = package(model, root)?;
    Ok(Binding {
        root: package.root,
        manifest_sha256: package.manifest_sha256,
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
    if python_only(model)? {
        return Err(Error::Invalid(
            "python_only eGPU model has no native worker; carrot's precompiled_worker.py runs it"
                .into(),
        ));
    }
    let Identity {
        digest,
        bytes,
        package,
    } = package(model, root)?;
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
        crate::library::TEST_PYTHON_ONLY.with(|marked| marked.borrow_mut().push(digest.into()));
    }

    #[test]
    fn python_only_model_binds_for_the_python_worker_and_the_native_worker_refuses_it() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, digest) = install(dir.path());
        mark_python_only(&digest);
        let binding = bind(&model, &assets).unwrap();
        assert_eq!(binding.manifest_sha256(), PYTHON_ONLY_MANIFEST);
        assert_eq!(binding.root(), assets);
        let refused = prepare(&model, &assets, [1344, 760], None).err().unwrap();
        assert!(refused.to_string().contains("python_only"), "{refused}");
    }

    #[test]
    fn an_unmarked_model_still_needs_its_native_companions() {
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, _) = install(dir.path());
        assert!(bind(&model, &assets).is_err());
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
            assert_eq!(library.python_only(digest), key == "fairy-tale-2", "{key}");
        }
        // A server-side flag in the installed catalog is ignored.
        let dir = tempfile::tempdir().unwrap();
        let (model, assets, _) = install(dir.path());
        let path = model.with_file_name("installed.json");
        let mut value: serde_json::Value =
            serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        value["python_only"] = json!(true);
        fs::write(&path, value.to_string()).unwrap();
        assert!(bind(&model, &assets).is_err());
    }
}
