//! Immutable native provider data for the exact source-pinned generic model.
mod copy;
pub(super) mod digest_cache;
mod record;

use super::{assets, known_manifest, Error};
use crate::model::{Manifest, Paths};
use record::Record;
use std::{
    fs,
    path::{Path, PathBuf},
};

fn supported(model: &Manifest) -> bool {
    known_manifest(&model.sha256)
        .is_some_and(|pinned| model.size == pinned.size && model.precompiled_only())
}

pub fn seed(paths: &Paths, model: &Manifest) -> Result<bool, Error> {
    if !supported(model) {
        return Ok(false);
    }
    let Some(record) = Record::read(&paths.assets)? else {
        return Ok(false);
    };
    if record.model_sha256 != model.sha256 {
        return Ok(false);
    }
    record.package(&paths.assets)?;
    let source = record.model(&paths.assets)?;
    copy::materialize(&source, &paths.cache.join(model.cache_filename()), model)?;
    Ok(true)
}

pub fn installed(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    if !supported(model) {
        return Ok(None);
    }
    let root = cache.join("precompiled").join(&model.sha256);
    if root.join("rejected").exists() {
        return Ok(None);
    }
    let Some(record) = Record::read(&root)? else {
        return Ok(None);
    };
    if record.model_sha256 != model.sha256 || Record::read(assets)?.as_ref() != Some(&record) {
        return Err(Error::Invalid(
            "cached native provider differs from installed package".into(),
        ));
    }
    record.package(assets)?;
    record.model(assets)?;
    let path = root.join("model.pkl");
    Ok(digest_cache::verified(&path, model)?.then_some(path))
}

pub fn ensure(model: &Manifest, cache: &Path, assets: &Path) -> Result<Option<PathBuf>, Error> {
    if !supported(model) {
        return Ok(None);
    }
    let Some(record) = Record::read(assets)? else {
        return Ok(None);
    };
    if record.model_sha256 != model.sha256 {
        return Ok(None);
    }
    record.package(assets)?;
    let source = record.model(assets)?;
    let root = cache.join("precompiled").join(&model.sha256);
    if fs::read_to_string(root.join("rejected")).is_ok_and(|value| value == model.sha256) {
        if !super::failure::retry_rejection(&root, &model.sha256, &super::failure::boot_identity())
        {
            return Ok(None);
        }
        fs::remove_file(root.join("rejected"))?;
        match fs::remove_file(root.join("boot_validation.json")) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
    }
    let target = root.join("model.pkl");
    copy::materialize(&source, &target, model)?;
    record.write(&root)?;
    Ok(Some(target))
}

pub(crate) fn present(assets: &Path, model: &Manifest) -> Result<bool, Error> {
    Ok(supported(model)
        && Record::read(assets)?.is_some_and(|record| record.model_sha256 == model.sha256))
}

pub(crate) fn worker_package(model: &Path, assets: &Path) -> Result<assets::Package, Error> {
    let root = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed native model has no directory".into()))?;
    let record = Record::read(root)?
        .ok_or_else(|| Error::Invalid("installed native provider metadata missing".into()))?;
    if model.file_name() != Some(std::ffi::OsStr::new("model.pkl"))
        || Record::read(assets)?.as_ref() != Some(&record)
    {
        return Err(Error::Invalid(
            "worker native provider binding mismatch".into(),
        ));
    }
    record.model(assets)?;
    record.package(assets)
}

/// A local pickle backed by bundled companions has no Python install
/// record. Resolve its identity independently from the repository catalog.
pub(crate) fn catalog_model(path: &Path) -> Result<Option<Manifest>, Error> {
    let Some(root) = path.parent() else {
        return Ok(None);
    };
    if path.file_name() != Some("model.pkl".as_ref()) || root.join("native-provider.json").exists()
    {
        return Ok(None);
    }
    let Some(digest) = root.file_name().and_then(|v| v.to_str()) else {
        return Ok(None);
    };
    let catalog = crate::library::current()
        .catalog()
        .map_err(|e| Error::Invalid(format!("repository catalog: {e}")))?;
    let Some(entry) = catalog.values().find(|v| v["egpu"]["sha256"] == digest) else {
        return Ok(None);
    };
    if catalog
        .values()
        .any(|v| v["egpu"]["sha256"] == digest && v["egpu"]["python_only"] == true)
    {
        return Ok(None);
    }
    let model: Manifest = serde_json::from_value(entry["egpu"].clone())?;
    Ok((model.validate() && model.precompiled_only()).then_some(model))
}

pub fn identity(model: &Path) -> Result<serde_json::Value, Error> {
    let root = model
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    match fs::read(root.join("installed.json")) {
        Ok(bytes) => Ok(serde_json::from_slice(&bytes)?),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            if let Some(pin) = catalog_model(model)? {
                return Ok(
                    serde_json::json!({"kind":"native-generic-hcq","model_sha256":pin.sha256,
                    "pickle":{"sha256":pin.sha256,"size":pin.size}}),
                );
            }
            let record = Record::read(root)?.ok_or_else(|| {
                Error::Invalid("installed native provider metadata missing".into())
            })?;
            Ok(serde_json::to_value(record)?)
        }
        Err(error) => Err(error.into()),
    }
}
