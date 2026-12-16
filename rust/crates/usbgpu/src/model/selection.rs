//! Current source selection is independent of downloaded historical artifacts.
use super::{Manifest, Paths};
use serde_json::Value;
fn allowed(active: &Manifest, url: &str, state: Option<&Value>, failed: bool) -> bool {
    if failed {
        return false;
    }
    let pinned = crate::library::current().catalog_manifest(url).or_else(|| {
        (url == super::DEFAULT_MANIFEST_URL).then(crate::model_delivery::pinned_manifest)
    });
    if let Some(selected) = pinned {
        active.sha256 == selected.sha256
            && active.size == selected.size
            && active.filename == selected.filename
    } else {
        state
            .and_then(|value| value.get("manifest_url"))
            .and_then(Value::as_str)
            == Some(url)
    }
}
pub fn selected_manifest(paths: &Paths) -> Option<Manifest> {
    select(paths, super::active_manifest(paths)?)
}

/// The selected model whose cached pickle is present but no longer has its
/// size (truncated, or overwritten through a hard link to the installed
/// model.pkl): [`selected_manifest`] then has no selection, yet the model is
/// damaged rather than absent.
pub fn selected_damaged(paths: &Paths) -> Option<Manifest> {
    if selected_manifest(paths).is_some() {
        return None;
    }
    let active = super::active_record(paths)?;
    let cached = paths.cache.join(active.cache_filename());
    cached
        .symlink_metadata()
        .is_ok_and(|meta| !meta.is_file() || meta.len() != active.size)
        .then_some(())?;
    select(paths, active)
}

fn select(paths: &Paths, active: Manifest) -> Option<Manifest> {
    let failed =
        std::env::var_os("CARROT_BIG_MODEL_STARTUP_FAILED").is_some_and(|value| value == "1");
    if failed {
        return None;
    }
    let url = match std::env::var("CARROT_BIG_MODEL_MANIFEST") {
        Ok(value) => value,
        Err(std::env::VarError::NotPresent) => crate::library::current()
            .selected_manifest_url()
            .unwrap_or_else(|| super::DEFAULT_MANIFEST_URL.into()),
        Err(_) => return None,
    };
    allowed(
        &active,
        &url,
        super::json(&paths.cache.join("state.json")).as_ref(),
        failed,
    )
    .then_some(active)
}
