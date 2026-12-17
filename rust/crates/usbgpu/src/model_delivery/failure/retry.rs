//! A previous boot's recoverable failure permits revalidation, never a receipt.
use super::{
    classify, gpu_bootloader_timeout, gpu_transport_failure, gpu_unreachable, gpu_usb_link_failure,
    Cause, Evidence, Kind,
};
use crate::Error;
use serde_json::Value;
use std::{fs, io::Write, path::Path};

fn last_failure(root: &Path) -> Option<Value> {
    fs::read(root.join("last_failure.json"))
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok())
}

fn manifest(root: &Path) -> Option<Value> {
    fs::read(root.join("installed.json"))
        .or_else(|error| {
            if error.kind() == std::io::ErrorKind::NotFound {
                fs::read(root.join("native-provider.json"))
            } else {
                Err(error)
            }
        })
        .ok()
        .and_then(|v| serde_json::from_slice::<Value>(&v).ok())
}

/// Judge a saved failure again with the current rules, whatever cause it was saved with.
fn recorded_cause(root: &Path, failure: &Value) -> Option<Cause> {
    let manifest = manifest(root);
    Some(classify(&Evidence {
        detail: failure["error"].as_str()?,
        kind: Kind::Detail,
        phase: failure["phase"].as_str().unwrap_or(""),
        runtime_sha256: manifest.as_ref().map_or("", super::runtime_sha256),
        worker: failure.get("worker"),
    }))
}

fn remove(path: &Path) -> Result<(), Error> {
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(error.into()),
    }
}

/// Revalidate legacy environment failures and previous-boot device failures.
/// Needs no network: boot preparation calls this before it looks for the installed model.
/// Quarantines saved before failures had causes (an import error from a checkout
/// without pyserial, 2026-11-30) are judged again from their saved traceback.
pub fn reconsider(root: &Path) -> Result<bool, Error> {
    let digest = match fs::read_to_string(root.join("rejected")) {
        Ok(digest) => digest,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(false),
        Err(error) => return Err(error.into()),
    };
    let Some(mut failure) = last_failure(root) else {
        return Ok(false);
    };
    if failure["rejected"] != true || failure["pickle_sha256"] != digest.as_str() {
        return Ok(false);
    }
    let Some(cause) = recorded_cause(root, &failure) else {
        return Ok(false);
    };
    match cause {
        Cause::Environment => {}
        Cause::Device if retry_rejection(root, &digest, &super::boot_identity()) => {}
        _ => return Ok(false),
    }
    // The quarantine goes first: an interrupted lift must not leave it in place.
    remove(&root.join("rejected"))?;
    remove(&root.join("boot_validation.json"))?;
    failure["rejected"] = Value::Bool(false);
    failure["cause"] = serde_json::to_value(cause)?;
    let mut staging = tempfile::Builder::new()
        .prefix(".failure-")
        .tempfile_in(root)?;
    serde_json::to_writer(&mut staging, &failure)?;
    staging.flush()?;
    staging
        .persist(root.join("last_failure.json"))
        .map_err(|error| error.error)?;
    Ok(true)
}

/// What an installed model's quarantine rests on, judged as boot preparation judges it.
/// `None` when there is no quarantine; a quarantine without a matching saved failure is `Model`.
#[must_use]
pub fn quarantine(root: &Path) -> Option<Cause> {
    let digest = fs::read_to_string(root.join("rejected")).ok()?;
    Some(match last_failure(root) {
        Some(failure)
            if failure["rejected"] == true && failure["pickle_sha256"] == digest.as_str() =>
        {
            recorded_cause(root, &failure).unwrap_or(Cause::Model)
        }
        _ => Cause::Model,
    })
}

/// The last line of the saved failure when the worker's environment caused it,
/// limited to failures of `boot` when given. The web shows it as the reason.
#[must_use]
pub fn environment_failure(root: &Path, boot: Option<&str>) -> Option<String> {
    let failure = last_failure(root)?;
    if boot.is_some_and(|boot| boot.is_empty() || failure["boot_id"] != boot) {
        return None;
    }
    if recorded_cause(root, &failure)? != Cause::Environment {
        return None;
    }
    let line = failure["error"]
        .as_str()?
        .lines()
        .map(str::trim)
        .rfind(|line| !line.is_empty())?;
    Some(line.chars().take(200).collect())
}

#[must_use]
pub fn retry_rejection(root: &Path, digest: &str, current_boot: &str) -> bool {
    let Some(failure) = last_failure(root) else {
        return false;
    };
    if failure["rejected"] == true
        && failure["pickle_sha256"] == digest
        && recorded_cause(root, &failure) == Some(Cause::Environment)
    {
        return true;
    }
    let phase = failure["phase"].as_str().unwrap_or("");
    let boot = failure["boot_id"].as_str().unwrap_or("");
    let Some(detail) = failure["error"].as_str() else {
        return false;
    };
    if failure["rejected"] != true
        || failure["pickle_sha256"] != digest
        || !matches!(phase, "load" | "boot_validation" | "inference")
        || boot.is_empty()
        || current_boot.is_empty()
        || boot == current_boot
    {
        return false;
    }
    // An unreachable GPU (TLP Unsupported Request) was recorded as a model
    // defect before b88eed0c7; lift those quarantines on the next boot too.
    if super::native_gpu_timeout(detail)
        || super::native_usb_transfer_failure(detail)
        || super::usb_access_denied(detail)
        || super::pcie_not_ready(detail)
        || gpu_transport_failure(detail)
        || gpu_bootloader_timeout(detail, phase)
        || gpu_unreachable(detail)
    {
        return true;
    }
    let manifest = manifest(root);
    if manifest.as_ref().is_some_and(|v| {
        v["pickle"]["sha256"] == digest
            && gpu_usb_link_failure(
                detail,
                v["runtime"]["sha256"]
                    .as_str()
                    .or_else(|| v["runtime_archive_sha256"].as_str())
                    .unwrap_or(""),
            )
    }) {
        return true;
    }
    if phase != "inference" {
        return false;
    }
    let terminal = detail.trim_end().rsplit('\n').next().unwrap_or("");
    if matches!(
        terminal,
        "ValueError: invalid precompiled model output"
            | "ValueError: non-finite model output"
            | "non-finite model output"
    ) {
        return true;
    }
    let Some((name, message)) = terminal.split_once(": ") else {
        return false;
    };
    let mut parts = name.split('.').peekable();
    while let Some(part) = parts.next() {
        if parts.peek().is_none() {
            return !message.is_empty()
                && matches!(part, "NonFiniteModelOutput" | "RepeatedInvalidModelOutput");
        }
        let mut chars = part.chars();
        if !chars
            .next()
            .is_some_and(|v| v.is_ascii_alphabetic() || v == '_')
            || !chars.all(|v| v.is_alphanumeric() || v == '_')
        {
            return false;
        }
    }
    false
}
