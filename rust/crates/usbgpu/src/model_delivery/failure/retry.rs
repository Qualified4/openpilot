//! A previous boot's recoverable failure permits revalidation, never a receipt.
use super::{
    classify, gpu_bootloader_timeout, gpu_transport_failure, gpu_unreachable, gpu_usb_link_failure,
    Cause, Evidence, Kind,
};
use crate::Error;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::{Read, Write},
    path::Path,
};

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
    let boot = super::boot_identity();
    let runtime = manifest(root)
        .as_ref()
        .map_or_else(String::new, |value| super::runtime_sha256(value).to_owned());
    let requested = consume_retry_request(root, &digest, &runtime, &boot);
    match cause {
        _ if requested => {}
        Cause::Environment => {}
        Cause::Device if retry_rejection(root, &digest, &boot) => {}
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

/// `egpu_rejection.py`: what a person asked for on the web, used once by the
/// installer or boot preparation of a later boot. Neither side removes a
/// rejection marker here.
const REQUEST: &str = "retry_request.json";

fn read_small(path: &Path) -> Option<Vec<u8>> {
    let mut data = Vec::new();
    fs::File::open(path)
        .ok()?
        .take(65537)
        .read_to_end(&mut data)
        .ok()?;
    (data.len() <= 65536).then_some(data)
}

/// (binding, failure) of a matching rejection.
/// Supports installed.json, native-provider.json, and bundled native models.
fn binding(root: &Path) -> Option<(Value, Value)> {
    let raw = read_small(&root.join("last_failure.json"))?;
    let failure: Value = serde_json::from_slice(&raw).ok()?;
    let manifest = manifest(root);
    let sha = match manifest.as_ref().and_then(|m| m["pickle"]["sha256"].as_str()) {
        Some(sha) => sha,
        None => failure["pickle_sha256"].as_str()?,
    };
    if sha.is_empty()
        || read_small(&root.join("rejected"))? != sha.as_bytes()
        || failure["pickle_sha256"] != sha
        || failure["rejected"] != true
    {
        return None;
    }
    let runtime_sha = manifest.as_ref().map_or("", super::runtime_sha256);
    let binding = json!({
        "pickle_sha256": sha,
        "runtime_sha256": runtime_sha,
        "failure_sha256": format!("{:x}", Sha256::digest(&raw)),
    });
    Some((binding, failure))
}

#[must_use]
pub fn rejection_status(root: &Path, current_boot: &str) -> Value {
    if !root.join("rejected").exists() {
        return json!({"blocked": false});
    }
    let mut result = json!({"blocked": true, "retry_pending": false, "can_request": false,
        "reason": "diagnostics_missing"});
    let Some((binding, failure)) = binding(root) else {
        return result;
    };
    let error = failure["error"].as_str().unwrap_or("");
    let automatic = failure["boot_id"].as_str().is_some_and(|v| !v.is_empty())
        && matches!(
            failure["phase"].as_str(),
            Some("load" | "boot_validation" | "inference")
        )
        && recorded_cause(root, &failure) == Some(Cause::Device);
    let summary = error.trim().lines().last().unwrap_or("");
    let start = summary
        .char_indices()
        .rev()
        .nth(599)
        .map_or(0, |(index, _)| index);
    result["can_request"] = json!(!current_boot.is_empty());
    result["phase"] = failure["phase"].clone();
    result["error"] = json!(&summary[start..]);
    result["reason"] = json!(if automatic {
        "device_restart_required"
    } else {
        "verification_required"
    });
    result["retry_pending"] = json!(read_small(&root.join(REQUEST))
        .and_then(|data| serde_json::from_slice::<Value>(&data).ok())
        .is_some_and(|request| request["binding"] == binding
            && request["boot_id"].as_str().is_some_and(|v| !v.is_empty())));
    result
}

pub fn request_retry(root: &Path, current_boot: &str) -> std::io::Result<()> {
    let Some((binding, _)) = binding(root) else {
        return Err(std::io::Error::other("rejection identity does not match"));
    };
    if current_boot.is_empty() {
        return Err(std::io::Error::other("current boot identity unavailable"));
    }
    let temporary = root.join("retry_request.json.tmp");
    fs::write(
        &temporary,
        json!({"binding": binding, "boot_id": current_boot}).to_string(),
    )?;
    fs::rename(temporary, root.join(REQUEST))
}

/// True once, on a later boot, for the artifacts the request was made for.
/// The request is removed before any download or GPU work.
#[must_use]
pub fn consume_retry_request(root: &Path, pickle: &str, runtime: &str, current_boot: &str) -> bool {
    let Some(request) =
        read_small(&root.join(REQUEST)).and_then(|v| serde_json::from_slice::<Value>(&v).ok())
    else {
        return false;
    };
    let Some((binding, _)) = binding(root) else {
        return false;
    };
    !current_boot.is_empty()
        && request["boot_id"]
            .as_str()
            .is_some_and(|boot| !boot.is_empty() && boot != current_boot)
        && request["binding"] == binding
        && binding["pickle_sha256"] == pickle
        && binding["runtime_sha256"] == runtime
        && fs::remove_file(root.join(REQUEST)).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_web_request_allows_one_later_boot_to_verify_again() {
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        assert_eq!(rejection_status(root, "a"), json!({"blocked": false}));
        fs::write(root.join("rejected"), "p").unwrap();
        assert_eq!(rejection_status(root, "a")["reason"], "diagnostics_missing");
        assert!(request_retry(root, "a").is_err());
        fs::write(
            root.join("installed.json"),
            r#"{"pickle":{"sha256":"p"},"runtime":{"sha256":"r"}}"#,
        )
        .unwrap();
        fs::write(
            root.join("last_failure.json"),
            r#"{"pickle_sha256":"p","rejected":true,"phase":"load","boot_id":"a","error":"x\nValueError: bad"}"#,
        )
        .unwrap();
        let status = rejection_status(root, "a");
        assert_eq!(status["reason"], "verification_required");
        assert_eq!(status["error"], "ValueError: bad");
        assert_eq!(status["can_request"], true);
        assert_eq!(status["retry_pending"], false);
        request_retry(root, "a").unwrap();
        assert_eq!(rejection_status(root, "a")["retry_pending"], true);
        assert!(!consume_retry_request(root, "p", "r", "a"), "same boot");
        assert!(!consume_retry_request(root, "p", "other", "b"));
        assert!(consume_retry_request(root, "p", "r", "b"));
        assert!(!consume_retry_request(root, "p", "r", "c"), "only once");
        assert!(root.join("rejected").exists());
    }

    #[test]
    fn bundled_model_without_installed_json_can_request_and_reconsider_retry() {
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        fs::write(root.join("rejected"), "p").unwrap();
        fs::write(root.join("boot_validation.json"), "{}").unwrap();
        fs::write(
            root.join("last_failure.json"),
            r#"{"pickle_sha256":"p","rejected":true,"phase":"load","boot_id":"prev-boot","error":"ValueError: bad"}"#,
        )
        .unwrap();
        let status = rejection_status(root, "prev-boot");
        assert_eq!(status["blocked"], true);
        assert_eq!(status["can_request"], true);
        request_retry(root, "prev-boot").unwrap();
        assert!(reconsider(root).unwrap());
        assert!(!root.join("rejected").exists());
        assert!(!root.join("boot_validation.json").exists());
        assert!(!root.join(REQUEST).exists());
    }
}
