//! What a failed eGPU attempt says about the installed model.
//!
//! Only `Cause::Model` quarantines a model. A worker whose interpreter or
//! checkout cannot start says nothing about the model it never read, and the
//! next runtime commit or boot may fix it.
use super::{
    gpu_bootloader_timeout, gpu_transport_failure, gpu_unreachable, gpu_usb_link_failure,
    gpu_worker_busy, native_usb_transfer_failure, transient, usb_access_denied, Kind,
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Cause {
    /// The model package failed: checksum, checkpoint, architecture, load or output checks.
    Model,
    /// The GPU, USB link or worker lifetime failed; the same model may pass later.
    Device,
    /// The worker's interpreter or checkout failed before the model was read.
    Environment,
}

impl Cause {
    #[must_use]
    pub fn rejects(self) -> bool {
        self == Self::Model
    }
}

/// Everything recorded about one failure, as written to `last_failure.json`.
pub struct Evidence<'a> {
    pub detail: &'a str,
    pub kind: Kind,
    pub phase: &'a str,
    pub runtime_sha256: &'a str,
    pub worker: Option<&'a serde_json::Value>,
}

#[must_use]
pub fn classify(evidence: &Evidence<'_>) -> Cause {
    if environment(evidence) {
        return Cause::Environment;
    }
    let detail = evidence.detail;
    if transient(detail, evidence.kind)
        || gpu_bootloader_timeout(detail, evidence.phase)
        || gpu_worker_busy(detail)
        || gpu_transport_failure(detail)
        || native_usb_transfer_failure(detail)
        || usb_access_denied(detail)
        || gpu_unreachable(detail)
        || gpu_usb_link_failure(detail, evidence.runtime_sha256)
    {
        return Cause::Device;
    }
    Cause::Model
}

fn environment(evidence: &Evidence<'_>) -> bool {
    // Both workers mark "verify_model" before they open the model file.
    let before_model = evidence
        .worker
        .and_then(|worker| worker["stage"].as_str())
        .is_some_and(|stage| stage == "starting");
    before_model
        || python_exception(evidence.detail).is_some_and(|exception| {
            matches!(exception, PythonException::Import | PythonException::Syntax)
        })
}

/// The final exception of a Python traceback, by built-in class family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PythonException {
    /// ImportError, ModuleNotFoundError: a module the checkout needs is missing.
    Import,
    /// SyntaxError, IndentationError, TabError: checkout code cannot compile.
    Syntax,
    Other,
}

const TRACEBACK: &str = "Traceback (most recent call last):";

/// Read the exception a Python traceback ended with. Frames and source lines
/// are indented; the first unindented line after the last traceback header is
/// the exception. Text that is not a traceback yields `None`.
fn python_exception(detail: &str) -> Option<PythonException> {
    let (_, frames) = detail.rsplit_once(TRACEBACK)?;
    let line = frames
        .lines()
        .skip_while(|line| line.is_empty())
        .find(|line| !line.starts_with(char::is_whitespace))?;
    let name = line.split_once(':').map_or(line, |(name, _)| name);
    // Built-in exceptions print unqualified; a dotted name is some module's own class.
    if name.contains('.') {
        return identifier_path(name).then_some(PythonException::Other);
    }
    if !identifier(name) {
        return None;
    }
    Some(match name {
        "ImportError" | "ModuleNotFoundError" => PythonException::Import,
        "SyntaxError" | "IndentationError" | "TabError" => PythonException::Syntax,
        _ => PythonException::Other,
    })
}

fn identifier_path(name: &str) -> bool {
    name.split('.').all(identifier)
}

fn identifier(part: &str) -> bool {
    let mut chars = part.chars();
    chars
        .next()
        .is_some_and(|first| first.is_alphabetic() || first == '_')
        && chars.all(|next| next.is_alphanumeric() || next == '_')
}

#[cfg(test)]
mod tests {
    use super::super::tests::DEVICE_IMPORT_FAILURE;
    use super::*;
    use serde_json::json;

    fn cause(detail: &str, worker: Option<&serde_json::Value>) -> Cause {
        classify(&Evidence {
            detail,
            kind: Kind::Detail,
            phase: "boot_validation",
            runtime_sha256: "",
            worker,
        })
    }

    #[test]
    fn a_checkout_import_failure_is_the_environment_not_the_model() {
        assert_eq!(cause(DEVICE_IMPORT_FAILURE, None), Cause::Environment);
        let worker = json!({"pid": 53206, "wchan": "0"});
        assert_eq!(
            cause(DEVICE_IMPORT_FAILURE, Some(&worker)),
            Cause::Environment
        );
        let syntax = "Traceback (most recent call last):\n  File \"/data/openpilot/x.py\", line 3\n    def (\n        ^\nSyntaxError: invalid syntax\n";
        assert_eq!(cause(syntax, None), Cause::Environment);
    }

    #[test]
    fn a_worker_that_never_reached_the_model_is_the_environment() {
        let worker = json!({"pid": 7, "stage": "starting"});
        assert_eq!(
            cause("PermissionError: [Errno 13] /data/log", Some(&worker)),
            Cause::Environment
        );
    }

    #[test]
    fn model_defects_stay_model_defects() {
        let verify = json!({"stage": "verify_model"});
        for (detail, worker) in [
            (
                "Traceback (most recent call last):\n  File \"w.py\", line 63, in main\n    raise ValueError('precompiled PKL checksum mismatch')\nValueError: precompiled PKL checksum mismatch\n",
                Some(&verify),
            ),
            (
                "Traceback (most recent call last):\n  File \"w.py\", line 99, in main\nValueError: precompiled checkpoint mismatch\n",
                None,
            ),
            ("ValueError: precompiled GPU architecture mismatch", None),
            // An import mentioned earlier, then handled, does not excuse the final error.
            (
                "Traceback (most recent call last):\nImportError: x\n\nDuring handling of the above exception, another exception occurred:\n\nTraceback (most recent call last):\n  File \"w.py\", line 1\nValueError: wrong precompiled runtime format\n",
                None,
            ),
        ] {
            assert_eq!(cause(detail, worker), Cause::Model, "{detail}");
        }
    }

    #[test]
    fn device_failures_stay_device_failures() {
        assert_eq!(
            cause(
                "RuntimeError: libusb_bulk_transfer: input/output error",
                None
            ),
            Cause::Device
        );
        assert_eq!(
            cause(
                "previous eGPU worker is still exiting",
                Some(&json!({"stage": "verify_model"}))
            ),
            Cause::Device
        );
    }

    #[test]
    fn only_a_traceback_names_a_python_exception() {
        assert_eq!(python_exception("ModuleNotFoundError: x"), None);
        assert_eq!(
            python_exception(
                "Traceback (most recent call last):\n  File \"a\"\nmodule.sub.ImportError: x"
            ),
            Some(PythonException::Other)
        );
        assert_eq!(
            python_exception(
                "Traceback (most recent call last):\n  File \"a\"\nnot an exception line"
            ),
            None
        );
    }
}
