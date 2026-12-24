//! Source terminal exception grammar. Mentions earlier in a traceback never qualify.
// Match the source's latched +/-1 USB meaning for these exact pinned runtimes.
// Unknown runtimes remain numerical failures.
const VERIFIED_USB_RUNTIMES: [&str; 3] = [
    "90970e01f2ba70d553294c0f9d5c6fe1678827f750705cab679a7b19b7bcb0b2",
    "c7c58622652231359ecea1a4253b63e157d002242bf596ede1b853f941f937ac",
    "96c6ecc92fe5085096cddb4a0683e10d5ed5c8693184af301cd5f21753acf2dd",
];

fn terminal(detail: &str) -> &str {
    detail.trim_end().rsplit('\n').next().unwrap_or("")
}
fn runtime_terminal(detail: &str) -> &str {
    terminal(detail)
        .strip_prefix("RuntimeError: ")
        .unwrap_or(terminal(detail))
}
fn decimal(value: &str) -> bool {
    !value.is_empty() && value.bytes().all(|v| v.is_ascii_digit())
}

#[must_use]
pub fn gpu_bootloader_timeout(detail: &str, phase: &str) -> bool {
    if !matches!(phase, "load" | "boot_validation") {
        return false;
    }
    let Some(tail) = terminal(detail).strip_prefix("TimeoutError: BL not ready. Timed out after ")
    else {
        return false;
    };
    let Some((ms, condition)) = tail.split_once(" ms, condition not met: ") else {
        return false;
    };
    let Some((actual, expected)) = condition.split_once(" != ") else {
        return false;
    };
    decimal(ms) && decimal(actual) && decimal(expected)
}

/// The GPU stopped answering PCIe requests through the USB bridge: tinygrad
/// reports Unsupported Request as "target might not be reachable". On the
/// IONIQ 9 (comma four) VRAM and MMIO reads both failed right after 640 MiB
/// of weights were written, i.e. the device dropped off, not a model defect.
/// Retried later instead of quarantining the model.
#[must_use]
pub fn gpu_unreachable(detail: &str) -> bool {
    let line = runtime_terminal(detail);
    line.starts_with("TLP completion status: Unsupported Request")
        || line.starts_with("TLP completion status: Completer Abort")
        || line.starts_with("TLP error after retries")
}

#[must_use]
pub fn gpu_worker_busy(detail: &str) -> bool {
    matches!(
        runtime_terminal(detail),
        "previous eGPU worker is still exiting" | "native eGPU load already running"
    )
}

#[must_use]
pub fn gpu_transport_failure(detail: &str) -> bool {
    let lower = terminal(detail).to_ascii_lowercase();
    let line = lower.strip_prefix("runtimeerror: ").unwrap_or(&lower);
    let Some((operation, error)) = line.split_once(": ") else {
        return false;
    };
    let operation_matches = matches!(
        operation,
        "libusb_control_transfer"
            | "libusb_bulk_transfer"
            | "libusb_interrupt_transfer"
            | "libusb_get_device_list"
            | "libusb_get_device_descriptor"
            | "libusb_open"
            | "libusb_claim_interface"
    ) || operation
        .strip_prefix("bulk out 0x")
        .or_else(|| operation.strip_prefix("bulk in 0x"))
        .and_then(|tail| tail.strip_suffix(" failed"))
        .is_some_and(|address| {
            !address.is_empty() && address.bytes().all(|v| v.is_ascii_hexdigit())
        });
    operation_matches
        && matches!(
            error,
            "no such device (it may have been disconnected)"
                | "input/output error"
                | "operation timed out"
                | "pipe error"
                | "resource busy"
                | "system call interrupted"
                | "system call interrupted (perhaps due to signal)"
        )
}

/// libusb refused to open the eGPU: `LIBUSB_ERROR_ACCESS`, printed as
/// "Access denied (insufficient permissions)". Right after boot udev may not
/// have applied the device node's permissions yet; the model was never read.
#[must_use]
pub fn usb_access_denied(detail: &str) -> bool {
    let line = terminal(detail).to_ascii_lowercase();
    let line = line.strip_prefix("runtimeerror: ").unwrap_or(&line);
    line.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .any(|token| token == "libusb_error_access")
        || line.strip_prefix("libusb_open").is_some_and(|rest| {
            rest.starts_with([':', ' '])
                && (rest.contains("access denied") || rest.contains("insufficient permissions"))
        })
}

/// The native worker hashed the model file before the upload and it is not the
/// selected one (`VerifiedPkl`).
#[must_use]
pub fn artifact_damaged(detail: &str) -> bool {
    detail.contains("HCQ artifact digest mismatch") || detail.contains("HCQ artifact size mismatch")
}

/// Device waits from the native register, HCQ dispatcher and queue paths.
#[must_use]
pub fn native_gpu_timeout(detail: &str) -> bool {
    let line = runtime_terminal(detail);
    line.starts_with("NativeGpuTimeout: ")
        || line == "HCQ USB dispatcher timed out"
        || line.starts_with("HCQ model signal wait timed out target=")
        || (line.starts_with("Wait timeout: ") && line.contains(" ms target="))
}

/// The Rust native worker's short USB transfer: the link, never the model.
#[must_use]
pub fn native_usb_transfer_failure(detail: &str) -> bool {
    terminal(detail)
        .strip_prefix(crate::worker::NATIVE_USB_TRANSFER)
        .and_then(|rest| rest.strip_prefix(": HCQ USB "))
        .is_some_and(|rest| {
            rest.starts_with("control short transfer (")
                || rest.starts_with("bulk short transfer (")
        })
}

#[must_use]
pub fn gpu_usb_link_failure(detail: &str, runtime_sha256: &str) -> bool {
    if !VERIFIED_USB_RUNTIMES.contains(&runtime_sha256) {
        return false;
    }
    let Some((device, code)) = runtime_terminal(detail).split_once(" failed with ") else {
        return false;
    };
    matches!(code, "-1" | "1")
        && (device == "AMD" || device.strip_prefix("AMD:").is_some_and(decimal))
}

#[cfg(test)]
mod tests {
    use super::{gpu_unreachable, usb_access_denied};

    #[test]
    fn a_libusb_permission_denial_is_a_usb_access_failure() {
        for detail in [
            "eGPU worker startup: open_usb\nRuntimeError: libusb_open: Access denied (insufficient permissions)\n",
            "libusb_open: Access denied (insufficient permissions)",
            "RuntimeError: libusb_open failed: LIBUSB_ERROR_ACCESS",
        ] {
            assert!(usb_access_denied(detail), "{detail}");
        }
        for detail in [
            "PermissionError: [Errno 13] Permission denied: '/data/log'",
            "ValueError: access denied to model weights",
            // Only the terminal line counts.
            "libusb_open: Access denied (insufficient permissions)\nValueError: precompiled PKL checksum mismatch",
            // A plain file error that merely names libusb.
            "Access denied: /tmp/libusb.log",
            "PermissionError: [Errno 13] Access denied: '/data/libusb_open.log'",
            "RuntimeError: libusb_error_access_log: no such file",
        ] {
            assert!(!usb_access_denied(detail), "{detail}");
        }
    }

    #[test]
    fn an_unreachable_gpu_is_not_a_model_defect() {
        // Worker output from the IONIQ 9 (comma four, Light Speed 2), 2026-11-20.
        let detail = "eGPU worker startup: bind_model\neGPU worker startup: prepare_runtime\n\
            usbgpu AMD finalization failed: TLP completion status: Unsupported Request: 0x10004b80\n\
            TLP completion status: Unsupported Request: 0x80298000c\n";
        assert!(gpu_unreachable(detail));
        assert!(gpu_unreachable(
            "TLP error after retries: ret_status=1, address=0x10000000"
        ));
        // Only the terminal line counts; a numerical failure stays a model failure.
        assert!(!gpu_unreachable(
            "TLP completion status: Unsupported Request: 0x1\nnon-finite model output"
        ));
    }
}
