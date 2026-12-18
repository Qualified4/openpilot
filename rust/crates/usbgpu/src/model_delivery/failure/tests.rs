use super::*;
use serde_json::{json, Value};

/// `last_failure.json` "error" from the device, 2026-11-30 (egpu-diagnostics-20261130.json).
pub(crate) const DEVICE_IMPORT_FAILURE: &str = "eGPU worker: carrot precompiled_worker.py (pinned tinygrad runtime)\nTraceback (most recent call last):\n  File \"/data/openpilot/openpilot/selfdrive/modeld/precompiled_worker.py\", line 206, in <module>\n    main()\n  File \"/data/openpilot/openpilot/selfdrive/modeld/precompiled_worker.py\", line 86, in main\n    from openpilot.common.swaglog import cloudlog\n  File \"/data/openpilot/openpilot/common/swaglog.py\", line 11, in <module>\n    from openpilot.system.hardware.hw import Paths\n  File \"/data/openpilot/openpilot/system/hardware/__init__.py\", line 5, in <module>\n    from openpilot.system.hardware.tici.hardware import Tici\n  File \"/data/openpilot/openpilot/system/hardware/tici/hardware.py\", line 15, in <module>\n    from openpilot.system.hardware.tici.lpa import TiciLPA\n  File \"/data/openpilot/openpilot/system/hardware/tici/lpa.py\", line 9, in <module>\n    import serial\nModuleNotFoundError: No module named 'serial'\n\n";

const DIGEST: &str = "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960";

fn install() -> (tempfile::TempDir, std::path::PathBuf) {
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path().join("precompiled").join(DIGEST);
    fs::create_dir_all(&root).unwrap();
    fs::write(
        root.join("installed.json"),
        json!({"pickle": {"sha256": DIGEST}, "runtime": {"sha256": "0".repeat(64)}}).to_string(),
    )
    .unwrap();
    fs::write(root.join("model.pkl"), b"model").unwrap();
    (directory, root)
}

/// What the code before this change left on the device: a quarantine for an import error.
fn device_quarantine(root: &Path, error: &str, stage: Option<&str>) {
    let mut worker = json!({"pid": 53206, "wchan": "0"});
    if let Some(stage) = stage {
        worker["stage"] = json!(stage);
    }
    fs::write(
        root.join("last_failure.json"),
        json!({"time": 1796036564.7964625, "phase": "boot_validation", "rejected": true,
            "pickle_sha256": DIGEST, "error": error,
            "boot_id": "05eda544-3001-4fe7-84a2-85adf06703a5", "worker": worker})
        .to_string(),
    )
    .unwrap();
    fs::write(root.join("rejected"), DIGEST).unwrap();
    fs::write(root.join("boot_validation.json"), "{}").unwrap();
}

fn saved(root: &Path) -> Value {
    serde_json::from_slice(&fs::read(root.join("last_failure.json")).unwrap()).unwrap()
}

#[test]
fn the_devices_import_failure_quarantine_lifts_at_the_next_boot() {
    let (_directory, root) = install();
    device_quarantine(&root, DEVICE_IMPORT_FAILURE, None);
    // precompiled::installed() refuses the local model while this file exists.
    assert!(root.join("rejected").exists());
    assert!(reconsider(&root).unwrap());
    assert!(!root.join("rejected").exists());
    assert!(!root.join("boot_validation.json").exists());
    let failure = saved(&root);
    assert_eq!(failure["rejected"], false);
    assert_eq!(failure["cause"], "environment");
    // The traceback stays for the diagnostic report.
    assert_eq!(failure["error"], DEVICE_IMPORT_FAILURE);
    assert_eq!(failure["worker"]["pid"], 53206);
    // Nothing left to lift.
    assert!(!reconsider(&root).unwrap());
    // The online path agrees, even within the same boot.
    device_quarantine(&root, DEVICE_IMPORT_FAILURE, None);
    assert!(retry_rejection(
        &root,
        DIGEST,
        "05eda544-3001-4fe7-84a2-85adf06703a5"
    ));
}

#[test]
fn the_same_failure_now_is_saved_without_a_quarantine() {
    let (_directory, root) = install();
    let worker = json!({"pid": 53206, "stage": "verify_model"});
    let cause = record_with_worker(
        &root.join("model.pkl"),
        DEVICE_IMPORT_FAILURE,
        Kind::Detail,
        "boot_validation",
        1.0,
        Some(&worker),
    )
    .unwrap();
    assert_eq!(cause, Cause::Environment);
    assert!(!root.join("rejected").exists());
    let failure = saved(&root);
    assert_eq!(failure["rejected"], false);
    assert_eq!(failure["cause"], "environment");
    // A worker that died before it reached the model, with no traceback at all.
    let starting = json!({"pid": 9, "stage": "starting"});
    assert_eq!(
        record_with_worker(
            &root.join("model.pkl"),
            "Fatal Python error: init_fs_encoding",
            Kind::Detail,
            "load",
            2.0,
            Some(&starting),
        )
        .unwrap(),
        Cause::Environment
    );
    assert!(!root.join("rejected").exists());
}

#[test]
fn a_real_model_defect_stays_quarantined() {
    let (_directory, root) = install();
    let checksum = "eGPU worker: carrot precompiled_worker.py (pinned tinygrad runtime)\nTraceback (most recent call last):\n  File \"/data/openpilot/openpilot/selfdrive/modeld/precompiled_worker.py\", line 63, in main\n    raise ValueError('precompiled PKL checksum mismatch')\nValueError: precompiled PKL checksum mismatch\n";
    let worker = json!({"pid": 1, "stage": "verify_model"});
    assert_eq!(
        record_with_worker(
            &root.join("model.pkl"),
            checksum,
            Kind::Detail,
            "boot_validation",
            1.0,
            Some(&worker),
        )
        .unwrap(),
        Cause::Model
    );
    assert_eq!(fs::read_to_string(root.join("rejected")).unwrap(), DIGEST);
    assert_eq!(saved(&root)["cause"], "model");
    assert!(!reconsider(&root).unwrap());
    assert!(root.join("rejected").exists());
    assert!(!retry_rejection(&root, DIGEST, "another-boot"));
    // An old-style record of the same defect (no cause, stage) also stays.
    device_quarantine(&root, checksum, Some("verify_model"));
    assert!(!reconsider(&root).unwrap());
    assert!(root.join("rejected").exists());
}

#[test]
fn a_quarantine_for_another_model_hash_is_left_alone() {
    let (_directory, root) = install();
    device_quarantine(&root, DEVICE_IMPORT_FAILURE, None);
    fs::write(root.join("rejected"), "f".repeat(64)).unwrap();
    assert!(!reconsider(&root).unwrap());
    assert!(root.join("rejected").exists());
}

#[test]
fn the_web_sees_an_environment_quarantine_and_its_reason() {
    let (_directory, root) = install();
    assert_eq!(quarantine(&root), None);
    device_quarantine(&root, DEVICE_IMPORT_FAILURE, None);
    assert_eq!(quarantine(&root), Some(Cause::Environment));
    let reason = "ModuleNotFoundError: No module named 'serial'";
    assert_eq!(environment_failure(&root, None).as_deref(), Some(reason));
    assert_eq!(
        environment_failure(&root, Some("05eda544-3001-4fe7-84a2-85adf06703a5")).as_deref(),
        Some(reason)
    );
    // A failure from another boot is history, not the current state.
    assert_eq!(environment_failure(&root, Some("another-boot")), None);
    assert_eq!(environment_failure(&root, Some("")), None);
    // Lifted at boot: no quarantine, the reason stays in the report.
    assert!(reconsider(&root).unwrap());
    assert_eq!(quarantine(&root), None);
    assert_eq!(environment_failure(&root, None).as_deref(), Some(reason));
}

#[test]
fn the_web_keeps_a_model_quarantine_blocked() {
    let (_directory, root) = install();
    let checksum = "Traceback (most recent call last):\n  File \"w.py\", line 63, in main\nValueError: precompiled PKL checksum mismatch\n";
    device_quarantine(&root, checksum, Some("verify_model"));
    assert_eq!(quarantine(&root), Some(Cause::Model));
    assert_eq!(environment_failure(&root, None), None);
    // A quarantine whose report is missing stays a model quarantine.
    fs::remove_file(root.join("last_failure.json")).unwrap();
    assert_eq!(quarantine(&root), Some(Cause::Model));
}

#[test]
fn a_native_short_usb_transfer_is_a_device_failure_for_any_runtime() {
    // BCM's runtime (f0660608) is outside the verified "AMD failed with -1"
    // list: the old diagnostic quarantined the model and blocked Python.
    for operation in [
        "HCQ USB control short transfer",
        "HCQ USB bulk short transfer",
    ] {
        let error = Error::UsbShortTransfer {
            operation,
            actual: 3,
            expected: 12,
        };
        let detail = crate::worker::diagnostic(&error);
        assert!(native_usb_transfer_failure(&detail), "{detail}");
        assert!(!detail.contains("AMD failed with"), "{detail}");
        for runtime in [
            "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf",
            "",
        ] {
            let cause = classify(&Evidence {
                detail: &detail,
                kind: Kind::Detail,
                phase: "load",
                runtime_sha256: runtime,
                worker: None,
            });
            assert_eq!(cause, Cause::Device, "{detail}");
            assert!(!cause.rejects());
        }
    }
    assert!(!native_usb_transfer_failure(
        "NativeUsbTransferError: something else"
    ));
    assert!(!native_usb_transfer_failure(
        "RuntimeError: AMD failed with -1"
    ));
}

#[test]
fn a_libusb_permission_denial_after_boot_does_not_quarantine_the_model() {
    // udev had not yet applied the eGPU node's permissions when the worker opened it.
    let (_directory, root) = install();
    let detail = "eGPU worker startup: open_usb\nRuntimeError: libusb_open: Access denied (insufficient permissions)\n";
    let worker = json!({"pid": 4242, "stage": "verify_model"});
    let cause = record_with_worker(
        &root.join("model.pkl"),
        detail,
        Kind::Detail,
        "boot_validation",
        1.0,
        Some(&worker),
    )
    .unwrap();
    assert_eq!(cause, Cause::Device);
    assert!(!cause.rejects());
    assert!(!root.join("rejected").exists());
    assert_eq!(saved(&root)["cause"], "device");
    for runtime in [
        "",
        "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf",
    ] {
        assert_eq!(
            classify(&Evidence {
                detail: "libusb_open failed: LIBUSB_ERROR_ACCESS",
                kind: Kind::Detail,
                phase: "load",
                runtime_sha256: runtime,
                worker: None,
            }),
            Cause::Device
        );
    }
}

#[test]
fn native_device_stalls_preserve_the_artifact_and_the_failure_reason() {
    let (_directory, root) = install();
    for error in [
        Error::Timeout{operation:"RLC autoload timeout".into(),milliseconds:10000,last:Some(0),expected:1},
        Error::Protocol("HCQ USB dispatcher timed out".into()),
        Error::Protocol("HCQ model signal wait timed out target=4 observed=0 SDMA RPTR=0 WPTR=4 CP RPTR=0 WPTR=4".into()),
        Error::Protocol("Wait timeout: 30000 ms target=4 observed=0".into()),
        Error::Protocol("Wait timeout: 3500 ms target=9 observed=8 SDMA RPTR=64 WPTR=64 CP RPTR=40 WPTR=44 site=synchronize".into()),
        Error::Contract("precompiled eGPU worker timed out"),
        Error::Contract("AMD:0 does not exist (0 devices available)"),
    ] {
        let cause=record_error(&root.join("model.pkl"),&error,"load",1.).unwrap();
        assert_eq!(cause,Cause::Device,"{error}");
        assert!(!root.join("rejected").exists());
        assert_eq!(saved(&root)["error"],crate::worker::diagnostic(&error));
    }
}

#[test]
fn previous_boot_device_timeout_can_revalidate_but_not_loop_in_the_same_boot() {
    let (_dir, root) = install();
    let detail = "HCQ USB dispatcher timed out";
    device_quarantine(&root, detail, Some("inference"));
    assert!(!retry_rejection(
        &root,
        DIGEST,
        "05eda544-3001-4fe7-84a2-85adf06703a5"
    ));
    assert!(retry_rejection(&root, DIGEST, "new-boot"));
    assert!(reconsider(&root).unwrap());
    assert_eq!(saved(&root)["cause"], "device");
    assert_eq!(saved(&root)["error"], detail);
    assert!(!root.join("boot_validation.json").exists());
    assert!(!root.join("rejected").exists());
}

#[test]
fn slow_inference_records_stage_times_without_quarantining_the_model() {
    let (_dir, root) = install();
    let error = Error::Worker {
        source: Box::new(Error::Protocol("slow_inference: 91.000 ms".into())),
        progress: json!({"warp_ms":73,"write_ms":1,"run_ms":4,"read_ms":13}),
    };
    assert_eq!(
        record_error(&root.join("model.pkl"), &error, "inference", 12.).unwrap(),
        Cause::Device
    );
    let failure = saved(&root);
    assert_eq!(failure["worker"], *error.worker_snapshot().unwrap());
    assert_eq!(failure["error"], "slow_inference: 91.000 ms");
    assert!(!root.join("rejected").exists());
}
