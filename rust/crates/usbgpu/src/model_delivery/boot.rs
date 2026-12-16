//! Optional precompiled boot preparation; failures preserve internal-model startup.
mod runner;
use super::{
    failure, precompiled, presence, smoke,
    status::{self, Phase, Values},
    validation, Error,
};
use crate::model::{self, Manifest, Paths};
use runner::Failed;
use std::{
    io::Write,
    path::{Path, PathBuf},
    sync::atomic::AtomicBool,
};

pub struct Config {
    pub paths: Paths,
    pub devices: PathBuf,
    pub identity_root: PathBuf,
    pub runner: PathBuf,
    pub worker: PathBuf,
}

fn write(config: &Config, model: &Manifest, phase: Phase, detail: &str) -> Result<(), Error> {
    status::write(
        &config.paths.cache,
        phase,
        Values {
            model: Some(model),
            downloaded: Some(model.size),
            detail: Some(detail),
        },
        smoke::wall_time()?,
        None,
    )?;
    Ok(())
}

fn compute_provider_key(
    config: &Config,
    path: &Path,
    binding: &crate::worker_artifact::Binding,
) -> (Vec<[u32; 2]>, Option<String>) {
    let device = validation::Device::read(&config.identity_root);
    let cameras = device.as_ref().map_or_else(
        |_| validation::cameras(""),
        |device| validation::cameras(&device.device),
    );
    let key = device.and_then(|device| {
        validation::key(
            path,
            &device,
            &validation::Provider {
                worker: &config.worker,
                runner: &config.runner,
                manifest_sha256: binding.manifest_sha256(),
            },
        )
    });
    let key = match key {
        Ok(key) => key,
        Err(error) => {
            eprintln!("Precompiled validation identity unavailable: {error}");
            None
        }
    };
    (cameras, key)
}

enum GenericAttempt {
    Ready,
    Failed(Failed),
    NeedsRedownload(Error),
}

fn verify_generic_artifacts(
    path: &Path,
    catalog: &super::catalog::Catalog,
) -> Result<(validation::FileStamp, validation::FileStamp), Error> {
    let root = path
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    let pickle =
        validation::verify_and_stamp(path, "pickle", &catalog.pickle.sha256, catalog.pickle.size)?;
    let runtime = validation::verify_and_stamp(
        &root.join("runtime.tar.gz"),
        "runtime",
        &catalog.runtime.sha256,
        catalog.runtime.size,
    )?;
    Ok((pickle, runtime))
}

fn installed_attempt_generic(
    config: &Config,
    model: &Manifest,
    verified: &precompiled::BootVerified,
    allow_redownload: bool,
    cancelled: &AtomicBool,
) -> Result<GenericAttempt, Error> {
    let path = &verified.path;
    let catalog = &verified.catalog;
    let binding = &verified.binding;
    let root = path
        .parent()
        .ok_or_else(|| Error::Invalid("installed model has no directory".into()))?;
    let (cameras, key) = compute_provider_key(config, path, binding);
    let cache_hit = validation::cached_generic(path, catalog, key.as_deref());
    if presence::present(&config.devices) {
        if cache_hit {
            writeln!(
                std::io::stdout().lock(),
                "Reusing successful precompiled eGPU validation for this device/runtime"
            )?;
        } else {
            let attempt_started = smoke::wall_time()?;
            let (pickle_stamp, runtime_stamp) = match verify_generic_artifacts(path, catalog) {
                Ok(stamps) => stamps,
                Err(error) => {
                    let _ = validation::invalidate(root);
                    if allow_redownload {
                        return Ok(GenericAttempt::NeedsRedownload(error));
                    }
                    return Err(error);
                }
            };
            if let Some(failed) = runner::validate(config, path, &cameras, binding, cancelled)? {
                return Ok(GenericAttempt::Failed(failed));
            }
            if model::selected_manifest(&config.paths)
                .is_some_and(|selected| selected.sha256 == model.sha256)
            {
                match validation::save_generic(
                    path,
                    catalog,
                    key.as_deref(),
                    &pickle_stamp,
                    &runtime_stamp,
                    attempt_started,
                ) {
                    Ok(()) => {}
                    Err(Error::Io(error)) => {
                        eprintln!("Could not cache successful precompiled validation: {error}");
                    }
                    Err(error) => return Err(error),
                }
            }
        }
    } else if !cache_hit {
        if let Err(error) = verify_generic_artifacts(path, catalog) {
            let _ = validation::invalidate(root);
            if allow_redownload {
                return Ok(GenericAttempt::NeedsRedownload(error));
            }
            return Err(error);
        }
    }
    write(
        config,
        model,
        Phase::Compiled,
        "downloaded precompiled model",
    )?;
    writeln!(
        std::io::stdout().lock(),
        "Using precompiled eGPU model without SCons compilation: {}",
        path.display()
    )?;
    Ok(GenericAttempt::Ready)
}

fn installed_attempt(
    config: &Config,
    model: &Manifest,
    path: &Path,
    cancelled: &AtomicBool,
) -> Result<Option<Failed>, Error> {
    if presence::present(&config.devices) {
        let binding = crate::worker_artifact::bind(path, &config.paths.assets, &model.sha256)?;
        let (cameras, key) = compute_provider_key(config, path, &binding);
        if validation::cached(path, key.as_deref()) {
            writeln!(
                std::io::stdout().lock(),
                "Reusing successful precompiled eGPU validation for this device/runtime"
            )?;
        } else {
            if let Some(failed) = runner::validate(config, path, &cameras, &binding, cancelled)? {
                return Ok(Some(failed));
            }
            match validation::save(path, key.as_deref()) {
                Ok(()) => {}
                Err(Error::Io(error)) => {
                    eprintln!("Could not cache successful precompiled validation: {error}");
                }
                Err(error) => return Err(error),
            }
        }
    }
    write(
        config,
        model,
        Phase::Compiled,
        if crate::local_artifact::is_local(path) {
            "converted local run_policy model"
        } else {
            "downloaded precompiled model"
        },
    )?;
    if crate::local_artifact::is_local(path) {
        writeln!(
            std::io::stdout().lock(),
            "Using converted native local eGPU model: {}",
            path.display()
        )?;
    } else {
        writeln!(
            std::io::stdout().lock(),
            "Using precompiled eGPU model without SCons compilation: {}",
            path.display()
        )?;
    }
    Ok(None)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preparation {
    Ready,
    Unavailable,
    TimedOut,
    IntegrityFailed,
}

pub fn prepare(config: &Config, cancelled: &AtomicBool) -> Result<Preparation, Error> {
    let Some(model) = model::selected_manifest(&config.paths) else {
        // A selected pickle that is present but damaged is an integrity
        // failure (exit 76), not a model that was never delivered.
        if let Some(model) = model::selected_damaged(&config.paths) {
            eprintln!(
                "Selected eGPU model {} is damaged (cached pickle size differs)",
                model.model_id
            );
            write(
                config,
                &model,
                Phase::Error,
                "selected eGPU model is damaged; using internal model",
            )?;
            return Ok(Preparation::IntegrityFailed);
        }
        return Ok(Preparation::Unavailable);
    };
    match failure::reconsider(&precompiled::root(&model, &config.paths.cache)) {
        Ok(true) => writeln!(
            std::io::stdout().lock(),
            "Revalidating the eGPU model: its quarantine was a worker environment failure"
        )?,
        Ok(false) => {}
        Err(error) => eprintln!("Could not reconsider the eGPU model quarantine: {error}"),
    }
    let mut progress = |done, _total| {
        status::write(
            &config.paths.cache,
            Phase::Downloading,
            Values {
                model: Some(&model),
                downloaded: Some(done),
                detail: Some("precompiled model"),
            },
            smoke::wall_time()?,
            None,
        )?;
        Ok(())
    };
    let mut verified_generic = None;
    let mut installed = None;
    let mut integrity_failed = false;
    match precompiled::inspect_boot_generic(&model, &config.paths.cache, &config.paths.assets) {
        Ok(Some(ready)) => {
            match installed_attempt_generic(config, &model, &ready, true, cancelled) {
                Ok(GenericAttempt::Ready) => return Ok(Preparation::Ready),
                Ok(GenericAttempt::Failed(failed)) => {
                    return record_failed_attempt(config, &model, &ready.path, failed);
                }
                Ok(GenericAttempt::NeedsRedownload(error)) => {
                    eprintln!("Precompiled eGPU artifact verification failed: {error}");
                    // A damaged Python runtime (runtime.tar.gz) says nothing
                    // about the native path: when model.pkl itself still
                    // verifies by SHA-256, bundled() runs it on the hashed
                    // companions. A damaged pickle is refreshed as before.
                    if ready.binding.native()
                        && super::packaged::digest_cache::verified(&ready.path, &model)
                            .unwrap_or(false)
                    {
                        installed = precompiled::bundled_or_reason(
                            &model,
                            &config.paths.cache,
                            &config.paths.assets,
                        )
                        .ok();
                    }
                    if installed.is_none() {
                        integrity_failed = true;
                        eprintln!("Refreshing the precompiled eGPU model");
                        match precompiled::ensure_original_for_boot(
                            &super::agent(8),
                            &super::agent(30),
                            &model,
                            &config.paths.cache,
                            &config.paths.assets,
                            &mut progress,
                        ) {
                            Ok(Some(fresh)) => verified_generic = Some(fresh),
                            Ok(None) => {}
                            Err(error) => {
                                eprintln!("Precompiled eGPU model unavailable: {error}");
                            }
                        }
                    }
                }
                Err(error @ Error::Native(crate::Error::Cancelled)) => return Err(error),
                Err(error) => {
                    return record_failed_attempt(config, &model, &ready.path, Failed::from(error));
                }
            }
        }
        Ok(None) => {
            let native = std::env::var_os("USBGPU_NATIVE_WORKER").is_some_and(|v| v == "1");
            if let Ok(path) =
                precompiled::bundled_or_reason(&model, &config.paths.cache, &config.paths.assets)
            {
                installed = Some(path);
            } else if native {
                match precompiled::ensure_fallible(
                    &super::agent(8),
                    &super::agent(30),
                    &model,
                    &config.paths.cache,
                    &config.paths.assets,
                    &mut progress,
                ) {
                    Ok(path) => installed = path,
                    Err(error) => {
                        eprintln!("Precompiled eGPU model unavailable: {error}");
                    }
                }
            } else {
                match precompiled::ensure_original_for_boot(
                    &super::agent(8),
                    &super::agent(30),
                    &model,
                    &config.paths.cache,
                    &config.paths.assets,
                    &mut progress,
                ) {
                    Ok(Some(fresh)) => verified_generic = Some(fresh),
                    Ok(None) => {}
                    Err(error) => {
                        eprintln!("Precompiled eGPU model unavailable: {error}");
                    }
                }
            }
        }
        Err(error) => {
            // The installed catalog failed companion admission; that says
            // nothing about model.pkl, which bundled() re-verifies by SHA-256.
            eprintln!("Installed precompiled eGPU catalog unusable; trying bundled HCQ: {error}");
            match precompiled::bundled_or_reason(&model, &config.paths.cache, &config.paths.assets)
            {
                Ok(path) => installed = Some(path),
                Err(_) => {
                    let reason = precompiled::take_skip(&model).unwrap_or_default();
                    eprintln!("Bundled eGPU HCQ unavailable; no network refresh: {reason}");
                    integrity_failed = true;
                }
            }
        }
    }
    if let Some(fresh) = verified_generic {
        match installed_attempt_generic(config, &model, &fresh, false, cancelled) {
            Ok(GenericAttempt::Ready) => return Ok(Preparation::Ready),
            Ok(GenericAttempt::Failed(failed)) => {
                return record_failed_attempt(config, &model, &fresh.path, failed);
            }
            Ok(GenericAttempt::NeedsRedownload(error)) => {
                let _ = record_failed_attempt(config, &model, &fresh.path, Failed::from(error))?;
                return Ok(Preparation::IntegrityFailed);
            }
            Err(error @ Error::Native(crate::Error::Cancelled)) => return Err(error),
            Err(error) => {
                let _ = record_failed_attempt(config, &model, &fresh.path, Failed::from(error))?;
                return Ok(Preparation::IntegrityFailed);
            }
        }
    }
    let installed = installed.or_else(|| {
        if model.precompiled_only() {
            return None;
        }
        let path = model::local_compiled_path(&config.paths, &model);
        crate::local_artifact::Package::open(&path, &config.paths.assets, Some(&model.sha256))
            .ok()
            .map(|_| path)
    });
    if let Some(path) = installed {
        let failed = match installed_attempt(config, &model, &path, cancelled) {
            Ok(None) => return Ok(Preparation::Ready),
            Ok(Some(failed)) => failed,
            Err(error @ Error::Native(crate::Error::Cancelled)) => return Err(error),
            Err(error) => Failed::from(error),
        };
        return record_failed_attempt(config, &model, &path, failed);
    }
    let detail = if model.precompiled_only() {
        "precompiled model unavailable; using internal model"
    } else {
        "converted native local run_policy package unavailable; using internal model"
    };
    write(config, &model, Phase::Error, detail)?;
    // A present pickle that does not verify and could not be recovered is an
    // integrity failure (exit 76), not a merely unavailable model.
    let integrity_failed = integrity_failed
        || (model.precompiled_only() && precompiled::damaged(&model, &config.paths.cache));
    Ok(if integrity_failed {
        Preparation::IntegrityFailed
    } else {
        Preparation::Unavailable
    })
}

fn record_failed_attempt(
    config: &Config,
    model: &Manifest,
    path: &Path,
    failed: Failed,
) -> Result<Preparation, Error> {
    let recorded = failure::record_with_worker(
        path,
        &failed.detail,
        failed.kind,
        "boot_validation",
        smoke::wall_time()?,
        failed.worker.as_ref(),
    );
    if matches!(failed.kind, failure::Kind::Timeout) {
        if let Err(error) = recorded {
            eprintln!("Could not save the eGPU smoke timeout: {error}");
        }
        let detail = "eGPU boot validation timed out; using internal model this boot";
        if let Err(error) = write(config, model, Phase::Error, detail) {
            eprintln!("Could not publish the eGPU smoke timeout: {error}");
        }
        eprintln!("{detail}");
        return Ok(Preparation::TimedOut);
    }
    let cause = recorded?;
    if cause == failure::Cause::Environment {
        // The worker could not start here (interpreter, checkout modules).
        // The model is kept; the next boot or runtime update tries again.
        eprintln!(
            "eGPU worker environment failed before reading the model; using internal model: {}",
            failed.detail
        );
        write(
            config,
            model,
            Phase::Error,
            "eGPU worker could not start (runtime environment, not the model); internal model this boot",
        )?;
        return Ok(Preparation::Unavailable);
    }
    if !cause.rejects() {
        // Not verified: the check failed in a way that may pass later
        // (timeout, PCIe not up). The drive starts on the internal model
        // and retries the eGPU in the background.
        eprintln!(
            "Precompiled eGPU validation did not pass ({}); retrying while driving",
            failed.detail
        );
        write(
            config,
            model,
            Phase::WaitingForIgnition,
            "precompiled model validation did not finish; retried in the background while driving",
        )?;
        return Ok(Preparation::Unavailable);
    }
    let detail = if model.precompiled_only() {
        "precompiled model unavailable; using internal model"
    } else {
        "converted native local run_policy package unavailable; using internal model"
    };
    write(config, model, Phase::Error, detail)?;
    Ok(Preparation::Unavailable)
}

#[cfg(test)]
mod p03_p13_tests {
    use super::*;
    use crate::model_delivery::{assets, background, sha256_bytes, state, validation};
    use serde_json::json;
    use std::{fs, os::unix::fs::PermissionsExt};

    fn write_script(path: &Path, body: &str) {
        fs::write(path, body).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    }

    fn setup_known_generic_install(temp: &Path, assets_dir: PathBuf) -> (Paths, Manifest, PathBuf) {
        let cache = temp.join("cache");
        let models = temp.join("models");
        fs::create_dir_all(&cache).unwrap();
        fs::create_dir_all(&models).unwrap();
        let p_data = b"tiny-pickle-for-test";
        let r_data = b"tiny-runtime-for-test";
        let p_sha = sha256_bytes(p_data);
        let r_sha = sha256_bytes(r_data);
        let model = Manifest {
            model_id: "test-generic-model".into(),
            filename: "big_driving_tinygrad.pkl".into(),
            size: p_data.len() as u64,
            sha256: p_sha.clone(),
            url: "https://models.example/m/big_driving_tinygrad.pkl".into(),
        };
        let r_dir = format!("runtime-{}", &r_sha[..16]);
        let install_root = cache.join("precompiled").join(&model.sha256);
        fs::create_dir_all(install_root.join(&r_dir)).unwrap();
        fs::write(install_root.join("model.pkl"), p_data).unwrap();
        fs::write(install_root.join("runtime.tar.gz"), r_data).unwrap();
        let installed = json!({
            "catalog_url": "https://models.example/m/precompiled.json",
            "format": "comma-generic-onnx",
            "protocol": 1,
            "model_sha256": model.sha256,
            "model_checkpoint": "test-ckpt",
            "gpu_arch": "gfx1200",
            "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": p_data.len(), "sha256": p_sha},
            "runtime": {"url": "runtime.tar.gz", "size": r_data.len(), "sha256": r_sha},
            "runtime_directory": r_dir,
        });
        fs::write(
            install_root.join("installed.json"),
            serde_json::to_vec(&installed).unwrap(),
        )
        .unwrap();
        let paths = Paths {
            models,
            cache,
            assets: assets_dir,
        };
        (paths, model, install_root)
    }

    #[test]
    fn startup_fast_path_skips_companion_validation_and_failed_companion_invalidates_receipt() {
        let temp = tempfile::tempdir().unwrap();
        let empty_assets = temp.path().join("empty-assets");
        fs::create_dir_all(&empty_assets).unwrap();
        let (paths, model, install_root) = setup_known_generic_install(temp.path(), empty_assets);

        // Place a stale boot_validation.json receipt.
        fs::write(
            install_root.join("boot_validation.json"),
            b"{\"key\":\"stale\"}",
        )
        .unwrap();
        assert!(install_root.join("boot_validation.json").exists());

        // 1. listed_generic does 0 assets::validate calls.
        let before = assets::validate_calls();
        assert!(precompiled::listed_generic(&model, &paths.cache)
            .unwrap()
            .is_some());
        assert_eq!(assets::validate_calls(), before);

        // 2. inspect_boot_generic calls assets::validate once; companion failure invalidates receipt.
        assert!(precompiled::inspect_boot_generic(&model, &paths.cache, &paths.assets).is_err());
        assert_eq!(assets::validate_calls(), before + 1);
        assert!(
            !install_root.join("boot_validation.json").exists(),
            "failed companion admission must invalidate stale receipt"
        );
    }

    #[test]
    fn python_only_model_boots_without_companions_and_falls_back_when_its_worker_fails() {
        let temp = tempfile::tempdir().unwrap();
        let empty_assets = temp.path().join("empty-assets");
        fs::create_dir_all(&empty_assets).unwrap();
        let (paths, model, install_root) =
            setup_known_generic_install(temp.path(), empty_assets.clone());
        let installed: serde_json::Value =
            serde_json::from_slice(&fs::read(install_root.join("installed.json")).unwrap())
                .unwrap();
        crate::library::mark_python_only_for_test(
            &model.sha256,
            Some((
                installed["runtime"]["sha256"].as_str().unwrap(),
                installed["runtime"]["size"].as_u64().unwrap(),
            )),
        );
        let devices = temp.path().join("usb");
        fs::create_dir_all(devices.join("1-1")).unwrap();
        fs::write(devices.join("1-1/idVendor"), "add1\n").unwrap();
        fs::write(devices.join("1-1/idProduct"), "0001\n").unwrap();
        fs::write(devices.join("1-1/speed"), "10000\n").unwrap();
        let smoke_log = temp.path().join("smoke.log");
        let runner = temp.path().join("runner");
        write_script(
            &runner,
            &format!(
                "#!/bin/sh\necho \"$*\" >> \"{}\"\nexit 0\n",
                smoke_log.display()
            ),
        );
        let cfg = Config {
            paths,
            devices,
            identity_root: temp.path().join("id"),
            runner: runner.clone(),
            worker: PathBuf::from("/bin/true"),
        };
        let cancelled = AtomicBool::new(false);

        // `prepare`'s installed path: no companion package is read, and the
        // smoke runs with the python-only binding.
        let before = assets::validate_calls();
        let inspect = || {
            precompiled::inspect_boot_generic(&model, &cfg.paths.cache, &cfg.paths.assets)
                .unwrap()
                .unwrap()
        };
        let ready = inspect();
        assert_eq!(
            ready.binding.manifest_sha256(),
            crate::worker_artifact::PYTHON_ONLY_MANIFEST
        );
        assert!(matches!(
            installed_attempt_generic(&cfg, &model, &ready, false, &cancelled).unwrap(),
            GenericAttempt::Ready
        ));
        assert_eq!(assets::validate_calls(), before);
        let smoke = fs::read_to_string(&smoke_log).unwrap();
        assert!(
            smoke.contains("--expect-assets-manifest python-only"),
            "{smoke}"
        );

        // The Python worker fails its smoke: the internal model drives.
        let _ = validation::invalidate(&install_root);
        write_script(&runner, "#!/bin/sh\necho 'worker failed' >&2\nexit 1\n");
        let ready = inspect();
        let GenericAttempt::Failed(failed) =
            installed_attempt_generic(&cfg, &model, &ready, false, &cancelled).unwrap()
        else {
            panic!("a failed smoke must not be ready");
        };
        assert_eq!(
            record_failed_attempt(&cfg, &model, &ready.path, failed).unwrap(),
            Preparation::Unavailable
        );
        assert!(install_root.join("last_failure.json").is_file());
        assert!(!install_root.join("boot_validation.json").exists());

        // A smoke timeout also keeps the internal model this boot.
        let timed_out = record_failed_attempt(
            &cfg,
            &model,
            &install_root.join("model.pkl"),
            Failed {
                detail: "python worker timeout".into(),
                kind: failure::Kind::Timeout,
                worker: None,
            },
        )
        .unwrap();
        assert_eq!(timed_out, Preparation::TimedOut);
    }

    fn fixture_assets(src_assets: &Path, assets_dir: &Path, p_data: &[u8], digest: &str) -> String {
        let p_sha = sha256_bytes(p_data);
        // Copy real firmware/probe/warp files into temp assets_dir and rewrite model entry for p_data.
        fn copy_dir(src: &Path, dst: &Path) {
            fs::create_dir_all(dst).unwrap();
            for entry in fs::read_dir(src).unwrap() {
                let entry = entry.unwrap();
                let ty = entry.file_type().unwrap();
                let to = dst.join(entry.file_name());
                if ty.is_dir() {
                    if entry.file_name() == "models" {
                        continue;
                    }
                    copy_dir(&entry.path(), &to);
                } else if ty.is_file() {
                    fs::copy(entry.path(), &to).unwrap();
                }
            }
        }
        copy_dir(src_assets, assets_dir);
        let src_model_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../device-inputs/usbgpu-models")
            .join(digest);
        let dst_model_dir = assets_dir.join("models").join(&p_sha);
        fs::create_dir_all(&dst_model_dir).unwrap();

        let mut hcq: serde_json::Value =
            serde_json::from_slice(&fs::read(src_model_dir.join("model.hcq.json")).unwrap())
                .unwrap();
        hcq["model_sha256"] = json!(p_sha);
        hcq["model_bytes"] = json!(p_data.len());
        let hcq_bytes = serde_json::to_vec(&hcq).unwrap();
        fs::write(dst_model_dir.join("model.hcq.json"), &hcq_bytes).unwrap();

        let mut meta: serde_json::Value =
            serde_json::from_slice(&fs::read(src_model_dir.join("model.hcq-meta.json")).unwrap())
                .unwrap();
        meta["model_sha256"] = json!(p_sha);
        let checkpoint = meta["checkpoint"].as_str().unwrap().to_owned();
        let meta_bytes = serde_json::to_vec(&meta).unwrap();
        fs::write(dst_model_dir.join("model.hcq-meta.json"), &meta_bytes).unwrap();

        let mut pkg_manifest: serde_json::Value =
            serde_json::from_slice(&fs::read(src_model_dir.join("manifest.json")).unwrap())
                .unwrap();
        pkg_manifest["model_sha256"] = json!(p_sha);
        for item in pkg_manifest["files"].as_array_mut().unwrap() {
            let path_s = item["path"].as_str().unwrap().to_owned();
            if path_s.ends_with("/model.hcq.json") {
                item["path"] = json!(format!("models/{p_sha}/model.hcq.json"));
                item["bytes"] = json!(hcq_bytes.len());
                item["sha256"] = json!(sha256_bytes(&hcq_bytes));
            } else if path_s.ends_with("/model.hcq-meta.json") {
                item["path"] = json!(format!("models/{p_sha}/model.hcq-meta.json"));
                item["bytes"] = json!(meta_bytes.len());
                item["sha256"] = json!(sha256_bytes(&meta_bytes));
            }
        }
        fs::write(
            dst_model_dir.join("manifest.json"),
            serde_json::to_vec(&pkg_manifest).unwrap(),
        )
        .unwrap();

        checkpoint
    }

    // Match the synthetic pickle to the selection the boot path resolves.
    fn select_fixture(root: &Path, entry: serde_json::Value) {
        let catalog = root.join("openpilot/selfdrive/modeld/model_catalog");
        fs::create_dir_all(&catalog).unwrap();
        fs::write(
            catalog.join("catalog.json"),
            json!({"n16": entry}).to_string(),
        )
        .unwrap();
        crate::library::set_repository_for_test(Some(root.to_owned()));
    }

    #[test]
    fn offline_bcm_without_python_is_ready_for_native_worker() {
        let Some(src) = std::env::var_os("USBGPU_TEST_ASSETS_DIR") else {
            eprintln!("requires extracted USBGPU_TEST_ASSETS_DIR");
            return;
        };
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        let assets = root.join("assets");
        let data = b"offline-bcm-pickle";
        let mut entry =
            crate::library::current().catalog().unwrap()["behavior-conditioning"].clone();
        fixture_assets(
            Path::new(&src),
            &assets,
            data,
            entry["egpu"]["sha256"].as_str().unwrap(),
        );
        let host = format!("https://{}.invalid", "a".repeat(64));
        let url = format!("{host}/manifest.json");
        entry["manifest_url"] = json!(url);
        entry["egpu"]["url"] = json!(format!("{host}/big_driving_tinygrad.pkl"));
        entry["egpu"]["sha256"] = json!(sha256_bytes(data));
        entry["egpu"]["size"] = json!(data.len());
        let model: Manifest = serde_json::from_value(entry["egpu"].clone()).unwrap();
        select_fixture(root, entry.clone());
        let cfg = Config {
            paths: Paths {
                cache: root.join("cache"),
                models: root.join("models"),
                assets,
            },
            devices: root.join("usb"),
            identity_root: root.join("id"),
            runner: "/bin/true".into(),
            worker: "/bin/true".into(),
        };
        let cache = &cfg.paths.cache;
        let dir = precompiled::root(&model, cache);
        fs::create_dir_all(&dir).unwrap();
        let pickle = dir.join("model.pkl");
        let cached = cache.join(model.cache_filename());
        fs::write(&pickle, data).unwrap();
        let cancelled = AtomicBool::new(false);
        for fast in [true, false] {
            assert_eq!(
                background::prepare_for_startup_with_options(
                    &cfg.paths, &url, false, fast, &cancelled
                )
                .unwrap(),
                background::Delivery::Delivered
            );
            assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Ready);
            let (path, selected) = model::compiled_selection(&cfg.paths).unwrap();
            assert_eq!(path, pickle);
            assert_eq!(fs::read(&cached).unwrap(), data);
            let binding =
                crate::worker_artifact::bind(&path, &cfg.paths.assets, &selected.sha256).unwrap();
            assert!(binding.native());
            let identity = crate::model_delivery::packaged::identity(&path).unwrap();
            assert_eq!(identity["kind"], "native-generic-hcq");
            assert_eq!(identity["pickle"]["sha256"], selected.sha256);
            crate::worker_artifact::prepare(
                &path,
                &cfg.paths.assets,
                [1344, 760],
                Some(binding.manifest_sha256()),
            )
            .unwrap();
            assert!(!dir.join("installed.json").exists());
            assert!(!dir.join("runtime-f0660608e381557a").exists());
            fs::remove_file(&pickle).unwrap(); // second startup has only the root cache
        }
        let mut python = entry.clone();
        python["egpu"]["python_only"] = json!(true);
        select_fixture(root, python);
        assert!(precompiled::bundled(&model, cache, &cfg.paths.assets, true)
            .unwrap()
            .is_none());
        select_fixture(root, entry);
        fs::write(dir.join("rejected"), &model.sha256).unwrap();
        assert!(precompiled::bundled(&model, cache, &cfg.paths.assets, true)
            .unwrap()
            .is_none());
        crate::library::set_repository_for_test(None);
    }

    /// The owner's car: carrot's Python worker already installed BCM
    /// (installed.json in an older format or naming another checkpoint, plus
    /// its runtime), and the branch now bundles BCM's native HCQ companions.
    /// Offline (unresolvable model host), boot, background delivery and the
    /// worker binding all pick the Rust native worker; the Python install is
    /// kept untouched as its fallback.
    #[test]
    fn a_stale_python_install_does_not_block_the_native_bcm_worker() {
        let Some(src) = std::env::var_os("USBGPU_TEST_ASSETS_DIR") else {
            eprintln!("requires extracted USBGPU_TEST_ASSETS_DIR");
            return;
        };
        for legacy in [false, true] {
            let temp = tempfile::tempdir().unwrap();
            let root = temp.path();
            let assets = root.join("assets");
            let data = b"python-installed-bcm-pickle";
            crate::library::set_repository_for_test(None);
            let mut entry =
                crate::library::current().catalog().unwrap()["behavior-conditioning"].clone();
            fixture_assets(
                Path::new(&src),
                &assets,
                data,
                entry["egpu"]["sha256"].as_str().unwrap(),
            );
            let host = format!("https://{}.invalid", "b".repeat(63));
            let url = format!("{host}/manifest.json");
            entry["manifest_url"] = json!(url);
            entry["egpu"]["url"] = json!(format!("{host}/big_driving_tinygrad.pkl"));
            entry["egpu"]["sha256"] = json!(sha256_bytes(data));
            entry["egpu"]["size"] = json!(data.len());
            // BCM keeps a repository pin for its Python fallback runtime.
            let runtime = b"carrot-python-runtime";
            let runtime_sha = sha256_bytes(runtime);
            entry["egpu"]["runtime_sha256"] = json!(runtime_sha);
            entry["egpu"]["runtime_size"] = json!(runtime.len());
            let model: Manifest = serde_json::from_value(entry["egpu"].clone()).unwrap();
            select_fixture(root, entry.clone());
            let cfg = Config {
                paths: Paths {
                    cache: root.join("cache"),
                    models: root.join("models"),
                    assets,
                },
                devices: root.join("usb"),
                identity_root: root.join("id"),
                runner: "/bin/true".into(),
                worker: "/bin/true".into(),
            };
            let dir = precompiled::root(&model, &cfg.paths.cache);
            let runtime_dir = dir.join(format!("runtime-{}", &runtime_sha[..16]));
            fs::create_dir_all(&runtime_dir).unwrap();
            fs::write(dir.join("runtime.tar.gz"), runtime).unwrap();
            let pickle = dir.join("model.pkl");
            fs::write(&pickle, data).unwrap();
            let mut installed = json!({
                "catalog_url": format!("{host}/precompiled.json"),
                "protocol": 1, "gpu_arch": "gfx1200", "frame_skip": 4,
                "camera_resolutions": [[1928, 1208], [1344, 760]],
                "pickle": {"url": "model.pkl", "size": data.len(), "sha256": model.sha256},
                "runtime": {"url": "runtime.tar.gz", "size": runtime.len(), "sha256": runtime_sha},
                "runtime_directory": runtime_dir.file_name().unwrap().to_str().unwrap(),
            });
            if legacy {
                installed["format"] = json!("comma-run-model");
                installed["onnx_sha256"] = json!(model.sha256);
            } else {
                installed["format"] = json!("comma-generic-onnx");
                installed["model_sha256"] = json!(model.sha256);
                installed["model_checkpoint"] = json!("python-worker-checkpoint");
            }
            let installed = installed.to_string();
            fs::write(dir.join("installed.json"), &installed).unwrap();

            let binding =
                crate::worker_artifact::bind(&pickle, &cfg.paths.assets, &model.sha256).unwrap();
            assert!(binding.native(), "legacy={legacy}");
            crate::worker_artifact::prepare(
                &pickle,
                &cfg.paths.assets,
                [1344, 760],
                Some(binding.manifest_sha256()),
            )
            .unwrap();
            // A current-format install is admitted natively despite its other
            // checkpoint; an older format is no catalog install at all and
            // boot takes the bundled HCQ path.
            let verified =
                precompiled::inspect_boot_generic(&model, &cfg.paths.cache, &cfg.paths.assets)
                    .unwrap();
            assert_eq!(verified.is_none(), legacy);
            assert!(verified.is_none_or(|verified| verified.binding.native()));

            let cancelled = AtomicBool::new(false);
            for fast in [true, false] {
                assert_eq!(
                    background::prepare_for_startup_with_options(
                        &cfg.paths, &url, false, fast, &cancelled
                    )
                    .unwrap(),
                    background::Delivery::Delivered,
                    "legacy={legacy} fast={fast}"
                );
            }
            assert_eq!(
                prepare(&cfg, &cancelled).unwrap(),
                Preparation::Ready,
                "legacy={legacy}"
            );
            let (path, selected) = model::compiled_selection(&cfg.paths).unwrap();
            assert_eq!(path, pickle);
            assert!(
                crate::worker_artifact::bind(&path, &cfg.paths.assets, &selected.sha256)
                    .unwrap()
                    .native()
            );
            // The Python install stays for precompiled_worker.py's fallback.
            assert_eq!(
                fs::read_to_string(dir.join("installed.json")).unwrap(),
                installed
            );
            assert!(runtime_dir.is_dir() && !dir.join("rejected").exists());
            // A truncated or overwritten pickle with no verified copy to
            // relink is an integrity failure (exit 76); a missing one is not.
            if legacy {
                // The selection needs the cached copy present at full size;
                // give it the wrong bytes so nothing verified can be relinked.
                let cached = cfg.paths.cache.join(model.cache_filename());
                let _ = fs::remove_file(&cached);
                fs::write(&cached, b"python-installed-bcm-pickXX").unwrap();
                for damage in [
                    &data[..data.len() - 1],
                    b"python-installed-bcm-pickXe".as_slice(),
                ] {
                    fs::write(&pickle, damage).unwrap();
                    assert_eq!(
                        prepare(&cfg, &cancelled).unwrap(),
                        Preparation::IntegrityFailed
                    );
                }
                fs::remove_file(&pickle).unwrap();
                assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Unavailable);
                fs::write(&cached, data).unwrap();
                fs::write(&pickle, data).unwrap();

                // model.pkl hard-linked to the cached copy and truncated in
                // place: both names shrink, the selection disappears, and the
                // damage is still an integrity failure.
                fs::remove_file(&pickle).unwrap();
                fs::hard_link(&cached, &pickle).unwrap();
                fs::OpenOptions::new()
                    .write(true)
                    .open(&pickle)
                    .unwrap()
                    .set_len(data.len() as u64 - 1)
                    .unwrap();
                assert_eq!(fs::metadata(&cached).unwrap().len(), data.len() as u64 - 1);
                assert!(model::selected_manifest(&cfg.paths).is_none());
                assert_eq!(
                    prepare(&cfg, &cancelled).unwrap(),
                    Preparation::IntegrityFailed
                );
                for path in [&pickle, &cached] {
                    fs::remove_file(path).unwrap();
                    fs::write(path, data).unwrap();
                }
            }
            // Only a catalog-accepted install (pinned runtime) arms the Python fallback.
            assert_eq!(
                crate::worker_artifact::python_fallback(&pickle, Some(&model.sha256)),
                !legacy
            );
            // A missing or damaged Python runtime archive leaves the native
            // path intact (offline: a refresh would fail).
            if !legacy {
                for archive in [None, Some(b"damaged".as_slice())] {
                    match archive {
                        None => fs::remove_file(dir.join("runtime.tar.gz")).unwrap(),
                        Some(bytes) => fs::write(dir.join("runtime.tar.gz"), bytes).unwrap(),
                    }
                    assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Ready);
                    assert_eq!(fs::read(&pickle).unwrap(), data);
                }
            }
        }
        crate::library::set_repository_for_test(None);
    }

    #[test]
    fn boot_prepare_with_real_assets_tracks_companion_calls_and_smoke_timeout_and_cancel() {
        // Test record_failed_attempt Timeout -> Preparation::TimedOut directly (always runs).
        let t0 = tempfile::tempdir().unwrap();
        let (paths0, model0, root0) =
            setup_known_generic_install(t0.path(), t0.path().join("empty"));
        let cfg0 = Config {
            paths: paths0,
            devices: t0.path().join("no-usb"),
            identity_root: t0.path().join("id"),
            runner: PathBuf::from("/bin/true"),
            worker: PathBuf::from("/bin/true"),
        };
        let res = record_failed_attempt(
            &cfg0,
            &model0,
            &root0.join("model.pkl"),
            Failed {
                detail: "smoke timeout".into(),
                kind: failure::Kind::Timeout,
                worker: None,
            },
        )
        .unwrap();
        assert_eq!(res, Preparation::TimedOut);

        // Full real-assets cold/warm/3->1/tamper/cancel test when harness provides extracted usbgpu-assets.
        let Some(src_assets) = std::env::var_os("USBGPU_TEST_ASSETS_DIR").map(PathBuf::from) else {
            return;
        };
        let temp = tempfile::tempdir().unwrap();
        let assets_dir = temp.path().join("assets");
        let p_data = b"synthetic-egpu-pickle-v1";
        let r_data = b"synthetic-egpu-runtime-v1";
        let p_sha = sha256_bytes(p_data);
        let r_sha = sha256_bytes(r_data);

        let checkpoint = fixture_assets(
            &src_assets,
            &assets_dir,
            p_data,
            "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960",
        );

        // Set up fake device identity, USB presence (0x174c:0x2463 ASM2464), cache, and stub runner/worker.
        let id_root = temp.path().join("id");
        fs::create_dir_all(id_root.join("sys/firmware/devicetree/base")).unwrap();
        fs::create_dir_all(id_root.join("etc")).unwrap();
        fs::create_dir_all(id_root.join("proc/sys/kernel")).unwrap();
        fs::write(
            id_root.join("sys/firmware/devicetree/base/model"),
            "comma tizi\0",
        )
        .unwrap();
        fs::write(id_root.join("etc/machine-id"), "abcdef123456\n").unwrap();
        fs::write(id_root.join("VERSION"), "19.8-carrot-bt1\n").unwrap();
        fs::write(id_root.join("proc/sys/kernel/osrelease"), "5.10.0\n").unwrap();

        let devices = temp.path().join("usb");
        fs::create_dir_all(devices.join("1-1")).unwrap();
        fs::write(devices.join("1-1/idVendor"), "add1\n").unwrap();
        fs::write(devices.join("1-1/idProduct"), "0001\n").unwrap();
        fs::write(devices.join("1-1/speed"), "10000\n").unwrap();

        let smoke_log = temp.path().join("smoke.log");
        let runner_bin = temp.path().join("runner");
        let worker_bin = temp.path().join("worker");
        write_script(
            &runner_bin,
            &format!(
                "#!/bin/sh\necho \"SMOKE:$*\" >> \"{}\"\nexit 0\n",
                smoke_log.display()
            ),
        );
        write_script(&worker_bin, "#!/bin/sh\nexit 0\n");

        let cache = temp.path().join("cache");
        let models = temp.path().join("models");
        fs::create_dir_all(&cache).unwrap();
        fs::create_dir_all(&models).unwrap();
        let model = Manifest {
            model_id: "test-real-assets".into(),
            filename: "big_driving_tinygrad.pkl".into(),
            size: p_data.len() as u64,
            sha256: p_sha.clone(),
            url: "https://invalid.invalid/m/big_driving_tinygrad.pkl".into(),
        };
        let selected_url = std::env::var("CARROT_BIG_MODEL_MANIFEST")
            .unwrap_or_else(|_| "https://test.invalid/manifest.json".into());
        fs::write(cache.join(model.cache_filename()), p_data).unwrap();
        select_fixture(
            temp.path(),
            json!({"manifest_url": selected_url, "egpu": model}),
        );
        state::bind_manifest(&cache, &model, &selected_url).unwrap();
        let install_root = cache.join("precompiled").join(&p_sha);
        let r_dir = format!("runtime-{}", &r_sha[..16]);
        fs::create_dir_all(install_root.join(&r_dir)).unwrap();
        fs::write(install_root.join("model.pkl"), p_data).unwrap();
        fs::write(install_root.join("runtime.tar.gz"), r_data).unwrap();
        let installed = json!({
            "catalog_url": "https://invalid.invalid/m/precompiled.json",
            "format": "comma-generic-onnx",
            "protocol": 1,
            "model_sha256": p_sha,
            "model_checkpoint": checkpoint,
            "gpu_arch": "gfx1200",
            "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]],
            "pickle": {"url": "model.pkl", "size": p_data.len(), "sha256": p_sha},
            "runtime": {"url": "runtime.tar.gz", "size": r_data.len(), "sha256": r_sha},
            "runtime_directory": r_dir,
        });
        fs::write(
            install_root.join("installed.json"),
            serde_json::to_vec(&installed).unwrap(),
        )
        .unwrap();

        let cfg = Config {
            paths: Paths {
                models,
                cache: cache.clone(),
                assets: assets_dir,
            },
            devices,
            identity_root: id_root,
            runner: runner_bin.clone(),
            worker: worker_bin,
        };
        let cancelled = AtomicBool::new(false);

        // 1. Cold boot: assets::validate called EXACTLY ONCE, smoke runs ONCE, schema-3 receipt written.
        let c0 = assets::validate_calls();
        assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Ready);
        let c1 = assets::validate_calls();
        assert_eq!(
            c1 - c0,
            1,
            "cold boot must validate companions once, not twice"
        );
        assert_eq!(
            fs::read_to_string(&smoke_log).unwrap().lines().count(),
            1,
            "cold boot must run smoke once"
        );
        let receipt = validation::read_receipt(&install_root).unwrap();
        assert_eq!(receipt.schema, validation::RECEIPT_SCHEMA);

        // 2. Warm boot: assets::validate called EXACTLY ONCE, smoke runs ZERO times!
        assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Ready);
        let c2 = assets::validate_calls();
        assert_eq!(c2 - c1, 1, "warm boot must validate companions once");
        assert_eq!(
            fs::read_to_string(&smoke_log).unwrap().lines().count(),
            1,
            "warm boot must reuse receipt without running smoke"
        );

        // 3. Same-length overwrite with mtime restored -> receipt miss -> ring catches tamper -> invalidates receipt & returns IntegrityFailed!
        let pkl_path = install_root.join("model.pkl");
        let orig_mtime = fs::metadata(&pkl_path).unwrap().modified().unwrap();
        std::thread::sleep(std::time::Duration::from_millis(10));
        let mut f = fs::OpenOptions::new().write(true).open(&pkl_path).unwrap();
        f.write_all(b"synthetic-egpu-pickle-99").unwrap();
        f.set_times(fs::FileTimes::new().set_modified(orig_mtime))
            .unwrap();
        drop(f);
        assert_eq!(
            prepare(&cfg, &cancelled).unwrap(),
            Preparation::IntegrityFailed
        );
        assert!(
            !install_root.join("boot_validation.json").exists(),
            "corrupt pickle must invalidate receipt"
        );

        // 4. Restore pickle, test cancellation during smoke -> Err(Cancelled).
        fs::write(&pkl_path, p_data).unwrap();
        let cancel_flag = AtomicBool::new(true);
        assert!(matches!(
            prepare(&cfg, &cancel_flag),
            Err(Error::Native(crate::Error::Cancelled))
        ));

        // 5. Failing smoke deletes any receipt and falls back to internal model.
        write_script(&runner_bin, "#!/bin/sh\necho 'model defect' >&2\nexit 1\n");
        assert_eq!(prepare(&cfg, &cancelled).unwrap(), Preparation::Unavailable);
        assert!(!install_root.join("boot_validation.json").exists());
        assert!(install_root.join("last_failure.json").is_file());
        crate::library::set_repository_for_test(None);
    }
}
