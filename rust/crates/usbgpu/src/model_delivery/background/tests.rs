use super::*;
use std::sync::Arc;

fn status(cache: &Path) -> Option<serde_json::Value> {
    serde_json::from_slice(&std::fs::read(cache.join("status.json")).ok()?).ok()
}

/// The device's delivery stopped for good on "failed to lookup address information"
/// (code install, 2026-11-30). A failed lookup is the network not being there yet.
#[test]
fn a_failed_name_lookup_waits_for_the_network_and_retries() {
    let root = tempfile::tempdir().unwrap();
    let paths = Paths {
        models: root.path().join("models"),
        cache: root.path().join("cache"),
        assets: root.path().join("assets"),
    };
    std::fs::create_dir_all(&paths.cache).unwrap();
    let cancelled = Arc::new(AtomicBool::new(false));
    let worker = {
        let paths = Paths {
            models: paths.models.clone(),
            cache: paths.cache.clone(),
            assets: paths.assets.clone(),
        };
        let cancelled = Arc::clone(&cancelled);
        std::thread::spawn(move || {
            // glibc refuses a 64-byte label locally (EAI_NONAME): no network needed.
            prepare_for_startup(
                &paths,
                &format!("https://{}.invalid/manifest.json", "a".repeat(64)),
                true,
                &cancelled,
            )
        })
    };
    let deadline = Instant::now() + Duration::from_secs(20);
    let waiting = loop {
        let value = status(&paths.cache);
        if value
            .as_ref()
            .is_some_and(|value| value["state"] == "waiting_for_network")
        {
            break value.unwrap();
        }
        assert!(
            !worker.is_finished(),
            "delivery stopped instead of waiting: {value:?}"
        );
        assert!(Instant::now() < deadline, "no retry scheduled: {value:?}");
        std::thread::sleep(Duration::from_millis(20));
    };
    assert_eq!(waiting["error_code"], "dns");
    assert_eq!(waiting["retry_count"], 1);
    assert_eq!(waiting["retry_in_seconds"], 30);
    assert_eq!(
        waiting["detail"],
        "io: failed to lookup address information: Name or service not known"
    );
    // Still inside the 30 s wait: the loop has not given up.
    std::thread::sleep(Duration::from_millis(300));
    assert!(!worker.is_finished());
    cancelled.store(true, Ordering::Release);
    assert_eq!(worker.join().unwrap().unwrap(), Delivery::Failed);
}

#[test]
fn without_network_retries_a_failed_lookup_still_says_dns() {
    let lookup = std::io::Error::other(
        "failed to lookup address information: Temporary failure in name resolution",
    );
    // The untyped error the device saw is a local install fault ...
    assert_eq!(
        super::super::delivery_error::io(&lookup),
        super::super::delivery_error::Classification {
            code: "install",
            retryable: false
        }
    );
    // ... while the lookup step of the model agent types it.
    let error = super::super::agent(5)
        .get(format!("https://{}.invalid/", "a".repeat(64)))
        .call()
        .expect_err("reserved name resolved");
    let class = super::super::delivery_error::http(&error);
    assert_eq!(class.code, "dns", "{error:?}");
    assert!(class.retryable);
}

fn model(sha: &str) -> Manifest {
    Manifest {
        model_id: format!("model-{}", &sha[..8]),
        filename: "big_driving_tinygrad.pkl".into(),
        size: 7,
        sha256: sha.into(),
        url: "https://example.invalid/model.pkl".into(),
    }
}

/// N16 on 0563eb39f8: the release lacked `models/<sha>/` and status.json said
/// only "No such file or directory" with no model.
#[test]
fn a_missing_companion_failure_names_the_model_and_the_files() {
    let root = tempfile::tempdir().unwrap();
    let cache = root.path().join("cache");
    let assets = root.path().join("assets");
    let sha = "5".repeat(64);
    std::fs::create_dir_all(assets.join(format!("models/{sha}"))).unwrap();
    std::fs::write(assets.join(format!("models/{sha}/model.hcq.json")), "{}").unwrap();
    let error = Error::Delivery(super::super::Error::Io(std::io::Error::from(
        std::io::ErrorKind::NotFound,
    )));
    let known = model(&sha);
    let mut reporter = Reporter::new(&cache, 1.0);
    let (class, retry) =
        report_failure(&mut reporter, &error, Some(&known), &assets, true, 1, 2.0).unwrap();
    assert_eq!((class.code, retry), ("install", false));
    let value = status(&cache).unwrap();
    assert_eq!(value["state"], "error");
    assert_eq!(value["sha256"], sha.as_str());
    assert_eq!(value["model_id"], known.model_id.as_str());
    let detail = value["detail"].as_str().unwrap();
    assert!(detail.starts_with(&error.to_string()), "{detail}");
    assert!(
        detail.contains(&format!(
            "models/{sha}/manifest.json, models/{sha}/model.hcq-meta.json"
        )),
        "{detail}"
    );
    assert!(!detail.contains("model.hcq.json,"), "{detail}");

    // Without the asset root at all, the root is named.
    std::fs::remove_dir_all(&assets).unwrap();
    report_failure(&mut reporter, &error, Some(&known), &assets, false, 2, 3.0).unwrap();
    let detail = status(&cache).unwrap()["detail"]
        .as_str()
        .unwrap()
        .to_owned();
    assert!(detail.contains("eGPU asset root missing"), "{detail}");
}

#[test]
fn a_failure_before_the_model_is_known_records_no_model_and_keeps_its_detail() {
    let root = tempfile::tempdir().unwrap();
    let cache = root.path().join("cache");
    let error = Error::Io(std::io::Error::from(std::io::ErrorKind::NotFound));
    let mut reporter = Reporter::new(&cache, 1.0);
    report_failure(&mut reporter, &error, None, root.path(), false, 1, 2.0).unwrap();
    let value = status(&cache).unwrap();
    assert_eq!(value["detail"], error.to_string().as_str());
    assert!(value.get("sha256").is_none() && value.get("model_id").is_none());

    // Other errors keep their text even when the model is known.
    let other = Error::Delivery(super::super::Error::Invalid("bad".into()));
    let sha = "6".repeat(64);
    report_failure(
        &mut reporter,
        &other,
        Some(&model(&sha)),
        root.path(),
        false,
        2,
        3.0,
    )
    .unwrap();
    let value = status(&cache).unwrap();
    assert_eq!(value["detail"], "bad");
    assert_eq!(value["sha256"], sha.as_str());
}

/// 2026-12-16 13:56: the selected BCM pickle was already installed under
/// `precompiled/<sha>/` but its top-level cache copy was not, so the delivery
/// re-downloaded it and spent the boot on DNS failures. The installed pickle is
/// reused with no request at all (the URL cannot resolve).
#[test]
fn an_installed_pickle_is_reused_offline_without_a_download() {
    let root = tempfile::tempdir().unwrap();
    let cache = root.path().join("cache");
    let bytes = b"precompiled pickle";
    let sha = super::super::sha256_bytes(bytes);
    let model = Manifest {
        model_id: "bcm".into(),
        filename: "big_driving_tinygrad.pkl".into(),
        size: bytes.len() as u64,
        sha256: sha.clone(),
        url: format!(
            "https://{}.invalid/big_driving_tinygrad.pkl",
            "a".repeat(64)
        ),
    };
    let installed = cache.join("precompiled").join(&sha);
    std::fs::create_dir_all(&installed).unwrap();
    std::fs::write(installed.join("model.pkl"), bytes).unwrap();
    // An older selection is still recorded as active.
    super::super::bind_manifest(
        &cache,
        &self::model(&"7".repeat(64)),
        "https://x.invalid/m.json",
    )
    .unwrap();
    let (path, changed) =
        super::super::ensure_fallible(&super::super::agent(5), &model, &cache, &mut |_| Ok(()))
            .expect("installed pickle needs no network");
    assert!(changed);
    assert_eq!(path, cache.join(model.cache_filename()));
    assert_eq!(std::fs::read(&path).unwrap(), bytes);
    assert_eq!(
        super::super::State::read(&cache)
            .unwrap()
            .active
            .unwrap()
            .sha256,
        sha
    );

    // A corrupt installed copy is not trusted: the download is attempted (and
    // fails on DNS here), and the installed file itself is left alone.
    std::fs::remove_file(&path).unwrap();
    std::fs::write(installed.join("model.pkl"), b"precompiled pickl!").unwrap();
    let error =
        super::super::ensure_fallible(&super::super::agent(5), &model, &cache, &mut |_| Ok(()))
            .expect_err("corrupt pickle accepted");
    assert_eq!(super::super::delivery_error::classify(&error).code, "dns");
    assert!(installed.join("model.pkl").is_file());
    assert!(!path.exists(), "unverified pickle published");
    let mut staging = path.as_os_str().to_os_string();
    staging.push(".reuse");
    assert!(
        !std::path::PathBuf::from(staging).exists(),
        "staging link left"
    );
}

/// The installed pickle is linked only through real directories and a regular
/// file: a symlink anywhere on `precompiled/<sha>/model.pkl` is not followed.
#[test]
fn a_symlinked_installed_pickle_is_not_reused() {
    let bytes = b"precompiled pickle";
    let sha = super::super::sha256_bytes(bytes);
    let model = Manifest {
        model_id: "bcm".into(),
        filename: "big_driving_tinygrad.pkl".into(),
        size: bytes.len() as u64,
        sha256: sha.clone(),
        url: format!(
            "https://{}.invalid/big_driving_tinygrad.pkl",
            "a".repeat(64)
        ),
    };
    for link in ["precompiled", "sha", "model.pkl"] {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        let elsewhere = root.path().join("elsewhere");
        std::fs::create_dir_all(elsewhere.join(&sha)).unwrap();
        std::fs::write(elsewhere.join(&sha).join("model.pkl"), bytes).unwrap();
        std::fs::create_dir_all(&cache).unwrap();
        match link {
            "precompiled" => {
                std::os::unix::fs::symlink(&elsewhere, cache.join("precompiled")).unwrap();
            }
            "sha" => {
                std::fs::create_dir_all(cache.join("precompiled")).unwrap();
                std::os::unix::fs::symlink(
                    elsewhere.join(&sha),
                    cache.join("precompiled").join(&sha),
                )
                .unwrap();
            }
            _ => {
                std::fs::create_dir_all(cache.join("precompiled").join(&sha)).unwrap();
                std::os::unix::fs::symlink(
                    elsewhere.join(&sha).join("model.pkl"),
                    cache.join("precompiled").join(&sha).join("model.pkl"),
                )
                .unwrap();
            }
        }
        let error =
            super::super::ensure_fallible(&super::super::agent(5), &model, &cache, &mut |_| Ok(()))
                .expect_err("symlinked pickle reused");
        assert_eq!(
            super::super::delivery_error::classify(&error).code,
            "dns",
            "{link}"
        );
        assert!(!cache.join(model.cache_filename()).exists(), "{link}");
    }
}

/// Boot-time preparation without `--retry-network` must not hold the boot on
/// a missing network: one failed lookup ends it with the network outcome the
/// launcher maps to "internal model now, eGPU from the background delivery".
#[test]
fn a_foreground_lookup_failure_returns_network_unavailable_at_once() {
    let root = tempfile::tempdir().unwrap();
    let paths = Paths {
        models: root.path().join("models"),
        cache: root.path().join("cache"),
        assets: root.path().join("assets"),
    };
    std::fs::create_dir_all(&paths.cache).unwrap();
    let started = Instant::now();
    let outcome = prepare_for_startup(
        &paths,
        &format!("https://{}.invalid/manifest.json", "a".repeat(64)),
        false,
        &AtomicBool::new(false),
    )
    .unwrap();
    assert_eq!(outcome, Delivery::NetworkUnavailable);
    assert!(
        started.elapsed() < Duration::from_secs(20),
        "{:?}",
        started.elapsed()
    );
    assert_eq!(status(&paths.cache).unwrap()["error_code"], "dns");
}
