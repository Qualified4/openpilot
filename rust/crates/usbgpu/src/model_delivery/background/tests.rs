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
    assert!(!worker.join().unwrap().unwrap());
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
