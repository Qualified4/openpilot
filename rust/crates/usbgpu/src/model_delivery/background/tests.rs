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
