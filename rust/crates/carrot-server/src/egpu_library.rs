//! Model library API and offroad maintenance from carrot's
//! `server/features/egpu_model.py` (`api_library`, `library_maintenance`).
use crate::http::{Body, RequestBody};
use http_body_util::BodyExt;
use hyper::{Method, Request, Response, StatusCode};
use openpilot_usbgpu::library::Library;
use std::path::Path;

pub const ROUTE: &str = "/api/egpu/model/library";

/// The comma's own driving model (`InternalDrivingModel` = index here).
/// drivingd reads it when it starts, so a change applies from the next drive.
/// Keep in the order of drivingd's `internal_model::MODELS`.
const INTERNAL_KEY: &str = "InternalDrivingModel";
const INTERNAL_MODELS: [(&str, &str, &str); 4] = [
    ("cd210", "CD210", "driving-models"),
    ("cheddar", "Cheddar", "driving-models-cheddar"),
    ("popv2", "POPv2", "driving-models-popv2"),
    ("scarab", "Scarab", "driving-models-scarab"),
];

fn internal_status(repository: &Path) -> serde_json::Value {
    let params = openpilot_params::Params::for_runtime().ok();
    let read = |key| {
        params
            .as_ref()
            .and_then(|params| params.get(key).ok().flatten())
    };
    let value = read(INTERNAL_KEY).unwrap_or_default();
    let index = std::str::from_utf8(value.trim_ascii())
        .ok()
        .and_then(|text| text.parse::<usize>().ok())
        .filter(|index| *index < INTERNAL_MODELS.len())
        .unwrap_or(0);
    // What drivingd actually loaded on the last start: {selected, running,
    // error}. Missing until the first drive after the comma starts.
    let last = read("InternalDrivingModelStatus")
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .unwrap_or(serde_json::Value::Null);
    let models = internal_models(repository, index);
    serde_json::json!({
        "selected": INTERNAL_MODELS[index].0,
        "models": models,
        "last": last,
    })
}

/// The dropdown lists only models whose bundle unpacked (`current.json`), so
/// a missing one (e.g. Cheddar, POPv2) is not offered. The saved choice is
/// always kept, marked unavailable, so the web never shows a different model.
fn internal_models(repository: &Path, selected: usize) -> Vec<serde_json::Value> {
    INTERNAL_MODELS
        .iter()
        .enumerate()
        .filter_map(|(index, (id, name, directory))| {
            let available = repository
                .join("rust/bin")
                .join(directory)
                .join("current.json")
                .is_file();
            (available || index == selected)
                .then(|| serde_json::json!({"id": id, "name": name, "available": available}))
        })
        .collect()
}

fn internal_index(key: &str) -> Result<usize, String> {
    INTERNAL_MODELS
        .iter()
        .position(|(id, _, _)| *id == key)
        .ok_or_else(|| "unknown internal model".into())
}

fn select_internal(key: &str) -> Result<(), String> {
    let index = internal_index(key)?;
    openpilot_params::Params::for_runtime()
        .and_then(|params| params.put(INTERNAL_KEY, index.to_string().as_bytes()))
        .map_err(|error| error.to_string())
}

/// `model_library.status()` for the status payload.
pub fn status(repository: &Path) -> serde_json::Value {
    let mut value = Library::for_runtime(repository)
        .status()
        .unwrap_or_else(|error| serde_json::json!({"error": error.to_string()}));
    value["internal_model"] = internal_status(repository);
    value
}

fn reply(code: StatusCode, value: serde_json::Value) -> Response<Body> {
    let mut response = Response::new(Body::from(value.to_string()));
    *response.status_mut() = code;
    response.headers_mut().insert(
        hyper::header::CONTENT_TYPE,
        hyper::header::HeaderValue::from_static("application/json; charset=utf-8"),
    );
    response
}

pub async fn handle(request: Request<RequestBody>, repository: &Path) -> Response<Body> {
    if request.method() != Method::POST {
        return reply(
            StatusCode::METHOD_NOT_ALLOWED,
            serde_json::json!({"ok": false, "error": "405"}),
        );
    }
    let Ok(collected) = request.into_body().collect().await else {
        return reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": "invalid body"}),
        );
    };
    let bytes = collected.to_bytes();
    let repository = repository.to_owned();
    let result = tokio::task::spawn_blocking(move || -> Result<serde_json::Value, String> {
        let body: serde_json::Value =
            serde_json::from_slice(&bytes).map_err(|_| "invalid model action")?;
        let fields = body.as_object().ok_or("invalid model action")?;
        if fields.len() != 2 || !fields.contains_key("action") || !fields.contains_key("model") {
            return Err("invalid model action".into());
        }
        let library = Library::for_runtime(&repository);
        let key = body["model"].as_str().unwrap_or_default();
        if body["action"] == "internal" {
            select_internal(key)?;
            let mut status = library.status().map_err(|e| e.to_string())?;
            status["internal_model"] = internal_status(&repository);
            return Ok(serde_json::json!({"ok": true, "library": status}));
        }
        let available = library.available().map_err(|e| e.to_string())?;
        if body["action"] != "select" || !available.contains_key(key) {
            return Err("unknown model action".into());
        }
        library.select(key).map_err(|e| e.to_string())?;
        let mut status = library.status().map_err(|e| e.to_string())?;
        status["internal_model"] = internal_status(&repository);
        Ok(serde_json::json!({"ok": true, "library": status}))
    })
    .await;
    match result {
        Ok(Ok(value)) => reply(StatusCode::OK, value),
        Ok(Err(error)) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error}),
        ),
        Err(error) => reply(
            StatusCode::CONFLICT,
            serde_json::json!({"ok": false, "error": error.to_string()}),
        ),
    }
}

/// `library_maintenance`: apply catalog retirements every 30 s offroad.
pub fn start_maintenance(repository: &Path, params: Option<openpilot_params::Params>) {
    let Some(params) = params else {
        return;
    };
    let library = Library::for_runtime(repository);
    let _ = std::thread::Builder::new()
        .name("model-library".into())
        .spawn(move || loop {
            let offroad = || {
                params.get_bool("IsOffroad").unwrap_or(false)
                    && !params.get_bool("IsOnroad").unwrap_or(false)
            };
            library.reconcile_retired(&offroad);
            std::thread::sleep(std::time::Duration::from_secs(30));
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ids(models: &[serde_json::Value]) -> Vec<&str> {
        models.iter().map(|m| m["id"].as_str().unwrap()).collect()
    }

    #[test]
    fn internal_dropdown_hides_models_that_are_not_installed() {
        let repository = tempfile::tempdir().unwrap();
        for directory in ["driving-models", "driving-models-scarab"] {
            let dir = repository.path().join("rust/bin").join(directory);
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(dir.join("current.json"), "{}").unwrap();
        }
        // Saved indices on devices: 0 = CD210, 3 = Scarab.
        assert_eq!(internal_index("cd210"), Ok(0));
        assert_eq!(internal_index("scarab"), Ok(3));
        assert_eq!(INTERNAL_MODELS[3].0, "scarab");
        for selected in [0, 3] {
            let models = internal_models(repository.path(), selected);
            assert_eq!(ids(&models), ["cd210", "scarab"]);
            assert!(models.iter().all(|m| m["available"] == true));
        }
        // A saved choice whose bundle is missing stays listed, marked.
        let models = internal_models(repository.path(), 1);
        assert_eq!(ids(&models), ["cd210", "cheddar", "scarab"]);
        assert_eq!(models[1]["available"], false);
        assert!(internal_index("nope").is_err());
    }
}
