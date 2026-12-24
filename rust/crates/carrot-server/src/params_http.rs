use crate::{
    http::{read_json, Application, Body},
    http_response::{json_response, text},
    json_fields::{fields, set},
    param_changes::{text::equal, Change},
    param_coercion::{lift_to_nonzero_min, python_float, rounded},
    param_restore::read_setting_value,
    Error, Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use openpilot_hardware_info::HardwareInfo;
use std::sync::Arc;

fn reply(status: StatusCode, value: Value, head: bool) -> Response<Body> {
    json_response(status, value, head, "").unwrap_or_else(|_| failure(head))
}
fn reject(status: StatusCode, message: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        head,
    )
}
fn failure(head: bool) -> Response<Body> {
    text(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble",
        head,
    )
}
pub(crate) fn device_type() -> String {
    let value = if std::path::Path::new("/TICI").is_file() {
        openpilot_hardware_info::Tici::default().get_device_type()
    } else {
        openpilot_hardware_info::Pc.get_device_type()
    };
    value.unwrap_or_else(|_| "unknown".into())
}
fn bulk(app: &Application, names: &str) -> Result<Value, Error> {
    let params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    let catalog = app.catalog(&params).ok();
    let definitions = catalog
        .as_ref()
        .map_or(&Value::Null, |catalog| &catalog.by_name);
    let mut values = Value::Object(Vec::new());
    let names: Vec<_> = names.split(',').filter(|name| !name.is_empty()).collect();
    let ccnc = params.ccnc_support();
    for &name in names.iter().filter(|name| **name != "DeviceType") {
        let definition = definitions.get(name);
        if crate::params::ccnc_internal_setting(name)
            || (!ccnc.hda1 && name == openpilot_params::ccnc_display::OPTION)
            || (!ccnc.camera_scc && name == openpilot_params::ccnc_display::TRAFFIC)
        {
            continue;
        }
        let default = if definition.has("default") {
            definition.get("default").clone()
        } else {
            Value::integer(0)
        };
        set(
            &mut values,
            name,
            read_setting_value(&params, name, &default),
        )?;
    }
    if names.contains(&"DeviceType") {
        set(&mut values, "DeviceType", Value::text(&device_type()))?;
    }
    app.history.observe(&values, Some(definitions))?;
    Ok(Value::object([
        ("ok", Value::Bool(true)),
        ("values", values),
    ]))
}

fn set_value(app: &Application, body: &Value) -> Result<(StatusCode, Value), Error> {
    fields(body)?;
    let name_value = body.get("name");
    if !name_value.truth() {
        return Ok((
            StatusCode::BAD_REQUEST,
            Value::object([
                ("ok", Value::Bool(false)),
                ("error", Value::text("missing name")),
            ]),
        ));
    }
    let name = name_value.string()?;
    if crate::params::internal_session(&name) {
        return Ok((
            StatusCode::FORBIDDEN,
            Value::object([
                ("ok", Value::Bool(false)),
                (
                    "error",
                    Value::text(if name == "TailscaleEnabled" {
                        "Use /api/tailscale to change TailscaleEnabled"
                    } else if name == openpilot_params::TORQUE_INDIVIDUAL {
                        "torque migration is internal"
                    } else if crate::params::ccnc_internal_setting(&name) {
                        "CCNC setting is internal or retired"
                    } else {
                        "driver monitoring is controlled by the vehicle CANCEL gesture"
                    }),
                ),
            ]),
        ));
    }
    let mut params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    let catalog = app.catalog(&params).ok();
    let definition = catalog
        .as_ref()
        .map(|catalog| catalog.by_name.get(&name))
        .filter(|definition| !matches!(definition, Value::Null));
    let default = definition.map_or(&Value::Null, |definition| definition.get("default"));
    let previous = read_setting_value(&params, &name, default);
    let mut value = body.get("value").clone();
    if let Some(definition) = definition {
        let bounds = [definition.get("min"), definition.get("max")];
        if bounds
            .iter()
            .all(|bound| matches!(bound, Value::Integer(_) | Value::Float(_) | Value::Bool(_)))
        {
            if let Ok(mut number) = python_float(&value) {
                if let (Ok(minimum), Ok(maximum)) = (bounds[0].float(), bounds[1].float()) {
                    if number < minimum {
                        number = minimum;
                    }
                    if number > maximum {
                        number = maximum;
                    }
                    number = lift_to_nonzero_min(number, definition);
                    let clamped = Value::Float(number);
                    if [bounds[0], bounds[1], definition.get("default")]
                        .iter()
                        .all(|number| matches!(number, Value::Integer(_) | Value::Bool(_)))
                    {
                        if let Ok(integer) = rounded(&clamped) {
                            value = Value::Integer(integer);
                        }
                    } else {
                        value = clamped;
                    }
                }
            }
        }
    }
    if let Ok(Some(message)) = params.ccnc_setting_rejection(&name, &value) {
        return Ok((
            StatusCode::FORBIDDEN,
            Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        ));
    }
    match params.store(&name, &value, definition) {
        Ok(true) => {}
        Ok(false) => value = read_setting_value(&params, &name, default),
        Err(error) => {
            let mut response = Value::object([
                ("ok", Value::Bool(false)),
                ("error", Value::text(&error.to_string())),
            ]);
            if crate::param_restore::not_saved(&error) {
                set(&mut response, "error_code", Value::text("PARAM_NOT_SAVED"))?;
                set(
                    &mut response,
                    "error_detail",
                    Value::text(crate::param_restore::save_failure_detail(
                        &error.to_string(),
                    )),
                )?;
            }
            return Ok((StatusCode::INTERNAL_SERVER_ERROR, response));
        }
    }
    if !equal(&previous, &value) {
        app.history.append(Change {
            name: name_value,
            previous: &previous,
            next: &value,
            source: body.get("source"),
            engaged: app.drive_engaged(),
        });
    }
    Ok((
        StatusCode::OK,
        Value::object([
            ("ok", Value::Bool(true)),
            ("name", name_value.clone()),
            ("value", value),
            ("has_params", Value::Bool(params.has_params())),
        ]),
    ))
}

pub(crate) async fn handle(
    request: Request<crate::http::RequestBody>,
    app: Arc<Application>,
    path: &str,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    let bulk_route = path == "/api/params_bulk";
    if (bulk_route && !matches!(request.method(), &Method::GET | &Method::HEAD))
        || (!bulk_route && request.method() != Method::POST)
    {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response.headers_mut().insert(
            header::ALLOW,
            header::HeaderValue::from_static(if bulk_route {
                "GET,HEAD"
            } else {
                "GET,HEAD,POST"
            }),
        );
        return response;
    }
    let result = if bulk_route {
        let names = url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
            .find(|(key, _)| key == "names")
            .map(|(_, value)| value.into_owned())
            .unwrap_or_default();
        if names.is_empty() {
            return reject(StatusCode::BAD_REQUEST, "missing names", head);
        }
        tokio::task::spawn_blocking(move || bulk(&app, &names).map(|value| (StatusCode::OK, value)))
            .await
    } else {
        let body = match read_json(request).await {
            Ok(body) => body,
            Err(error) => {
                if let Some(response) = crate::http_response::parser_response(&error, head) {
                    return response;
                }
                return reject(StatusCode::BAD_REQUEST, "invalid json", head);
            }
        };
        tokio::task::spawn_blocking(move || set_value(&app, &body)).await
    };
    match result {
        Ok(Ok((status, value))) => reply(status, value, head),
        Ok(Err(error)) => {
            eprintln!("Params request: {error}");
            failure(head)
        }
        Err(error) => {
            eprintln!("Params task: {error}");
            failure(head)
        }
    }
}

#[cfg(test)]
mod bvm_reverse_tests {
    use super::*;
    use crate::{config::Config, params::Backend};

    fn app(root: &std::path::Path) -> Arc<Application> {
        let settings = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../openpilot/selfdrive/carrot_settings.json");
        let config = Config::at(root, &root.join("data"), &settings);
        let params = openpilot_params::Params::for_runtime_at(&root.join("params")).unwrap();
        Application::new(config.clone(), Backend::native(params, config.state))
    }

    /// Each choice is stored as the integer file and survives a new server and
    /// the manager-start clears; out-of-range input clamps to the catalog.
    #[test]
    fn web_choice_is_stored_and_kept_across_restart_and_clears() {
        let root = tempfile::tempdir().unwrap();
        for (input, stored) in [("0", "0"), ("1", "1"), ("2", "2"), ("7", "2")] {
            let body = Value::object([
                ("name", Value::text("CanfdBvmReverse")),
                ("value", Value::parse(input).unwrap()),
            ]);
            let (status, reply) = set_value(&app(root.path()), &body).unwrap();
            assert_eq!(status, StatusCode::OK, "{reply:?}");
            let fresh =
                openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
            assert_eq!(
                fresh.get("CanfdBvmReverse").unwrap().as_deref(),
                Some(stored.as_bytes())
            );
        }
        let params = openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
        for flag in [
            openpilot_params::CLEAR_ON_MANAGER_START,
            openpilot_params::CLEAR_ON_ONROAD_TRANSITION,
            openpilot_params::CLEAR_ON_OFFROAD_TRANSITION,
            openpilot_params::CLEAR_ON_IGNITION_ON,
            openpilot_params::DEVELOPMENT_ONLY,
        ] {
            params.clear(flag).unwrap();
        }
        let fresh = openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
        assert_eq!(
            fresh.get("CanfdBvmReverse").unwrap().as_deref(),
            Some(&b"2"[..])
        );
    }

    #[test]
    fn show_mici_face_web_0_1_is_stored_and_persists() {
        let root = tempfile::tempdir().unwrap();
        for (input, stored) in [("0", "0"), ("1", "1"), ("0", "0")] {
            let body = Value::object([
                ("name", Value::text("ShowMiciFace")),
                ("value", Value::parse(input).unwrap()),
            ]);
            let (status, reply) = set_value(&app(root.path()), &body).unwrap();
            assert_eq!(status, StatusCode::OK, "{reply:?}");
            let fresh =
                openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
            assert_eq!(
                fresh.get("ShowMiciFace").unwrap().as_deref(),
                Some(stored.as_bytes())
            );
        }
        let params = openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
        for flag in [
            openpilot_params::CLEAR_ON_MANAGER_START,
            openpilot_params::CLEAR_ON_ONROAD_TRANSITION,
            openpilot_params::CLEAR_ON_OFFROAD_TRANSITION,
            openpilot_params::CLEAR_ON_IGNITION_ON,
            openpilot_params::DEVELOPMENT_ONLY,
        ] {
            params.clear(flag).unwrap();
        }
        let fresh = openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
        assert_eq!(
            fresh.get("ShowMiciFace").unwrap().as_deref(),
            Some(&b"0"[..])
        );
    }

    fn saved(root: &std::path::Path, name: &str) -> Option<Vec<u8>> {
        std::fs::read(root.join("params/d").join(name)).ok()
    }

    #[test]
    fn a_setting_that_was_not_written_is_an_error_without_history() {
        use std::os::unix::fs::PermissionsExt;
        let root = tempfile::tempdir().unwrap();
        let app = app(root.path());
        let body = |value: &str| {
            Value::object([
                ("name", Value::text("ShowMiciFace")),
                ("value", Value::parse(value).unwrap()),
            ])
        };
        assert_eq!(set_value(&app, &body("1")).unwrap().0, StatusCode::OK);
        let history = || {
            app.history
                .read(50, &Value::Null, &Value::Null)
                .unwrap()
                .encode()
                .unwrap()
        };
        let before = history();
        let directory = std::fs::canonicalize(root.path().join("params/d")).unwrap();
        let mode = |bits| {
            for path in [directory.as_path(), &root.path().join("params")] {
                std::fs::set_permissions(path, std::fs::Permissions::from_mode(bits)).unwrap();
            }
        };
        mode(0o500);
        let (status, reply) = set_value(&app, &body("0")).unwrap();
        mode(0o700);
        assert_eq!(status, StatusCode::INTERNAL_SERVER_ERROR, "{reply:?}");
        assert!(!reply.get("ok").truth());
        assert_eq!(
            saved(root.path(), "ShowMiciFace").as_deref(),
            Some(&b"1"[..])
        );
        assert_eq!(history(), before);
    }

    #[test]
    fn a_restore_names_the_setting_that_was_not_written() {
        let root = tempfile::tempdir().unwrap();
        let app = app(root.path());
        // A directory in the file's place makes only this one write fail.
        std::fs::create_dir_all(root.path().join("params/d/IsMetric/x")).unwrap();
        let restore = |json: &str| {
            let mut params = app.params.lock().unwrap();
            let catalog = app.catalog(&params).unwrap();
            let result = crate::param_restore::Restore::new(&mut params, &catalog, &app.history)
                .restore_values(&Value::parse(json).unwrap(), &Value::text("restore"))
                .unwrap();
            let mut response = Value::object([("ok", Value::Bool(true)), ("result", result)]);
            crate::param_restore::fail_when_nothing_was_saved(&mut response).unwrap();
            response
        };
        let partly = restore(r#"{"IsMetric":1,"ShowMiciFace":1}"#);
        assert!(partly.get("ok").truth());
        let text = partly.get("result").encode().unwrap();
        let result: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert_eq!(result["ok_cnt"], 1);
        assert_eq!(result["fail_cnt"], 1);
        assert_eq!(result["fails"][0]["key"], "IsMetric");
        assert_eq!(
            saved(root.path(), "ShowMiciFace").as_deref(),
            Some(&b"1"[..])
        );
        let recorded = app
            .history
            .read(50, &Value::Null, &Value::Null)
            .unwrap()
            .encode()
            .unwrap();
        assert!(recorded.contains("ShowMiciFace") && !recorded.contains("IsMetric"));

        let nothing = restore(r#"{"IsMetric":1}"#);
        assert!(!nothing.get("ok").truth());
        assert!(nothing.get("error_code").text_eq("PARAM_NOT_SAVED"));
    }
}
