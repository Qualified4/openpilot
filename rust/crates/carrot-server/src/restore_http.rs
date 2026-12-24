use crate::{
    http::{Application, Body},
    http_request::read_json_detailed,
    http_response::{json_response, text},
    json_fields::fields,
    param_qr,
    param_restore::Restore,
    settings::Catalog,
    Error, Value,
};
use hyper::{header, Method, Request, Response, StatusCode};
use std::{
    io::Read,
    os::unix::fs::{FileTypeExt, OpenOptionsExt},
    sync::Arc,
};

pub(crate) async fn download<T>(request: &Request<T>, path: &std::path::Path) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    if !matches!(request.method(), &Method::GET | &Method::HEAD) {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static("GET,HEAD"));
        return response;
    }
    if !path.exists() {
        return rejected(StatusCode::NOT_FOUND, "file not found", head);
    }
    // Retain the native non-regular-file guard: opening a FIFO must not park a worker.
    if std::fs::metadata(path).is_ok_and(|meta| meta.file_type().is_fifo()) {
        return rejected(
            StatusCode::FORBIDDEN,
            "backup path is not a regular file",
            head,
        );
    }
    let path = path.to_owned();
    let result = tokio::task::spawn_blocking(move || -> Result<Value, Error> {
        let mut file = std::fs::OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NONBLOCK)
            .open(&path)
            .map_err(|error| {
                if error.kind() == std::io::ErrorKind::NotFound {
                    Error::Io(error)
                } else {
                    crate::state::io_error(error, &path)
                }
            })?;
        let metadata = file.metadata()?;
        if metadata.is_dir() {
            return Err(crate::state::io_error(
                std::io::Error::from_raw_os_error(libc::EISDIR),
                &path,
            ));
        }
        if !metadata.is_file() {
            return Err(Error::Source("backup path is not a regular file".into()));
        }
        let mut text = String::new();
        file.read_to_string(&mut text)
            .map_err(|error| crate::state::io_error(error, &path))?;
        let values = Value::parse(&text)?;
        crate::params::filter_backup(&values)
    })
    .await;
    match result {
        Ok(Ok(values)) => {
            let mut response = reply(StatusCode::OK, values, head);
            response.headers_mut().insert(
                header::CONTENT_DISPOSITION,
                header::HeaderValue::from_static("attachment; filename=params_backup.json"),
            );
            response.headers_mut().insert(
                header::CACHE_CONTROL,
                header::HeaderValue::from_static("no-store"),
            );
            response
        }
        Ok(Err(Error::Io(error))) if error.kind() == std::io::ErrorKind::NotFound => {
            rejected(StatusCode::NOT_FOUND, "file not found", head)
        }
        Ok(Err(error)) => rejected(StatusCode::INTERNAL_SERVER_ERROR, &error.to_string(), head),
        Err(_) => failure(head),
    }
}

pub(crate) fn matches(path: &str, method: &Method) -> bool {
    path == "/api/params_qr_backup"
        || (matches!(
            path,
            "/api/params_restore_preview" | "/api/params_restore_json" | "/api/params_restore"
        ) && !matches!(method, &Method::GET | &Method::HEAD))
}

fn failure(head: bool) -> Response<Body> {
    text(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble",
        head,
    )
}
fn reply(status: StatusCode, value: Value, head: bool) -> Response<Body> {
    json_response(status, value, head, "").unwrap_or_else(|_| failure(head))
}
fn rejected(status: StatusCode, error: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([("ok", Value::Bool(false)), ("error", Value::text(error))]),
        head,
    )
}
fn catalog(app: &Application, params: &crate::params::Backend) -> Result<Catalog, Error> {
    app.catalog(params)
        .or_else(|_| Catalog::from_data(Value::object([("params", Value::Array(Vec::new()))])))
}

fn process(
    app: &Application,
    body: &Value,
    backup: bool,
    preview: bool,
    raw: bool,
) -> Result<Value, Error> {
    let mut params = app
        .params
        .lock()
        .map_err(|_| Error::Source("Params lock poisoned".into()))?;
    let mut response = Value::object([("ok", Value::Bool(true))]);
    if backup {
        let values = params.backup_values()?;
        if let (Value::Object(response), Value::Object(payload)) = (
            &mut response,
            param_qr::Codec::with_provider(&params, &app.qr_dependency).build(&values)?,
        ) {
            response.extend(payload);
        }
        return Ok(response);
    }
    if raw {
        let catalog = catalog(app, &params)?;
        let mut restore = Restore::new(&mut params, &catalog, &app.history);
        crate::json_fields::set(
            &mut response,
            "result",
            restore.restore_values(body, &Value::text("restore"))?,
        )?;
        crate::param_restore::fail_when_nothing_was_saved(&mut response)?;
        return Ok(response);
    }
    fields(body)?;
    let data = if matches!(body.get("values"), Value::Object(_)) {
        body.get("values")
    } else {
        body.get("payload")
    };
    let values = param_qr::Codec::with_provider(&params, &app.qr_dependency).parse(data)?;
    let keys = if matches!(body.get("keys"), Value::Array(_)) {
        body.get("keys")
    } else {
        &Value::Null
    };
    crate::param_restore::selected_keys(keys)?;
    let catalog = catalog(app, &params)?;
    let mut restore = Restore::new(&mut params, &catalog, &app.history);
    if preview {
        crate::json_fields::set(&mut response, "preview", restore.preview(&values, keys)?)?;
    } else if let Value::Object(result) = restore.apply(&values, keys, &Value::text("restore"))? {
        if let Value::Object(response) = &mut response {
            response.extend(result);
        }
        crate::param_restore::fail_when_nothing_was_saved(&mut response)?;
    }
    Ok(response)
}

pub(crate) async fn handle(
    request: Request<crate::http::RequestBody>,
    app: Arc<Application>,
    path: &str,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    let backup = path == "/api/params_qr_backup";
    let multipart = path == "/api/params_restore";
    if (backup && !matches!(request.method(), &Method::GET | &Method::HEAD))
        || (!backup && request.method() != Method::POST)
    {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response.headers_mut().insert(
            header::ALLOW,
            header::HeaderValue::from_static(if backup { "GET,HEAD" } else { "GET,HEAD,POST" }),
        );
        return response;
    }
    if app.params.lock().is_ok_and(|params| !params.has_params()) {
        return rejected(
            StatusCode::INTERNAL_SERVER_ERROR,
            "Params/ParamKeyType not available",
            head,
        );
    }
    let error_status = if backup || multipart {
        StatusCode::INTERNAL_SERVER_ERROR
    } else {
        StatusCode::BAD_REQUEST
    };
    let body = if backup {
        Value::Null
    } else if multipart {
        let data = match crate::params_multipart::first_file(request).await {
            Ok(crate::params_multipart::FirstFile::Data(data)) => data,
            Ok(crate::params_multipart::FirstFile::MissingFileField) => {
                return rejected(StatusCode::BAD_REQUEST, "missing file field", head);
            }
            Err(error) => {
                if let Some(response) = crate::http_response::parser_response(&error, head) {
                    return response;
                }
                return rejected(error_status, &error.to_string(), head);
            }
        };
        match Value::parse(&String::from_utf8_lossy(&data)) {
            Ok(body @ Value::Object(_)) => body,
            Ok(_) => {
                return rejected(
                    StatusCode::BAD_REQUEST,
                    "bad json format (must be object)",
                    head,
                )
            }
            Err(error) => return rejected(error_status, &error.to_string(), head),
        }
    } else {
        match read_json_detailed(request).await {
            Ok(body) => body,
            Err(error) => {
                if let Some(response) = crate::http_response::parser_response(&error, head) {
                    return response;
                }
                return rejected(error_status, &error.to_string(), head);
            }
        }
    };
    let preview = path.ends_with("_preview");
    match tokio::task::spawn_blocking(move || process(&app, &body, backup, preview, multipart))
        .await
    {
        Ok(Ok(value)) => {
            let status = if value.get("ok").truth() {
                StatusCode::OK
            } else {
                StatusCode::INTERNAL_SERVER_ERROR
            };
            let mut response = reply(status, value, head);
            if backup {
                response.headers_mut().insert(
                    header::CACHE_CONTROL,
                    header::HeaderValue::from_static("no-store"),
                );
            }
            response
        }
        Ok(Err(error)) => rejected(error_status, &error.to_string(), head),
        Err(error) => rejected(error_status, &error.to_string(), head),
    }
}
