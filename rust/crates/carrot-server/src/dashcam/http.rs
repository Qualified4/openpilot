use super::{
    cache::Service,
    delete::{self, DeleteError, RuntimeState},
    pages, Failure,
};
use crate::{
    http::{Application, Body, RequestBody},
    http_response::{json_response, text},
    Error, Value,
};
use hyper::{
    header::{self, HeaderValue},
    Method, Request, Response, StatusCode,
};
use std::sync::Arc;

enum Route<'a> {
    Routes,
    RouteDelete(&'a str),
    Segments(&'a str),
    Recent,
    ReadState,
}
fn decoded_is(value: &str, literal: &str) -> bool {
    percent_encoding::percent_decode_str(value)
        .decode_utf8()
        .is_ok_and(|value| value == literal)
}
fn route(path: &str) -> Option<Route<'_>> {
    let rest = path.strip_prefix('/')?;
    let mut parts = rest.splitn(4, '/');
    if !decoded_is(parts.next()?, "api") || !decoded_is(parts.next()?, "dashcam") {
        return None;
    }
    let kind = parts.next()?;
    let tail = parts.next();
    if decoded_is(kind, "routes") {
        return match tail {
            None => Some(Route::Routes),
            Some(raw) if !raw.is_empty() => Some(Route::RouteDelete(raw)),
            Some(_) => None,
        };
    }
    if decoded_is(kind, "segments") {
        let raw = tail.filter(|value| !value.is_empty() && !value.contains('/'))?;
        return Some(Route::Segments(raw));
    }
    if tail.is_some() {
        return None;
    }
    if decoded_is(kind, "recent") {
        Some(Route::Recent)
    } else if decoded_is(kind, "read-state") {
        Some(Route::ReadState)
    } else {
        None
    }
}
pub fn matches(path: &str) -> bool {
    route(path).is_some()
}
fn query(request: &Request<RequestBody>, name: &str) -> Option<String> {
    url::form_urlencoded::parse(request.uri().query().unwrap_or("").as_bytes())
        .find(|(key, _)| key == name)
        .map(|(_, value)| value.into_owned())
}
fn reply(status: u16, value: Value, head: bool) -> Response<Body> {
    json_response(
        StatusCode::from_u16(status).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR),
        value,
        head,
        "",
    )
    .unwrap_or_else(|_| failed(head))
}
fn rejected(status: u16, message: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        head,
    )
}
fn rejected_code(status: u16, code: &str, message: &str, head: bool) -> Response<Body> {
    reply(
        status,
        Value::object([
            ("ok", Value::Bool(false)),
            ("error", Value::text(message)),
            ("error_code", Value::text(code)),
        ]),
        head,
    )
}
fn failed(head: bool) -> Response<Body> {
    let mut response = text(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble",
        head,
    );
    response
        .headers_mut()
        .insert(header::CONNECTION, HeaderValue::from_static("close"));
    response
        .extensions_mut()
        .insert(hyper::ext::CloseAfterResponse);
    response
}
fn state_payload(value: Value) -> Value {
    let mut result = Value::object([("ok", Value::Bool(true))]);
    if let (Value::Object(result), Value::Object(fields)) = (&mut result, value) {
        result.extend(fields);
    }
    result
}
fn parse_is_onroad_strict(bytes: Option<&[u8]>) -> Result<bool, ()> {
    match bytes {
        Some(b"0") => Ok(false),
        Some(b"1") => Ok(true),
        _ => Err(()),
    }
}

fn parse_current_route_strict(bytes: Option<Vec<u8>>) -> Result<Option<String>, ()> {
    match bytes {
        None => Ok(None),
        Some(raw) => {
            let text = String::from_utf8(raw).map_err(|_| ())?;
            let trimmed = text.trim();
            if trimmed.is_empty() {
                Ok(None)
            } else {
                Ok(Some(trimmed.to_owned()))
            }
        }
    }
}

pub(super) fn runtime_state_from_backend(
    params: &crate::params::Backend,
    engaged: bool,
) -> RuntimeState {
    let onroad = params
        .read_raw_uncached("IsOnroad")
        .ok()
        .and_then(|bytes| parse_is_onroad_strict(bytes.as_deref()).ok());
    let current_route = params
        .read_raw_uncached("CurrentRoute")
        .ok()
        .and_then(|bytes| parse_current_route_strict(bytes).ok());
    match (onroad, current_route) {
        (Some(is_onroad), Some(current_route)) => RuntimeState {
            is_onroad: is_onroad || engaged,
            current_route,
            state_unavailable: false,
        },
        (Some(is_onroad), None) => RuntimeState {
            is_onroad: is_onroad || engaged,
            current_route: None,
            state_unavailable: true,
        },
        (None, _) => RuntimeState {
            is_onroad: engaged,
            current_route: None,
            state_unavailable: true,
        },
    }
}

pub(crate) fn runtime_state(app: &Application) -> RuntimeState {
    let engaged = app.drive_engaged();
    let Ok(params) = app.params.lock() else {
        return RuntimeState {
            is_onroad: engaged,
            current_route: None,
            state_unavailable: true,
        };
    };
    runtime_state_from_backend(&params, engaged)
}
async fn write_state(
    request: Request<RequestBody>,
    service: Arc<Service>,
    head: bool,
) -> Response<Body> {
    let body = match crate::http_request::read_json_detailed(request).await {
        Ok(value) => value,
        Err(error) => {
            if let Some(response) = crate::http_response::parser_response(&error, head) {
                return response;
            }
            Value::Object(Vec::new())
        }
    };
    if !matches!(body, Value::Object(_)) {
        return rejected(400, "bad request", head);
    }
    let result = tokio::task::spawn_blocking(move || {
        service
            .read_state
            .write(body.get("recentSegment"), service.wall())
    })
    .await;
    match result {
        Ok(Ok(value)) => reply(200, state_payload(value), head),
        Ok(Err(Failure::InvalidRecent)) => rejected(400, "invalid recent segment", head),
        Ok(Err(Failure::Runtime(Error::Json(error))))
            if matches!(
                error.kind,
                "ValueError" | "UnicodeEncodeError" | "UnicodeDecodeError"
            ) =>
        {
            rejected(400, &error.to_string(), head)
        }
        Ok(Err(Failure::Http { .. } | Failure::Runtime(_))) | Err(_) => failed(head),
    }
}

pub async fn handle(request: Request<RequestBody>, app: Arc<Application>) -> Response<Body> {
    let service = Arc::clone(&app.dashcam);
    let road_viewer = Arc::clone(&app.road_viewer);
    let state_app = Arc::clone(&app);
    let state_reader: Arc<dyn Fn() -> RuntimeState + Send + Sync> =
        Arc::new(move || runtime_state(&state_app));
    handle_with_state(request, service, road_viewer, state_reader).await
}

pub async fn handle_with_state(
    request: Request<RequestBody>,
    service: Arc<Service>,
    road_viewer: Arc<super::road_viewer::Service>,
    read_state: Arc<dyn Fn() -> RuntimeState + Send + Sync>,
) -> Response<Body> {
    let head = request.method() == Method::HEAD;
    let Some(route) = route(request.uri().path()) else {
        return text(StatusCode::NOT_FOUND, "404: Not Found", head);
    };
    if let Route::RouteDelete(raw) = route {
        if request.method() != Method::DELETE {
            let mut result = text(
                StatusCode::METHOD_NOT_ALLOWED,
                "405: Method Not Allowed",
                head,
            );
            result
                .headers_mut()
                .insert(header::ALLOW, HeaderValue::from_static("DELETE"));
            return result;
        }
        let Ok(decoded) = percent_encoding::percent_decode_str(raw).decode_utf8() else {
            return rejected_code(400, "INVALID_ROUTE", "invalid route name", head);
        };
        let route_name = decoded.into_owned();
        let state_fn = Arc::clone(&read_state);
        let result = tokio::task::spawn_blocking(move || {
            delete::delete_route(&service, &route_name, move || state_fn())
        })
        .await;
        return match result {
            Ok(Ok(outcome)) => reply(200, delete::delete_payload(outcome), head),
            Ok(Err(DeleteError::Http {
                status,
                code,
                message,
            })) => rejected_code(status, code, &message, head),
            Ok(Err(DeleteError::Failure(error))) => rejected(500, &error.to_string(), head),
            Err(_) => rejected(500, "dashcam delete failed", head),
        };
    }
    let state = matches!(route, Route::ReadState);
    if state && request.method() == Method::POST {
        return write_state(request, service, head).await;
    }
    if !matches!(request.method(), &Method::GET | &Method::HEAD) {
        let mut result = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        result.headers_mut().insert(
            header::ALLOW,
            HeaderValue::from_static(if state { "GET,HEAD,POST" } else { "GET,HEAD" }),
        );
        return result;
    }
    let offset = pages::bounded(query(&request, "offset"), "offset", 0, 1_000_000);
    let sort = query(&request, "sort")
        .filter(|value| !value.is_empty())
        .unwrap_or_else(|| "asc".into());
    let descending = sort
        .trim_matches(|character: char| {
            character.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&character)
        })
        .to_lowercase()
        == "desc";
    let (result, bare_errors) = match route {
        Route::Routes => {
            let limit = pages::bounded(query(&request, "limit"), "limit", 40, 200);
            let segment_limit =
                pages::bounded(query(&request, "segment_limit"), "segment_limit", 10, 2000);
            let state_fn = Arc::clone(&read_state);
            (
                tokio::task::spawn_blocking(move || {
                    let runtime = state_fn();
                    pages::routes_payload(
                        &service,
                        &road_viewer,
                        &runtime,
                        offset,
                        limit,
                        segment_limit,
                        descending,
                    )
                })
                .await,
                false,
            )
        }
        Route::RouteDelete(_) => unreachable!("handled above"),
        Route::Segments(raw) => {
            let route = percent_encoding::percent_decode_str(raw)
                .decode_utf8_lossy()
                .into_owned();
            let limit = pages::bounded(query(&request, "limit"), "limit", 10, 2000);
            let state_fn = Arc::clone(&read_state);
            let result = tokio::task::spawn_blocking(move || {
                let runtime = state_fn();
                pages::segments_payload(
                    &service,
                    &road_viewer,
                    &runtime,
                    &route,
                    offset,
                    limit,
                    descending,
                )
            })
            .await;
            return match result {
                Ok(Ok(Some(value))) => reply(200, value, head),
                Ok(Ok(None)) => rejected(404, "route not found", head),
                Ok(Err(error)) => rejected(500, &error.to_string(), head),
                Err(_) => rejected(500, "dashcam operation failed", head),
            };
        }
        Route::Recent => {
            let limit = query(&request, "limit")
                .filter(|value| !value.is_empty())
                .and_then(|value| Value::text(&value).int().ok())
                .and_then(|value| num_traits::ToPrimitive::to_usize(&value));
            let Some(limit @ (2 | 5 | 10)) = limit else {
                return rejected(400, "limit must be one of 2, 5, 10", head);
            };
            (
                tokio::task::spawn_blocking(move || {
                    service.recent(limit).map(|segments| {
                        Value::object([
                            ("ok", Value::Bool(true)),
                            ("requested", Value::integer(limit)),
                            ("count", Value::integer(segments.len())),
                            ("segments", Value::Array(segments)),
                        ])
                    })
                })
                .await,
                false,
            )
        }
        Route::ReadState => (
            tokio::task::spawn_blocking(move || service.read_state.read().map(state_payload)).await,
            true,
        ),
    };
    match result {
        Ok(Ok(value)) => reply(200, value, head),
        Ok(Err(error)) if !bare_errors => rejected(500, &error.to_string(), head),
        Ok(Err(_)) | Err(_) => failed(head),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::symlink;

    async fn send_request(
        method: Method,
        uri: &str,
        service: Arc<Service>,
        viewer: Arc<super::super::road_viewer::Service>,
        state: RuntimeState,
    ) -> (StatusCode, serde_json::Value) {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (stream, _) = listener.accept().await.unwrap();
            let io = hyper_util::rt::TokioIo::new(stream);
            let _ = hyper::server::conn::http1::Builder::new()
                .keep_alive(false)
                .serve_connection(
                    io,
                    hyper::service::service_fn(move |req| {
                        let service = Arc::clone(&service);
                        let viewer = Arc::clone(&viewer);
                        let state = state.clone();
                        async move {
                            Ok::<_, std::convert::Infallible>(
                                handle_with_state(
                                    crate::http::decode_request(req),
                                    service,
                                    viewer,
                                    Arc::new(move || state.clone()),
                                )
                                .await,
                            )
                        }
                    }),
                )
                .await;
        });

        let response = if uri.contains("..") || uri.contains("%2e") {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            let mut stream = tokio::net::TcpStream::connect(addr).await.unwrap();
            let raw = format!(
                "{} {uri} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n",
                method.as_str()
            );
            stream.write_all(raw.as_bytes()).await.unwrap();
            let mut buf = Vec::new();
            stream.read_to_end(&mut buf).await.unwrap();
            let text = String::from_utf8_lossy(&buf);
            let status_code = text
                .lines()
                .next()
                .and_then(|line| line.split_whitespace().nth(1))
                .and_then(|code| code.parse::<u16>().ok())
                .unwrap_or(500);
            let body = text
                .split_once("\r\n\r\n")
                .map(|(_, body)| body)
                .unwrap_or("");
            let _ = server.await;
            let json = serde_json::from_str(body)
                .unwrap_or_else(|_| serde_json::Value::String(body.to_owned()));
            return (StatusCode::from_u16(status_code).unwrap(), json);
        } else {
            let client = reqwest::Client::new();
            let req_method = reqwest::Method::from_bytes(method.as_str().as_bytes()).unwrap();
            client
                .request(req_method, format!("http://{addr}{uri}"))
                .send()
                .await
                .unwrap()
        };
        let status = StatusCode::from_u16(response.status().as_u16()).unwrap();
        let bytes = response.bytes().await.unwrap();
        let _ = server.await;
        let json = serde_json::from_slice(&bytes)
            .unwrap_or_else(|_| serde_json::Value::String(String::from_utf8_lossy(&bytes).into()));
        (status, json)
    }

    #[tokio::test]
    async fn http_offroad_lock_age_controls_listing_and_deletion() {
        use std::time::{Duration, SystemTime};

        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let segment = root.join(format!("{route}--0"));
        fs::create_dir(&segment).unwrap();
        let rlog = segment.join("rlog.zst");
        let rlog_lock = segment.join("rlog.lock");
        let camera_lock = segment.join("fcamera.hevc.lock");
        fs::write(&rlog, b"log").unwrap();
        fs::write(&rlog_lock, b"").unwrap();
        fs::write(&camera_lock, b"").unwrap();

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let uploads =
            super::super::Uploads::for_test(root.clone(), temp.path().join("unused"), None);
        let viewer = Arc::new(super::super::road_viewer::Service::new(
            root.clone(),
            temp.path().join("state"),
            uploads,
        ));
        let uri = format!("/api/dashcam/routes/{route}");
        let request = |method, path, state| {
            send_request(
                method,
                path,
                Arc::clone(&service),
                Arc::clone(&viewer),
                state,
            )
        };

        let now = SystemTime::now();
        let old = now - Duration::from_secs(3 * 60 * 60);
        let recent = now - Duration::from_secs(10);
        let future = now + Duration::from_secs(600);
        let touch = |path: &std::path::Path, mtime| {
            fs::File::open(path)
                .unwrap()
                .set_times(fs::FileTimes::new().set_modified(mtime))
                .unwrap();
        };
        for path in [&segment, &rlog, &rlog_lock, &camera_lock] {
            touch(path, old);
        }
        let sibling = root.join(format!("{route}--1"));
        for (lock_mtime, add_recent_sibling) in [(recent, false), (future, false), (old, true)] {
            touch(&rlog_lock, lock_mtime);
            if add_recent_sibling {
                fs::create_dir(&sibling).unwrap();
                fs::write(sibling.join("rlog.zst"), b"log").unwrap();
            }
            let (status, listing) =
                request(Method::GET, "/api/dashcam/routes", RuntimeState::default()).await;
            assert_eq!(status, StatusCode::OK);
            let entry = &listing["routes"][0];
            assert_eq!(entry["isActive"], true);
            assert_eq!(entry["deletable"], false);
            assert_eq!(entry["deleteBlockReason"], "active_route");
            let (status, body) = request(Method::DELETE, &uri, RuntimeState::default()).await;
            assert_eq!(status, StatusCode::CONFLICT);
            assert_eq!(body["error_code"], "ACTIVE_ROUTE_BLOCKED");
            assert!(rlog_lock.exists() && camera_lock.exists());
        }
        // The only remaining segment has stale locks and must still appear on the list.
        fs::remove_dir_all(&sibling).unwrap();
        let (status, listing) =
            request(Method::GET, "/api/dashcam/routes", RuntimeState::default()).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(listing["routes"][0]["isActive"], false);
        assert_eq!(listing["routes"][0]["deletable"], true);
        let (status, body) = request(
            Method::DELETE,
            &uri,
            RuntimeState {
                is_onroad: true,
                ..RuntimeState::default()
            },
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(body["error_code"], "ONROAD_BLOCKED");
        assert!(rlog_lock.exists() && camera_lock.exists());
        let (status, body) = request(Method::DELETE, &uri, RuntimeState::default()).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(body["deletedSegments"], 1);
        assert!(!segment.exists());
    }

    #[tokio::test]
    async fn http_delete_route_end_to_end_guards_and_refresh() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route_ok = "0000042a--0123456789";
        let route_active = "0000042b--abcdef1234";
        for seg in [
            format!("{route_ok}--0"),
            format!("{route_ok}--1"),
            format!("{route_active}--0"),
        ] {
            let dir = root.join(&seg);
            fs::create_dir(&dir).unwrap();
            fs::write(dir.join("rlog.zst"), vec![7_u8; 1024]).unwrap();
            fs::write(dir.join("qcamera.ts"), vec![8_u8; 2048]).unwrap();
        }
        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let uploads =
            super::super::Uploads::for_test(root.clone(), temp.path().join("unused"), None);
        let viewer = Arc::new(super::super::road_viewer::Service::new(
            root.clone(),
            temp.path().join("state"),
            uploads,
        ));

        // 1) GET /api/dashcam/routes reports storage, sizeBytes, active/deletable flags
        let (status, list_body) = send_request(
            Method::GET,
            "/api/dashcam/routes",
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState {
                is_onroad: false,
                current_route: Some(route_active.into()),
                state_unavailable: false,
            },
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(list_body["isOnroad"], false);
        assert_eq!(list_body["currentRoute"], route_active);
        assert!(list_body["storage"]["totalBytes"].as_u64().unwrap_or(0) > 0);
        let routes = list_body["routes"].as_array().unwrap();
        let active_entry = routes
            .iter()
            .find(|r| r["route"] == route_active)
            .unwrap();
        assert_eq!(active_entry["isActive"], true);
        assert_eq!(active_entry["deletable"], false);
        assert_eq!(active_entry["deleteBlockReason"], "active_route");
        let ok_entry = routes.iter().find(|r| r["route"] == route_ok).unwrap();
        assert_eq!(ok_entry["deletable"], true);
        assert_eq!(ok_entry["sizeBytes"], 6144);

        // 2) Path traversal & invalid route names rejected with 400
        assert!(matches!(
            route("/api/dashcam/routes/../etc"),
            Some(Route::RouteDelete("../etc"))
        ));
        for bad_uri in [
            "/api/dashcam/routes/../etc",
            "/api/dashcam/routes/..%2Fetc",
            "/api/dashcam/routes/%2e%2e",
            "/api/dashcam/routes/foo/bar",
            "/api/dashcam/routes/boot",
            "/api/dashcam/routes/0000042a--0123456789--0",
        ] {
            let (status, body) = send_request(
                Method::DELETE,
                bad_uri,
                Arc::clone(&service),
                Arc::clone(&viewer),
                RuntimeState::default(),
            )
            .await;
            assert_eq!(status, StatusCode::BAD_REQUEST, "uri={bad_uri}");
            assert_eq!(body["error_code"], "INVALID_ROUTE");
        }

        // 3) IsOnroad=true blocked with 409; state_unavailable=true blocked fail-closed with 503
        let (status, body) = send_request(
            Method::DELETE,
            &format!("/api/dashcam/routes/{route_ok}"),
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState {
                is_onroad: true,
                current_route: None,
                state_unavailable: false,
            },
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(body["error_code"], "ONROAD_BLOCKED");

        let (status, body) = send_request(
            Method::DELETE,
            &format!("/api/dashcam/routes/{route_ok}"),
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState {
                is_onroad: false,
                current_route: None,
                state_unavailable: true,
            },
        )
        .await;
        assert_eq!(status, StatusCode::SERVICE_UNAVAILABLE);
        assert_eq!(body["error_code"], "DRIVE_STATE_UNAVAILABLE");

        // 4) Recent CurrentRoute blocked with 409
        let (status, body) = send_request(
            Method::DELETE,
            &format!("/api/dashcam/routes/{route_active}"),
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState {
                is_onroad: false,
                current_route: Some(route_active.into()),
                state_unavailable: false,
            },
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(body["error_code"], "ACTIVE_ROUTE_BLOCKED");

        // 5) Missing route returns 404
        let (status, body) = send_request(
            Method::DELETE,
            "/api/dashcam/routes/00000999--0123456789",
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState::default(),
        )
        .await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        assert_eq!(body["error_code"], "ROUTE_NOT_FOUND");

        // 6) Symlink segment returns 400
        let outside = temp.path().join("outside");
        fs::create_dir(&outside).unwrap();
        let sym_route = "0000042c--1122334455";
        symlink(&outside, root.join(format!("{sym_route}--0"))).unwrap();
        let (status, body) = send_request(
            Method::DELETE,
            &format!("/api/dashcam/routes/{sym_route}"),
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState::default(),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert_eq!(body["error_code"], "SYMLINK_REJECTED");

        // 7) Normal DELETE succeeds and updates route listing immediately
        let (status, body) = send_request(
            Method::DELETE,
            &format!("/api/dashcam/routes/{route_ok}"),
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState::default(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(body["ok"], true);
        assert_eq!(body["deletedSegments"], 2);
        assert_eq!(body["freedBytes"], 6144);
        assert!(body["storage"]["totalBytes"].as_u64().unwrap_or(0) > 0);

        let (status, after_body) = send_request(
            Method::GET,
            "/api/dashcam/routes",
            Arc::clone(&service),
            Arc::clone(&viewer),
            RuntimeState::default(),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(after_body["total"], 1);
        assert_eq!(after_body["routes"][0]["route"], route_active);
    }

    #[test]
    fn runtime_state_direct_uncached_file_read_is_strict_fail_closed() {
        let temp = tempfile::tempdir().unwrap();
        let params_root = temp.path().join("params");
        let params = openpilot_params::Params::open(&params_root, "d").unwrap();
        let dir = params.directory().to_path_buf();
        let backend = crate::params::Backend::native(params, temp.path().join("state"));

        // 1) Missing IsOnroad -> fail-closed 503 (state_unavailable=true)
        let st = runtime_state_from_backend(&backend, false);
        assert_eq!(st.state_unavailable, true);
        assert_eq!(st.is_onroad, false);

        // 2) Exact "0" with missing CurrentRoute (ENOENT) -> confirmed offroad
        fs::write(dir.join("IsOnroad"), b"0").unwrap();
        let st = runtime_state_from_backend(&backend, false);
        assert_eq!(
            st,
            RuntimeState {
                is_onroad: false,
                current_route: None,
                state_unavailable: false,
            }
        );

        // 3) Live engaged=true OR'd with IsOnroad="0" -> onroad
        let st = runtime_state_from_backend(&backend, true);
        assert_eq!(st.is_onroad, true);
        assert_eq!(st.state_unavailable, false);

        // 4) Uncached immediate transition (<1ms, inside old 10ms Params cache window)
        fs::write(dir.join("IsOnroad"), b"1").unwrap();
        let st = runtime_state_from_backend(&backend, false);
        assert_eq!(st.is_onroad, true);
        assert_eq!(st.state_unavailable, false);

        // 5) Unexpected / empty / corrupt IsOnroad values -> fail-closed 503
        for bad in [b"".as_slice(), b"false", b"0\n", b"2", b"\xff"] {
            fs::write(dir.join("IsOnroad"), bad).unwrap();
            let st = runtime_state_from_backend(&backend, false);
            assert!(
                st.state_unavailable,
                "expected state_unavailable=true for IsOnroad={bad:?}"
            );
        }

        // 6) Restore valid IsOnroad="0", corrupt CurrentRoute (directory -> EISDIR) -> fail-closed 503
        fs::write(dir.join("IsOnroad"), b"0").unwrap();
        fs::create_dir(dir.join("CurrentRoute")).unwrap();
        let st = runtime_state_from_backend(&backend, false);
        assert_eq!(st.state_unavailable, true);
        fs::remove_dir(dir.join("CurrentRoute")).unwrap();

        // 7) Valid CurrentRoute string read directly
        fs::write(dir.join("CurrentRoute"), b"0000042a--0123456789").unwrap();
        let st = runtime_state_from_backend(&backend, false);
        assert_eq!(
            st,
            RuntimeState {
                is_onroad: false,
                current_route: Some("0000042a--0123456789".into()),
                state_unavailable: false,
            }
        );
    }
}
