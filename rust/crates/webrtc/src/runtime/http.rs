use super::Application;
use crate::{schema, Error};
use bytes::Bytes;
use http_body_util::Full;
use hyper::{body::Incoming, header, Method, Request, Response, StatusCode};
use openpilot_logmessaged::JsonValue;
use std::{convert::Infallible, net::SocketAddr};

pub(super) type Reply = Response<Full<Bytes>>;

pub(super) fn reply(status: StatusCode, text: String, json: bool) -> Reply {
    let mut response = Response::new(Full::new(Bytes::from(text)));
    *response.status_mut() = status;
    response.headers_mut().insert(
        header::CONTENT_TYPE,
        header::HeaderValue::from_static(if json {
            "application/json; charset=utf-8"
        } else {
            "text/plain; charset=utf-8"
        }),
    );
    response
}

pub(super) fn internal(error: &Error) -> Reply {
    eprintln!("WebRTC HTTP request failed: {error}");
    reply(
        StatusCode::INTERNAL_SERVER_ERROR,
        "500 Internal Server Error\n\nServer got itself in trouble".to_owned(),
        false,
    )
}

impl Application {
    pub(super) async fn handle(
        &self,
        request: Request<Incoming>,
        remote: SocketAddr,
    ) -> Result<Reply, Infallible> {
        let method = request.method().clone();
        let path = request.uri().path().to_owned();
        // This server has no page of its own, so every browser page that names itself is
        // another site. Carrot Web and webjoystick relay their pages without `Origin`.
        if request.headers().contains_key(header::ORIGIN) {
            return Ok(reply(
                StatusCode::FORBIDDEN,
                "403: Request from a web page refused".to_owned(),
                false,
            ));
        }
        let response = match (method, path.as_str()) {
            (Method::POST, "/stream") => match super::body::read(request).await {
                Ok(body) => self.stream(&body, remote).await,
                Err(response) => response,
            },
            (Method::POST, "/notify") => match super::body::read(request).await {
                Ok(text) => match JsonValue::parse(&text).and_then(|value| {
                    value
                        .to_json()
                        .map_err(|_| openpilot_logmessaged::JsonError::Message)
                }) {
                    Ok(text) => {
                        for session in self.streams.borrow().iter() {
                            if let Ok(mut session) = session.value.try_lock() {
                                session.notify(&text);
                            }
                        }
                        reply(StatusCode::OK, "OK".to_owned(), false)
                    }
                    Err(_) => reply(StatusCode::BAD_REQUEST, "Invalid JSON".to_owned(), false),
                },
                Err(_) => reply(StatusCode::BAD_REQUEST, "Invalid JSON".to_owned(), false),
            },
            (Method::GET | Method::HEAD, "/schema") => {
                let value = request.uri().query().and_then(|query| {
                    query
                        .split('&')
                        .find_map(|part| part.strip_prefix("services="))
                });
                match value {
                    Some(value) => {
                        let value = value.replace('+', " ");
                        let value =
                            percent_encoding::percent_decode_str(&value).decode_utf8_lossy();
                        match schema::services(&value.split(',').collect::<Vec<_>>()) {
                            Ok(value) => reply(StatusCode::OK, value.to_string(), true),
                            Err(error) => internal(&error),
                        }
                    }
                    None => internal(&Error::Contract("missing services query")),
                }
            }
            (_, "/schema" | "/stream" | "/notify") => {
                let mut response = reply(
                    StatusCode::METHOD_NOT_ALLOWED,
                    "405: Method Not Allowed".to_owned(),
                    false,
                );
                response.headers_mut().insert(
                    header::ALLOW,
                    header::HeaderValue::from_static(if path == "/schema" {
                        "GET,HEAD"
                    } else {
                        "POST"
                    }),
                );
                response
            }
            _ => reply(StatusCode::NOT_FOUND, "404: Not Found".to_owned(), false),
        };
        Ok(response)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{network::Network, runtime::Profile};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    async fn exchange(head: &str) -> Result<String, Box<dyn std::error::Error>> {
        let profile = Profile {
            carrot: false,
            debug: false,
        };
        let app = Application::new(profile, Network::owned(Vec::new(), None))?;
        let (mut client, device) = tokio::io::duplex(65536);
        let service = hyper::service::service_fn(|request| {
            app.handle(request, SocketAddr::from(([192, 168, 1, 20], 50000)))
        });
        let serve = hyper::server::conn::http1::Builder::new()
            .serve_connection(hyper_util::rt::TokioIo::new(device), service);
        let request = async {
            let head = format!(
                "{head}\r\nHost: car:5001\r\nConnection: close\r\nContent-Length: 2\r\n\r\n{{}}"
            );
            client.write_all(head.as_bytes()).await?;
            let mut reply = String::new();
            client.read_to_string(&mut reply).await?;
            Ok::<_, std::io::Error>(reply)
        };
        let (served, reply) = tokio::join!(serve, request);
        served?;
        Ok(reply?)
    }

    #[tokio::test]
    async fn web_pages_are_refused_and_relays_are_served() -> Result<(), Box<dyn std::error::Error>>
    {
        for request in ["POST /notify", "GET /schema?services=carState"] {
            let reply = exchange(&format!("{request} HTTP/1.1")).await?;
            assert!(reply.starts_with("HTTP/1.1 200 "), "{request}: {reply}");
            assert!(!reply.to_lowercase().contains("access-control"), "{reply}");
        }
        for request in [
            "POST /stream",
            "POST /notify",
            "OPTIONS /stream",
            "GET /schema?services=carState",
        ] {
            for origin in ["https://evil.example", "http://car:7000", "null"] {
                let reply = exchange(&format!("{request} HTTP/1.1\r\nOrigin: {origin}")).await?;
                assert!(reply.starts_with("HTTP/1.1 403 "), "{request}: {reply}");
                assert!(!reply.to_lowercase().contains("access-control"), "{reply}");
            }
        }
        Ok(())
    }
}
