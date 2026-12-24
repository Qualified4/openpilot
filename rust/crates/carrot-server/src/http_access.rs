//! Keeps pages from other sites from driving the device through a visitor's browser.
//!
//! The server has no login, so the browser's own `Origin` and `Sec-Fetch-Site` headers are
//! the only evidence of which page sent a request. A page cannot forge either one. Requests
//! without them come from apps, scripts and device processes and stay allowed.
use hyper::{
    header::{self, HeaderMap},
    http::uri::Authority,
    Method, Request, Uri,
};

/// Page and static files are open; everything else changes the device or shows its data.
const GUARDED: [&str; 5] = ["/api/", "/ws/", "/download/", "/stream", "/xiaoge/api/"];

/// `path` is the percent-decoded path the router matches on.
pub(crate) fn allowed<B>(request: &Request<B>, path: &str) -> bool {
    let headers = request.headers();
    let reads = matches!(request.method(), &Method::GET | &Method::HEAD);
    let websocket = headers.contains_key(header::UPGRADE);
    if reads && !websocket && !GUARDED.iter().any(|prefix| path.starts_with(prefix)) {
        return true;
    }
    match single(headers, "sec-fetch-site") {
        // The browser vouches for the page, so a proxy that rewrote `Host` does no harm.
        Ok(Some("same-origin")) => return !null_origin(headers),
        Ok(None | Some("none")) => {}
        // Following a link to a download is not a request made by the other page.
        Ok(Some(_))
            if reads
                && !websocket
                && headers
                    .get("sec-fetch-mode")
                    .is_some_and(|mode| mode == "navigate") => {}
        Ok(Some(_)) | Err(()) => return false,
    }
    match page(headers) {
        Ok(None) => true,
        Ok(Some(page)) => page.is(headers, "host") || page.is(headers, "x-forwarded-host"),
        Err(()) => false,
    }
}

/// Whether `Origin` names the address in `Host`; `None` without an `Origin`.
pub(crate) fn origin_is_host(headers: &HeaderMap) -> Option<bool> {
    match page(headers) {
        Ok(None) => None,
        Ok(Some(page)) => Some(page.is(headers, "host")),
        Err(()) => Some(false),
    }
}

struct Page {
    authority: Authority,
    default_port: u16,
}

impl Page {
    /// Compares host and port only: behind an HTTPS proxy the device itself sees plain HTTP.
    fn is(&self, headers: &HeaderMap, name: &str) -> bool {
        let Ok(Some(value)) = single(headers, name) else {
            return false;
        };
        let Ok(target) = value.parse::<Authority>() else {
            return false;
        };
        !target.as_str().contains('@')
            && self.authority.host().eq_ignore_ascii_case(target.host())
            && self.authority.port_u16().unwrap_or(self.default_port)
                == target.port_u16().unwrap_or(self.default_port)
    }
}

fn page(headers: &HeaderMap) -> Result<Option<Page>, ()> {
    let Some(origin) = single(headers, "origin")? else {
        return Ok(None);
    };
    let uri = origin.parse::<Uri>().map_err(|_| ())?;
    let default_port = match uri.scheme_str() {
        Some("http") => 80,
        Some("https") => 443,
        _ => return Err(()),
    };
    let authority = uri.authority().cloned().ok_or(())?;
    if authority.as_str().contains('@') {
        return Err(());
    }
    Ok(Some(Page {
        authority,
        default_port,
    }))
}

fn null_origin(headers: &HeaderMap) -> bool {
    headers
        .get(header::ORIGIN)
        .is_some_and(|origin| origin == "null")
}

fn single<'a>(headers: &'a HeaderMap, name: &str) -> Result<Option<&'a str>, ()> {
    let mut values = headers.get_all(name).iter();
    match (values.next(), values.next()) {
        (None, _) => Ok(None),
        (Some(value), None) => value.to_str().map(Some).map_err(|_| ()),
        _ => Err(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(method: Method, path: &str, headers: &[(&str, &str)]) -> bool {
        let mut request = Request::builder().method(method).uri(path);
        for (name, value) in headers {
            request = request.header(*name, *value);
        }
        allowed(&request.body(()).unwrap(), path)
    }

    #[test]
    fn own_pages_are_allowed_at_every_address() {
        for (host, origin) in [
            ("192.168.1.133:7000", "http://192.168.1.133:7000"),
            ("100.64.0.7:7000", "http://100.64.0.7:7000"),
            (
                "comma.tail1234.ts.net:7000",
                "http://Comma.Tail1234.ts.net:7000",
            ),
            ("CAR.example.dev", "https://car.example.dev"),
            ("car.example.dev:443", "https://car.example.dev"),
            ("car.example.dev", "https://car.example.dev:443"),
            ("car.local:80", "http://car.local"),
            ("[fd7a:115c::1]:7000", "http://[fd7a:115c::1]:7000"),
            ("localhost:7000", "http://localhost:7000"),
        ] {
            for path in ["/api/reboot", "/ws/terminal_pty"] {
                let headers = [("host", host), ("origin", origin)];
                assert!(check(Method::POST, path, &headers), "{host} {origin}");
                let headers = [headers[0], headers[1], ("upgrade", "websocket")];
                assert!(check(Method::GET, path, &headers), "{host} {origin}");
            }
        }
    }

    #[test]
    fn a_proxy_that_rewrites_host_keeps_working() {
        let (host, origin) = (
            ("host", "192.168.1.133:7000"),
            ("origin", "https://car.example.dev"),
        );
        let browser = ("sec-fetch-site", "same-origin");
        let forwarded = ("x-forwarded-host", "car.example.dev");
        assert!(check(
            Method::POST,
            "/api/param_set",
            &[host, origin, browser]
        ));
        assert!(check(
            Method::GET,
            "/ws/terminal",
            &[host, origin, forwarded]
        ));
        assert!(!check(Method::GET, "/ws/terminal", &[host, origin]));
    }

    #[test]
    fn requests_without_browser_headers_are_allowed() {
        for path in [
            "/api/reboot",
            "/api/tools/start",
            "/stream",
            "/ws/raw/carState",
        ] {
            assert!(check(Method::POST, path, &[("host", "127.0.0.1:7000")]));
            assert!(check(Method::GET, path, &[("host", "127.0.0.1:7000")]));
        }
    }

    #[test]
    fn other_pages_are_refused() {
        let host = ("host", "192.168.1.133:7000");
        for origin in [
            "https://evil.example",
            "http://192.168.1.133",
            "http://192.168.1.133:6999",
            "http://192.168.1.133:7000.evil.example",
            "http://192.168.1.133:7000@evil.example",
            "http://evil.example@192.168.1.133:7000",
            "ftp://192.168.1.133:7000",
            "192.168.1.133:7000",
            "null",
            "",
        ] {
            let origin = ("origin", origin);
            for path in ["/api/reboot", "/api/terminal_commands/run", "/", "/unknown"] {
                assert!(
                    !check(Method::POST, path, &[host, origin]),
                    "{origin:?} {path}"
                );
                assert!(
                    !check(Method::DELETE, path, &[host, origin]),
                    "{origin:?} {path}"
                );
            }
            for path in ["/ws/terminal", "/api/settings", "/download/tmux.log"] {
                assert!(
                    !check(Method::GET, path, &[host, origin]),
                    "{origin:?} {path}"
                );
            }
            assert!(!check(
                Method::GET,
                "/",
                &[host, origin, ("upgrade", "websocket")]
            ));
        }
    }

    #[test]
    fn fetch_metadata_refuses_other_sites_without_an_origin() {
        let host = ("host", "car.example.dev");
        for site in ["cross-site", "same-site"] {
            let site = ("sec-fetch-site", site);
            assert!(!check(Method::POST, "/api/reboot", &[host, site]));
            assert!(!check(Method::GET, "/api/dashcam/routes", &[host, site]));
            let link = ("sec-fetch-mode", "navigate");
            assert!(!check(Method::POST, "/api/reboot", &[host, site, link]));
            assert!(check(
                Method::GET,
                "/download/tmux.log",
                &[host, site, link]
            ));
            assert!(check(Method::GET, "/", &[host, site]));
        }
        assert!(check(
            Method::POST,
            "/api/reboot",
            &[host, ("sec-fetch-site", "none")]
        ));
    }

    #[test]
    fn repeated_or_contradictory_headers_are_refused() {
        let (host, own) = (("host", "car:7000"), ("origin", "http://car:7000"));
        let site = ("sec-fetch-site", "same-origin");
        assert!(!check(
            Method::POST,
            "/api/reboot",
            &[host, own, ("origin", "http://evil")]
        ));
        assert!(!check(
            Method::POST,
            "/api/reboot",
            &[host, ("host", "evil"), own]
        ));
        assert!(!check(
            Method::POST,
            "/api/reboot",
            &[host, own, ("sec-fetch-site", "cross-site")]
        ));
        assert!(!check(
            Method::POST,
            "/api/reboot",
            &[host, ("origin", "null"), site]
        ));
    }

    /// The router itself refuses, before any handler can act on the request.
    #[tokio::test]
    async fn router_refuses_other_pages() {
        use crate::{
            config::Config, http::Application, params::Backend, web_sound::Shutdown,
            web_sound_http::Sessions,
        };
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let tmp = tempfile::tempdir().unwrap();
        let config = Config::at(tmp.path(), tmp.path(), tmp.path());
        let params = openpilot_params::Params::open(tmp.path(), "d").unwrap();
        let app = Application::new(config.clone(), Backend::native(params, config.state));
        let (_shutdown, stopped) = tokio::sync::watch::channel(Shutdown::Running);
        let (sessions, _launches) = Sessions::channel(stopped);
        for (request, origin, status) in [
            ("POST /api/param_set", "http://evil.example", 403),
            ("POST /api/param%5Fset", "http://evil.example", 403),
            ("GET /ws/terminal_pty", "http://evil.example", 403),
            ("GET /%77s/terminal_pty", "http://evil.example", 403),
            ("POST /api/param_set", "http://car:7000", 400),
        ] {
            let (mut client, server) = tokio::io::duplex(4096);
            let service = hyper::service::service_fn(|request| {
                crate::http_route::route(request, app.clone(), sessions.clone())
            });
            let serve = hyper::server::conn::http1::Builder::new()
                .serve_connection(hyper_util::rt::TokioIo::new(server), service);
            let exchange = async move {
                let head = format!(
                    "{request} HTTP/1.1\r\nHost: car:7000\r\nOrigin: {origin}\r\nConnection: close\r\nContent-Length: 1\r\n\r\n{{"
                );
                client.write_all(head.as_bytes()).await.unwrap();
                let mut reply = String::new();
                client.read_to_string(&mut reply).await.unwrap();
                reply
            };
            let (served, reply) = tokio::join!(serve, exchange);
            served.unwrap();
            assert!(
                reply.starts_with(&format!("HTTP/1.1 {status} ")),
                "{request} {origin}: {reply}"
            );
        }
    }
}
