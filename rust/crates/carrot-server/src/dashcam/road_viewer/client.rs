use hmac::{Hmac, Mac};
use reqwest::{Client, Method};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::Read,
    path::Path,
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use url::Url;

pub const MAX_CHUNK: usize = 8 * 1024 * 1024;
pub const STREAM: &str = "sha256-stream";
/// Deadline of any request but a PUT and `finish`.
pub const CONTROL_DEADLINE: Duration = Duration::from_secs(45);
const UPLOADS: &str = "/api/device/uploads";
const ERRORS: &str = "device_limit_reached invalid_pairing_code pairing_rate_limited invalid_pairing_request
invalid_authentication invalid_signature invalid_device stale_timestamp nonce_replayed
invalid_upload_token session_not_found session_expired session_limit_reached authentication_rate_limited
storage_limit_exceeded insufficient_disk_space no_deletable_logs batch_too_large request_too_large
invalid_batch invalid_segments invalid_segment duplicate_segment invalid_file duplicate_file rlog_required
invalid_checksum_mode unsupported_checksum_mode
invalid_chunk invalid_offset incomplete_upload batch_conflict offset_conflict upload_incomplete upload_busy
chunk_window_exceeded checksum_mismatch session_completed";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault(pub &'static str);

pub type Result<T> = std::result::Result<T, Fault>;
pub const STALE_TIMESTAMP: Fault = Fault("stale_timestamp");
pub const INVALID: Fault = Fault("invalid_response");
pub const CANCELED: Fault = Fault("canceled");
/// A JSON error whose code is not in `ERRORS`.
const UNNAMED: Fault = Fault("upload_failed");
pub const LOCAL_FILE: Fault = Fault("local_file_error");
const SETTINGS: Fault = Fault("local_settings_error");

impl Fault {
    pub fn transient(self) -> bool {
        matches!(
            self.0,
            "unreachable" | "dns_error" | "upload_busy" | "offset_conflict" | "stale_timestamp"
        )
    }

    pub fn tight(self) -> bool {
        self.transient()
            || matches!(
                self.0,
                "storage_limit_exceeded"
                    | "insufficient_disk_space"
                    | "no_deletable_logs"
                    | "session_limit_reached"
            )
    }

    fn remote(value: &Value) -> Self {
        let remote = value["error"].as_str();
        ERRORS
            .split_whitespace()
            .find(|code| Some(*code) == remote)
            .map_or(UNNAMED, Self)
    }
}

pub fn normalize_url(input: &str) -> Result<String> {
    let invalid = Fault("invalid_url");
    if input.len() > 2048 {
        return Err(invalid);
    }
    let input = input.trim();
    let (scheme, rest) = input.split_once("://").ok_or(invalid)?;
    if !scheme.eq_ignore_ascii_case("https") {
        return Err(invalid);
    }
    let authority = rest.strip_suffix('/').unwrap_or(rest);
    if authority.is_empty()
        || authority.ends_with(':')
        || authority.contains(['/', '\\', '?', '#', '@', '%'])
        || authority
            .chars()
            .any(|c| c.is_whitespace() || c.is_control())
    {
        return Err(invalid);
    }
    let url = Url::parse(input).map_err(|_| invalid)?;
    let host = url.host_str().ok_or(invalid)?;
    if !host.starts_with('[')
        && (host.len() > 253
            || host.split('.').any(|label| {
                label.is_empty()
                    || label.len() > 63
                    || label.starts_with('-')
                    || label.ends_with('-')
                    || !label
                        .bytes()
                        .all(|c| c.is_ascii_alphanumeric() || c == b'-')
            }))
    {
        return Err(invalid);
    }
    // URL drops the explicit default port. Retain the configured form.
    let port = authority
        .rsplit_once(':')
        .and_then(|(_, port)| port.parse::<u16>().ok());
    match port {
        Some(0) => Err(invalid),
        Some(port) => Ok(format!("https://{host}:{port}")),
        None => Ok(format!("https://{host}")),
    }
}

fn lower_hex(value: &str, length: usize) -> bool {
    value.len() == length
        && value
            .bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Credentials {
    pub url: String,
    pub device_id: String,
    device_secret: String,
}

impl Credentials {
    fn valid(&self) -> bool {
        lower_hex(&self.device_id, 32) && lower_hex(&self.device_secret, 64)
    }

    pub fn load(path: &Path) -> Result<Option<Self>> {
        let corrupt = Fault("credentials_corrupt");
        let file = match File::open(path) {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err(corrupt),
        };
        let mut bytes = Vec::new();
        file.take(8193)
            .read_to_end(&mut bytes)
            .map_err(|_| corrupt)?;
        if bytes.len() > 8192 {
            return Err(corrupt);
        }
        let mut credentials: Self = serde_json::from_slice(&bytes).map_err(|_| corrupt)?;
        credentials.url = normalize_url(&credentials.url).map_err(|_| corrupt)?;
        if !credentials.valid() {
            return Err(corrupt);
        }
        Ok(Some(credentials))
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let parent = path.parent().ok_or(SETTINGS)?;
        std::fs::create_dir_all(parent).map_err(|_| SETTINGS)?;
        let mut file = tempfile::NamedTempFile::new_in(parent).map_err(|_| SETTINGS)?;
        serde_json::to_writer(&mut file, self).map_err(|_| SETTINGS)?;
        file.as_file().sync_all().map_err(|_| SETTINGS)?;
        file.persist(path).map_err(|_| SETTINGS)?;
        Ok(())
    }
}

pub fn clear(path: &Path) -> Result<()> {
    match std::fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(_) => Err(SETTINGS),
    }
}

pub const DEFAULT_USER_AGENT: &str = "CarrotPilot-RoadViewer/1.0";

pub fn builder() -> Result<reqwest::ClientBuilder> {
    Ok(crate::native_http::builder()
        .map_err(|_| Fault("tls_error"))?
        .user_agent(DEFAULT_USER_AGENT)
        .redirect(reqwest::redirect::Policy::none())
        .no_proxy()
        // Each PUT in flight has its own connection.
        .http1_only()
        .connect_timeout(Duration::from_secs(15)))
}

/// Transport-level cause of a failed request, kept beside the unchanged
/// `Fault` code for diagnostics and the narrow gateway retry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    Connect,
    Dns,
    Tls,
    Timeout,
    BodyRead,
    Http(u16),
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Failure {
    pub fault: Fault,
    pub cause: Cause,
}

impl From<Fault> for Failure {
    fn from(fault: Fault) -> Self {
        Self::other(fault)
    }
}

impl From<Failure> for Fault {
    fn from(failure: Failure) -> Self {
        failure.fault
    }
}

impl Failure {
    /// The time for `upload_busy` answers is up.
    pub const BUSY: Self = Self {
        fault: Fault("upload_busy"),
        cause: Cause::Http(409),
    };

    pub fn busy(self) -> bool {
        self.fault == Self::BUSY.fault
    }

    /// Whether the request may have been carried out all the same.
    pub fn unanswered(self) -> bool {
        self.fault == Fault("unreachable")
            || self.gateway()
            || (self.fault == INVALID && self.cause == Cause::Other)
    }

    fn other(fault: Fault) -> Self {
        Self {
            fault,
            cause: Cause::Other,
        }
    }

    /// A non-JSON gateway error page (502/503/504 or Cloudflare 520-524).
    /// It keeps the `invalid_response` code but is worth retrying a PUT.
    pub fn gateway(self) -> bool {
        self.fault == INVALID && matches!(self.cause, Cause::Http(502..=504 | 520..=524))
    }

    /// A status without one of the application's codes that passes by itself.
    /// Such a 404 comes from a proxy, not from the application.
    pub fn passing(self) -> bool {
        self.unnamed() && matches!(self.cause, Cause::Http(404 | 429 | 502..=504 | 520..=524))
    }

    /// The connection could not be made or broke off.
    pub fn connection(self) -> bool {
        matches!(self.fault.0, "unreachable" | "dns_error") && self.cause != Cause::Timeout
    }

    /// Worth sending again for a request other than a PUT.
    pub fn retriable(self) -> bool {
        matches!(self.fault.0, "unreachable" | "dns_error")
            || self.fault == STALE_TIMESTAMP
            || self.passing()
            || (self.unnamed() && self.cause == Cause::Http(500))
    }

    fn unnamed(self) -> bool {
        self.fault == INVALID || self.fault == UNNAMED
    }
}

async fn request(builder: reqwest::RequestBuilder, deadline: u64) -> Result<Value> {
    request_traced(builder, Duration::from_secs(deadline))
        .await
        .map_err(|f| f.fault)
}

async fn request_traced(
    builder: reqwest::RequestBuilder,
    deadline: Duration,
) -> std::result::Result<Value, Failure> {
    exchange(builder, deadline).await.map(|(_, reply)| reply)
}

async fn exchange(
    builder: reqwest::RequestBuilder,
    deadline: Duration,
) -> std::result::Result<(u16, Value), Failure> {
    let mut response = builder
        .header(reqwest::header::USER_AGENT, DEFAULT_USER_AGENT)
        .timeout(deadline)
        .send()
        .await
        .map_err(|error| sending(&error))?;
    let status = response.status();
    let mut body = Vec::new();
    loop {
        let chunk = response.chunk().await.map_err(|error| Failure {
            fault: network(&error),
            cause: if error.is_timeout() {
                Cause::Timeout
            } else {
                Cause::BodyRead
            },
        })?;
        let Some(chunk) = chunk else { break };
        if body.len() + chunk.len() > 2 * 1024 * 1024 {
            return Err(Failure::other(INVALID));
        }
        body.extend_from_slice(&chunk);
    }
    let failed = |fault| Failure {
        fault,
        cause: if status.is_success() {
            Cause::Other
        } else {
            Cause::Http(status.as_u16())
        },
    };
    let result: Value = serde_json::from_slice(&body).map_err(|_| failed(INVALID))?;
    if !result.is_object() {
        return Err(failed(INVALID));
    }
    if !status.is_success() {
        return Err(failed(Fault::remote(&result)));
    }
    Ok((status.as_u16(), result))
}

fn sending(error: &reqwest::Error) -> Failure {
    let fault = network(error);
    // A connect timeout is both `is_connect` and `is_timeout` in reqwest.
    // Check connect first so only a request that outlived its deadline after
    // connecting counts as a timeout (which lowers the next chunk size).
    let cause = match fault.0 {
        "tls_error" => Cause::Tls,
        "dns_error" => Cause::Dns,
        _ if error.is_connect() => Cause::Connect,
        _ if error.is_timeout() => Cause::Timeout,
        _ => Cause::Other,
    };
    Failure { fault, cause }
}

fn network(error: &reqwest::Error) -> Fault {
    // Classify locally and expose only the fixed error code.
    let mut cause = std::error::Error::source(error);
    while let Some(error) = cause {
        if error.is::<rustls::Error>() {
            return Fault("tls_error");
        }
        let description = error.to_string();
        if description.contains("dns error") || description.contains("failed to lookup address") {
            return Fault("dns_error");
        }
        if description.contains("invalid peer certificate") {
            return Fault("tls_error");
        }
        cause = error.source();
    }
    Fault("unreachable")
}

pub async fn pair(http: &Client, url: String, code: &str) -> Result<Credentials> {
    let body = json!({"code":code.trim(),"metadata":{"name":"Carrot Web"}}).to_string();
    let reply = request(
        http.post(format!("{url}/api/device/pair"))
            .header("Content-Type", "application/json")
            .body(body),
        45,
    )
    .await?;
    let credentials = Credentials {
        url,
        device_id: reply["device_id"].as_str().ok_or(INVALID)?.into(),
        device_secret: reply["device_secret"].as_str().ok_or(INVALID)?.into(),
    };
    if reply["algorithm"] != "HMAC-SHA256" || !credentials.valid() {
        return Err(INVALID);
    }
    Ok(credentials)
}

pub fn nonce() -> String {
    use base64::Engine;
    let a = uuid::Uuid::new_v4();
    let b = uuid::Uuid::new_v4();
    let mut bytes = [0; 24];
    bytes[..16].copy_from_slice(a.as_bytes());
    bytes[16..].copy_from_slice(&b.as_bytes()[..8]);
    base64::engine::general_purpose::URL_SAFE_NO_PAD.encode(bytes)
}

// Reject obviously unset boot clocks before TLS. The peer checks finer skew.
pub fn timestamp(now: SystemTime) -> Result<u64> {
    let seconds = now
        .duration_since(UNIX_EPOCH)
        .map_err(|_| STALE_TIMESTAMP)?
        .as_secs();
    if seconds < 1_740_096_000 {
        // 2025-02-21, timed's minimum date
        return Err(STALE_TIMESTAMP);
    }
    Ok(seconds)
}

pub async fn begin(
    http: &Client,
    credentials: &Credentials,
    manifest: &Value,
    streaming: bool,
    deadline: Duration,
) -> std::result::Result<Value, Failure> {
    let bytes = serde_json::to_vec(manifest).map_err(|_| INVALID)?;
    let stamp = timestamp(SystemTime::now())?;
    let nonce = nonce();
    let canonical = format!(
        "RV1\n{}\n{stamp}\n{nonce}\nPOST\n{UPLOADS}\n{:x}",
        credentials.device_id,
        Sha256::digest(&bytes)
    );
    let mut mac = Hmac::<Sha256>::new_from_slice(credentials.device_secret.as_bytes())
        .map_err(|_| INVALID)?;
    mac.update(canonical.as_bytes());
    let mut builder = http
        .post(format!("{}{UPLOADS}", credentials.url))
        .header("Content-Type", "application/json")
        .header("X-RV-Device", &credentials.device_id)
        .header("X-RV-Timestamp", stamp.to_string())
        .header("X-RV-Nonce", nonce)
        .header("X-RV-Signature", hex::encode(mac.finalize().into_bytes()))
        .header("X-RV-Max-Chunk", MAX_CHUNK.to_string())
        // Always: reconnecting without it turns the session sequential.
        .header("X-RV-Parallel", "1");
    if streaming {
        builder = builder.header("X-RV-Checksum", STREAM);
    }
    request_traced(builder.body(bytes), deadline).await
}

#[derive(Clone, Deserialize)]
pub struct Session {
    pub id: String,
    token: String,
}

impl Session {
    pub fn parse(value: Value) -> Result<Self> {
        let session: Self = serde_json::from_value(value).map_err(|_| INVALID)?;
        if !lower_hex(&session.id, 32)
            || session.token.is_empty()
            || reqwest::header::HeaderValue::from_str(&session.token).is_err()
        {
            return Err(INVALID);
        }
        Ok(session)
    }

    pub async fn request(
        &self,
        http: &Client,
        url: &str,
        method: Method,
        suffix: &str,
        body: Option<Vec<u8>>,
    ) -> Result<Value> {
        self.request_traced(http, url, method, suffix, body, CONTROL_DEADLINE)
            .await
            .map_err(|f| f.fault)
    }

    pub async fn request_traced(
        &self,
        http: &Client,
        url: &str,
        method: Method,
        suffix: &str,
        body: Option<Vec<u8>>,
        deadline: Duration,
    ) -> std::result::Result<Value, Failure> {
        let content_type = if suffix == "/finish" && body.is_some() {
            "application/json"
        } else {
            "application/octet-stream"
        };
        let builder = http
            .request(method, format!("{url}{UPLOADS}/{}{suffix}", self.id))
            .bearer_auth(&self.token)
            .header("Content-Type", content_type);
        let builder = match body {
            Some(body) => builder.body(body),
            None => builder,
        };
        request_traced(builder, deadline).await
    }

    /// Only 200 says that the bytes are stored.
    pub async fn put(
        &self,
        http: &Client,
        url: &str,
        file: usize,
        offset: u64,
        body: bytes::Bytes,
        deadline: Duration,
    ) -> std::result::Result<Value, Failure> {
        let builder = http
            .put(format!(
                "{url}{UPLOADS}/{}/files/{file}?offset={offset}",
                self.id
            ))
            .bearer_auth(&self.token)
            .header("Content-Type", "application/octet-stream")
            .body(body);
        match exchange(builder, deadline).await? {
            (200, reply) => Ok(reply),
            (status, _) => Err(Failure {
                fault: INVALID,
                cause: Cause::Http(status),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::net::TcpListener;

    fn serve(reply: &'static str) -> (String, std::thread::JoinHandle<()>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut request = [0; 1024];
            let _ = std::io::Read::read(&mut stream, &mut request);
            stream.write_all(reply.as_bytes()).unwrap();
        });
        (url, server)
    }

    async fn get(url: &str, deadline: u64) -> std::result::Result<Value, Failure> {
        request_traced(Client::new().get(url), Duration::from_secs(deadline)).await
    }

    #[tokio::test]
    async fn refused_connection_is_connect_and_keeps_unreachable() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        drop(listener);
        let failure = get(&url, 5).await.unwrap_err();
        assert_eq!(failure.fault, Fault("unreachable"));
        assert_eq!(failure.cause, Cause::Connect);
    }

    #[tokio::test]
    async fn connect_timeout_is_connect_not_request_timeout() {
        // The kernel completes TCP, but the TLS handshake never answers, so
        // reqwest's connect timeout fires inside the connector.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("https://{}", listener.local_addr().unwrap());
        let http = builder()
            .unwrap()
            .connect_timeout(Duration::from_millis(300))
            .build()
            .unwrap();
        let error = http.get(&url).send().await.unwrap_err();
        assert!(error.is_connect() && error.is_timeout(), "{error:?}");
        let failure = request_traced(http.get(&url), Duration::from_secs(5))
            .await
            .unwrap_err();
        assert_eq!(failure.fault, Fault("unreachable"));
        assert_eq!(failure.cause, Cause::Connect);
        drop(listener);
    }

    #[tokio::test]
    async fn request_deadline_after_connecting_is_timeout() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        let held = std::thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            std::thread::sleep(Duration::from_secs(3));
            drop(stream);
        });
        let failure = get(&url, 1).await.unwrap_err();
        assert_eq!(failure.fault, Fault("unreachable"));
        assert_eq!(failure.cause, Cause::Timeout);
        held.join().unwrap();
    }

    #[tokio::test]
    async fn html_gateway_error_keeps_invalid_response_with_status() {
        let (url, server) = serve(
            "HTTP/1.1 502 Bad Gateway\r\nContent-Type: text/html\r\nContent-Length: 20\r\nConnection: close\r\n\r\n<html>bad gate</html",
        );
        let failure = get(&url, 5).await.unwrap_err();
        server.join().unwrap();
        assert_eq!(failure.fault, INVALID);
        assert_eq!(failure.cause, Cause::Http(502));
        assert!(failure.gateway());
        assert!(!failure.fault.transient());
    }

    #[tokio::test]
    async fn json_server_error_keeps_its_code_and_status() {
        let (url, server) = serve(
            "HTTP/1.1 409 Conflict\r\nContent-Type: application/json\r\nContent-Length: 23\r\nConnection: close\r\n\r\n{\"error\":\"upload_busy\"}",
        );
        let failure = get(&url, 5).await.unwrap_err();
        server.join().unwrap();
        assert_eq!(failure.fault, Fault("upload_busy"));
        assert_eq!(failure.cause, Cause::Http(409));
        assert!(!failure.gateway());
    }

    #[test]
    fn only_non_json_gateway_statuses_are_gateway_failures() {
        for status in [502, 503, 504, 520, 521, 522, 523, 524] {
            assert!(Failure {
                fault: INVALID,
                cause: Cause::Http(status)
            }
            .gateway());
        }
        for status in [400, 500, 501, 505, 519, 525] {
            assert!(!Failure {
                fault: INVALID,
                cause: Cause::Http(status)
            }
            .gateway());
        }
        assert!(!Failure {
            fault: Fault("upload_failed"),
            cause: Cause::Http(502)
        }
        .gateway());
        assert!(!Failure {
            fault: INVALID,
            cause: Cause::Other
        }
        .gateway());
    }
}
