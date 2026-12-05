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
const UPLOADS: &str = "/api/device/uploads";
const ERRORS: &str = "device_limit_reached invalid_pairing_code pairing_rate_limited invalid_pairing_request
invalid_authentication invalid_signature invalid_device stale_timestamp nonce_replayed
invalid_upload_token session_not_found session_expired session_limit_reached authentication_rate_limited
storage_limit_exceeded insufficient_disk_space no_deletable_logs batch_too_large request_too_large
invalid_batch invalid_segments invalid_segment duplicate_segment invalid_file duplicate_file rlog_required
invalid_checksum_mode unsupported_checksum_mode
invalid_chunk invalid_offset incomplete_upload batch_conflict offset_conflict upload_incomplete upload_busy
checksum_mismatch session_completed";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault(pub &'static str);

pub type Result<T> = std::result::Result<T, Fault>;
pub const INVALID: Fault = Fault("invalid_response");
pub const CANCELED: Fault = Fault("canceled");
pub const LOCAL_FILE: Fault = Fault("local_file_error");
const SETTINGS: Fault = Fault("local_settings_error");

impl Fault {
    pub fn transient(self) -> bool {
        matches!(
            self.0,
            "unreachable" | "dns_error" | "upload_busy" | "offset_conflict"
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
        Self(
            ERRORS
                .split_whitespace()
                .find(|code| Some(*code) == remote)
                .unwrap_or("upload_failed"),
        )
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
        .connect_timeout(Duration::from_secs(15)))
}

async fn request(builder: reqwest::RequestBuilder, deadline: u64) -> Result<Value> {
    let mut response = builder
        .header(reqwest::header::USER_AGENT, DEFAULT_USER_AGENT)
        .timeout(Duration::from_secs(deadline))
        .send()
        .await
        .map_err(network)?;
    let status = response.status();
    let mut body = Vec::new();
    while let Some(chunk) = response.chunk().await.map_err(network)? {
        if body.len() + chunk.len() > 2 * 1024 * 1024 {
            return Err(INVALID);
        }
        body.extend_from_slice(&chunk);
    }
    let result: Value = serde_json::from_slice(&body).map_err(|_| INVALID)?;
    if !result.is_object() {
        return Err(INVALID);
    }
    if !status.is_success() {
        return Err(Fault::remote(&result));
    }
    Ok(result)
}

fn network(error: reqwest::Error) -> Fault {
    // Classify locally and expose only the fixed error code.
    let mut cause = std::error::Error::source(&error);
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

pub async fn begin(
    http: &Client,
    credentials: &Credentials,
    manifest: &Value,
    streaming: bool,
) -> Result<Value> {
    let bytes = serde_json::to_vec(manifest).map_err(|_| INVALID)?;
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|_| INVALID)?
        .as_secs();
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
        .header("X-RV-Max-Chunk", MAX_CHUNK.to_string());
    if streaming {
        builder = builder.header("X-RV-Checksum", STREAM);
    }
    request(builder.body(bytes), 45).await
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
        let deadline = if suffix == "/finish" {
            180
        } else if method == Method::PUT {
            120
        } else {
            45
        };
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
        request(builder, deadline).await
    }
}
