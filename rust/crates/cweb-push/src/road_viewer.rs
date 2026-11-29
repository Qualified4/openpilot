//! Road Viewer device heartbeat: paired credentials and RV1 request signing.
//!
//! Same contract as the Python `road_viewer/diagnostics.py` client: the
//! credentials file written at pairing, `POST /api/device/heartbeat`, and
//! `HMAC-SHA256(secret, "RV1\n{device}\n{ts}\n{nonce}\nPOST\n{path}\n{sha256(body)}")`.
use hmac::{Hmac, Mac};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{io::Read, path::Path};

pub const HEARTBEAT_PATH: &str = "/api/device/heartbeat";
pub const DEFAULT_CREDENTIALS: &str = "/data/carrot/state/road_viewer_secret.json";
/// Cloudflare rejects the default library agents with error 1010 (#298).
pub const USER_AGENT: &str = "CarrotPilot-RoadViewer/1.0";

#[derive(Clone, Debug, Deserialize)]
pub struct Credentials {
    pub url: String,
    pub device_id: String,
    device_secret: String,
}

fn lower_hex(value: &str, length: usize) -> bool {
    value.len() == length
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

impl Credentials {
    /// `Ok(None)` when Road Viewer is not paired; `Err` when the file is unusable.
    pub fn load(path: &Path) -> Result<Option<Self>, String> {
        let file = match std::fs::File::open(path) {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err("credentials_unreadable".into()),
        };
        let mut bytes = Vec::new();
        file.take(8193)
            .read_to_end(&mut bytes)
            .map_err(|_| "credentials_unreadable".to_string())?;
        if bytes.len() > 8192 {
            return Err("credentials_corrupt".into());
        }
        let mut credentials: Self =
            serde_json::from_slice(&bytes).map_err(|_| "credentials_corrupt".to_string())?;
        credentials.url = credentials.url.trim().trim_end_matches('/').to_owned();
        let scheme_ok =
            credentials.url.starts_with("https://") || credentials.url.starts_with("http://");
        if !scheme_ok
            || !lower_hex(&credentials.device_id, 32)
            || !lower_hex(&credentials.device_secret, 64)
        {
            return Err("credentials_corrupt".into());
        }
        Ok(Some(credentials))
    }

    pub fn endpoint(&self) -> String {
        format!("{}{HEARTBEAT_PATH}", self.url)
    }

    pub fn signature(&self, timestamp: u64, nonce: &str, body: &[u8]) -> String {
        let canonical = format!(
            "RV1\n{}\n{timestamp}\n{nonce}\nPOST\n{HEARTBEAT_PATH}\n{:x}",
            self.device_id,
            Sha256::digest(body)
        );
        let mut mac = Hmac::<Sha256>::new_from_slice(self.device_secret.as_bytes())
            .expect("HMAC accepts any key length");
        mac.update(canonical.as_bytes());
        hex::encode(mac.finalize().into_bytes())
    }

    pub fn headers(&self, timestamp: u64, nonce: &str, body: &[u8]) -> Vec<(&'static str, String)> {
        vec![
            ("X-RV-Device", self.device_id.clone()),
            ("X-RV-Timestamp", timestamp.to_string()),
            ("X-RV-Nonce", nonce.to_owned()),
            ("X-RV-Signature", self.signature(timestamp, nonce, body)),
        ]
    }
}

pub fn nonce() -> String {
    use base64::Engine;
    let bytes: [u8; 24] = rand::random();
    base64::engine::general_purpose::URL_SAFE_NO_PAD.encode(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn credentials(dir: &Path, body: &str) -> Result<Option<Credentials>, String> {
        let path = dir.join("road_viewer_secret.json");
        std::fs::write(&path, body).unwrap();
        Credentials::load(&path)
    }

    #[test]
    fn missing_file_means_not_paired() {
        let dir = std::env::temp_dir().join(format!("cweb-rv-missing-{}", std::process::id()));
        assert!(Credentials::load(&dir.join("none.json")).unwrap().is_none());
    }

    #[test]
    fn signature_matches_python_rv1_client() {
        let dir = std::env::temp_dir().join(format!("cweb-rv-sign-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let secret = "ab".repeat(32);
        let body = format!(
            r#"{{"url":"https://harv.example/","device_id":"{}","device_secret":"{secret}"}}"#,
            "0123456789abcdef0123456789abcdef"
        );
        let creds = credentials(&dir, &body).unwrap().unwrap();
        assert_eq!(
            creds.endpoint(),
            "https://harv.example/api/device/heartbeat"
        );
        let payload =
            br#"{"local_ip":"192.168.1.133","port":7000,"is_onroad":false,"ts":1764460000}"#;
        // Golden value from Python road_viewer.diagnostics.signed_headers().
        assert_eq!(
            creds.signature(1764460000, "nonce-1", payload),
            "25a34b62354b1e89b1639a7d11cf5ff177a3f05f196a1305191ce408d4faf6b8"
        );
        assert!(credentials(
            &dir,
            r#"{"url":"https://x","device_id":"short","device_secret":"x"}"#
        )
        .is_err());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn nonce_is_32_url_safe_characters() {
        let value = nonce();
        assert_eq!(value.len(), 32);
        assert!(value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_'));
    }
}
