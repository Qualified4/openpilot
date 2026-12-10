//! Verified, resumable optional-model delivery; failure does not select a new model.
pub mod archive;
pub mod assets;
pub mod background;
pub mod boot;
pub mod catalog;
pub mod delivery_error;
mod download;
pub mod failure;
pub mod packaged;
pub mod precompiled;
pub mod presence;
pub mod smoke;
mod state;
pub mod status;
pub mod validation;

pub use download::{
    download, download_fallible, download_observed, sha256, sha256_bytes, sha256_reader,
    DownloadKind, Event, Sha256Hasher,
};
pub use state::{
    bind_manifest, ensure, ensure_fallible, ensure_observed, fetch_manifest, known_manifest,
    legacy_manifest, parse_manifest, pinned_manifest, retrained_manifest, source_manifest, State,
    DEFAULT_MANIFEST_URL, LEGACY_MANIFEST_URL, RETRAINED_MANIFEST_URL,
};

use std::time::Duration;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Http(#[from] ureq::Error),
    #[error(transparent)]
    Native(#[from] crate::Error),
    #[error("{message}")]
    HttpStatus { code: u16, message: String },
    #[error("{0}")]
    Invalid(String),
}

/// urllib's timeout is a per-socket deadline, including progressive body reads.
/// Every request and every redirect must stay on HTTPS.
pub fn agent(seconds: u64) -> ureq::Agent {
    agent_with(seconds, true)
}

/// A plain-HTTP agent for tests against a local 127.0.0.1 server only.
#[cfg(test)]
pub(crate) fn test_http_agent(seconds: u64) -> ureq::Agent {
    agent_with(seconds, false)
}

fn agent_with(seconds: u64, https_only: bool) -> ureq::Agent {
    let native = rustls_native_certs::load_native_certs();
    for error in native.errors {
        eprintln!("model TLS certificate loading: {error}");
    }
    let certificates = native
        .certs
        .iter()
        .map(|cert| ureq::tls::Certificate::from_der(cert.as_ref()).to_owned())
        .collect::<Vec<_>>();
    let tls = ureq::tls::TlsConfig::builder()
        .root_certs(ureq::tls::RootCerts::Specific(certificates.into()))
        .build();
    let config = ureq::Agent::config_builder()
        .tls_config(tls)
        .timeout_connect(Some(Duration::from_secs(seconds)))
        .timeout_global(None)
        .http_status_as_error(false)
        .accept_encoding(ureq::config::AutoHeaderValue::None)
        .max_redirects(10)
        .https_only(https_only)
        .build();
    openpilot_http_transport::socket_timeout_agent_typed_dns(config, Duration::from_secs(seconds))
}
