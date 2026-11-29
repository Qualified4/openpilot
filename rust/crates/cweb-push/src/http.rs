use crate::{road_viewer, road_viewer::Credentials, Error, Payload, PostResult};
use reqwest::{header, Client};
use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

pub struct Http(tokio::runtime::Runtime);
impl Http {
    pub fn new() -> std::io::Result<Self> {
        Ok(Self(
            tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()?,
        ))
    }
    pub fn post(&self, credentials: &Credentials, payload: &Payload, seconds: f64) -> PostResult {
        outcome(self.0.block_on(request(credentials, payload, seconds)))
    }
    pub fn post_stoppable(
        &self,
        credentials: &Credentials,
        payload: &Payload,
        seconds: f64,
        stop: &AtomicBool,
    ) -> Result<PostResult, Error> {
        self.0.block_on(async {
            let mut pending = std::pin::pin!(request(credentials, payload, seconds));
            loop {
                if stop.load(Ordering::Relaxed) {
                    return Err(Error::Stopped);
                }
                if let Ok(result) =
                    tokio::time::timeout(Duration::from_millis(20), pending.as_mut()).await
                {
                    return Ok(outcome(result));
                }
            }
        })
    }
}

fn outcome(result: Result<PostResult, String>) -> PostResult {
    result.unwrap_or_else(|body| PostResult {
        ok: false,
        status: 0,
        body,
    })
}

fn transport_error(error: reqwest::Error) -> String {
    if error.is_timeout() {
        "timed out".into()
    } else {
        error.to_string()
    }
}

async fn request(
    credentials: &Credentials,
    payload: &Payload,
    seconds: f64,
) -> Result<PostResult, String> {
    let timeout = Duration::try_from_secs_f64(seconds).map_err(|error| error.to_string())?;
    let client = Client::builder()
        .connect_timeout(timeout)
        .read_timeout(timeout)
        .http1_only()
        .no_gzip()
        .no_brotli()
        .no_deflate()
        .no_zstd()
        .redirect(reqwest::redirect::Policy::none())
        .retry(reqwest::retry::never())
        .build()
        .map_err(transport_error)?;
    let body = serde_json::to_vec(payload).map_err(|error| error.to_string())?;
    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|error| error.to_string())?
        .as_secs();
    let mut request = client
        .post(credentials.endpoint())
        .header(header::USER_AGENT, road_viewer::USER_AGENT)
        .header(header::ACCEPT_ENCODING, "identity")
        .header(header::CONNECTION, "close")
        .header(header::CONTENT_TYPE, "application/json");
    for (name, value) in credentials.headers(timestamp, &road_viewer::nonce(), &body) {
        request = request.header(name, value);
    }
    let response = request.body(body).send().await.map_err(transport_error)?;
    let status = response.status().as_u16();
    let bytes = match response.bytes().await {
        Ok(bytes) => bytes.to_vec(),
        Err(_) if !(200..300).contains(&status) => Vec::new(),
        Err(error) => return Err(transport_error(error)),
    };
    Ok(PostResult {
        ok: (200..300).contains(&status),
        status,
        body: String::from_utf8_lossy(&bytes).into_owned(),
    })
}
