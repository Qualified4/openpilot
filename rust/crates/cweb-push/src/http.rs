//! Stoppable reqwest transport for the shared RV1 client.
use openpilot_road_viewer_diag::Transport;
use reqwest::Client;
use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

pub struct Http<'a> {
    pub runtime: &'a tokio::runtime::Runtime,
    pub stop: &'a AtomicBool,
}

async fn request(
    url: &str,
    headers: &[(&'static str, String)],
    body: &[u8],
    timeout: Duration,
) -> Result<(u16, Vec<u8>), String> {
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
        .map_err(|error| error.to_string())?;
    let mut request = client
        .post(url)
        .header(reqwest::header::ACCEPT_ENCODING, "identity")
        .header(reqwest::header::CONNECTION, "close");
    for (name, value) in headers {
        request = request.header(*name, value);
    }
    let response = request
        .body(body.to_vec())
        .send()
        .await
        .map_err(|error| if error.is_timeout() { "timed out".into() } else { error.to_string() })?;
    let status = response.status().as_u16();
    let bytes = response.bytes().await.map(|b| b.to_vec()).unwrap_or_default();
    Ok((status, bytes))
}

impl Transport for Http<'_> {
    fn post(
        &mut self,
        url: &str,
        headers: &[(&'static str, String)],
        body: &[u8],
        timeout_s: f64,
    ) -> Result<(u16, Vec<u8>), String> {
        let timeout = Duration::try_from_secs_f64(timeout_s).map_err(|e| e.to_string())?;
        self.runtime.block_on(async {
            let mut pending = std::pin::pin!(request(url, headers, body, timeout));
            loop {
                if self.stop.load(Ordering::Relaxed) {
                    return Err("stopped".into());
                }
                if let Ok(result) =
                    tokio::time::timeout(Duration::from_millis(20), pending.as_mut()).await
                {
                    return result;
                }
            }
        })
    }
    fn sleep(&mut self, seconds: f64) -> bool {
        let deadline = Instant::now() + Duration::from_secs_f64(seconds.max(0.));
        while Instant::now() < deadline {
            if self.stop.load(Ordering::Relaxed) {
                return false;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        !self.stop.load(Ordering::Relaxed)
    }
}
