//! Project registration policy; hardware discovery and the visual spinner are external interfaces.
use jsonwebtoken::Algorithm;
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
};
use openpilot_logmessaged::{JsonValue, JsonView};
use openpilot_params::Params;
use openpilot_uploader::http::SigningKey;
use std::{
    fs::File,
    io::Read,
    path::Path,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
mod api;
mod hardware;
pub use api::response_text;
pub use hardware::NativeHardware;
pub mod utf7;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    TypedParams(#[from] openpilot_params_typed::Error),
    #[error(transparent)]
    Logging(#[from] openpilot_logging::Error),
    #[error(transparent)]
    Signing(#[from] openpilot_uploader::TransferError),
    #[error(transparent)]
    Version(#[from] openpilot_runtime_version::Error),
    #[error(transparent)]
    Http(#[from] ureq::Error),
    #[error(transparent)]
    Request(#[from] ureq::http::Error),
    #[error(transparent)]
    Url(#[from] url::ParseError),
    #[error(transparent)]
    Json(#[from] openpilot_logmessaged::JsonError),
    #[error(transparent)]
    DetectedEncoding(#[from] charset_norm::codecs::DecodeError),
    #[error("UTC datetime or registration expiration outside Python years 1..9999")]
    ClockRange,
    #[error("{0}")]
    Contract(&'static str),
    #[error("hardware: {0}")]
    Hardware(String),
    #[error("spinner: {0}")]
    Spinner(String),
    #[error("registration text contains unencodable Unicode")]
    UnicodeText,
    #[error("DongleId requires a UTF-8 STRING value")]
    IdentityType,
}

pub struct KeyPair {
    pub algorithm: Algorithm,
    pub private: String,
    pub public: String,
}

pub fn get_key_pair(persist: &Path) -> Result<Option<KeyPair>, Error> {
    for (name, algorithm) in [("id_rsa", Algorithm::RS256), ("id_ecdsa", Algorithm::ES256)] {
        let private_path = persist.join("comma").join(name);
        let public_path = private_path.with_extension("pub");
        if private_path.is_file() && public_path.is_file() {
            let mut private = File::open(private_path)?;
            let mut public = File::open(public_path)?;
            return Ok(Some(KeyPair {
                algorithm,
                private: read_text(&mut private)?,
                public: read_text(&mut public)?,
            }));
        }
    }
    Ok(None)
}
fn read_text(file: &mut File) -> Result<String, Error> {
    let mut text = String::new();
    file.read_to_string(&mut text)?;
    Ok(text.replace("\r\n", "\n").replace('\r', "\n"))
}

pub const UNREGISTERED_DONGLE_ID: &str = "UnregisteredDevice";

pub trait Hardware {
    fn serial(&mut self) -> Result<String, Error>;
    /// JSON null means unavailable; every other value ends IMEI polling.
    fn imei(&mut self, slot: usize) -> Result<JsonValue, Error>;
}
pub trait Spinner {
    fn start(&mut self) -> Result<(), Error>;
    fn update(&mut self, text: &str) -> Result<(), Error>;
    fn close(&mut self) -> Result<(), Error>;
}
pub trait Clock {
    fn monotonic(&mut self) -> f64;
    fn unix_seconds(&mut self) -> Result<i64, Error>;
    fn sleep(&mut self, duration: Duration) -> Result<(), Error>;
}
pub struct SystemClock(Instant);
impl Default for SystemClock {
    fn default() -> Self {
        Self(Instant::now())
    }
}
impl Clock for SystemClock {
    fn monotonic(&mut self) -> f64 {
        self.0.elapsed().as_secs_f64()
    }
    fn unix_seconds(&mut self) -> Result<i64, Error> {
        system_time_unix_seconds(SystemTime::now())
    }
    fn sleep(&mut self, duration: Duration) -> Result<(), Error> {
        std::thread::sleep(duration);
        Ok(())
    }
}

/// Convert a real system timestamp with the same floor-to-seconds and calendar range as UTC datetime.
pub fn system_time_unix_seconds(time: SystemTime) -> Result<i64, Error> {
    let seconds = match time.duration_since(UNIX_EPOCH) {
        Ok(duration) => i128::from(duration.as_secs()),
        Err(error) => {
            let duration = error.duration();
            -i128::from(duration.as_secs()) - i128::from(duration.subsec_nanos() != 0)
        }
    };
    if !(-62_135_596_800..=253_402_300_799).contains(&seconds) {
        return Err(Error::ClockRange);
    }
    i64::try_from(seconds).map_err(|_| Error::ClockRange)
}

/// A valid current date may still overflow when the source adds one hour before encoding the JWT.
pub fn registration_expiration(seconds: i64) -> Result<i64, Error> {
    if !(-62_135_596_800..=253_402_297_199).contains(&seconds) {
        return Err(Error::ClockRange);
    }
    Ok(seconds + 3600)
}

pub struct Registration<'a> {
    pub params: &'a Params,
    pub persist: &'a Path,
    pub logger: &'a mut Logger,
}
impl Registration<'_> {
    pub fn is_registered_device(&mut self) -> Result<bool, Error> {
        Ok(
            openpilot_params_typed::get_string(self.params, "DongleId", self.logger)?
                .is_some_and(|id| id != UNREGISTERED_DONGLE_ID),
        )
    }
    /// Offline identity only, as ccnc-hda1 `registration.register()` without comma Connect: keep the
    /// stored or factory dongle id for local logs, otherwise `UnregisteredDevice`. The comma API is
    /// never contacted (#320), so there is no key check, spinner or retry loop.
    pub fn register(
        &mut self,
        _hardware: &mut dyn Hardware,
        _clock: &mut dyn Clock,
        _spinner: Option<&mut dyn Spinner>,
    ) -> Result<JsonValue, Error> {
        let mut identity =
            openpilot_params_typed::get_string(self.params, "DongleId", self.logger)?;
        let fallback = self.persist.join("comma/dongle_id");
        if identity.is_none() && fallback_is_file(&fallback)? {
            identity = Some(
                read_text(&mut File::open(fallback)?)?
                    .trim_matches(|c: char| c.is_whitespace() || matches!(c, '\u{1c}'..='\u{1f}'))
                    .to_owned(),
            );
        }
        let identity = JsonValue::text(
            identity
                .as_deref()
                .filter(|id| !id.is_empty())
                .unwrap_or(UNREGISTERED_DONGLE_ID),
        );
        if let Some(text) = identity.to_utf8().filter(|id| id != UNREGISTERED_DONGLE_ID) {
            // The Cython STRING conversion can raise, but it ignores Params::put's I/O status.
            match self.params.put("DongleId", text.as_bytes()) {
                Ok(()) | Err(openpilot_params::Error::Io(_)) => {}
                Err(error) => return Err(error.into()),
            }
        }
        Ok(identity)
    }
}
fn fallback_is_file(path: &Path) -> Result<bool, Error> {
    match std::fs::metadata(path) {
        Ok(metadata) => Ok(metadata.is_file()),
        Err(error) if matches!(error.raw_os_error(), Some(2 | 20 | 9 | 40)) => Ok(false),
        Err(error) => Err(error.into()),
    }
}
