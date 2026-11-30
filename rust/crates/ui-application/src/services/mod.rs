pub mod egpu;
pub mod firehose;
pub mod polling;
pub mod prime;
pub mod ssh;
use crate::api::{self, http};
use openpilot_timed::clock::{Clock, SystemClock};
use std::{path::PathBuf, sync::Arc};
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Params(#[from] crate::Error),
    #[error(transparent)]
    RawParams(#[from] openpilot_params::Error),
    #[error(transparent)]
    Token(#[from] api::Error),
    #[error(transparent)]
    Http(#[from] http::Error),
    #[error(transparent)]
    Version(#[from] openpilot_runtime_version::Error),
    #[error(transparent)]
    Json(#[from] openpilot_logmessaged::JsonError),
    #[error("UI API contract: {0}")]
    Contract(&'static str),
}
/// Clock inputs for the UI services. The comma API (prime status, firehose stats) is not
/// contacted: comma server connections were removed from this branch (#320).
#[derive(Clone)]
pub struct Api {
    pub systemd: PathBuf,
    pub clock: Arc<dyn Clock + Send + Sync>,
}
impl Api {
    pub fn new() -> Self {
        Self {
            systemd: "/lib/systemd/systemd".into(),
            clock: Arc::new(SystemClock),
        }
    }
}
impl Default for Api {
    fn default() -> Self {
        Self::new()
    }
}
pub fn truthy(value: &openpilot_logmessaged::JsonValue) -> bool {
    use openpilot_logmessaged::JsonView;
    match value.view() {
        JsonView::Null => false,
        JsonView::Bool(value) => value,
        JsonView::Integer(value) => value != "0",
        JsonView::Float(value) => value != 0.0,
        JsonView::Text(value) => !value.is_empty(),
        JsonView::Array(value) => !value.is_empty(),
        JsonView::Object(value) => !value.is_empty(),
    }
}

pub mod updater;
