//! ccnc-hda1 #280: the "what changed" push to cwp.jominki354.live/notify is blocked.
use super::super::{Failure, Notification};
use crate::git_status;
use openpilot_params::Params;
use std::{path::PathBuf, sync::Arc};

pub struct Notify;

impl Notify {
    pub fn new(
        _service: Arc<git_status::Service>,
        _params: Option<Params>,
        _state: PathBuf,
    ) -> Self {
        Self
    }

    pub async fn send(&self, _context: Notification) -> Result<(), Failure> {
        Ok(())
    }
}
