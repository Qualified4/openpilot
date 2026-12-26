//! openpilot 메시지와 상태 파일을 UiSnapshot 으로 바꾼다.

pub mod files;

mod decode;
mod derive;
mod inputs;
mod link;
mod service;
mod settings;
mod state;

pub use decode::DecodeError;
pub use inputs::{Brightness, FileValues, Inputs, SignalLight};
pub use service::Service;
pub use state::SnapshotBuilder;

use openpilot_cereal::{car_capnp, custom_capnp, log_capnp};

#[cfg(test)]
mod tests;
