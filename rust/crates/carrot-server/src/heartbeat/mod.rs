pub(crate) mod body;
pub mod environment;
mod http;
use crate::{Error, Value};
pub use environment::Environment;
pub use http::handle;
use std::sync::{Arc, Mutex};

#[derive(Debug, PartialEq, Eq)]
pub enum LoopExit {
    Returned,
    Cancelled,
}

pub struct Service {
    last: Mutex<Value>,
}

impl Service {
    pub fn new() -> Arc<Self> {
        // ccnc-hda1 #280: the shind0.synology.me heartbeat is not started; the
        // status stays "not yet" and Road Viewer receives the device heartbeat
        // from cweb_push instead.
        Arc::new(Self {
            last: Mutex::new(Value::object([
                ("ok", Value::Null),
                ("msg", Value::text("not yet")),
                ("ts", Value::integer(0)),
            ])),
        })
    }

    pub fn snapshot(&self) -> Result<Value, Error> {
        self.last
            .lock()
            .map(|value| value.clone())
            .map_err(|_| Error::Source("heartbeat state lock poisoned".into()))
    }
}
