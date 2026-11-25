use super::{Client, Transport};
use crate::{
    model_spec::ModelSpec, session_contract::SessionContract, wire::Version, Deadline, Error,
};
use serde_json::{json, Value};
use std::{path::Path, time::Duration};

const PIN: &str = include_str!("../../data/n16.json");
const RESIDENT_WAIT: &str =
    "Waiting for resident Jetson model; new model setup requires ignition off";

pub(crate) fn selected_model() -> Result<ModelSpec, Error> {
    if !Path::new("/TICI").is_file() {
        return ModelSpec::parse(PIN.as_bytes());
    }
    let library = openpilot_usbgpu::library::current();
    let raw = library
        .effective_id()
        .and_then(|id| library.model_spec(&id))
        .map_err(|_| Error::Contract("Jetson boot model selection"))?;
    ModelSpec::parse(&serde_json::to_vec(&raw)?)
}

pub(crate) fn signed_release(spec: &ModelSpec) -> Result<Vec<u8>, Error> {
    let repository = std::env::current_dir()?;
    let library = openpilot_usbgpu::library::Library::for_runtime(&repository);
    let selected = library
        .selected()
        .map_err(|_| Error::Contract("Jetson boot release selection"))?;
    let path = selected["jetson_release"]
        .as_str()
        .ok_or(Error::Contract("Jetson boot release missing"))?;
    let release = std::fs::read(
        repository
            .join("openpilot/selfdrive/modeld/model_catalog")
            .join(path),
    )?;
    let manifest: Value = serde_json::from_slice(&release)?;
    if manifest["format"] != 1
        || manifest["signature"].as_str().is_none_or(str::is_empty)
        || manifest["model"]["sha256"] != spec.sha256
        || manifest["model"]["size"].as_u64() != Some(spec.nbytes)
    {
        return Err(Error::Contract(
            "Jetson signed release differs from the selected model",
        ));
    }
    Ok(release)
}

impl<T: Transport> Client<T> {
    fn jetson_offroad(&self) -> bool {
        self.app.as_ref().is_some_and(|app| (app.parked)())
    }

    fn jetson_progress(
        &self,
        peer: &Value,
        spec: &ModelSpec,
        stage: &str,
        fraction: Option<f64>,
        message: &str,
    ) {
        self.report("loading", stage, Some(peer), None);
        if let Ok(mut status) = self.status.lock() {
            status["sha256"] = json!(spec.sha256);
            status["model"] = json!(crate::status::model_name(&spec.sha256));
            status["preparation"] = json!({"stage":stage,"fraction":fraction,"message":message});
        }
    }

    pub(super) fn prepare_jetson(
        &mut self,
        hello: &mut Value,
    ) -> Result<(SessionContract, Value), Error> {
        let spec = selected_model()?;
        self.boot_update(hello, &spec)?;
        let version = self.transport.version();
        if version == Version::V2 && spec.stateful() && hello["stateful_v2"] != true {
            return Err(Error::Contract("Jetson has no stateful-v2 support"));
        }
        self.jetson_nav_u8 = version == Version::V2 && hello["carrot_nav_u8_v1"] == true;

        loop {
            while hello["loaded"] != spec.sha256 && !self.jetson_offroad() {
                self.require_setup()?;
                self.jetson_progress(hello, &spec, "resident-wait", None, RESIDENT_WAIT);
                let deadline = Deadline::after(Duration::from_secs(2))?;
                let sequence = self.send(12, b"{}", deadline)?;
                let state: Value =
                    serde_json::from_slice(&self.expect_setup(13, sequence, deadline)?.payload)?;
                let loaded = state
                    .get("loaded")
                    .filter(|value| value.is_null() || value.as_str().is_some_and(super::valid_sha))
                    .ok_or(Error::Contract("Jetson loaded state missing or invalid"))?;
                hello["loaded"] = loaded.clone();
                self.jetson_progress(hello, &spec, "resident-wait", None, RESIDENT_WAIT);
                if state["engine_state"] == "failed" {
                    return Err(Error::Contract("Jetson resident engine preparation failed"));
                }
                if hello["loaded"] != spec.sha256 && !self.jetson_offroad() {
                    std::thread::sleep(Duration::from_millis(500));
                }
            }

            self.require_setup()?;
            self.jetson_progress(
                hello,
                &spec,
                "prepare",
                None,
                "Waiting for Jetson model preparation",
            );
            if let Some(state) = self.jetson_engine(hello, &spec)? {
                let session = SessionContract::parse_owner(state["spec"].clone(), version)?;
                if session.spec != spec {
                    return Err(Error::Contract(
                        "Jetson engine does not match the boot model contract",
                    ));
                }
                hello["loaded"] = json!(spec.sha256);
                self.report("loading", "engine", Some(hello), Some(&state));
                return Ok((session, state));
            }
            // Ignition started during pending setup. Keep the same USB owner.
            hello["loaded"] = Value::Null;
        }
    }

    fn jetson_engine(&mut self, peer: &Value, spec: &ModelSpec) -> Result<Option<Value>, Error> {
        let mut offroad = self.jetson_offroad();
        if !offroad && peer["loaded"] != spec.sha256 {
            return Ok(None);
        }
        let mut deadline = Deadline::after(Duration::from_secs(60))?;
        let sequence = self.send(
            3,
            &serde_json::to_vec(&json!({
                "sha256": spec.sha256, "nbytes": spec.nbytes, "frame_skip": spec.frame_skip
            }))?,
            deadline,
        )?;
        let mut acknowledged = false;
        loop {
            let still_offroad = self.jetson_offroad();
            if (acknowledged || offroad) && !still_offroad {
                return Ok(None);
            }
            offroad |= still_offroad;
            let Some(message) = self.receive_setup_poll(deadline)? else {
                continue;
            };
            if message.header.kind == 14 {
                return Err(Error::Contract("Jetson preparation peer error"));
            }
            if message.header.kind == 7 {
                if !self.jetson_offroad() {
                    return Ok(None);
                }
                let progress: Value = serde_json::from_slice(&message.payload)?;
                let stage = match progress["stage"].as_str() {
                    Some(stage @ ("patch" | "parse" | "build" | "load")) => stage,
                    _ => "prepare",
                };
                let fraction = progress["frac"]
                    .as_f64()
                    .filter(|value| (0. ..=1.).contains(value));
                self.jetson_progress(
                    peer,
                    spec,
                    stage,
                    fraction,
                    "Waiting for Jetson model preparation",
                );
                continue;
            }
            if message.header.kind != 4
                || !(message.header.sequence == sequence
                    || (acknowledged && message.header.sequence == 0))
            {
                continue;
            }
            let state: Value = serde_json::from_slice(&message.payload)?;
            if !state.is_object() {
                return Err(Error::Contract("Jetson engine response object"));
            }
            if !state["sha256"].is_null() && state["sha256"] != spec.sha256 {
                if message.header.sequence == sequence {
                    return Err(Error::Contract("Jetson engine response model identity"));
                }
                continue;
            }
            match state["state"].as_str() {
                Some("ready") => return Ok(Some(state)),
                Some("failed") => return Err(Error::Contract("Jetson engine preparation failed")),
                Some("need_upload") => {
                    return Err(Error::Contract(
                        "Jetson engine missing; prepare it with the signed updater",
                    ))
                }
                Some("building" | "loading" | "none") => {}
                _ => return Err(Error::Contract("Jetson engine response state")),
            }
            if !acknowledged {
                acknowledged = true;
                deadline = Deadline::after(Duration::from_secs(900))?;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        client::{Client, Message, Transport},
        owner::Backend,
        wire::{self, Header},
        Deadline, Error,
    };
    use serde_json::{json, Value};
    use std::sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    };

    struct Peer {
        ignition: Arc<AtomicBool>,
        request: Option<Header>,
        kinds: Vec<u16>,
        older: bool,
        malformed: bool,
    }

    impl Transport for Peer {
        fn send(&mut self, bytes: &[u8], _: Deadline) -> Result<(), Error> {
            let header = Header::decode(bytes[..32].try_into().unwrap())?;
            self.kinds.push(header.kind);
            self.request = Some(header);
            Ok(())
        }
        fn receive(&mut self, _: Deadline) -> Result<Message, Error> {
            let request = self.request.take().ok_or(Error::Closed)?;
            let spec: Value = serde_json::from_str(super::PIN)?;
            let (kind, payload) = match (request.kind, request.sequence) {
                (1, _) => (
                    2,
                    json!({
                        "protocol":2, "carrot_host":"jetson", "loaded":null, "stateful_v2":!self.older
                    }),
                ),
                (3, 2) => {
                    self.ignition.store(true, Ordering::Release);
                    (4, json!({"state":"building","sha256":spec["sha256"]}))
                }
                (12, 3) => (13, json!({"loaded":spec["sha256"]})),
                (3, 4) => {
                    let mut changed = spec;
                    if self.malformed {
                        changed["checkpoint"] = json!("mutated");
                    }
                    (4, json!({"state":"ready","spec":changed}))
                }
                _ => return Err(Error::Closed),
            };
            let payload = serde_json::to_vec(&payload)?;
            let encoded = wire::frame(kind, request.sequence, &payload, false)?;
            let header = Header::decode(encoded[..32].try_into().unwrap())?;
            Ok(Message { header, payload })
        }
        fn close(&mut self) {}
    }

    #[test]
    fn ignition_deferral_keeps_usb_until_exact_model_validation() {
        let root = tempfile::tempdir().unwrap();
        let ignition = Arc::new(AtomicBool::new(false));
        let peer = Peer {
            ignition: Arc::clone(&ignition),
            request: None,
            kinds: Vec::new(),
            older: false,
            malformed: true,
        };
        let mut client = Client::app(peer, root.path().to_owned());
        client.app.as_mut().unwrap().parked = Arc::new(move || !ignition.load(Ordering::Acquire));
        assert!(matches!(
            client.connect(),
            Err(Error::Contract(
                "Jetson engine does not match the boot model contract"
            ))
        ));
        assert_eq!(client.transport.kinds, [1, 3, 12, 3]);
        assert!(client.dead());
        assert!(!root.path().join("selected.json").exists());
    }

    #[test]
    fn older_jetson_without_stateful_capability_sends_no_setup_request() {
        let root = tempfile::tempdir().unwrap();
        let peer = Peer {
            ignition: Arc::new(AtomicBool::new(false)),
            request: None,
            kinds: Vec::new(),
            older: true,
            malformed: false,
        };
        let mut client = Client::app(peer, root.path().to_owned());
        assert!(matches!(
            client.connect(),
            Err(Error::Contract("Jetson has no stateful-v2 support"))
        ));
        assert_eq!(client.transport.kinds, [1]);
    }
    #[test]
    fn signed_release_identity_must_match_the_selected_contract() {
        let mut spec = super::selected_model().unwrap();
        let release = super::signed_release(&spec).unwrap();
        let manifest: Value = serde_json::from_slice(&release).unwrap();
        assert_eq!(manifest["model"]["sha256"], spec.sha256);
        spec.nbytes += 1;
        assert!(super::signed_release(&spec).is_err());
    }
}
