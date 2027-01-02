pub mod diagnostics;
use crate::{http::Application, http_response, params::Backend, Error, Value};
use hyper::{header, Method, Request, Response, StatusCode};
use num_traits::{ToPrimitive, Zero};
use openpilot_usbgpu::{
    hardware::USB_IDS,
    library::Library,
    model::{self, Manifest, Paths},
    model_delivery::failure,
};
use std::{
    env, fs,
    io::Write,
    path::{Path, PathBuf},
    sync::Arc,
    time::{SystemTime, UNIX_EPOCH},
};

const STATUS_ROUTE: &str = "/api/egpu/model";
const DIAGNOSTICS_ROUTE: &str = "/api/egpu/model/diagnostics";
const RESTART_ROUTE: &str = "/api/egpu/model/compile-restart";
pub const RETRY_ROUTE: &str = "/api/egpu/model/retry-verification";
const DEFAULT_MANIFEST_URL: &str = model::DEFAULT_MANIFEST_URL;
const STATES: [&str; 11] = [
    "checking",
    "downloading",
    "verifying",
    "ready",
    "waiting_for_ignition",
    "compiling",
    "compiled",
    "error",
    "waiting_for_network",
    "installing",
    "installed",
];
const UPDATING: [&str; 7] = [
    "checking",
    "downloading",
    "verifying",
    "compiling",
    "error",
    "waiting_for_network",
    "installing",
];
const BUSY: [&str; 6] = [
    "checking",
    "downloading",
    "verifying",
    "compiling",
    "waiting_for_network",
    "installing",
];

pub struct ModelFiles {
    pub paths: Paths,
    pub usb_devices: PathBuf,
    pub timestamp: Option<f64>,
    pub telemetry: diagnostics::Telemetry,
    /// Repository whose model library names this boot's selection; `None`
    /// compares a delivery error with the active cache model only.
    pub repository: Option<PathBuf>,
}

pub fn matches(path: &str) -> bool {
    matches!(path, STATUS_ROUTE | RESTART_ROUTE | DIAGNOSTICS_ROUTE)
}

fn stored_status(cache: &Path) -> Value {
    fs::read_to_string(cache.join("status.json"))
        .ok()
        .and_then(|text| Value::parse(&text).ok())
        .filter(|value| {
            matches!(value, Value::Object(_))
                && value.get("schema_version").number_eq(1)
                && STATES.iter().any(|state| value.get("state").text_eq(state))
        })
        .unwrap_or_else(|| Value::Object(Vec::new()))
}

/// A non-blank text value, trimmed.
fn text(value: &Value) -> Option<String> {
    let Value::Text(_) = value else { return None };
    let value = value.string().ok()?;
    let value = value.trim();
    (!value.is_empty()).then(|| value.to_owned())
}

/// Whether a stored delivery error belongs to the past: written in another
/// boot (both boot ids known and different), or for a model that is none of
/// `current_models`. Anything unknown keeps the error.
fn stale_delivery_error(
    status: &Value,
    current_boot: Option<&str>,
    current_models: &[String],
) -> bool {
    if let (Some(written), Some(now)) = (text(status.get("boot_id")), current_boot) {
        if written != now.trim() {
            return true;
        }
    }
    text(status.get("sha256"))
        .is_some_and(|sha| !current_models.is_empty() && !current_models.contains(&sha))
}

fn name(value: &Value) -> Option<String> {
    let Value::Text(_) = value else { return None };
    let value = value.string().ok()?;
    (!value.is_empty()
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b)))
    .then_some(value)
}

fn manifest(value: &Value) -> Option<Manifest> {
    let model_id = name(value.get("model_id"))?;
    let filename = name(value.get("filename"))?;
    if !filename.ends_with(".pkl") && !filename.ends_with(".onnx") {
        return None;
    }
    let Value::Integer(size) = value.get("size") else {
        return None;
    };
    let size = size
        .to_u64()
        .filter(|size| (1..=4 * 1024 * 1024 * 1024).contains(size))?;
    let Value::Text(_) = value.get("sha256") else {
        return None;
    };
    let sha256 = value.get("sha256").string().ok()?;
    if sha256.len() != 64
        || !sha256
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    {
        return None;
    }
    let Value::Text(_) = value.get("url") else {
        return None;
    };
    let source_url = value.get("url").string().ok()?;
    if source_url.is_empty() {
        return None;
    }
    let base = url::Url::parse(DEFAULT_MANIFEST_URL).ok()?;
    let source_url = source_url
        .trim_start_matches(|c: char| c.is_ascii() && c <= ' ')
        .replace(['\t', '\r', '\n'], "");
    let relative = if source_url
        .get(..8)
        .is_some_and(|prefix| prefix.eq_ignore_ascii_case("https://"))
    {
        let remainder = &source_url[8..];
        if remainder.is_empty() || remainder.starts_with(['/', '?', '#']) {
            remainder
        } else {
            &source_url
        }
    } else {
        &source_url
    };
    let url = base.join(relative).ok()?;
    if url.scheme() != "https" {
        return None;
    }
    Some(Manifest {
        model_id,
        filename,
        size,
        sha256,
        url: url.into(),
    })
}

fn cache_filename(manifest: &Manifest) -> String {
    let file = Path::new(&manifest.filename);
    let stem = file
        .file_stem()
        .unwrap_or(file.as_os_str())
        .to_string_lossy();
    let suffix = file
        .extension()
        .map(|suffix| format!(".{}", suffix.to_string_lossy()))
        .unwrap_or_default();
    format!("{stem}-{}{suffix}", &manifest.sha256[..16])
}

impl ModelFiles {
    pub fn original(repository: &Path) -> Self {
        let cache = env::var_os("CARROT_BIG_MODEL_DIR")
            .filter(|value| !value.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| {
                if Path::new("/TICI").is_file() {
                    "/data/media/0/carrot/models".into()
                } else {
                    PathBuf::from(env::var_os("HOME").unwrap_or_default()).join(".comma/models")
                }
            });
        Self {
            paths: Paths {
                models: repository.join("openpilot/selfdrive/modeld/models"),
                cache,
                assets: model::assets(repository),
            },
            usb_devices: "/sys/bus/usb/devices".into(),
            timestamp: None,
            telemetry: Default::default(),
            repository: Some(repository.to_owned()),
        }
    }

    /// This kernel boot's id, trimmed; `None` when unreadable or blank.
    fn current_boot_id(&self) -> Option<String> {
        let text = fs::read_to_string(&self.telemetry.boot_id).ok()?;
        let text = text.trim();
        (!text.is_empty()).then(|| text.to_owned())
    }

    /// SHA-256 of every model this boot can be working on: the active cache
    /// model, this boot's frozen selection and the pending preference.
    fn current_models(&self, manifest: Option<&Manifest>) -> Vec<String> {
        let mut shas: Vec<String> = manifest.map(|m| m.sha256.clone()).into_iter().collect();
        if let Some(repository) = &self.repository {
            let library = Library::for_runtime(repository);
            let sha = |entry: &serde_json::Value| {
                entry
                    .pointer("/egpu/sha256")
                    .and_then(serde_json::Value::as_str)
                    .map(str::to_owned)
            };
            if let Ok(entry) = library.selected() {
                shas.extend(sha(&entry));
            }
            if let (Ok(key), Ok(catalog)) = (library.preferred(), library.catalog()) {
                shas.extend(catalog.get(&key).and_then(sha));
            }
        }
        shas
    }

    fn active_manifest(&self) -> Result<Option<Manifest>, Error> {
        let text = match fs::read_to_string(self.paths.cache.join("state.json")) {
            Ok(text) => text,
            Err(error)
                if error.kind() == std::io::ErrorKind::NotFound
                    || error.kind() == std::io::ErrorKind::InvalidData =>
            {
                return Ok(None)
            }
            Err(error) => return Err(error.into()),
        };
        let Ok(state) = Value::parse(&text) else {
            return Ok(None);
        };
        if state.get("previous") != &Value::Null && manifest(state.get("previous")).is_none() {
            return Ok(None);
        }
        let Some(manifest) = manifest(state.get("active")) else {
            return Ok(None);
        };
        let path = self.paths.cache.join(cache_filename(&manifest));
        if !path.is_file() {
            return Ok(None);
        }
        Ok((path.metadata()?.len() == manifest.size).then_some(manifest))
    }

    fn present(&self) -> bool {
        let Ok(entries) = fs::read_dir(&self.usb_devices) else {
            return false;
        };
        entries.filter_map(Result::ok).any(|entry| {
            let path = entry.path();
            let read_id = |name| {
                fs::read_to_string(path.join(name)).ok().and_then(|text| {
                    let trimmed = text.trim().strip_prefix('+').unwrap_or(text.trim());
                    u16::from_str_radix(
                        trimmed
                            .strip_prefix("0x")
                            .or_else(|| trimmed.strip_prefix("0X"))
                            .unwrap_or(trimmed),
                        16,
                    )
                    .ok()
                })
            };
            let Some(vendor) = read_id("idVendor") else {
                return false;
            };
            let Some(product) = read_id("idProduct") else {
                return false;
            };
            USB_IDS.contains(&(vendor, product))
                && fs::read_to_string(path.join("speed"))
                    .ok()
                    .and_then(|value| openpilot_runtime_core::python_float::parse(&value))
                    .is_some_and(|speed| speed >= 5000.)
        })
    }

    pub fn status(&self, params: &Backend) -> Result<Value, Error> {
        let hardware_seen = params
            .native_params()
            .is_some_and(|params| params.get_bool("UsbGpuHardwareSeen").unwrap_or(false));
        if !hardware_seen {
            return Ok(Value::object([
                ("ok", Value::Bool(true)),
                ("available", Value::Bool(false)),
            ]));
        }
        let status = stored_status(&self.paths.cache);
        let manifest = self.active_manifest()?;
        let stale = status.get("state").text_eq("error")
            && stale_delivery_error(
                &status,
                self.current_boot_id().as_deref(),
                &self.current_models(manifest.as_ref()),
            );
        let stale_detail = if stale {
            status.get("detail").clone()
        } else {
            Value::Null
        };
        // A delivery error of another boot or model says nothing about now.
        let status = if stale {
            Value::Object(Vec::new())
        } else {
            status
        };
        let boolean = |key| {
            params
                .native_params()
                .is_some_and(|params| params.get_bool(key).unwrap_or(false))
        };
        let active = boolean("UsbGpuActive") && !boolean("UsbGpuLoading");
        let same_model = manifest
            .as_ref()
            .is_some_and(|model| !status.truth() || status.get("sha256").text_eq(&model.sha256));
        let phase = status.get("state");
        let updating = UPDATING.iter().any(|state| phase.text_eq(state));
        // Without a fresh status only a running worker proves the model works.
        let unproven = stale && !active;
        let compiled = same_model
            && !updating
            && !unproven
            && model::active_compiled_path(&self.paths).is_some();
        let mut state = if unproven {
            Value::text("checking")
        } else if updating {
            phase.clone()
        } else if compiled {
            Value::text(if phase.text_eq("installed") {
                "installed"
            } else {
                "compiled"
            })
        } else if same_model {
            Value::text(if phase.text_eq("waiting_for_ignition") {
                "waiting_for_ignition"
            } else {
                "ready"
            })
        } else {
            Value::text("checking")
        };
        let fallback = Value::integer(
            manifest
                .as_ref()
                .filter(|_| same_model)
                .map_or(0, |manifest| manifest.size),
        );
        let downloaded = if status.has("downloaded_bytes") {
            status.get("downloaded_bytes")
        } else {
            &fallback
        }
        .int()?;
        let total = if status.has("total_bytes") {
            status.get("total_bytes")
        } else {
            &fallback
        }
        .int()?;
        let progress = if total > num_bigint::BigInt::zero() {
            let percentage = Value::Integer(downloaded.clone()).float()? * 100.
                / Value::Integer(total.clone()).float()?;
            let bounded = if percentage.is_nan() {
                0.
            } else {
                percentage.clamp(0., 100.)
            };
            Value::Float(
                format!("{bounded:.1}")
                    .parse()
                    .map_err(|_| Error::Source("invalid progress".into()))?,
            )
        } else {
            Value::Null
        };
        let engaged = params
            .native_params()
            .is_some_and(|params| params.get_bool("IsEngaged").unwrap_or(false));
        let identity = |key: &str| {
            if status.truth() {
                status.get(key).clone()
            } else {
                manifest
                    .as_ref()
                    .map(|m| {
                        Value::text(if key == "model_id" {
                            &m.model_id
                        } else {
                            &m.sha256
                        })
                    })
                    .unwrap_or(Value::Null)
            }
        };
        let mut error_code = status.get("error_code").clone();
        let mut detail = status.get("detail").clone();
        let root = manifest
            .as_ref()
            .map(|manifest| self.paths.cache.join("precompiled").join(&manifest.sha256));
        let quarantine = root.as_deref().and_then(failure::quarantine);
        // Boot preparation lifts a quarantine the worker's environment caused,
        // so only a model quarantine keeps the restart (reboot) button off.
        let blocked = quarantine == Some(failure::Cause::Model);
        let mut rejection = match root
            .as_deref()
            .filter(|_| same_model && quarantine != Some(failure::Cause::Environment))
        {
            Some(root) => {
                let boot = fs::read_to_string(&self.telemetry.boot_id).unwrap_or_default();
                failure::rejection_status(root, boot.trim())
            }
            None => serde_json::json!({"blocked": false}),
        };
        if boolean("UsbGpuStartupFailed") && !active {
            let failure = manifest.as_ref().map_or_else(
                || Value::Object(Vec::new()),
                |manifest| {
                    diagnostics::current(
                        &self.paths.cache,
                        &manifest.sha256,
                        &self.telemetry.boot_id,
                    )
                },
            );
            state = Value::text("error");
            error_code = if failure.has("error_code") {
                failure.get("error_code").clone()
            } else {
                Value::text("runtime")
            };
            detail = match failure.get("worker").get("stage") {
                Value::Text(_) => Value::text(&format!(
                    "Last worker stage: {}",
                    failure.get("worker").get("stage").string()?
                )),
                _ => Value::Null,
            };
        }
        if !active {
            // The eGPU could not start on this software: say why, in one line.
            let boot = fs::read_to_string(&self.telemetry.boot_id).unwrap_or_default();
            let boot = (quarantine != Some(failure::Cause::Environment)).then_some(boot.trim());
            if let Some(reason) = root
                .as_deref()
                .and_then(|root| failure::environment_failure(root, boot))
            {
                state = Value::text("error");
                error_code = Value::text("environment");
                detail = Value::text(&reason);
            }
        }
        let recovery = if active {
            Value::Object(Vec::new())
        } else {
            self.telemetry.recovery()?
        };
        if ["waiting", "recovering", "ready"]
            .iter()
            .any(|phase| recovery.get("state").text_eq(phase))
        {
            state = Value::text(if recovery.get("state").text_eq("ready") {
                "recovery_ready"
            } else {
                "recovering"
            });
            error_code = Value::Null;
            detail = Value::Null;
        } else if recovery.get("state").text_eq("stopped") {
            state = Value::text("recovery_stopped");
            error_code = Value::Null;
            detail = Value::Null;
        }
        // Percent of the start in progress; `progress` above is the model download.
        let egpu_progress = recovery.get("progress").clone();
        let mut compiled = compiled;
        if blocked && same_model && !active {
            compiled = false;
            state = Value::text("error");
            error_code = Value::text("rejected");
            detail = rejection["error"].as_str().map_or(Value::Null, Value::text);
        }
        let can_request = rejection["can_request"] == true
            && same_model
            && !active
            && !engaged
            && boolean("IsOffroad")
            && !boolean("IsOnroad")
            && !boolean("UsbGpuLoading")
            && !BUSY.iter().any(|busy| phase.text_eq(busy))
            && !["waiting", "recovering", "ready"]
                .iter()
                .any(|busy| recovery.get("state").text_eq(busy));
        rejection["can_request"] = can_request.into();
        // A worker that could not start is retried by a reboot even with the model compiled.
        let environment = error_code.text_eq("environment");
        let can_restart = !blocked
            && !error_code.text_eq("rejected")
            && !recovery.truth()
            && same_model
            && (!compiled || environment)
            && !engaged
            && !BUSY.iter().any(|phase| state.text_eq(phase));
        Ok(Value::object([
            ("ok", Value::Bool(true)),
            ("available", Value::Bool(true)),
            ("state", state),
            ("model_id", identity("model_id")),
            ("sha256", identity("sha256")),
            ("downloaded_bytes", Value::Integer(downloaded)),
            ("total_bytes", Value::Integer(total)),
            ("progress", progress),
            ("detail", detail),
            ("error_code", error_code),
            (
                "retry_count",
                if status.has("retry_count") {
                    status.get("retry_count").clone()
                } else {
                    Value::integer(0)
                },
            ),
            (
                "retry_in_seconds",
                if status.has("retry_in_seconds") {
                    status.get("retry_in_seconds").clone()
                } else {
                    Value::integer(0)
                },
            ),
            ("active", Value::Bool(active)),
            ("egpu_progress", egpu_progress),
            ("recovery", recovery),
            ("rejection", Value::parse(&rejection.to_string())?),
            ("started_at", status.get("started_at").clone()),
            ("updated_at", status.get("updated_at").clone()),
            ("compiled", Value::Bool(compiled)),
            ("engaged", Value::Bool(engaged)),
            ("can_restart", Value::Bool(can_restart)),
            ("stale_delivery_error", Value::Bool(stale)),
            ("stale_delivery_detail", stale_detail),
        ]))
    }

    pub fn diagnostics(&self) -> Result<(StatusCode, Value), Error> {
        let manifest = self.active_manifest()?;
        let failure = manifest.as_ref().map_or_else(
            || Value::Object(Vec::new()),
            |manifest| diagnostics::saved(&self.paths.cache, &manifest.sha256),
        );
        let delivery = stored_status(&self.paths.cache);
        let delivery_failed = delivery.get("state").text_eq("error")
            && (delivery.get("detail").truth() || delivery.get("error_code").truth());
        let boot = self.current_boot_id();
        // true/false only when both sides name a boot; otherwise unknown.
        let same_boot = |recorded: &Value| match (&boot, text(recorded)) {
            (Some(now), Some(then)) => Value::Bool(*now == then),
            _ => Value::Null,
        };
        let delivery_from_current_boot = same_boot(delivery.get("boot_id"));
        if failure.truth() {
            // A runtime failure keeps its fields and meaning; a delivery
            // error beside it is named separately, by its own model and boot.
            let manifest = manifest
                .ok_or_else(|| Error::Source("missing matching diagnostic manifest".into()))?;
            // Unchanged comparison of the runtime failure's boot.
            let failure_boot = fs::read_to_string(&self.telemetry.boot_id)
                .ok()
                .filter(|id| !id.trim().is_empty() && failure.get("boot_id").truth())
                .map_or(Value::Null, |id| {
                    Value::Bool(failure.get("boot_id").text_eq(id.trim()))
                });
            let mut fields = vec![
                ("model_id", Value::text(&manifest.model_id)),
                ("sha256", Value::text(&manifest.sha256)),
                ("failure_from_current_boot", failure_boot),
                ("usb_present", Value::Bool(self.present())),
            ];
            if delivery_failed {
                fields.extend([
                    ("report_source", Value::text("runtime+delivery")),
                    ("delivery_model_id", delivery.get("model_id").clone()),
                    ("delivery_sha256", delivery.get("sha256").clone()),
                    ("delivery_from_current_boot", delivery_from_current_boot),
                ]);
            }
            fields.extend([("delivery_status", delivery), ("failure", failure)]);
            let fields = fields
                .into_iter()
                .map(|(key, value)| (key.chars().map(u32::from).collect(), value))
                .collect();
            return Ok((StatusCode::OK, Value::Object(fields)));
        }
        if delivery_failed {
            // Delivery alone: identity comes from the delivery record only,
            // never from another model that happens to be active.
            return Ok((
                StatusCode::OK,
                Value::object([
                    ("report_source", Value::text("delivery")),
                    ("model_id", delivery.get("model_id").clone()),
                    ("sha256", delivery.get("sha256").clone()),
                    ("failure_from_current_boot", Value::Null),
                    ("delivery_from_current_boot", delivery_from_current_boot),
                    ("usb_present", Value::Bool(self.present())),
                    ("delivery_status", delivery),
                    ("failure", Value::Object(Vec::new())),
                ]),
            ));
        }
        Ok((
            StatusCode::NOT_FOUND,
            Value::object([
                ("ok", Value::Bool(false)),
                (
                    "error",
                    Value::text("No matching saved eGPU failure report."),
                ),
            ]),
        ))
    }

    fn write_restart_status(&self, manifest: &Manifest) -> Result<(), Error> {
        let now = self.timestamp.map(Ok).unwrap_or_else(|| {
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|duration| duration.as_secs_f64())
                .map_err(|error| Error::Source(error.to_string()))
        })?;
        let previous = stored_status(&self.paths.cache);
        let started = if previous.get("state").text_eq("waiting_for_ignition") {
            if previous.get("started_at").truth() {
                previous.get("started_at").float()?
            } else {
                now
            }
        } else {
            now
        };
        let status = Value::object([
            ("schema_version", Value::integer(1)),
            ("state", Value::text("waiting_for_ignition")),
            ("started_at", Value::Float(started)),
            ("updated_at", Value::Float(now)),
            ("model_id", Value::text(&manifest.model_id)),
            ("sha256", Value::text(&manifest.sha256)),
            ("downloaded_bytes", Value::integer(manifest.size)),
            ("total_bytes", Value::integer(manifest.size)),
            (
                "detail",
                Value::text("restart requested; compilation will begin during boot"),
            ),
        ]);
        fs::create_dir_all(&self.paths.cache)?;
        let mut temporary = tempfile::Builder::new()
            .prefix(".status-")
            .suffix(".json")
            .tempfile_in(&self.paths.cache)?;
        let mut ordered = match status {
            Value::Object(fields) => fields,
            _ => unreachable!(),
        };
        ordered.sort_by(|left, right| left.0.cmp(&right.0));
        let bytes = Value::Object(ordered)
            .encode()?
            .replace(": ", ":")
            .replace(", ", ",");
        temporary.write_all(bytes.as_bytes())?;
        temporary.write_all(b"\n")?;
        temporary.as_file().sync_all()?;
        temporary
            .persist(self.paths.cache.join("status.json"))
            .map_err(|error| Error::Io(error.error))?;
        Ok(())
    }

    /// `api_retry_verification`: leave a request for a later boot's installer.
    /// Nothing is unblocked and no GPU work starts now.
    pub fn retry_verification(
        &self,
        params: &Backend,
        body: &serde_json::Value,
    ) -> Result<(StatusCode, Value), Error> {
        let reject = |code, error: &str| {
            (
                code,
                Value::object([("ok", Value::Bool(false)), ("error", Value::text(error))]),
            )
        };
        if !params.has_params() {
            return Ok(reject(
                StatusCode::SERVICE_UNAVAILABLE,
                "params unavailable",
            ));
        }
        let manifest = self.active_manifest()?;
        let Some(manifest) = manifest.filter(|manifest| {
            body.as_object().is_some_and(|body| body.len() == 1)
                && body["sha256"] == manifest.sha256
        }) else {
            return Ok(reject(
                StatusCode::CONFLICT,
                "model changed; refresh before requesting verification",
            ));
        };
        if !self
            .status(params)?
            .get("rejection")
            .get("can_request")
            .truth()
        {
            return Ok(reject(
                StatusCode::CONFLICT,
                "turn ignition off and wait for offroad; matching blocked-model diagnostics are required",
            ));
        }
        let root = self.paths.cache.join("precompiled").join(&manifest.sha256);
        let boot = fs::read_to_string(&self.telemetry.boot_id).unwrap_or_default();
        if let Err(error) = failure::request_retry(&root, boot.trim()) {
            return Ok(reject(StatusCode::CONFLICT, &error.to_string()));
        }
        Ok((
            StatusCode::OK,
            Value::object([
                ("ok", Value::Bool(true)),
                ("reboot_required", Value::Bool(true)),
            ]),
        ))
    }

    pub fn restart(&self, params: &mut Backend) -> Result<(StatusCode, Value), Error> {
        let reject = |code, error| {
            (
                code,
                Value::object([("ok", Value::Bool(false)), ("error", Value::text(error))]),
            )
        };
        if !params.has_params() {
            return Ok(reject(
                StatusCode::INTERNAL_SERVER_ERROR,
                "params unavailable",
            ));
        }
        let status = self.status(params)?;
        if !status.get("available").truth() {
            return Ok(reject(
                StatusCode::NOT_FOUND,
                "eGPU has never been connected",
            ));
        }
        if status.get("engaged").truth() {
            return Ok(reject(
                StatusCode::CONFLICT,
                "disengage openpilot and park before restarting",
            ));
        }
        if !status.get("can_restart").truth() {
            return Ok((
                StatusCode::CONFLICT,
                Value::object([
                    ("ok", Value::Bool(false)),
                    ("error", Value::text("model is not ready for compilation")),
                    ("state", status.get("state").clone()),
                ]),
            ));
        }
        if !self.present() {
            return Ok(reject(
                StatusCode::CONFLICT,
                "turn ignition on and wait for eGPU power",
            ));
        }
        let Some(manifest) = self.active_manifest()? else {
            return Ok(reject(
                StatusCode::CONFLICT,
                "verified model is unavailable",
            ));
        };
        if self.active_manifest()?.is_none() {
            return Ok(reject(
                StatusCode::CONFLICT,
                "verified model is unavailable",
            ));
        }
        self.write_restart_status(&manifest)?;
        params.put("DoReboot", &Value::Bool(true), None)?;
        Ok((
            StatusCode::OK,
            Value::object([
                ("ok", Value::Bool(true)),
                ("reboot_requested", Value::Bool(true)),
            ]),
        ))
    }
}

pub async fn retry(
    request: Request<crate::http::RequestBody>,
    app: Arc<Application>,
    files: Arc<ModelFiles>,
) -> Response<crate::http::Body> {
    if request.method() != Method::POST {
        let mut response = http_response::text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            false,
        );
        response
            .headers_mut()
            .insert(header::ALLOW, header::HeaderValue::from_static("POST"));
        return response;
    }
    let body = crate::http::read_json(request)
        .await
        .ok()
        .and_then(|value| value.encode().ok())
        .and_then(|text| serde_json::from_str(&text).ok())
        .unwrap_or(serde_json::Value::Null);
    let result = tokio::task::spawn_blocking(move || {
        let params = app
            .params
            .lock()
            .map_err(|_| Error::Source("Params lock poisoned".into()))?;
        files.retry_verification(&params, &body)
    })
    .await;
    let answer = match result {
        Ok(Ok((code, payload))) => http_response::json_response(code, payload, false, "").ok(),
        _ => None,
    };
    answer.unwrap_or_else(|| {
        http_response::text(
            StatusCode::INTERNAL_SERVER_ERROR,
            "500 Internal Server Error",
            false,
        )
    })
}

pub async fn handle<T>(
    request: &Request<T>,
    app: Arc<Application>,
    files: Arc<ModelFiles>,
    path: &str,
) -> Response<crate::http::Body> {
    let head = request.method() == Method::HEAD;
    let restart = path == RESTART_ROUTE;
    let diagnostic = path == DIAGNOSTICS_ROUTE;
    if if restart {
        request.method() != Method::POST
    } else {
        !matches!(request.method(), &Method::GET | &Method::HEAD)
    } {
        let mut response = http_response::text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        );
        response.headers_mut().insert(
            header::ALLOW,
            header::HeaderValue::from_static(if restart { "POST" } else { "GET,HEAD" }),
        );
        return response;
    }
    let result = tokio::task::spawn_blocking(move || {
        let mut params = app
            .params
            .lock()
            .map_err(|_| Error::Source("Params lock poisoned".into()))?;
        if restart {
            files.restart(&mut params)
        } else if diagnostic {
            files.diagnostics()
        } else {
            let mut value = files.status(&params)?;
            if let Value::Object(fields) = &mut value {
                let library = crate::egpu_library::status(&app.config.repository);
                fields.push((
                    "library".chars().map(u32::from).collect(),
                    Value::parse(&library.to_string())?,
                ));
            }
            Ok((StatusCode::OK, value))
        }
    })
    .await;
    let failure = || {
        let mut response = http_response::text(
            StatusCode::INTERNAL_SERVER_ERROR,
            "500 Internal Server Error\n\nServer got itself in trouble",
            head,
        );
        response.headers_mut().insert(
            header::CONNECTION,
            header::HeaderValue::from_static("close"),
        );
        response
    };
    match result {
        Ok(Ok((code, payload))) => {
            let mut response =
                http_response::json_response(code, payload, head, "").unwrap_or_else(|_| failure());
            if diagnostic && code == StatusCode::OK {
                response.headers_mut().insert(
                    header::CACHE_CONTROL,
                    header::HeaderValue::from_static("no-store"),
                );
                response.headers_mut().insert(
                    header::CONTENT_DISPOSITION,
                    header::HeaderValue::from_static(
                        "attachment; filename=\"egpu-diagnostics.json\"",
                    ),
                );
            }
            response
        }
        Ok(Err(error)) => {
            eprintln!("eGPU model: {error}");
            failure()
        }
        Err(error) => {
            eprintln!("eGPU model task: {error}");
            failure()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ACTIVE: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    const OTHER: &str = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";

    struct Fixture {
        _root: tempfile::TempDir,
        files: ModelFiles,
        params: Backend,
    }

    fn fixture(active_model: bool) -> Fixture {
        let root = tempfile::tempdir().unwrap();
        let cache = root.path().join("cache");
        fs::create_dir_all(&cache).unwrap();
        fs::create_dir_all(root.path().join("usb")).unwrap();
        fs::write(root.path().join("boot_id"), "boot-now\n").unwrap();
        if active_model {
            let model = serde_json::json!({
                "model_id": "active-model", "filename": "big.pkl", "size": 7,
                "sha256": ACTIVE, "url": "https://example.invalid/big.pkl",
            });
            fs::write(
                cache.join("state.json"),
                serde_json::json!({"active": model, "previous": null}).to_string(),
            )
            .unwrap();
            let manifest: Manifest = serde_json::from_value(model).unwrap();
            fs::write(cache.join(cache_filename(&manifest)), b"1234567").unwrap();
        }
        let params = openpilot_params::Params::for_runtime_at(&root.path().join("params")).unwrap();
        params.put_bool("UsbGpuHardwareSeen", true).unwrap();
        let files = ModelFiles {
            paths: Paths {
                models: root.path().join("models"),
                cache,
                assets: root.path().join("assets"),
            },
            usb_devices: root.path().join("usb"),
            timestamp: Some(1.0),
            telemetry: diagnostics::Telemetry {
                root: root.path().to_owned(),
                boot_id: root.path().join("boot_id"),
                now: Some(1.0),
            },
            repository: None,
        };
        let params = Backend::native(params, root.path().join("state"));
        Fixture {
            _root: root,
            files,
            params,
        }
    }

    fn delivery_error(files: &ModelFiles, sha: Option<&str>, boot: Option<&str>) {
        let mut status = serde_json::json!({
            "schema_version": 1, "state": "error", "started_at": 5.0, "updated_at": 5.0,
            "detail": "No such file or directory (os error 2); missing native companion",
            "error_code": "install", "retry_count": 1, "retry_in_seconds": 0,
        });
        if let Some(sha) = sha {
            status["sha256"] = sha.into();
            status["model_id"] = format!("model-{}", &sha[..4]).into();
        }
        if let Some(boot) = boot {
            status["boot_id"] = boot.into();
        }
        fs::write(files.paths.cache.join("status.json"), status.to_string()).unwrap();
    }

    fn get(value: &Value, key: &str) -> Value {
        value.get(key).clone()
    }

    #[test]
    fn stale_only_when_boot_or_model_is_known_to_differ() {
        let status = |sha: Option<&str>, boot: Option<&str>| {
            let mut value = serde_json::json!({"state": "error"});
            if let Some(sha) = sha {
                value["sha256"] = sha.into();
            }
            if let Some(boot) = boot {
                value["boot_id"] = boot.into();
            }
            Value::parse(&value.to_string()).unwrap()
        };
        let current = [ACTIVE.to_owned()];
        // Another boot, both ids known.
        assert!(stale_delivery_error(
            &status(Some(ACTIVE), Some("old")),
            Some("now"),
            &current
        ));
        // Same boot (whitespace ignored) and same model: a real error.
        assert!(!stale_delivery_error(
            &status(Some(ACTIVE), Some("now")),
            Some(" now\n"),
            &current
        ));
        // Unknown boot on either side never proves a boot change.
        assert!(!stale_delivery_error(
            &status(Some(ACTIVE), None),
            Some("now"),
            &current
        ));
        assert!(!stale_delivery_error(
            &status(Some(ACTIVE), Some("old")),
            None,
            &current
        ));
        assert!(!stale_delivery_error(
            &status(Some(ACTIVE), Some(" ")),
            Some("now"),
            &current
        ));
        // Legacy file: no boot, no model.
        assert!(!stale_delivery_error(
            &status(None, None),
            Some("now"),
            &current
        ));
        // A model this boot is not working on.
        assert!(stale_delivery_error(
            &status(Some(OTHER), Some("now")),
            Some("now"),
            &current
        ));
        // ... unless nothing is known about this boot's models.
        assert!(!stale_delivery_error(
            &status(Some(OTHER), None),
            Some("now"),
            &[]
        ));
        // The error's model is this boot's selection while only the next-boot
        // preference changed: still current.
        let both = [ACTIVE.to_owned(), OTHER.to_owned()];
        assert!(!stale_delivery_error(
            &status(Some(OTHER), Some("now")),
            Some("now"),
            &both
        ));
    }

    #[test]
    fn this_boots_delivery_error_is_shown() {
        let f = fixture(true);
        delivery_error(&f.files, Some(ACTIVE), Some("boot-now"));
        let value = f.files.status(&f.params).unwrap();
        assert!(get(&value, "state").text_eq("error"));
        assert!(get(&value, "error_code").text_eq("install"));
        assert_eq!(get(&value, "stale_delivery_error"), Value::Bool(false));
        // A legacy error without boot or model is kept as well.
        delivery_error(&f.files, None, None);
        let value = f.files.status(&f.params).unwrap();
        assert!(get(&value, "state").text_eq("error"));
    }

    #[test]
    fn a_previous_boots_delivery_error_is_not_shown_as_current() {
        let f = fixture(true);
        delivery_error(&f.files, Some(ACTIVE), Some("boot-before"));
        let value = f.files.status(&f.params).unwrap();
        // No worker running: not proven to work, so checking, never compiled.
        assert!(get(&value, "state").text_eq("checking"), "{value:?}");
        assert_eq!(get(&value, "compiled"), Value::Bool(false));
        assert_eq!(get(&value, "error_code"), Value::Null);
        assert_eq!(get(&value, "stale_delivery_error"), Value::Bool(true));
        assert!(get(&value, "stale_delivery_detail").truth());
        assert!(get(&value, "sha256").text_eq(ACTIVE));

        // Another model's error, this boot.
        delivery_error(&f.files, Some(OTHER), Some("boot-now"));
        let value = f.files.status(&f.params).unwrap();
        assert!(get(&value, "state").text_eq("checking"));
        assert_eq!(get(&value, "stale_delivery_error"), Value::Bool(true));
    }

    #[test]
    fn a_stale_error_with_a_running_worker_shows_the_model() {
        let f = fixture(true);
        delivery_error(&f.files, Some(ACTIVE), Some("boot-before"));
        f.params
            .native_params()
            .unwrap()
            .put_bool("UsbGpuActive", true)
            .unwrap();
        let value = f.files.status(&f.params).unwrap();
        assert!(get(&value, "state").text_eq("ready"), "{value:?}");
    }

    #[test]
    fn startup_failure_still_wins_over_a_stale_delivery_error() {
        let f = fixture(true);
        delivery_error(&f.files, Some(ACTIVE), Some("boot-before"));
        f.params
            .native_params()
            .unwrap()
            .put_bool("UsbGpuStartupFailed", true)
            .unwrap();
        let value = f.files.status(&f.params).unwrap();
        assert!(get(&value, "state").text_eq("error"));
        assert!(get(&value, "error_code").text_eq("runtime"));
    }

    #[test]
    fn diagnostics_reports_a_delivery_error_by_its_own_model() {
        let f = fixture(true);
        let (code, _) = f.files.diagnostics().unwrap();
        assert_eq!(code, StatusCode::NOT_FOUND);

        delivery_error(&f.files, Some(OTHER), Some("boot-now"));
        let (code, value) = f.files.diagnostics().unwrap();
        assert_eq!(code, StatusCode::OK);
        assert!(get(&value, "report_source").text_eq("delivery"));
        assert!(
            get(&value, "sha256").text_eq(OTHER),
            "never the active model"
        );
        assert_eq!(get(&value, "delivery_from_current_boot"), Value::Bool(true));
        assert_eq!(get(&value, "failure_from_current_boot"), Value::Null);
        assert!(value.get("delivery_status").get("detail").truth());

        // No boot id or model recorded: unknown, not guessed.
        delivery_error(&f.files, None, None);
        let (_, value) = f.files.diagnostics().unwrap();
        assert_eq!(get(&value, "sha256"), Value::Null);
        assert_eq!(get(&value, "delivery_from_current_boot"), Value::Null);
    }

    #[test]
    fn diagnostics_without_an_active_model_returns_the_delivery_error() {
        let f = fixture(false);
        delivery_error(&f.files, Some(OTHER), Some("boot-before"));
        let (code, value) = f.files.diagnostics().unwrap();
        assert_eq!(code, StatusCode::OK);
        assert_eq!(
            get(&value, "delivery_from_current_boot"),
            Value::Bool(false)
        );
    }

    #[test]
    fn diagnostics_keeps_a_runtime_failure_and_names_a_delivery_error_beside_it() {
        let f = fixture(true);
        let root = f.files.paths.cache.join("precompiled").join(ACTIVE);
        fs::create_dir_all(&root).unwrap();
        fs::write(
            root.join("last_failure.json"),
            r#"{"error":"worker died","pickle_sha256":"p","boot_id":"boot-now"}"#,
        )
        .unwrap();
        fs::write(root.join("installed.json"), r#"{"pickle":{"sha256":"p"}}"#).unwrap();
        let (code, value) = f.files.diagnostics().unwrap();
        assert_eq!(code, StatusCode::OK);
        assert!(get(&value, "sha256").text_eq(ACTIVE));
        assert_eq!(get(&value, "failure_from_current_boot"), Value::Bool(true));
        assert!(
            !value.has("report_source"),
            "runtime-only response unchanged"
        );

        delivery_error(&f.files, Some(OTHER), Some("boot-before"));
        let (_, value) = f.files.diagnostics().unwrap();
        assert!(get(&value, "sha256").text_eq(ACTIVE));
        assert!(get(&value, "report_source").text_eq("runtime+delivery"));
        assert!(get(&value, "delivery_sha256").text_eq(OTHER));
        assert_eq!(
            get(&value, "delivery_from_current_boot"),
            Value::Bool(false)
        );
    }

    #[test]
    fn the_start_percent_is_reported_only_while_fresh_and_not_active() {
        let f = fixture(true);
        let at = |report: serde_json::Value| {
            fs::write(
                f.files.telemetry.root.join("carrot-egpu-recovery.json"),
                report.to_string(),
            )
            .unwrap();
            let status = f.files.status(&f.params).unwrap();
            (
                status.get("state").clone(),
                status.get("egpu_progress").clone(),
            )
        };
        let report = |state: &str, updated: f64, progress: serde_json::Value| serde_json::json!({"state": state, "updated": updated, "progress": progress});
        let (state, percent) = at(report("recovering", 0.5, 64.into()));
        assert!(state.text_eq("recovering"));
        assert_eq!(percent, Value::integer(64));
        assert_eq!(
            at(report("waiting", 0.5, serde_json::Value::Null)).1,
            Value::Null
        );
        // Older drivingd, and a report left by one that stopped.
        assert_eq!(
            at(serde_json::json!({"state": "recovering", "updated": 0.5})).1,
            Value::Null
        );
        assert_eq!(at(report("recovering", -9.0, 64.into())).1, Value::Null);
        f.params
            .native_params()
            .unwrap()
            .put_bool("UsbGpuActive", true)
            .unwrap();
        assert_eq!(at(report("recovering", 0.5, 64.into())).1, Value::Null);
    }

    #[test]
    fn a_percent_outside_the_range_or_an_oversized_report_never_reaches_the_api() {
        let f = fixture(true);
        let at = |text: String| {
            fs::write(
                f.files.telemetry.root.join("carrot-egpu-recovery.json"),
                text,
            )
            .unwrap();
            let status = f.files.status(&f.params).unwrap();
            let nested = status.get("recovery");
            (
                status.get("egpu_progress").clone(),
                nested
                    .has("progress")
                    .then(|| nested.get("progress").clone()),
            )
        };
        let report = |progress: &str| {
            format!(r#"{{"state":"recovering","updated":0.5,"progress":{progress}}}"#)
        };
        for percent in [0, 100] {
            let value = Value::integer(percent);
            assert_eq!(
                at(report(&percent.to_string())),
                (value.clone(), Some(value))
            );
        }
        for odd in ["-1", "101", "99999999999999999999", "6.5", "true", "\"64\""] {
            assert_eq!(at(report(odd)), (Value::Null, Some(Value::Null)), "{odd}");
        }
        assert_eq!(at(format!("{:<8193}", report("64"))), (Value::Null, None));
    }
}
