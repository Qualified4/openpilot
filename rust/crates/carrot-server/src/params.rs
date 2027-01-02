use crate::param_coercion::{bool_value, python_float, rounded};
pub use crate::param_coercion::{coerce_inferred, infer_type};
use crate::{native, Error, Value};
use ccnc_map::activation::{cluster_support_from_bytes, ClusterSupport};
use num_traits::ToPrimitive;
use openpilot_params::ccnc_display::{LEGACY, OPTION, PENDING, TRAFFIC};
use openpilot_params::{metadata, Params};
use std::{collections::HashMap, fs, io::Write, path::PathBuf};
#[path = "param_read.rs"]
mod read;
pub use read::BackupSchema;

pub(crate) fn ccnc_internal_setting(name: &str) -> bool {
    matches!(
        name,
        PENDING
            | "CcncPosDisplayMode"
            | "CcncMapProcess"
            | "CcncVisionProcess"
            | "CcncStripNetRust"
    ) || LEGACY.iter().any(|(key, _)| *key == name)
}

pub fn internal_session(name: &str) -> bool {
    matches!(
        name,
        "DriverMonitoringSessionDisabled"
            | "TailscaleEnabled"
            | openpilot_params::TORQUE_INDIVIDUAL
    ) || ccnc_internal_setting(name)
}

pub fn backup_excluded(name: &str) -> bool {
    // Include the read-only format marker so a backup can be distinguished
    // from one made with the old master switch disabled.
    (internal_session(name) && name != openpilot_params::TORQUE_INDIVIDUAL)
        || matches!(
            name,
            "DriverMonitoringEnabled"
                | "RouteCount"
                | "LastUpdateRouteCount"
                | "UptimeOnroad"
                | "UptimeOffroad"
                | "LastUpdateUptimeOnroad"
        )
}

pub fn filter_backup(values: &Value) -> Result<Value, Error> {
    let Value::Object(fields) = values else {
        return Err(Error::Source("bad json format (must be object)".into()));
    };
    Ok(Value::Object(
        fields
            .iter()
            .filter(|(key, _)| {
                !Value::Text(key.clone())
                    .string()
                    .is_ok_and(|name| backup_excluded(&name))
            })
            .cloned()
            .collect(),
    ))
}

pub struct Backend {
    native: Option<Params>,
    memory: HashMap<String, String>,
    state: PathBuf,
}

fn default_value(default: &Value) -> Value {
    if matches!(default, Value::Null) {
        Value::text("")
    } else {
        default.clone()
    }
}

impl Backend {
    pub fn native(params: Params, state: PathBuf) -> Self {
        Self {
            native: Some(params),
            memory: HashMap::new(),
            state,
        }
    }

    pub fn memory(state: PathBuf) -> Self {
        Self {
            native: None,
            memory: HashMap::new(),
            state,
        }
    }

    pub fn has_params(&self) -> bool {
        self.native.is_some()
    }

    pub fn native_params(&self) -> Option<&Params> {
        self.native.as_ref()
    }

    pub fn remove(&mut self, name: &str) -> Result<(), Error> {
        let Some(params) = &self.native else {
            self.memory.remove(name);
            return Ok(());
        };
        if metadata(name).is_none() {
            return Err(crate::param_native::unknown(name));
        }
        match params.remove(name) {
            Ok(()) => Ok(()),
            Err(openpilot_params::Error::Io(error))
                if error.kind() == std::io::ErrorKind::NotFound =>
            {
                Ok(())
            }
            Err(error) => Err(error.into()),
        }
    }

    fn custom_value(&self, name: &str) -> Option<Value> {
        if name != "GitPullTime" {
            return None;
        }
        let source = fs::read_to_string(self.state.join("git.json")).ok()?;
        let data = Value::parse(&source).ok()?;
        let value = data.get("git_pull_time");
        if matches!(value, Value::Null) {
            return None;
        }
        Some(Value::text(value.string().ok()?.trim()))
    }

    fn raw_unknown(params: &Params, name: &str) -> Result<PathBuf, Error> {
        if name.is_empty()
            || !name.is_ascii()
            || !name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
        {
            return Err(Error::Source(format!("invalid param name: {name}")));
        }
        Ok(params.directory().join(name))
    }

    pub fn read_raw_uncached(&self, name: &str) -> Result<Option<Vec<u8>>, Error> {
        let Some(params) = &self.native else {
            return Ok(self.memory.get(name).map(|value| value.as_bytes().to_vec()));
        };
        if name.is_empty()
            || !name.is_ascii()
            || !name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
        {
            return Err(Error::Source(format!("invalid param name: {name}")));
        }
        use rustix::{
            fs::{openat, Mode, OFlags, CWD},
            io::Errno,
        };
        use std::io::Read;
        let dir_fd = openat(
            CWD,
            params.directory(),
            OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
            Mode::empty(),
        )
        .map_err(|err| Error::Io(std::io::Error::from_raw_os_error(err.raw_os_error())))?;
        let file_fd = match openat(
            &dir_fd,
            name,
            OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
            Mode::empty(),
        ) {
            Ok(fd) => fd,
            Err(Errno::NOENT) => return Ok(None),
            Err(err) => {
                return Err(Error::Io(std::io::Error::from_raw_os_error(
                    err.raw_os_error(),
                )));
            }
        };
        let mut file = fs::File::from(file_fd);
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes)?;
        Ok(Some(bytes))
    }

    pub fn get(&self, name: &str, default: &Value) -> Value {
        if let Some(value) = self.custom_value(name) {
            return value;
        }
        let Some(params) = &self.native else {
            return self
                .memory
                .get(name)
                .map_or_else(|| default.clone(), |value| Value::text(value));
        };
        if let Some(info) = metadata(name) {
            let bytes = params.get(name).ok().flatten().unwrap_or_default();
            if info.kind == 1 {
                return Value::Bool(bytes == b"1");
            }
            if info.kind == 2 {
                match openpilot_beepd::integer(&bytes) {
                    Ok(value) => return Value::integer(value),
                    Err(error) => crate::param_native::fatal(name, &error),
                }
            }
            if info.kind == 3 {
                match openpilot_calibrationd::parameters::parse_float(&bytes) {
                    Ok(value) => return Value::Float(value),
                    Err(error) => crate::param_native::fatal(name, &error),
                }
            }
            if bytes.is_empty() {
                return default_value(default);
            }
            if info.kind == 6 {
                return Value::text(&String::from_utf8_lossy(&bytes));
            }
            let Ok(text) = String::from_utf8(bytes) else {
                return default_value(default);
            };
            if info.kind == 4 {
                return crate::param_time::read(&text).unwrap_or_else(|| default_value(default));
            }
            let value = match info.kind {
                2 => Value::text(&text).int().map(Value::Integer),
                3 => Value::text(&text).float().map(Value::Float),
                5 => Value::parse(&text),
                _ => return Value::text(&text),
            };
            return value
                .and_then(|value| {
                    if matches!(value, Value::Null) {
                        Ok(default_value(default))
                    } else {
                        value.py_string()
                    }
                })
                .unwrap_or_else(|_| default_value(default));
        }
        let value = Self::raw_unknown(params, name).and_then(|path| Ok(fs::read(path)?));
        let Ok(bytes) = value else {
            return default_value(default);
        };
        let text = String::from_utf8_lossy(&bytes).into_owned();
        let raw = Value::text(&text);
        match default {
            Value::Bool(_) => bool_value(&raw).map(Value::Bool),
            Value::Integer(_) => rounded(&raw).map(Value::Integer),
            Value::Float(_) => raw.float().map(Value::Float).map_err(Error::from),
            Value::Array(_) | Value::Object(_) => Value::parse(&text).map_err(Error::from),
            Value::Null | Value::Text(_) => return raw,
        }
        .unwrap_or_else(|_| default_value(default))
    }

    pub fn maximum_gap_levels(&self) -> i64 {
        if self.native.is_none() {
            return 4;
        }
        self.get("LongitudinalPersonalityMax", &Value::integer(0))
            .int()
            .ok()
            .and_then(|v| v.to_i64())
            .filter(|value| matches!(value, 3 | 4))
            .unwrap_or(3)
    }

    /// carrot `is_ray_pedal_control` on CarParamsPersistent.
    pub fn ray_pedal_control(&self) -> bool {
        let Some(params) = &self.native else {
            return false;
        };
        let Ok(Some(bytes)) = params.get("CarParamsPersistent") else {
            return false;
        };
        (|| {
            let reader = capnp::serialize::read_message(
                &mut std::io::Cursor::new(bytes),
                Default::default(),
            )
            .ok()?;
            let cp = reader
                .get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()
                .ok()?;
            const REQUIRED: u32 = (1 << 31) | (1 << 29); // CC_ONLY_CAR | PEDAL_INTERCEPTOR
            Some(
                cp.get_brand().ok()?.to_str().ok()? == "hyundai"
                    && cp.get_openpilot_longitudinal_control()
                    && cp.get_car_fingerprint().ok()?.to_str().ok()? == "KIA_RAY_EV"
                    && cp.get_flags() & REQUIRED == REQUIRED,
            )
        })()
        .unwrap_or(false)
    }

    pub fn vehicle_brand(&self) -> String {
        let Some(params) = &self.native else {
            return String::new();
        };
        if let Ok(Some(bytes)) = params.get("CarParamsPersistent") {
            let brand = (|| {
                let reader = capnp::serialize::read_message(
                    &mut std::io::Cursor::new(bytes),
                    Default::default(),
                )
                .ok()?;
                let car = reader
                    .get_root::<openpilot_cereal::car_capnp::car_params::Reader<'_>>()
                    .ok()?;
                Some(car.get_brand().ok()?.to_str().ok()?.trim().to_lowercase())
            })();
            if let Some(brand) = brand.filter(|brand| !brand.is_empty()) {
                return brand;
            }
        }
        let car = self
            .get("CarName", &Value::text(""))
            .string()
            .unwrap_or_default()
            .trim()
            .to_uppercase();
        if ["HYUNDAI", "KIA", "GENESIS"]
            .iter()
            .any(|brand| car.starts_with(brand))
        {
            "hyundai".into()
        } else {
            String::new()
        }
    }

    pub(crate) fn ccnc_support(&self) -> ClusterSupport {
        let Some(params) = &self.native else {
            return ClusterSupport::default();
        };
        for key in ["CarParams", "CarParamsPersistent"] {
            match params.get(key) {
                Ok(Some(bytes)) if !bytes.is_empty() => {
                    return cluster_support_from_bytes(&bytes).unwrap_or_default();
                }
                Err(_) => return ClusterSupport::default(),
                _ => {}
            }
        }
        ClusterSupport::default()
    }

    pub(crate) fn ccnc_setting_rejection(
        &self,
        name: &str,
        value: &Value,
    ) -> Result<Option<&'static str>, Error> {
        Ok(match name {
            OPTION if bool_value(value)? && !self.ccnc_support().hda1 => {
                Some("CCNC extended display requires a confirmed HDA1 vehicle")
            }
            TRAFFIC if bool_value(value)? && !self.ccnc_support().camera_scc => {
                Some("CCNC stop/go background requires a CAN-FD camera SCC vehicle")
            }
            _ => None,
        })
    }

    /// Whether `raw` reached the file. A rename can land although the directory
    /// sync after it fails, and another process may replace the value right after
    /// it lands (`Ok(false)`); neither is a failed save.
    fn confirm_stored(
        &self,
        name: &str,
        raw: &[u8],
        written: Result<(), openpilot_params::Error>,
    ) -> Result<bool, Error> {
        match (written, self.read_raw_uncached(name)) {
            (Ok(()), Ok(Some(stored))) => Ok(stored == raw),
            (Ok(()), Ok(None)) => Err(std::io::Error::other("the value was not stored").into()),
            (Ok(()), Err(error)) => Err(error),
            (Err(_), Ok(Some(stored))) if stored == raw => Ok(true),
            (Err(error), _) => Err(error.into()),
        }
    }

    pub fn put(&mut self, name: &str, value: &Value, setting: Option<&Value>) -> Result<(), Error> {
        self.store(name, value, setting).map(|_| ())
    }

    /// Saves and reads back. `false` means another process already replaced the
    /// saved value, so the caller has to read what the device holds now.
    pub fn store(
        &mut self,
        name: &str,
        value: &Value,
        setting: Option<&Value>,
    ) -> Result<bool, Error> {
        if internal_session(name) {
            return Err(Error::Source(format!("{name} is controlled internally")));
        }
        if let Some(message) = self.ccnc_setting_rejection(name, value)? {
            return Err(Error::Source(message.into()));
        }
        let Some(params) = &self.native else {
            self.memory.insert(name.into(), value.string()?);
            return Ok(true);
        };
        let kind = metadata(name).map(|info| info.kind);
        let inferred = setting.map(infer_type).unwrap_or("string");
        let raw = match kind {
            Some(1) => if bool_value(value)? { "1" } else { "0" }.into(),
            Some(2) => {
                let number = rounded(value)?.to_i64().ok_or_else(|| {
                    Error::Source("Python int too large to convert to C long".into())
                })?;
                let number = i32::try_from(number)
                    .map_err(|_| Error::Source("value too large to convert to int".into()))?;
                number.to_string()
            }
            Some(3) => native::float_text(python_float(value)? as f32)?,
            Some(4) => {
                return Err(crate::param_native::mismatch(
                    name,
                    ("TIME", 4),
                    &value.py_string()?,
                ))
            }
            Some(5) => {
                let value = if matches!(value, Value::Text(_)) {
                    Value::parse(&value.string()?)?
                } else {
                    value.clone()
                };
                if !matches!(value, Value::Array(_) | Value::Object(_)) {
                    return Err(crate::param_native::mismatch(name, ("JSON", 5), &value));
                }
                value.encode()?
            }
            Some(6) => {
                return Err(crate::param_native::mismatch(
                    name,
                    ("BYTES", 6),
                    &value.py_string()?,
                ))
            }
            Some(_) => value.string()?,
            None => match inferred {
                "bool" => if bool_value(value)? { "1" } else { "0" }.into(),
                "int" => rounded(value)?.to_string(),
                "float" => Value::Float(python_float(value)?).string()?,
                _ => value.string()?,
            },
        };
        if kind.is_some() {
            let kept =
                self.confirm_stored(name, raw.as_bytes(), params.put(name, raw.as_bytes()))?;
            if name == "DriverMonitoringEnabled"
                && !bool_value(value)?
                && params.get("IsOnroad").ok().flatten().as_deref() != Some(b"1")
            {
                self.remove("Offroad_DriverMonitoringUncertain")?;
            }
            return Ok(kept);
        }
        if setting.is_none() {
            return Err(crate::param_native::unknown(name));
        }
        let destination = Self::raw_unknown(params, name)?;
        let parent = params
            .directory()
            .parent()
            .ok_or_else(|| Error::Source("invalid Params directory".into()))?;
        let mut temporary = tempfile::Builder::new()
            .prefix(".tmp_value_")
            .tempfile_in(parent)?;
        temporary.write_all(raw.as_bytes())?;
        temporary.as_file().sync_all()?;
        temporary
            .persist(destination)
            .map_err(|error| Error::Io(error.error))?;
        if let Ok(directory) = fs::File::open(params.directory()) {
            let _ = directory.sync_all();
        }
        self.confirm_stored(name, raw.as_bytes(), Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_counters_stay_local_across_backup_and_legacy_restore() {
        use crate::{
            param_changes::{History, Paths},
            param_restore::Restore,
            settings::Catalog,
        };

        let root = tempfile::tempdir().unwrap();
        let params = Params::for_runtime_at(&root.path().join("params")).unwrap();
        let mut backend = Backend::native(params.clone(), root.path().into());
        let history = History::new(Paths {
            log: root.path().join("history"),
            baseline: root.path().join("baseline"),
        });
        let catalog = Catalog::from_data(
            Value::parse(include_str!(
                "../../../../openpilot/selfdrive/carrot_settings.json"
            ))
            .unwrap(),
        )
        .unwrap();
        let old = Value::parse(
            r#"{
            "RouteCount":"2", "LastUpdateRouteCount":"1", "UptimeOnroad":"5.0",
            "UptimeOffroad":"3.0", "LastUpdateUptimeOnroad":"2.0", "ShowMiciFace":"0"
        }"#,
        )
        .unwrap();
        let counters = [
            "RouteCount",
            "LastUpdateRouteCount",
            "UptimeOnroad",
            "UptimeOffroad",
            "LastUpdateUptimeOnroad",
        ];
        for name in counters {
            params.put(name, b"42").unwrap();
            assert!(!catalog.by_name.has(name));
        }
        params.put("ShowMiciFace", b"1").unwrap();
        for export in [
            backend.backup_values().unwrap(),
            filter_backup(&old).unwrap(),
        ] {
            assert!(export.has("ShowMiciFace"));
            for name in counters {
                assert!(!export.has(name), "{name}");
            }
        }
        let mut restore = Restore::new(&mut backend, &catalog, &history);
        let source = Value::text("restore");
        let applied = restore.apply(&old, &Value::Null, &source).unwrap();
        let entries = crate::json_fields::array(applied.get("preview").get("entries")).unwrap();
        for name in counters {
            let entry = entries.iter().find(|e| e.get("key").text_eq(name)).unwrap();
            assert!(entry.get("status").text_eq("skipped"));
            assert!(!entry.get("apply").truth());
            assert_eq!(params.get(name).unwrap().unwrap(), b"42");
        }
        assert_eq!(params.get("ShowMiciFace").unwrap().unwrap(), b"0");
        // The direct JSON endpoint bypasses the preview.
        restore.restore_values(&old, &source).unwrap();
        for name in counters {
            assert_eq!(params.get(name).unwrap().unwrap(), b"42");
        }
    }

    #[test]
    fn only_a_value_that_never_reached_the_file_is_an_error() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::for_runtime_at(&root.path().join("params")).unwrap();
        let backend = Backend::native(params.clone(), root.path().into());
        let lost = || Err(openpilot_params::Error::Io(std::io::Error::other("sync")));
        let check = |raw: &[u8], written| backend.confirm_stored("ShowMiciFace", raw, written);

        assert!(check(b"1", Ok(())).is_err());
        params.put("ShowMiciFace", b"1").unwrap();
        assert!(check(b"1", Ok(())).unwrap());
        // The rename landed and only the directory sync failed.
        assert!(check(b"1", lost()).unwrap());
        // A daemon replaced the saved value before it was read back.
        assert!(!check(b"2", Ok(())).unwrap());
        assert!(check(b"2", lost()).is_err());
    }
}
