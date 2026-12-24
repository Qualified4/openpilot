//! Original params.py preview and validated restore paths, excluding backup codecs.
mod kind;
use crate::{
    param_changes::{text, Change, History},
    params::Backend,
    settings::Catalog,
    Error, Value,
};
use kind::Kind;
use num_traits::ToPrimitive;

pub fn read_setting_value(backend: &Backend, name: &str, default: &Value) -> Value {
    let value = backend.get(name, default);
    if name != "CruiseGapLevels" || !backend.has_params() {
        return value;
    }
    let maximum = backend.maximum_gap_levels();
    let requested = value
        .int()
        .ok()
        .and_then(|number| number.to_i64())
        .unwrap_or(0);
    Value::integer(if requested > 0 {
        requested.max(2).min(maximum)
    } else {
        maximum
    })
}

pub fn selected_keys(selected: &Value) -> Result<&[Value], Error> {
    let selected = match selected {
        Value::Null => &[][..],
        Value::Array(items) => items.as_slice(),
        _ => {
            return Err(Error::Source(format!(
                "'{}' object is not iterable",
                selected.type_name()
            )));
        }
    };
    if let Some(value) = selected
        .iter()
        .find(|value| matches!(value, Value::Array(_) | Value::Object(_)))
    {
        return Err(Error::Source(format!(
            "unhashable type: '{}'",
            value.type_name()
        )));
    }
    Ok(selected)
}

// A legacy backup can contain six nonzero values even when none were in use.
// Check the full payload before filtering by the user's selected keys.
pub(crate) fn dormant_torque(values: &Value) -> Result<bool, Error> {
    Ok(values.has("LateralTorqueCustom")
        && !crate::param_coercion::bool_value(values.get("LateralTorqueCustom"))?
        && !crate::param_coercion::bool_value(values.get(openpilot_params::TORQUE_INDIVIDUAL))?)
}

#[test]
fn torque_backup_distinguishes_legacy_off_from_individual_settings() {
    for (json, dormant) in [
        (r#"{"LateralTorqueCustom":"0","LateralTorqueKf":100}"#, true),
        (r#"{"LateralTorqueCustom":1,"LateralTorqueKf":85}"#, false),
        (
            r#"{"LateralTorqueCustom":0,"LateralTorqueIndividual":"True","LateralTorqueKf":85}"#,
            false,
        ),
        (r#"{"LateralTorqueKf":85}"#, false),
    ] {
        assert_eq!(
            dormant_torque(&Value::parse(json).unwrap()).unwrap(),
            dormant
        );
    }
}

/// The value was valid but did not reach the device's storage.
pub(crate) fn not_saved(error: &Error) -> bool {
    matches!(
        error,
        Error::Io(_) | Error::Params(openpilot_params::Error::Io(_))
    )
}

/// The cause alone: the raw message goes on with a temporary file's path.
pub(crate) fn save_failure_detail(message: &str) -> &str {
    message.split(" at path ").next().unwrap_or(message)
}

/// A restore that stored nothing it was asked to is a failure, not an empty success.
pub(crate) fn fail_when_nothing_was_saved(response: &mut Value) -> Result<(), Error> {
    let result = response.get("result");
    if result.get("ok_cnt").truth() || !result.get("fail_cnt").truth() {
        return Ok(());
    }
    let detail = match result.get("fails") {
        Value::Array(fails) => fails.first().map(|entry| entry.get("err").string()),
        _ => None,
    }
    .transpose()?
    .unwrap_or_default();
    for (key, value) in [
        ("ok", Value::Bool(false)),
        ("error", Value::text("no setting was saved")),
        ("error_code", Value::text("PARAM_NOT_SAVED")),
        ("error_detail", Value::text(save_failure_detail(&detail))),
    ] {
        crate::json_fields::set(response, key, value)?;
    }
    Ok(())
}

pub struct Restore<'a> {
    backend: &'a mut Backend,
    catalog: &'a Catalog,
    history: &'a History,
}
enum Status {
    Changed,
    Same,
    Skipped,
    Invalid,
}
impl Status {
    const fn name(&self) -> &'static str {
        match self {
            Self::Changed => "changed",
            Self::Same => "same",
            Self::Skipped => "skipped",
            Self::Invalid => "invalid",
        }
    }
    const fn index(&self) -> usize {
        match self {
            Self::Changed => 0,
            Self::Same => 1,
            Self::Skipped => 2,
            Self::Invalid => 3,
        }
    }
}

impl<'a> Restore<'a> {
    pub fn new(backend: &'a mut Backend, catalog: &'a Catalog, history: &'a History) -> Self {
        Self {
            backend,
            catalog,
            history,
        }
    }
    pub fn preview(&self, values: &Value, selected: &Value) -> Result<Value, Error> {
        self.preview_source(values, selected, &Value::text("restore"))
    }
    pub(crate) fn preview_source(
        &self,
        values: &Value,
        selected: &Value,
        source: &Value,
    ) -> Result<Value, Error> {
        if !self.backend.has_params() {
            return Err(Error::Source("Params/ParamKeyType not available".into()));
        }
        let selected = selected_keys(selected)?;
        let dormant = source.text_eq("restore") && dormant_torque(values)?;
        let mut fields = crate::json_fields::fields(values)?
            .iter()
            .collect::<Vec<_>>();
        fields.sort_by(|left, right| left.0.cmp(&right.0));
        let mut counts = [0usize; 4];
        let mut selected_count = 0;
        let mut entries = Vec::new();
        for (key, raw) in fields {
            let key_value = Value::Text(key.clone());
            let name = key_value.string().ok();
            let definition =
                crate::json_fields::field(crate::json_fields::fields(&self.catalog.by_name)?, key)
                    .unwrap_or(&Value::Null);
            let kind = match &name {
                Some(name) => Kind::resolve(name, definition),
                None => Kind::inferred(definition),
            };
            let mut status = Status::Changed;
            let mut reason = String::new();
            let mut can_apply = true;
            let mut value = raw.clone();
            let current = match &name {
                Some(name) => read_setting_value(self.backend, name, &Value::integer(0)),
                None => Value::integer(0),
            };
            let protected = name.as_deref().is_some_and(crate::params::internal_session);
            let excluded = !source.text_eq("reset_defaults")
                && name.as_deref().is_some_and(|name| {
                    crate::params::backup_excluded(name)
                        || (dormant && openpilot_params::TORQUE_SETTINGS.contains(&name))
                });
            if name.as_deref() == Some(openpilot_params::TORQUE_INDIVIDUAL) {
                status = Status::Skipped;
                reason = "backup format marker".into();
                can_apply = false;
            } else if protected {
                status = Status::Invalid;
                reason = "controlled internally".into();
                can_apply = false;
            } else if excluded {
                status = Status::Skipped;
                reason = "excluded from backup restore".into();
                can_apply = false;
            } else {
                match kind {
                    Kind::Unknown => {
                        status = Status::Invalid;
                        reason = "unknown parameter".into();
                        can_apply = false;
                    }
                    Kind::Json | Kind::Bytes => {
                        status = Status::Skipped;
                        reason = "unsupported type".into();
                        can_apply = false;
                    }
                    Kind::Bool | Kind::Int | Kind::Float | Kind::String | Kind::Time => {
                        match kind.normalize(raw) {
                            Ok(normalized) => {
                                value = normalized;
                                if kind.equal(&current, &value)? {
                                    status = Status::Same;
                                    can_apply = false;
                                } else if let Some(message) = name
                                    .as_deref()
                                    .map(|name| self.backend.ccnc_setting_rejection(name, &value))
                                    .transpose()?
                                    .flatten()
                                {
                                    status = Status::Invalid;
                                    reason = message.into();
                                    can_apply = false;
                                }
                            }
                            Err(error) => {
                                status = Status::Invalid;
                                reason = error.to_string();
                                can_apply = false;
                            }
                        }
                    }
                }
            }
            let apply = can_apply
                && (selected.is_empty()
                    || selected
                        .iter()
                        .any(|candidate| text::equal(candidate, &key_value)));
            if apply {
                selected_count += 1;
            }
            counts[status.index()] += 1;
            entries.push(Value::object([
                ("key", key_value),
                (
                    "type",
                    Value::text(if protected || excluded {
                        "unknown"
                    } else {
                        kind.name()
                    }),
                ),
                ("current", current),
                ("value", value),
                ("status", Value::text(status.name())),
                ("reason", Value::text(&reason)),
                ("apply", Value::Bool(apply)),
            ]));
        }
        Ok(Value::object([
            ("count", Value::integer(entries.len())),
            (
                "summary",
                Value::object([
                    ("changed", Value::integer(counts[0])),
                    ("same", Value::integer(counts[1])),
                    ("skipped", Value::integer(counts[2])),
                    ("invalid", Value::integer(counts[3])),
                    ("selected", Value::integer(selected_count)),
                ]),
            ),
            ("entries", Value::Array(entries)),
        ]))
    }
    pub fn apply(
        &mut self,
        values: &Value,
        selected: &Value,
        source: &Value,
    ) -> Result<Value, Error> {
        let preview = self.preview_source(values, selected, source)?;
        let Value::Array(entries) = preview.get("entries") else {
            return Err(Error::Source("expected restore preview entries".into()));
        };
        let mut apply = Vec::new();
        for entry in entries.iter().filter(|entry| entry.get("apply").truth()) {
            let Value::Text(key) = entry.get("key") else {
                return Err(Error::Source("expected restore key".into()));
            };
            apply.push((key.clone(), entry.get("value").clone()));
        }
        let result = self.write_values(&Value::Object(apply), source, false)?;
        Ok(Value::object([("preview", preview), ("result", result)]))
    }
    pub fn restore_values(&mut self, values: &Value, source: &Value) -> Result<Value, Error> {
        if !self.backend.has_params() {
            return Err(Error::Source("Params/ParamKeyType not available".into()));
        }
        self.write_values(values, source, dormant_torque(values)?)
    }
    fn write_values(
        &mut self,
        values: &Value,
        source: &Value,
        dormant: bool,
    ) -> Result<Value, Error> {
        let mut ok_count = 0usize;
        let mut failures = Vec::new();
        for (key, value) in crate::json_fields::fields(values)? {
            let key_value = Value::Text(key.clone());
            let name = key_value.string()?;
            if (dormant && openpilot_params::TORQUE_SETTINGS.contains(&name.as_str()))
                || crate::params::internal_session(&name)
                || (!source.text_eq("reset_defaults") && crate::params::backup_excluded(&name))
            {
                continue;
            }
            let definition = self.catalog.by_name.get(&name);
            match Kind::resolve(&name, definition) {
                Kind::Unknown | Kind::Json | Kind::Bytes => continue,
                Kind::Bool | Kind::Int | Kind::Float | Kind::String | Kind::Time => {}
            }
            let previous = self.backend.get(&name, &Value::Null);
            let definition = definition.truth().then_some(definition);
            match self.backend.put(&name, value, definition) {
                Ok(()) => {
                    ok_count += 1;
                    let after = self.backend.get(&name, &Value::Null);
                    if !text::equal(&previous, &after) {
                        self.history.append(Change {
                            name: &key_value,
                            previous: &previous,
                            next: &after,
                            source,
                            engaged: false,
                        });
                    }
                }
                Err(error) => failures.push(Value::object([
                    ("key", key_value),
                    ("err", Value::text(&error.to_string())),
                ])),
            }
        }
        let failure_count = failures.len();
        Ok(Value::object([
            ("ok_cnt", Value::integer(ok_count)),
            ("fail_cnt", Value::integer(failure_count)),
            ("fails", Value::Array(failures)),
        ]))
    }
}
