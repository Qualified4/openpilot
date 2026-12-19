use crate::Error;
use openpilot_params::{KeyInfo, Params, KEYS};

pub trait Parameters {
    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error>;
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error>;
    fn remove(&self, key: &str) -> Result<(), Error>;
    fn clear(&self, flags: u32) -> Result<(), Error>;
    fn prepare_ccnc_display(&self) -> Result<(), Error> {
        Ok(())
    }
    fn put_default(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        self.put(key, value)
    }
    fn cast_failed(&self, info: &KeyInfo, value: &[u8]) -> Result<(), Error> {
        crate::diagnostics::cast_failed(
            &mut openpilot_logging::producer::Factory::for_runtime()?.logger(),
            info,
            value,
        )
    }
    fn boolean(&self, key: &str) -> Result<bool, Error> {
        Ok(self.get(key)?.as_deref() == Some(b"1"))
    }
    fn put_bool(&self, key: &str, value: bool) -> Result<(), Error> {
        self.put(key, if value { b"1" } else { b"0" })
    }
}
impl Parameters for Params {
    fn prepare_ccnc_display(&self) -> Result<(), Error> {
        self.prepare_ccnc_display_migration()?;
        Ok(())
    }

    fn put_default(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        use openpilot_params::ccnc_display::{OPTION, TRAFFIC};

        if matches!(key, OPTION | TRAFFIC) {
            self.default_ccnc_display(key, value)?;
            return Ok(());
        }
        Parameters::put(self, key, value)
    }

    fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        match Params::get(self, key) {
            Ok(value) => Ok(value.filter(|value| !value.is_empty())),
            Err(openpilot_params::Error::Io(_)) => Ok(None),
            Err(error) => Err(error.into()),
        }
    }
    fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        match Params::put(self, key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn remove(&self, key: &str) -> Result<(), Error> {
        match Params::remove(self, key) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn clear(&self, flags: u32) -> Result<(), Error> {
        match Params::clear(self, flags) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

enum DefaultState<'a> {
    Missing,
    Invalid(&'a [u8]),
    Existing,
}

/// Keep failed conversions distinct from absent values so diagnostics precede the write.
fn default_state<'a>(value: Option<&'a [u8]>, info: &KeyInfo) -> DefaultState<'a> {
    let Some(value) = value.filter(|value| !value.is_empty()) else {
        return DefaultState::Missing;
    };
    let invalid = match info.kind {
        1 | 6 => false,
        0 => std::str::from_utf8(value).is_err(),
        2 => !integer_bytes(value),
        3 => !float_bytes(value),
        5 => match std::str::from_utf8(value)
            .ok()
            .and_then(|text| openpilot_logmessaged::JsonValue::parse(text).ok())
        {
            Some(value) => {
                if matches!(value.view(), openpilot_logmessaged::JsonView::Null) {
                    return DefaultState::Missing;
                }
                false
            }
            None => true,
        },
        _ => false,
    };
    if invalid {
        DefaultState::Invalid(value)
    } else {
        DefaultState::Existing
    }
}

pub fn set_defaults(params: &impl Parameters, overwrite: bool) -> Result<(), Error> {
    for info in KEYS {
        if let Some(value) = info.default {
            let raw = if overwrite {
                None
            } else {
                params.get(info.name)?
            };
            let replace = match default_state(raw.as_deref(), info) {
                DefaultState::Missing => true,
                DefaultState::Invalid(bytes) => {
                    params.cast_failed(info, bytes)?;
                    true
                }
                DefaultState::Existing => false,
            };
            if replace {
                if overwrite {
                    params.put(info.name, value.as_bytes())?;
                    println!("SetToDefault[{}]={value}", info.name);
                } else {
                    params.put_default(info.name, value.as_bytes())?;
                }
            }
        }
    }
    Ok(())
}

/// One-time migration preserves legacy streaming, never legacy DM disablement.
/// Run before filling defaults so an absent migration marker remains observable.
pub fn configure_monitoring(params: &impl Parameters) -> Result<(), Error> {
    if params.get("DriverMonitoringMode")?.is_none() {
        if params.get("CarrotVisionEnabled")?.is_none() {
            let old = params.get("DisableDM")?.unwrap_or_default();
            let streaming = openpilot_manager_catalog::integer_value("DisableDM", &old)? == 2;
            params.put_bool("CarrotVisionEnabled", streaming)?;
        }
        params.put("DriverMonitoringMode", b"0")?;
    }
    Ok(())
}

/// Convert the retired ATC mode and the former add-on toggle before defaults.
pub fn migrate_atc(params: &impl Parameters) -> Result<(), Error> {
    const KEY: &str = "AutoTurnControlRightLaneChange";
    if params.get("AutoTurnControl")?.as_deref() == Some(b"4") {
        // Write the add-on first so interruption leaves the migration retryable.
        if params.get(KEY)?.is_none() {
            params.put(KEY, b"250")?;
        }
        params.put("AutoTurnControl", b"1")?;
    }
    if params.get(KEY)?.as_deref() == Some(b"1") {
        params.put(KEY, b"250")?;
    }
    Ok(())
}

/// carrot's `migrate_lateral_geometry_params`: retire the enable switch
/// without activating a value that was switched off. The ratio is written
/// before the switch is removed so an interruption leaves it retryable.
pub fn migrate_lateral_geometry(params: &impl Parameters) -> Result<(), Error> {
    const SWITCH: &str = "CenterToFrontRatioEnabled";
    if params.get(SWITCH)?.is_some() {
        if !params.boolean(SWITCH)? {
            params.put("CenterToFrontRatio", b"0")?;
        }
        params.remove(SWITCH)?;
    }
    Ok(())
}

/// Before defaults and process launch, disarm every dormant legacy value.
/// Manager writes may silently fail on I/O errors. Only publish the marker
/// after readback so controlsd stays automatic on interruption or failure.
/// The old switch still selects the controller on the Volt and CT6.
pub fn migrate_torque(params: &impl Parameters) -> Result<(), Error> {
    use openpilot_params::{TORQUE_INDIVIDUAL, TORQUE_SETTINGS};

    if params.boolean(TORQUE_INDIVIDUAL)? {
        return Ok(());
    }
    if !params.boolean("LateralTorqueCustom")? {
        for key in TORQUE_SETTINGS {
            params.put(key, b"0")?;
            if params.get(key)?.as_deref() != Some(b"0") {
                return Ok(());
            }
        }
    }
    params.put_bool(TORQUE_INDIVIDUAL, true)
}

pub fn write_onroad(params: &impl Parameters, started: bool) -> Result<(), Error> {
    params.put_bool("IsOnroad", started)?;
    params.put_bool("IsOffroad", !started)
}

fn integer_bytes(bytes: &[u8]) -> bool {
    let value = bytes.trim_ascii();
    let value = match value.first() {
        Some(b'+' | b'-') => &value[1..],
        _ => value,
    };
    let mut previous_digit = false;
    let mut digits = 0_usize;
    for &byte in value {
        if byte.is_ascii_digit() {
            previous_digit = true;
            digits += 1;
        } else if byte == b'_' && previous_digit {
            previous_digit = false;
        } else {
            return false;
        }
    }
    // Python's default decimal conversion limit is 4300 digits.
    previous_digit && digits <= 4300
}
fn float_bytes(bytes: &[u8]) -> bool {
    let Ok(text) = std::str::from_utf8(bytes.trim_ascii()) else {
        return false;
    };
    let bytes = text.as_bytes();
    for (index, &byte) in bytes.iter().enumerate() {
        if byte == b'_'
            && !(index > 0
                && bytes[index - 1].is_ascii_digit()
                && bytes.get(index + 1).is_some_and(u8::is_ascii_digit))
        {
            return false;
        }
    }
    text.replace('_', "").parse::<f64>().is_ok()
}

/// Repair the stored stop threshold before any runtime or settings consumer starts.
pub fn configure_stopping_speed(params: &impl Parameters) -> Result<(), Error> {
    let raw = params.get("VEgoStopping")?.unwrap_or_default();
    let stored = openpilot_calibrationd::parameters::parse_float(&raw).unwrap_or(f64::NAN);
    if let Some(value) = openpilot_control_policy::stopping::speed(stored).repair {
        params.put("VEgoStopping", value.to_string().as_bytes())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::RefCell, collections::BTreeMap};

    #[derive(Default)]
    struct Store(RefCell<BTreeMap<String, Vec<u8>>>);
    impl Store {
        fn with(entries: &[(&str, &[u8])]) -> Self {
            Self(RefCell::new(
                entries
                    .iter()
                    .map(|(key, value)| ((*key).to_owned(), value.to_vec()))
                    .collect(),
            ))
        }
        fn value(&self, key: &str) -> Option<Vec<u8>> {
            self.0.borrow().get(key).cloned()
        }
    }
    impl Parameters for Store {
        fn get(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
            Ok(self.value(key).filter(|value| !value.is_empty()))
        }
        fn put(&self, key: &str, value: &[u8]) -> Result<(), Error> {
            self.0.borrow_mut().insert(key.to_owned(), value.to_vec());
            Ok(())
        }
        fn remove(&self, key: &str) -> Result<(), Error> {
            self.0.borrow_mut().remove(key);
            Ok(())
        }
        fn clear(&self, _flags: u32) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn torque_migration_only_carries_forward_enabled_settings_once() {
        use openpilot_params::{TORQUE_INDIVIDUAL, TORQUE_SETTINGS};
        for enabled in [None, Some(false), Some(true)] {
            let root = tempfile::tempdir().unwrap();
            let params = Params::open(root.path(), "d").unwrap();
            if let Some(enabled) = enabled {
                params.put_bool("LateralTorqueCustom", enabled).unwrap();
            }
            let old: [&[u8]; 6] = [b"2500", b"100", b"100", b"10", b"100", b"20"];
            for (key, value) in TORQUE_SETTINGS.into_iter().zip(old) {
                params.put(key, value).unwrap();
            }
            migrate_torque(&params).unwrap();
            set_defaults(&params, false).unwrap();
            assert!(params.get_bool(TORQUE_INDIVIDUAL).unwrap());
            for (key, value) in TORQUE_SETTINGS.into_iter().zip(old) {
                let expected = if enabled == Some(true) { value } else { b"0" };
                assert_eq!(params.get(key).unwrap().unwrap(), expected);
            }
            params.put("LateralTorqueKf", b"85").unwrap();
            let reboot = Params::open(root.path(), "d").unwrap();
            migrate_torque(&reboot).unwrap();
            assert_eq!(reboot.get("LateralTorqueKf").unwrap().unwrap(), b"85");
        }
    }

    #[test]
    fn failed_torque_write_keeps_migration_unmarked_and_retryable() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put("LateralTorqueKf", b"100").unwrap();
        // Replacing a directory with a value fails even when run as root.
        let blocked = params.directory().join("LateralTorqueFriction");
        std::fs::create_dir(&blocked).unwrap();
        migrate_torque(&params).unwrap();
        assert!(!params
            .get_bool(openpilot_params::TORQUE_INDIVIDUAL)
            .unwrap());
        assert_eq!(params.get("LateralTorqueKf").unwrap().unwrap(), b"100");
        std::fs::remove_dir(blocked).unwrap();
        migrate_torque(&params).unwrap();
        assert!(params
            .get_bool(openpilot_params::TORQUE_INDIVIDUAL)
            .unwrap());
        assert_eq!(params.get("LateralTorqueKf").unwrap().unwrap(), b"0");
    }

    #[test]
    fn retired_geometry_switch_is_removed_and_a_disabled_ratio_becomes_zero() {
        // Switched off: the stored ratio must not start applying.
        let off = Store::with(&[
            ("CenterToFrontRatioEnabled", b"0"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&off).unwrap();
        assert_eq!(off.value("CenterToFrontRatio").as_deref(), Some(&b"0"[..]));
        assert_eq!(off.value("CenterToFrontRatioEnabled"), None);

        // Switched on: the ratio is kept.
        let on = Store::with(&[
            ("CenterToFrontRatioEnabled", b"1"),
            ("CenterToFrontRatio", b"44"),
        ]);
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
        assert_eq!(on.value("CenterToFrontRatioEnabled"), None);

        // No switch: nothing is touched, and a second run changes nothing.
        let none = Store::with(&[("CenterToFrontRatio", b"44")]);
        migrate_lateral_geometry(&none).unwrap();
        migrate_lateral_geometry(&on).unwrap();
        assert_eq!(
            none.value("CenterToFrontRatio").as_deref(),
            Some(&b"44"[..])
        );
        assert_eq!(on.value("CenterToFrontRatio").as_deref(), Some(&b"44"[..]));
    }
}

#[cfg(test)]
#[test]
fn ccnc_manager_preserves_display_modes_and_explicit_values_across_defaults() {
    use openpilot_params::ccnc_display::{LEGACY, OPTION, PENDING, TRAFFIC};
    for (mode, traffic) in [(b"0", None), (b"1", Some(b"0")), (b"2", Some(b"1"))] {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        for (key, valid) in LEGACY {
            std::fs::write(params.directory().join(key), valid[0]).unwrap();
        }
        params.put("CcncPosDisplayMode", mode).unwrap();
        params.put("CcncClusterDisplay", b"1").unwrap();
        params.put_bool("CcncMapProcess", true).unwrap();
        params.put("CcncVisionProcess", b"1").unwrap();
        if let Some(value) = traffic {
            params.put(TRAFFIC, value).unwrap();
        }
        params.prepare_ccnc_display().unwrap();
        params
            .clear(openpilot_params::CLEAR_ON_MANAGER_START)
            .unwrap();
        set_defaults(&params, false).unwrap();
        assert_eq!(params.get(OPTION).unwrap(), None);
        assert!(params.get_bool(PENDING).unwrap());
        assert_eq!(
            params.get(TRAFFIC).unwrap().unwrap(),
            traffic.unwrap_or(b"1")
        );
        assert_eq!(params.get("CcncClusterDisplay").unwrap().unwrap(), b"1");
        assert_eq!(params.get("CcncPosDisplayMode").unwrap().unwrap(), mode);
        assert!(params.get_bool("CcncMapProcess").unwrap());
        assert_eq!(params.get("CcncVisionProcess").unwrap().unwrap(), b"1");

        params.finish_ccnc_display_migration(true).unwrap();
        params.put_bool(OPTION, false).unwrap();
        let reboot = Params::open(root.path(), "d").unwrap();
        reboot.prepare_ccnc_display().unwrap();
        reboot
            .clear(openpilot_params::CLEAR_ON_MANAGER_START)
            .unwrap();
        set_defaults(&reboot, false).unwrap();
        assert_eq!(reboot.get(OPTION).unwrap().unwrap(), b"0");
        assert_eq!(reboot.get(PENDING).unwrap(), None);
        assert_eq!(reboot.get("CcncPosDisplayMode").unwrap().unwrap(), mode);
    }
}
