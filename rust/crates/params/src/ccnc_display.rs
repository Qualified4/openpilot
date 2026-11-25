//! Two-stage migration from the seven settings retired by CCNC integration.

use super::{Error, Params};
use std::{fs, io};

pub const OPTION: &str = "CcncExtendedDisplay";
pub const TRAFFIC: &str = "CcncTrafficBackground";
pub const PENDING: &str = "CcncExtendedDisplayMigrationPending";

pub const LEGACY: [(&str, &[&[u8]]); 7] = [
    ("CcncLaneColor", &[b"1"]),
    ("CcncModelLanes", &[b"2"]),
    ("CcncLaneCurvatureSource", &[b"3"]),
    ("CcncLaneTypeDetection", &[b"1", b"2"]),
    ("CcncRadarVehicles", &[b"1"]),
    ("CcncVehiclePositionCorrection", &[b"1"]),
    ("CcncRadarMap", &[b"1"]),
];

impl Params {
    fn write_ccnc_locked(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        self.persist_locked(key, self.path(key)?, self.stage(value)?)
    }

    fn ccnc_raw(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        match fs::read(self.directory.join(key)) {
            Ok(raw) if !raw.is_empty() => Ok(Some(raw)),
            Ok(_) => Ok(None),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(error.into()),
        }
    }

    /// Record the exact, complete legacy selection before startup clears unknown keys.
    pub fn prepare_ccnc_display_migration(&self) -> Result<(), Error> {
        let _lock = self.lock()?;
        if self.ccnc_raw(OPTION)?.is_some() || self.ccnc_raw(PENDING)?.as_deref() == Some(b"1") {
            return Ok(());
        }
        for (key, valid) in LEGACY {
            if !self
                .ccnc_raw(key)?
                .is_some_and(|raw| valid.contains(&raw.as_slice()))
            {
                return Ok(());
            }
        }
        self.write_ccnc_locked(PENDING, b"1")
    }

    /// Keep a pending migration unset until the current vehicle is fingerprinted.
    pub fn default_ccnc_display(&self, key: &str, value: &[u8]) -> Result<(), Error> {
        let _lock = self.lock()?;
        if key == OPTION && self.ccnc_raw(PENDING)?.as_deref() == Some(b"1") {
            return Ok(());
        }
        self.path(key)?;
        if self.ccnc_raw(key)?.is_none() {
            self.write_ccnc_locked(key, value)?;
        }
        Ok(())
    }

    pub fn finish_ccnc_display_migration(&self, hda1_supported: bool) -> Result<(), Error> {
        let _lock = self.lock()?;
        if self.ccnc_raw(PENDING)?.as_deref() != Some(b"1") {
            return Ok(());
        }
        if self.ccnc_raw(OPTION)?.is_none() {
            self.write_ccnc_locked(OPTION, if hda1_supported { b"1" } else { b"0" })?;
        } else {
            // An interrupted write may have renamed the value before syncing the directory.
            fs::File::open(&self.directory)?.sync_all()?;
        }
        fs::remove_file(self.path(PENDING)?)?;
        self.forget(Some(PENDING));
        fs::File::open(&self.directory)?.sync_all()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn legacy(params: &Params, lane_kind: &[u8]) {
        for (key, valid) in LEGACY {
            fs::write(
                params.directory().join(key),
                if key == "CcncLaneTypeDetection" {
                    lane_kind
                } else {
                    valid[0]
                },
            )
            .unwrap();
        }
    }

    #[test]
    fn ccnc_complete_legacy_matches_survive_clear_restart_and_support_check() {
        for (kind, supported, expected) in [(b"1", true, b"1"), (b"2", false, b"0")] {
            let root = tempfile::tempdir().unwrap();
            let params = Params::open(root.path(), "d").unwrap();
            legacy(&params, kind);
            params.prepare_ccnc_display_migration().unwrap();
            for flag in [
                super::super::CLEAR_ON_MANAGER_START,
                super::super::CLEAR_ON_ONROAD_TRANSITION,
                super::super::CLEAR_ON_OFFROAD_TRANSITION,
                super::super::CLEAR_ON_IGNITION_ON,
                super::super::DEVELOPMENT_ONLY,
            ] {
                params.clear(flag).unwrap();
            }
            assert!(LEGACY
                .iter()
                .all(|(key, _)| !params.directory().join(key).exists()));
            drop(params);

            let params = Params::open(root.path(), "d").unwrap();
            params.prepare_ccnc_display_migration().unwrap();
            params.default_ccnc_display(OPTION, b"0").unwrap();
            assert_eq!(params.get(OPTION).unwrap(), None);
            assert!(params.get_bool(PENDING).unwrap());
            params.finish_ccnc_display_migration(supported).unwrap();
            assert_eq!(params.get(OPTION).unwrap().unwrap(), expected);
            assert_eq!(params.get(PENDING).unwrap(), None);
            params.finish_ccnc_display_migration(!supported).unwrap();
            assert_eq!(params.get(OPTION).unwrap().unwrap(), expected);
        }
    }

    #[test]
    fn ccnc_partial_legacy_and_explicit_values_are_preserved() {
        for (lane_kind, explicit) in [(b"0", None), (b"2", Some(b"0")), (b"1", Some(b"1"))] {
            let root = tempfile::tempdir().unwrap();
            let params = Params::open(root.path(), "d").unwrap();
            legacy(&params, lane_kind);
            if let Some(explicit) = explicit {
                params.put(OPTION, explicit).unwrap();
            }
            params.prepare_ccnc_display_migration().unwrap();
            assert_eq!(params.get(PENDING).unwrap(), None);
            params.clear(super::super::CLEAR_ON_MANAGER_START).unwrap();
            params.default_ccnc_display(OPTION, b"0").unwrap();
            params.finish_ccnc_display_migration(true).unwrap();
            assert_eq!(
                params.get(OPTION).unwrap().unwrap(),
                explicit.unwrap_or(b"0")
            );
        }
    }

    #[test]
    fn ccnc_pending_recovers_after_failure_and_respects_an_intervening_write() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        legacy(&params, b"2");
        params.prepare_ccnc_display_migration().unwrap();
        let path = params.directory().join(OPTION);
        fs::create_dir(&path).unwrap();
        assert!(params.finish_ccnc_display_migration(true).is_err());
        assert!(params.get_bool(PENDING).unwrap());
        fs::remove_dir(&path).unwrap();

        // A second process may commit an explicit selection before card retries.
        let web = Params::open(root.path(), "d").unwrap();
        web.put_bool(OPTION, false).unwrap();
        params.finish_ccnc_display_migration(true).unwrap();
        assert_eq!(web.get(OPTION).unwrap().unwrap(), b"0");
        assert_eq!(web.get(PENDING).unwrap(), None);
    }
}
