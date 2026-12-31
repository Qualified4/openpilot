use crate::{parameters::Parameters, Error};
use openpilot_params::Params;

pub struct RuntimeParameters(pub Params);

impl RuntimeParameters {
    fn optional_raw(&self, key: &str) -> Result<Option<Vec<u8>>, Error> {
        match self.0.get(key) {
            Ok(value) => Ok(value),
            Err(openpilot_params::Error::Io(_)) => Ok(None),
            Err(error) => Err(error.into()),
        }
    }

    fn raw(&self, key: &str) -> Result<Vec<u8>, Error> {
        Ok(self.optional_raw(key)?.unwrap_or_default())
    }

    pub fn car_params(&self) -> Result<Vec<u8>, Error> {
        self.raw("CarParams")
    }
}

pub fn integer(bytes: &[u8]) -> Result<i32, Error> {
    Ok(openpilot_beepd::integer(bytes)?)
}
pub fn float(bytes: &[u8]) -> Result<f64, Error> {
    Ok(openpilot_calibrationd::parameters::parse_float(bytes)?)
}

impl Parameters for RuntimeParameters {
    // A stored value that is not a number reads as 0, like a missing one:
    // a single corrupt setting must not fail every planning cycle.
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        Ok(integer(&self.raw(key)?).unwrap_or(0))
    }
    fn float(&mut self, key: &'static str) -> Result<f64, Error> {
        Ok(float(&self.raw(key)?).unwrap_or(0.))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retired_longitudinal_keys_are_cleared_on_params_clear() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        for key in [
            "LeadDecelGap1",
            "LeadDecelGap2",
            "LeadDecelGap3",
            "LeadDecelGap4",
            "LeadAccelResponse",
            "LeadAccelResponseTF1",
            "LeadAccelResponseTF2",
            "LeadAccelResponseTF3",
            "LeadAccelResponseTF4",
            "DynamicTFollowLC",
            "TFollowDecelBoost",
            "CruiseCoastingPercent",
            "CarrotCruiseDecel",
            "CruiseMaxVals0",
            "CruiseMaxVals1",
            "CruiseMaxVals2",
            "CruiseMaxVals3",
            "CruiseMaxVals4",
            "CruiseMaxVals5",
            "CruiseMaxVals6",
            "StoppingAccel",
            "VEgoStopping",
            "AChangeCostStarting",
            "LongActuatorDelay",
            "SignalAssistMode",
            "LeadBrakeLights",
            "StopDistanceCarrot",
        ] {
            assert!(openpilot_params::metadata(key).is_none(), "{key} should be retired");
            std::fs::write(params.directory().join(key), "1").unwrap();
        }
        params.clear(0).unwrap();
        assert!(!params.directory().join("LeadDecelGap1").exists());
        assert!(!params.directory().join("VEgoStopping").exists());
        assert!(!params.directory().join("CruiseMaxVals0").exists());
        assert!(!params.directory().join("StopDistanceCarrot").exists());
    }
}
