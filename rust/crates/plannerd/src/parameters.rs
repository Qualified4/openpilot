use crate::Error;

pub trait Parameters {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error>;
    fn float(&mut self, key: &'static str) -> Result<f64, Error>;
    fn lead_decel(&mut self, key: &'static str, default: f64) -> Result<f64, Error> {
        Ok(lead_decel(self.float(key).ok(), default))
    }
    fn stopping_speed(&mut self) -> Result<f64, Error> {
        let stored = self.float("VEgoStopping").unwrap_or(f64::NAN);
        Ok(openpilot_control_policy::stopping::speed(stored).meters_per_second)
    }
}

pub(crate) fn lead_decel(raw: Option<f64>, default: f64) -> f64 {
    raw.filter(|value| value.is_finite())
        .map_or(default, |value| (value / 100.).clamp(3., 10.))
}
