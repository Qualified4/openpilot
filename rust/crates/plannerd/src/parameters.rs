use crate::Error;

pub trait Parameters {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error>;
    fn float(&mut self, key: &'static str) -> Result<f64, Error>;
}

#[cfg(test)]
pub(crate) fn lead_decel(raw: Option<f64>, default: f64) -> f64 {
    raw.filter(|value| value.is_finite())
        .map_or(default, |value| (value / 100.).clamp(3., 10.))
}
