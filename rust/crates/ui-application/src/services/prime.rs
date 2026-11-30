//! PrimeType is read locally only; the comma API status poll was removed (#320).
use crate::params::Read;
pub fn initial(params: &dyn Read, environment: Option<&str>) -> Result<i32, crate::Error> {
    let value = if let Some(value) = environment.filter(|value| !value.is_empty()) {
        crate::params::typed::integer_text(value)
    } else {
        params
            .bytes("PrimeType")?
            .as_deref()
            .and_then(crate::params::typed::integer_bytes)
    }
    .and_then(|value| value.parse::<i32>().ok());
    Ok(value.filter(|value| (-2..=5).contains(value)).unwrap_or(-2))
}
