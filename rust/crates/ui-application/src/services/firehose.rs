//! The firehose count comes from the local cache only; the comma API stats poll was removed (#320).
use super::Error;
use crate::params::typed;
use openpilot_logmessaged::{JsonValue, JsonView};
use openpilot_params::Params;
pub const KEY: &str = "ApiCache_FirehoseStats";
pub fn initial(params: &Params) -> Result<JsonValue, Error> {
    let Some(bytes) = params.get(KEY)? else {
        return Ok(JsonValue::parse("0")?);
    };
    let count = std::str::from_utf8(&bytes)
        .ok()
        .and_then(|text| JsonValue::parse(text).ok())
        .and_then(|stats| stats.get("firehose"));
    let integer = count.as_ref().and_then(|count| match count.view() {
        JsonView::Integer(value) => Some(value.to_owned()),
        JsonView::Bool(value) => Some(i32::from(value).to_string()),
        JsonView::Float(value) if value.is_finite() => Some(format!("{:.0}", value.trunc())),
        JsonView::Text(_) => count
            .to_utf8()
            .and_then(|value| typed::integer_text(&value)),
        _ => None,
    });
    Ok(JsonValue::parse(integer.as_deref().unwrap_or("0"))?)
}
