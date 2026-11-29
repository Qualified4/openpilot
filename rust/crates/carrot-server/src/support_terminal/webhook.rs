use super::{
    metadata::Metadata,
    model::Session,
    policy::{self, Permission},
};
use crate::{Error, Value};
use chrono::{Local, TimeZone};
use num_traits::ToPrimitive;

/// ccnc-hda1 #280: the remote-support Discord webhook is blocked.
fn url() -> String {
    String::new()
}
pub(super) async fn send(
    client: &reqwest::Client,
    session: &Session,
    metadata: &Metadata,
) -> Value {
    let disabled = std::env::var("CARROT_SUPPORT_DISCORD_WEBHOOK_DISABLE").unwrap_or_default();
    if matches!(
        disabled.trim().to_lowercase().as_str(),
        "1" | "true" | "yes" | "on"
    ) {
        return Value::object([
            ("configured", Value::Bool(true)),
            ("ok", Value::Bool(false)),
            ("skipped", Value::Bool(true)),
            ("disabled", Value::Bool(true)),
        ]);
    }
    let url = url();
    if url.is_empty() {
        return Value::object([
            ("configured", Value::Bool(false)),
            ("ok", Value::Bool(false)),
            ("skipped", Value::Bool(true)),
            ("disabled", Value::Bool(true)),
        ]);
    }
    if !url.starts_with("http://") && !url.starts_with("https://") {
        return failure("invalid webhook url");
    }
    let body = message(session, metadata).and_then(|content| {
        Ok(Value::object([
            ("username", Value::text("Carrot Support")),
            ("content", content),
            (
                "allowed_mentions",
                Value::object([("parse", Value::Array(Vec::new()))]),
            ),
            ("flags", Value::integer(4)),
        ])
        .encode()?)
    });
    let body = match body {
        Ok(body) => body,
        Err(error) => return failure(error),
    };
    let operation = async {
        let response = client
            .post(url)
            .header("Content-Type", "application/json")
            .body(body)
            .send()
            .await
            .map_err(|error| Error::Source(error.to_string()))?;
        let status = response.status().as_u16();
        let encoding = crate::request_text::encoding(response.headers());
        let bytes = response
            .bytes()
            .await
            .map_err(|error| Error::Source(error.to_string()))?;
        let text = crate::request_text::decode(&bytes, &encoding)?;
        let mut fields = vec![
            ("configured", Value::Bool(true)),
            ("ok", Value::Bool((200..300).contains(&status))),
            ("status", Value::integer(status)),
        ];
        if !(200..300).contains(&status) {
            fields.push((
                "error",
                Value::text(&text.chars().take(500).collect::<String>()),
            ));
        }
        Ok::<_, Error>(Value::Object(
            fields
                .into_iter()
                .map(|(key, value)| (key.chars().map(u32::from).collect(), value))
                .collect(),
        ))
    };
    operation.await.unwrap_or_else(failure)
}
