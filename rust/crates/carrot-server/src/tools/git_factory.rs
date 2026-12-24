use super::{
    context::{Context, Reply},
    git_heads::Heads,
    runner::{Completed, Failure},
};
use crate::Value;

pub(super) async fn fetch(context: &Context) -> Result<Reply, Failure> {
    context.progress("check origin branch settings", 1, 2)?;
    let configured = context
        .git(&["remote", "set-branches", "origin", "*"], 15, false)
        .await?;
    if configured.code != 0 {
        return context.result(configured, None);
    }
    context.progress("list origin branches", 2, 2)?;
    let heads = match context.remote_heads("origin", None).await? {
        Heads::Listed(heads) => heads,
        Heads::Unreachable(output) => {
            context.append(&output)?;
            return context.result(
                Completed {
                    streams: None,
                    code: 1,
                    output,
                },
                None,
            );
        }
    };
    let branches: std::collections::BTreeSet<_> =
        heads.iter().map(|(name, _)| name.as_str()).collect();
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        (
            "summary_vars",
            Value::object([("count", Value::integer(branches.len()))]),
        ),
        (
            "branches",
            Value::Array(branches.iter().map(|branch| Value::text(branch)).collect()),
        ),
        ("out", Value::text("")),
        (
            "summary_key",
            Value::text("git_result_reset_repo_fetch_done"),
        ),
    ])))
}
