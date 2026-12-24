use super::{
    context::{Context, Reply},
    git_heads::Fetched,
    runner::Failure,
    text,
};
use crate::{json_fields::set, Value};

pub(super) async fn checkout(context: &Context, body: &Value) -> Result<Reply, Failure> {
    let branch = text::strip(body.get("branch"), "")?;
    let kind = text::string(body.get("kind"), true)?;
    let name = text::string(body.get("name"), true)?;
    let remote = text::string(body.get("remote"), true)?;
    if branch.is_empty() && name.is_empty() {
        return Ok(context.invalid("missing branch", "MISSING_BRANCH"));
    }
    let remote = if remote.is_empty() { "origin" } else { &remote };
    let selected = if name.is_empty() { branch } else { name };
    let prefix = format!("{remote}/");
    let local = selected.strip_prefix(&prefix).unwrap_or(&selected);
    let target = if kind == "remote" || selected.starts_with("origin/") {
        let configured = context
            .git(&["remote", "get-url", "--", remote], 15, false)
            .await?;
        if configured.code != 0 {
            return context.result(configured, None);
        }
        match context.fetch_branch(remote, local).await? {
            Fetched::Current => {}
            Fetched::Missing => {
                return context.result(context.missing_branch(remote, local), None);
            }
            Fetched::Failed(failed) => return context.result(failed, None),
        }
        format!("refs/remotes/{remote}/{local}")
    } else {
        let exists = context
            .git(
                &[
                    "show-ref",
                    "--verify",
                    "--quiet",
                    &format!("refs/heads/{local}"),
                ],
                15,
                false,
            )
            .await?;
        // The installer follows `origin/<branch>` over an older local copy, so
        // that ref is refreshed first. A branch only this device has, or one
        // picked while offline, is still used as it is.
        let fetched = context.fetch_branch("origin", local).await?;
        if exists.code == 0 {
            local.into()
        } else {
            match fetched {
                Fetched::Current => format!("origin/{local}"),
                Fetched::Missing => {
                    return context.result(context.missing_branch("origin", local), None);
                }
                Fetched::Failed(failed) => return context.result(failed, None),
            }
        }
    };
    let result = context
        .stage_update(&target, Some(local), false, false)
        .await?;
    let staged = result.code == 0;
    let mut reply = context.result(
        result,
        Some((
            "git_result_checkout_done",
            Value::object([("branch", Value::text(local))]),
        )),
    )?;
    set(&mut reply.value, "staged", Value::Bool(staged))?;
    set(&mut reply.value, "reboot_required", Value::Bool(staged))?;
    Ok(reply)
}
