use super::{
    context::{Context, Reply},
    policy::Action,
    runner::{Command, Failure},
};
use crate::{Error, Value};
use std::fs;

pub(super) async fn run(context: &Context, action: Action) -> Result<Reply, Failure> {
    match action {
        Action::CaptureTmux => {
            context.progress("capture tmux", 1, 1)?;
            let path = &context.config.paths.tmux_log;
            let target = path.clone();
            let removed = tokio::task::spawn_blocking(move || fs::remove_file(target))
                .await
                .map_err(|error| Error::Source(error.to_string()))?;
            match removed {
                Ok(()) => {}
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                Err(error) => {
                    return Ok(capture_failure(
                        crate::state::io_error(error, path).to_string(),
                    ))
                }
            }
            let argv = [
                "tmux".into(),
                "capture-pane".into(),
                "-pq".into(),
                "-S-1000".into(),
            ];
            let result = context
                .runner
                .sync(Command {
                    argv: &argv,
                    cwd: None,
                    timeout: None,
                })
                .await?;
            let (stdout, stderr) = result.streams.unwrap_or_default();
            if result.code != 0 {
                return Ok(capture_failure(if stderr.is_empty() {
                    stdout.trim().into()
                } else {
                    stderr.trim().into()
                }));
            }
            let target = path.clone();
            tokio::task::spawn_blocking(move || -> Result<(), Error> {
                if let Some(parent) = target.parent() {
                    fs::create_dir_all(parent)
                        .map_err(|error| crate::state::io_error(error, parent))?;
                }
                fs::write(&target, &stdout)
                    .map_err(|error| crate::state::io_error(error, &target))?;
                Ok(())
            })
            .await
            .map_err(|error| Error::Source(error.to_string()))??;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("out", Value::text("tmux log captured")),
                ("file", Value::text("/download/tmux.log")),
            ])))
        }
        Action::Calibration => {
            if let Some(refused) = engaged(context) {
                return Ok(refused);
            }
            let result = super::files::calibration(context)?;
            if context.streaming() {
                if let Some(id) = &context.id {
                    context.jobs.finish(id, true, result.value.clone())?;
                }
                let mut stopped = context.runner.stopped.clone();
                tokio::select! {_=tokio::time::sleep(std::time::Duration::from_secs(1))=>{},_=stopped.changed()=>return Err(Failure::Cancelled)}
                if let Some(refused) = engaged(context) {
                    return Ok(refused);
                }
                crate::system::actions::spawn_reboot(0.0)?;
            } else {
                if let Some(refused) = engaged(context) {
                    return Ok(refused);
                }
                crate::system::actions::spawn_reboot(1.0)?;
            }
            Ok(result)
        }
        Action::Reboot => {
            if let Some(refused) = engaged(context) {
                return Ok(refused);
            }
            context.progress("request reboot", 1, 1)?;
            crate::system::actions::spawn_reboot(0.0)?;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("out", Value::text("reboot requested")),
            ])))
        }
        Action::Rebuild => {
            if let Some(refused) = engaged(context) {
                return Ok(refused);
            }
            let result = context.stage_update("HEAD", None, false, false).await?;
            if result.code != 0 {
                return context.result(result, None);
            }
            if let Some(refused) = engaged(context) {
                return Ok(refused);
            }
            // Package repair completed in staging; normal reboot activates it.
            crate::system::actions::spawn_reboot(0.0)?;
            Ok(Reply::ok(Value::object([
                ("ok", Value::Bool(true)),
                ("staged", Value::Bool(true)),
                ("rebooting", Value::Bool(true)),
                (
                    "out",
                    Value::text("Verified native package repair staged; reboot requested"),
                ),
            ])))
        }
        _ => Err(Error::Source("unexpected Tools system action".into()).into()),
    }
}
/// The `/api/reboot` refusal, checked right before any restart: a drive
/// must be disengaged first.
fn engaged(context: &Context) -> Option<Reply> {
    (context.engaged)().then(|| Reply::error(409, "Disengage first"))
}

fn capture_failure(output: String) -> Reply {
    Reply::ok(Value::object([
        ("ok", Value::Bool(false)),
        ("error", Value::text("tmux capture failed")),
        ("error_code", Value::text("TMUX_CAPTURE_FAIL")),
        ("out", Value::text(&output)),
    ]))
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            config::{Config, Paths},
            jobs::Store,
            runner::Runner,
        },
        *,
    };
    use std::sync::Arc;

    fn engaged_context(root: &std::path::Path) -> Context {
        let path = |name: &str| root.join(name);
        let config = Config {
            paths: Paths {
                repository: path("openpilot"),
                lock: path("lock"),
                launcher: path("launcher"),
                videos: path("videos"),
                logs: path("logs"),
                calibration: [path("calibration-a"), path("calibration-b")],
                tmux_log: path("tmux.log"),
                backup: path("backup"),
                history: path("tool_jobs.json"),
            },
            params: None,
            git_status: None,
            auto_update: None,
        };
        let (_stop, stopped) = tokio::sync::watch::channel(false);
        Context {
            jobs: Store::new(config.paths.history.clone()),
            runner: Runner {
                repository: config.paths.repository.clone(),
                launcher: config.paths.launcher.clone(),
                lock: None,
                stopped,
            },
            config: Arc::new(config),
            id: None,
            engaged: Arc::new(|| true),
        }
    }

    #[tokio::test]
    async fn every_restarting_tool_refuses_while_a_drive_is_engaged() {
        let temp = tempfile::tempdir().unwrap();
        let context = engaged_context(temp.path());
        for name in ["calibration-a", "calibration-b"] {
            fs::write(temp.path().join(name), "kept").unwrap();
        }
        for action in [Action::Reboot, Action::Rebuild, Action::Calibration] {
            let reply = run(&context, action).await.ok().unwrap();
            assert_eq!(reply.status, 409);
            assert!(reply.value.get("error").text_eq("Disengage first"));
            assert!(!reply.value.get("ok").truth());
        }
        for name in ["calibration-a", "calibration-b"] {
            assert_eq!(fs::read_to_string(temp.path().join(name)).unwrap(), "kept");
        }
    }
}
