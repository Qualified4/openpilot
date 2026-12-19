//! Follows an upstream whose history was rewritten, which `git_pull` refuses.
//! Only the ancestor check is skipped: the installer still verifies, stages and
//! trial-boots the release, and keeps the previous one for rollback.
use super::{
    context::{Context, Reply},
    runner::{Completed, Failure},
};
use crate::{json_fields::set, Value};

pub(super) async fn run(context: &Context) -> Result<Reply, Failure> {
    let mut reply = stage(context).await?;
    // Staging can take minutes: a drive that began meanwhile keeps the staged
    // update for a later restart.
    if reply.value.get("staged").truth() && parked(context) {
        // The delay lets the job record its result before the device goes down.
        crate::system::actions::spawn_reboot(1.0)?;
        set(&mut reply.value, "rebooting", Value::Bool(true))?;
    }
    Ok(reply)
}

async fn stage(context: &Context) -> Result<Reply, Failure> {
    if !parked(context) {
        return Ok(refusal());
    }
    let (prepared, _) = context.prepare_pull().await?;
    if prepared.code != 0 {
        return context.result(prepared, None);
    }
    let upstream = context
        .git(
            &[
                "rev-parse",
                "--abbrev-ref",
                "--symbolic-full-name",
                "@{upstream}",
            ],
            15,
            false,
        )
        .await?;
    if upstream.code != 0 {
        return context.result(upstream, None);
    }
    if !parked(context) {
        return Ok(refusal());
    }
    let staged = context
        .stage_update(upstream.output.trim(), None, false, false)
        .await?;
    let ok = staged.code == 0;
    if ok {
        context.finish_staged_update().await?;
    }
    context.clear_cache()?;
    let mut reply = context.result(
        Completed {
            code: staged.code,
            output: format!("{}\n{}", prepared.output, staged.output)
                .trim()
                .to_owned(),
            streams: None,
        },
        None,
    )?;
    set(&mut reply.value, "staged", Value::Bool(ok))?;
    set(&mut reply.value, "reboot_required", Value::Bool(ok))?;
    Ok(reply)
}

/// Only an explicit `IsOnroad == 0` counts; an unreadable state refuses.
fn parked(context: &Context) -> bool {
    !(context.engaged)()
        && context.config.params.as_ref().is_some_and(
            |params| matches!(params.get("IsOnroad"), Ok(Some(value)) if value == b"0"),
        )
}

fn refusal() -> Reply {
    Reply {
        status: 409,
        value: Value::object([
            ("ok", Value::Bool(false)),
            (
                "error",
                Value::text("Force sync needs the car parked and off"),
            ),
            ("error_code", Value::text("ONROAD")),
        ]),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            config::{Config, Paths},
            context_git::stage_arguments,
            git_pull,
            jobs::Store,
            runner::Runner,
        },
        *,
    };
    use std::{
        fs,
        os::unix::fs::PermissionsExt,
        path::{Path, PathBuf},
        process::Command,
        sync::Arc,
    };

    fn context(
        root: &Path,
        onroad: Option<&[u8]>,
        engaged: bool,
    ) -> (Context, tokio::sync::watch::Sender<bool>) {
        let path = |name: &str| root.join(name);
        fs::create_dir_all(path("params")).unwrap();
        let params = openpilot_params::Params::for_runtime_at(&path("params")).unwrap();
        if let Some(value) = onroad {
            params.put("IsOnroad", value).unwrap();
        }
        let launcher = std::env::current_exe()
            .unwrap()
            .ancestors()
            .nth(2)
            .unwrap()
            .join("openpilot-process-child");
        let config = Config {
            paths: Paths {
                repository: path("openpilot"),
                lock: path("lock"),
                launcher,
                videos: path("videos"),
                logs: path("logs"),
                calibration: [path("calibration-a"), path("calibration-b")],
                tmux_log: path("tmux.log"),
                backup: path("backup"),
                history: path("state/tool_jobs.json"),
            },
            params: Some(params),
            git_status: None,
            auto_update: None,
        };
        let (stop, stopped) = tokio::sync::watch::channel(false);
        let context = Context {
            jobs: Store::new(config.paths.history.clone()),
            runner: Runner {
                repository: config.paths.repository.clone(),
                launcher: config.paths.launcher.clone(),
                lock: None,
                stopped,
            },
            config: Arc::new(config),
            id: None,
            engaged: Arc::new(move || engaged),
        };
        (context, stop)
    }

    #[test]
    fn only_the_forced_stage_drops_the_ancestor_check() {
        let arguments =
            |ff_only| stage_arguments(Path::new("/r"), "origin/main", None, false, ff_only);
        let ordinary = arguments(true);
        assert!(ordinary.contains(&"--ff-only".to_owned()));
        let forced = arguments(false);
        assert_eq!(
            forced,
            [
                "/r/rust/bin/openpilot-runtime-install",
                "--stage-update",
                "--root",
                "/r",
                "--target",
                "origin/main",
                "--notify-context=carrot_web:",
            ]
        );
        assert_eq!(
            ordinary
                .into_iter()
                .filter(|argument| argument != "--ff-only")
                .collect::<Vec<_>>(),
            forced
        );
    }

    #[tokio::test]
    async fn force_sync_refuses_unless_the_car_is_confirmed_offroad() {
        for (onroad, engaged) in [
            (Some(b"1".as_slice()), false),
            (None, false),
            (Some(b"0".as_slice()), true),
        ] {
            let temp = tempfile::tempdir().unwrap();
            let (context, _stop) = context(temp.path(), onroad, engaged);
            // No checkout exists here, so getting past the guard could not yield 409.
            let reply = stage(&context).await.ok().unwrap();
            assert_eq!(reply.status, 409);
            assert!(reply.value.get("error_code").text_eq("ONROAD"));
            assert!(!reply.value.get("staged").truth());
        }
    }

    fn git(directory: &Path, args: &[&str]) -> String {
        let output = Command::new("git")
            .current_dir(directory)
            .args(["-c", "user.name=t", "-c", "user.email=t@example.org"])
            .args(args)
            .output()
            .unwrap();
        assert!(output.status.success(), "{args:?}: {output:?}");
        String::from_utf8(output.stdout).unwrap().trim().into()
    }

    /// A checkout whose upstream was force-pushed, with an installer that only
    /// records its arguments and applies the real one's ancestor check.
    fn rewritten_upstream(root: &Path) -> (PathBuf, String) {
        let (remote, local) = (root.join("remote"), root.join("openpilot"));
        fs::create_dir(&remote).unwrap();
        git(&remote, &["init", "-q", "-b", "main"]);
        git(&remote, &["commit", "-q", "--allow-empty", "-m", "base"]);
        git(&remote, &["commit", "-q", "--allow-empty", "-m", "old"]);
        git(root, &["clone", "-q", "remote", "openpilot"]);
        git(&remote, &["reset", "-q", "--hard", "HEAD~1"]);
        git(&remote, &["commit", "-q", "--allow-empty", "-m", "new"]);
        let installer = local.join("rust/bin/openpilot-runtime-install");
        fs::create_dir_all(installer.parent().unwrap()).unwrap();
        fs::write(
            &installer,
            "#!/bin/sh\necho \"$@\" > \"$3/../installer-arguments\"\n\
             git rev-parse \"$5\" > \"$3/../installer-target\"\n\
             case \" $* \" in *\" --ff-only \"*) git merge-base --is-ancestor HEAD \"$5\";; esac\n",
        )
        .unwrap();
        fs::set_permissions(&installer, fs::Permissions::from_mode(0o755)).unwrap();
        (local, git(&remote, &["rev-parse", "HEAD"]))
    }

    #[tokio::test]
    #[ignore = "needs openpilot-process-child beside the test: cargo build -p openpilot-process-supervision"]
    async fn a_rewritten_upstream_stops_the_pull_and_stages_by_force() {
        let temp = tempfile::tempdir().unwrap();
        let (local, target) = rewritten_upstream(temp.path());
        let before = git(&local, &["rev-parse", "HEAD"]);
        let (context, _stop) = context(temp.path(), Some(b"0"), false);
        let read = |name: &str| fs::read_to_string(temp.path().join(name)).unwrap();

        let pulled = git_pull::run(&context)
            .await
            .unwrap_or_else(|error| panic!("{error}"));
        assert!(!pulled.value.get("ok").truth());
        assert!(!pulled.value.get("staged").truth());
        assert!(read("installer-arguments").contains("--ff-only"));

        let forced = stage(&context).await.ok().unwrap();
        assert!(forced.value.get("ok").truth());
        assert!(forced.value.get("staged").truth());
        assert!(!read("installer-arguments").contains("--ff-only"));
        assert!(read("installer-arguments").contains("--target origin/main "));
        assert_eq!(read("installer-target").trim(), target);
        // The running checkout is left to the installer's own activation.
        assert_eq!(git(&local, &["rev-parse", "HEAD"]), before);
    }
}
