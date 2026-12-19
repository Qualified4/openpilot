use super::{
    context::Context,
    runner::{Completed, Failure},
    text,
};
use crate::{Error, Value};
use std::{os::fd::AsFd, sync::Arc};

/// Longest a staged update may run at all, and without any progress.
pub(super) const STAGE_CAP_SECONDS: u64 = 3 * 60 * 60;
pub(super) const STAGE_STALL_SECONDS: u64 = 300;

impl Context {
    pub async fn repair(
        &self,
        remote: Option<String>,
        upstream: bool,
    ) -> Result<Completed, Failure> {
        let config = Arc::clone(&self.config);
        let lock = self.runner.lock.clone();
        let output = tokio::task::spawn_blocking(move || {
            crate::git_config::repair_git_config(
                &crate::git_config::Repository {
                    directory: &config.paths.repository,
                    launcher: &config.paths.launcher,
                    lock: lock.as_ref().map(|file| file.as_fd()),
                },
                remote.as_deref(),
                upstream,
            )
        })
        .await
        .map_err(|error| Error::Source(error.to_string()))??;
        self.clear_cache()?;
        if self.streaming() {
            self.append(&(output.1.clone() + "\n"))?;
        }
        Ok(Completed {
            streams: None,
            code: output.0,
            output: output.1,
        })
    }
    pub async fn prepare_pull(&self) -> Result<(Completed, String), Failure> {
        let config = Arc::clone(&self.config);
        let lock = self.runner.lock.clone();
        let (code, output, target) = tokio::task::spawn_blocking(move || {
            crate::git_config::prepare_git_pull(&crate::git_config::Repository {
                directory: &config.paths.repository,
                launcher: &config.paths.launcher,
                lock: lock.as_ref().map(|file| file.as_fd()),
            })
        })
        .await
        .map_err(|error| Error::Source(error.to_string()))??;
        if self.streaming() {
            self.append(&(output.clone() + "\n"))?;
        }
        Ok((
            Completed {
                code,
                output,
                streams: None,
            },
            target,
        ))
    }
    /// What follows a staged upstream update: the automatic updater forgets its
    /// earlier failure and the pull time is recorded.
    pub async fn finish_staged_update(&self) -> Result<(), Failure> {
        if let (Some(runtime), Some(lock)) = (&self.config.auto_update, &self.runner.lock) {
            runtime
                .clear_for_tools(Arc::clone(lock), self.runner.stopped.clone())
                .await
                .map_err(|error| Error::Source(error.to_string()))?;
        }
        self.record_staged_update()
    }
    fn record_staged_update(&self) -> Result<(), Failure> {
        let store = crate::git_state::Store::new(
            self.config
                .paths
                .history
                .parent()
                .unwrap_or(std::path::Path::new("."))
                .into(),
        );
        store.write_pull_time(
            &Value::Null,
            &crate::git_state::Time {
                seconds: Value::Float(text::time()),
                nanoseconds: Value::integer(0),
            },
        )?;
        Ok(())
    }
}

impl Context {
    pub async fn native_fetch(&self) -> Result<Completed, Failure> {
        self.git(&["fetch", "origin", "--prune"], 300, true).await
    }
    pub async fn stage_update(
        &self,
        target: &str,
        branch: Option<&str>,
        detach: bool,
        ff_only: bool,
    ) -> Result<Completed, Failure> {
        self.progress("prepare verified native source and package", 1, 1)?;
        let args = stage_arguments(
            &self.config.paths.repository,
            target,
            branch,
            detach,
            ff_only,
        );
        // A 476 MB full package on a slow hotspot outlasts any fixed limit, so
        // the job ends only when it stops making progress (or after 3 hours).
        let output = self
            .watched(&args, STAGE_CAP_SECONDS, STAGE_STALL_SECONDS)
            .await?;
        self.append(&output.output)?;
        Ok(output)
    }
}

pub(super) fn stage_arguments(
    root: &std::path::Path,
    target: &str,
    branch: Option<&str>,
    detach: bool,
    ff_only: bool,
) -> Vec<String> {
    let mut args = vec![
        root.join("rust/bin/openpilot-runtime-install")
            .to_string_lossy()
            .into_owned(),
        "--stage-update".into(),
        "--root".into(),
        root.to_string_lossy().into_owned(),
        "--target".into(),
        target.into(),
    ];
    if let Some(branch) = branch {
        args.extend(["--branch".into(), branch.into()]);
    }
    if detach {
        args.push("--detach".into());
    }
    if ff_only {
        args.push("--ff-only".into());
    }
    args.push("--notify-context=carrot_web:".into());
    args
}
