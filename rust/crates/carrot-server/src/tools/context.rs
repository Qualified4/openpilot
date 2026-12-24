use super::{
    config::Config,
    job_updates::Progress,
    jobs::Store,
    runner::{self, Completed, Failure, Runner},
};
use crate::{json_fields::set, Error, Value};
use std::{sync::Arc, time::Duration};

pub struct Reply {
    pub status: u16,
    pub value: Value,
}
impl Reply {
    pub(super) fn ok(value: Value) -> Self {
        Self { status: 200, value }
    }
    pub(super) fn error(status: u16, message: &str) -> Self {
        Self {
            status,
            value: Value::object([("ok", Value::Bool(false)), ("error", Value::text(message))]),
        }
    }
}
/// Whether a drive is engaged now, read the same way as `/api/reboot`.
pub type Engaged = Arc<dyn Fn() -> bool + Send + Sync>;

pub(super) struct Context {
    pub config: Arc<Config>,
    pub jobs: Arc<Store>,
    pub id: Option<String>,
    pub runner: Runner,
    pub engaged: Engaged,
}
impl Context {
    pub fn streaming(&self) -> bool {
        self.id.is_some()
    }
    pub async fn lock(&mut self) -> Result<(), Reply> {
        let path = &self.config.paths.lock;
        let locked = match &self.config.git_status {
            Some(status) => status.claim_repository().await,
            None => crate::git_status::try_lock(path),
        };
        let file = locked
            .map_err(|error| {
                Self::lock_error(false, crate::state::io_error(error, path).to_string())
            })?
            .ok_or_else(|| {
                Self::lock_error(
                    true,
                    "Build or another Git operation is running; retry when it finishes.".into(),
                )
            })?;
        let file = Arc::new(file);
        self.runner.lock = Some(Arc::clone(&file));
        let recovery = crate::repo_update::Recovery::new(crate::git_status::Repository {
            directory: self.config.paths.repository.clone(),
            lock: path.clone(),
            launcher: self.config.paths.launcher.clone(),
        });
        recovery
            .prepare(file, self.runner.stopped.clone())
            .await
            .map_err(|error| {
                Self::lock_error(
                    matches!(error, crate::repo_update::Failure::Busy(_)),
                    error.to_string(),
                )
            })?;
        Ok(())
    }
    fn lock_error(busy: bool, message: String) -> Reply {
        Reply {
            status: 409,
            value: Value::object([
                ("ok", Value::Bool(false)),
                ("error", Value::text(&message)),
                (
                    "error_code",
                    Value::text(if busy {
                        "GIT_BUSY"
                    } else {
                        "GIT_PRECHECK_FAILED"
                    }),
                ),
            ]),
        }
    }
    pub fn progress(&self, message: &str, current: i64, total: i64) -> Result<(), Failure> {
        if let Some(id) = &self.id {
            self.jobs.progress(
                id,
                Progress {
                    message: Some(message),
                    current: Some(current),
                    total: Some(total),
                },
            )?;
        }
        Ok(())
    }
    pub fn append(&self, output: &str) -> Result<(), Failure> {
        if let Some(id) = &self.id {
            self.jobs.append(id, &Value::text(output))?;
        }
        Ok(())
    }
    pub async fn command(
        &self,
        args: &[String],
        timeout: u64,
        stream: bool,
    ) -> Result<Completed, Failure> {
        let command = runner::Command {
            argv: args,
            cwd: Some(&self.config.paths.repository),
            timeout: self.streaming().then(|| Duration::from_secs(timeout)),
        };
        if self.streaming() {
            self.runner
                .job(
                    command,
                    if stream {
                        self.id
                            .as_ref()
                            .map(|id| (Arc::clone(&self.jobs), id.clone()))
                    } else {
                        None
                    },
                )
                .await
        } else {
            self.runner.sync(command).await
        }
    }
    pub async fn bounded(&self, args: &[String], timeout: u64) -> Result<Completed, Failure> {
        let command = runner::Command {
            argv: args,
            cwd: Some(&self.config.paths.repository),
            timeout: Some(Duration::from_secs(timeout)),
        };
        if self.streaming() {
            self.runner.job(command, None).await
        } else {
            self.runner.sync(command).await
        }
    }
    /// Runs a long native update step: it ends after `stall` without output or
    /// free-space change on the checkout's filesystem, and after `cap` in any case.
    pub async fn watched(
        &self,
        args: &[String],
        cap: u64,
        stall: u64,
    ) -> Result<Completed, Failure> {
        let command = runner::Command {
            argv: args,
            cwd: Some(&self.config.paths.repository),
            timeout: Some(Duration::from_secs(cap)),
        };
        if self.streaming() {
            let jobs = Arc::clone(&self.jobs);
            let id = self.id.clone();
            let stall = runner::Stall {
                limit: Duration::from_secs(stall),
                filesystem: self.config.paths.repository.clone(),
                on_output: Some(Box::new(move |chunk: &str| {
                    let (Some(id), Some((message, percent))) = (&id, install_progress(chunk))
                    else {
                        return;
                    };
                    let progress = Progress {
                        message: Some(message),
                        current: percent,
                        total: percent.map(|_| 100),
                    };
                    if let Err(error) = jobs.progress(id, progress) {
                        eprintln!("Tools install progress: {error}");
                    }
                })),
            };
            self.runner.watched_job(command, None, stall).await
        } else {
            self.runner.sync(command).await
        }
    }
    pub async fn git(
        &self,
        args: &[&str],
        timeout: u64,
        stream: bool,
    ) -> Result<Completed, Failure> {
        self.command(
            &std::iter::once("git")
                .chain(args.iter().copied())
                .map(str::to_owned)
                .collect::<Vec<_>>(),
            timeout,
            stream,
        )
        .await
    }
    pub fn result(
        &self,
        result: Completed,
        summary: Option<(&str, Value)>,
    ) -> Result<Reply, Failure> {
        let mut value = match &self.id {
            Some(id) => self.jobs.result(id, result.code)?,
            None => Value::object([
                ("ok", Value::Bool(result.code == 0)),
                ("rc", Value::integer(result.code)),
                ("out", Value::text(&result.output)),
            ]),
        };
        if let Some((key, variables)) = summary {
            set(&mut value, "summary_key", Value::text(key))?;
            if variables.truth() {
                set(&mut value, "summary_vars", variables)?;
            }
        }
        Ok(Reply::ok(value))
    }
    pub fn invalid(&self, message: &str, code: &str) -> Reply {
        let mut reply = Reply::error(400, message);
        if self.streaming() && !code.is_empty() {
            if let Err(error) = set(&mut reply.value, "error_code", Value::text(code)) {
                eprintln!("Tools validation: {error}");
            }
        }
        reply
    }
    pub fn clear_cache(&self) -> Result<(), Failure> {
        if let Some(status) = &self.config.git_status {
            status
                .clear_cache()
                .map_err(|error| Error::Source(error.to_string()))?;
        }
        Ok(())
    }
}

/// The installer prints `Runtime install progress: Runtime update: <step>` whenever
/// its step changes (`downloading changed files 2/5 40% (0.7/1.8 MB)`, `verifying
/// files`, ...). Returns the newest step in `chunk` and its percent, if any.
pub(super) fn install_progress(chunk: &str) -> Option<(&str, Option<i64>)> {
    let line = chunk
        .lines()
        .rev()
        .find_map(|line| line.trim().strip_prefix("Runtime install progress: "))?;
    let step = line.strip_prefix("Runtime update: ").unwrap_or(line);
    let percent = step
        .split_whitespace()
        .find_map(|word| word.strip_suffix('%')?.parse::<i64>().ok());
    Some((step, percent))
}

#[cfg(test)]
mod install_progress_tests {
    use super::install_progress;
    #[test]
    fn newest_installer_step_and_percent_are_read() {
        let chunk = "Runtime install progress: Runtime update: checking release\n\
            Runtime install progress: Runtime update: downloading changed files 2/5 40% (0.7/1.8 MB)\n";
        assert_eq!(
            install_progress(chunk),
            Some(("downloading changed files 2/5 40% (0.7/1.8 MB)", Some(40)))
        );
        // The previous installer's shorter line still gives a percent.
        assert_eq!(
            install_progress("Runtime install progress: Runtime update: downloading 2/5 files 50%"),
            Some(("downloading 2/5 files 50%", Some(50)))
        );
        assert_eq!(
            install_progress("Runtime install progress: Runtime update: verifying files\n"),
            Some(("verifying files", None))
        );
        assert_eq!(install_progress("Fetching origin\n"), None);
    }
}

#[cfg(test)]
mod lock_tests {
    use crate::{git_status, test_launcher};
    use std::sync::Arc;

    #[tokio::test]
    async fn a_manual_job_stops_a_status_read_and_refuses_beside_another_job() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        test_launcher::git(root, &["init", "-q", "-b", "main", "origin"]);
        let origin = root.join("origin");
        test_launcher::git(&origin, &["commit", "-q", "--allow-empty", "-m", "one"]);
        test_launcher::git(root, &["clone", "-q", "origin", "openpilot"]);
        let (mut context, _stop) =
            super::super::git_force_sync::tests::context(root, Some(b"0"), false);
        let lock = context.config.paths.lock.clone();
        let launcher = test_launcher::install(root);
        let service = git_status::Service::with_clock(
            git_status::Repository {
                directory: root.join("openpilot"),
                lock: lock.clone(),
                launcher: launcher.clone(),
            },
            || 100.,
        );
        let config = Arc::get_mut(&mut context.config).unwrap();
        config.git_status = Some(Arc::clone(&service));
        config.paths.launcher = launcher;
        let marker = root.join("fetching");
        test_launcher::slow_fetch(&root.join("openpilot"), &marker);
        let reading = tokio::spawn(async move { service.get(true).await });
        test_launcher::wait_for(&marker).await;
        if let Err(reply) = context.lock().await {
            panic!("{:?}", reply.value);
        }
        let status = reading.await.unwrap().unwrap();
        assert_eq!(status.state, git_status::State::Busy);

        context.runner.lock = None;
        let _build = git_status::try_lock(&lock).unwrap().unwrap();
        let reply = context.lock().await.err().unwrap();
        assert_eq!(reply.status, 409);
        assert!(reply.value.get("error_code").text_eq("GIT_BUSY"));
    }
}
