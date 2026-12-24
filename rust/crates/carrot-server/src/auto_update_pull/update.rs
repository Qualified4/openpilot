//! Readiness/cooldown and locked checkout revalidation from _attempt_update.
mod locked;
use super::{events, Failure, Pull};
use crate::{auto_update, git_status, repo_update, Error, Value};
use std::sync::Arc;
use tokio::sync::watch;

pub struct Policy {
    pub ready: Box<dyn Fn() -> bool>,
    pub monotonic: Arc<dyn Fn() -> f64 + Send + Sync>,
}

pub struct Update {
    pull: Pull,
    recovery: Arc<repo_update::Recovery>,
    policy: Policy,
    last_pull_at: f64,
    rejected_reported: Option<String>,
}

/// Where prepared updates live (the launcher's `/data/safe_staging`).
fn staging(repository: &std::path::Path) -> std::path::PathBuf {
    std::env::var_os("STAGING_ROOT")
        .or_else(|| std::env::var_os("UPDATER_STAGING_ROOT"))
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            repository
                .parent()
                .unwrap_or(std::path::Path::new("/data"))
                .join("safe_staging")
        })
}

/// Startup could not install this head and moved it to `rejected-<head>`
/// with its reason; preparing it again would only reboot into the same
/// failure. Returns the recorded reason.
pub(crate) fn rejected_reason(repository: &std::path::Path, head: &str) -> Option<String> {
    let rejected = staging(repository).join(format!("rejected-{head}"));
    if !rejected.is_dir() {
        return None;
    }
    Some(
        std::fs::read_to_string(rejected.join("reason.txt")).map_or_else(
            |_| "startup could not install it".into(),
            |r| r.trim().to_owned(),
        ),
    )
}

#[derive(Debug, thiserror::Error)]
pub enum UpdateFailure {
    #[error(transparent)]
    Pull(#[from] Failure),
    #[error(transparent)]
    Recovery(#[from] repo_update::Failure),
    #[error(transparent)]
    Status(#[from] git_status::Failure),
    #[error(transparent)]
    Runtime(#[from] Error),
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
}

impl Update {
    /// Recovery and Pull use the same caller-selected repository and cooperative lock.
    pub fn new(pull: Pull, recovery: Arc<repo_update::Recovery>, policy: Policy) -> Self {
        Self {
            pull,
            recovery,
            policy,
            last_pull_at: f64::NEG_INFINITY,
            rejected_reported: None,
        }
    }

    pub async fn run(
        &mut self,
        stopped: watch::Receiver<bool>,
    ) -> Result<(bool, bool, String), UpdateFailure> {
        let unchanged = || (false, false, String::new());
        if !(self.policy.ready)() {
            return Ok(unchanged());
        }
        let mut status_stop = stopped.clone();
        let status = tokio::select! {
            result = self.pull.service.get(false) => result?,
            () = crate::auto_update_runtime::stopping(&mut status_stop) => {
                self.pull.service.wait_idle().await;
                return Err(git_status::Failure::Cancelled.into());
            }
        };
        self.clear_settled(&status)?;
        let value = Value::object([
            ("available", Value::Bool(status.available)),
            (
                "state",
                Value::text(match status.state {
                    git_status::State::Ok => "ok",
                    git_status::State::Error => "error",
                    git_status::State::Busy => "busy",
                    git_status::State::NoUpstream => "no_upstream",
                    git_status::State::FetchError => "fetch_error",
                }),
            ),
            ("behind", Value::integer(status.behind)),
            (
                "target_head",
                Value::text(status.target_head.as_deref().unwrap_or("")),
            ),
        ]);
        let (behind, head) = auto_update::verified_update_target(&value)?;
        if behind == num_bigint::BigInt::from(0)
            || (self.policy.monotonic)() - self.last_pull_at < auto_update::COOLDOWN
        {
            return Ok(unchanged());
        }
        let head = head.string().map_err(Error::from)?;
        if let Some(reason) = rejected_reason(&self.pull.service.repository().directory, &head) {
            if self.rejected_reported.as_deref() != Some(head.as_str()) {
                self.rejected_reported = Some(head.clone());
                self.pull.error(
                    auto_update::UPDATE_REJECTED,
                    events::ErrorEvent {
                        detail: format!("{head}: {reason}"),
                        blocked: false,
                        fields: Value::object([("target_head", Value::text(&head))]),
                    },
                )?;
            }
            return Ok(unchanged());
        }
        let result = self.locked(&status, stopped).await;
        let result = match result {
            Err(UpdateFailure::Pull(Failure::Busy(message)))
            | Err(UpdateFailure::Recovery(repo_update::Failure::Busy(message))) => {
                self.waiting(&message).map(|()| unchanged())
            }
            result => result,
        };
        self.pull.service.clear_cache()?;
        result
    }

    /// Drops a recorded failure, and its device alert, once it no longer applies.
    fn clear_settled(&self, status: &git_status::Status) -> Result<(), UpdateFailure> {
        let repository = &self.pull.service.repository().directory;
        let staging = staging(repository);
        let state = self.pull.store.auto_update();
        let remote_target = status
            .verified_target()
            .filter(|target| rejected_reason(repository, target).is_none())
            .unwrap_or("");
        if (auto_update::settled(
            &state,
            status.head.as_deref().unwrap_or(""),
            status.latest(),
            staging.join(".update-trial").exists(),
        ) || auto_update::rejection_outlived(&state, remote_target))
            && self.pull.event(
                "idle",
                &Value::object([("error_code", Value::text("")), ("error", Value::text(""))]),
            )?
        {
            self.pull.alert(false, &Value::Null);
        }
        Ok(())
    }

    fn waiting(&self, message: &str) -> Result<(), UpdateFailure> {
        if self
            .pull
            .store
            .auto_update()
            .get("status")
            .text_eq("pulling")
        {
            self.pull.event(
                "waiting",
                &Value::object([
                    ("error_code", Value::text("git_busy")),
                    ("error", Value::text(message)),
                ]),
            )?;
        }
        println!("[auto_update] waiting: {message}");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_head_rejected_by_startup_is_not_prepared_again() {
        let temp = tempfile::tempdir().unwrap();
        let repository = temp.path().join("openpilot");
        let (rejected, other) = ("c".repeat(40), "d".repeat(40));
        assert_eq!(super::rejected_reason(&repository, &rejected), None);
        let directory = temp
            .path()
            .join("safe_staging")
            .join(format!("rejected-{rejected}"));
        std::fs::create_dir_all(&directory).unwrap();
        assert_eq!(
            super::rejected_reason(&repository, &rejected).as_deref(),
            Some("startup could not install it")
        );
        std::fs::write(directory.join("reason.txt"), "Update not installed: x\n").unwrap();
        assert_eq!(
            super::rejected_reason(&repository, &rejected).as_deref(),
            Some("Update not installed: x")
        );
        assert_eq!(super::rejected_reason(&repository, &other), None);
    }

    use super::{super::Effects, *};
    use crate::{
        git_state::{Store, Time},
        test_launcher::{self, git, script},
    };
    use std::{fs, path::Path, sync::Mutex};

    struct Fixture {
        temp: tempfile::TempDir,
        root: std::path::PathBuf,
        store: Arc<Store>,
        alerts: Arc<Mutex<Vec<bool>>>,
        update: Update,
    }

    fn clock() -> Time {
        Time {
            seconds: Value::integer(100),
            nanoseconds: Value::integer(100_000_000_000_i64),
        }
    }

    fn fixture() -> Fixture {
        fixture_with_clock(Arc::new(|_: &Path| clock()))
    }

    fn fixture_with_clock(tick: Arc<dyn Fn(&Path) -> Time + Send + Sync>) -> Fixture {
        let temp = tempfile::tempdir().unwrap();
        let (origin, root) = (temp.path().join("origin"), temp.path().join("openpilot"));
        fs::create_dir(&origin).unwrap();
        git(&origin, &["init", "-q", "-b", "main"]);
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "one"]);
        git(temp.path(), &["clone", "-q", "origin", "openpilot"]);
        let launcher = test_launcher::install(temp.path());
        let repository = || git_status::Repository {
            directory: root.clone(),
            lock: temp.path().join("git.lock"),
            launcher: launcher.clone(),
        };
        let state = temp.path().join("state");
        let store = Arc::new(Store::new(state.clone()));
        let alerts = Arc::new(Mutex::new(Vec::new()));
        let shown = Arc::clone(&alerts);
        let pull = Pull::new(
            repository(),
            Arc::clone(&store),
            Effects {
                clock: Arc::new(move || tick(&state)),
                alert: Arc::new(move |show, _| {
                    shown.lock().unwrap().push(show);
                    Ok(())
                }),
                notify: Arc::new(|_| Box::pin(async { Ok(()) })),
            },
        );
        let update = Update::new(
            pull,
            repo_update::Recovery::new(repository()),
            Policy {
                ready: Box::new(|| true),
                monotonic: Arc::new(|| 1000.),
            },
        );
        Fixture {
            temp,
            root,
            store,
            alerts,
            update,
        }
    }

    #[tokio::test]
    async fn an_outlived_failure_and_its_alert_are_cleared_without_a_new_update() {
        let mut f = fixture();
        f.store
            .write_event(
                &Value::text("error"),
                &Value::object([
                    ("error_code", Value::text("runtime_package_failed")),
                    ("error", Value::text("another update is on trial")),
                    (
                        "target_head",
                        Value::text(&git(&f.root, &["rev-parse", "HEAD"])),
                    ),
                ]),
                &clock(),
            )
            .unwrap();
        let (_keep, stopped) = watch::channel(false);
        f.update.run(stopped).await.unwrap();
        let state = f.store.auto_update();
        assert!(state.get("status").text_eq("idle"));
        assert!(state.get("error_code").text_eq("") && state.get("error").text_eq(""));
        assert_eq!(*f.alerts.lock().unwrap(), [false]);
    }

    #[tokio::test]
    async fn a_failed_save_names_its_own_target_and_stays_reported() {
        // The pull reads the clock for the attempt, then once per saved event.
        // Only the second save, "pulling", finds its temporary file blocked.
        let calls = Mutex::new(0);
        let mut f = fixture_with_clock(Arc::new(move |state: &Path| {
            let mut calls = calls.lock().unwrap();
            *calls += 1;
            match *calls {
                2 => fs::create_dir(state.join("git.json.tmp")).unwrap(),
                3 => fs::remove_dir(state.join("git.json.tmp")).unwrap(),
                _ => {}
            }
            clock()
        }));
        let head = git(&f.root, &["rev-parse", "HEAD"]);
        f.store
            .write_event(
                &Value::text("reboot_pending"),
                &Value::object([("target_head", Value::text(&head))]),
                &clock(),
            )
            .unwrap();
        let origin = f.temp.path().join("origin");
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "two"]);
        let target = git(&origin, &["rev-parse", "HEAD"]);
        let (_keep, stopped) = watch::channel(false);
        // The second run would clear a failure that looked settled.
        for _ in 0..2 {
            f.update.run(stopped.clone()).await.unwrap();
            let state = f.store.auto_update();
            assert!(state.get("status").text_eq("error"), "{state:?}");
            assert!(state.get("error_code").text_eq("state_write_failed"));
            assert!(state.get("target_head").text_eq(&target));
            assert!(!auto_update::settled(&state, &head, false, false));
        }
        assert_eq!(*f.alerts.lock().unwrap(), [true]);
    }

    #[tokio::test]
    async fn an_update_found_during_the_trial_waits_instead_of_failing() {
        let mut f = fixture();
        git(
            &f.temp.path().join("origin"),
            &["commit", "-q", "--allow-empty", "-m", "two"],
        );
        script(
            &f.root.join("rust/bin/openpilot-runtime-install"),
            "echo 'Error: another update is on trial; waiting for it to be confirmed' >&2; exit 1",
        );
        let (_keep, stopped) = watch::channel(false);
        let (_, updated, _) = f.update.run(stopped).await.unwrap();
        assert!(!updated);
        let state = f.store.auto_update();
        assert!(state.get("status").text_eq("waiting"), "{state:?}");
        assert!(state.get("error_code").text_eq(auto_update::TRIAL_PENDING));
        assert_eq!(*f.alerts.lock().unwrap(), [false]);
    }

    fn rejected(f: &Fixture, head: &str) {
        let directory = f
            .temp
            .path()
            .join("safe_staging")
            .join(format!("rejected-{head}"));
        fs::create_dir_all(&directory).unwrap();
        fs::write(
            directory.join("reason.txt"),
            "update trial did not become healthy\n",
        )
        .unwrap();
        f.store
            .write_event(
                &Value::text("error"),
                &Value::object([
                    ("error_code", Value::text(auto_update::UPDATE_REJECTED)),
                    ("error", Value::text("rejected")),
                    ("target_head", Value::text(head)),
                ]),
                &clock(),
            )
            .unwrap();
    }

    #[tokio::test]
    async fn a_new_remote_release_outlives_an_older_rejection_and_is_prepared() {
        let mut f = fixture();
        rejected(&f, &"c".repeat(40));
        let origin = f.temp.path().join("origin");
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "two"]);
        let target = git(&origin, &["rev-parse", "HEAD"]);
        script(
            &f.root.join("rust/bin/openpilot-runtime-install"),
            "echo 'Error: another update is on trial; waiting for it to be confirmed' >&2; exit 1",
        );
        let (_keep, stopped) = watch::channel(false);
        f.update.run(stopped).await.unwrap();
        let state = f.store.auto_update();
        assert!(
            !state
                .get("error_code")
                .text_eq(auto_update::UPDATE_REJECTED),
            "{state:?}"
        );
        assert!(state.get("status").text_eq("waiting"), "{state:?}");
        assert!(state.get("target_head").text_eq(&target), "{state:?}");
        assert_eq!(f.alerts.lock().unwrap().first(), Some(&false));
    }

    #[tokio::test]
    async fn the_same_rejected_remote_head_stays_rejected() {
        let mut f = fixture();
        let origin = f.temp.path().join("origin");
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "two"]);
        let target = git(&origin, &["rev-parse", "HEAD"]);
        rejected(&f, &target);
        script(
            &f.root.join("rust/bin/openpilot-runtime-install"),
            "echo installer must not run >&2; exit 9",
        );
        let (_keep, stopped) = watch::channel(false);
        for _ in 0..2 {
            let (_, updated, _) = f.update.run(stopped.clone()).await.unwrap();
            assert!(!updated);
            let state = f.store.auto_update();
            assert!(state.get("status").text_eq("error"), "{state:?}");
            assert!(state
                .get("error_code")
                .text_eq(auto_update::UPDATE_REJECTED));
            assert!(state.get("target_head").text_eq(&target));
        }
        assert_eq!(*f.alerts.lock().unwrap(), [true]);
    }

    #[tokio::test]
    async fn an_update_stops_a_status_read_but_waits_for_another_git_job() {
        let mut f = fixture();
        let origin = f.temp.path().join("origin");
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "two"]);
        let service = Arc::clone(&f.update.pull.service);
        let status = service.get(false).await.unwrap();
        assert_eq!(status.behind, 1);
        let marker = f.temp.path().join("fetching");
        test_launcher::slow_fetch(&f.root, &marker);
        let reading = tokio::spawn({
            let service = Arc::clone(&service);
            async move { service.get(true).await }
        });
        test_launcher::wait_for(&marker).await;
        git(&f.root, &["config", "--unset", "remote.origin.uploadpack"]);
        script(
            &f.root.join("rust/bin/openpilot-runtime-install"),
            "echo 'Error: another update is on trial; waiting for it to be confirmed' >&2; exit 1",
        );
        let (_keep, stopped) = watch::channel(false);
        f.update.locked(&status, stopped.clone()).await.unwrap();
        let state = f.store.auto_update();
        assert!(state.get("error_code").text_eq(auto_update::TRIAL_PENDING));
        let read = reading.await.unwrap().unwrap();
        assert_eq!(read.state, git_status::State::Busy);

        let _other = git_status::try_lock(&f.temp.path().join("git.lock"))
            .unwrap()
            .unwrap();
        assert!(matches!(
            f.update.locked(&status, stopped).await,
            Err(UpdateFailure::Pull(Failure::Busy(_)))
        ));
    }
}
