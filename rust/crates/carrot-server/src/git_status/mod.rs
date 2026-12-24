mod commands;
mod read;
mod status;

pub use status::{State, Status};
use std::{
    fs::{File, OpenOptions},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::{watch, Mutex as AsyncMutex};

pub const CACHE_TTL: f64 = 600.0;
pub const POLL_INTERVAL: Duration = Duration::from_secs(60);
pub const INITIAL_DELAY: Duration = Duration::from_secs(8);
pub const GIT_TIMEOUT: Duration = Duration::from_secs(8);
pub const FETCH_TIMEOUT: Duration = Duration::from_secs(25);
/// How long a just-stopped read's Git children may take to drop the lock they inherited.
const RELEASE_GRACE: Duration = Duration::from_secs(1);

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("Git status request cancelled")]
    Cancelled,
    #[error("Git status wall clock out of range")]
    Clock,
    #[error("Git status cache lock poisoned")]
    Cache,
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Launch(#[from] openpilot_process_supervision::Error),
    #[error(transparent)]
    Task(#[from] tokio::task::JoinError),
}

pub struct Repository {
    pub directory: PathBuf,
    pub lock: PathBuf,
    pub launcher: PathBuf,
}

pub struct Service {
    repository: Repository,
    now: Arc<dyn Fn() -> f64 + Send + Sync>,
    cache: Mutex<Option<Status>>,
    refresh: Arc<AsyncMutex<()>>,
    reading: Mutex<Option<Reading>>,
    claims: AtomicUsize,
}

/// The status read that holds the repository lock now.
struct Reading {
    stop: Arc<watch::Sender<bool>>,
    claimed: Arc<AtomicBool>,
}

/// A Git job waiting for the repository lock; status reads yield while one exists.
struct Claim<'a>(&'a AtomicUsize);
impl Drop for Claim<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

struct ReadingEnd(Arc<Service>);
impl Drop for ReadingEnd {
    fn drop(&mut self) {
        if let Ok(mut reading) = self.0.reading.lock() {
            *reading = None;
        }
    }
}

/// Takes the repository lock without waiting; `None` while someone else holds it.
pub(crate) fn try_lock(path: &Path) -> std::io::Result<Option<File>> {
    let file = OpenOptions::new()
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .mode(0o600)
        .open(path)?;
    let locked = rustix::fs::flock(&file, rustix::fs::FlockOperation::NonBlockingLockExclusive);
    Ok(locked.is_ok().then_some(file))
}

pub(crate) struct LockedCommands<'a>(read::Context<'a>);

impl LockedCommands<'_> {
    pub(crate) async fn stage_update(
        &self,
        target: &str,
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::stage_update(&self.0, target, timeout).await {
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                Ok((1, format!("Native package installer unavailable: {error}")))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            result => result,
        }
    }

    pub(crate) async fn run(
        &self,
        args: &[&str],
        timeout: Duration,
    ) -> Result<(i32, String), Failure> {
        match commands::run(&self.0, args, timeout).await {
            Ok(output) => Ok(output),
            Err(Failure::Cancelled) => Err(Failure::Cancelled),
            Err(Failure::Launch(openpilot_process_supervision::Error::Io(error))) => {
                let repository = &self.0.service.repository.directory;
                let path: &std::path::Path = if repository.is_dir()
                    && rustix::fs::accessat(
                        rustix::fs::CWD,
                        repository,
                        rustix::fs::Access::EXEC_OK,
                        rustix::fs::AtFlags::EACCESS,
                    )
                    .is_ok()
                {
                    std::path::Path::new("git")
                } else {
                    repository
                };
                Ok((1, crate::state::io_error(error, path).to_string()))
            }
            Err(Failure::Launch(openpilot_process_supervision::Error::Nul(_))) => {
                Ok((1, "embedded null byte".into()))
            }
            Err(error) => Ok((1, error.to_string())),
        }
    }
}

struct Cancellation(Arc<watch::Sender<bool>>);
impl Drop for Cancellation {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

struct Completion(watch::Sender<bool>);
impl Drop for Completion {
    fn drop(&mut self) {
        self.0.send_replace(true);
    }
}

impl Service {
    pub(crate) fn repository(&self) -> &Repository {
        &self.repository
    }

    pub(crate) fn locked_commands(
        &self,
        lock: Arc<std::fs::File>,
        stopped: watch::Receiver<bool>,
    ) -> LockedCommands<'_> {
        LockedCommands(read::Context {
            service: self,
            lock,
            stopped,
        })
    }

    pub fn original(launcher: PathBuf) -> Arc<Self> {
        Self::with_clock(
            Repository {
                directory: "/data/openpilot".into(),
                lock: std::env::var_os("CARROT_REPO_LOCK_PATH")
                    .map(PathBuf::from)
                    .unwrap_or_else(|| "/tmp/carrot_repo_update.lock".into()),
                launcher,
            },
            || {
                SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|t| t.as_secs_f64())
                    .unwrap_or_default()
            },
        )
    }

    pub fn with_clock(
        repository: Repository,
        now: impl Fn() -> f64 + Send + Sync + 'static,
    ) -> Arc<Self> {
        Arc::new(Self {
            repository,
            now: Arc::new(now),
            cache: Mutex::new(None),
            refresh: Arc::new(AsyncMutex::new(())),
            reading: Mutex::new(None),
            claims: AtomicUsize::new(0),
        })
    }

    /// Takes the repository lock for a Git job. Only this service's own status
    /// read is stopped for it; `None` means a build or another Git job holds it.
    pub(crate) async fn claim_repository(&self) -> std::io::Result<Option<File>> {
        self.claims.fetch_add(1, Ordering::AcqRel);
        let _claim = Claim(&self.claims);
        let mut stopped_read = false;
        if let Ok(reading) = self.reading.lock() {
            if let Some(reading) = reading.as_ref() {
                reading.claimed.store(true, Ordering::Release);
                reading.stop.send_replace(true);
                stopped_read = true;
            }
        }
        let _idle = self.refresh.lock().await;
        let deadline = tokio::time::Instant::now() + RELEASE_GRACE;
        loop {
            let file = try_lock(&self.repository.lock)?;
            if file.is_some() || !stopped_read || tokio::time::Instant::now() >= deadline {
                return Ok(file);
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    fn busy(&self) -> Result<Status, Failure> {
        let mut state = Status::error("Build or another Git operation is running", (self.now)())?;
        state.state = State::Busy;
        Ok(state)
    }

    fn fresh(&self) -> Result<Option<Status>, Failure> {
        Ok(self
            .cache
            .lock()
            .map_err(|_| Failure::Cache)?
            .as_ref()
            .filter(|status| {
                (self.now)()
                    - num_traits::ToPrimitive::to_f64(&status.checked_at).unwrap_or(f64::INFINITY)
                    < CACHE_TTL
            })
            .cloned())
    }

    pub fn clear_cache(&self) -> Result<(), Failure> {
        *self.cache.lock().map_err(|_| Failure::Cache)? = None;
        Ok(())
    }

    pub async fn wait_idle(&self) {
        let _transaction = self.refresh.lock().await;
    }

    pub async fn get(self: &Arc<Self>, force: bool) -> Result<Status, Failure> {
        self.get_with_completion(force, None).await
    }

    async fn get_with_completion(
        self: &Arc<Self>,
        force: bool,
        completion: Option<Completion>,
    ) -> Result<Status, Failure> {
        if !force {
            if let Some(status) = self.fresh()? {
                return Ok(status);
            }
        }
        let transaction = self.refresh.clone().lock_owned().await;
        if self.claims.load(Ordering::Acquire) > 0 {
            return self.busy();
        }
        if !force {
            if let Some(status) = self.fresh()? {
                return Ok(status);
            }
        }
        let Some(file) = try_lock(&self.repository.lock)? else {
            return self.busy();
        };
        let file = Arc::new(file);
        let (sender, stopped) = watch::channel(false);
        let sender = Arc::new(sender);
        let claimed = Arc::new(AtomicBool::new(false));
        *self.reading.lock().map_err(|_| Failure::Cache)? = Some(Reading {
            stop: Arc::clone(&sender),
            claimed: Arc::clone(&claimed),
        });
        let reading_end = ReadingEnd(Arc::clone(self));
        // A claim made before `reading` was set could not stop this read.
        if self.claims.load(Ordering::Acquire) > 0 {
            return self.busy();
        }
        let cancellation = Cancellation(sender);
        let service = Arc::clone(self);
        let task = tokio::spawn(async move {
            let _completion = completion;
            let _transaction = transaction;
            let _reading_end = reading_end;
            let context = read::Context {
                service: &service,
                lock: file,
                stopped,
            };
            let status = match context.read().await {
                Err(Failure::Cancelled) if claimed.load(Ordering::Acquire) => {
                    return service.busy();
                }
                status => status?,
            };
            *service.cache.lock().map_err(|_| Failure::Cache)? = Some(status.clone());
            Ok::<_, Failure>(status)
        });
        let result = task.await?;
        drop(cancellation);
        result
    }

    pub async fn run_loop(
        self: &Arc<Self>,
        mut stopped: watch::Receiver<bool>,
    ) -> Result<(), Failure> {
        self.run_loop_with_timing(&mut stopped, POLL_INTERVAL, INITIAL_DELAY)
            .await
    }

    pub async fn run_loop_with_timing(
        self: &Arc<Self>,
        stopped: &mut watch::Receiver<bool>,
        interval: Duration,
        initial: Duration,
    ) -> Result<(), Failure> {
        if initial > Duration::ZERO {
            tokio::select! { _ = tokio::time::sleep(initial) => {}, _ = stopped.changed() => return Ok(()) }
        }
        loop {
            let (completion, mut completed) = watch::channel(false);
            tokio::select! {
                result = self.get_with_completion(true, Some(Completion(completion))) => {
                    if let Err(error) = result { eprintln!("[git_status] periodic check failed: {error}"); }
                }
                _ = stopped.changed() => {
                    completed.wait_for(|done| *done).await.map_err(std::io::Error::other)?;
                    return Ok(());
                }
            }
            tokio::select! { _ = tokio::time::sleep(interval) => {}, _ = stopped.changed() => return Ok(()) }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use http_body_util::BodyExt;
    use std::fs;

    #[test]
    fn only_a_read_upstream_without_the_installed_commit_is_diverged() {
        for (state, ahead, behind, diverged) in [
            (State::Ok, 0, 0, false),
            (State::Ok, 0, 3, false),
            (State::Ok, 2, 3, true),
            // The branch was rewound: nothing new, yet `--ff-only` still fails.
            (State::Ok, 2, 0, true),
            (State::FetchError, 2, 3, false),
        ] {
            let mut status = Status::error("", 100.).unwrap();
            (status.state, status.ahead, status.behind) = (state, ahead, behind);
            assert_eq!(status.diverged(), diverged, "{ahead}/{behind}");
        }
    }

    #[tokio::test]
    async fn a_failure_for_the_running_head_is_not_reported() {
        use crate::{git_state, Value};
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("active");
        fs::create_dir_all(&root).unwrap();
        let service = Service::with_clock(
            Repository {
                directory: root,
                lock: tmp.path().join("lock"),
                launcher: "unused".into(),
            },
            || 100.,
        );
        let target = "b".repeat(40);
        let store = git_state::Store::new(tmp.path().join("state"));
        store
            .write_event(
                &Value::text("error"),
                &Value::object([
                    ("error_code", Value::text("runtime_package_failed")),
                    ("error", Value::text("old")),
                    ("target_head", Value::text(&target)),
                ]),
                &git_state::Time {
                    seconds: Value::integer(100),
                    nanoseconds: Value::integer(1),
                },
            )
            .unwrap();
        let request = hyper::Request::get("/api/tools/git_status")
            .body(())
            .unwrap();
        for (head, status, code) in [
            ("a".repeat(40), "error", "runtime_package_failed"),
            (target, "idle", ""),
        ] {
            // The remote cannot be read, so only the running head decides.
            let mut cached = Status::error("offline", 100.).unwrap();
            cached.state = State::FetchError;
            cached.head = Some(head);
            *service.cache.lock().unwrap() = Some(cached);
            let response = crate::tools_git_status::handle(&request, &service, &store).await;
            let bytes = response.into_body().collect().await.unwrap().to_bytes();
            let value: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(value["auto_update"]["status"], status);
            assert_eq!(value["auto_update"]["error_code"], code);
        }
    }

    #[tokio::test]
    async fn warm_status_tracks_trial_then_finalized_marker_on_every_request() {
        use crate::{git_state, Value};
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("active");
        fs::create_dir_all(root.join(".git")).unwrap();
        let from = "a".repeat(40);
        let target = "b".repeat(40);
        fs::write(root.join(".git/HEAD"), &from).unwrap();
        let service = Service::with_clock(
            Repository {
                directory: root.clone(),
                lock: tmp.path().join("lock"),
                launcher: "unused".into(),
            },
            || 100.,
        );
        let mut cached = Status::error("", 100.).unwrap();
        cached.state = State::Ok;
        cached.available = true;
        cached.behind = 1;
        cached.target_head = Some(target.clone());
        cached.head = Some(from.clone());
        *service.cache.lock().unwrap() = Some(cached);
        let store = crate::git_state::Store::new(tmp.path().join("state"));
        let request = hyper::Request::get("/api/tools/git_status")
            .body(())
            .unwrap();
        let read = || async {
            let response = crate::tools_git_status::handle(&request, &service, &store).await;
            let bytes = response.into_body().collect().await.unwrap().to_bytes();
            let value: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(value["checked_at"], 100);
            assert_eq!(value["diverged"], false);
            value
        };
        let marker = tmp.path().join("safe_staging/.update-trial");
        fs::create_dir_all(marker.parent().unwrap()).unwrap();
        fs::write(&marker, "trial").unwrap();
        store
            .write_event(
                &Value::text("waiting"),
                &Value::object([
                    ("error_code", Value::text(crate::auto_update::TRIAL_PENDING)),
                    ("target_head", Value::text(&target)),
                ]),
                &git_state::Time {
                    seconds: Value::integer(100),
                    nanoseconds: Value::integer(1),
                },
            )
            .unwrap();
        assert_eq!(read().await["auto_update"]["status"], "waiting");
        fs::remove_file(marker).unwrap();
        let released = read().await;
        assert_eq!(released["auto_update"]["status"], "idle");
        assert_eq!(released["auto_update"]["error_code"], "");
        assert_eq!(released["behind"], 1);
        let ready = || async { read().await["staged_update"]["ready"].as_bool().unwrap() };
        assert!(!ready().await);
        let dir = tmp.path().join("safe_staging/finalized");
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join(".runtime-update-ready.json"), serde_json::json!({"schema":1,"previous_commit":from,"target_commit":target,"nonce":"abc123"}).to_string()).unwrap();
        fs::write(dir.join(".overlay_consistent"), "").unwrap();
        assert!(ready().await);
        fs::write(root.join(".git/HEAD"), &target).unwrap();
        assert!(!ready().await);
        fs::write(root.join(".git/HEAD"), &from).unwrap();
        fs::remove_file(dir.join(".runtime-update-ready.json")).unwrap();
        assert!(!ready().await);
    }

    fn checkout(root: &Path) -> Arc<Service> {
        use crate::test_launcher::{git, install};
        let (origin, directory) = (root.join("origin"), root.join("openpilot"));
        fs::create_dir(&origin).unwrap();
        git(&origin, &["init", "-q", "-b", "main"]);
        git(&origin, &["commit", "-q", "--allow-empty", "-m", "one"]);
        git(root, &["clone", "-q", "origin", "openpilot"]);
        let repository = Repository {
            directory,
            lock: root.join("lock"),
            launcher: install(root),
        };
        Service::with_clock(repository, || 100.)
    }

    #[tokio::test]
    async fn a_git_job_takes_the_lock_from_a_running_status_read() {
        use crate::test_launcher::{git, slow_fetch, wait_for};
        let tmp = tempfile::tempdir().unwrap();
        let service = checkout(tmp.path());
        let marker = tmp.path().join("fetching");
        slow_fetch(&service.repository.directory, &marker);
        let read = |force| {
            let service = Arc::clone(&service);
            tokio::spawn(async move { service.get(force).await.unwrap() })
        };
        let reading = read(true);
        wait_for(&marker).await;
        let queued = read(true);
        tokio::task::yield_now().await;
        let started = std::time::Instant::now();
        let held = service.claim_repository().await.unwrap().unwrap();
        assert!(started.elapsed() < Duration::from_secs(5));
        // The stopped read and the one queued behind it, as well as a new one,
        // report a running Git job and leave the lock alone.
        for status in [reading.await, queued.await, read(true).await] {
            assert_eq!(status.unwrap().state, State::Busy);
        }
        assert!(service.cache.lock().unwrap().is_none());
        drop(held);
        git(
            &service.repository.directory,
            &["config", "--unset", "remote.origin.uploadpack"],
        );
        assert_eq!(read(true).await.unwrap().state, State::Ok);
    }

    #[tokio::test]
    async fn a_lock_held_by_someone_else_is_respected_at_once() {
        let tmp = tempfile::tempdir().unwrap();
        let service = checkout(tmp.path());
        let _build = try_lock(&service.repository.lock).unwrap().unwrap();
        let started = std::time::Instant::now();
        assert!(service.claim_repository().await.unwrap().is_none());
        assert!(started.elapsed() < Duration::from_millis(500));
        assert_eq!(service.claims.load(Ordering::Acquire), 0);
    }
}
