//! Reconcile transaction state without putting any I/O on the producers.
use openpilot_update_notify::{is_sha, Identity, Kind, Observation, Trigger};
use serde::Deserialize;
use std::{
    fs,
    io::Read,
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::{Path, PathBuf},
    process::Command,
};

const READY: &str = ".runtime-update-ready.json";
const JOURNAL: &str = ".runtime-update-journal.json";

#[derive(Deserialize)]
struct Ready {
    schema: u32,
    previous_commit: String,
    target_commit: String,
    nonce: String,
}

fn read(path: &Path) -> Option<String> {
    let file = fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_NOFOLLOW)
        .open(path)
        .ok()?;
    let bytes = file.metadata().ok()?.len();
    if !file.metadata().ok()?.is_file() || bytes > 8192 {
        return None;
    }
    let mut text = String::new();
    file.take(8193).read_to_string(&mut text).ok()?;
    Some(text)
}

fn json_marker(path: &Path) -> Option<Identity> {
    let ready: Ready = serde_json::from_str(&read(path)?).ok()?;
    let id = Identity {
        previous: ready.previous_commit,
        target: ready.target_commit,
        nonce: ready.nonce,
    };
    (ready.schema == 1 && id.valid()).then_some(id)
}

fn trial_marker(path: &Path, staging: &Path) -> Option<Identity> {
    let text = read(path)?;
    let field = |name: &str| {
        text.lines()
            .filter_map(|line| line.split_once('='))
            .find_map(|(key, value)| (key == name).then_some(value))
    };
    let backup = Path::new(field("backup")?);
    if field("mode") == Some("delta") {
        let nonce = field("nonce")?;
        let id = Identity {
            previous: field("previous")?.into(),
            target: field("target")?.into(),
            nonce: nonce.into(),
        };
        return (id.valid() && backup == Path::new("delta").join(nonce)).then_some(id);
    }
    let parent = backup.parent()?;
    if parent != staging && parent != staging.join("transition") {
        return None;
    }
    let id = Identity {
        previous: field("previous")?.into(),
        target: field("target")?.into(),
        nonce: backup
            .file_name()?
            .to_str()?
            .strip_prefix("old_openpilot.")?
            .into(),
    };
    id.valid().then_some(id)
}

fn head(root: &Path) -> Option<String> {
    let output = Command::new("git")
        .args(["rev-parse", "--verify", "HEAD^{commit}"])
        .env_remove("GIT_DIR")
        .env_remove("GIT_WORK_TREE")
        .env_remove("GIT_COMMON_DIR")
        .env_remove("GIT_INDEX_FILE")
        .current_dir(root)
        .output()
        .ok()?;
    let sha = std::str::from_utf8(&output.stdout).ok()?.trim();
    (output.status.success() && is_sha(sha)).then(|| sha.to_ascii_lowercase())
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct FileStamp {
    device: u64,
    inode: u64,
    modified: (i64, i64),
    changed: (i64, i64),
    bytes: u64,
}

impl FileStamp {
    pub(crate) fn read(path: &Path) -> Option<Self> {
        let metadata = fs::metadata(path).ok()?;
        Some(Self {
            device: metadata.dev(),
            inode: metadata.ino(),
            modified: (metadata.mtime(), metadata.mtime_nsec()),
            changed: (metadata.ctime(), metadata.ctime_nsec()),
            bytes: metadata.len(),
        })
    }
}

pub struct Markers {
    root: PathBuf,
    staging: PathBuf,
    snapshot: Option<Vec<Option<FileStamp>>>,
    head_stamp: Option<FileStamp>,
    head_ref: Option<PathBuf>,
}

impl Markers {
    pub fn new(root: PathBuf, staging: PathBuf) -> Self {
        Self {
            root,
            staging,
            snapshot: None,
            head_stamp: None,
            head_ref: None,
        }
    }

    pub fn changed(&mut self, tracked: &[(Identity, bool)]) -> bool {
        let git = self.root.join(".git");
        let head_path = git.join("HEAD");
        let head_stamp = FileStamp::read(&head_path);
        if self.head_stamp != head_stamp {
            self.head_stamp = head_stamp;
            self.head_ref = read(&head_path).and_then(|text| {
                let reference = Path::new(text.trim().strip_prefix("ref: ")?);
                (reference.starts_with("refs")
                    && reference
                        .components()
                        .all(|part| matches!(part, std::path::Component::Normal(_))))
                .then(|| git.join(reference))
            });
        }

        let mut snapshot = vec![
            head_stamp,
            self.head_ref.as_deref().and_then(FileStamp::read),
            FileStamp::read(&git.join("packed-refs")),
            FileStamp::read(&self.staging.join(".update-trial")),
            FileStamp::read(&self.staging.join(".update-last")),
        ];
        for staging in [&self.staging, &self.staging.join("transition")] {
            snapshot.push(FileStamp::read(staging));
            snapshot.push(FileStamp::read(&staging.join(JOURNAL)));
            let finalized = staging.join("finalized");
            snapshot.push(FileStamp::read(&finalized.join(READY)));
            snapshot.push(FileStamp::read(&finalized.join(".overlay_consistent")));
            for (id, _) in tracked {
                let rejected = staging.join(format!("rejected-{}", id.target));
                let directory_stamp = FileStamp::read(&rejected);
                if let Some(directory_stamp) = directory_stamp {
                    snapshot.push(Some(directory_stamp));
                    snapshot.push(FileStamp::read(&rejected.join("reason.txt")));
                    snapshot.push(FileStamp::read(&rejected.join(READY)));
                    snapshot.push(FileStamp::read(&rejected.join(JOURNAL)));
                }
            }
        }
        if self.snapshot.as_ref() == Some(&snapshot) {
            return false;
        }
        self.snapshot = Some(snapshot);
        true
    }

    pub fn retry_scan(&mut self) {
        self.snapshot = None;
    }

    pub fn prepared(&self) -> Option<Identity> {
        [self.staging.clone(), self.staging.join("transition")]
            .into_iter()
            .find_map(|staging| {
                let finalized = staging.join("finalized");
                if !finalized.join(".overlay_consistent").is_file() {
                    return None;
                }
                json_marker(&finalized.join(READY))
            })
    }

    pub fn active_trial(&self) -> Option<Identity> {
        trial_marker(&self.staging.join(".update-trial"), &self.staging)
            .or_else(|| trial_marker(&self.staging.join(".update-last"), &self.staging))
    }

    pub fn identities(&self) -> Vec<Identity> {
        let mut ids = Vec::new();
        for staging in [self.staging.clone(), self.staging.join("transition")] {
            ids.extend(json_marker(&staging.join("finalized").join(READY)));
            ids.extend(json_marker(&staging.join(JOURNAL)));
        }
        for name in [".update-trial", ".update-last"] {
            ids.extend(trial_marker(&self.staging.join(name), &self.staging));
        }
        ids
    }

    pub fn recover(
        &self,
        tracked: impl Iterator<Item = (Identity, bool)>,
    ) -> Option<Vec<Observation>> {
        self.recover_with(tracked, head)
    }

    fn recover_with(
        &self,
        tracked: impl Iterator<Item = (Identity, bool)>,
        read_head: impl Fn(&Path) -> Option<String>,
    ) -> Option<Vec<Observation>> {
        let ready = self.prepared();
        let journal = [
            self.staging.join(JOURNAL),
            self.staging.join("transition").join(JOURNAL),
        ]
        .into_iter()
        .find_map(|path| json_marker(&path));
        let trial = trial_marker(&self.staging.join(".update-trial"), &self.staging);
        let last = trial_marker(&self.staging.join(".update-last"), &self.staging);
        let rejected: Vec<_> = tracked
            .filter_map(|(id, exchanged)| {
                let reason = [self.staging.clone(), self.staging.join("transition")]
                    .into_iter()
                    .find_map(|staging| {
                        let directory = staging.join(format!("rejected-{}", id.target));
                        let rejected_id = json_marker(&directory.join(JOURNAL))
                            .or_else(|| json_marker(&directory.join(READY)))?;
                        if rejected_id.nonce != id.nonce
                            || rejected_id.previous != id.previous
                            || rejected_id.target != id.target
                        {
                            return None;
                        }
                        let reason = read(&directory.join("reason.txt"))?;
                        Some((directory, reason))
                    })?;
                Some((id, exchanged, reason))
            })
            .collect();
        if ready.is_none()
            && journal.is_none()
            && trial.is_none()
            && last.is_none()
            && rejected.is_empty()
        {
            return Some(Vec::new());
        }
        let running = read_head(&self.root)?;
        let same = |sha: &str| running == sha;
        let mut found = Vec::new();
        let mut add = |kind, id: &Identity, trigger| {
            let mut event = Observation::new(kind, trigger).identity(id);
            event.running = Some(running.clone());
            // The last filesystem observation cannot establish occurrence time.
            event.timestamp = None;
            found.push(event);
        };
        if let Some(id) = ready.filter(|id| same(&id.previous)) {
            add(Kind::Prepared, &id, Trigger::Boot);
        }
        if let Some(id) = journal.filter(|id| same(&id.previous) || same(&id.target)) {
            add(Kind::Exchange, &id, Trigger::Boot);
        }
        let stable = trial.is_none();
        if let Some(id) = trial.or(last).filter(|id| same(&id.target)) {
            add(Kind::Exchanged, &id, Trigger::Boot);
            add(Kind::Stabilize, &id, Trigger::Boot);
            if stable {
                add(Kind::Stable, &id, Trigger::Boot);
            }
        }
        for (id, exchanged, (directory, reason)) in rejected {
            let reason = reason.trim();
            if reason.starts_with("Update not installed:") {
                if same(&id.previous) || same(&id.target) {
                    add(Kind::Rejected, &id, Trigger::Boot);
                }
                continue;
            }
            if !same(&id.previous)
                || (directory.join(".git").exists()
                    && read_head(&directory).as_deref() != Some(id.target.as_str()))
            {
                continue;
            }
            let trigger = match reason {
                "returned by hand" => Trigger::ManualRollback,
                value
                    if value.starts_with("the updated version did not start")
                        || value.starts_with("the updated version stopped while starting") =>
                {
                    Trigger::AutomaticRollback
                }
                _ if exchanged => Trigger::AutomaticRollback,
                _ => continue,
            };
            add(Kind::Rollback, &id, trigger);
            add(Kind::RolledBack, &id, trigger);
        }
        Some(found)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    #[test]
    fn completed_marker_only_resolves_head_on_observed_changes() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("openpilot");
        let staging = temp.path().join("safe_staging");
        let git = root.join(".git");
        let branch = git.join("refs/heads/main");
        let current = "2".repeat(40);
        fs::create_dir_all(branch.parent().unwrap()).unwrap();
        fs::create_dir(&staging).unwrap();
        fs::write(git.join("HEAD"), "ref: refs/heads/main").unwrap();
        fs::write(&branch, &current).unwrap();
        let last = staging.join(".update-last");
        fs::write(
            &last,
            format!(
                "backup={}\nprevious={}\ntarget={current}\n",
                staging.join("old_openpilot.abc123").display(),
                "1".repeat(40)
            ),
        )
        .unwrap();

        let calls = Cell::new(0);
        let mut markers = Markers::new(root, staging);
        let mut run_tick = || {
            if markers.changed(&[]) {
                markers
                    .recover_with(std::iter::empty(), |_| {
                        calls.set(calls.get() + 1);
                        fs::read_to_string(&branch).ok()
                    })
                    .unwrap()
            } else {
                Vec::new()
            }
        };
        assert!(run_tick().iter().any(|event| event.kind == Kind::Stable));
        for _ in 0..20 {
            assert!(run_tick().is_empty());
        }
        assert_eq!(calls.get(), 1);

        // Change metadata without changing the marker contents.
        let modified = fs::metadata(&last).unwrap().modified().unwrap();
        fs::File::options()
            .write(true)
            .open(&last)
            .unwrap()
            .set_modified(modified - std::time::Duration::from_secs(10))
            .unwrap();
        assert!(run_tick().iter().any(|event| event.kind == Kind::Stable));
        assert_eq!(calls.get(), 2);

        // A branch tip can move without changing the symbolic HEAD file.
        fs::write(&branch, "3".repeat(40)).unwrap();
        assert!(run_tick().is_empty());
        assert_eq!(calls.get(), 3);
        assert!(run_tick().is_empty());
        assert_eq!(calls.get(), 3);
    }
}
