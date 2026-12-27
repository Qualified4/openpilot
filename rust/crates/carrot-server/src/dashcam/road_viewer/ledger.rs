use super::{
    client::Credentials,
    source::{self, Fingerprint, Options, Summary},
};
use openpilot_dashcam_upload::catalog::SourceFile;
use serde::{Deserialize, Serialize};
use std::{
    collections::HashMap,
    fs::{self, File},
    io::{self, Read, Write},
    path::{Path, PathBuf},
    sync::{Mutex, MutexGuard},
};

const MAX_FILES: usize = 8000;
const MAX_BYTES: u64 = 4 * 1024 * 1024;
type Files = HashMap<String, Entry>;

#[derive(Deserialize, Serialize)]
struct Entry {
    fingerprint: Fingerprint,
    sequence: u64,
}

#[derive(Default, Deserialize, Serialize)]
pub(in crate::dashcam) struct Ledger {
    #[serde(skip)]
    sequence: u64,
    origin: String,
    device_id: String,
    // The on-disk segment folder contains both the route and segment index.
    segments: HashMap<String, Files>,
}

pub(super) struct Store {
    path: PathBuf,
    ledger: Mutex<Ledger>,
}

impl Store {
    pub(super) fn new(path: PathBuf) -> Self {
        let ledger = Ledger::load(&path).unwrap_or_default();
        Self {
            path,
            ledger: Mutex::new(ledger),
        }
    }

    pub(super) fn read(&self) -> MutexGuard<'_, Ledger> {
        self.ledger
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub(super) fn record(
        &self,
        credentials: &Credentials,
        segment: &str,
        files: impl Iterator<Item = (String, Fingerprint)>,
    ) -> io::Result<()> {
        let mut files = files.peekable();
        if files.peek().is_none() {
            return Ok(());
        }
        let mut ledger = self.read();
        if !ledger.matches(credentials) {
            *ledger = Ledger {
                origin: credentials.url.clone(),
                device_id: credentials.device_id.clone(),
                ..Ledger::default()
            };
        }
        let mut sequence = ledger.sequence;
        let entries = ledger.segments.entry(segment.into()).or_default();
        for (name, fingerprint) in files {
            sequence = sequence.saturating_add(1);
            entries.insert(
                name,
                Entry {
                    fingerprint,
                    sequence,
                },
            );
        }
        ledger.sequence = sequence;
        ledger.prune();
        ledger.save(&self.path)
    }
}

impl Ledger {
    fn load(path: &Path) -> Option<Self> {
        let mut bytes = Vec::new();
        File::open(path)
            .ok()?
            .take(MAX_BYTES + 1)
            .read_to_end(&mut bytes)
            .ok()?;
        if bytes.len() as u64 > MAX_BYTES {
            return None;
        }
        let mut ledger: Self = serde_json::from_slice(&bytes).ok()?;
        ledger.sequence = ledger
            .segments
            .values()
            .flat_map(|files| files.values().map(|entry| entry.sequence))
            .max()
            .unwrap_or(0);
        ledger.prune();
        Some(ledger)
    }

    fn save(&self, path: &Path) -> io::Result<()> {
        let parent = path.parent().expect("ledger path has a state directory");
        fs::create_dir_all(parent)?;
        let mut file = tempfile::NamedTempFile::new_in(parent)?;
        // Writing straight to the file would make one system call per JSON token.
        file.write_all(&serde_json::to_vec(self)?)?;
        file.as_file().sync_all()?;
        file.persist(path)?;
        File::open(parent)?.sync_all()
    }

    fn prune(&mut self) {
        let count: usize = self.segments.values().map(HashMap::len).sum();
        if count <= MAX_FILES {
            return;
        }
        let mut order: Vec<_> = self
            .segments
            .iter()
            .flat_map(|(segment, files)| {
                files
                    .iter()
                    .map(move |(name, entry)| (entry.sequence, segment.clone(), name.clone()))
            })
            .collect();
        order.sort_unstable();
        for (_, segment, name) in order.into_iter().take(count - MAX_FILES + 500) {
            let files = self.segments.get_mut(&segment).expect("entry exists");
            files.remove(&name);
            if files.is_empty() {
                self.segments.remove(&segment);
            }
        }
    }

    pub(super) fn matches(&self, credentials: &Credentials) -> bool {
        self.origin == credentials.url && self.device_id == credentials.device_id
    }

    pub(in crate::dashcam) fn snapshot_segments<'a>(
        &self,
        segments: impl IntoIterator<Item = &'a str>,
    ) -> SegmentSnapshot {
        let mut copied = HashMap::new();
        for segment in segments {
            if copied.contains_key(segment) {
                continue;
            }
            if let Some(files) = self.segments.get(segment) {
                let entries = files
                    .iter()
                    .map(|(name, entry)| (name.clone(), entry.fingerprint))
                    .collect();
                copied.insert(segment.to_owned(), entries);
            }
        }
        SegmentSnapshot { segments: copied }
    }
}

#[derive(Clone, Default)]
pub(in crate::dashcam) struct SegmentSnapshot {
    segments: HashMap<String, HashMap<String, Fingerprint>>,
}

impl SegmentSnapshot {
    fn contains(&self, root: &Path, segment: &str, file: &SourceFile) -> bool {
        self.segments
            .get(segment)
            .and_then(|files| files.get(&file.name))
            .is_some_and(|expected| {
                fs::symlink_metadata(root.join(segment).join(&file.name))
                    .ok()
                    .and_then(|meta| source::identity(&meta).ok())
                    .is_some_and(|fingerprint| fingerprint == *expected)
            })
    }

    pub(in crate::dashcam) fn status(
        &self,
        root: &Path,
        segment: &str,
        offroad: bool,
    ) -> &'static str {
        if self.segments.contains_key(segment) {
            if let Ok(summary) = source::discover(root, segment, Options::default(), || offroad) {
                let confirmed = summary
                    .files
                    .iter()
                    .filter(|file| self.contains(root, segment, file))
                    .count();
                if confirmed == summary.files.len() {
                    return "uploaded";
                }
                if confirmed > 0 {
                    return "partial";
                }
            }
        }
        "unuploaded"
    }

    /// Leave the required rlog in batches that contain any new camera files.
    pub(super) fn filter(&self, root: &Path, summary: &mut Summary) -> usize {
        let count = summary.files.len();
        if summary
            .files
            .iter()
            .all(|file| self.contains(root, &summary.segment, file))
        {
            summary.files.clear();
        } else {
            summary.files.retain(|file| {
                file.name == "rlog.zst" || !self.contains(root, &summary.segment, file)
            });
        }
        summary.refresh_size();
        count - summary.files.len()
    }
}
