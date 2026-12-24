//! What fills the data partition. Classifying it walks every segment and the
//! whole checkout, so one walk serves all callers for a minute and none runs
//! during a drive; totals come from `statvfs` and are always current.
use crate::{Error, Value};
use std::{
    collections::HashSet,
    fs,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use tokio::sync::Mutex as AsyncMutex;

const TTL: Duration = Duration::from_secs(60);
/// Entries walked between two looks at whether a drive began.
const DRIVE_CHECK_ENTRIES: usize = 256;
const VIDEO: [&str; 4] = ["hevc", "ts", "mp4", "mkv"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Software,
    Carrot,
    Logs,
    Video,
    Screen,
}
impl Kind {
    const ALL: [Self; 5] = [
        Self::Software,
        Self::Carrot,
        Self::Logs,
        Self::Video,
        Self::Screen,
    ];
    const fn name(self) -> &'static str {
        match self {
            Self::Software => "software",
            Self::Carrot => "carrot",
            Self::Logs => "logs",
            Self::Video => "video",
            Self::Screen => "screen",
        }
    }
}

type Sizes = [u64; Kind::ALL.len()];
type Driving = Arc<dyn Fn() -> bool + Send + Sync>;

/// `folders` never count twice: the first one that reaches a file keeps it.
pub struct Layout {
    pub mount: PathBuf,
    pub folders: Vec<(Kind, PathBuf)>,
}

pub struct Usage {
    layout: Arc<Layout>,
    latest: Arc<Mutex<Option<(Instant, Sizes)>>>,
    walking: Arc<AsyncMutex<()>>,
}

impl Usage {
    pub fn new(layout: Layout) -> Self {
        Self {
            layout: Arc::new(layout),
            latest: Arc::default(),
            walking: Arc::default(),
        }
    }

    fn latest(&self) -> Option<(Duration, Sizes)> {
        let latest = self.latest.lock().ok()?;
        latest.map(|(at, sizes)| (at.elapsed(), sizes))
    }

    fn fresh(&self) -> bool {
        self.latest().is_some_and(|(age, _)| age < TTL)
    }

    pub async fn read(&self, driving: Driving) -> Result<Value, Error> {
        if !self.fresh() && !driving() {
            let turn = Arc::clone(&self.walking).lock_owned().await;
            if !self.fresh() {
                let layout = Arc::clone(&self.layout);
                let latest = Arc::clone(&self.latest);
                let driving = Arc::clone(&driving);
                // The walk owns its turn: a caller that hangs up does not let a second one start.
                tokio::task::spawn_blocking(move || {
                    let _turn = turn;
                    if let Some(sizes) = walk(&layout, &*driving) {
                        if let Ok(mut latest) = latest.lock() {
                            *latest = Some((Instant::now(), sizes));
                        }
                    }
                })
                .await
                .map_err(|error| Error::Source(error.to_string()))?;
            }
        }
        let space = rustix::fs::statvfs(&self.layout.mount).map_err(std::io::Error::from)?;
        let bytes = |blocks: u64| Value::integer(blocks.saturating_mul(space.f_frsize));
        let (age, sizes) = match self.latest() {
            Some((age, sizes)) => (
                Value::integer(age.as_secs()),
                Value::object(
                    Kind::ALL.map(|kind| (kind.name(), Value::integer(sizes[kind as usize]))),
                ),
            ),
            None => (Value::Null, Value::Null),
        };
        Ok(Value::object([
            ("ok", Value::Bool(true)),
            ("total", bytes(space.f_blocks)),
            ("free", bytes(space.f_bavail)),
            ("sizes", sizes),
            ("age_seconds", age),
            ("driving", Value::Bool(driving())),
        ]))
    }
}

fn is_video(path: &Path) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| VIDEO.contains(&extension))
}

/// Allocated bytes per kind, or `None` once a drive begins.
fn walk(layout: &Layout, driving: &dyn Fn() -> bool) -> Option<Sizes> {
    let mut sizes = Sizes::default();
    let device = fs::symlink_metadata(&layout.mount).ok()?.dev();
    let mut seen = HashSet::new();
    let mut entries = 0_usize;
    for (folder, root) in &layout.folders {
        let mut pending = vec![root.clone()];
        while let Some(path) = pending.pop() {
            if entries.is_multiple_of(DRIVE_CHECK_ENTRIES) && driving() {
                return None;
            }
            entries += 1;
            // Recording and cleanup go on meanwhile: what vanished is not counted.
            let Ok(metadata) = fs::symlink_metadata(&path) else {
                continue;
            };
            if metadata.dev() != device || metadata.is_symlink() {
                continue;
            }
            if (metadata.is_dir() || metadata.nlink() > 1) && !seen.insert(metadata.ino()) {
                continue;
            }
            if metadata.is_dir() {
                if let Ok(children) = fs::read_dir(&path) {
                    pending.extend(children.flatten().map(|child| child.path()));
                }
            }
            let kind = if *folder == Kind::Logs && metadata.is_file() && is_video(&path) {
                Kind::Video
            } else {
                *folder
            };
            sizes[kind as usize] += metadata.blocks() * 512;
        }
    }
    Some(sizes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    const BLOCK: usize = 64 * 1024;

    fn put(path: &Path) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, vec![7; BLOCK]).unwrap();
        fs::File::open(path).unwrap().sync_all().unwrap();
    }

    fn layout(root: &Path) -> Layout {
        Layout {
            mount: root.into(),
            folders: vec![
                (Kind::Logs, root.join("realdata")),
                (Kind::Screen, root.join("videos")),
                (Kind::Software, root.join("openpilot")),
                (Kind::Carrot, root.join("carrot")),
            ],
        }
    }

    /// File bytes only: how much a directory itself takes depends on the filesystem.
    fn files(sizes: Sizes, root: &Path) -> Sizes {
        let directories = walk_directories(root);
        std::array::from_fn(|kind| sizes[kind] - directories[kind])
    }

    fn walk_directories(root: &Path) -> Sizes {
        let mut sizes = Sizes::default();
        for (kind, path) in layout(root).folders {
            let mut pending = vec![path];
            while let Some(path) = pending.pop() {
                let Ok(metadata) = fs::symlink_metadata(&path) else {
                    continue;
                };
                if metadata.is_dir() {
                    sizes[kind as usize] += metadata.blocks() * 512;
                    pending.extend(fs::read_dir(path).unwrap().map(|e| e.unwrap().path()));
                }
            }
        }
        sizes
    }

    fn never() -> Driving {
        Arc::new(|| false)
    }

    #[test]
    fn each_file_counts_once_in_its_kind_and_links_lead_nowhere() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        put(&root.join("realdata/a--0/rlog.zst"));
        put(&root.join("realdata/a--0/fcamera.hevc"));
        put(&root.join("realdata/a--0/qcamera.ts"));
        put(&root.join("videos/one.mp4"));
        put(&root.join("openpilot/bin"));
        put(&root.join("carrot/state/x.json"));
        put(&root.join("elsewhere/big"));
        fs::hard_link(root.join("openpilot/bin"), root.join("openpilot/copy")).unwrap();
        fs::hard_link(root.join("openpilot/bin"), root.join("carrot/copy")).unwrap();
        std::os::unix::fs::symlink(root.join("elsewhere"), root.join("carrot/link")).unwrap();
        std::os::unix::fs::symlink("/proc", root.join("openpilot/proc")).unwrap();
        let sizes = files(walk(&layout(root), &|| false).unwrap(), root);
        let block = BLOCK as u64;
        // software, carrot, logs, video, screen
        assert_eq!(sizes, [block, block, block, 2 * block, block]);
    }

    #[test]
    fn another_filesystem_is_not_entered() {
        let temp = tempfile::tempdir().unwrap();
        let mut layout = layout(temp.path());
        layout.folders = vec![(Kind::Logs, "/proc/self".into())];
        assert_eq!(walk(&layout, &|| false), Some(Sizes::default()));
    }

    #[tokio::test]
    async fn a_drive_gets_totals_and_the_last_sizes_without_a_walk() {
        let temp = tempfile::tempdir().unwrap();
        put(&temp.path().join("openpilot/bin"));
        let usage = Usage::new(layout(temp.path()));
        let first = usage.read(Arc::new(|| true)).await.unwrap();
        assert!(first.get("total").truth() && first.get("free").truth());
        assert!(matches!(first.get("sizes"), Value::Null));
        assert!(first.get("driving").truth());
        let parked = usage.read(never()).await.unwrap();
        let known = parked.get("sizes").get("software").clone();
        assert!(known.truth());
        // Even an outdated classification is kept instead of walking again.
        usage.latest.lock().unwrap().as_mut().unwrap().0 -= TTL;
        put(&temp.path().join("openpilot/second"));
        let driving = usage.read(Arc::new(|| true)).await.unwrap();
        assert_eq!(driving.get("sizes").get("software"), &known);
        let parked = usage.read(never()).await.unwrap();
        assert_ne!(parked.get("sizes").get("software"), &known);
    }

    #[test]
    fn a_walk_stops_when_a_drive_begins() {
        let temp = tempfile::tempdir().unwrap();
        for index in 0..2 * DRIVE_CHECK_ENTRIES {
            fs::create_dir_all(temp.path().join(format!("openpilot/{index}"))).unwrap();
        }
        let looks = AtomicUsize::new(0);
        let began = || looks.fetch_add(1, Ordering::Relaxed) > 0;
        assert_eq!(walk(&layout(temp.path()), &began), None);
        assert_eq!(looks.load(Ordering::Relaxed), 2);
    }

    #[tokio::test]
    async fn concurrent_callers_share_one_walk_for_a_minute() {
        let temp = tempfile::tempdir().unwrap();
        put(&temp.path().join("openpilot/bin"));
        let usage = Usage::new(layout(temp.path()));
        // Callers run on this thread and a walk of this small tree, which looks
        // for a drive once, on a blocking one.
        let callers = std::thread::current().id();
        let walks = Arc::new(AtomicUsize::new(0));
        let counted = Arc::clone(&walks);
        let driving: Driving = Arc::new(move || {
            if std::thread::current().id() != callers {
                counted.fetch_add(1, Ordering::Relaxed);
                std::thread::sleep(Duration::from_millis(50));
            }
            false
        });
        let read = || usage.read(Arc::clone(&driving));
        let (one, two, three) = tokio::join!(read(), read(), read());
        for reply in [one, two, three, read().await] {
            assert!(reply.unwrap().get("sizes").truth());
        }
        assert_eq!(walks.load(Ordering::Relaxed), 1);
    }
}
