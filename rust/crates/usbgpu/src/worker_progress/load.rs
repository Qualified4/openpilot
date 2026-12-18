//! Whole-percent progress of one eGPU start, derived from the worker's stage
//! record and how much of the model file the worker has consumed.
//!
//! Sampled only while the supervisor waits for the worker, never per frame. The
//! worker itself is unchanged: the pinned tinygrad runtime uploads the weights in
//! one native call that copies the mapped model file chunk by chunk to the USB
//! link, so the mapping's resident size is the number of chunks taken so far.
use super::{read_record, STAGES};
use std::{
    fs::{self, File},
    io::{BufRead, BufReader},
    path::Path,
    sync::atomic::{AtomicU8, Ordering},
};

/// The worker answered its ready handshake; the warm-up inferences follow.
pub const WORKER_READY: u8 = 92;
/// Warmed up, waiting for the vehicle to allow the handover.
pub const PREPARED: u8 = 99;
pub const HANDED_OVER: u8 = 100;

/// One start attempt. It only rises, so a late sample cannot move it back.
#[derive(Debug, Default)]
pub struct LoadProgress {
    percent: AtomicU8,
    pub timings: std::sync::OnceLock<String>,
}
impl LoadProgress {
    pub fn advance(&self, percent: u8) {
        self.percent
            .fetch_max(percent.min(HANDED_OVER), Ordering::Relaxed);
    }
    #[must_use]
    pub fn percent(&self) -> u8 {
        self.percent.load(Ordering::Relaxed)
    }
}

/// First percent of a stage and the span its share of the model file fills.
fn span(stage: &str) -> (u8, u8) {
    match stage {
        "starting" => (2, 0),
        "verify_model" => (5, 10),
        "open_gpu" => (16, 0),
        "create_queues" => (18, 0),
        "load_model" | "upload_weights" => (20, 60),
        "bind_model" => (82, 0),
        "prepare_runtime" => (84, 0),
        "bind_buffers" => (88, 0),
        _ => (WORKER_READY, 0),
    }
}

/// `None` when the worker has not written a readable record.
pub(crate) fn percent(record: &Path, pid: u32, model: &Path, proc_root: &Path) -> Option<u8> {
    let record = read_record(record).ok()?;
    let word = |index: usize| {
        record[index * 8..]
            .first_chunk()
            .map(|b| u64::from_le_bytes(*b))
    };
    let generation = word(0)?;
    if generation == 0 || !generation.is_multiple_of(2) {
        return None;
    }
    let stage = STAGES.get(usize::try_from(word(1)?).ok()?)?;
    let (first, width) = span(stage);
    if width == 0 {
        return Some(first);
    }
    let part = u64::from(width) * consumed(&proc_root.join(pid.to_string()), model).unwrap_or(0);
    Some(first + u8::try_from(part / 1000).unwrap_or(width).min(width))
}

/// Consumed share of the model file in thousandths.
fn consumed(process: &Path, model: &Path) -> Option<u64> {
    let model = fs::canonicalize(model).ok()?;
    let size = fs::metadata(&model).ok()?.len();
    let bytes = read_position(process, &model, size).max(mapped_bytes(process, &model));
    (bytes.min(size) * 1000).checked_div(size)
}

/// Checksum and streamed (oob-v1) loading read the file through a descriptor. One
/// left at the end belongs to a finished checksum, not to the upload after it.
fn read_position(process: &Path, model: &Path, size: u64) -> u64 {
    let Ok(descriptors) = fs::read_dir(process.join("fd")) else {
        return 0;
    };
    descriptors
        .flatten()
        .filter(|entry| fs::read_link(entry.path()).is_ok_and(|target| target == model))
        .filter_map(|entry| {
            let info = fs::read_to_string(process.join("fdinfo").join(entry.file_name())).ok()?;
            let position = info.lines().find_map(|line| line.strip_prefix("pos:"))?;
            position.trim().parse().ok()
        })
        .filter(|position| *position < size)
        .max()
        .unwrap_or(0)
}

/// Resident bytes of the model mapping (persistent-buffer-v1, Light Speed 2).
fn mapped_bytes(process: &Path, model: &Path) -> u64 {
    let (Ok(file), Some(model)) = (File::open(process.join("smaps")), model.to_str()) else {
        return 0;
    };
    let (mut inside, mut kib) = (false, 0);
    for line in BufReader::new(file).lines().map_while(Result::ok) {
        // "start-end perms offset device inode path", then "Field: value" lines.
        let first = line.split_ascii_whitespace().next().unwrap_or("");
        if !first.ends_with(':') {
            inside = line.ends_with(model);
        } else if inside && first == "Rss:" {
            kib += line
                .split_ascii_whitespace()
                .nth(1)
                .and_then(|value| value.parse::<u64>().ok())
                .unwrap_or(0);
        }
    }
    kib * 1024
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{Read, Write},
        path::PathBuf,
    };

    const SIZE: usize = 8 << 20;

    struct Fixture {
        root: tempfile::TempDir,
        record: PathBuf,
        model: PathBuf,
    }
    fn fixture() -> Fixture {
        let root = tempfile::tempdir().unwrap();
        let model = root.path().join("model.pkl");
        fs::write(&model, vec![1; SIZE]).unwrap();
        let record = root.path().join("record");
        super::super::initialize(&record);
        Fixture {
            record,
            model,
            root,
        }
    }
    impl Fixture {
        fn at(&self, stage: &str) -> Option<u8> {
            super::super::mark(stage);
            percent(
                &self.record,
                std::process::id(),
                &self.model,
                Path::new("/proc"),
            )
        }
    }

    #[test]
    fn stages_rise_in_the_order_both_workers_run_them() {
        let f = fixture();
        for order in [
            &[
                "starting",
                "verify_model",
                "load_model",
                "prepare_runtime",
                "bind_buffers",
                "idle",
            ][..],
            &[
                "starting",
                "verify_model",
                "open_gpu",
                "create_queues",
                "load_model",
                "upload_weights",
                "bind_model",
                "prepare_runtime",
                "bind_buffers",
                "idle",
            ],
        ] {
            let seen: Vec<u8> = order.iter().map(|stage| f.at(stage).unwrap()).collect();
            assert!(seen.is_sorted(), "{seen:?}");
            assert_eq!(seen.last(), Some(&WORKER_READY));
        }
        // No stage, filled completely, reaches into the next one.
        let spans = [
            "starting",
            "verify_model",
            "open_gpu",
            "create_queues",
            "upload_weights",
            "bind_model",
            "prepare_runtime",
            "bind_buffers",
            "idle",
        ]
        .map(span);
        for pair in spans.windows(2) {
            assert!(pair[0].0 + pair[0].1 < pair[1].0, "{pair:?}");
        }
    }

    #[test]
    #[allow(unsafe_code)]
    fn copying_the_mapped_model_chunk_by_chunk_fills_the_load_span() {
        let f = fixture();
        let file = File::open(&f.model).unwrap();
        // SAFETY: a read-only shared mapping of a file that keeps its length.
        let map = unsafe {
            rustix::mm::mmap(
                std::ptr::null_mut(),
                SIZE,
                rustix::mm::ProtFlags::READ,
                rustix::mm::MapFlags::SHARED,
                &file,
                0,
            )
            .unwrap()
        };
        let mut seen = vec![f.at("load_model").unwrap()];
        assert!(seen[0] <= 21, "{seen:?}");
        for chunk in 0..8 {
            for page in (chunk * SIZE / 8..(chunk + 1) * SIZE / 8).step_by(4096) {
                // SAFETY: page < SIZE, inside the live mapping.
                let value = unsafe { map.cast::<u8>().add(page).read_volatile() };
                assert_eq!(value, 1);
            }
            seen.push(f.at("load_model").unwrap());
        }
        // SAFETY: the exact mapping made above.
        unsafe { rustix::mm::munmap(map, SIZE).unwrap() };
        assert!(seen.is_sorted(), "{seen:?}");
        assert!((45..=55).contains(&seen[4]), "half the chunks: {seen:?}");
        assert_eq!(seen[8], 80, "{seen:?}");
    }

    #[test]
    fn reading_the_model_moves_the_checksum_and_a_finished_one_does_not_count_as_uploaded() {
        let f = fixture();
        let mut file = File::open(&f.model).unwrap();
        assert_eq!(f.at("verify_model"), Some(5));
        file.read_exact(&mut vec![0; SIZE / 2]).unwrap();
        assert_eq!(f.at("verify_model"), Some(10));
        assert_eq!(f.at("load_model"), Some(50));
        file.read_to_end(&mut Vec::new()).unwrap();
        assert_eq!(f.at("load_model"), Some(20));
    }

    #[test]
    fn missing_records_and_models_never_fail() {
        let f = fixture();
        let gone = f.root.path().join("absent");
        assert_eq!(percent(&gone, 1, &f.model, Path::new("/proc")), None);
        super::super::mark("load_model");
        assert_eq!(percent(&f.record, 1, &gone, &gone), Some(20));
        File::create(&f.record)
            .unwrap()
            .write_all(&[0; 48])
            .unwrap();
        assert_eq!(percent(&f.record, 1, &f.model, &gone), None);
    }

    #[test]
    fn one_attempt_only_rises_and_stops_at_one_hundred() {
        let progress = LoadProgress::default();
        assert_eq!(progress.percent(), 0);
        for (next, shown) in [(20, 20), (5, 20), (64, 64), (255, 100), (99, 100)] {
            progress.advance(next);
            assert_eq!(progress.percent(), shown);
        }
    }
}
