//! Original 48-byte worker progress header plus four stage durations.
//! The worker writes only its private mapping; the supervisor reads before termination.
use serde_json::{json, Value};
use std::{
    cell::RefCell,
    fs::{File, OpenOptions},
    io::{Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering},
        OnceLock,
    },
};

mod load;
mod watchdog;
pub(crate) use load::percent;
pub use load::{LoadProgress, HANDED_OVER, PREPARED, WORKER_READY};
pub(crate) use watchdog::Watchdog;

pub const STAGES: [&str; 16] = [
    "starting",
    "verify_model",
    "load_model",
    "prepare_runtime",
    "bind_buffers",
    "idle",
    "input_upload",
    "warp",
    "model_call",
    "output_read",
    "publish",
    "local_prepare",
    "open_gpu",
    "upload_weights",
    "bind_model",
    "create_queues",
];
const SIZE: usize = 48 + 4 * 8;
const TIMINGS: [&str; 4] = ["warp_ms", "write_ms", "run_ms", "read_ms"];
/// Text notes after the record: the worker's last words for the supervisor
/// (device wait diagnostics, QCOM fallback reason), bounded per worker.
const NOTES_LIMIT: u64 = 4096;
static PATH: OnceLock<PathBuf> = OnceLock::new();

fn seconds(clock: rustix::time::ClockId) -> f64 {
    let value = rustix::time::clock_gettime(clock);
    value.tv_sec as f64 + value.tv_nsec as f64 * 1e-9
}

struct Mapping {
    address: *mut std::ffi::c_void,
    generation: u64,
    frame: u64,
    timing: [u64; 4],
}
impl Mapping {
    fn open(path: &Path) -> std::io::Result<Self> {
        let file = OpenOptions::new()
            .create(true)
            .truncate(true)
            .read(true)
            .write(true)
            .open(path)?;
        file.set_len(SIZE as u64)?;
        // SAFETY: this owned fixed-size temporary file retains at least SIZE bytes throughout the
        // worker's lifetime. Only this thread writes, through aligned atomic words.
        let address = unsafe {
            rustix::mm::mmap(
                std::ptr::null_mut(),
                SIZE,
                rustix::mm::ProtFlags::READ | rustix::mm::ProtFlags::WRITE,
                rustix::mm::MapFlags::SHARED,
                &file,
                0,
            )?
        };
        Ok(Self {
            address,
            generation: 0,
            frame: 0,
            timing: [0; 4],
        })
    }
    fn mark(&mut self, stage: usize) {
        self.generation = self.generation.wrapping_add(2).max(2);
        // SAFETY: mmap is page aligned and contains SIZE / 8 initialized u64 slots;
        // all access within this process uses atomics and the mapping outlives them.
        let words =
            unsafe { std::slice::from_raw_parts(self.address.cast::<AtomicU64>(), SIZE / 8) };
        words[0].store((self.generation - 1).to_le(), Ordering::SeqCst);
        for (slot, value) in words[1..].iter().zip(
            [
                stage as u64,
                self.frame,
                seconds(rustix::time::ClockId::Monotonic).to_bits(),
                seconds(rustix::time::ClockId::ThreadCPUTime).to_bits(),
                rustix::thread::gettid().as_raw_nonzero().get() as u64,
            ]
            .into_iter()
            .chain(self.timing),
        ) {
            slot.store(value.to_le(), Ordering::SeqCst);
        }
        words[0].store(self.generation.to_le(), Ordering::SeqCst);
    }
}
impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: this is the sole owner of the original mapping and exact length.
        let _ = unsafe { rustix::mm::munmap(self.address, SIZE) };
    }
}
thread_local! { static PROGRESS: RefCell<Option<Mapping>> = const { RefCell::new(None) }; }

/// Diagnostics are optional: failure to map must never prevent inference.
pub fn initialize(path: &Path) {
    PROGRESS.with(|value| *value.borrow_mut() = Mapping::open(path).ok());
    let _ = PATH.set(path.to_path_buf());
    mark("starting");
}
/// Append one line after the record, truncated to the notes bound. Best effort.
pub fn note(text: &str) {
    if let Some(path) = PATH.get() {
        append_note(path, text);
    }
}
fn append_note(path: &Path, text: &str) {
    let Ok(mut file) = OpenOptions::new().append(true).open(path) else {
        return;
    };
    let used = file
        .metadata()
        .map_or(u64::MAX, |meta| meta.len().saturating_sub(SIZE as u64));
    let room = usize::try_from(NOTES_LIMIT.saturating_sub(used)).unwrap_or(0);
    if room < 2 {
        return;
    }
    let mut line = text.replace('\n', " ");
    let mut end = line.len().min(room - 1);
    while !line.is_char_boundary(end) {
        end -= 1;
    }
    line.truncate(end);
    line.push('\n');
    let _ = file.write_all(line.as_bytes());
}
pub fn duration(stage: &str, elapsed: std::time::Duration) {
    note(&timing_line(stage, elapsed));
}
fn timing_line(stage: &str, elapsed: std::time::Duration) -> String {
    format!("startup {stage}_ms={:.3}", elapsed.as_secs_f64() * 1000.)
}
pub(crate) fn startup_notes(path: &Path) -> Option<String> {
    let notes = read_notes(path)?;
    Some(
        notes
            .lines()
            .filter_map(|line| line.strip_prefix("startup "))
            .collect::<Vec<_>>()
            .join(" "),
    )
}
fn read_notes(path: &Path) -> Option<String> {
    let mut file = File::open(path).ok()?;
    file.seek(SeekFrom::Start(SIZE as u64)).ok()?;
    let mut bytes = Vec::new();
    file.take(NOTES_LIMIT).read_to_end(&mut bytes).ok()?;
    let text = String::from_utf8_lossy(&bytes).trim().to_string();
    (!text.is_empty()).then_some(text)
}
pub fn mark(stage: &str) {
    let Some(stage) = STAGES.iter().position(|value| *value == stage) else {
        return;
    };
    PROGRESS.with(|value| {
        if let Some(value) = value.borrow_mut().as_mut() {
            value.mark(stage);
        }
    });
}
pub(crate) fn stage_times(times: [std::time::Duration; 4]) {
    PROGRESS.with(|value| {
        if let Some(value) = value.borrow_mut().as_mut() {
            value.timing = times.map(|t| (t.as_secs_f64() * 1000.).to_bits());
        }
    });
}

pub fn next_frame() {
    PROGRESS.with(|value| {
        if let Some(value) = value.borrow_mut().as_mut() {
            value.frame = value.frame.saturating_add(1);
        }
    });
}

pub fn load_stage(stage: &str) {
    mark(stage);
    eprintln!("eGPU worker startup: {stage}");
}

fn read_record(path: &Path) -> std::io::Result<[u8; SIZE]> {
    let mut file = File::open(path)?;
    let mut first = [0; SIZE];
    let mut second = [0; SIZE];
    file.read_exact(&mut first)?;
    file.seek(SeekFrom::Start(0))?;
    file.read_exact(&mut second)?;
    if first != second {
        return Err(std::io::ErrorKind::WouldBlock.into());
    }
    Ok(first)
}

/// Only completed weight uploads can renew the ready handshake's inactivity timer.
pub(crate) fn upload_generation(path: &Path) -> Option<u64> {
    let record = read_record(path).ok()?;
    let generation = u64::from_le_bytes(record[..8].try_into().ok()?);
    let stage = usize::try_from(u64::from_le_bytes(record[8..16].try_into().ok()?)).ok()?;
    (generation != 0
        && generation.is_multiple_of(2)
        && STAGES.get(stage) == Some(&"upload_weights"))
    .then_some(generation)
}

/// Bounded, nonblocking best-effort reads, also usable with a fixture proc root.
pub fn snapshot(path: &Path, pid: u32, proc_root: &Path) -> Value {
    let mut result = json!({"pid":pid});
    if let Ok(record) = read_record(path) {
        let fields: Vec<u64> = record
            .chunks_exact(8)
            .map(|bytes| u64::from_le_bytes(bytes.try_into().unwrap()))
            .collect();
        let age = seconds(rustix::time::ClockId::Monotonic) - f64::from_bits(fields[3]);
        let stage = usize::try_from(fields[1])
            .ok()
            .and_then(|index| STAGES.get(index));
        if fields[0] != 0 && fields[0].is_multiple_of(2) && (0.0..86400.0).contains(&age) {
            if let Some(stage) = stage {
                result["stage"] = json!(stage);
                result["frame"] = json!(fields[2]);
                result["stage_age_ms"] = json!((age * 1e6).round_ties_even() / 1000.0);
                result["thread_cpu_seconds"] = json!(f64::from_bits(fields[4]));
                result["thread_id"] = json!(fields[5]);
                if fields[6..].iter().any(|v| *v != 0) {
                    for (name, bits) in TIMINGS.into_iter().zip(&fields[6..]) {
                        result[name] = json!(f64::from_bits(*bits));
                    }
                }
            }
        }
    }
    if let Some(notes) = read_notes(path) {
        result["notes"] = json!(notes);
    }
    let tid = result["thread_id"].as_u64().unwrap_or(u64::from(pid));
    let task = proc_root
        .join(pid.to_string())
        .join("task")
        .join(tid.to_string());
    for name in ["stat", "schedstat", "wchan"] {
        if let Ok(file) = File::open(task.join(name)) {
            let mut bytes = Vec::new();
            if file.take(2048).read_to_end(&mut bytes).is_ok() {
                result[name] = json!(String::from_utf8_lossy(&bytes).trim());
            }
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_shared_record_tracks_all_source_stages_and_frames() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("progress");
        initialize(&path);
        for (index, stage) in STAGES.iter().enumerate() {
            mark(stage);
            let value = snapshot(&path, std::process::id(), Path::new("/proc"));
            assert_eq!(value["stage"], *stage);
            assert_eq!(value["frame"], index as u64);
            assert!(value["stage_age_ms"].as_f64().unwrap() >= 0.0);
            assert!(value["thread_cpu_seconds"].as_f64().unwrap() >= 0.0);
            assert!(value["thread_id"].as_u64().unwrap() > 0);
            next_frame();
        }
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), SIZE);
        stage_times([73, 1, 4, 13].map(std::time::Duration::from_millis));
        mark("idle");
        let snap = snapshot(&path, std::process::id(), Path::new("/proc"));
        assert_eq!(snap["warp_ms"], 73.);
        assert_eq!(snap["read_ms"], 13.);
        assert_eq!(u64::from_le_bytes(bytes[..8].try_into().unwrap()) % 2, 0);
        // Missing/invalid diagnostic storage never stops worker execution.
        initialize(&root.path().join("absent/progress"));
        mark("model_call");
    }
    #[test]
    fn startup_durations_survive_later_stage_marks() {
        let f = tempfile::NamedTempFile::new().unwrap();
        let mut map = super::Mapping::open(f.path()).unwrap();
        for stage in [
            "verify_sha",
            "load_pkl",
            "open_gpu",
            "vram_upload",
            "qcom_warp_validate",
            "ready",
        ] {
            super::append_note(
                f.path(),
                &super::timing_line(stage, std::time::Duration::from_micros(1250)),
            );
            map.mark(5);
            assert!(super::startup_notes(f.path())
                .unwrap()
                .contains(&format!("{stage}_ms=1.250")));
        }
    }

    #[test]
    fn notes_after_the_record_reach_the_snapshot_bounded() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("progress");
        std::fs::write(&path, [0u8; SIZE]).unwrap();
        assert!(snapshot(&path, 42, root.path()).get("notes").is_none());
        append_note(
            &path,
            "QCOM pre-upload warp initialization/validation failed; using AMD warp: x",
        );
        append_note(&path, "Wait timeout: 3500 ms target=9 observed=8 SDMA RPTR=1 WPTR=1 CP RPTR=2 WPTR=3 site=synchronize\nnext");
        let notes = snapshot(&path, 42, root.path())["notes"]
            .as_str()
            .unwrap()
            .to_string();
        assert_eq!(
            notes,
            "QCOM pre-upload warp initialization/validation failed; using AMD warp: x\n\
             Wait timeout: 3500 ms target=9 observed=8 SDMA RPTR=1 WPTR=1 CP RPTR=2 WPTR=3 site=synchronize next"
        );
        for _ in 0..100 {
            append_note(&path, &"é".repeat(100));
        }
        let length = std::fs::metadata(&path).unwrap().len();
        assert!(length <= SIZE as u64 + NOTES_LIMIT, "{length}");
        // The record itself stays readable after notes are appended.
        let record = read_record(&path).unwrap();
        assert_eq!(record, [0u8; SIZE]);
        // A missing file is never created by a note.
        append_note(&root.path().join("absent"), "x");
        assert!(!root.path().join("absent").exists());
    }
    #[test]
    fn malformed_records_never_supply_a_stage_and_proc_reads_are_bounded() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("progress");
        let task = root.path().join("42/task/42");
        std::fs::create_dir_all(&task).unwrap();
        std::fs::write(task.join("stat"), "x".repeat(4096)).unwrap();
        for bytes in [vec![], vec![0; 47], vec![0; 48], vec![255; 48]] {
            std::fs::write(&path, bytes).unwrap();
            let value = snapshot(&path, 42, root.path());
            assert!(value.get("stage").is_none());
            assert_eq!(value["stat"].as_str().unwrap().len(), 2048);
        }
    }
}
