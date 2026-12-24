use super::{cache::Service, selectors, Failure};
use crate::{Error, Value};
use regex::Regex;
use rustix::{
    fd::{AsFd, BorrowedFd, OwnedFd},
    fs::{fstat, openat, statat, unlinkat, AtFlags, Dir, FileType, Mode, OFlags, CWD},
    io::Errno,
};
use std::{
    ffi::{CStr, CString},
    os::unix::ffi::OsStrExt,
    path::Path,
    sync::OnceLock,
    time::{SystemTime, UNIX_EPOCH},
};

pub use openpilot_dashcam_upload::catalog::ACTIVE_INCOMPLETE_WINDOW_SECS;
const MAX_TRAVERSAL_DEPTH: usize = 32;

#[derive(Debug, thiserror::Error)]
pub enum DeleteError {
    #[error("{message}")]
    Http {
        status: u16,
        code: &'static str,
        message: String,
    },
    #[error(transparent)]
    Failure(#[from] Failure),
}

impl DeleteError {
    pub(super) fn http(status: u16, code: &'static str, message: &str) -> Self {
        Self::Http {
            status,
            code,
            message: message.into(),
        }
    }
}

impl From<Error> for DeleteError {
    fn from(error: Error) -> Self {
        Self::Failure(Failure::Runtime(error))
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RuntimeState {
    pub is_onroad: bool,
    pub current_route: Option<String>,
    pub state_unavailable: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DeleteResult {
    pub route: String,
    pub deleted_segments: usize,
    pub freed_bytes: u64,
    pub storage: Option<Value>,
}

#[derive(Clone, Copy, Debug)]
struct SegmentInspection {
    bytes: u64,
    has_lock: bool,
    has_valid_rlog: bool,
    latest_mtime_ns: Option<i128>,
}

fn timestamp_ns(time: SystemTime) -> i128 {
    match time.duration_since(UNIX_EPOCH) {
        Ok(duration) => duration.as_nanos() as i128,
        Err(error) => -(error.duration().as_nanos() as i128),
    }
}

fn mtime_is_recent(mtime_ns: i128, now_ns: i128) -> bool {
    let window_ns = i128::from(ACTIVE_INCOMPLETE_WINDOW_SECS) * 1_000_000_000;
    now_ns - mtime_ns < window_ns
}

impl SegmentInspection {
    fn is_active(self, is_current_route: bool, now_ns: i128) -> bool {
        let Some(latest_ns) = self.latest_mtime_ns else {
            return true;
        };
        if latest_ns > now_ns {
            return true;
        }
        let recent = mtime_is_recent(latest_ns, now_ns);
        (recent && (self.has_lock || !self.has_valid_rlog || is_current_route))
            || (is_current_route && !self.has_valid_rlog)
    }
}

fn route_is_active(
    inspections: &[SegmentInspection],
    is_current_route: bool,
    now_ns: i128,
) -> bool {
    inspections
        .iter()
        .any(|info| info.is_active(is_current_route, now_ns))
        || (inspections.iter().any(|info| info.has_lock)
            && inspections
                .iter()
                .filter_map(|info| info.latest_mtime_ns)
                .any(|mtime| mtime_is_recent(mtime, now_ns)))
}

fn route_whitelist() -> &'static Regex {
    static PATTERN: OnceLock<Regex> = OnceLock::new();
    PATTERN.get_or_init(|| {
        Regex::new(
            r"^(?:[0-9a-fA-F]{8}--[0-9a-fA-F]{10}|[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2}(?:--[0-9a-fA-F]{1,16})?|[0-9]{8}--[0-9]{6})$",
        )
        .expect("valid openpilot route regex")
    })
}

/// Strictly validate an openpilot route name against the ASCII whitelist.
/// Rejects path traversal (`..`, `/`, `\`), NUL bytes, whitespace, Unicode digits,
/// symlinks/special dirs (`boot`, `crash`), and segment-level names (`<route>--<index>`).
pub fn validate_route_name(route: &str) -> Result<&str, DeleteError> {
    if route.is_empty()
        || !route.is_ascii()
        || route.contains('/')
        || route.contains('\\')
        || route.contains('\0')
        || route.contains("..")
        || route.chars().any(char::is_whitespace)
        || !route_whitelist().is_match(route)
    {
        return Err(DeleteError::http(
            400,
            "INVALID_ROUTE",
            "invalid route name",
        ));
    }
    Ok(route)
}

pub fn is_matching_segment_name(name: &str, route: &str) -> bool {
    let Some(rest) = name.strip_prefix(route) else {
        return false;
    };
    let Some(index) = rest.strip_prefix("--") else {
        return false;
    };
    !index.is_empty() && index.bytes().all(|b| b.is_ascii_digit())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RouteEntryMatch {
    Unrelated,
    ValidSegment,
    InvalidSegment,
}

/// Classify a directory entry name under `realdata` relative to `route` using the
/// same last-`"--"` split that catalog route grouping uses.
/// Any entry whose route prefix matches `route` but whose suffix is not pure ASCII
/// digits (e.g., Unicode digits `١` or arbitrary text) is flagged `InvalidSegment`
/// so DELETE rejects the whole route with 400 (matching GET `pages.rs`).
fn classify_route_entry(entry_bytes: &[u8], route: &str) -> RouteEntryMatch {
    let Some(split_pos) = entry_bytes.windows(2).rposition(|w| w == b"--") else {
        return RouteEntryMatch::Unrelated;
    };
    let head = &entry_bytes[..split_pos];
    if head != route.as_bytes() {
        return RouteEntryMatch::Unrelated;
    }
    let suffix = &entry_bytes[split_pos + 2..];
    if !suffix.is_empty() && suffix.iter().all(|b| b.is_ascii_digit()) {
        RouteEntryMatch::ValidSegment
    } else {
        RouteEntryMatch::InvalidSegment
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SegmentDeleteStatus {
    #[cfg(test)]
    Deletable,
    #[cfg(test)]
    Active,
    UnsafeSymlink,
    Uninspectable,
}

fn stat_mtime_ns(st: &rustix::fs::Stat) -> i128 {
    i128::from(st.st_mtime) * 1_000_000_000 + i128::from(st.st_mtime_nsec)
}

fn bump_mtime(slot: &mut Option<i128>, candidate: i128) {
    *slot = Some(match *slot {
        Some(prev) if prev >= candidate => prev,
        _ => candidate,
    });
}

fn open_dir_clone<Fd: AsFd>(dir_fd: Fd) -> Result<OwnedFd, Errno> {
    openat(
        dir_fd,
        c".",
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    )
}

fn read_dir_names<Fd: AsFd>(dir_fd: Fd) -> Result<Vec<CString>, Errno> {
    let scan_fd = open_dir_clone(dir_fd)?;
    let mut dir = Dir::new(scan_fd)?;
    let mut names = Vec::new();
    while let Some(entry) = dir.next() {
        let entry = entry?;
        let name = entry.file_name();
        let bytes = name.to_bytes();
        if bytes == b"." || bytes == b".." {
            continue;
        }
        if let Ok(owned) = CString::new(bytes) {
            names.push(owned);
        }
    }
    Ok(names)
}

#[derive(Default)]
struct InspectionAcc {
    total_bytes: u64,
    has_lock: bool,
    has_valid_rlog: bool,
    latest_mtime_ns: Option<i128>,
}

fn inspect_dir_fd_recursive<Fd: AsFd>(
    dir_fd: Fd,
    is_top_level: bool,
    depth: usize,
    reject_symlinks: bool,
    acc: &mut InspectionAcc,
) -> Result<(), DeleteError> {
    if depth > MAX_TRAVERSAL_DEPTH {
        return Err(Error::Source("segment directory nesting depth exceeded".into()).into());
    }
    // `read_dir_names` clones the fd, reads all entry names, and closes the scan fd
    // before we descend into any child directory, keeping open FDs strictly O(depth).
    let names = match read_dir_names(&dir_fd) {
        Ok(names) => names,
        Err(Errno::NOENT) => return Ok(()),
        Err(err) => {
            return Err(Error::Source(format!("readdir segment failed: {err}")).into());
        }
    };
    for name in names {
        let st = match statat(&dir_fd, name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
            Ok(st) => st,
            Err(err) => {
                return Err(Error::Source(format!("statat entry failed: {err}")).into());
            }
        };
        let file_type = FileType::from_raw_mode(st.st_mode);
        if file_type == FileType::Symlink {
            if reject_symlinks {
                return Err(DeleteError::http(
                    400,
                    "SYMLINK_REJECTED",
                    "symlink inside segment directory rejected",
                ));
            }
            continue;
        }
        let raw_bytes = name.as_bytes();
        if raw_bytes.ends_with(b".lock") {
            acc.has_lock = true;
        }
        bump_mtime(&mut acc.latest_mtime_ns, stat_mtime_ns(&st));
        if file_type == FileType::Directory {
            match openat(
                &dir_fd,
                name.as_c_str(),
                OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
                Mode::empty(),
            ) {
                Ok(child_fd) => {
                    inspect_dir_fd_recursive(&child_fd, false, depth + 1, reject_symlinks, acc)?;
                    drop(child_fd);
                }
                Err(Errno::LOOP) if reject_symlinks => {
                    return Err(DeleteError::http(
                        400,
                        "SYMLINK_REJECTED",
                        "symlink inside segment directory rejected",
                    ));
                }
                Err(Errno::NOENT) => continue,
                Err(Errno::LOOP | Errno::NOTDIR) => continue,
                Err(err) => {
                    return Err(Error::Source(format!("openat child dir failed: {err}")).into());
                }
            }
        } else if file_type == FileType::RegularFile {
            let len = u64::try_from(st.st_size).unwrap_or(0);
            acc.total_bytes = acc.total_bytes.saturating_add(len);
            if is_top_level && len > 0 {
                if let Ok(text) = std::str::from_utf8(raw_bytes) {
                    if selectors::RLOG_NAMES.contains(&text) {
                        acc.has_valid_rlog = true;
                    }
                }
            }
        }
    }
    Ok(())
}

/// Inspect a segment directory tree pinned by `seg_fd` using dirfd-relative syscalls only.
/// - Open FD usage is strictly bounded by O(depth).
/// - Includes `seg_fd`'s own mtime (so freshly created empty segment dirs are protected).
/// - Checks `*.lock` recursively at every depth.
/// - Detects valid non-empty top-level `rlog` without overwriting valid hits with empty candidates.
/// - When `reject_symlinks` is true, any symlink anywhere in the tree returns `400 SYMLINK_REJECTED`.
fn inspect_segment_fd<Fd: AsFd>(
    seg_fd: Fd,
    reject_symlinks: bool,
) -> Result<SegmentInspection, DeleteError> {
    let root_stat =
        fstat(&seg_fd).map_err(|err| Error::Source(format!("fstat segment failed: {err}")))?;
    let mut acc = InspectionAcc {
        total_bytes: 0,
        has_lock: false,
        has_valid_rlog: false,
        latest_mtime_ns: Some(stat_mtime_ns(&root_stat)),
    };
    inspect_dir_fd_recursive(&seg_fd, true, 0, reject_symlinks, &mut acc)?;
    Ok(SegmentInspection {
        bytes: acc.total_bytes,
        has_lock: acc.has_lock,
        has_valid_rlog: acc.has_valid_rlog,
        latest_mtime_ns: acc.latest_mtime_ns,
    })
}

/// Shared segment safety/activity inspection used by GET `/api/dashcam/routes` so GET
/// matches DELETE on nested `.lock`, empty segment dirs, offroad `CurrentRoute`,
/// symlinks, and unreadable/uninspectable directories.
fn inspect_segment_path(
    realdata_root: &Path,
    segment_rel: &Path,
) -> Result<SegmentInspection, SegmentDeleteStatus> {
    let Ok(root_fd) = openat(
        CWD,
        realdata_root,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    ) else {
        return Err(SegmentDeleteStatus::Uninspectable);
    };
    let Ok(seg_name) = CString::new(segment_rel.as_os_str().as_bytes()) else {
        return Err(SegmentDeleteStatus::Uninspectable);
    };
    let st = match statat(&root_fd, seg_name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
        Ok(st) => st,
        Err(_) => return Err(SegmentDeleteStatus::Uninspectable),
    };
    let kind = FileType::from_raw_mode(st.st_mode);
    if kind == FileType::Symlink {
        return Err(SegmentDeleteStatus::UnsafeSymlink);
    }
    if kind != FileType::Directory {
        return Err(SegmentDeleteStatus::Uninspectable);
    }
    let seg_fd = match openat(
        &root_fd,
        seg_name.as_c_str(),
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    ) {
        Ok(fd) => fd,
        Err(Errno::LOOP) => return Err(SegmentDeleteStatus::UnsafeSymlink),
        Err(_) => return Err(SegmentDeleteStatus::Uninspectable),
    };
    match inspect_segment_fd(&seg_fd, true) {
        Ok(info) => Ok(info),
        Err(DeleteError::Http {
            code: "SYMLINK_REJECTED",
            ..
        }) => Err(SegmentDeleteStatus::UnsafeSymlink),
        Err(_) => Err(SegmentDeleteStatus::Uninspectable),
    }
}

#[cfg(test)]
fn inspect_segment_delete_status(
    root: &Path,
    segment: &Path,
    is_current_route: bool,
    now: SystemTime,
) -> SegmentDeleteStatus {
    match inspect_segment_path(root, segment) {
        Ok(info) if info.is_active(is_current_route, timestamp_ns(now)) => {
            SegmentDeleteStatus::Active
        }
        Ok(_) => SegmentDeleteStatus::Deletable,
        Err(status) => status,
    }
}

pub(super) fn locked_segment_is_visible(root: &Path, segment: &Path, offroad: bool) -> bool {
    inspect_segment_path(root, segment).is_ok_and(|info| {
        info.has_lock && (offroad || !info.is_active(false, timestamp_ns(SystemTime::now())))
    })
}

/// Judges the entries of a delete-everything request one at a time.
/// `delete_route` refuses a whole route for one active segment; here only the
/// segments still being recorded stay.
pub(crate) struct BulkGuard {
    recent_routes: std::collections::HashSet<Vec<u8>>,
}

fn segment_route(name: &[u8]) -> Option<&[u8]> {
    let split = name.windows(2).rposition(|pair| pair == b"--")?;
    let index = &name[split + 2..];
    (!index.is_empty() && index.iter().all(u8::is_ascii_digit)).then(|| &name[..split])
}

fn inspect_entry(path: &Path) -> Result<Option<SegmentInspection>, DeleteError> {
    match openat(
        CWD,
        path,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    ) {
        // Links inside are unlinked, never followed, so they do not keep an entry.
        Ok(directory) => inspect_segment_fd(&directory, false).map(Some),
        Err(Errno::NOENT | Errno::NOTDIR | Errno::LOOP) => Ok(None),
        Err(error) => Err(Error::Source(format!("open entry failed: {error}")).into()),
    }
}

impl BulkGuard {
    pub fn scan(entries: &[std::path::PathBuf]) -> Self {
        let now = timestamp_ns(SystemTime::now());
        let recent_routes = entries
            .iter()
            .filter_map(|path| {
                let route = segment_route(path.file_name()?.as_bytes())?;
                let latest = inspect_entry(path).ok()??.latest_mtime_ns?;
                mtime_is_recent(latest, now).then(|| route.to_vec())
            })
            .collect();
        Self { recent_routes }
    }

    /// Whether `path` is still being recorded or locked. Offroad, a lock that a
    /// power cut left behind stops counting once its route is quiet for
    /// `ACTIVE_INCOMPLETE_WINDOW_SECS`, so it never blocks deletion for good.
    pub fn keeps(&self, path: &Path, state: &RuntimeState) -> Result<bool, DeleteError> {
        let Some(info) = inspect_entry(path)? else {
            return Ok(false);
        };
        let now = timestamp_ns(SystemTime::now());
        let route = path
            .file_name()
            .and_then(|name| segment_route(name.as_bytes()));
        let Some(route) = route else {
            // boot, crash and the like: never recorded as a segment.
            let recent = info
                .latest_mtime_ns
                .is_none_or(|latest| mtime_is_recent(latest, now));
            return Ok(info.has_lock && (state.is_onroad || recent));
        };
        let current =
            std::str::from_utf8(route).is_ok_and(|route| is_current_route_match(route, state));
        Ok(info.is_active(current, now)
            || (info.has_lock && (state.is_onroad || self.recent_routes.contains(route))))
    }
}

pub fn read_realdata_top_level_entries(realdata_root: &Path) -> Option<Vec<CString>> {
    let root_fd = openat(
        CWD,
        realdata_root,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .ok()?;
    read_dir_names(&root_fd).ok()
}

/// Evaluate a route's full top-level `<route>--*` candidates under `realdata_root` using
/// the EXACT same candidate classification and safety checks as `delete_route`.
/// Returns `(has_invalid_entry, is_active, unsafe_reason)`.
pub fn inspect_route_candidates_for_get(
    realdata_root: &Path,
    route: &str,
    top_level_entries: Option<&[CString]>,
    catalog_segments: &[Value],
    is_current_route: bool,
) -> (bool, bool, Option<&'static str>) {
    let Ok(root_fd) = openat(
        CWD,
        realdata_root,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    ) else {
        return (false, false, Some("uninspectable"));
    };

    let mut has_invalid_entry = false;
    let mut inspections = Vec::new();
    let mut unsafe_reason: Option<&'static str> = None;

    let owned_entries;
    let entries: &[CString] = match top_level_entries {
        Some(slice) => slice,
        None => match read_dir_names(&root_fd) {
            Ok(list) => {
                owned_entries = list;
                &owned_entries
            }
            Err(_) => return (false, false, Some("uninspectable")),
        },
    };

    let mut checked: std::collections::HashSet<Vec<u8>> = std::collections::HashSet::new();
    for entry_name in entries {
        match classify_route_entry(entry_name.as_bytes(), route) {
            RouteEntryMatch::InvalidSegment => {
                has_invalid_entry = true;
            }
            RouteEntryMatch::ValidSegment => {
                if !checked.insert(entry_name.as_bytes().to_vec()) {
                    continue;
                }
                let st = match statat(&root_fd, entry_name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
                    Ok(st) => st,
                    Err(Errno::NOENT) => continue,
                    Err(_) => {
                        unsafe_reason.get_or_insert("uninspectable");
                        continue;
                    }
                };
                let kind = FileType::from_raw_mode(st.st_mode);
                if kind == FileType::Symlink {
                    unsafe_reason = Some("symlink_rejected");
                    continue;
                }
                if kind != FileType::Directory {
                    // Matches `open_pinned_segment`: non-directory regular files are skipped.
                    continue;
                }
                match openat(
                    &root_fd,
                    entry_name.as_c_str(),
                    OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
                    Mode::empty(),
                ) {
                    Ok(seg_fd) => match inspect_segment_fd(&seg_fd, true) {
                        Ok(info) => inspections.push(info),
                        Err(DeleteError::Http {
                            code: "SYMLINK_REJECTED",
                            ..
                        }) => {
                            unsafe_reason = Some("symlink_rejected");
                        }
                        Err(_) => {
                            unsafe_reason.get_or_insert("uninspectable");
                        }
                    },
                    Err(Errno::LOOP) => {
                        unsafe_reason = Some("symlink_rejected");
                    }
                    Err(Errno::NOENT) => {}
                    Err(_) => {
                        unsafe_reason.get_or_insert("uninspectable");
                    }
                }
            }
            RouteEntryMatch::Unrelated => {}
        }
    }

    // Also inspect any catalog segments not seen in the top-level scan (e.g., race/disappearance).
    for segment in catalog_segments {
        let Ok(rel) = super::paths::value_path(segment) else {
            unsafe_reason.get_or_insert("uninspectable");
            continue;
        };
        let bytes = rel.as_os_str().as_bytes();
        if checked.contains(bytes) {
            continue;
        }
        match inspect_segment_path(realdata_root, &rel) {
            Ok(info) => inspections.push(info),
            Err(SegmentDeleteStatus::UnsafeSymlink) => unsafe_reason = Some("symlink_rejected"),
            Err(_) => {
                unsafe_reason.get_or_insert("uninspectable");
            }
        }
    }

    let is_active = route_is_active(
        &inspections,
        is_current_route,
        timestamp_ns(SystemTime::now()),
    );
    (has_invalid_entry, is_active, unsafe_reason)
}

#[cfg(test)]
fn segment_path_is_active(
    realdata_root: &Path,
    segment_rel: &Path,
    is_current_route: bool,
    now: SystemTime,
) -> bool {
    matches!(
        inspect_segment_delete_status(realdata_root, segment_rel, is_current_route, now),
        SegmentDeleteStatus::Active
    )
}

fn is_current_route_match(route: &str, state: &RuntimeState) -> bool {
    state
        .current_route
        .as_deref()
        .map(str::trim)
        .is_some_and(|active| !active.is_empty() && active == route)
}

fn check_runtime_guards(state: &RuntimeState) -> Result<(), DeleteError> {
    if state.is_onroad {
        return Err(DeleteError::http(
            409,
            "ONROAD_BLOCKED",
            "cannot delete drive logs while driving",
        ));
    }
    if state.state_unavailable {
        return Err(DeleteError::http(
            503,
            "DRIVE_STATE_UNAVAILABLE",
            "cannot verify driving state; deletion blocked",
        ));
    }
    Ok(())
}

fn dir_has_live_lock<Fd: AsFd>(dir_fd: Fd, started_ns: i128) -> Result<bool, DeleteError> {
    let names = read_dir_names(&dir_fd)
        .map_err(|err| Error::Source(format!("readdir live lock check failed: {err}")))?;
    for name in names
        .iter()
        .filter(|name| name.as_bytes().ends_with(b".lock"))
    {
        let st = match statat(&dir_fd, name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
            Ok(st) => st,
            Err(_) => return Ok(true),
        };
        if lock_is_live(&st, started_ns) {
            return Ok(true);
        }
    }
    Ok(false)
}

fn lock_is_live(st: &rustix::fs::Stat, started_ns: i128) -> bool {
    let mtime = stat_mtime_ns(st);
    mtime >= started_ns || mtime_is_recent(mtime, timestamp_ns(SystemTime::now()))
}

fn verify_live_delete_guards<Fd1: AsFd, Fd2: AsFd, F>(
    seg_fd: Fd1,
    dir_fd: Fd2,
    route: &str,
    initial_was_current: bool,
    started_ns: i128,
    read_state: &F,
) -> Result<(), DeleteError>
where
    F: Fn() -> RuntimeState,
{
    let state = read_state();
    check_runtime_guards(&state)?;
    if timestamp_ns(SystemTime::now()) < started_ns {
        return Err(DeleteError::http(
            409,
            "ACTIVE_ROUTE_BLOCKED",
            "clock moved backwards during deletion",
        ));
    }
    if !initial_was_current && is_current_route_match(route, &state) {
        return Err(DeleteError::http(
            409,
            "ACTIVE_ROUTE_BLOCKED",
            "route became active during deletion",
        ));
    }
    if dir_has_live_lock(&dir_fd, started_ns)? || dir_has_live_lock(&seg_fd, started_ns)? {
        return Err(DeleteError::http(
            409,
            "ACTIVE_ROUTE_BLOCKED",
            "lock file appeared during deletion",
        ));
    }
    Ok(())
}

/// Remove all contents of a pinned directory using ONLY `dirfd`-relative `openat(..., O_NOFOLLOW)`
/// and `unlinkat`, accumulating freed bytes for files actually unlinked.
/// - Before EVERY individual file unlink or subdirectory descent/removal, re-verifies live
///   `.lock`/`*.lock` on both `dir_fd` and `seg_fd` plus uncached driving state so a newly
///   created lock or onroad transition aborts with 409 before deleting any entry.
/// - Verifies `(st_dev, st_ino)` identity on every subdirectory before descent and again
///   right before `unlinkat(..., AT_REMOVEDIR)`.
/// - Open FD count is strictly bounded by O(depth).
fn remove_dir_contents_fd<F, H>(
    seg_fd: BorrowedFd<'_>,
    dir_fd: BorrowedFd<'_>,
    depth: usize,
    route: &str,
    initial_was_current: bool,
    started_ns: i128,
    read_state: &F,
    before_entry_delete: &H,
    freed_bytes: &mut u64,
) -> Result<(), DeleteError>
where
    F: Fn() -> RuntimeState,
    H: Fn(),
{
    if depth > MAX_TRAVERSAL_DEPTH {
        return Err(Error::Source("segment directory nesting depth exceeded".into()).into());
    }
    let names = match read_dir_names(&dir_fd) {
        Ok(names) => names,
        Err(Errno::NOENT) => return Ok(()),
        Err(err) => {
            return Err(Error::Source(format!("readdir during delete failed: {err}")).into());
        }
    };
    for name in names {
        before_entry_delete();
        verify_live_delete_guards(
            &seg_fd,
            &dir_fd,
            route,
            initial_was_current,
            started_ns,
            read_state,
        )?;
        let st = match statat(&dir_fd, name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
            Ok(st) => st,
            Err(Errno::NOENT) => continue,
            Err(err) => {
                return Err(Error::Source(format!("statat during delete failed: {err}")).into());
            }
        };
        // Recheck the target after the live scan, including a lock updated since that scan.
        if stat_mtime_ns(&st) > timestamp_ns(SystemTime::now())
            || (name.as_bytes().ends_with(b".lock") && lock_is_live(&st, started_ns))
        {
            return Err(DeleteError::http(
                409,
                "ACTIVE_ROUTE_BLOCKED",
                "entry modified during deletion",
            ));
        }
        let file_type = FileType::from_raw_mode(st.st_mode);
        if file_type == FileType::Symlink {
            return Err(DeleteError::http(
                400,
                "SYMLINK_REJECTED",
                "symlink inside segment directory rejected",
            ));
        }
        if file_type == FileType::Directory {
            let expected_id = (st.st_dev, st.st_ino);
            let child_fd = match openat(
                &dir_fd,
                name.as_c_str(),
                OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
                Mode::empty(),
            ) {
                Ok(fd) => fd,
                Err(Errno::NOENT) => continue,
                Err(Errno::LOOP) => {
                    return Err(DeleteError::http(
                        400,
                        "SYMLINK_REJECTED",
                        "symlink inside segment directory rejected",
                    ));
                }
                Err(err) => {
                    return Err(Error::Source(format!(
                        "openat child dir during delete failed: {err}"
                    ))
                    .into());
                }
            };
            let child_st = fstat(&child_fd)
                .map_err(|err| Error::Source(format!("fstat child dir failed: {err}")))?;
            if (child_st.st_dev, child_st.st_ino) != expected_id {
                return Err(DeleteError::http(
                    409,
                    "ACTIVE_ROUTE_BLOCKED",
                    "subdirectory changed concurrently",
                ));
            }
            remove_dir_contents_fd(
                seg_fd,
                child_fd.as_fd(),
                depth + 1,
                route,
                initial_was_current,
                started_ns,
                read_state,
                before_entry_delete,
                freed_bytes,
            )?;
            drop(child_fd);
            verify_live_delete_guards(
                &seg_fd,
                &dir_fd,
                route,
                initial_was_current,
                started_ns,
                read_state,
            )?;
            let recheck_st = match statat(&dir_fd, name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
                Ok(st) => st,
                Err(Errno::NOENT) => continue,
                Err(err) => {
                    return Err(
                        Error::Source(format!("statat subdir recheck failed: {err}")).into(),
                    );
                }
            };
            if FileType::from_raw_mode(recheck_st.st_mode) == FileType::Symlink {
                return Err(DeleteError::http(
                    400,
                    "SYMLINK_REJECTED",
                    "symlink inside segment directory rejected",
                ));
            }
            if (recheck_st.st_dev, recheck_st.st_ino) != expected_id {
                return Err(DeleteError::http(
                    409,
                    "ACTIVE_ROUTE_BLOCKED",
                    "subdirectory changed concurrently",
                ));
            }
            match unlinkat(&dir_fd, name.as_c_str(), AtFlags::REMOVEDIR) {
                Ok(()) | Err(Errno::NOENT) => {}
                Err(Errno::NOTEMPTY | Errno::EXIST) => {
                    return Err(DeleteError::http(
                        409,
                        "ACTIVE_ROUTE_BLOCKED",
                        "subdirectory modified concurrently during deletion",
                    ));
                }
                Err(err) => {
                    return Err(Error::Source(format!("unlinkat subdir failed: {err}")).into());
                }
            }
        } else {
            let len = if file_type == FileType::RegularFile {
                u64::try_from(st.st_size).unwrap_or(0)
            } else {
                0
            };
            match unlinkat(&dir_fd, name.as_c_str(), AtFlags::empty()) {
                Ok(()) => *freed_bytes = freed_bytes.saturating_add(len),
                Err(Errno::NOENT) => {}
                Err(err) => {
                    return Err(Error::Source(format!("unlinkat file failed: {err}")).into());
                }
            }
        }
    }
    Ok(())
}

struct CacheInvalidateGuard<'a> {
    service: &'a Service,
    armed: bool,
}

impl Drop for CacheInvalidateGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            let _ = self.service.invalidate_cache();
        }
    }
}

fn open_pinned_segment<Fd: AsFd>(
    root_fd: Fd,
    seg_name: &CStr,
) -> Result<Option<OwnedFd>, DeleteError> {
    let st = match statat(&root_fd, seg_name, AtFlags::SYMLINK_NOFOLLOW) {
        Ok(st) => st,
        Err(Errno::NOENT) => return Ok(None),
        Err(err) => {
            return Err(Error::Source(format!("statat segment failed: {err}")).into());
        }
    };
    let kind = FileType::from_raw_mode(st.st_mode);
    if kind == FileType::Symlink {
        return Err(DeleteError::http(
            400,
            "SYMLINK_REJECTED",
            "symlink segment rejected",
        ));
    }
    if kind != FileType::Directory {
        return Ok(None);
    }
    match openat(
        &root_fd,
        seg_name,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    ) {
        Ok(fd) => Ok(Some(fd)),
        Err(Errno::NOENT) => Ok(None),
        Err(Errno::LOOP) => Err(DeleteError::http(
            400,
            "SYMLINK_REJECTED",
            "symlink segment rejected",
        )),
        Err(Errno::NOTDIR) => Ok(None),
        Err(err) => Err(Error::Source(format!("openat segment failed: {err}")).into()),
    }
}

struct SegmentTarget {
    name: CString,
    dev: u64,
    ino: u64,
}

pub fn delete_route<F>(
    service: &Service,
    route: &str,
    read_state: F,
) -> Result<DeleteResult, DeleteError>
where
    F: Fn() -> RuntimeState,
{
    delete_route_with_hook(service, route, read_state, || {})
}

fn delete_route_with_hook<F, H>(
    service: &Service,
    route: &str,
    read_state: F,
    before_entry_delete: H,
) -> Result<DeleteResult, DeleteError>
where
    F: Fn() -> RuntimeState,
    H: Fn(),
{
    let route = validate_route_name(route)?;
    let _delete_guard = service
        .delete_lock
        .lock()
        .map_err(|_| Error::Source("dashcam delete lock poisoned".into()))?;

    let initial_state = read_state();
    check_runtime_guards(&initial_state)?;
    let started_ns = timestamp_ns(SystemTime::now());

    let root = service.root();
    let root_fd = match openat(
        CWD,
        root,
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
        Mode::empty(),
    ) {
        Ok(fd) => fd,
        Err(Errno::NOENT | Errno::NOTDIR) => {
            return Err(DeleteError::http(404, "ROUTE_NOT_FOUND", "route not found"));
        }
        Err(err) => {
            return Err(Error::Source(format!("open realdata root failed: {err}")).into());
        }
    };

    let root_entries = read_dir_names(&root_fd)
        .map_err(|err| Error::Source(format!("readdir realdata root failed: {err}")))?;

    let mut matched_names: Vec<CString> = Vec::new();
    for entry_name in root_entries {
        match classify_route_entry(entry_name.as_bytes(), route) {
            RouteEntryMatch::ValidSegment => matched_names.push(entry_name),
            RouteEntryMatch::InvalidSegment => {
                return Err(DeleteError::http(
                    400,
                    "INVALID_ROUTE",
                    "route contains invalid segment name",
                ));
            }
            RouteEntryMatch::Unrelated => {}
        }
    }
    matched_names.sort();

    // Pass 1: Pre-flight inspection across ALL matching segments before deleting anything.
    // Close each segment FD immediately after inspecting and record only `(name, dev, ino)`
    // so open FDs remain strictly O(depth) regardless of route segment count.
    let initial_is_current = is_current_route_match(route, &initial_state);
    let mut existing_targets: Vec<SegmentTarget> = Vec::new();
    let mut inspections = Vec::new();
    for seg_name in matched_names {
        let Some(seg_fd) = open_pinned_segment(&root_fd, seg_name.as_c_str())? else {
            continue;
        };
        let st =
            fstat(&seg_fd).map_err(|err| Error::Source(format!("fstat segment failed: {err}")))?;
        let info = inspect_segment_fd(&seg_fd, true)?;
        drop(seg_fd);
        let _ = info.bytes;
        inspections.push(info);
        existing_targets.push(SegmentTarget {
            name: seg_name,
            dev: st.st_dev,
            ino: st.st_ino,
        });
    }

    if route_is_active(
        &inspections,
        initial_is_current,
        timestamp_ns(SystemTime::now()),
    ) {
        return Err(DeleteError::http(
            409,
            "ACTIVE_ROUTE_BLOCKED",
            "cannot delete currently recording route",
        ));
    }

    if existing_targets.is_empty() {
        return Err(DeleteError::http(404, "ROUTE_NOT_FOUND", "route not found"));
    }

    // Arm cache invalidation guard so ANY exit path (success, 409 mid-delete, partial error)
    // invalidates cached route/size state.
    let mut cache_guard = CacheInvalidateGuard {
        service,
        armed: true,
    };

    // Pass 2: Per-segment guarded deletion opening one segment FD at a time (O(depth) FDs).
    let mut deleted_segments = 0_usize;
    let mut freed_bytes = 0_u64;
    for target in existing_targets {
        // Re-verify uncached runtime driving state immediately before EACH segment.
        let current_state = read_state();
        check_runtime_guards(&current_state)?;

        let Some(seg_fd) = open_pinned_segment(&root_fd, target.name.as_c_str())? else {
            continue;
        };
        let pinned_stat = fstat(&seg_fd)
            .map_err(|err| Error::Source(format!("fstat pinned segment failed: {err}")))?;
        if pinned_stat.st_dev != target.dev || pinned_stat.st_ino != target.ino {
            return Err(DeleteError::http(
                409,
                "ACTIVE_ROUTE_BLOCKED",
                "segment directory changed concurrently",
            ));
        }

        let seg_info = inspect_segment_fd(&seg_fd, true)?;
        if seg_info.is_active(
            is_current_route_match(route, &current_state),
            timestamp_ns(SystemTime::now()),
        ) {
            return Err(DeleteError::http(
                409,
                "ACTIVE_ROUTE_BLOCKED",
                "cannot delete currently recording route",
            ));
        }

        let mut seg_freed = 0_u64;
        remove_dir_contents_fd(
            seg_fd.as_fd(),
            seg_fd.as_fd(),
            0,
            route,
            initial_is_current,
            started_ns,
            &read_state,
            &before_entry_delete,
            &mut seg_freed,
        )?;
        drop(seg_fd);

        // Re-verify uncached driving state and `(dev, ino)` immediately before final `unlinkat(..., AT_REMOVEDIR)`.
        check_runtime_guards(&read_state())?;
        let final_stat = match statat(&root_fd, target.name.as_c_str(), AtFlags::SYMLINK_NOFOLLOW) {
            Ok(st) => st,
            Err(Errno::NOENT) => {
                freed_bytes = freed_bytes.saturating_add(seg_freed);
                continue;
            }
            Err(err) => {
                return Err(Error::Source(format!("statat final recheck failed: {err}")).into());
            }
        };
        if FileType::from_raw_mode(final_stat.st_mode) == FileType::Symlink {
            return Err(DeleteError::http(
                400,
                "SYMLINK_REJECTED",
                "symlink segment rejected",
            ));
        }
        if final_stat.st_dev != target.dev || final_stat.st_ino != target.ino {
            return Err(DeleteError::http(
                409,
                "ACTIVE_ROUTE_BLOCKED",
                "segment directory changed concurrently",
            ));
        }

        match unlinkat(&root_fd, target.name.as_c_str(), AtFlags::REMOVEDIR) {
            Ok(()) => {
                deleted_segments += 1;
                freed_bytes = freed_bytes.saturating_add(seg_freed);
            }
            Err(Errno::NOENT) => {
                // Concurrently removed by deleter; count bytes we actually unlinked.
                freed_bytes = freed_bytes.saturating_add(seg_freed);
            }
            Err(Errno::NOTEMPTY | Errno::EXIST) => {
                return Err(DeleteError::http(
                    409,
                    "ACTIVE_ROUTE_BLOCKED",
                    "segment directory modified concurrently during deletion",
                ));
            }
            Err(err) => {
                return Err(Error::Source(format!("unlinkat segment dir failed: {err}")).into());
            }
        }
    }

    cache_guard.armed = false;
    service.invalidate_cache()?;
    let storage = service.storage_info();

    Ok(DeleteResult {
        route: route.to_owned(),
        deleted_segments,
        freed_bytes,
        storage,
    })
}

pub fn delete_payload(result: DeleteResult) -> Value {
    Value::object([
        ("ok", Value::Bool(true)),
        ("route", Value::text(&result.route)),
        ("deletedSegments", Value::integer(result.deleted_segments)),
        ("freedBytes", Value::integer(result.freed_bytes)),
        ("storage", result.storage.unwrap_or(Value::Null)),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::symlink;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicUsize, Ordering};

    fn make_segment(root: &Path, name: &str, rlog_bytes: &[u8], video_bytes: &[u8]) -> PathBuf {
        let dir = root.join(name);
        fs::create_dir(&dir).unwrap();
        if !rlog_bytes.is_empty() {
            fs::write(dir.join("rlog.zst"), rlog_bytes).unwrap();
        }
        if !video_bytes.is_empty() {
            fs::write(dir.join("qcamera.ts"), video_bytes).unwrap();
        }
        dir
    }

    use std::time::Duration;

    fn set_old_mtime(path: &Path, age_secs: u64) {
        let old = SystemTime::now() - Duration::from_secs(age_secs);
        let times = fs::FileTimes::new().set_accessed(old).set_modified(old);
        if path.is_dir() {
            if let Ok(entries) = fs::read_dir(path) {
                for entry in entries.flatten() {
                    set_old_mtime(&entry.path(), age_secs);
                }
            }
        }
        if let Ok(file) = fs::File::open(path) {
            let _ = file.set_times(times);
        }
    }

    #[test]
    fn whitelist_accepts_valid_openpilot_routes_and_rejects_traversal_and_unicode_digits() {
        assert!(validate_route_name("0000042a--0123456789").is_ok());
        assert!(validate_route_name("0000000d--c4ed939d0d").is_ok());
        assert!(validate_route_name("2026-12-04--10-20-30").is_ok());
        assert!(validate_route_name("2026-12-04--10-20-30--abcdef12").is_ok());
        assert!(validate_route_name("20261204--102030").is_ok());

        for bad in [
            "",
            ".",
            "..",
            "../0000042a--0123456789",
            "0000042a--0123456789/..",
            "0000042a--0123456789\\0",
            "0000042a--0123456789--0",
            "boot",
            "crash",
            "0000042a--0123456789\0",
            " 0000042a--0123456789",
            "arbitrary-folder",
            "٢٠٢٦-١٢-٠٤--١٠-٢٠-٣٠",
        ] {
            let err = validate_route_name(bad).unwrap_err();
            match err {
                DeleteError::Http { status, code, .. } => {
                    assert_eq!(status, 400, "route={bad:?}");
                    assert_eq!(code, "INVALID_ROUTE", "route={bad:?}");
                }
                other => panic!("expected 400 for {bad:?}, got {other:?}"),
            }
        }
    }

    #[test]
    fn normal_delete_removes_all_route_segments_and_reports_freed_bytes() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let other = "0000042b--abcdef1234";
        make_segment(&root, &format!("{route}--0"), &[1; 1024], &[2; 2048]);
        make_segment(&root, &format!("{route}--1"), &[3; 512], &[4; 4096]);
        make_segment(&root, &format!("{other}--0"), &[5; 256], &[6; 256]);

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        assert_eq!(service.cached_routes().unwrap().len(), 2);

        let result = delete_route(&service, route, RuntimeState::default).unwrap();
        assert_eq!(result.route, route);
        assert_eq!(result.deleted_segments, 2);
        assert_eq!(result.freed_bytes, 1024 + 2048 + 512 + 4096);
        assert!(result.storage.is_some());
        assert!(!root.join(format!("{route}--0")).exists());
        assert!(!root.join(format!("{route}--1")).exists());
        assert!(root.join(format!("{other}--0")).exists());
        assert_eq!(service.cached_routes().unwrap().len(), 1);
    }

    #[test]
    fn onroad_and_unavailable_state_block_deletion_fail_closed() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        make_segment(&root, &format!("{route}--0"), b"log", b"vid");

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let err = delete_route(&service, route, || RuntimeState {
            is_onroad: true,
            current_route: None,
            state_unavailable: false,
        })
        .unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ONROAD_BLOCKED",
                ..
            }
        ));

        let err = delete_route(&service, route, || RuntimeState {
            is_onroad: false,
            current_route: None,
            state_unavailable: true,
        })
        .unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 503,
                code: "DRIVE_STATE_UNAVAILABLE",
                ..
            }
        ));
        assert!(root.join(format!("{route}--0")).exists());
    }

    #[test]
    fn offroad_current_route_blocks_while_recent_and_allows_once_settled() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let seg0 = make_segment(&root, &format!("{route}--0"), b"log", b"vid");
        let seg1 = make_segment(&root, &format!("{route}--1"), b"log", b"vid");

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let state = || RuntimeState {
            is_onroad: false,
            current_route: Some(route.into()),
            state_unavailable: false,
        };

        // Recently modified CurrentRoute -> 409
        let err = delete_route(&service, route, state).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ACTIVE_ROUTE_BLOCKED",
                ..
            }
        ));

        // Age both segments past active window -> settled offroad CurrentRoute is deletable
        set_old_mtime(&seg0, 300);
        set_old_mtime(&seg1, 300);
        let res = delete_route(&service, route, state).unwrap();
        assert_eq!(res.deleted_segments, 2);
        assert!(!seg0.exists());
        assert!(!seg1.exists());
    }

    #[test]
    fn freshly_created_empty_segment_and_nested_lock_block_deletion_with_409() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let seg0 = make_segment(&root, &format!("{route}--0"), b"log", b"vid");
        // Empty brand-new segment dir (loggerd mkdir before writing lock/rlog)
        let seg1 = root.join(format!("{route}--1"));
        fs::create_dir(&seg1).unwrap();

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        assert!(segment_path_is_active(
            &root,
            Path::new(&format!("{route}--1")),
            false,
            SystemTime::now()
        ));
        let err = delete_route(&service, route, RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ACTIVE_ROUTE_BLOCKED",
                ..
            }
        ));

        // Remove empty seg1, add nested .lock inside completed seg0 -> BOTH GET helper & DELETE block
        fs::remove_dir(&seg1).unwrap();
        fs::create_dir(seg0.join("nested")).unwrap();
        fs::write(seg0.join("nested/cam.lock"), b"").unwrap();
        assert!(segment_path_is_active(
            &root,
            Path::new(&format!("{route}--0")),
            false,
            SystemTime::now()
        ));
        let err = delete_route(&service, route, RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ACTIVE_ROUTE_BLOCKED",
                ..
            }
        ));
    }

    #[test]
    fn multiple_rlog_candidates_do_not_mask_valid_log() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let seg0 = make_segment(&root, &format!("{route}--0"), b"valid-rlog", b"vid");
        // Empty fallback rlog alongside valid rlog.zst
        fs::write(seg0.join("rlog"), b"").unwrap();
        fs::write(seg0.join("rlog.bz2"), b"").unwrap();
        assert!(selectors::segment_dir_is_complete(&seg0));
        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let res = delete_route(&service, route, RuntimeState::default).unwrap();
        assert_eq!(res.deleted_segments, 1);
    }

    #[test]
    fn mid_delete_onroad_transition_stops_remaining_segments_and_invalidates_cache() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        make_segment(&root, &format!("{route}--0"), b"log0", b"vid0");
        make_segment(&root, &format!("{route}--1"), b"log1", b"vid1");

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        assert_eq!(service.cached_routes().unwrap().len(), 1);
        let seg0_path = root.join(format!("{route}--0"));
        let err = delete_route(&service, route, || {
            // Transition to onroad immediately once seg0 has been removed, before seg1 is deleted.
            RuntimeState {
                is_onroad: !seg0_path.exists(),
                current_route: None,
                state_unavailable: false,
            }
        })
        .unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ONROAD_BLOCKED",
                ..
            }
        ));
        assert!(!root.join(format!("{route}--0")).exists());
        assert!(root.join(format!("{route}--1")).exists());
        // Cache must have been invalidated even on partial error!
        let routes = service.cached_routes().unwrap();
        assert_eq!(routes.len(), 1);
        assert_eq!(routes[0].get("segmentCount").int().unwrap(), 1.into());
    }

    #[test]
    fn symlink_segment_and_nested_symlink_rejected_with_400() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        let outside = temp.path().join("outside");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&outside).unwrap();
        fs::write(outside.join("secret.txt"), b"keep").unwrap();

        let route = "0000042a--0123456789";
        make_segment(&root, &format!("{route}--0"), b"log", b"vid");
        symlink(&outside, root.join(format!("{route}--1"))).unwrap();

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let err = delete_route(&service, route, RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 400,
                code: "SYMLINK_REJECTED",
                ..
            }
        ));
        assert!(root.join(format!("{route}--0")).exists());
        assert!(outside.join("secret.txt").exists());

        fs::remove_file(root.join(format!("{route}--1"))).unwrap();
        symlink(&outside, root.join(format!("{route}--0/escape"))).unwrap();
        let err = delete_route(&service, route, RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 400,
                code: "SYMLINK_REJECTED",
                ..
            }
        ));
        assert!(outside.join("secret.txt").exists());
    }

    #[test]
    fn missing_route_returns_404() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let service = Service::for_test(root, temp.path().join("read.json"), None, None);
        let err =
            delete_route(&service, "0000042a--0123456789", RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 404,
                code: "ROUTE_NOT_FOUND",
                ..
            }
        ));
    }

    #[test]
    fn segment_size_cache_respects_bound_and_shrinks_on_invalidate() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let route = "0000042a--0123456789";
        for i in 0..(super::super::catalog::MAX_CACHED_SEGMENTS + 16) {
            let name = format!("{route}--{i}");
            let dir = root.join(&name);
            fs::create_dir(&dir).unwrap();
            fs::write(dir.join("rlog.zst"), b"x").unwrap();
            let _ = service.catalog.segment_size(&Value::text(&name)).unwrap();
        }
        assert!(service.catalog.cached_size_count() <= super::super::catalog::MAX_CACHED_SEGMENTS);
        service.catalog.invalidate().unwrap();
        assert_eq!(service.catalog.cached_size_count(), 0);
        assert_eq!(service.catalog.cached_size_capacity(), 0);
    }

    fn count_open_fds() -> usize {
        fs::read_dir("/proc/self/fd")
            .map(|rd| rd.count())
            .unwrap_or(0)
    }

    #[test]
    fn large_200_segment_route_deletes_with_bounded_open_fds() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        for i in 0..200 {
            let seg = make_segment(&root, &format!("{route}--{i}"), b"log", b"vid");
            let sub = seg.join("meta");
            fs::create_dir(&sub).unwrap();
            fs::write(sub.join("info.txt"), b"ok").unwrap();
        }
        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let baseline = count_open_fds();
        let peak = AtomicUsize::new(baseline);
        let res = delete_route(&service, route, || {
            let cur = count_open_fds();
            peak.fetch_max(cur, Ordering::SeqCst);
            RuntimeState::default()
        })
        .unwrap();
        assert_eq!(res.deleted_segments, 200);
        let after = count_open_fds();
        let max_delta = peak.load(Ordering::SeqCst).saturating_sub(baseline);
        // Must be O(depth) (well below 200 simultaneous FDs; in practice <= 8 even under parallel tests).
        assert!(
            max_delta < 32,
            "expected O(depth) open FDs during 200-segment delete, got delta={max_delta} (baseline={baseline}, after={after})"
        );
        assert_eq!(fs::read_dir(&root).unwrap().count(), 0);
    }

    #[test]
    fn mixed_ascii_and_non_ascii_suffix_segments_reject_entire_route_with_400() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let valid_seg = make_segment(&root, &format!("{route}--0"), b"log", b"vid");
        let non_ascii_seg = make_segment(&root, &format!("{route}--١"), b"log", b"vid");

        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let err = delete_route(&service, route, RuntimeState::default).unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 400,
                code: "INVALID_ROUTE",
                ..
            }
        ));
        // Zero partial deletion
        assert!(valid_seg.exists());
        assert!(non_ascii_seg.exists());

        // Separate longer valid route with same date prefix must NOT block deleting shorter route
        let short_route = "2026-12-04--10-20-30";
        let long_route = "2026-12-04--10-20-30--abcdef12";
        make_segment(&root, &format!("{short_route}--0"), b"log", b"vid");
        let long_seg = make_segment(&root, &format!("{long_route}--0"), b"log", b"vid");
        let res = delete_route(&service, short_route, RuntimeState::default).unwrap();
        assert_eq!(res.deleted_segments, 1);
        assert!(long_seg.exists());
    }

    #[test]
    fn symlink_and_newly_appeared_lock_detected_strictly() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        let outside = temp.path().join("outside");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&outside).unwrap();

        let route = "0000042a--0123456789";
        let seg0 = make_segment(&root, &format!("{route}--0"), b"log", b"vid");
        symlink(&outside, seg0.join("escape")).unwrap();
        assert_eq!(
            inspect_segment_delete_status(
                &root,
                Path::new(&format!("{route}--0")),
                false,
                SystemTime::now(),
            ),
            SegmentDeleteStatus::UnsafeSymlink
        );
        assert_eq!(
            inspect_segment_delete_status(
                &root,
                Path::new("0000042a--0123456789--missing"),
                false,
                SystemTime::now(),
            ),
            SegmentDeleteStatus::Uninspectable
        );

        // Newly appeared .lock inside directory aborts remove_dir_contents_fd with 409
        let seg1 = make_segment(&root, &format!("{route}--1"), b"log", b"vid");
        fs::write(seg1.join("rlog.lock"), b"").unwrap();
        let dir_fd = openat(
            CWD,
            &seg1,
            OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
            Mode::empty(),
        )
        .unwrap();
        let mut freed = 0_u64;
        let err = remove_dir_contents_fd(
            dir_fd.as_fd(),
            dir_fd.as_fd(),
            0,
            route,
            false,
            timestamp_ns(SystemTime::now()),
            &RuntimeState::default,
            &|| {},
            &mut freed,
        )
        .unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ACTIVE_ROUTE_BLOCKED",
                ..
            }
        ));
        assert!(seg1.join("rlog.zst").exists());
    }

    #[test]
    fn lock_and_onroad_appearing_after_readdir_before_first_unlink_preserve_all_files() {
        use std::sync::atomic::AtomicBool;
        for (lock_filename, stale_at_start) in [
            (".lock", false),
            ("fcamera.hevc.lock", false),
            ("rlog.lock", true),
        ] {
            let temp = tempfile::tempdir().unwrap();
            let root = temp.path().join("realdata");
            fs::create_dir(&root).unwrap();
            let route = "0000042a--0123456789";
            let seg0 = make_segment(
                &root,
                &format!("{route}--0"),
                b"important-rlog",
                b"important-vid",
            );
            let service =
                Service::for_test(root.clone(), temp.path().join("read.json"), None, None);

            let lock_path = seg0.join(lock_filename);
            if stale_at_start {
                fs::write(&lock_path, b"").unwrap();
                set_old_mtime(&seg0, 3 * 60 * 60);
            }
            let injected = AtomicBool::new(false);
            let err = delete_route_with_hook(&service, route, RuntimeState::default, || {
                if !injected.swap(true, Ordering::SeqCst) {
                    fs::write(&lock_path, b"new").unwrap();
                }
            })
            .unwrap_err();
            assert!(
                matches!(
                    err,
                    DeleteError::Http {
                        status: 409,
                        code: "ACTIVE_ROUTE_BLOCKED",
                        ..
                    }
                ),
                "lock={lock_filename}, err={err:?}"
            );
            // Zero files deleted! Both log and video preserved intact.
            assert_eq!(fs::read(&lock_path).unwrap(), b"new");
            assert!(
                seg0.join("rlog.zst").exists(),
                "rlog deleted for {lock_filename}"
            );
            assert!(
                seg0.join("qcamera.ts").exists(),
                "qcamera deleted for {lock_filename}"
            );
        }

        // Also verify mid-loop onroad transition right after readdir preserves all files (0 deleted).
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("realdata");
        fs::create_dir(&root).unwrap();
        let route = "0000042a--0123456789";
        let seg0 = make_segment(
            &root,
            &format!("{route}--0"),
            b"important-rlog",
            b"important-vid",
        );
        let service = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);

        let now_onroad = AtomicBool::new(false);
        let err = delete_route_with_hook(
            &service,
            route,
            || RuntimeState {
                is_onroad: now_onroad.load(Ordering::SeqCst),
                current_route: None,
                state_unavailable: false,
            },
            || {
                now_onroad.store(true, Ordering::SeqCst);
            },
        )
        .unwrap_err();
        assert!(matches!(
            err,
            DeleteError::Http {
                status: 409,
                code: "ONROAD_BLOCKED",
                ..
            }
        ));
        assert!(seg0.join("rlog.zst").exists());
        assert!(seg0.join("qcamera.ts").exists());
    }
}
