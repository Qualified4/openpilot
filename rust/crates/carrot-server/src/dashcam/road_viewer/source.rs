use super::client::{Fault, Result, LOCAL_FILE};
use openpilot_dashcam_upload::catalog::{self, SourceFile};
use rustix::fs::{self, Mode, OFlags};
use serde::{Deserialize, Serialize};
use std::{fs::File, os::unix::fs::MetadataExt, path::Path, sync::OnceLock};

const INCOMPLETE: Fault = Fault("segment_incomplete");
pub const CHANGED: Fault = Fault("file_changed");
pub const BLOCK: usize = 256 * 1024;

#[derive(Clone, Copy, Default)]
pub struct Options {
    pub front: bool,
    pub wide: bool,
}

#[derive(Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Summary {
    pub segment: String,
    pub route: String,
    pub segment_index: u32,
    pub files: Vec<SourceFile>,
    pub total_size: u64,
    pub total_size_label: String,
}

impl Summary {
    pub(super) fn refresh_size(&mut self) {
        self.total_size = self.files.iter().map(|file| file.size).sum();
        self.total_size_label = size_label(self.total_size);
    }
}

fn size_label(size: u64) -> String {
    if size < 1 << 30 {
        catalog::size_label(size)
    } else {
        format!("{:.3} GB", size as f64 / (1_u64 << 30) as f64)
    }
}

pub fn complete(root: &Path, segment: &str) -> bool {
    std::fs::symlink_metadata(root.join(segment)).is_ok_and(|info| info.is_dir())
        && catalog::segment_complete(root, segment)
}

pub fn discover(root: &Path, segment: &str, options: Options) -> Result<Summary> {
    let bad = Fault("invalid_segment");
    let route = catalog::route_name(segment);
    let index = segment
        .rsplit_once("--")
        .ok_or(bad)?
        .1
        .chars()
        .try_fold(0u32, |acc, c| {
            catalog::decimal_digit(c)
                .and_then(|digit| acc.checked_mul(10)?.checked_add(u32::from(digit)))
        })
        .filter(|index| *index <= 999_999)
        .ok_or(bad)?;
    static ROUTE: OnceLock<regex::Regex> = OnceLock::new();
    if !ROUTE
        .get_or_init(|| {
            regex::Regex::new(
                r"\A(?:[[:xdigit:]]{8}--[[:xdigit:]]{10}|\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2})\z",
            )
            .expect("Road Viewer route pattern")
        })
        .is_match(&route)
    {
        return Err(bad);
    }
    let directory = catalog::segment_dir(root, segment).map_err(|_| LOCAL_FILE)?;
    if !complete(root, segment) {
        return Err(INCOMPLETE);
    }
    let mut files = catalog::file_summary(&directory).map_err(|_| LOCAL_FILE)?;
    let disallowed = Fault("file_not_allowed");
    for file in &mut files {
        if !matches!(file.name.as_str(), "rlog.zst" | "qcamera.ts") {
            return Err(disallowed);
        }
        let meta = std::fs::symlink_metadata(directory.join(&file.name)).map_err(|_| LOCAL_FILE)?;
        if !meta.is_file() {
            return Err(disallowed);
        }
        if meta.len() != file.size {
            return Err(CHANGED);
        }
        file.size_label = size_label(file.size);
    }
    for (selected, name, kind) in [
        (options.front, "fcamera.hevc", "fcamera"),
        (options.wide, "ecamera.hevc", "ecamera"),
    ] {
        if !selected {
            continue;
        }
        match std::fs::symlink_metadata(directory.join(name)) {
            Ok(meta) if !meta.is_file() => return Err(disallowed),
            Ok(meta) if meta.len() > 0 => files.push(SourceFile {
                name: name.into(),
                kind: kind.into(),
                size: meta.len(),
                size_label: size_label(meta.len()),
            }),
            Ok(_) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(_) => return Err(LOCAL_FILE),
        }
    }
    let total_size = files
        .iter()
        .try_fold(0u64, |total, file| total.checked_add(file.size))
        .ok_or(LOCAL_FILE)?;
    Ok(Summary {
        segment: segment.into(),
        route,
        segment_index: index,
        files,
        total_size,
        total_size_label: size_label(total_size),
    })
}

#[derive(Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
pub struct Fingerprint {
    id: (u64, u64),
    pub(super) size: u64,
    modified: (i64, i64),
    changed: (i64, i64),
}

pub fn fingerprint(file: &File) -> Result<Fingerprint> {
    identity(&file.metadata().map_err(|_| LOCAL_FILE)?)
}

pub fn identity(m: &std::fs::Metadata) -> Result<Fingerprint> {
    if !m.is_file() {
        return Err(LOCAL_FILE);
    }
    Ok(Fingerprint {
        id: (m.dev(), m.ino()),
        size: m.size(),
        modified: (m.mtime(), m.mtime_nsec()),
        changed: (m.ctime(), m.ctime_nsec()),
    })
}

pub fn open(
    root: &Path,
    summary: &Summary,
    file: &SourceFile,
    expected: Option<Fingerprint>,
) -> Result<(File, Fingerprint)> {
    // Only callers with a discovered summary can open a source. Open children
    // relative to the directory descriptor and never follow replacement links.
    if !complete(root, &summary.segment) {
        return Err(INCOMPLETE);
    }
    let directory = fs::open(
        root.join(&summary.segment),
        OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .map_err(|_| LOCAL_FILE)?;
    let file_fd = fs::openat(
        &directory,
        file.name.as_str(),
        OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::NONBLOCK | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .map_err(|_| LOCAL_FILE)?;
    let source = File::from(file_fd);
    let current = fingerprint(&source)?;
    if current.size != file.size || expected.is_some_and(|original| original != current) {
        return Err(CHANGED);
    }
    Ok((source, current))
}
