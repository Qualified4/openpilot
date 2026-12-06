use super::client::{Fault, Result, LOCAL_FILE};
use openpilot_dashcam_upload::catalog::{self, SegmentReadiness, SourceFile};
use rustix::{
    fd::OwnedFd,
    fs::{self, AtFlags, FileType, Mode, OFlags},
};
use serde::{Deserialize, Serialize};
use std::{fs::File, io::Read, os::unix::fs::MetadataExt, path::Path, sync::OnceLock};

pub(super) const INCOMPLETE: Fault = Fault("segment_incomplete");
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
    #[serde(skip)]
    pub(super) stale: bool,
    #[serde(skip)]
    pub(super) checked_media: Vec<(String, Fingerprint)>,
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

fn segment(root: &Path, name: &str, can_salvage: impl Fn() -> bool) -> Result<(OwnedFd, bool)> {
    let directory = catalog::open_segment(root, name).map_err(|_| INCOMPLETE)?;
    let stale = match catalog::segment_readiness(&directory, can_salvage) {
        SegmentReadiness::Complete => false,
        SegmentReadiness::StaleIncomplete => true,
        SegmentReadiness::ActiveOrBlocked => return Err(INCOMPLETE),
    };
    Ok((directory, stale))
}

pub fn discover(
    root: &Path,
    name: &str,
    options: Options,
    can_salvage: impl Fn() -> bool,
) -> Result<Summary> {
    let bad = Fault("invalid_segment");
    let route = catalog::route_name(name);
    let index = name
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
    let (directory, stale) = segment(root, name, &can_salvage)?;
    let mut files = Vec::new();
    let mut checked_media = Vec::new();
    for (selected, filename, kind) in [
        (true, "qcamera.ts", "qcamera"),
        (true, "rlog.zst", "rlog"),
        (options.front, "fcamera.hevc", "fcamera"),
        (options.wide, "ecamera.hevc", "ecamera"),
    ] {
        if !selected {
            continue;
        }
        if stale && !can_salvage() {
            return Err(INCOMPLETE);
        }
        let mut size = match fs::statat(&directory, filename, AtFlags::SYMLINK_NOFOLLOW) {
            Ok(stat) if FileType::from_raw_mode(stat.st_mode) == FileType::RegularFile => {
                u64::try_from(stat.st_size).map_err(|_| LOCAL_FILE)?
            }
            Ok(_) => return Err(Fault("file_not_allowed")),
            Err(rustix::io::Errno::NOENT) if kind != "rlog" => continue,
            Err(_) => return Err(LOCAL_FILE),
        };
        if stale && size > 0 && kind != "rlog" {
            let (mut file, original) = open_file(&directory, filename)?;
            if original.size != size {
                return Err(CHANGED);
            }
            match filename {
                "qcamera.ts" => {
                    let mut sync = [0];
                    file.read_exact(&mut sync).map_err(|_| CHANGED)?;
                    if sync[0] != 0x47 {
                        continue;
                    }
                    size -= size % 188;
                }
                _ if !hevc_header(file)? => continue,
                _ => {}
            }
            checked_media.push((filename.into(), original));
        }
        if size > 0 {
            files.push(SourceFile {
                name: filename.into(),
                kind: kind.into(),
                size,
                size_label: size_label(size),
            });
        } else if kind == "rlog" {
            return Err(INCOMPLETE);
        }
    }
    if !stale
        && !files.iter().any(|file| file.kind == "qcamera")
        && fs::statat(&directory, "qcamera.mp4", AtFlags::SYMLINK_NOFOLLOW)
            .is_ok_and(|stat| stat.st_size > 0)
    {
        return Err(Fault("file_not_allowed"));
    }
    let total_size = files
        .iter()
        .try_fold(0u64, |total, file| total.checked_add(file.size))
        .ok_or(LOCAL_FILE)?;
    Ok(Summary {
        segment: name.into(),
        route,
        segment_index: index,
        files,
        total_size,
        total_size_label: size_label(total_size),
        stale,
        checked_media,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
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

fn open_file(directory: &OwnedFd, name: &str) -> Result<(File, Fingerprint)> {
    let fd = fs::openat(
        directory,
        name,
        OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::NONBLOCK | OFlags::CLOEXEC,
        Mode::empty(),
    )
    .map_err(|_| LOCAL_FILE)?;
    let file = File::from(fd);
    let original = fingerprint(&file)?;
    Ok((file, original))
}

pub fn open(
    root: &Path,
    summary: &Summary,
    file: &SourceFile,
    expected: Option<Fingerprint>,
    can_salvage: impl Fn() -> bool,
) -> Result<(File, Fingerprint)> {
    let (directory, stale) = segment(root, &summary.segment, &can_salvage)?;
    if stale != summary.stale {
        return Err(CHANGED);
    }
    if stale && !can_salvage() {
        return Err(INCOMPLETE);
    }
    let (source, current) = open_file(&directory, &file.name)?;
    let size = if stale && file.name == "qcamera.ts" {
        current.size - current.size % 188
    } else {
        current.size
    };
    let checked = summary
        .checked_media
        .iter()
        .find(|(name, _)| *name == file.name)
        .map(|(_, fingerprint)| *fingerprint);
    if size != file.size
        || checked.is_some_and(|original| original != current)
        || expected.is_some_and(|original| original != current)
    {
        return Err(CHANGED);
    }
    Ok((source, current))
}

fn hevc_header(file: File) -> Result<bool> {
    const SCAN: u64 = 256 * 1024;
    let mut prefix = Vec::new();
    file.take(SCAN)
        .read_to_end(&mut prefix)
        .map_err(|_| LOCAL_FILE)?;
    let mut headers = 0;
    for window in prefix.windows(6) {
        // A four-byte Annex-B start code also contains this three-byte suffix.
        if window[..3] != [0, 0, 1] || window[3] & 0x80 != 0 || window[4] & 7 == 0 {
            continue;
        }
        match (window[3] >> 1) & 0x3f {
            32 => headers |= 1,
            33 => headers |= 2,
            34 => headers |= 4,
            0..=31 => return Ok(headers == 7 && window[5] & 0x80 != 0),
            _ => {}
        }
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        os::unix::fs::symlink,
        time::{Duration, SystemTime},
    };

    const SEGMENT: &str = "2026-12-01--10-00-00--1";

    fn modified(path: &Path, time: SystemTime) {
        File::open(path).unwrap().set_modified(time).unwrap();
    }

    #[test]
    fn stale_requires_every_readiness_gate() {
        let root = tempfile::tempdir().unwrap();
        let segment = root.path().join(SEGMENT);
        let rlog = segment.join("rlog.zst");
        let lock = segment.join("rlog.lock");
        let aux = segment.join("qlog.zst");
        let before = SystemTime::now() - Duration::from_secs(121);
        let future = SystemTime::now() + Duration::from_secs(300);
        let zstd = [0x28, 0xb5, 0x2f, 0xfd];
        fs::create_dir(&segment).unwrap();
        fs::write(&rlog, zstd).unwrap();
        fs::write(&lock, []).unwrap();
        fs::write(&aux, []).unwrap();
        for path in [&rlog, &lock, &aux, &segment] {
            modified(path, before);
        }
        let discover = |runtime: super::super::RuntimeState| {
            discover(root.path(), SEGMENT, Options::default(), || {
                super::super::offroad(&runtime)
            })
        };
        let permitted = super::super::RuntimeState::default();
        assert!(discover(permitted.clone()).unwrap().stale);
        for blocked in [
            super::super::RuntimeState {
                is_onroad: true,
                ..permitted.clone()
            },
            super::super::RuntimeState {
                state_unavailable: true,
                ..permitted.clone()
            },
        ] {
            assert!(matches!(discover(blocked), Err(INCOMPLETE)));
        }
        for path in [&lock, &rlog, &aux, &segment] {
            for time in [SystemTime::now(), future] {
                modified(path, time);
                assert!(matches!(discover(permitted.clone()), Err(INCOMPLETE)));
            }
            modified(path, before);
        }
        let nested = segment.join("nested");
        fs::create_dir(&nested).unwrap();
        let nested_file = nested.join("recent");
        fs::write(&nested_file, []).unwrap();
        modified(&segment, before);
        modified(&nested, before);
        assert!(matches!(discover(permitted.clone()), Err(INCOMPLETE)));
        modified(&nested_file, before);
        assert!(discover(permitted.clone()).unwrap().stale);
        let link = segment.join("nested/link");
        symlink(&rlog, &link).unwrap();
        modified(&nested, before);
        assert!(matches!(discover(permitted.clone()), Err(INCOMPLETE)));
        fs::remove_file(link).unwrap();
        modified(&nested, before);
        for invalid in [&[][..], &[1, 2, 3, 4]] {
            fs::write(&rlog, invalid).unwrap();
            modified(&rlog, before);
            assert!(matches!(discover(permitted.clone()), Err(INCOMPLETE)));
        }
        fs::remove_file(&rlog).unwrap();
        symlink(&aux, &rlog).unwrap();
        modified(&segment, before);
        assert!(matches!(discover(permitted.clone()), Err(INCOMPLETE)));
        let moved = root.path().join("elsewhere");
        fs::rename(&segment, &moved).unwrap();
        symlink(&moved, segment).unwrap();
        assert!(matches!(discover(permitted), Err(INCOMPLETE)));
    }
}
