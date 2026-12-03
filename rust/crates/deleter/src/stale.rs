//! A logger creates each segment exactly once. A later route counter, old
//! contents and no live writer together distinguish abandoned from active locks.
use super::{Deleter, Error};
use rustix::fs::{open, openat, unlinkat, AtFlags, Mode, OFlags};
use std::{
    ffi::{OsStr, OsString},
    fs, io,
    os::{fd::AsRawFd, unix::fs::MetadataExt},
    path::{Path, PathBuf},
    time::{Duration, SystemTime},
};

fn segment(name: &OsStr) -> Option<(&str, u32)> {
    let (route, part) = name.to_str()?.rsplit_once("--")?;
    let (counter, nonce) = route.split_once("--")?;
    if counter.len() != 8
        || nonce.len() != 10
        || !counter
            .bytes()
            .chain(nonce.bytes())
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
    {
        return None;
    }
    let index = part.parse::<u32>().ok()?;
    (index <= i32::MAX as u32 && part == index.to_string()).then_some((route, index))
}

fn stale_files(path: &Path, now: SystemTime) -> io::Result<Option<Vec<OsString>>> {
    let mut files = Vec::new();
    let mut locked = false;
    for entry in fs::read_dir(path)? {
        let entry = entry?;
        let metadata = entry.metadata()?;
        if !metadata.is_file()
            || metadata.nlink() != 1
            || now.duration_since(metadata.modified()?).unwrap_or_default()
                < Duration::from_secs(600)
        {
            return Ok(None);
        }
        let name = entry.file_name();
        locked |= name.as_encoded_bytes().ends_with(b".lock");
        files.push(name);
    }
    Ok(locked.then_some(files))
}

fn logger_uses(path: &Path, proc_root: &Path) -> io::Result<bool> {
    for process in fs::read_dir(proc_root)? {
        let process = process?;
        if !process
            .file_name()
            .as_encoded_bytes()
            .iter()
            .all(u8::is_ascii_digit)
        {
            continue;
        }
        // Linux comm truncates executable names at TASK_COMM_LEN - 1.
        let dir = process.path();
        let scan = || -> io::Result<bool> {
            let comm = fs::read(dir.join("comm"))?;
            if comm.trim_ascii_end() != &b"openpilot-loggerd"[..15]
                && comm.trim_ascii_end() != b"openpilot-loggerd"
            {
                return Ok(false);
            }
            for fd in fs::read_dir(dir.join("fd"))? {
                match fs::read_link(fd?.path()) {
                    Ok(target) if target.starts_with(path) => return Ok(true),
                    Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
                    _ => {}
                }
            }
            Ok(false)
        };
        match scan() {
            Err(e) if e.kind() == io::ErrorKind::NotFound && !dir.exists() => continue,
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(e) => return Err(e),
        }
    }
    Ok(false)
}

impl Deleter {
    pub(super) fn reclaim_stale(
        &self,
        directories: &[OsString],
        proc_root: &Path,
        skipped: &mut std::collections::HashSet<OsString>,
    ) -> Result<Option<OsString>, Error> {
        let Some((latest_name, latest)) = directories
            .iter()
            .rev()
            .find_map(|name| Some((name, segment(name)?.0)))
        else {
            return Ok(None);
        };
        // Keep all destructive lookups under this exact root even if its path moves.
        let flags = OFlags::RDONLY | OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC;
        let root_fd = open(&self.root, flags, Mode::empty()).map_err(io::Error::from)?;
        let root = PathBuf::from(format!("/proc/self/fd/{}", root_fd.as_raw_fd()));
        let now = SystemTime::now();
        for name in directories {
            let Some((route, index)) = segment(name) else {
                continue;
            };
            if route[..8] >= latest[..8] {
                continue;
            }
            let reclaim = || -> Result<bool, Error> {
                let segment_fd =
                    openat(&root_fd, name, flags, Mode::empty()).map_err(io::Error::from)?;
                let pinned = PathBuf::from(format!("/proc/self/fd/{}", segment_fd.as_raw_fd()));
                let before = fs::metadata(&pinned)?;
                let Some(mut files) = stale_files(&pinned, now)? else {
                    return Ok(false);
                };
                if logger_uses(&pinned.canonicalize()?, proc_root).map_err(Error::Ownership)? {
                    return Ok(false);
                }
                // A new bookmark protects this segment and the two preceding it.
                let mut preserved = false;
                for n in index..=index + 2 {
                    match Self::has_preserve(&root.join(format!("{route}--{n}"))) {
                        Ok(marked) => preserved |= marked,
                        Err(Error::Io(e)) if e.kind() == io::ErrorKind::NotFound => {}
                        Err(e) => return Err(e),
                    }
                }
                let current = fs::symlink_metadata(root.join(name))?;
                if preserved
                    || !current.is_dir()
                    || (current.dev(), current.ino()) != (before.dev(), before.ino())
                {
                    return Ok(false);
                }
                if !fs::symlink_metadata(root.join(latest_name))?.is_dir() {
                    return Ok(false);
                }
                // Unlink payloads before any lock. An interrupted removal must
                // never briefly publish a partial rlog to the dashcam or uploader.
                files.sort_by_key(|file| file.as_encoded_bytes().ends_with(b".lock"));
                for file in files {
                    unlinkat(&segment_fd, &file, AtFlags::empty()).map_err(io::Error::from)?;
                }
                unlinkat(&root_fd, name, AtFlags::REMOVEDIR).map_err(io::Error::from)?;
                Ok(true)
            };
            match reclaim() {
                Ok(true) => {}
                Ok(false) => continue,
                Err(error @ Error::Ownership(_)) => return Err(error),
                Err(error) => {
                    skipped.insert(name.clone());
                    eprintln!(
                        "deleter: skipping {}: {error}",
                        self.root.join(name).display()
                    );
                    continue;
                }
            }
            eprintln!(
                "deleter: reclaimed stale locked segment {}",
                self.root.join(name).display()
            );
            return Ok(Some(name.clone()));
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    const PAST: &str = "0000042a--0123456789--0";
    const LATEST: &str = "0000049f--0123456789--0";

    fn make(root: &Path, name: &str, locked: bool) -> std::path::PathBuf {
        let path = root.join(name);
        fs::create_dir(&path).unwrap();
        for file in [
            "rlog.zst",
            if locked { "rlog.lock" } else { "fcamera.hevc" },
        ] {
            let file = fs::File::create(path.join(file)).unwrap();
            file.set_len(1024).unwrap();
            file.set_modified(SystemTime::now() - Duration::from_secs(610))
                .unwrap();
        }
        path
    }

    fn reclaim(root: &Path, proc_root: &Path) -> Option<OsString> {
        let deleter = Deleter::new(root);
        deleter
            .reclaim_stale(&deleter.directories(), proc_root, &mut Default::default())
            .unwrap()
    }

    #[test]
    fn pressure_reclaims_101_old_locks_before_completed_video() {
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        let latest = make(root, LATEST, false);
        let active = make(root, "0000049f--0123456789--1", true);
        let bookmark = make(root, "00000001--0123456789--2", true);
        let prior = make(root, "00000001--0123456789--0", true);
        rustix::fs::setxattr(
            &bookmark,
            "user.preserve",
            b"1",
            rustix::fs::XattrFlags::empty(),
        )
        .unwrap();
        for i in (0..101).rev() {
            make(root, &format!("0000042a--0123456789--{i}"), true);
        }
        let mut deleter = Deleter::new(root);
        for i in 0..101 {
            let expected = format!("0000042a--0123456789--{i}");
            assert_eq!(
                deleter
                    .cycle(super::super::MIN_BYTES, 23.0)
                    .unwrap()
                    .deleted,
                Some(expected.clone().into())
            );
            assert!(!root.join(expected).exists());
        }
        assert!(latest.join("fcamera.hevc").is_file());
        for path in [active, bookmark, prior] {
            assert!(path.join("rlog.lock").is_file());
        }
    }

    #[test]
    fn inaccessible_candidate_does_not_block_the_next_stale_lock() {
        let root = tempfile::tempdir().unwrap();
        let target = make(root.path(), "00000001--0123456789--0", true);
        make(root.path(), PAST, true);
        make(root.path(), LATEST, false);
        let deleter = Deleter::new(root.path());
        let listed = deleter.directories();
        // Replace the first directory after enumeration. O_NOFOLLOW fails even as root.
        let moved = root.path().join("moved");
        fs::rename(&target, &moved).unwrap();
        symlink(&moved, &target).unwrap();
        assert_eq!(
            deleter
                .reclaim_stale(&listed, Path::new("/proc"), &mut Default::default())
                .unwrap(),
            Some(PAST.into())
        );
        assert!(moved.join("rlog.lock").is_file());
        assert!(!root.path().join(PAST).exists());
    }

    #[test]
    fn third_consecutive_ownership_error_allows_normal_cleanup() {
        let root = tempfile::tempdir().unwrap();
        let proc = root.path().join("missing-proc");
        let locked = make(root.path(), PAST, true);
        let video = make(root.path(), LATEST, false);
        fs::write(video.join("fcamera.hevc"), [0; 8192]).unwrap();
        let mut deleter = Deleter::new(root.path());
        for _ in 0..2 {
            assert!(deleter
                .cycle_with_proc(0, 0., &proc)
                .unwrap()
                .deleted
                .is_none());
            assert!(video.join("fcamera.hevc").is_file());
        }
        assert_eq!(
            deleter.cycle_with_proc(0, 0., &proc).unwrap().deleted,
            Some(LATEST.into())
        );
        assert!(!video.join("fcamera.hevc").exists());
        assert!(video.join("rlog.zst").is_file());
        assert_eq!(
            deleter.cycle_with_proc(0, 0., &proc).unwrap().deleted,
            Some(LATEST.into())
        );
        assert!(!video.exists());
        assert!(locked.join("rlog.lock").is_file());
    }

    #[test]
    fn age_checks_every_payload_and_lock_at_600_seconds() {
        let root = tempfile::tempdir().unwrap();
        let old = make(root.path(), PAST, true);
        let now = SystemTime::now();
        for name in ["rlog.zst", "rlog.lock"] {
            let file = fs::File::open(old.join(name)).unwrap();
            file.set_modified(now - Duration::from_secs(599)).unwrap();
            assert!(stale_files(&old, now).unwrap().is_none());
            file.set_modified(now - Duration::from_secs(600)).unwrap();
            assert!(stale_files(&old, now).unwrap().is_some());
        }
    }

    #[test]
    fn open_logger_descriptor_protects_old_segment_until_close() {
        let root = tempfile::tempdir().unwrap();
        let old = make(root.path(), PAST, true);
        make(root.path(), LATEST, false);
        // cat holds a writable descriptor until its stdin closes. Running it
        // under loggerd's executable name exercises the real Linux /proc path.
        let binary = root.path().join("openpilot-loggerd");
        fs::copy("/bin/cat", &binary).unwrap();
        let output = fs::File::options()
            .append(true)
            .open(old.join("rlog.zst"))
            .unwrap();
        let mut writer = std::process::Command::new(binary)
            .stdin(std::process::Stdio::piped())
            .stdout(output)
            .spawn()
            .unwrap();
        assert_eq!(reclaim(root.path(), Path::new("/proc")), None);
        drop(writer.stdin.take());
        assert!(writer.wait().unwrap().success());
        assert_eq!(reclaim(root.path(), Path::new("/proc")), Some(PAST.into()));
    }

    #[test]
    fn same_counter_and_unknown_route_cannot_establish_a_later_drive() {
        let root = tempfile::tempdir().unwrap();
        make(root.path(), PAST, true);
        make(root.path(), "0000042a--ffffffffff--1", false);
        make(root.path(), "ffffffff--bad--1", false);
        assert_eq!(reclaim(root.path(), Path::new("/proc")), None);
    }

    #[test]
    fn symlinks_and_non_segment_directories_are_excluded() {
        let root = tempfile::tempdir().unwrap();
        let other = tempfile::tempdir().unwrap();
        let target = make(other.path(), PAST, true);
        symlink(&target, root.path().join(PAST)).unwrap();
        for name in ["boot", "crash", "unknown--1"] {
            make(root.path(), name, true);
        }
        let linked = make(root.path(), "0000042b--0123456789--0", true);
        symlink(target.join("rlog.zst"), linked.join("alias")).unwrap();
        make(root.path(), LATEST, true);
        assert_eq!(reclaim(root.path(), Path::new("/proc")), None);
        assert!(target.join("rlog.lock").exists());
    }

    #[test]
    fn no_pressure_keeps_old_lock_and_all_video() {
        let root = tempfile::tempdir().unwrap();
        let old = make(root.path(), PAST, true);
        let new = make(root.path(), LATEST, false);
        let mut deleter = Deleter::new(root.path());
        assert!(deleter
            .cycle(super::super::MIN_BYTES, 30.)
            .unwrap()
            .deleted
            .is_none());
        assert!(old.join("rlog.lock").exists());
        assert!(new.join("fcamera.hevc").exists());
    }
}
