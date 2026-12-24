//! Which recordings a process still has open for writing.
use std::{
    collections::HashSet,
    fs,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
};

pub(crate) struct Writers(HashSet<(u64, u64)>);

impl Writers {
    /// The recorder is an ffmpeg child that keeps its output open until it has
    /// finished the file, so its descriptor marks a recording in progress; a
    /// modification time would also match one that just ended.
    pub fn scan(directories: &[PathBuf]) -> Self {
        let roots: Vec<_> = directories
            .iter()
            .filter_map(|directory| fs::canonicalize(directory).ok())
            .collect();
        let mut open = HashSet::new();
        if roots.is_empty() {
            return Self(open);
        }
        for process in fs::read_dir("/proc").into_iter().flatten().flatten() {
            let descriptors = fs::read_dir(process.path().join("fd"));
            for descriptor in descriptors.into_iter().flatten().flatten() {
                let inside = fs::read_link(descriptor.path())
                    .is_ok_and(|target| roots.iter().any(|root| target.starts_with(root)));
                let info = process.path().join("fdinfo").join(descriptor.file_name());
                if inside && writable(&info) {
                    if let Ok(metadata) = fs::metadata(descriptor.path()) {
                        open.insert((metadata.dev(), metadata.ino()));
                    }
                }
            }
        }
        Self(open)
    }

    pub fn contains(&self, path: &Path) -> bool {
        fs::metadata(path).is_ok_and(|file| self.0.contains(&(file.dev(), file.ino())))
    }
}

fn writable(info: &Path) -> bool {
    fs::read_to_string(info).is_ok_and(|text| {
        text.lines()
            .find_map(|line| line.strip_prefix("flags:"))
            .and_then(|flags| u32::from_str_radix(flags.trim(), 8).ok())
            .is_some_and(|flags| flags & 3 != 0)
    })
}
