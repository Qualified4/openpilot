//! Crash recovery uses immutable old and new files. Only the journal changes
//! while a checkout is mixed. The caller owns the staging lock throughout.
mod git_metadata;
mod stage;
use super::*;
use crate::{
    activation, archive, delta, progress::Progress, transport::RELEASE_ROOT, Descriptor, Download,
    Error,
};
use git_metadata::{backup, change_git, clean_git_locks, gitdir, locks, verify_backup_git};
use sha2::{Digest, Sha256};
use stage::finish_stub;
pub(super) use stage::stage;
use std::{collections::BTreeMap, io::ErrorKind, os::unix::fs::PermissionsExt, process::Stdio};

#[cfg(test)]
fn cut(point: &str) {
    if std::env::var("DELTA_TEST_CUT").as_deref() == Ok(point) {
        std::process::exit(86);
    }
}
/// Starts a drive right after `tree` was removed.
#[cfg(test)]
fn drive_after(root: &Path, tree: &Path) {
    if std::env::var_os("DELTA_TEST_DRIVE_AFTER").as_deref() == tree.file_name() {
        fs::write(root.parent().unwrap().join("params/d/IsEngaged"), "1").unwrap();
    }
}
const STORE: &str = "rust/.runtime-packages";
const PROTECTED: [&str; 3] = [
    "launch_openpilot.sh",
    "scripts/runtime_rollback.sh",
    "rust/tools/ensure_runtime.sh",
];

#[derive(Serialize, Deserialize)]
struct Entry {
    path: PathBuf,
    op: char,
    mode: u32,
    sha256: String,
    is_symlink: bool,
    is_source_asset: bool,
}
#[derive(Serialize, Deserialize)]
struct Plan {
    schema: u32,
    nonce: String,
    previous: String,
    target: String,
    branch: Option<String>,
    tracking: Option<(String, String)>,
    old_gen: String,
    new_gen: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    legacy_directory: Option<(u64, u64)>,
    entries: Vec<Entry>,
    need_bytes: u64,
}
#[derive(Serialize, Deserialize)]
struct Journal {
    state: String,
    nonce: String,
    previous: String,
    target: String,
    old_gen: String,
    new_gen: String,
    attempt: u32,
    git_tx_active: bool,
    lock_paths: Vec<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    reason: Option<String>,
}
impl Journal {
    fn matches(&self, p: &Plan) -> bool {
        self.nonce == p.nonce
            && self.previous == p.previous
            && self.target == p.target
            && self.old_gen == p.old_gen
            && self.new_gen == p.new_gen
    }
}
impl Plan {
    fn ready(&self) -> Ready {
        Ready {
            schema: 1,
            previous_commit: self.previous.clone(),
            target_commit: self.target.clone(),
            nonce: self.nonce.clone(),
        }
    }
    fn validate(&self, dir: &Path) -> Result<()> {
        self.ready().validate()?;
        if self.schema != 1
            || dir.file_name() != Some(self.nonce.as_ref())
            || !activation::valid_name(&self.old_gen)
            || !activation::valid_name(&self.new_gen)
            || !self.old_gen.starts_with(&format!("gen-{}-", self.previous))
            || !self.new_gen.starts_with(&format!("gen-{}-", self.target))
            || !self.new_gen.ends_with(&format!("-{}", self.nonce))
            || self.old_gen == self.new_gen
        {
            return Err(invalid("invalid delta plan identity"));
        }
        let mut seen = std::collections::HashSet::new();
        for e in &self.entries {
            safe_path(&e.path)?;
            if !seen.insert(&e.path)
                || !matches!(e.op, 'A' | 'M' | 'D')
                || e.is_source_asset != identity::source_asset(&e.path)
            {
                return Err(invalid("invalid or duplicate delta entry"));
            }
            if PROTECTED.iter().any(|p| Path::new(p) == e.path)
                && (e.op == 'D' || e.mode != 0o100755)
            {
                return Err(invalid("update removes an executable boot path"));
            }
        }
        Ok(())
    }
}
fn verify_boot_paths(root: &Path, source: &Path, target: &str) -> Result<()> {
    let mut args = vec!["ls-tree", "-z", target, "--"];
    args.extend(PROTECTED);
    let tree = git(source, &args)?;
    let checked: std::collections::BTreeSet<_> = tree
        .split_terminator('\0')
        .filter_map(|row| {
            let (meta, path) = row.split_once('\t')?;
            meta.starts_with("100755 blob ").then_some(path)
        })
        .collect();
    for name in PROTECTED {
        let path = Path::new(name);
        verify_parents(root, path)?;
        let m = fs::symlink_metadata(root.join(path))?;
        if !checked.contains(name) || !m.is_file() || m.permissions().mode() & 0o111 == 0 {
            return Err(invalid(format!("boot path must remain executable: {name}")));
        }
    }
    let mut args = vec!["diff", "--quiet", "HEAD", "--"];
    args.extend(PROTECTED);
    if !git_command(root).args(args).status()?.success() {
        return Err(invalid("local edits to boot entry points"));
    }
    Ok(())
}
fn owned_source(root: &Path, old: &Path, path: &Path) -> Result<()> {
    let live = root.join(path);
    if !fs::symlink_metadata(&live)?.is_file() {
        return Err(invalid("source asset is not a regular file"));
    }
    let packaged = old.join(path);
    if packaged.is_file() && digest(&packaged)? == digest(&live)? {
        return Ok(());
    }
    if git_command(root)
        .args(["ls-files", "--error-unmatch", "--"])
        .arg(path)
        .output()?
        .status
        .success()
        && git_command(root)
            .args(["diff", "--quiet", "HEAD", "--"])
            .arg(path)
            .status()?
            .success()
    {
        return Ok(());
    }
    Err(invalid("unowned or modified source asset"))
}
fn safe_path(p: &Path) -> Result<()> {
    if !identity::clean_path(p)
        || p.components()
            .any(|c| c.as_os_str().eq_ignore_ascii_case(".git"))
        || p.starts_with("git")
        || p.starts_with("COMPLETE")
        || p.components().any(|c| {
            c.as_os_str()
                .to_string_lossy()
                .starts_with(".runtime-delta-")
        })
        || p.starts_with("rust/bin")
        || p.starts_with("rust/runtime-manifest.json")
        || p.to_string_lossy().starts_with("rust/.runtime-")
    {
        return Err(invalid("unsafe delta path"));
    }
    Ok(())
}
fn exists(path: &Path) -> Result<bool> {
    match fs::symlink_metadata(path) {
        Ok(_) => Ok(true),
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(false),
        Err(e) => Err(e.into()),
    }
}
fn unlink(path: &Path) -> Result<()> {
    match fs::remove_file(path) {
        Ok(()) => sync_directory(path.parent().unwrap()),
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}
fn remove_tree(path: &Path) -> Result<()> {
    if exists(path)? {
        fs::remove_dir_all(path)?;
        sync_directory(path.parent().unwrap())?;
    }
    Ok(())
}
fn atomic(path: &Path, bytes: &[u8]) -> Result<()> {
    let parent = path.parent().unwrap();
    // All callers hold L2 and use installer-owned metadata directories.
    // A retry claims the same scratch path after an interrupted fsync.
    let tmp = parent.join(".runtime-update-write.tmp");
    unlink(&tmp)?;
    use std::os::unix::fs::OpenOptionsExt;
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&tmp)?;
    file.write_all(bytes)?;
    file.sync_all()?;
    fs::rename(tmp, path)?;
    sync_directory(parent)
}
fn json(path: &Path, value: &impl Serialize) -> Result<()> {
    atomic(path, &serde_json::to_vec(value)?)
}
fn syncfs(path: &Path) -> Result<()> {
    rustix::fs::syncfs(File::open(path)?).map_err(std::io::Error::from)?;
    Ok(())
}
fn digest(path: &Path) -> Result<String> {
    if fs::symlink_metadata(path)?.is_symlink() {
        Ok(format!(
            "{:x}",
            Sha256::digest(fs::read_link(path)?.as_os_str().as_encoded_bytes())
        ))
    } else {
        identity::digest(path)
    }
}
fn ensure_parent(root: &Path, p: &Path) -> Result<PathBuf> {
    let parent = p.parent().unwrap();
    if !parent.as_os_str().is_empty() {
        archive::real_directory(root, parent)?;
    }
    Ok(root.join(p))
}
fn copy_entry(source: &Path, root: &Path, p: &Path) -> Result<()> {
    let dest = ensure_parent(root, p)?;
    let parent = dest.parent().unwrap();
    let meta = fs::symlink_metadata(source)?;
    if meta.is_symlink() {
        activation::replace_link(&dest, &fs::read_link(source)?)
    } else if meta.is_file() {
        let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
        std::io::copy(&mut File::open(source)?, tmp.as_file_mut())?;
        tmp.as_file().set_permissions(meta.permissions())?;
        tmp.as_file().sync_all()?;
        tmp.persist(&dest).map_err(|e| e.error)?;
        sync_directory(parent)
    } else {
        Err(invalid("unsupported delta file type"))
    }
}
fn verify_parents(root: &Path, p: &Path) -> Result<()> {
    let mut path = root.to_owned();
    for c in p.parent().unwrap().components() {
        path.push(c);
        match fs::symlink_metadata(&path) {
            Ok(m) if m.is_dir() => (),
            Ok(_) => return Err(invalid("delta parent occupied by a file or symlink")),
            Err(e) if e.kind() == ErrorKind::NotFound => return Ok(()),
            Err(e) => return Err(e.into()),
        }
    }
    Ok(())
}
fn owned_directory(
    root: &Path,
    path: &Path,
    removed: &std::collections::BTreeSet<&Path>,
) -> Result<()> {
    for item in fs::read_dir(root.join(path))? {
        let item = item?;
        let child = path.join(item.file_name());
        if item.file_type()?.is_dir() && removed.iter().any(|p| p.starts_with(&child)) {
            owned_directory(root, &child, removed)?;
        } else if !removed.contains(child.as_path()) {
            return Err(invalid(format!(
                "untracked entry blocks directory replacement: {}",
                child.display()
            )));
        }
    }
    Ok(())
}
fn check_collisions<'a>(root: &Path, entries: impl Iterator<Item = &'a Entry>) -> Result<()> {
    let entries: Vec<_> = entries.collect();
    let removed: std::collections::BTreeSet<_> = entries
        .iter()
        .filter(|e| e.op == 'D')
        .map(|e| e.path.as_path())
        .collect();
    if !git_command(root)
        .args(["diff", "--cached", "--quiet", "HEAD", "--"])
        .status()?
        .success()
    {
        return Err(invalid("staged local edits would be lost"));
    }
    let edited = git(
        root,
        &["diff", "--name-only", "--no-renames", "-z", "HEAD", "--"],
    )?;
    let edited: std::collections::BTreeSet<_> =
        edited.split_terminator('\0').map(Path::new).collect();
    for e in entries {
        if e.op == 'A' && e.path.ancestors().skip(1).any(|p| removed.contains(p)) {
            continue;
        }
        verify_parents(root, &e.path)?;
        let dest = root.join(&e.path);
        let occupied = exists(&dest)?;
        if e.op == 'A'
            && occupied
            && fs::symlink_metadata(&dest)?.is_dir()
            && removed.iter().any(|p| p.starts_with(&e.path))
        {
            owned_directory(root, &e.path, &removed)?;
            continue;
        }
        if (e.op == 'A') == occupied {
            return Err(invalid(format!(
                "delta path occupancy changed: {}",
                e.path.display()
            )));
        }
        if !e.is_source_asset && e.op != 'A' && edited.contains(e.path.as_path()) {
            return Err(invalid(format!("local edit: {}", e.path.display())));
        }
    }
    Ok(())
}
pub(super) fn pending(staging: &Path) -> Result<Option<PathBuf>> {
    let parent = staging.join("delta");
    if !exists(&parent)? {
        return Ok(None);
    }
    if directory_identity(&parent)?.0 != directory_identity(staging)?.0 {
        return Err(invalid("delta journal is outside staging filesystem"));
    }
    let mut found = None;
    for entry in fs::read_dir(parent)? {
        let entry = entry?;
        if entry.file_name().to_str().is_some_and(notify::is_nonce)
            && entry.file_type()?.is_dir()
            && entry.path().join("journal.json").try_exists()?
            && found.replace(entry.path()).is_some()
        {
            return Err(invalid("multiple pending delta journals"));
        }
    }
    Ok(found)
}

/// Read-only check that an activated delta update is unambiguously on TRIAL
/// with matching plan, trial marker, active generation, and checkout HEAD.
pub(super) fn active_trial_matches(root: &Path, staging: &Path) -> Result<bool> {
    let Some(dir) = pending(staging)? else {
        return Ok(false);
    };
    let journal_path = dir.join("journal.json");
    let plan_path = dir.join("plan.json");
    if !fs::symlink_metadata(&journal_path).is_ok_and(|m| m.is_file())
        || !fs::symlink_metadata(&plan_path).is_ok_and(|m| m.is_file())
    {
        return Ok(false);
    }
    let j: Journal = identity::read_json(&journal_path)?;
    if j.state != "TRIAL" {
        return Ok(false);
    }
    let p: Plan = identity::read_json(&plan_path)?;
    p.validate(&dir)?;
    if j.nonce != p.nonce
        || j.previous != p.previous
        || j.target != p.target
        || j.old_gen != p.old_gen
        || j.new_gen != p.new_gen
    {
        return Ok(false);
    }
    let marker_path = staging.join(".update-trial");
    if !fs::symlink_metadata(&marker_path).is_ok_and(|m| m.is_file()) {
        return Ok(false);
    }
    let marker = fs::read_to_string(&marker_path)?;
    let fields: BTreeMap<_, _> = marker.lines().filter_map(|s| s.split_once('=')).collect();
    if fields.get("mode").copied() != Some("delta")
        || fields.get("nonce").copied() != Some(j.nonce.as_str())
        || fields.get("previous").copied() != Some(j.previous.as_str())
        || fields.get("target").copied() != Some(j.target.as_str())
    {
        return Ok(false);
    }
    if activation::active_generation(root)?.file_name() != Some(j.new_gen.as_ref()) {
        return Ok(false);
    }
    if checkout_sha(root)? != j.target {
        return Ok(false);
    }
    Ok(true)
}

// Publication is the only operation selecting a prepared nonce. A power loss
// on either side leaves at most one live plan; collect the other one on entry.
fn reclaim(root: &Path, staging: &Path, keep: Option<&str>) -> Result<()> {
    let parent = staging.join("delta");
    if !parent.try_exists()? {
        return Ok(());
    }
    for item in fs::read_dir(&parent)? {
        let item = item?;
        let name = item.file_name();
        let name = name.to_string_lossy();
        if !item.file_type()?.is_dir() || Some(name.as_ref()) == keep {
            continue;
        }
        let path = item.path();
        if let Some(n) = name.strip_prefix(".retired-") {
            if notify::is_nonce(n) {
                remove_tree(&path)?;
            }
            continue;
        }
        if name.len() != 12 || !notify::is_nonce(&name) || path.join("journal.json").exists() {
            continue;
        }
        if path.join("plan.json").try_exists()? {
            let plan: Plan = identity::read_json(&path.join("plan.json"))?;
            plan.validate(&path)?;
            drop_gen(root, &plan.new_gen)?;
        }
        retire(&path)?;
    }
    remove_tree(&root.join(delta::BLOB_STORE))?;
    Ok(())
}

fn drop_gen(root: &Path, name: &str) -> Result<()> {
    if !activation::valid_name(name)
        || activation::active_generation(root)?.file_name() == Some(name.as_ref())
    {
        return Err(invalid("refusing to retire active generation"));
    }
    unlink(&root.join(STORE).join(".pins").join(name))?;
    remove_tree(&root.join(STORE).join(name))
}

fn scratch_name(nonce: &str) -> String {
    format!(".runtime-delta-{nonce}")
}
enum FileMtime {
    Current,
    Source,
    Exact(std::time::SystemTime),
}
fn write_live(source: &Path, root: &Path, p: &Path, nonce: &str) -> Result<()> {
    write_live_with_mtime(source, root, p, nonce, FileMtime::Current)
}
fn write_live_preserving_mtime(source: &Path, root: &Path, p: &Path, nonce: &str) -> Result<()> {
    write_live_with_mtime(source, root, p, nonce, FileMtime::Source)
}
fn write_live_with_mtime(
    source: &Path,
    root: &Path,
    p: &Path,
    nonce: &str,
    mtime: FileMtime,
) -> Result<()> {
    let dest = ensure_parent(root, p)?;
    let parent = dest.parent().unwrap();
    let tmp = parent.join(scratch_name(nonce));
    unlink(&tmp)?;
    let m = fs::symlink_metadata(source)?;
    if m.is_symlink() {
        std::os::unix::fs::symlink(fs::read_link(source)?, &tmp)?;
    } else if m.is_file() {
        let mut out = File::create_new(&tmp)?;
        std::io::copy(&mut File::open(source)?, &mut out)?;
        out.set_permissions(m.permissions())?;
        let modified = match mtime {
            FileMtime::Current => None,
            FileMtime::Source => Some(m.modified()?),
            FileMtime::Exact(timestamp) => Some(timestamp),
        };
        if let Some(modified) = modified {
            let times = fs::FileTimes::new()
                .set_accessed(m.accessed()?)
                .set_modified(modified);
            let result = out.set_times(times);
            if matches!(mtime, FileMtime::Exact(_)) {
                let result = result.and_then(|()| out.metadata()?.modified());
                if !matches!(&result, Ok(actual) if *actual == modified) {
                    let _ = unlink(&tmp);
                    result?;
                    return Err(invalid("filesystem could not preserve metadata mtime"));
                }
            } else {
                result?;
            }
        }
        out.sync_all()?;
    } else {
        return Err(invalid("invalid immutable file type"));
    }
    #[cfg(test)]
    cut("before-file-rename");
    fs::rename(&tmp, &dest)?;
    sync_directory(parent)
}
// Keep trial edits outside the disposable rejection records. Separate added
// entries from residual directories so preserving a/b never collides with a.
fn preserve_trial_entry(
    root: &Path,
    staging: &Path,
    p: &Plan,
    path: &Path,
    group: &str,
) -> Result<()> {
    let relative = PathBuf::from(format!("preserved-{}", p.target))
        .join(&p.nonce)
        .join(group)
        .join(path);
    archive::real_directory(staging, relative.parent().unwrap())?;
    let live = root.join(path);
    rustix::fs::renameat_with(
        rustix::fs::CWD,
        &live,
        rustix::fs::CWD,
        staging.join(relative),
        rustix::fs::RenameFlags::NOREPLACE,
    )
    .map_err(std::io::Error::from)?;
    // Persist both sides of the move, including newly created ancestors.
    syncfs(staging)
}

fn files(root: &Path, staging: &Path, dir: &Path, p: &Plan, restore: bool) -> Result<()> {
    let deleted = if restore { 'A' } else { 'D' };
    let installing: std::collections::BTreeSet<_> = p
        .entries
        .iter()
        .filter(|e| e.op != deleted)
        .map(|e| e.path.as_path())
        .collect();
    let source = dir.join(if restore { "backup" } else { "new" });
    for e in p.entries.iter().filter(|e| e.op == deleted) {
        // On a retry the destination may already have changed shape.
        if let Some(parent) = e.path.ancestors().skip(1).find(|p| installing.contains(p)) {
            verify_parents(root, parent)?;
            if fs::symlink_metadata(root.join(parent)).is_ok_and(|m| !m.is_dir()) {
                continue;
            }
        }
        verify_parents(root, &e.path)?;
        let path = root.join(&e.path);
        if fs::symlink_metadata(&path).is_ok_and(|m| m.is_dir())
            && installing.iter().any(|p| p.starts_with(&e.path))
        {
            continue;
        }
        if path.parent().unwrap().is_dir() {
            unlink(&path.parent().unwrap().join(scratch_name(&p.nonce)))?;
        }
        let changed = if restore && exists(&path)? {
            let m = fs::symlink_metadata(&path)?;
            m.is_symlink() != e.is_symlink
                || (!m.is_symlink() && m.mode() != e.mode)
                || digest(&path)? != e.sha256
        } else {
            false
        };
        if changed {
            preserve_trial_entry(root, staging, p, &e.path, "added")?;
        } else {
            unlink(&path)?;
        }
        let mut parent = path.parent().unwrap();
        while parent != root {
            match fs::remove_dir(parent) {
                Ok(()) => parent = parent.parent().unwrap(),
                Err(e)
                    if matches!(e.kind(), ErrorKind::DirectoryNotEmpty | ErrorKind::NotFound) =>
                {
                    break
                }
                Err(e) => return Err(e.into()),
            }
        }
    }
    for (i, e) in p.entries.iter().filter(|e| e.op != deleted).enumerate() {
        verify_parents(root, &e.path)?;
        verify_parents(&source, &e.path)?;
        if restore && fs::symlink_metadata(root.join(&e.path)).is_ok_and(|m| m.is_dir()) {
            preserve_trial_entry(root, staging, p, &e.path, "directories")?;
        }
        write_live(&source.join(&e.path), root, &e.path, &p.nonce)?;
        #[cfg(test)]
        if i == installing.len() / 2 {
            cut(if restore { "R1" } else { "A2" });
        }
        let _ = i;
    }
    syncfs(root)
}
fn switch(root: &Path, name: &str, nonce: &str) -> Result<()> {
    if !activation::valid_name(name) || !fs::symlink_metadata(root.join(STORE).join(name))?.is_dir()
    {
        return Err(invalid("missing runtime generation"));
    }
    let rust = root.join("rust");
    let tmp = rust.join(scratch_name(nonce));
    unlink(&tmp)?;
    std::os::unix::fs::symlink(Path::new(".runtime-packages").join(name), &tmp)?;
    fs::rename(tmp, rust.join(".runtime-active"))?;
    sync_directory(&rust)
}
fn arm(staging: &Path, j: &Journal) -> Result<()> {
    atomic(
        &staging.join(".update-trial"),
        format!(
            "mode=delta\nnonce={}\nbackup=delta/{}\nprevious={}\ntarget={}\n",
            j.nonce, j.nonce, j.previous, j.target
        )
        .as_bytes(),
    )
}
fn prune_rejected(root: &Path, staging: &Path, keep: &Path) -> Result<()> {
    let upstream = git(root, &["rev-parse", "--verify", "@{upstream}"])
        .ok()
        .map(|s| rejected_path(staging, s.trim()));
    let mut dirs = Vec::new();
    let mut total = 0;
    for entry in fs::read_dir(staging)? {
        let e = entry?;
        let name = e.file_name();
        if !name
            .to_str()
            .and_then(|n| n.strip_prefix("rejected-"))
            .is_some_and(|t| identity::hex(t, 40))
            || !e.file_type()?.is_dir()
        {
            continue;
        }
        let path = e.path();
        let bytes = tree_bytes(&path)?;
        total += bytes;
        dirs.push((e.metadata()?.modified()?, path, bytes));
    }
    dirs.sort();
    let mut count = dirs.len();
    for (_, p, b) in dirs {
        if count <= 8 && total <= 128 * 1024 {
            break;
        }
        if p != keep
            && upstream.as_ref() != Some(&p)
            && !mounted_below(&p)?
            && (!p.join(".git").exists() || disposable_checkout(&p)?)
        {
            remove_tree(&p)?;
            total -= b;
            count -= 1;
        }
    }
    Ok(())
}
pub(super) fn record_rejection(
    root: &Path,
    staging: &Path,
    r: &Ready,
    reason: &str,
) -> Result<PathBuf> {
    r.validate()?;
    let record =
        archive::real_directory(staging, Path::new(&format!("rejected-{}", r.target_commit)))?;
    if mounted_below(&record)? {
        return Err(invalid("rejection directory is mounted"));
    }
    if record.join(".git").exists() {
        if !disposable_checkout(&record)? {
            return Err(invalid("old rejection contains local data"));
        }
        for child in fs::read_dir(&record)? {
            let child = child?;
            if child.file_type()?.is_dir() {
                remove_tree(&child.path())?;
            } else {
                unlink(&child.path())?;
            }
        }
    }
    json(&record.join(READY), r)?;
    atomic(
        &record.join("reason.txt"),
        format!("{}\n", reason.chars().take(500).collect::<String>()).as_bytes(),
    )?;
    sync_directory(staging)?;
    prune_rejected(root, staging, &record)?;
    Ok(record)
}
fn rollback(
    root: &Path,
    staging: &Path,
    dir: &Path,
    p: &Plan,
    j: &mut Journal,
    reason: &str,
    early_boot: bool,
) -> Result<()> {
    if !dir.join("backup/COMPLETE").is_file() {
        return Err(invalid("delta backup is incomplete"));
    }
    verify_backup_git(root, dir, p)?;
    j.reason
        .get_or_insert_with(|| reason.chars().take(500).collect());
    j.state = "ROLLING_BACK".into();
    json(&dir.join("journal.json"), j)?;
    if j.git_tx_active || (early_boot && !j.lock_paths.is_empty()) {
        clean_git_locks(root, p, j)?;
    }
    if !j.git_tx_active {
        let gd = gitdir(root)?;
        j.lock_paths = locks(root, p)?;
        for n in &j.lock_paths {
            if exists(&gd.join(n))? {
                return Err(invalid("Git is busy; preserving pre-existing lock"));
            }
        }
        j.git_tx_active = true;
        json(&dir.join("journal.json"), j)?;
    }
    switch(root, &p.old_gen, &p.nonce)?;
    files(root, staging, dir, p, true)?;
    change_git(root, dir, p, true)?;
    if let Err(error) = record_rejection(
        root,
        staging,
        &p.ready(),
        j.reason.as_deref().unwrap_or(reason),
    ) {
        eprintln!("delta rollback rejection record: {error}");
    }
    unlink(&staging.join(".update-trial"))?;
    unlink(&staging.join(".update-trial.attempts"))?;
    remove_tree(&staging.join("finalized"))?;
    drop_gen(root, &p.new_gen)?;
    unlink(&root.join(STORE).join(".pins").join(&p.old_gen))?;
    // Atomically retire a completed rollback before recursively removing its
    // contents. Recovery never needs a plan partially removed by cleanup.
    remove_tree(&root.join(delta::BLOB_STORE))?;
    retire(dir)
}
fn retire(dir: &Path) -> Result<()> {
    let retired = dir.with_file_name(format!(
        ".retired-{}",
        dir.file_name().unwrap().to_string_lossy()
    ));
    fs::rename(dir, &retired)?;
    sync_directory(dir.parent().unwrap())?;
    remove_tree(&retired)
}
pub fn rollback_delta(root: &Path, staging: &Path, reason: &str) -> Result<()> {
    let _lock = acquire(staging)?;
    let _package = crate::package_lock(root)?;
    let dir = pending(staging)?.ok_or_else(|| invalid("no delta trial"))?;
    let p: Plan = identity::read_json(&dir.join("plan.json"))?;
    p.validate(&dir)?;
    let mut j: Journal = identity::read_json(&dir.join("journal.json"))?;
    if !j.matches(&p) {
        return Err(invalid("journal does not match rollback plan"));
    }
    // HEALTHY keeps the whole backup, so a return by hand stays possible.
    if !matches!(
        j.state.as_str(),
        "TRIAL" | "HEALTHY" | "ROLLING_BACK" | "APPLYING"
    ) {
        return Err(invalid("update already committed"));
    }
    rollback(root, staging, &dir, &p, &mut j, reason, false)
}
pub(super) fn mounted_below(path: &Path) -> Result<bool> {
    let path = path.canonicalize()?;
    for line in fs::read_to_string("/proc/self/mountinfo")?.lines() {
        let field = line
            .split_whitespace()
            .nth(4)
            .ok_or_else(|| invalid("invalid mount table"))?;
        let decoded = field
            .replace("\\040", " ")
            .replace("\\011", "\t")
            .replace("\\012", "\n")
            .replace("\\134", "\\");
        if Path::new(&decoded).starts_with(&path) {
            return Ok(true);
        }
    }
    Ok(false)
}
pub(super) fn disposable_checkout(path: &Path) -> Result<bool> {
    // Preserve tracked edits and ordinary untracked files in older backups.
    if !git_command(path)
        .args(["diff", "--cached", "--quiet", "HEAD", "--"])
        .status()?
        .success()
    {
        return Ok(false);
    }
    let tracked = git(path, &["diff", "--name-only", "-z", "HEAD", "--"])?;
    let extras = git(
        path,
        &[
            "ls-files",
            "--others",
            "--exclude-standard",
            "-z",
            "--exclude=rust/.runtime-packages/",
        ],
    )?;
    for item in tracked
        .split_terminator('\0')
        .chain(extras.split_terminator('\0'))
    {
        if matches!(
            item,
            READY
                | ".overlay_consistent"
                | ".overlay_init"
                | "rust/.runtime-active"
                | "rust/bin"
                | "rust/runtime-manifest.json"
                | "rust/.runtime-install.lock"
        ) {
            continue;
        }
        let name = Path::new(item);
        if identity::source_asset(name) {
            if let Ok(old) = activation::active_generation(path) {
                if owned_source(path, &old, name).is_ok() {
                    continue;
                }
            }
        }
        return Ok(false);
    }
    Ok(true)
}
fn disengaged(root: &Path) -> bool {
    root.parent()
        .is_some_and(|data| confirmed_disengaged(data, std::env::var("OPENPILOT_PREFIX")))
}
fn legacy_cleanup(root: &Path, staging: &Path) -> Result<()> {
    let marker = staging.join(".legacy-cleanup-pending");
    if !marker.try_exists()? {
        return Ok(());
    }
    let mut deferred = false;
    for base in [staging.to_owned(), staging.join("transition")] {
        if !exists(&base)? {
            continue;
        }
        if directory_identity(&base)?.0 != directory_identity(staging)?.0
            || base.join(JOURNAL).try_exists()?
            || base.join("finalized").try_exists()?
        {
            deferred = true;
            continue;
        }
        for item in fs::read_dir(&base)? {
            let item = item?;
            let name = item.file_name();
            let name = name.to_string_lossy();
            let retired = name.starts_with(".retired-legacy-");
            let nonce = name
                .strip_prefix(".retired-legacy-")
                .or_else(|| name.strip_prefix("old_openpilot."));
            let Some(nonce) =
                nonce.filter(|n| n.len() == 6 && n.bytes().all(|b| b.is_ascii_alphanumeric()))
            else {
                continue;
            };
            if !item.file_type()?.is_dir() || (!retired && !item.path().join(".git").is_dir()) {
                continue;
            }
            // Inspecting a checkout takes a while: read the state again after it.
            if !disengaged(root)
                || mounted_below(&item.path())?
                || (!retired && !disposable_checkout(&item.path())?)
                || !disengaged(root)
            {
                deferred = true;
                continue;
            }
            let dest = base.join(format!(".retired-legacy-{nonce}"));
            if !retired {
                fs::rename(item.path(), &dest)?;
                sync_directory(&base)?;
            }
            remove_tree(&dest)?;
        }
    }
    if staging.join(".update-last").try_exists()? {
        if disengaged(root) {
            unlink(&staging.join(".update-last"))?;
        } else {
            deferred = true;
        }
    }
    if !deferred {
        unlink(&marker)?;
    }
    Ok(())
}
pub fn retry_legacy_cleanup(root: &Path) -> Result<bool> {
    let marker = trial_marker(root);
    let staging = marker.parent().unwrap();
    let pending = staging.join(".legacy-cleanup-pending");
    if !pending.try_exists()? {
        return Ok(false);
    }
    let _lock = acquire(staging)?;
    if !marker.try_exists()? {
        legacy_cleanup(root, staging)?;
    }
    Ok(pending.try_exists()?)
}
/// When a committed update may remove the old generation and its backup.
#[derive(Clone, Copy)]
enum Cleanup {
    /// The launcher's start, after `require_fresh_start`: nothing drives yet.
    Boot,
    /// Beside a running manager, only while the vehicle is confirmed disengaged.
    Disengaged,
}
impl Cleanup {
    fn allowed(self, root: &Path) -> bool {
        matches!(self, Self::Boot) || disengaged(root)
    }
}
/// The journal, its plan, the trial marker and the running generation must all
/// name one update before anything that could undo it is given up.
fn verify_trial(root: &Path, staging: &Path, dir: &Path, j: &Journal) -> Result<()> {
    let p: Plan = identity::read_json(&dir.join("plan.json"))?;
    p.validate(dir)?;
    if !j.matches(&p) {
        return Err(invalid("journal does not match plan"));
    }
    if activation::active_generation(root)?.file_name() != Some(j.new_gen.as_ref()) {
        return Err(invalid("another generation is active"));
    }
    let marker = staging.join(".update-trial");
    if exists(&marker)? && !names_trial(&fs::read_to_string(marker)?, j) {
        return Err(invalid("trial marker names another update"));
    }
    Ok(())
}
/// Returns false when cleanup has to wait; calling again resumes it.
fn commit(
    root: &Path,
    staging: &Path,
    dir: &Path,
    j: &mut Journal,
    cleanup: Cleanup,
) -> Result<bool> {
    if j.state != "COMMITTED" {
        verify_trial(root, staging, dir, j)?;
        if !cleanup.allowed(root) {
            return Ok(false);
        }
        j.state = "COMMITTED".into();
        json(&dir.join("journal.json"), j)?;
    }
    committed(root, staging, dir, j, cleanup)
}
/// Makes room for a new update: a trial that already proved healthy only has
/// its cleanup left, which runs here while disengaged. Anything else refuses.
pub(super) fn settle(root: &Path, staging: &Path) -> Result<()> {
    if let Some(dir) = pending(staging)? {
        let mut j: Journal = identity::read_json(&dir.join("journal.json"))?;
        match j.state.as_str() {
            "HEALTHY" | "COMMITTED" if disengaged(root) => {
                let _package = crate::package_lock(root)?;
                if !commit(root, staging, &dir, &mut j, Cleanup::Disengaged)? {
                    return Err(invalid(TRIAL_PENDING));
                }
            }
            "HEALTHY" | "COMMITTED" | "TRIAL" => return Err(invalid(TRIAL_PENDING)),
            _ => return Err(invalid("an interrupted update requires recovery")),
        }
    }
    if staging.join(".update-trial").exists() {
        return Err(invalid(TRIAL_PENDING));
    }
    Ok(())
}
fn committed(
    root: &Path,
    staging: &Path,
    dir: &Path,
    j: &Journal,
    cleanup: Cleanup,
) -> Result<bool> {
    let r = Ready {
        schema: 1,
        previous_commit: j.previous.clone(),
        target_commit: j.target.clone(),
        nonce: j.nonce.clone(),
    };
    r.validate()?;
    if dir.file_name() != Some(j.nonce.as_ref())
        || !activation::valid_name(&j.new_gen)
        || activation::active_generation(root)?.file_name() != Some(j.new_gen.as_ref())
    {
        return Err(invalid("committed generation mismatch"));
    }
    for tree in [
        staging.join("finalized"),
        dir.join("new"),
        dir.join("backup"),
    ] {
        if !cleanup.allowed(root) {
            return Ok(false);
        }
        remove_tree(&tree)?;
        #[cfg(test)]
        drive_after(root, &tree);
    }
    for f in ["plan.json", "target-head", "target-index"] {
        unlink(&dir.join(f))?;
    }
    #[cfg(test)]
    cut("committed-cleanup");
    if !cleanup.allowed(root) {
        return Ok(false);
    }
    drop_gen(root, &j.old_gen)?;
    unlink(&root.join(STORE).join(".pins").join(&j.new_gen))?;
    // COMMITTED owns L2 and the package lock. No other plan can be published
    // during this cleanup, including on hosts with a restricted procfs.
    let store = root.join(STORE);
    for item in fs::read_dir(&store)? {
        let item = item?;
        let name = item.file_name();
        if let Some(name) = name
            .to_str()
            .filter(|n| activation::valid_name(n) && *n != j.new_gen)
        {
            if item.file_type()?.is_dir() {
                if !cleanup.allowed(root) {
                    return Ok(false);
                }
                drop_gen(root, name)?;
            }
        }
    }
    let pins = store.join(".pins");
    for pin in fs::read_dir(&pins)? {
        let pin = pin?;
        if pin.file_type()?.is_file()
            && pin.file_name().to_str().is_some_and(activation::valid_name)
        {
            unlink(&pin.path())?;
        }
    }
    if !cleanup.allowed(root) {
        return Ok(false);
    }
    remove_tree(&root.join(delta::BLOB_STORE))?;
    atomic(&staging.join(".legacy-cleanup-pending"), b"1")?;
    if let Err(error) = legacy_cleanup(root, staging) {
        eprintln!("legacy checkout cleanup deferred: {error}");
    }
    // The marker stays until here so that an interrupted cleanup is resumed.
    let marker = staging.join(".update-trial");
    if exists(&marker)? && names_trial(&fs::read_to_string(&marker)?, j) {
        unlink(&marker)?;
        unlink(&staging.join(".update-trial.attempts"))?;
    }
    Observation::new(Kind::Stable, Trigger::Boot)
        .identity(&identity(&r))
        .send(staging);
    unlink(&dir.join("journal.json"))?;
    retire(dir)?;
    Ok(true)
}
fn names_trial(expected: &str, j: &Journal) -> bool {
    expected
        .lines()
        .any(|l| l.strip_prefix("nonce=") == Some(&j.nonce))
}

/// Whether the running update already proved healthy and only awaits cleanup.
pub fn trial_healthy(root: &Path) -> Result<bool> {
    let marker = trial_marker(root);
    let Some(dir) = pending(marker.parent().unwrap())? else {
        return Ok(false);
    };
    let j: Journal = identity::read_json(&dir.join("journal.json"))?;
    Ok(matches!(j.state.as_str(), "HEALTHY" | "COMMITTED"))
}

/// Records a healthy trial without its cleanup, so this is safe while driving:
/// one small atomic write, and disengagement or the next boot commits it.
pub fn mark_trial_healthy(
    root: &Path,
    expected: &str,
    deadline: std::time::Instant,
    alive: impl FnOnce() -> bool,
) -> Result<bool> {
    let marker = trial_marker(root);
    let staging = marker.parent().unwrap();
    let _lock = acquire(staging)?;
    let Some(_package) = crate::try_package_lock(root, deadline)? else {
        return Ok(false);
    };
    if fs::read_to_string(&marker).ok().as_deref() != Some(expected) || !alive() {
        return Ok(false);
    }
    let Some(dir) = pending(staging)? else {
        // A legacy trial has no journal; launch_openpilot.sh counts its boots.
        unlink(&staging.join(".update-trial.attempts"))?;
        return Ok(true);
    };
    let mut j: Journal = identity::read_json(&dir.join("journal.json"))?;
    if !names_trial(expected, &j) {
        return Err(invalid("trial nonce mismatch"));
    }
    match j.state.as_str() {
        "HEALTHY" | "COMMITTED" => return Ok(true),
        "TRIAL" => verify_trial(root, staging, &dir, &j)?,
        _ => return Err(invalid("update is not on trial")),
    }
    j.state = "HEALTHY".into();
    json(&dir.join("journal.json"), &j)?;
    // The cleanup reports Stable again; receivers keep the first per update.
    Observation::new(Kind::Stable, Trigger::Boot)
        .identity(&Identity {
            previous: j.previous,
            target: j.target,
            nonce: j.nonce,
        })
        .send(staging);
    Ok(true)
}

/// Commits a healthy trial and removes what it replaced, only while disengaged.
/// Returns false when that has to wait; calling again resumes it.
pub fn confirm_trial(root: &Path, expected: &str, alive: impl FnOnce() -> bool) -> Result<bool> {
    let marker = trial_marker(root);
    let staging = marker.parent().unwrap();
    let _lock = acquire(staging)?;
    let _package = crate::package_lock(root)?;
    confirm_trial_locked(root, staging, &marker, expected, None, alive)
}

pub fn confirm_trial_until(
    root: &Path,
    expected: &str,
    deadline: std::time::Instant,
    alive: impl FnOnce() -> bool,
) -> Result<bool> {
    let marker = trial_marker(root);
    let staging = marker.parent().unwrap();
    let _lock = acquire(staging)?;
    let Some(_package) = crate::try_package_lock(root, deadline)? else {
        return Ok(false);
    };
    confirm_trial_locked(root, staging, &marker, expected, Some(deadline), alive)
}

fn confirm_trial_locked(
    root: &Path,
    staging: &Path,
    marker: &Path,
    expected: &str,
    deadline: Option<std::time::Instant>,
    alive: impl FnOnce() -> bool,
) -> Result<bool> {
    if deadline.is_some_and(|limit| std::time::Instant::now() >= limit) {
        return Ok(false);
    }
    // The caller's own reading of the vehicle can predate the wait for the locks.
    if fs::read_to_string(marker).ok().as_deref() != Some(expected) || !alive() || !disengaged(root)
    {
        return Ok(false);
    }
    if let Some(dir) = pending(staging)? {
        let mut j: Journal = identity::read_json(&dir.join("journal.json"))?;
        if !matches!(j.state.as_str(), "TRIAL" | "HEALTHY" | "COMMITTED")
            || !names_trial(expected, &j)
        {
            return Err(invalid("trial nonce mismatch"));
        }
        return commit(root, staging, &dir, &mut j, Cleanup::Disengaged);
    } else {
        let fields: BTreeMap<_, _> = expected.lines().filter_map(|s| s.split_once('=')).collect();
        let backup = Path::new(
            fields
                .get("backup")
                .ok_or_else(|| invalid("missing trial backup"))?,
        );
        let r = Ready {
            schema: 1,
            previous_commit: fields.get("previous").unwrap_or(&"").to_string(),
            target_commit: fields.get("target").unwrap_or(&"").to_string(),
            nonce: backup
                .file_name()
                .and_then(|v| v.to_str())
                .and_then(|v| v.strip_prefix("old_openpilot."))
                .unwrap_or("")
                .to_owned(),
        };
        r.validate()?;
        if checkout_sha(root)? != r.target_commit {
            return Err(invalid("legacy trial mismatch"));
        }
        atomic(&staging.join(".legacy-cleanup-pending"), b"1")?;
        unlink(marker)?;
        unlink(&staging.join(".update-trial.attempts"))?;
        legacy_cleanup(root, staging)?;
        Observation::new(Kind::Stable, Trigger::Boot)
            .identity(&identity(&r))
            .send(staging);
    }
    Ok(true)
}
pub(super) fn boot(root: &Path, staging: &Path) -> Result<Option<bool>> {
    let finalized = staging.join("finalized");
    let existing = pending(staging)?;
    if existing.is_none() && staging.join("delta").is_dir() {
        let keep = if finalized.join(READY).try_exists()? {
            Some(read_ready(&finalized)?.nonce)
        } else {
            None
        };
        let _lock = crate::package_lock(root)?;
        reclaim(root, staging, keep.as_deref())?;
    }
    if existing.is_none() && !staging.join(".update-trial").exists() {
        legacy_cleanup(root, staging)?;
    }
    let dir = if let Some(d) = existing {
        d
    } else if finalized.join(READY).is_file() {
        let r = read_ready(&finalized)?;
        r.validate()?;
        let dir = staging.join("delta").join(r.nonce);
        if finalized.join(".git").exists() && !dir.join("plan.json").is_file() {
            return Ok(None);
        }
        dir
    } else {
        return Ok(None);
    };
    let _package = crate::package_lock(root)?;
    let journal = dir.join("journal.json");
    if journal.exists() {
        let mut j: Journal = identity::read_json(&journal)?;
        if matches!(j.state.as_str(), "HEALTHY" | "COMMITTED") {
            // Proved on an earlier boot; IsEngaged can be stale here. A launcher
            // restarted beside a live manager leaves the cleanup for later, and
            // no cleanup problem keeps the running version from starting.
            if let Err(error) = require_fresh_start(root)
                .and_then(|()| commit(root, staging, &dir, &mut j, Cleanup::Boot))
            {
                eprintln!("update cleanup deferred: {error}");
            }
            return Ok(Some(false));
        }
        let p: Plan = identity::read_json(&dir.join("plan.json"))?;
        p.validate(&dir)?;
        if j.nonce != p.nonce
            || j.previous != p.previous
            || j.target != p.target
            || j.old_gen != p.old_gen
            || j.new_gen != p.new_gen
        {
            return Err(invalid("journal does not match plan"));
        }
        match j.state.as_str() {
            "APPLYING" | "ROLLING_BACK" => {
                if !dir.join("backup/COMPLETE").is_file() {
                    if j.state == "APPLYING" {
                        unlink(&journal)?;
                    }
                    return Err(invalid("incomplete delta backup"));
                }
                rollback(
                    root,
                    staging,
                    &dir,
                    &p,
                    &mut j,
                    "interrupted update",
                    std::env::var_os("CARROT_DELTA_BOOT").is_some(),
                )?;
                return Ok(Some(true));
            }
            "TRIAL" => {
                if !staging.join(".update-trial").is_file() {
                    arm(staging, &j)?;
                }
                if std::env::var_os("CARROT_DELTA_BOOT").is_some() {
                    j.attempt += 1;
                    json(&journal, &j)?;
                    if j.attempt >= 3 {
                        rollback(
                            root,
                            staging,
                            &dir,
                            &p,
                            &mut j,
                            "the updated version did not start in three boots",
                            true,
                        )?;
                        return Ok(Some(true));
                    }
                }
                let active = activation::active_generation(root)?;
                if active.file_name() == Some(j.old_gen.as_ref()) {
                    switch(root, &j.new_gen, &j.nonce)?;
                    return Ok(Some(true));
                }
                if active.file_name() != Some(j.new_gen.as_ref()) {
                    return Err(invalid("unexpected active trial generation"));
                }
                return Ok(Some(false));
            }
            _ => return Err(invalid("invalid delta journal state")),
        }
    }
    let p: Plan = identity::read_json(&dir.join("plan.json"))?;
    p.validate(&dir)?;
    if read_ready(&finalized)? != p.ready() {
        return Err(invalid("delta readiness mismatch"));
    }
    finish_stub(&finalized, &p)?;
    require_fresh_start(root)?;
    if let Err(error) = backup(root, &dir, &p) {
        let reason = format!("Update not installed: {error}");
        record_rejection(root, staging, &p.ready(), &reason)?;
        remove_tree(&finalized)?;
        drop_gen(root, &p.new_gen)?;
        unlink(&root.join(STORE).join(".pins").join(&p.old_gen))?;
        retire(&dir)?;
        Observation::new(Kind::Rejected, Trigger::Boot)
            .identity(&identity(&p.ready()))
            .send(staging);
        eprintln!("{reason}");
        return Ok(Some(false));
    }
    let mut j = Journal {
        state: "APPLYING".into(),
        nonce: p.nonce.clone(),
        previous: p.previous.clone(),
        target: p.target.clone(),
        old_gen: p.old_gen.clone(),
        new_gen: p.new_gen.clone(),
        attempt: 0,
        git_tx_active: false,
        lock_paths: vec![],
        reason: None,
    };
    json(&journal, &j)?;
    #[cfg(test)]
    cut("A1");
    files(root, staging, &dir, &p, false)?;
    j.lock_paths = locks(root, &p)?;
    let gd = gitdir(root)?;
    for n in &j.lock_paths {
        if exists(&gd.join(n))? {
            return Err(invalid("pre-existing Git lock"));
        }
    }
    j.git_tx_active = true;
    json(&journal, &j)?;
    #[cfg(test)]
    cut("before-A3");
    change_git(root, &dir, &p, false)?;
    #[cfg(test)]
    cut("after-A3");
    j.git_tx_active = false;
    j.state = "TRIAL".into();
    json(&journal, &j)?;
    arm(staging, &j)?;
    switch(root, &j.new_gen, &j.nonce)?;
    Ok(Some(true))
}
