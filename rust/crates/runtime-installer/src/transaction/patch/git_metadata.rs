use super::*;

#[derive(Serialize, Deserialize)]
struct RefBackup {
    reference: Option<String>,
    oid: Option<String>,
}
pub(super) fn gitdir(root: &Path) -> Result<PathBuf> {
    Ok(PathBuf::from(
        git(root, &["rev-parse", "--absolute-git-dir"])?.trim(),
    ))
}
fn refname(root: &Path, p: &Plan) -> Result<Option<String>> {
    p.branch
        .as_ref()
        .map(|b| {
            git(root, &["check-ref-format", "--branch", b])?;
            let r = format!("refs/heads/{b}");
            if git_command(root)
                .args(["symbolic-ref", "-q", &r])
                .output()?
                .status
                .success()
            {
                return Err(invalid("symbolic target branch"));
            }
            Ok(r)
        })
        .transpose()
}
pub(super) fn locks(root: &Path, p: &Plan) -> Result<Vec<PathBuf>> {
    let mut names = vec![PathBuf::from("HEAD.lock"), PathBuf::from("index.lock")];
    if let Some(r) = refname(root, p)? {
        names.push(PathBuf::from(format!("{r}.lock")));
    }
    Ok(names)
}
pub(super) fn clean_git_locks(root: &Path, p: &Plan, j: &Journal) -> Result<()> {
    let git = gitdir(root)?;
    let expected = locks(root, p)?;
    if expected != j.lock_paths {
        return Err(invalid("unexpected transaction lock inventory"));
    }
    let mut stale = Vec::new();
    for name in expected {
        let path = git.join(name);
        if exists(&path)? {
            let m = fs::symlink_metadata(&path)?;
            if !m.is_file() {
                return Err(invalid("unexpected Git lock type"));
            }
            stale.push((path, m.dev(), m.ino()));
        }
    }
    if stale.is_empty() {
        return Ok(());
    }
    // A live prepared Git writer can close the fd while retaining ownership
    // by pathname. Also exclude non-Git readers/writers at inode level: a
    // write lease proves this even with ptrace-restricted procfs on AGNOS.
    for proc in fs::read_dir("/proc")? {
        let proc = proc?;
        if proc
            .file_name()
            .to_str()
            .is_none_or(|n| n.parse::<u32>().is_err())
        {
            continue;
        }
        let status = match fs::read_to_string(proc.path().join("status")) {
            Ok(v) => v,
            Err(e) if process_gone(&e) => continue,
            Err(e) => return Err(e.into()),
        };
        let name = status
            .lines()
            .find_map(|s| s.strip_prefix("Name:"))
            .unwrap_or("")
            .trim();
        let zombie = status.lines().any(|l| {
            l.strip_prefix("State:")
                .is_some_and(|s| s.trim_start().starts_with('Z'))
        });
        if !zombie && (name == "git" || name.starts_with("git-")) {
            return Err(invalid("live Git process; preserving transaction locks"));
        }
    }
    use std::os::unix::fs::OpenOptionsExt;
    let mut leases = Vec::new();
    for (path, dev, ino) in &stale {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(
                (rustix::fs::OFlags::NOFOLLOW | rustix::fs::OFlags::NONBLOCK).bits() as i32,
            )
            .open(path)?;
        let m = file.metadata()?;
        if m.dev() != *dev || m.ino() != *ino {
            return Err(invalid("transaction lock replaced"));
        }
        match openpilot_file_lease::WriteLease::acquire(file) {
            Ok(lease) => leases.push(lease),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::Unsupported | ErrorKind::PermissionDenied | ErrorKind::InvalidInput
                ) =>
            {
                leases.clear();
                check_fds(&stale)?;
                break;
            }
            Err(e) => return Err(e.into()),
        }
    }
    for (i, (path, dev, ino)) in stale.iter().enumerate() {
        let m = fs::symlink_metadata(path)?;
        if m.dev() != *dev
            || m.ino() != *ino
            || leases.get(i).map(|lease| lease.exclusive()).transpose()? == Some(false)
        {
            return Err(invalid("Git lock is in use or changed"));
        }
        unlink(path)?;
    }
    Ok(())
}
fn check_fds(locks: &[(PathBuf, u64, u64)]) -> Result<()> {
    for item in fs::read_dir("/proc")? {
        let item = item?;
        if item
            .file_name()
            .to_str()
            .is_none_or(|n| n.parse::<u32>().is_err())
        {
            continue;
        }
        let files = match fs::read_dir(item.path().join("fd")) {
            Ok(v) => v,
            Err(e) if process_gone(&e) => continue,
            Err(e) => return Err(e.into()),
        };
        for file in files {
            match fs::metadata(file?.path()) {
                Ok(m) if locks.iter().any(|(_, d, i)| *d == m.dev() && *i == m.ino()) => {
                    return Err(invalid("Git lock file is open"))
                }
                Ok(_) => (),
                Err(e) if process_gone(&e) => (),
                Err(e) => return Err(e.into()),
            }
        }
    }
    Ok(())
}
fn refs_tx(root: &Path, reference: &str, new: Option<&str>, expected: Option<&str>) -> Result<()> {
    let mut cmd = git_command(root);
    let mut child = cmd
        .args(["update-ref", "--no-deref", "--stdin"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()?;
    let mut stdin = child.stdin.take().unwrap();
    writeln!(stdin, "start")?;
    match (new, expected) {
        (Some(n), Some(o)) => writeln!(stdin, "update {reference} {n} {o}")?,
        (Some(n), None) => writeln!(stdin, "create {reference} {n}")?,
        (None, Some(o)) => writeln!(stdin, "delete {reference} {o}")?,
        (None, None) => (),
    }
    writeln!(stdin, "prepare")?;
    stdin.flush()?;
    // Prepared Git locks may exist even after Git closes their descriptors.
    // Test the same process boundary as a lost update-ref writer.
    #[cfg(test)]
    if std::env::var("DELTA_TEST_CUT").as_deref() == Ok("git-prepared") {
        use std::io::BufRead;
        let mut replies = std::io::BufReader::new(child.stdout.take().unwrap());
        for response in ["start: ok", "prepare: ok"] {
            let mut line = String::new();
            replies.read_line(&mut line)?;
            assert_eq!(line.trim(), response);
        }
        child.kill()?;
        child.wait()?;
        cut("git-prepared");
    }
    writeln!(stdin, "commit")?;
    drop(stdin);
    if !child.wait()?.success() {
        return Err(invalid("Git reference transaction failed"));
    }
    Ok(())
}
fn copy_file_preserve_mtime(source: &Path, dest: &Path) -> Result<()> {
    let meta = fs::symlink_metadata(source)?;
    if !meta.is_file() {
        return Err(invalid("expected regular Git metadata file"));
    }
    let parent = dest.parent().unwrap();
    let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
    std::io::copy(&mut File::open(source)?, tmp.as_file_mut())?;
    tmp.as_file().set_permissions(meta.permissions())?;
    let times = fs::FileTimes::new()
        .set_accessed(meta.accessed()?)
        .set_modified(meta.modified()?);
    tmp.as_file().set_times(times)?;
    tmp.as_file().sync_all()?;
    tmp.persist(dest).map_err(|e| e.error)?;
    sync_directory(parent)
}

fn git_hash_len(root: &Path) -> Result<usize> {
    match git(root, &["rev-parse", "--show-object-format"])?.trim() {
        "sha1" => Ok(20),
        "sha256" => Ok(32),
        _ => Err(invalid("unsupported Git object format")),
    }
}

#[derive(serde::Deserialize, serde::Serialize)]
struct SharedIndexBackup {
    name: String,
    sha256: String,
}

fn is_valid_shared_index_name(name: &str) -> bool {
    name.strip_prefix("sharedindex.").is_some_and(|hex| {
        !hex.is_empty() && hex.len() <= 128 && hex.bytes().all(|b| b.is_ascii_hexdigit())
    })
}

fn validate_git_index_bytes(index: &Path, hash_len: usize) -> Result<()> {
    let meta = fs::symlink_metadata(index)?;
    if !meta.is_file() {
        return Err(invalid("Git index is not a regular file"));
    }
    let bytes = fs::read(index)?;
    if bytes.len() < 12 + hash_len || &bytes[0..4] != b"DIRC" {
        return Err(invalid("corrupt Git index header"));
    }
    let version = u32::from_be_bytes(bytes[4..8].try_into().unwrap());
    if !matches!(version, 2..=4) {
        return Err(invalid("unsupported Git index version"));
    }
    let (body, checksum) = bytes.split_at(bytes.len() - hash_len);
    if checksum.iter().any(|&b| b != 0) {
        let alg = if hash_len == 32 {
            &ring::digest::SHA256
        } else {
            &ring::digest::SHA1_FOR_LEGACY_USE_ONLY
        };
        if ring::digest::digest(alg, body).as_ref() != checksum {
            return Err(invalid("corrupt Git index checksum"));
        }
    }
    Ok(())
}

fn validate_git_index(root: &Path, index: &Path, expected_tree: &str) -> Result<()> {
    let hash_len = git_hash_len(root)?;
    validate_git_index_bytes(index, hash_len)?;
    let out = git_command(root)
        .env("GIT_INDEX_FILE", index)
        .args(["diff-index", "--cached", "--quiet", expected_tree, "--"])
        .output()?;
    if !out.status.success() {
        return Err(invalid("Git index failed tree validation"));
    }
    Ok(())
}

fn load_shared_index_backups(meta: &Path) -> Result<Vec<SharedIndexBackup>> {
    let manifest = meta.join("shared_indexes.json");
    if !exists(&manifest)? {
        return Ok(Vec::new());
    }
    if !fs::symlink_metadata(&manifest)?.is_file() {
        return Err(invalid("backup sharedindex manifest is not a regular file"));
    }
    let items: Vec<SharedIndexBackup> = identity::read_json(&manifest)?;
    for item in &items {
        if !is_valid_shared_index_name(&item.name) || !identity::hex(&item.sha256, 64) {
            return Err(invalid("invalid backup sharedindex metadata"));
        }
    }
    Ok(items)
}

pub(super) fn verify_backup_git(root: &Path, dir: &Path, p: &Plan) -> Result<()> {
    let meta = dir.join("backup/git");
    for name in ["HEAD", "index", "refs.json", "tracking.json"] {
        let path = meta.join(name);
        if !fs::symlink_metadata(&path).is_ok_and(|m| m.is_file()) {
            return Err(invalid(format!("missing or invalid backup Git {name}")));
        }
    }
    let _: RefBackup = identity::read_json(&meta.join("refs.json"))?;
    let _: Vec<(String, Vec<String>)> = identity::read_json(&meta.join("tracking.json"))?;
    let hash_len = git_hash_len(root)?;
    for shared in load_shared_index_backups(&meta)? {
        let path = meta.join(&shared.name);
        if !fs::symlink_metadata(&path).is_ok_and(|m| m.is_file()) {
            return Err(invalid(format!("missing backup Git {}", shared.name)));
        }
        if identity::digest(&path)? != shared.sha256 {
            return Err(invalid(format!("backup Git {} digest mismatch", shared.name)));
        }
        validate_git_index_bytes(&path, hash_len)?;
    }
    let index = meta.join("index");
    let sha_path = meta.join("index.sha256");
    if exists(&sha_path)? {
        if !fs::symlink_metadata(&sha_path)?.is_file() {
            return Err(invalid("backup Git index digest is not a regular file"));
        }
        let expected = fs::read_to_string(&sha_path)?;
        let expected = expected.trim();
        if !identity::hex(expected, 64) || identity::digest(&index)? != expected {
            return Err(invalid("backup Git index digest mismatch"));
        }
    }
    validate_git_index(root, &index, &p.previous)
}

fn git_config_bool(root: &Path, key: &str) -> Result<Option<bool>> {
    let out = git_command(root)
        .args(["config", "--bool", "--get", key])
        .output()?;
    if out.status.code() == Some(1) {
        return Ok(None);
    }
    if !out.status.success() {
        return Err(invalid(format!("cannot read Git config {key}")));
    }
    match String::from_utf8_lossy(&out.stdout).trim() {
        "true" => Ok(Some(true)),
        "false" => Ok(Some(false)),
        _ => Err(invalid(format!("invalid boolean Git config {key}"))),
    }
}

fn git_config_str(root: &Path, key: &str) -> Result<Option<String>> {
    let out = git_command(root).args(["config", "--get", key]).output()?;
    if out.status.code() == Some(1) {
        return Ok(None);
    }
    if !out.status.success() {
        return Err(invalid(format!("cannot read Git config {key}")));
    }
    Ok(Some(
        String::from_utf8(out.stdout)
            .map_err(|_| invalid(format!("invalid Git config {key}")))?
            .trim()
            .to_owned(),
    ))
}

fn can_seed_index(root: &Path, gd: &Path, backup_index: &Path, p: &Plan) -> Result<bool> {
    if p.entries.iter().any(|e| e.is_source_asset) {
        return Ok(false);
    }
    if git_config_bool(root, "core.splitIndex")? == Some(true)
        || git_config_bool(root, "core.sparseCheckout")? == Some(true)
        || git_config_bool(root, "index.sparse")? == Some(true)
        || git_config_bool(root, "core.trustctime")? == Some(false)
        || git_config_bool(root, "core.fileMode")? == Some(false)
    {
        return Ok(false);
    }
    if let Some(check_stat) = git_config_str(root, "core.checkStat")? {
        if !check_stat.eq_ignore_ascii_case("default") {
            return Ok(false);
        }
    }
    for item in fs::read_dir(gd)? {
        let item = item?;
        if item
            .file_name()
            .to_string_lossy()
            .starts_with("sharedindex.")
        {
            return Ok(false);
        }
    }
    let out = git_command(root)
        .env("GIT_INDEX_FILE", backup_index)
        .args(["ls-files", "-v", "--sparse", "-z"])
        .output()?;
    if !out.status.success() {
        return Ok(false);
    }
    for entry in out.stdout.split(|&b| b == 0) {
        if entry.is_empty() {
            continue;
        }
        if !entry.starts_with(b"H ") || entry.ends_with(b"/") {
            return Ok(false);
        }
    }
    Ok(true)
}

pub(super) fn backup(root: &Path, dir: &Path, p: &Plan) -> Result<()> {
    if checkout_sha(root)? != p.previous
        || activation::active_generation(root)?.file_name() != Some(p.old_gen.as_ref())
    {
        return Err(invalid("active source or generation changed"));
    }
    verify_boot_paths(root, root, &p.target)?;
    let old = root.join(STORE).join(&p.old_gen);
    let gen = root.join(STORE).join(&p.new_gen);
    let d: Descriptor = identity::read_json(&gen.join(".runtime-release.json"))?;
    d.validate(&p.target)?;
    identity::verify_generation(&gen, &d)?;
    let dest = dir.join("backup");
    remove_tree(&dest)?;
    fs::create_dir(&dest)?;
    let meta = dest.join("git");
    fs::create_dir(&meta)?;
    check_collisions(root, p.entries.iter())?;
    for e in &p.entries {
        let parent = e.path.parent().unwrap();
        if verify_parents(root, &e.path).is_ok()
            && exists(&root.join(parent).join(scratch_name(&p.nonce)))?
        {
            return Err(invalid("unowned temporary file in checkout"));
        }
    }
    for e in &p.entries {
        if e.op != 'D' {
            verify_parents(&dir.join("new"), &e.path)?;
            let src = dir.join("new").join(&e.path);
            let m = fs::symlink_metadata(&src)?;
            if m.is_symlink() != e.is_symlink
                || (!m.is_symlink()
                    && (!m.is_file() || (m.permissions().mode() & 0o7777) != (e.mode & 0o777)))
                || digest(&src)? != e.sha256
            {
                return Err(invalid("staged file integrity mismatch"));
            }
        }
        if e.op != 'A' {
            if e.is_source_asset {
                owned_source(root, &old, &e.path)?;
            }
            copy_entry(&root.join(&e.path), &dest, &e.path)?;
        }
    }
    let gd = gitdir(root)?;
    for parent in [&gd, &root.join("rust")] {
        if exists(&parent.join(scratch_name(&p.nonce)))? {
            return Err(invalid("temporary file collision"));
        }
    }
    for path in locks(root, p)? {
        if exists(&gd.join(path))? {
            return Err(invalid("pre-existing Git lock"));
        }
    }
    if !fs::symlink_metadata(gd.join("HEAD"))?.is_file() {
        return Err(invalid("Git HEAD is not a regular file"));
    }
    copy_entry(&gd.join("HEAD"), &meta, Path::new("HEAD"))?;
    let hash_len = git_hash_len(root)?;
    let mut shared_names = Vec::new();
    for item in fs::read_dir(&gd)? {
        let item = item?;
        let name = item.file_name();
        let Some(name_str) = name.to_str() else {
            if name.to_string_lossy().starts_with("sharedindex.") {
                return Err(invalid("non-UTF8 Git sharedindex filename"));
            }
            continue;
        };
        if name_str.starts_with("sharedindex.") {
            if !is_valid_shared_index_name(name_str) {
                return Err(invalid("invalid Git sharedindex filename"));
            }
            shared_names.push(name_str.to_owned());
        }
    }
    shared_names.sort();
    let mut shared_backups = Vec::with_capacity(shared_names.len());
    for name in shared_names {
        let src = gd.join(&name);
        if !fs::symlink_metadata(&src)?.is_file() {
            return Err(invalid("Git sharedindex is not a regular file"));
        }
        let dst = meta.join(&name);
        copy_file_preserve_mtime(&src, &dst)?;
        validate_git_index_bytes(&dst, hash_len)?;
        let sha256 = identity::digest(&dst)?;
        shared_backups.push(SharedIndexBackup { name, sha256 });
    }
    if !shared_backups.is_empty() {
        json(&meta.join("shared_indexes.json"), &shared_backups)?;
    }
    let backup_index = meta.join("index");
    copy_file_preserve_mtime(&gd.join("index"), &backup_index)?;
    validate_git_index(root, &backup_index, &p.previous)?;
    let index_sha = identity::digest(&backup_index)?;
    atomic(&meta.join("index.sha256"), format!("{index_sha}\n").as_bytes())?;
    let reference = refname(root, p)?;
    let oid = reference
        .as_ref()
        .and_then(|r| git(root, &["rev-parse", "--verify", r]).ok())
        .map(|v| v.trim().to_owned());
    json(&meta.join("refs.json"), &RefBackup { reference, oid })?;
    let tracking = tracking(root, p);
    json(&meta.join("tracking.json"), &tracking?)?;
    syncfs(&dest)?;
    atomic(&dest.join("COMPLETE"), b"1")?;
    sync_directory(dir)
}
fn tracking(root: &Path, p: &Plan) -> Result<Vec<(String, Vec<String>)>> {
    let mut out = Vec::new();
    if let Some(b) = &p.branch {
        for name in ["remote", "merge"] {
            let key = format!("branch.{b}.{name}");
            let r = git_command(root)
                .args(["config", "--local", "--null", "--get-all", &key])
                .output()?;
            if !r.status.success() && r.status.code() != Some(1) {
                return Err(invalid("cannot read tracking configuration"));
            }
            out.push((
                key,
                String::from_utf8(r.stdout)
                    .map_err(|_| invalid("invalid tracking value"))?
                    .split_terminator('\0')
                    .map(str::to_string)
                    .collect(),
            ));
        }
    }
    Ok(out)
}
fn set_tracking(root: &Path, dir: &Path, values: &[(String, Vec<String>)]) -> Result<()> {
    // Build from the live config to preserve unrelated keys. Git's transient
    // config lock is confined to the transaction even if power is lost.
    let gd = gitdir(root)?;
    if exists(&gd.join("config.lock"))? {
        return Err(invalid("Git config is busy"));
    }
    let config = gd.join("config");
    let snapshot = fs::read(&config)?;
    let private = dir.join("tracking-config");
    unlink(&dir.join("tracking-config.lock"))?;
    fs::write(&private, &snapshot)?;
    for (k, vals) in values {
        let status = git_command(root)
            .args(["config", "--file"])
            .arg(&private)
            .args(["--unset-all", k])
            .status()?;
        if !status.success() && status.code() != Some(5) {
            return Err(invalid("cannot clear tracking metadata"));
        }
        for v in vals {
            output(
                git_command(root)
                    .args(["config", "--file"])
                    .arg(&private)
                    .args(["--add", k, v]),
            )?;
        }
    }
    if exists(&gd.join("config.lock"))? || fs::read(&config)? != snapshot {
        return Err(invalid("concurrent Git config change"));
    }
    fs::set_permissions(&private, fs::metadata(&config)?.permissions())?;
    write_live(
        &private,
        &gd,
        Path::new("config"),
        dir.file_name().unwrap().to_str().unwrap(),
    )?;
    unlink(&private)
}
// A new local branch can be packed during trial. Deleting it with update-ref
// can acquire packed-refs.lock, which is outside this journal's lock set.
fn forget_new_branch(gd: &Path, dir: &Path, p: &Plan, r: &str) -> Result<()> {
    let packed = gd.join("packed-refs");
    let lock = gd.join("packed-refs.lock");
    if exists(&lock)? {
        return Err(invalid("packed refs are busy"));
    }
    if exists(&packed)? {
        let original = fs::read(&packed)?;
        let mut updated = Vec::with_capacity(original.len());
        let expected = format!("{} {r}", p.target);
        for line in original.split_inclusive(|b| *b == b'\n') {
            let bytes = line.strip_suffix(b"\n").unwrap_or(line);
            if bytes == expected.as_bytes() {
                continue;
            }
            if bytes.splitn(2, |b| *b == b' ').nth(1) == Some(r.as_bytes()) {
                return Err(invalid("new branch changed while packed"));
            }
            updated.extend_from_slice(line);
        }
        if updated != original {
            let tmp = dir.join("restored-packed-refs");
            atomic(&tmp, &updated)?;
            fs::set_permissions(&tmp, fs::metadata(&packed)?.permissions())?;
            if exists(&lock)? || fs::read(&packed)? != original {
                return Err(invalid("concurrent packed-ref change"));
            }
            write_live(&tmp, gd, Path::new("packed-refs"), &p.nonce)?;
        }
    }
    let loose = gd.join(r);
    if exists(&loose)? {
        if !fs::symlink_metadata(&loose)?.is_file()
            || fs::read_to_string(&loose)?.trim() != p.target
        {
            return Err(invalid("new loose branch changed"));
        }
        unlink(&loose)?;
    }
    Ok(())
}
pub(super) fn change_git(root: &Path, dir: &Path, p: &Plan, restore: bool) -> Result<()> {
    let meta = dir.join("backup/git");
    let refs: RefBackup = identity::read_json(&meta.join("refs.json"))?;
    let gd = gitdir(root)?;
    if let Some(r) = &refs.reference {
        if Some(r) != refname(root, p)?.as_ref() {
            return Err(invalid("branch identity changed"));
        }
        let current = git(root, &["rev-parse", "--verify", r])
            .ok()
            .map(|v| v.trim().to_owned());
        let desired = if restore {
            refs.oid.as_deref()
        } else {
            Some(p.target.as_str())
        };
        if current.as_deref() != desired {
            if current != refs.oid && current.as_deref() != Some(&p.target) {
                return Err(invalid("external branch change"));
            }
            if restore && desired.is_none() {
                forget_new_branch(&gd, dir, p, r)?;
            } else {
                refs_tx(root, r, desired, current.as_deref())?;
            }
        }
    }
    if restore {
        verify_backup_git(root, dir, p)?;
        write_live(&meta.join("HEAD"), &gd, Path::new("HEAD"), &p.nonce)?;
        for shared in load_shared_index_backups(&meta)? {
            write_live_preserving_mtime(
                &meta.join(&shared.name),
                &gd,
                Path::new(&shared.name),
                &p.nonce,
            )?;
        }
        write_live_preserving_mtime(&meta.join("index"), &gd, Path::new("index"), &p.nonce)?;
        let saved: Vec<(String, Vec<String>)> = identity::read_json(&meta.join("tracking.json"))?;
        if tracking(root, p)? != saved {
            set_tracking(root, dir, &saved)?;
        }
    } else {
        verify_backup_git(root, dir, p)?;
        let head = refs
            .reference
            .as_ref()
            .map_or_else(|| format!("{}\n", p.target), |r| format!("ref: {r}\n"));
        let head_file = dir.join("target-head");
        atomic(&head_file, head.as_bytes())?;
        fs::set_permissions(&head_file, fs::metadata(meta.join("HEAD"))?.permissions())?;
        write_live(&head_file, &gd, Path::new("HEAD"), &p.nonce)?;
        // read-tree may leave its lock after a power cut. Build the index
        // privately before atomically publishing it in the real Git directory.
        let idx = dir.join("target-index");
        unlink(&idx)?;
        unlink(&dir.join("target-index.lock"))?;
        let backup_index = meta.join("index");
        let run_read_tree = |index_path: &Path| {
            output(
                git_command(root)
                    .env("GIT_INDEX_FILE", index_path)
                    .args([
                        "-c",
                        "core.splitIndex=false",
                        "read-tree",
                        "--reset",
                        &p.target,
                    ]),
            )
        };
        if can_seed_index(root, &gd, &backup_index, p)? {
            #[cfg(test)]
            cut("before-private-index-copy");
            copy_file_preserve_mtime(&backup_index, &idx)?;
            #[cfg(test)]
            cut("before-read-tree");
            if run_read_tree(&idx).is_err() {
                unlink(&idx)?;
                unlink(&dir.join("target-index.lock"))?;
                run_read_tree(&idx)?;
            }
        } else {
            #[cfg(test)]
            cut("before-read-tree");
            run_read_tree(&idx)?;
        }
        validate_git_index(root, &idx, &p.target)?;
        #[cfg(test)]
        cut("before-index-publish");
        write_live_preserving_mtime(&idx, &gd, Path::new("index"), &p.nonce)?;
        if let (Some(b), Some((remote, merge))) = (&p.branch, &p.tracking) {
            let values = vec![
                (format!("branch.{b}.remote"), vec![remote.clone()]),
                (format!("branch.{b}.merge"), vec![merge.clone()]),
            ];
            if tracking(root, p)? != values {
                set_tracking(root, dir, &values)?;
            }
        }
    }
    syncfs(root)
}
