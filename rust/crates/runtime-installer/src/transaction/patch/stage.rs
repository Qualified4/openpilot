use super::*;

/// Whether a change to `path` can affect neither the runtime package nor
/// anything the running system reads from the checkout. Packages are built
/// without `docs/` and the Markdown files at the top level; `RELEASES.md` is
/// the exception, read on the device for the release notes. Anything not
/// known to be documentation counts as runtime.
fn documentation(path: &Path) -> bool {
    path.starts_with("docs")
        || (path.parent() == Some(Path::new(""))
            && path.extension().is_some_and(|ext| ext == "md")
            && path != Path::new("RELEASES.md"))
}

/// Seals the files of the generation `old` again under `target`, a commit that
/// differs from `previous` only in documentation and has no release of its
/// own. Every boot check pairs HEAD with the package's source commit, so HEAD
/// cannot move alone: this gives the new commit its package without a download.
fn reseal(old: &Path, pkg: &Path, previous: &str, target: &str) -> Result<Descriptor> {
    let mut d: Descriptor = identity::read_json(&old.join(".runtime-release.json"))?;
    d.validate(previous)?;
    let name = Path::new("rust/runtime-manifest.json");
    let (sealed, resealed) = (old.join(name), pkg.join(name));
    if identity::digest(&sealed)? != d.manifest_sha256 {
        return Err(invalid("installed manifest differs from its release"));
    }
    let manifest: identity::Manifest = identity::read_json(&sealed)?;
    manifest.validate(previous)?;
    let mut value: serde_json::Value = identity::read_json(&sealed)?;
    value["source_commit"] = target.into();
    archive::real_directory(pkg, Path::new("rust"))?;
    fs::write(&resealed, serde_json::to_vec_pretty(&value)?)?;
    for artifact in &manifest.files {
        let parent = artifact
            .path
            .parent()
            .ok_or_else(|| invalid("artifact has no parent"))?;
        archive::real_directory(pkg, parent)?;
        delta::place(
            &old.join(&artifact.path),
            &pkg.join(&artifact.path),
            delta::mode(artifact.executable),
        )?;
    }
    let unpacked_bytes = d
        .archive
        .unpacked_bytes
        .checked_sub(fs::metadata(&sealed)?.len())
        .and_then(|n| n.checked_add(fs::metadata(&resealed).ok()?.len()))
        .ok_or_else(|| invalid("package size overflow"))?;
    d.source_commit = target.into();
    d.manifest_sha256 = identity::digest(&resealed)?;
    // No archive of this package exists: the delta-only form says so.
    d.archive = identity::Archive {
        name: format!("openpilot-rust-{target}-aarch64.tar.gz"),
        sha256: d.manifest_sha256.clone(),
        bytes: 1,
        unpacked_bytes,
    };
    d.blobs.clear();
    d.validate(target)?;
    fs::write(
        pkg.join(".runtime-release.json"),
        serde_json::to_vec_pretty(&d)?,
    )?;
    Ok(d)
}

/// `runtime_change` is a changed path that needs the target's own package;
/// without one, a target that has no release keeps the files of `old`.
#[allow(clippy::too_many_arguments)]
fn generation(
    root: &Path,
    old: &Path,
    previous: &str,
    runtime_change: Option<&Path>,
    staging: &Path,
    target: &str,
    offline: Option<&(PathBuf, PathBuf)>,
    reserve: u64,
    download: &impl Download,
) -> Result<(tempfile::TempDir, Descriptor, u64)> {
    let pkg = tempfile::Builder::new()
        .prefix(".pending-")
        .tempdir_in(staging)?;
    let descriptor_path = pkg.path().join(".runtime-release.json");
    let base = format!("{RELEASE_ROOT}/runtime-{target}");
    if let Some((_, src)) = offline {
        crate::copy_bounded(src, &descriptor_path, identity::MAX_JSON_BYTES)?;
    } else {
        let published = download.download(
            &format!("{base}/runtime-release.json"),
            &descriptor_path,
            identity::MAX_JSON_BYTES,
        );
        match (published, runtime_change) {
            (Err(Error::NotFound(_)), None) => {
                println!("No runtime release for {target}: only documentation changed, so the installed runtime is kept");
                let d = reseal(old, pkg.path(), previous, target)?;
                identity::verify_generation(pkg.path(), &d)?;
                return Ok((pkg, d, 0));
            }
            (Err(error @ Error::NotFound(_)), Some(path)) => {
                return Err(invalid(format!(
                    "{error}; {} changed, so this update needs its own runtime release",
                    path.display()
                )));
            }
            (result, _) => result?,
        }
    }
    let d: Descriptor = identity::read_json(&descriptor_path)?;
    d.validate(target)?;
    let package_bytes;
    if let Some((file, _)) = offline {
        if d.delta_only() {
            return Err(invalid("delta-only release requires the online blob store"));
        }
        package_bytes = d.archive.unpacked_bytes;
        crate::ensure_space(staging, reserve, d.archive.unpacked_bytes)?;
        if fs::metadata(file)?.len() != d.archive.bytes
            || identity::digest(file)? != d.archive.sha256
        {
            return Err(invalid("invalid offline archive"));
        }
        archive::extract(file, pkg.path(), &d)?;
    } else {
        let index;
        let source = if d.blobs.is_empty() {
            let tmp = tempfile::NamedTempFile::new_in(staging)?;
            download.download(
                &format!("{base}/{}", delta::INDEX_ASSET),
                tmp.path(),
                identity::MAX_JSON_BYTES,
            )?;
            index = identity::read_json::<identity::DeltaIndex>(tmp.path())?;
            index.validate(&d)?;
            delta::Source::Store(&index)
        } else {
            delta::Source::Release
        };
        package_bytes = delta::install_reserved(
            root,
            &[root.to_owned()],
            pkg.path(),
            &d,
            source,
            download,
            &Progress::start(None, None),
            reserve,
        )?
        .need_bytes;
    }
    identity::verify_generation(pkg.path(), &d)?;
    Ok((pkg, d, package_bytes))
}

#[allow(clippy::too_many_arguments)]
pub(in crate::transaction) fn stage(
    root: &Path,
    source: &Path,
    staging: &Path,
    previous: &str,
    target: &str,
    branch: Option<String>,
    tracking: Option<(String, String)>,
    offline: Option<&(PathBuf, PathBuf)>,
    reserve: u64,
    download: &impl Download,
) -> Result<String> {
    let _package = crate::package_lock(root)?;
    let finalized = staging.join("finalized");
    if exists(&finalized)? {
        directory_identity(&finalized)?;
    }
    let prior = if finalized.join(READY).exists() {
        let ready = read_ready(&finalized)?;
        ready.validate()?;
        Some(ready)
    } else {
        None
    };
    if let Some(ready) = &prior {
        let dir = staging.join("delta").join(&ready.nonce);
        if dir.join("plan.json").is_file() && finalized.join(".git").exists() {
            let plan: Plan = identity::read_json(&dir.join("plan.json"))?;
            plan.validate(&dir)?;
            finish_stub(&finalized, &plan)?;
        }
    }
    let legacy_directory = if finalized.join(".git").exists() {
        let ready = prior
            .as_ref()
            .ok_or_else(|| invalid("existing checkout does not have an update identity"))?;
        if checkout_sha(&finalized)? != ready.target_commit
            || mounted_below(&finalized)?
            || !disposable_checkout(&finalized)?
        {
            return Err(invalid("cannot retire existing checkout"));
        }
        Some(directory_identity(&finalized)?)
    } else {
        None
    };
    reclaim(root, staging, prior.as_ref().map(|r| r.nonce.as_str()))?;
    let parent = staging.join("delta");
    if let Some(r) = prior.as_ref().filter(|_| legacy_directory.is_none()) {
        let plan: Plan = identity::read_json(&parent.join(&r.nonce).join("plan.json"))?;
        if r.target_commit == target
            && r.previous_commit == previous
            && plan.branch == branch
            && plan.tracking == tracking
        {
            return Ok(target.to_owned());
        }
    }
    if git(root, &["rev-parse", "--absolute-git-dir"])?.trim()
        != root.join(".git").to_string_lossy()
    {
        return Err(invalid("delta requires an independent checkout"));
    }
    if let Some(b) = &branch {
        git(root, &["check-ref-format", "--branch", b])?;
    }
    verify_boot_paths(root, source, target)?;
    let old = activation::active_generation(root)?;
    if !old
        .file_name()
        .unwrap()
        .to_string_lossy()
        .starts_with(&format!("gen-{previous}-"))
    {
        return Err(invalid("runtime and checkout are not paired"));
    }
    let raw = git(
        source,
        &[
            "diff-tree",
            "--no-commit-id",
            "-r",
            "-z",
            "--no-renames",
            "--no-abbrev",
            "--raw",
            previous,
            target,
        ],
    )?;
    let mut fields = raw.split_terminator('\0');
    let mut entries = BTreeMap::new();
    let mut growth = 64u64 << 20;
    let mut objects = String::new();
    while let Some(h) = fields.next() {
        let f: Vec<_> = h.trim_start_matches(':').split_whitespace().collect();
        let path = PathBuf::from(fields.next().ok_or_else(|| invalid("missing diff path"))?);
        safe_path(&path)?;
        if f.len() != 5 {
            return Err(invalid("invalid raw diff"));
        }
        let op = match f[4] {
            "A" => 'A',
            "M" | "T" => 'M',
            "D" => 'D',
            _ => return Err(invalid("unsupported diff operation")),
        };
        let mode = u32::from_str_radix(f[if op == 'D' { 0 } else { 1 }], 8)
            .map_err(|_| invalid("invalid diff mode"))?;
        if !matches!(mode, 0o100644 | 0o100755 | 0o120000) {
            return Err(invalid("unsupported tree entry"));
        }
        if PROTECTED.iter().any(|p| Path::new(p) == path) && (op == 'D' || mode != 0o100755) {
            return Err(invalid("update removes an executable boot path"));
        }
        if op != 'D' {
            objects.push_str(f[3]);
            objects.push('\n');
        }
        if op != 'A' {
            verify_parents(root, &path)?;
        }
        if op != 'A' {
            if let Ok(m) = fs::symlink_metadata(root.join(&path)) {
                growth += m.len();
            }
        }
        entries.insert(
            path.clone(),
            Entry {
                is_source_asset: identity::source_asset(&path),
                path,
                op,
                mode,
                sha256: String::new(),
                is_symlink: mode == 0o120000,
            },
        );
    }
    let import = !git_command(root)
        .args(["cat-file", "-e", target])
        .output()?
        .status
        .success();
    if import {
        // --source may be updated's merged checkout. Bound all objects
        // reachable only on the incoming side, including skipped history.
        let list = git(
            source,
            &[
                "rev-list",
                "--objects",
                "--no-object-names",
                target,
                &format!("^{previous}"),
            ],
        )?;
        objects.push_str(&list);
    }
    if !objects.is_empty() {
        let mut input = tempfile::tempfile()?;
        input.write_all(objects.as_bytes())?;
        use std::io::Seek;
        input.rewind()?;
        let sizes = output(
            git_command(source)
                .arg("cat-file")
                .arg("--batch-check=%(objectsize)")
                .stdin(input),
        )?;
        for size in sizes.lines() {
            growth = growth
                .checked_add(size.parse().map_err(|_| invalid("invalid object size"))?)
                .ok_or_else(|| invalid("source size overflow"))?;
        }
    }
    let floor = reserve.max(5 << 30);
    crate::ensure_space(staging, floor, growth)?;
    check_collisions(root, entries.values().filter(|e| !e.is_source_asset))?;

    fs::create_dir_all(&parent)?;
    let dir = tempfile::Builder::new()
        .prefix("")
        .rand_bytes(12)
        .tempdir_in(&parent)?;
    let nonce = dir.path().file_name().unwrap().to_str().unwrap().to_owned();
    let runtime_change = entries
        .keys()
        .find(|path| !documentation(path))
        .map(PathBuf::as_path);
    let (pkg, d, package_bytes) = generation(
        root,
        &old,
        previous,
        runtime_change,
        dir.path(),
        target,
        offline,
        floor + growth,
        download,
    )?;
    let new_gen = format!("gen-{target}-{}-{nonce}", d.archive.sha256);
    let new = dir.path().join("new");
    fs::create_dir(&new)?;
    let idx = dir.path().join("stage-index");
    output(
        git_command(source)
            .env("GIT_INDEX_FILE", &idx)
            .args(["read-tree", target]),
    )?;
    // When an asset leaves the package, restore its Git representation or
    // remove the former package-owned file if the target no longer tracks it.
    for path in identity::SOURCE_ASSETS.map(PathBuf::from) {
        if pkg.path().join(&path).is_file()
            || !old.join(&path).is_file()
            || entries.contains_key(&path)
        {
            continue;
        }
        owned_source(root, &old, &path)?;
        let tree = output(
            git_command(source)
                .args(["ls-tree", target, "--"])
                .arg(&path),
        )?;
        let (op, mode) = if tree.is_empty() {
            ('D', 0o100644)
        } else {
            let mode = tree
                .split_whitespace()
                .next()
                .ok_or_else(|| invalid("missing asset mode"))?;
            (
                'M',
                u32::from_str_radix(mode, 8).map_err(|_| invalid("invalid asset mode"))?,
            )
        };
        entries.insert(
            path.clone(),
            Entry {
                path,
                op,
                mode,
                sha256: String::new(),
                is_symlink: mode == 0o120000,
                is_source_asset: true,
            },
        );
    }
    let checkout: Vec<_> = entries
        .values()
        .filter(|e| e.op != 'D' && (!e.is_source_asset || !pkg.path().join(&e.path).is_file()))
        .collect();
    if !checkout.is_empty() {
        let list = tempfile::tempfile()?;
        let mut list = std::io::BufWriter::new(list);
        for e in checkout {
            list.write_all(e.path.as_os_str().as_encoded_bytes())?;
            list.write_all(&[0])?;
        }
        use std::io::Seek;
        list.flush()?;
        list.get_mut().rewind()?;
        output(
            git_command(source)
                .env("GIT_INDEX_FILE", &idx)
                .env("GIT_DIR", gitdir(source)?)
                .env("GIT_WORK_TREE", &new)
                .env("GIT_ATTR_SOURCE", target)
                .current_dir(&new)
                .args(["checkout-index", "-z", "--stdin"])
                .arg(format!("--prefix={}/", new.display()))
                .stdin(Stdio::from(list.into_inner().map_err(|e| e.into_error())?)),
        )?;
    }
    fs::remove_file(idx)?;
    for path in identity::SOURCE_ASSETS.map(PathBuf::from) {
        let src = pkg.path().join(&path);
        if !src.is_file() {
            continue;
        }
        verify_parents(root, &path)?;
        let existed = exists(&root.join(&path))?;
        if existed {
            owned_source(root, &old, &path)?;
        }
        if existed
            && fs::symlink_metadata(root.join(&path))?.is_file()
            && digest(&root.join(&path))? == digest(&src)?
            && !entries.contains_key(&path)
        {
            continue;
        }
        copy_entry(&src, &new, &path)?;
        entries.insert(
            path.clone(),
            Entry {
                path,
                op: if existed { 'M' } else { 'A' },
                mode: 0o100644,
                sha256: String::new(),
                is_symlink: false,
                is_source_asset: true,
            },
        );
    }
    check_collisions(root, entries.values())?;
    for e in entries.values_mut() {
        if e.op != 'D' {
            if !e.is_symlink {
                let file = new.join(&e.path);
                if !fs::symlink_metadata(&file)?.is_file() {
                    return Err(invalid("checkout-index did not produce a regular file"));
                }
                fs::set_permissions(file, fs::Permissions::from_mode(e.mode & 0o777))?;
            }
            e.sha256 = digest(&new.join(&e.path))?;
        }
    }
    let plan = Plan {
        schema: 1,
        nonce,
        previous: previous.into(),
        target: target.into(),
        branch,
        tracking,
        old_gen: old.file_name().unwrap().to_str().unwrap().into(),
        new_gen,
        entries: entries.into_values().collect(),
        legacy_directory,
        need_bytes: growth
            .checked_add(package_bytes)
            .ok_or_else(|| invalid("delta size overflow"))?,
    };
    plan.validate(dir.path())?;
    if checkout_sha(root)? != previous || activation::active_generation(root)? != old {
        return Err(invalid("active checkout changed while staging"));
    }
    if import {
        output(
            git_command(root)
                .args([
                    "fetch",
                    "--no-auto-maintenance",
                    "--no-tags",
                    "--no-write-fetch-head",
                    "--",
                ])
                .arg(source)
                .arg(target),
        )?;
    }
    json(&dir.path().join("plan.json"), &plan)?;
    sync_directory(&parent)?;
    let _dir = dir.keep();
    let pins = archive::real_directory(root, Path::new("rust/.runtime-packages/.pins"))?;
    for name in [&plan.old_gen, &plan.new_gen] {
        atomic(&pins.join(name), b"")?;
    }
    fs::rename(pkg.path(), root.join(STORE).join(&plan.new_gen))?;
    syncfs(root)?;

    fs::create_dir_all(&finalized)?;
    atomic(&finalized.join(".overlay_consistent"), b"")?;
    if let Some(id) = legacy_directory {
        unchanged_directory(&finalized, id)?;
    }
    #[cfg(test)]
    cut("before-publish");
    json(&finalized.join(READY), &plan.ready())?;
    #[cfg(test)]
    cut("after-publish");
    finish_stub(&finalized, &plan)?;
    sync_directory(staging)?;
    reclaim(root, staging, Some(&plan.nonce))?;
    remove_tree(&root.join(delta::BLOB_STORE))?;
    prepared(&stage_producer(root, previous, target), &plan.ready());
    Ok(target.into())
}
pub(super) fn finish_stub(finalized: &Path, p: &Plan) -> Result<()> {
    let Some(id) = p.legacy_directory else {
        return Ok(());
    };
    unchanged_directory(finalized, id)?;
    if read_ready(finalized)? != p.ready() || mounted_below(finalized)? {
        return Err(invalid("legacy candidate changed during publication"));
    }
    for item in fs::read_dir(finalized)? {
        let item = item?;
        if item.file_name() == READY || item.file_name() == ".overlay_consistent" {
            continue;
        }
        if item.file_type()?.is_dir() {
            remove_tree(&item.path())?;
        } else {
            unlink(&item.path())?;
        }
    }
    sync_directory(finalized)
}
