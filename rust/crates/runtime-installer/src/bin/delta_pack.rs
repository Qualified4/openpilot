//! Release tool:
//! `openpilot-runtime-delta-pack [--from-dir ROOT BASE] [--store-generation N] [--store-sizes FILE] ARTIFACTS OUT`
//! writes the per-file assets, `runtime-delta.json` and `delta-assets.txt` (store tag, asset).
//! `--from-dir ROOT BASE` seals ARTIFACTS/runtime-manifest.json against
//! BASE/{runtime-release,runtime-manifest,runtime-delta}.json. ROOT holds
//! missing files by manifest path. Without a size inventory it must be complete.
//! `--delta-bytes OLD_MANIFEST INDEX` prints what a device holding the old
//! package downloads.
//! `--verify-store-sizes INDEX STORE_SIZES` is the publish gate: it lists every
//! blob of INDEX that is missing from the store listing or has another size,
//! and exits non-zero if there is one.
//!
//! `--store-sizes` takes the store's current assets, one
//! `<blob-<sha256>.gz | sha256> <size>` per line (spaces or a tab; blank lines
//! and `#` comments skipped). A blob already in the store keeps the store's
//! size in the index, because the store's bytes may come from another gzip
//! encoder and the installer only accepts a download of exactly
//! `packed_bytes`. Its local blob is removed and it is listed in
//! `delta-store-reused.txt` (`<tag>\t<asset>\t<size>`); `delta-assets.txt`
//! still lists every blob.
//!
//! `--verify-usbgpu-models MANIFEST REPO_ROOT` is the eGPU model gate: every
//! selectable (non-retired) catalog model must ship its three native companion
//! files under `rust/bin/usbgpu-assets/models/<sha256>/`, byte-identical to
//! `device-inputs/usbgpu-models/<sha256>/` and not executable. A model whose
//! catalog entry sets `"python_only": true` (run only by carrot's
//! precompiled_worker.py) ships no companions, and any it has are extra. Both trees are
//! compared in both directions; any missing, extra, hidden, linked, aliased or
//! differing path is listed and the exit is non-zero. The same check runs
//! before packing with `--verify-usbgpu-models REPO_ROOT` and then writes
//! nothing when it fails.
//!
//! Model and inventory gates run only in this host tool.
use openpilot_runtime_installer::{pack, Result};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Write,
    path::{Path, PathBuf},
};

const INDEX_ASSET: &str = "runtime-delta.json";
const REUSED_ASSETS: &str = "delta-store-reused.txt";
const USAGE: &str =
    "usage: openpilot-runtime-delta-pack [--from-dir ROOT BASE] [--store-generation N] [--store-sizes FILE] \
                     [--verify-usbgpu-models REPO_ROOT] ARTIFACTS OUT \
                     | --delta-bytes OLD_MANIFEST INDEX | --verify-store-sizes INDEX STORE_SIZES \
                     | --verify-usbgpu-models MANIFEST REPO_ROOT | --verify-visiond-models MANIFEST";

/// One parsed command line.
#[derive(Debug, PartialEq, Eq)]
enum Command {
    DeltaBytes { old: PathBuf, index: PathBuf },
    VerifyStoreSizes { index: PathBuf, sizes: PathBuf },
    VerifyUsbgpuModels { manifest: PathBuf, repo: PathBuf },
    VerifyVisiondModels(PathBuf),
    Pack(PackArgs),
}

#[derive(Debug, PartialEq, Eq)]
struct PackArgs {
    store: pack::BlobStore,
    from_dir: Option<(PathBuf, PathBuf)>,
    store_sizes: Option<PathBuf>,
    verify_models: Option<PathBuf>,
    artifacts: PathBuf,
    out: PathBuf,
}

fn main() {
    let args: Vec<PathBuf> = std::env::args_os().skip(1).map(Into::into).collect();
    let command = match parse(&args) {
        Ok(command) => command,
        Err(why) => {
            eprintln!("runtime delta pack: {why}");
            eprintln!("{USAGE}");
            std::process::exit(2);
        }
    };
    let result = match command {
        Command::DeltaBytes { old, index } => pack::delta_bytes(&old, &index)
            .map(|(files, bytes)| println!("delta_files={files} delta_bytes={bytes}")),
        Command::VerifyStoreSizes { index, sizes } => verify_cli(&index, &sizes),
        Command::VerifyUsbgpuModels { manifest, repo } => models_cli(&manifest, &repo),
        Command::VerifyVisiondModels(manifest) => verify_visiond_models(&manifest),
        Command::Pack(args) => pack_cli(args),
    };
    if let Err(error) = result {
        eprintln!("runtime delta pack: {error}");
        std::process::exit(1);
    }
}

fn is_flag(arg: &Path) -> bool {
    arg.to_string_lossy().starts_with("--")
}

fn parse(args: &[PathBuf]) -> std::result::Result<Command, String> {
    let flag = |arg: &PathBuf, name: &str| arg.as_os_str() == name;
    match args {
        [f, manifest] if flag(f, "--verify-visiond-models") && !is_flag(manifest) => {
            return Ok(Command::VerifyVisiondModels(manifest.clone()))
        }
        [f, old, index] if flag(f, "--delta-bytes") => {
            return Ok(Command::DeltaBytes {
                old: old.clone(),
                index: index.clone(),
            })
        }
        [f, index, sizes] if flag(f, "--verify-store-sizes") => {
            return Ok(Command::VerifyStoreSizes {
                index: index.clone(),
                sizes: sizes.clone(),
            })
        }
        [f, manifest, repo] if flag(f, "--verify-usbgpu-models") => {
            if is_flag(manifest) || is_flag(repo) {
                return Err("--verify-usbgpu-models takes MANIFEST REPO_ROOT".into());
            }
            return Ok(Command::VerifyUsbgpuModels {
                manifest: manifest.clone(),
                repo: repo.clone(),
            });
        }
        _ => {}
    }
    let mut store = pack::BlobStore::CURRENT;
    let (mut generation_set, mut store_sizes, mut verify_models) = (false, None, None);
    let mut from_dir = None;
    let mut rest = args;
    loop {
        match rest {
            [f, root, base, tail @ ..]
                if flag(f, "--from-dir")
                    && from_dir.is_none()
                    && !is_flag(root)
                    && !is_flag(base) =>
            {
                from_dir = Some((root.clone(), base.clone()));
                rest = tail;
            }
            [f, value, tail @ ..] if flag(f, "--store-generation") && !generation_set => {
                store.generation = value
                    .to_str()
                    .and_then(|g| g.parse().ok())
                    .ok_or("store generation must be a number")?;
                generation_set = true;
                rest = tail;
            }
            [f, value, tail @ ..]
                if flag(f, "--store-sizes") && store_sizes.is_none() && !is_flag(value) =>
            {
                store_sizes = Some(value.clone());
                rest = tail;
            }
            [f, value, tail @ ..]
                if flag(f, "--verify-usbgpu-models")
                    && verify_models.is_none()
                    && !is_flag(value) =>
            {
                verify_models = Some(value.clone());
                rest = tail;
            }
            [artifacts, out] if !is_flag(artifacts) && !is_flag(out) => {
                return Ok(Command::Pack(PackArgs {
                    store,
                    from_dir,
                    store_sizes,
                    verify_models,
                    artifacts: artifacts.clone(),
                    out: out.clone(),
                }))
            }
            _ => return Err("unrecognised arguments".into()),
        }
    }
}

fn pack_cli(args: PackArgs) -> Result<()> {
    let PackArgs {
        store,
        from_dir,
        store_sizes,
        verify_models,
        artifacts,
        out,
    } = args;
    let store_sizes = store_sizes.map(|p| read_store_sizes(&p)).transpose()?;
    if let Some(repo) = &verify_models {
        // Checked before anything is written, so a failing package leaves no output.
        models_cli(&artifacts.join("runtime-manifest.json"), repo)?;
    }
    let report = if let Some((root, base)) = &from_dir {
        pack::from_dir(
            &artifacts,
            &out,
            root,
            base,
            store,
            store_sizes.as_ref().unwrap_or(&StoreSizes::new()),
        )?
    } else {
        pack::run(&artifacts, &out, store)?
    };
    let (reused, packed_bytes) = match &store_sizes {
        Some(sizes) if from_dir.is_some() => {
            let index: Index = serde_json::from_slice(&fs::read(out.join(INDEX_ASSET))?)?;
            let mut reused = fs::File::create(out.join(REUSED_ASSETS))?;
            let mut count = 0;
            for blob in index.blobs.iter().filter(|b| sizes.contains_key(&b.sha256)) {
                writeln!(
                    reused,
                    "{}\t{}\t{}",
                    store.tag(&blob.sha256),
                    blob.asset(),
                    blob.packed_bytes
                )?;
                count += 1;
            }
            (count, report.packed_bytes)
        }
        Some(sizes) => keep_store_sizes(&out, store, sizes)?,
        None => (0, report.packed_bytes),
    };
    println!(
        "files={} blobs={} packed_bytes={packed_bytes} store_generation={} fullest_shard={}{}",
        report.files,
        report.blobs,
        store.generation,
        report.fullest_shard,
        match store_sizes {
            Some(_) => format!(" reused_blobs={reused}"),
            None => String::new(),
        }
    );
    Ok(())
}

/// Runs the eGPU model gate and prints its findings; any finding is an error.
fn models_cli(manifest: &Path, repo: &Path) -> Result<()> {
    let report = verify_usbgpu_models(manifest, repo)?;
    for problem in &report.problems {
        println!("{problem}");
    }
    println!(
        "usbgpu_models={} python_only={} expected_files={} problems={}",
        report.models,
        report.python_only,
        report.models * COMPANIONS.len(),
        report.problems.len()
    );
    if !report.problems.is_empty() {
        return Err(invalid(
            "eGPU model companions are incomplete; do not publish".into(),
        ));
    }
    Ok(())
}

fn verify_cli(index: &Path, sizes: &Path) -> Result<()> {
    let (checked, mismatches) = verify_store_sizes(index, &read_store_sizes(sizes)?)?;
    for m in &mismatches {
        match m.store {
            Some(store) => println!(
                "size_mismatch\t{}\tindex={}\tstore={store}",
                m.asset, m.index
            ),
            None => println!("missing\t{}\tindex={}\tstore=-", m.asset, m.index),
        }
    }
    println!("checked={checked} mismatches={}", mismatches.len());
    if !mismatches.is_empty() {
        eprintln!("runtime delta pack: index and store sizes differ; do not publish");
        std::process::exit(1);
    }
    Ok(())
}

fn invalid(message: String) -> openpilot_runtime_installer::Error {
    openpilot_runtime_installer::Error::Invalid(message)
}

/// Packed size of each blob already in the store, by SHA-256.
type StoreSizes = BTreeMap<String, u64>;

fn read_store_sizes(path: &Path) -> Result<StoreSizes> {
    let text = fs::read_to_string(path)?;
    let mut sizes = StoreSizes::new();
    for (number, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let bad = |why: &str| invalid(format!("{}:{}: {why}: {line}", path.display(), number + 1));
        let mut fields = line.split_whitespace();
        let (Some(name), Some(size), None) = (fields.next(), fields.next(), fields.next()) else {
            return Err(bad("expected `<blob> <size>`"));
        };
        let sha = name
            .strip_prefix("blob-")
            .and_then(|n| n.strip_suffix(".gz"))
            .unwrap_or(name);
        if sha.len() != 64 || !sha.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
            return Err(bad("not blob-<sha256>.gz or a lowercase SHA-256"));
        }
        let Some(size) = size.parse::<u64>().ok().filter(|s| *s > 0) else {
            return Err(bad("size is not a positive integer"));
        };
        if sizes.insert(sha.to_owned(), size).is_some() {
            return Err(bad("blob listed twice"));
        }
    }
    Ok(sizes)
}

/// `runtime-delta.json` as `pack::run` writes it; unknown fields are refused
/// so a format change cannot be dropped silently when it is rewritten.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Index {
    schema: u32,
    source_commit: String,
    manifest_sha256: String,
    archive_sha256: String,
    store: pack::BlobStore,
    blobs: Vec<Blob>,
}
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Blob {
    sha256: String,
    bytes: u64,
    packed_bytes: u64,
}
impl Blob {
    fn asset(&self) -> String {
        format!("blob-{}.gz", self.sha256)
    }
}

/// Rewrites `out/runtime-delta.json` so blobs in `sizes` carry the store's
/// size, removes their local files and lists them in `delta-store-reused.txt`.
/// Returns the reused count and the index's new packed total.
fn keep_store_sizes(
    out: &Path,
    store: pack::BlobStore,
    sizes: &StoreSizes,
) -> Result<(usize, u64)> {
    let path = out.join(INDEX_ASSET);
    let mut index: Index = serde_json::from_slice(&fs::read(&path)?)?;
    if index.store != store {
        return Err(invalid(
            "index store differs from the requested store".into(),
        ));
    }
    let mut reused = fs::File::create(out.join(REUSED_ASSETS))?;
    let mut count = 0;
    for blob in &mut index.blobs {
        let Some(&size) = sizes.get(&blob.sha256) else {
            continue;
        };
        blob.packed_bytes = size;
        fs::remove_file(out.join(blob.asset()))?;
        writeln!(
            reused,
            "{}\t{}\t{size}",
            store.tag(&blob.sha256),
            blob.asset()
        )?;
        count += 1;
    }
    reused.sync_all()?;
    let mut text = serde_json::to_vec_pretty(&index)?;
    text.push(b'\n');
    let temporary = tempfile::NamedTempFile::new_in(out)?;
    fs::write(temporary.path(), text)?;
    temporary.persist(&path).map_err(|e| e.error)?;
    Ok((count, index.blobs.iter().map(|b| b.packed_bytes).sum()))
}

/// An index blob whose store size is absent (`store: None`) or different.
#[derive(Debug, PartialEq, Eq)]
struct SizeMismatch {
    asset: String,
    index: u64,
    store: Option<u64>,
}

/// Every blob of `index` (`runtime-delta.json` or a legacy indexed
/// descriptor) checked against the store listing.
fn verify_store_sizes(index: &Path, sizes: &StoreSizes) -> Result<(usize, Vec<SizeMismatch>)> {
    #[derive(Deserialize)]
    struct Blobs {
        blobs: Vec<Blob>,
    }
    let index: Blobs = serde_json::from_slice(&fs::read(index)?)?;
    let mismatches = index
        .blobs
        .iter()
        .filter_map(|blob| {
            let store = sizes.get(&blob.sha256).copied();
            (store != Some(blob.packed_bytes)).then(|| SizeMismatch {
                asset: blob.asset(),
                index: blob.packed_bytes,
                store,
            })
        })
        .collect();
    Ok((index.blobs.len(), mismatches))
}

/// The native companion files each selectable eGPU model ships.
const COMPANIONS: [&str; 3] = ["manifest.json", "model.hcq-meta.json", "model.hcq.json"];
const CATALOG: &str = "openpilot/selfdrive/modeld/model_catalog/catalog.json";
const INPUT_MODELS: &str = "device-inputs/usbgpu-models";
const PACKAGED_MODELS: &str = "rust/bin/usbgpu-assets/models/";

#[derive(Debug, Default)]
struct ModelsReport {
    /// Selectable catalog models whose companions the gate expects.
    models: usize,
    /// Selectable `python_only` models, which ship no companions.
    python_only: usize,
    /// One tab-separated line per finding: `<kind>\t<path>[\t<detail>]`.
    problems: Vec<String>,
}

/// SHA-256 of every selectable (non-retired) catalog model that ships native
/// companions, and the number of selectable `python_only` models.
fn selectable_models(repo: &Path) -> Result<(BTreeSet<String>, usize)> {
    let path = repo.join(CATALOG);
    let catalog: serde_json::Map<String, serde_json::Value> = serde_json::from_slice(
        &fs::read(&path).map_err(|e| invalid(format!("{}: {e}", path.display())))?,
    )?;
    let mut models = BTreeSet::new();
    let mut python_only = 0;
    for (key, entry) in &catalog {
        if entry.get("retired") == Some(&serde_json::Value::Bool(true)) {
            continue;
        }
        let sha = entry
            .pointer("/egpu/sha256")
            .and_then(serde_json::Value::as_str)
            .filter(|s| is_sha256(s))
            .ok_or_else(|| invalid(format!("{CATALOG}: {key} has no lowercase egpu.sha256")))?;
        match entry.pointer("/egpu/python_only") {
            None | Some(serde_json::Value::Bool(false)) => {
                models.insert(sha.to_owned());
            }
            Some(serde_json::Value::Bool(true)) => {
                // The model runs from carrot's runtime archive: it must be pinned.
                let pinned = entry
                    .pointer("/egpu/runtime_sha256")
                    .and_then(serde_json::Value::as_str)
                    .is_some_and(is_sha256)
                    && entry
                        .pointer("/egpu/runtime_size")
                        .and_then(serde_json::Value::as_u64)
                        .is_some_and(|size| size > 0);
                if !pinned {
                    return Err(invalid(format!(
                        "{CATALOG}: {key} python_only needs egpu.runtime_sha256 and egpu.runtime_size"
                    )));
                }
                python_only += 1;
            }
            Some(_) => {
                return Err(invalid(format!(
                    "{CATALOG}: {key} egpu.python_only must be true or false"
                )))
            }
        }
    }
    if models.is_empty() {
        return Err(invalid(format!("{CATALOG}: no selectable model")));
    }
    Ok((models, python_only))
}

fn is_sha256(text: &str) -> bool {
    text.len() == 64 && text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

fn file_sha256(path: &Path) -> Result<String> {
    let mut hasher = Sha256::new();
    std::io::copy(&mut fs::File::open(path)?, &mut hasher)?;
    Ok(format!("{:x}", hasher.finalize()))
}

/// A path relative to a models root, refused when it could name the same file
/// another way (empty, `.`, `..`, absolute, backslash) or is hidden.
fn path_fault(relative: &str) -> Option<&'static str> {
    if relative.contains('\\') {
        return Some("bad_path");
    }
    for segment in relative.split('/') {
        match segment {
            "" | "." | ".." => return Some("bad_path"),
            s if s.starts_with('.') => return Some("hidden"),
            _ => {}
        }
    }
    None
}

/// Regular files under `root` by relative path, with their SHA-256 and
/// executable bit. Links, hidden entries, empty directories and anything that
/// is not a file or directory are reported instead.
fn walk_inputs(
    root: &Path,
    problems: &mut Vec<String>,
) -> Result<BTreeMap<String, (String, bool)>> {
    use std::os::unix::fs::PermissionsExt;
    let meta =
        fs::symlink_metadata(root).map_err(|e| invalid(format!("{}: {e}", root.display())))?;
    if !meta.is_dir() {
        return Err(invalid(format!(
            "{} is not a directory (links are refused)",
            root.display()
        )));
    }
    let mut files = BTreeMap::new();
    let mut pending = vec![PathBuf::new()];
    while let Some(relative) = pending.pop() {
        let mut entries: Vec<_> =
            fs::read_dir(root.join(&relative))?.collect::<std::io::Result<_>>()?;
        entries.sort_by_key(|e| e.file_name());
        if entries.is_empty() && !relative.as_os_str().is_empty() {
            problems.push(format!("empty_dir\t{INPUT_MODELS}/{}", relative.display()));
        }
        for entry in entries {
            let child = relative.join(entry.file_name());
            let shown = format!("{INPUT_MODELS}/{}", child.display());
            let Some(name) = child.to_str().map(str::to_owned) else {
                problems.push(format!("bad_path\t{shown}"));
                continue;
            };
            let meta = fs::symlink_metadata(entry.path())?;
            if meta.file_type().is_symlink() {
                problems.push(format!("symlink\t{shown}"));
            } else if entry.file_name().to_string_lossy().starts_with('.') {
                problems.push(format!("hidden\t{shown}"));
            } else if meta.is_dir() {
                pending.push(child);
            } else if meta.is_file() {
                let executable = meta.permissions().mode() & 0o111 != 0;
                files.insert(name, (file_sha256(&entry.path())?, executable));
            } else {
                problems.push(format!("not_a_file\t{shown}"));
            }
        }
    }
    Ok(files)
}

/// The packaged model files of a runtime manifest, by path relative to
/// `rust/bin/usbgpu-assets/models/`.
fn packaged_models(
    prefix: &str,
    manifest: &Path,
    problems: &mut Vec<String>,
) -> Result<BTreeMap<String, (String, bool)>> {
    #[derive(Deserialize)]
    struct File {
        path: String,
        sha256: String,
        executable: bool,
    }
    #[derive(Deserialize)]
    struct Manifest {
        files: Vec<File>,
    }
    if !manifest.is_file() {
        return Err(invalid(format!(
            "{} is not a runtime manifest file",
            manifest.display()
        )));
    }
    let manifest: Manifest = serde_json::from_slice(&fs::read(manifest)?)?;
    let mut files = BTreeMap::new();
    let mut folded = BTreeMap::new();
    let prefix_folded = prefix.to_ascii_lowercase();
    for file in manifest.files {
        let lower = file.path.to_ascii_lowercase();
        if let Some(previous) = folded.insert(lower.clone(), file.path.clone()) {
            let kind = if previous == file.path {
                "duplicate"
            } else {
                "case_alias"
            };
            problems.push(format!("{kind}\t{}\t{previous}", file.path));
            continue;
        }
        let Some(relative) = file.path.strip_prefix(prefix) else {
            if lower.starts_with(&prefix_folded) {
                problems.push(format!("case_alias\t{}", file.path));
            }
            continue;
        };
        if let Some(kind) = path_fault(relative) {
            problems.push(format!("{kind}\t{}", file.path));
            continue;
        }
        files.insert(relative.to_owned(), (file.sha256, file.executable));
    }
    Ok(files)
}

fn verify_visiond_models(manifest: &Path) -> Result<()> {
    let mut problems = Vec::new();
    let actual = packaged_models("rust/bin/ccnc_visiond_models/", manifest, &mut problems)?;
    let expected = include_str!("../../../ccnc-visiond/assets-kind.sha256")
        .lines()
        .map(|line| {
            let (hash, name) = line.split_once("  ").expect("embedded kind pin");
            (name.to_string(), (hash.to_string(), false))
        })
        .collect();
    if actual != expected || !problems.is_empty() {
        return Err(invalid(format!(
            "visiond model pins or executable flags differ in {}",
            manifest.display()
        )));
    }
    Ok(())
}

/// The eGPU model gate (see the module comment).
fn verify_usbgpu_models(manifest: &Path, repo: &Path) -> Result<ModelsReport> {
    let (models, python_only) = selectable_models(repo)?;
    let mut problems = Vec::new();
    let packaged = packaged_models(PACKAGED_MODELS, manifest, &mut problems)?;
    let inputs = walk_inputs(&repo.join(INPUT_MODELS), &mut problems)?;
    let expected: BTreeSet<String> = models
        .iter()
        .flat_map(|sha| COMPANIONS.iter().map(move |name| format!("{sha}/{name}")))
        .collect();

    // A tree may hold another spelling of an expected path (`ABC…/manifest.json`).
    let mut aliases = |tree: &BTreeMap<String, (String, bool)>, shown: &str| {
        let wanted: BTreeMap<String, &String> = expected
            .iter()
            .map(|p| (p.to_ascii_lowercase(), p))
            .collect();
        for path in tree.keys().filter(|p| !expected.contains(*p)) {
            match wanted.get(&path.to_ascii_lowercase()) {
                Some(_) => problems.push(format!("case_alias\t{shown}{path}")),
                None => problems.push(format!("extra\t{shown}{path}")),
            }
        }
    };
    aliases(&inputs, &format!("{INPUT_MODELS}/"));
    aliases(&packaged, PACKAGED_MODELS);
    for path in &expected {
        let input = inputs.get(path);
        let package = packaged.get(path);
        if input.is_none() {
            problems.push(format!("missing\t{INPUT_MODELS}/{path}"));
        }
        if package.is_none() {
            problems.push(format!("missing\t{PACKAGED_MODELS}{path}"));
        }
        if let Some((_, true)) = input {
            problems.push(format!("executable\t{INPUT_MODELS}/{path}"));
        }
        if let Some((_, true)) = package {
            problems.push(format!("executable\t{PACKAGED_MODELS}{path}"));
        }
        if let (Some((want, _)), Some((have, _))) = (input, package) {
            if want != have {
                problems.push(format!(
                    "sha256_mismatch\t{PACKAGED_MODELS}{path}\tinput={want}\tmanifest={have}"
                ));
            }
        }
    }
    Ok(ModelsReport {
        models: models.len(),
        python_only,
        problems,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};

    #[test]
    fn visiond_gate_checks_every_hash_and_executable_bit() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("runtime-manifest.json");
        let pins:Vec<_>=include_str!("../../../ccnc-visiond/assets-kind.sha256").lines().map(|line| {
            let (hash,name)=line.split_once("  ").unwrap();
            serde_json::json!({"path":format!("rust/bin/ccnc_visiond_models/{name}"),"sha256":hash,"executable":false})
        }).collect();
        for case in 0..4 {
            let mut files = pins.clone();
            match case {
                1 => {
                    files.pop();
                }
                2 => files[1]["sha256"] = "wrong".into(),
                3 => files[0]["executable"] = true.into(),
                _ => {}
            }
            fs::write(
                &path,
                serde_json::to_vec(&serde_json::json!({"files":files})).unwrap(),
            )
            .unwrap();
            assert_eq!(verify_visiond_models(&path).is_ok(), case == 0);
        }
    }

    fn sha(data: &[u8]) -> String {
        format!("{:x}", Sha256::digest(data))
    }

    /// A sealed package like the release recipe's: archive, manifest, descriptor.
    fn sealed(files: &[(String, Vec<u8>)]) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        let commit = "a".repeat(40);
        let manifest = serde_json::to_vec_pretty(&serde_json::json!({
            "schema": 1,
            "source_commit": commit,
            "agnos_version": "19.8-carrot-bt1",
            "files": files.iter().map(|(path, data)| serde_json::json!({
                "path": path, "sha256": sha(data), "executable": true,
            })).collect::<Vec<_>>(),
        }))
        .unwrap();
        let name = format!("openpilot-rust-{commit}-aarch64.tar.gz");
        let archive = dir.path().join(&name);
        let mut builder = tar::Builder::new(GzEncoder::new(
            fs::File::create(&archive).unwrap(),
            Compression::fast(),
        ));
        let mut unpacked = manifest.len() as u64;
        let mut append = |path: &str, data: &[u8], mode: u32| {
            let mut header = tar::Header::new_gnu();
            header.set_size(data.len() as u64);
            header.set_mode(mode);
            header.set_cksum();
            builder.append_data(&mut header, path, data).unwrap();
        };
        for (path, data) in files {
            append(path, data, 0o755);
            unpacked += data.len() as u64;
        }
        append("rust/runtime-manifest.json", &manifest, 0o644);
        builder.into_inner().unwrap().finish().unwrap();
        fs::write(dir.path().join("runtime-manifest.json"), &manifest).unwrap();
        let descriptor = serde_json::json!({
            "schema": 1,
            "source_commit": commit,
            "architecture": "aarch64",
            "agnos_version": "19.8-carrot-bt1",
            "manifest_sha256": sha(&manifest),
            "archive": {
                "name": name,
                "sha256": sha(&fs::read(&archive).unwrap()),
                "bytes": fs::metadata(&archive).unwrap().len(),
                "unpacked_bytes": unpacked,
            },
        });
        fs::write(
            dir.path().join("runtime-release.json"),
            serde_json::to_vec(&descriptor).unwrap(),
        )
        .unwrap();
        dir
    }

    /// What a manifest must hold (binaries and GPU assets), as small fake ELFs.
    fn files() -> Vec<(String, Vec<u8>)> {
        [
            "openpilot-launch",
            "openpilot-runtime-install",
            "openpilot-manager",
            "openpilot-process-child",
            "openpilot-reboot",
            "openpilot-startup-recovery",
            "openpilot-carrot-recovery",
            "openpilot-carrot-web-watchdog",
            "openpilot-carrot-server",
            "openpilot-agnos",
            "openpilot-agnos-updater",
            "openpilot-text-window",
            "openpilot-usbgpu-model",
            "openpilot-bootlog",
            "openpilot-usbgpu-worker",
            "openpilot-usbgpu-probe",
            "usbgpu-assets/model.bin",
        ]
        .iter()
        .map(|name| {
            let mut elf = b"\x7fELF\x02\x01\x01".to_vec();
            elf.extend(name.repeat(50).into_bytes());
            (format!("rust/bin/{name}"), elf)
        })
        .collect()
    }

    fn packed(out: &Path) -> BTreeMap<String, u64> {
        index(out)
            .blobs
            .into_iter()
            .map(|blob| (blob.sha256, blob.packed_bytes))
            .collect()
    }

    fn index(out: &Path) -> Index {
        serde_json::from_slice(&fs::read(out.join(INDEX_ASSET)).unwrap()).unwrap()
    }

    fn write(dir: &Path, name: &str, text: &str) -> PathBuf {
        let path = dir.join(name);
        fs::write(&path, text).unwrap();
        path
    }

    #[test]
    fn stored_blobs_keep_the_store_size_and_new_blobs_the_packed_size() {
        let files = files();
        let a = sha(&files[0].1);
        let package = sealed(&files);
        let plain = tempfile::tempdir().unwrap();
        pack::run(package.path(), plain.path(), pack::BlobStore::CURRENT).unwrap();
        let packed = packed(plain.path());

        let out = tempfile::tempdir().unwrap();
        let store = pack::BlobStore::CURRENT;
        pack::run(package.path(), out.path(), store).unwrap();
        // The store holds `a` as another encoder packed it: 7 bytes larger.
        let sizes = StoreSizes::from([(a.clone(), packed[&a] + 7)]);
        let (reused, total) = keep_store_sizes(out.path(), store, &sizes).unwrap();
        assert_eq!((reused, total), (1, packed.values().sum::<u64>() + 7));

        let rewritten = index(out.path());
        let by_sha: BTreeMap<_, _> = rewritten
            .blobs
            .iter()
            .map(|blob| (blob.sha256.clone(), blob.packed_bytes))
            .collect();
        assert_eq!(by_sha[&a], packed[&a] + 7);
        assert!(!out.path().join(format!("blob-{a}.gz")).exists());
        for (path, data) in &files[1..] {
            let b = sha(data);
            assert_eq!(by_sha[&b], packed[&b], "{path} keeps its packed size");
            let new_blob = out.path().join(format!("blob-{b}.gz"));
            assert_eq!(fs::metadata(&new_blob).unwrap().len(), packed[&b]);
        }
        assert_eq!(
            fs::read_to_string(out.path().join(REUSED_ASSETS)).unwrap(),
            format!("{}\tblob-{a}.gz\t{}\n", store.tag(&a), packed[&a] + 7)
        );
        // delta-assets.txt keeps naming every blob of the index.
        assert_eq!(
            fs::read(out.path().join("delta-assets.txt")).unwrap(),
            fs::read(plain.path().join("delta-assets.txt")).unwrap()
        );
        // Everything but the packed size matches the plain index.
        let plain_index = index(plain.path());
        assert_eq!(
            (
                &rewritten.source_commit,
                &rewritten.manifest_sha256,
                &rewritten.archive_sha256
            ),
            (
                &plain_index.source_commit,
                &plain_index.manifest_sha256,
                &plain_index.archive_sha256
            )
        );

        // After the new blobs are uploaded the rewritten index passes the
        // gate; the listing mixes both name forms and separators.
        let mut listing = String::from("# store after upload\n");
        for (n, (sha, size)) in by_sha.iter().enumerate() {
            listing += &if n % 2 == 0 {
                format!("blob-{sha}.gz\t{size}\n")
            } else {
                format!("{sha} {size}\n")
            };
        }
        let listing = write(out.path(), "store.txt", &listing);
        let (checked, mismatches) = verify_store_sizes(
            &out.path().join(INDEX_ASSET),
            &read_store_sizes(&listing).unwrap(),
        )
        .unwrap();
        assert_eq!((checked, mismatches), (files.len(), vec![]));
    }

    #[test]
    fn gate_reports_missing_blobs_and_one_byte_differences() {
        let files = files();
        let (a, b) = (sha(&files[0].1), sha(&files[1].1));
        let package = sealed(&files);
        let out = tempfile::tempdir().unwrap();
        pack::run(package.path(), out.path(), pack::BlobStore::CURRENT).unwrap();
        let packed = packed(out.path());
        let index_path = out.path().join(INDEX_ASSET);
        assert_eq!(
            verify_store_sizes(&index_path, &packed).unwrap(),
            (files.len(), vec![])
        );

        // `a` is one byte larger in the store and `b` is not there.
        let mut sizes = packed.clone();
        *sizes.get_mut(&a).unwrap() += 1;
        sizes.remove(&b);
        // Store blobs outside the index do not matter.
        sizes.insert("f".repeat(64), 9);
        let (checked, mut mismatches) = verify_store_sizes(&index_path, &sizes).unwrap();
        mismatches.sort_by(|x, y| x.asset.cmp(&y.asset));
        let mut want = vec![
            SizeMismatch {
                asset: format!("blob-{a}.gz"),
                index: packed[&a],
                store: Some(packed[&a] + 1),
            },
            SizeMismatch {
                asset: format!("blob-{b}.gz"),
                index: packed[&b],
                store: None,
            },
        ];
        want.sort_by(|x, y| x.asset.cmp(&y.asset));
        assert_eq!((checked, mismatches), (files.len(), want));
    }

    #[test]
    fn gate_reads_a_legacy_indexed_descriptor() {
        let dir = tempfile::tempdir().unwrap();
        let blob = "c".repeat(64);
        let descriptor = serde_json::json!({
            "schema": 1, "source_commit": "a".repeat(40),
            "blobs": [{"sha256": blob, "bytes": 10, "packed_bytes": 30}],
        });
        let path = write(dir.path(), "runtime-release.json", &descriptor.to_string());
        let sizes = StoreSizes::from([(blob.clone(), 30)]);
        assert_eq!(verify_store_sizes(&path, &sizes).unwrap(), (1, vec![]));
        let sizes = StoreSizes::from([(blob, 29)]);
        assert_eq!(verify_store_sizes(&path, &sizes).unwrap().1.len(), 1);
    }

    #[test]
    fn store_listing_accepts_both_names_and_refuses_bad_lines() {
        let dir = tempfile::tempdir().unwrap();
        let a = "0".repeat(64);
        let b = "1".repeat(64);
        let good = write(
            dir.path(),
            "good.txt",
            &format!("\n# comment\nblob-{a}.gz 100\n  {b}\t200  \n"),
        );
        assert_eq!(
            read_store_sizes(&good).unwrap(),
            StoreSizes::from([(a.clone(), 100), (b.clone(), 200)])
        );
        for (text, why) in [
            (format!("blob-{a}.gz 1\n{a} 1\n"), "listed twice"),
            (format!("blob-{a}.gz\n"), "expected"),
            (format!("blob-{a}.gz 1 extra\n"), "expected"),
            (format!("blob-{a}.gz 0\n"), "positive integer"),
            (format!("blob-{a}.gz -1\n"), "positive integer"),
            (format!("blob-{a}.gz 12k\n"), "positive integer"),
            (format!("blob-{a} 1\n"), "lowercase SHA-256"),
            (format!("{} 1\n", "A".repeat(64)), "lowercase SHA-256"),
            (format!("{} 1\n", "0".repeat(63)), "lowercase SHA-256"),
        ] {
            let path = write(dir.path(), "bad.txt", &text);
            let error = read_store_sizes(&path).unwrap_err().to_string();
            assert!(error.contains(why), "{text:?}: {error}");
        }
    }

    #[test]
    fn rewrite_refuses_another_store_generation() {
        let files = files();
        let package = sealed(&files);
        let out = tempfile::tempdir().unwrap();
        pack::run(package.path(), out.path(), pack::BlobStore::CURRENT).unwrap();
        let other = pack::BlobStore {
            generation: pack::BlobStore::CURRENT.generation + 1,
            ..pack::BlobStore::CURRENT
        };
        let sizes = StoreSizes::from([(sha(&files[0].1), 5)]);
        assert!(keep_store_sizes(out.path(), other, &sizes).is_err());
        assert!(out
            .path()
            .join(format!("blob-{}.gz", sha(&files[0].1)))
            .exists());
    }

    // ---- eGPU model gate ----

    /// A repository with two selectable models, one retired model and their
    /// inputs, plus a manifest that packages all of them correctly.
    struct ModelRepo {
        repo: tempfile::TempDir,
        shas: [String; 2],
        entries: Vec<serde_json::Value>,
    }

    impl ModelRepo {
        fn new() -> Self {
            let repo = tempfile::tempdir().unwrap();
            let shas = ["a".repeat(64), "b".repeat(64)];
            let retired = "c".repeat(64);
            let catalog = serde_json::json!({
                "a": {"egpu": {"sha256": shas[0]}},
                "old": {"retired": true, "egpu": {"sha256": retired}},
                "b": {"egpu": {"sha256": shas[1]}},
            });
            let catalog_path = repo.path().join(CATALOG);
            fs::create_dir_all(catalog_path.parent().unwrap()).unwrap();
            fs::write(&catalog_path, catalog.to_string()).unwrap();
            let mut entries = vec![serde_json::json!({
                "path": "rust/bin/openpilot-launch", "sha256": "0".repeat(64), "executable": true,
            })];
            for model in &shas {
                let dir = repo.path().join(INPUT_MODELS).join(model);
                fs::create_dir_all(&dir).unwrap();
                for name in COMPANIONS {
                    let data = format!("{model}/{name}");
                    fs::write(dir.join(name), &data).unwrap();
                    entries.push(serde_json::json!({
                        "path": format!("{PACKAGED_MODELS}{model}/{name}"),
                        "sha256": sha(data.as_bytes()),
                        "executable": false,
                    }));
                }
            }
            Self {
                repo,
                shas,
                entries,
            }
        }

        fn inputs(&self) -> PathBuf {
            self.repo.path().join(INPUT_MODELS)
        }

        fn check(&self) -> Vec<String> {
            let manifest = self.repo.path().join("runtime-manifest.json");
            fs::write(
                &manifest,
                serde_json::json!({"files": self.entries}).to_string(),
            )
            .unwrap();
            let mut problems = verify_usbgpu_models(&manifest, self.repo.path())
                .unwrap()
                .problems;
            problems.sort();
            problems
        }

        fn drop_entry(&mut self, suffix: &str) {
            self.entries
                .retain(|e| !e["path"].as_str().unwrap().ends_with(suffix));
        }
    }

    #[test]
    fn model_gate_passes_a_complete_package() {
        let repo = ModelRepo::new();
        let manifest = repo.repo.path().join("m.json");
        fs::write(
            &manifest,
            serde_json::json!({"files": repo.entries}).to_string(),
        )
        .unwrap();
        let report = verify_usbgpu_models(&manifest, repo.repo.path()).unwrap();
        assert_eq!((report.models, report.problems), (2, vec![]));
    }

    #[test]
    fn model_gate_lists_every_companion_a_package_lacks() {
        // The 0563eb39f8 failure: only one model packaged.
        let mut repo = ModelRepo::new();
        let b = repo.shas[1].clone();
        repo.drop_entry(&format!("{b}/manifest.json"));
        repo.drop_entry(&format!("{b}/model.hcq-meta.json"));
        repo.drop_entry(&format!("{b}/model.hcq.json"));
        let want: Vec<String> = COMPANIONS
            .iter()
            .map(|n| format!("missing\t{PACKAGED_MODELS}{b}/{n}"))
            .collect();
        let mut want = want;
        want.sort();
        assert_eq!(repo.check(), want);
    }

    #[test]
    fn model_gate_refuses_hash_and_executable_differences() {
        let mut repo = ModelRepo::new();
        let a = repo.shas[0].clone();
        for entry in &mut repo.entries {
            let path = entry["path"].as_str().unwrap().to_owned();
            if path.ends_with(&format!("{a}/model.hcq.json")) {
                entry["sha256"] = serde_json::json!("f".repeat(64));
            }
            if path.ends_with(&format!("{a}/manifest.json")) {
                entry["executable"] = serde_json::json!(true);
            }
        }
        let problems = repo.check();
        assert_eq!(problems.len(), 2, "{problems:?}");
        assert!(problems[0].starts_with(&format!("executable\t{PACKAGED_MODELS}{a}/manifest.json")));
        assert!(problems[1].starts_with(&format!(
            "sha256_mismatch\t{PACKAGED_MODELS}{a}/model.hcq.json"
        )));
    }

    #[test]
    fn model_gate_compares_both_directions() {
        // Catalog gains a model with no inputs and no package; an unlisted
        // model sits in both trees.
        let mut repo = ModelRepo::new();
        let catalog_path = repo.repo.path().join(CATALOG);
        let mut catalog: serde_json::Value =
            serde_json::from_slice(&fs::read(&catalog_path).unwrap()).unwrap();
        let new = "d".repeat(64);
        catalog["c"] = serde_json::json!({"egpu": {"sha256": new}});
        fs::write(&catalog_path, catalog.to_string()).unwrap();
        let stray = "e".repeat(64);
        fs::create_dir_all(repo.inputs().join(&stray)).unwrap();
        fs::write(repo.inputs().join(&stray).join("manifest.json"), "x").unwrap();
        repo.entries.push(serde_json::json!({
            "path": format!("{PACKAGED_MODELS}{stray}/manifest.json"),
            "sha256": sha(b"x"), "executable": false,
        }));
        let problems = repo.check();
        for name in COMPANIONS {
            assert!(problems.contains(&format!("missing\t{INPUT_MODELS}/{new}/{name}")));
            assert!(problems.contains(&format!("missing\t{PACKAGED_MODELS}{new}/{name}")));
        }
        assert!(problems.contains(&format!("extra\t{INPUT_MODELS}/{stray}/manifest.json")));
        assert!(problems.contains(&format!("extra\t{PACKAGED_MODELS}{stray}/manifest.json")));
        assert_eq!(problems.len(), 8, "{problems:?}");
    }

    #[test]
    fn model_gate_refuses_odd_input_entries() {
        use std::os::unix::fs::PermissionsExt;
        let repo = ModelRepo::new();
        let (a, b) = (repo.shas[0].clone(), repo.shas[1].clone());
        let inputs = repo.inputs();
        fs::write(inputs.join(&a).join(".DS_Store"), "x").unwrap();
        fs::create_dir(inputs.join("empty")).unwrap();
        fs::write(inputs.join(&a).join("notes.txt"), "x").unwrap();
        // Final-component link replacing a real companion, and a linked model directory.
        fs::remove_file(inputs.join(&b).join("model.hcq.json")).unwrap();
        std::os::unix::fs::symlink(
            inputs.join(&a).join("model.hcq.json"),
            inputs.join(&b).join("model.hcq.json"),
        )
        .unwrap();
        std::os::unix::fs::symlink(inputs.join(&a), inputs.join("9".repeat(64))).unwrap();
        // Executable input and a differently cased alias of a model directory.
        let meta = inputs.join(&a).join("model.hcq-meta.json");
        fs::set_permissions(&meta, fs::Permissions::from_mode(0o755)).unwrap();
        let upper = a.to_ascii_uppercase();
        fs::create_dir(inputs.join(&upper)).unwrap();
        fs::write(inputs.join(&upper).join("manifest.json"), "x").unwrap();
        let problems = repo.check();
        let want = [
            format!("case_alias\t{INPUT_MODELS}/{upper}/manifest.json"),
            format!("empty_dir\t{INPUT_MODELS}/empty"),
            format!("executable\t{INPUT_MODELS}/{a}/model.hcq-meta.json"),
            format!("extra\t{INPUT_MODELS}/{a}/notes.txt"),
            format!("hidden\t{INPUT_MODELS}/{a}/.DS_Store"),
            format!("missing\t{INPUT_MODELS}/{b}/model.hcq.json"),
            format!("symlink\t{INPUT_MODELS}/{}", "9".repeat(64)),
            format!("symlink\t{INPUT_MODELS}/{b}/model.hcq.json"),
        ];
        let mut want = want.to_vec();
        want.sort();
        assert_eq!(problems, want);
    }

    #[test]
    fn model_gate_refuses_odd_manifest_paths() {
        let mut repo = ModelRepo::new();
        let a = repo.shas[0].clone();
        let entry = |path: String| serde_json::json!({"path": path, "sha256": "0".repeat(64), "executable": false});
        repo.entries.extend([
            entry(format!("{PACKAGED_MODELS}{a}/manifest.json")),
            entry(format!(
                "{PACKAGED_MODELS}{}/manifest.json",
                a.to_ascii_uppercase()
            )),
            entry(format!("{PACKAGED_MODELS}{a}/./model.hcq.json")),
            entry(format!("{PACKAGED_MODELS}{a}//model.hcq.json")),
            entry(format!("{PACKAGED_MODELS}{a}/../x")),
            entry(format!("{PACKAGED_MODELS}.cache/x")),
            entry(format!("RUST/bin/usbgpu-assets/models/{a}/x")),
        ]);
        let problems = repo.check();
        let kinds: Vec<&str> = problems
            .iter()
            .map(|p| p.split('\t').next().unwrap())
            .collect();
        let mut want = vec![
            "duplicate",
            "case_alias",
            "bad_path",
            "bad_path",
            "bad_path",
            "hidden",
            "case_alias",
        ];
        want.sort();
        let mut kinds = kinds;
        kinds.sort();
        assert_eq!(kinds, want, "{problems:?}");
    }

    #[test]
    fn model_gate_refuses_wrong_path_kinds() {
        let repo = ModelRepo::new();
        // MANIFEST given a directory, REPO_ROOT given a file: the shape of a
        // pack call that lost one argument.
        assert!(verify_usbgpu_models(repo.repo.path(), repo.repo.path()).is_err());
        let manifest = repo.repo.path().join("m.json");
        fs::write(&manifest, r#"{"files": []}"#).unwrap();
        assert!(verify_usbgpu_models(&manifest, &manifest).is_err());
        // A catalog whose selectable model has no lowercase hash.
        fs::write(
            repo.repo.path().join(CATALOG),
            r#"{"a": {"egpu": {"sha256": "ABC"}}}"#,
        )
        .unwrap();
        assert!(verify_usbgpu_models(&manifest, repo.repo.path()).is_err());
    }

    #[test]
    fn real_selectable_models_ship_complete_inputs() {
        // The checked-in inputs against themselves: only package problems may
        // remain, never input ones.
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let dir = tempfile::tempdir().unwrap();
        let mut entries = vec![];
        for model in selectable_models(&root).unwrap().0 {
            for name in COMPANIONS {
                let data = fs::read(root.join(INPUT_MODELS).join(&model).join(name)).unwrap();
                entries.push(serde_json::json!({
                    "path": format!("{PACKAGED_MODELS}{model}/{name}"),
                    "sha256": sha(&data), "executable": false,
                }));
            }
        }
        let manifest = dir.path().join("m.json");
        fs::write(&manifest, serde_json::json!({"files": entries}).to_string()).unwrap();
        let report = verify_usbgpu_models(&manifest, &root).unwrap();
        assert_eq!(report.problems, Vec::<String>::new());
        assert!(report.models >= 5);
        assert_eq!(report.python_only, 3);
    }

    fn set_python_only(repo: &ModelRepo, key: &str, value: serde_json::Value) {
        let path = repo.repo.path().join(CATALOG);
        let mut catalog: serde_json::Value =
            serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        catalog[key]["egpu"]["python_only"] = value;
        catalog[key]["egpu"]["runtime_sha256"] = serde_json::json!("f".repeat(64));
        catalog[key]["egpu"]["runtime_size"] = serde_json::json!(1);
        fs::write(&path, catalog.to_string()).unwrap();
    }

    #[test]
    fn model_gate_refuses_a_python_only_model_without_a_runtime_pin() {
        let repo = ModelRepo::new();
        set_python_only(&repo, "b", serde_json::json!(true));
        let manifest = repo.repo.path().join("m.json");
        fs::write(
            &manifest,
            serde_json::json!({"files": repo.entries}).to_string(),
        )
        .unwrap();
        let path = repo.repo.path().join(CATALOG);
        let pinned: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        for (field, value) in [
            ("runtime_sha256", None),
            ("runtime_size", None),
            ("runtime_sha256", Some(serde_json::json!("F".repeat(64)))),
            ("runtime_size", Some(serde_json::json!(0))),
        ] {
            let mut catalog = pinned.clone();
            let egpu = catalog["b"]["egpu"].as_object_mut().unwrap();
            match value {
                Some(value) => egpu.insert(field.into(), value),
                None => egpu.remove(field),
            };
            fs::write(&path, catalog.to_string()).unwrap();
            let refused = verify_usbgpu_models(&manifest, repo.repo.path()).err();
            assert!(refused.is_some(), "{field}");
        }
    }

    #[test]
    fn model_gate_skips_companions_only_for_python_only_models() {
        // `b` is python_only: no companions in either tree passes.
        let mut repo = ModelRepo::new();
        let b = repo.shas[1].clone();
        set_python_only(&repo, "b", serde_json::json!(true));
        for name in COMPANIONS {
            repo.drop_entry(&format!("{b}/{name}"));
        }
        fs::remove_dir_all(repo.inputs().join(&b)).unwrap();
        let manifest = repo.repo.path().join("m.json");
        fs::write(
            &manifest,
            serde_json::json!({"files": repo.entries}).to_string(),
        )
        .unwrap();
        let report = verify_usbgpu_models(&manifest, repo.repo.path()).unwrap();
        assert_eq!((report.models, report.python_only), (1, 1));
        assert_eq!(report.problems, Vec::<String>::new());
        // The same tree with `b` an ordinary model again fails on all six paths.
        set_python_only(&repo, "b", serde_json::json!(false));
        assert_eq!(repo.check().len(), 2 * COMPANIONS.len());
        // So does dropping one companion of the non-python_only model `a`.
        set_python_only(&repo, "b", serde_json::json!(true));
        let a = repo.shas[0].clone();
        repo.drop_entry(&format!("{a}/model.hcq.json"));
        assert_eq!(
            repo.check(),
            vec![format!("missing\t{PACKAGED_MODELS}{a}/model.hcq.json")]
        );
        // A non-boolean flag is refused rather than read as either.
        set_python_only(&repo, "b", serde_json::json!("true"));
        assert!(verify_usbgpu_models(&manifest, repo.repo.path()).is_err());
    }

    #[test]
    fn model_gate_lists_companions_shipped_for_a_python_only_model_as_extra() {
        let repo = ModelRepo::new();
        set_python_only(&repo, "b", serde_json::json!(true));
        let problems = repo.check();
        assert_eq!(problems.len(), 2 * COMPANIONS.len(), "{problems:?}");
        assert!(
            problems.iter().all(|p| p.starts_with("extra\t")),
            "{problems:?}"
        );
    }

    fn args(list: &[&str]) -> Vec<PathBuf> {
        list.iter().map(PathBuf::from).collect()
    }

    #[test]
    fn command_line_keeps_old_forms_and_adds_the_model_gate() {
        let p = PathBuf::from;
        assert_eq!(
            parse(&args(&["--delta-bytes", "o", "i"])),
            Ok(Command::DeltaBytes {
                old: p("o"),
                index: p("i")
            })
        );
        assert_eq!(
            parse(&args(&["--verify-store-sizes", "i", "s"])),
            Ok(Command::VerifyStoreSizes {
                index: p("i"),
                sizes: p("s")
            })
        );
        assert_eq!(
            parse(&args(&["--verify-usbgpu-models", "m", "r"])),
            Ok(Command::VerifyUsbgpuModels {
                manifest: p("m"),
                repo: p("r")
            })
        );
        let plain = PackArgs {
            store: pack::BlobStore::CURRENT,
            from_dir: None,
            store_sizes: None,
            verify_models: None,
            artifacts: p("a"),
            out: p("o"),
        };
        assert_eq!(parse(&args(&["a", "o"])), Ok(Command::Pack(plain)));
        let full = |generation| {
            Command::Pack(PackArgs {
                store: pack::BlobStore {
                    generation,
                    ..pack::BlobStore::CURRENT
                },
                from_dir: None,
                store_sizes: Some(p("s")),
                verify_models: Some(p("r")),
                artifacts: p("a"),
                out: p("o"),
            })
        };
        assert_eq!(
            parse(&args(&[
                "--verify-usbgpu-models",
                "r",
                "--store-sizes",
                "s",
                "--store-generation",
                "7",
                "a",
                "o"
            ])),
            Ok(full(7))
        );
        assert_eq!(
            parse(&args(&[
                "--store-generation",
                "7",
                "--store-sizes",
                "s",
                "--verify-usbgpu-models",
                "r",
                "a",
                "o"
            ])),
            Ok(full(7))
        );
        for bad in [
            &[
                "--verify-usbgpu-models",
                "r",
                "--verify-usbgpu-models",
                "r",
                "a",
                "o",
            ][..],
            &["--verify-usbgpu-models", "r", "a"],
            &["--verify-usbgpu-models", "r"],
            &["--verify-usbgpu-models"],
            &["--verify-usbgpu-models", "--store-sizes", "s"],
            &["--verify-usbgpu-models", "--store-sizes", "a", "o"],
            &["--store-generation", "x", "a", "o"],
            &["a"],
            &["a", "o", "extra"],
        ] {
            // `--verify-usbgpu-models r a` parses as the standalone gate and
            // is refused later by path kind (see model_gate_refuses_wrong_path_kinds).
            if bad == ["--verify-usbgpu-models", "r", "a"] {
                assert!(matches!(
                    parse(&args(bad)),
                    Ok(Command::VerifyUsbgpuModels { .. })
                ));
                continue;
            }
            assert!(parse(&args(bad)).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn failing_model_gate_writes_no_pack_output() {
        let files = files();
        let package = sealed(&files);
        let repo = ModelRepo::new();
        let out = tempfile::tempdir().unwrap();
        let target = out.path().join("out");
        let result = pack_cli(PackArgs {
            store: pack::BlobStore::CURRENT,
            from_dir: None,
            store_sizes: None,
            verify_models: Some(repo.repo.path().to_owned()),
            artifacts: package.path().to_owned(),
            out: target.clone(),
        });
        assert!(result.is_err());
        assert!(!target.exists());
    }
}
