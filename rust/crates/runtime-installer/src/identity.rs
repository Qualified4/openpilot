use crate::{invalid, Result};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeSet,
    fs::{self, File},
    io::Read,
    os::unix::fs::PermissionsExt,
    path::{Component, Path, PathBuf},
};

pub(crate) const MAX_JSON_BYTES: u64 = 4 * 1024 * 1024;
pub(crate) const MAX_UNPACKED_BYTES: u64 = 8 * 1024 * 1024 * 1024;
pub(crate) const SOURCE_ASSETS: [&str; 19] = [
    "openpilot/selfdrive/assets/fonts/KaiGenGothicKR-Bold.ttf",
    "openpilot/selfdrive/assets/icons_mici/carrot_cruse_gap_trimmed.png",
    "openpilot/selfdrive/assets/icons_mici/carrot_wheel_lane.png",
    "openpilot/selfdrive/assets/icons_mici/carrot_wheel_org.png",
    "openpilot/selfdrive/assets/icons_mici/settings/network/wifi_strength_full.png",
    "openpilot/selfdrive/assets/images/speed_bg.png",
    "openpilot/selfdrive/assets/images/traffic_green.png",
    "openpilot/selfdrive/assets/images/traffic_red.png",
    "openpilot/selfdrive/carrot/cluster/assets/images/tpms_toy_car.png",
    "openpilot/selfdrive/carrot/web/assets/alert_camera.svg",
    "openpilot/selfdrive/carrot/web/assets/alert_police.svg",
    "openpilot/selfdrive/carrot/xiaoge/assets/lane.onnx",
    "openpilot/selfdrive/carrot/xiaoge/assets/v_asm_model.onnx",
    "panda/board/obj/bootstub.panda.bin",
    "panda/board/obj/bootstub.panda_h7.bin",
    "panda/board/obj/panda.bin.signed",
    "panda/board/obj/panda_h7.bin.signed",
    "panda/board/obj/panda_tesla_wake.bin.signed",
    "panda/board/obj/panda_h7_tesla_wake.bin.signed",
];
const REQUIRED: [&str; 16] = [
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
];

#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Descriptor {
    pub schema: u32,
    pub source_commit: String,
    pub architecture: String,
    pub agnos_version: String,
    pub manifest_sha256: String,
    pub archive: Archive,
    /// Legacy delta index (0817ebb46, b7966234a): blobs are assets of this
    /// commit's own release. New releases leave it empty and publish
    /// `runtime-delta.json` instead. Delta-only releases require an installer
    /// that understands the shared store.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blobs: Vec<Blob>,
    /// Installers before this field cannot stage the release: their launchers
    /// (83943dfdd..1229106a2) refuse the startup exchange while their own boot
    /// spinner runs, and would leave the device at the logo. Their parse error
    /// names this field; those devices move with this script over SSH, which
    /// stages and exchanges with this release's own installer.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub older_launchers_use_terminal_transition: Option<String>,
}

/// GitHub refuses more than this many assets in one release.
pub(crate) const RELEASE_ASSET_LIMIT: usize = 1000;

/// Where shared blobs live: release `runtime-blobs-<generation>-<first
/// shard_digits hex of the SHA-256>`. Installer, packer and upload script all
/// take the tag from [`BlobStore::tag`]. A new generation starts an empty set
/// of shards when one fills up; older indexes keep their own generation.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BlobStore {
    pub generation: u32,
    pub shard_digits: u8,
}
impl BlobStore {
    pub const CURRENT: Self = Self {
        generation: 1,
        shard_digits: 1,
    };
    pub fn validate(&self) -> Result<()> {
        if !(1..=999).contains(&self.generation) || !(1..=2).contains(&self.shard_digits) {
            return Err(invalid("invalid shared blob store layout"));
        }
        Ok(())
    }
    pub fn shards(&self) -> usize {
        16_usize.pow(u32::from(self.shard_digits))
    }
    /// Release tag holding `blob-<sha256>.gz`.
    pub fn tag(&self, sha256: &str) -> String {
        format!(
            "runtime-blobs-{}-{}",
            self.generation,
            &sha256[..usize::from(self.shard_digits)]
        )
    }
}

/// `runtime-delta.json` in the commit release: the per-file index whose
/// blobs live in the shared store. It is bound to the sealed descriptor by
/// commit, manifest and archive SHA-256.
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct DeltaIndex {
    pub schema: u32,
    pub source_commit: String,
    pub manifest_sha256: String,
    pub archive_sha256: String,
    pub store: BlobStore,
    pub blobs: Vec<Blob>,
}
impl DeltaIndex {
    pub(crate) fn validate(&self, descriptor: &Descriptor) -> Result<()> {
        if self.schema != 1
            || self.source_commit != descriptor.source_commit
            || self.manifest_sha256 != descriptor.manifest_sha256
            || self.archive_sha256 != descriptor.archive.sha256
            || self.blobs.is_empty()
        {
            return Err(invalid("delta index does not match the sealed release"));
        }
        self.store.validate()?;
        validate_blobs(&self.blobs)
    }
}

fn validate_blobs(blobs: &[Blob]) -> Result<()> {
    let mut seen = BTreeSet::new();
    if blobs.len() > 10000
        || !blobs.iter().all(|blob| {
            hex(&blob.sha256, 64)
                && seen.insert(blob.sha256.as_str())
                && blob.bytes <= MAX_UNPACKED_BYTES
                && blob.packed_bytes > 0
                && blob.packed_bytes <= MAX_UNPACKED_BYTES
        })
    {
        return Err(invalid("invalid runtime release delta index"));
    }
    Ok(())
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Blob {
    pub sha256: String,
    pub bytes: u64,
    pub packed_bytes: u64,
}
impl Blob {
    pub fn asset(&self) -> String {
        format!("blob-{}.gz", self.sha256)
    }
}
#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Archive {
    pub name: String,
    pub sha256: String,
    pub bytes: u64,
    pub unpacked_bytes: u64,
}
/// The script older devices run to stage and exchange a release with its own installer.
pub const TERMINAL_TRANSITION: &str = "scripts/runtime_transition.sh";

impl Descriptor {
    /// Schema 1 cannot omit the archive. One byte cannot hold a gzip stream,
    /// and binding the digest to the manifest preserves generation identity.
    pub(crate) fn delta_only(&self) -> bool {
        self.archive.bytes == 1 && self.archive.sha256 == self.manifest_sha256
    }

    pub fn validate(&self, sha: &str) -> Result<()> {
        if self.schema != 1
            || self.source_commit != sha
            || !hex(sha, 40)
            || self.architecture != "aarch64"
            || self.agnos_version != "19.8-carrot-bt1"
            || !hex(&self.manifest_sha256, 64)
            || !hex(&self.archive.sha256, 64)
            || self.archive.name != format!("openpilot-rust-{sha}-aarch64.tar.gz")
            || self.archive.bytes == 0
            || self.archive.bytes > MAX_UNPACKED_BYTES
            || self.archive.unpacked_bytes == 0
            || self.archive.unpacked_bytes > MAX_UNPACKED_BYTES
            || self
                .older_launchers_use_terminal_transition
                .as_ref()
                .is_some_and(|script| script != TERMINAL_TRANSITION)
        {
            return Err(invalid(
                "invalid runtime release identity, schema, archive name or size",
            ));
        }
        validate_blobs(&self.blobs)
    }
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Manifest {
    pub schema: u32,
    pub source_commit: String,
    pub agnos_version: String,
    pub files: Vec<Artifact>,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Artifact {
    pub path: PathBuf,
    pub sha256: String,
    pub executable: bool,
}
impl Manifest {
    pub fn validate(&self, sha: &str) -> Result<()> {
        if self.schema != 1
            || self.source_commit != sha
            || !hex(sha, 40)
            || self.agnos_version != "19.8-carrot-bt1"
            || self.files.len() > 10000
        {
            return Err(invalid("invalid runtime manifest identity or size"));
        }
        let mut paths = BTreeSet::new();
        for artifact in &self.files {
            if !allowed_artifact(&artifact.path)
                || !hex(&artifact.sha256, 64)
                || !paths.insert(&artifact.path)
                || (source_asset(&artifact.path) && artifact.executable)
            {
                return Err(invalid(format!(
                    "invalid or duplicate manifest artifact: {}",
                    artifact.path.display()
                )));
            }
        }
        for binary in REQUIRED {
            let path = PathBuf::from(format!("rust/bin/{binary}"));
            if !self
                .files
                .iter()
                .any(|file| file.path == path && file.executable)
            {
                return Err(invalid(format!(
                    "required executable absent from manifest: {binary}"
                )));
            }
        }
        if !self.files.iter().any(|file| {
            file.path.starts_with("rust/bin/usbgpu-assets")
                && file.path != Path::new("rust/bin/usbgpu-assets")
        }) {
            return Err(invalid(
                "required GPU bootstrap assets absent from manifest",
            ));
        }
        Ok(())
    }
}
pub(crate) fn hex(value: &str, length: usize) -> bool {
    value.len() == length
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}
pub(crate) fn source_asset(path: &Path) -> bool {
    SOURCE_ASSETS.iter().any(|asset| Path::new(asset) == path)
}
pub(crate) fn clean_path(path: &Path) -> bool {
    !path.as_os_str().is_empty()
        && path.as_os_str().len() <= 4096
        && path.components().all(|p| matches!(p, Component::Normal(_)))
        && path.to_str().is_some_and(|s| {
            !s.contains('\0')
                && !s.contains('\\')
                && !s.contains("//")
                && !s.split('/').any(|p| p == "." || p == "..")
        })
}
pub(crate) fn allowed_artifact(path: &Path) -> bool {
    clean_path(path)
        && !matches!(
            path.extension().and_then(|ext| ext.to_str()),
            Some("py" | "pyc" | "pyo")
        )
        && (path.starts_with("rust/bin") && path != Path::new("rust/bin") || source_asset(path))
}
pub(crate) fn read_json<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T> {
    let file = File::open(path)?;
    if file.metadata()?.len() > MAX_JSON_BYTES {
        return Err(invalid("JSON exceeds size limit"));
    }
    Ok(serde_json::from_reader(file.take(MAX_JSON_BYTES))?)
}
/// SHA-256 of a file. On the device the software `sha2` hashed about 80 MB/s, 12 s for each pass
/// over the 980 MB runtime; ring uses the ARMv8 SHA-256 instructions.
pub(crate) fn digest(path: &Path) -> Result<String> {
    use std::fmt::Write as _;
    let mut file = File::open(path)?;
    let mut context = ring::digest::Context::new(&ring::digest::SHA256);
    let mut buffer = vec![0; 1 << 20];
    loop {
        let n = file.read(&mut buffer)?;
        if n == 0 {
            break;
        }
        context.update(&buffer[..n]);
    }
    let mut text = String::with_capacity(64);
    for byte in context.finish().as_ref() {
        let _ = write!(text, "{byte:02x}");
    }
    Ok(text)
}
pub(crate) fn verify_generation(root: &Path, descriptor: &Descriptor) -> Result<Manifest> {
    let path = root.join("rust/runtime-manifest.json");
    if !fs::symlink_metadata(&path)?.is_file()
        || !fs::symlink_metadata(root.join(".runtime-release.json"))?.is_file()
    {
        return Err(invalid(
            "generation manifest and descriptor must be regular files",
        ));
    }
    if digest(&path)? != descriptor.manifest_sha256 {
        return Err(invalid("sealed manifest digest mismatch"));
    }
    let manifest: Manifest = read_json(&path)?;
    manifest.validate(&descriptor.source_commit)?;
    verify_files(root, &manifest)?;
    let mut source_bytes = 0_u64;
    for artifact in manifest.files.iter().filter(|f| source_asset(&f.path)) {
        source_bytes = source_bytes
            .checked_add(fs::metadata(root.join(&artifact.path))?.len())
            .ok_or_else(|| invalid("source asset size overflow"))?;
    }
    if source_bytes > 128 * 1024 * 1024 {
        return Err(invalid("source assets exceed reserved activation growth"));
    }
    let mut expected: BTreeSet<_> = manifest
        .files
        .iter()
        .map(|f| f.path.clone())
        .chain([
            PathBuf::from("rust/runtime-manifest.json"),
            PathBuf::from(".runtime-release.json"),
        ])
        .collect();
    // Older generations need not have a repair cache. This non-executable
    // retained download is verified against the descriptor again before use.
    match fs::symlink_metadata(root.join(crate::CACHED_ARCHIVE)) {
        Ok(metadata) if metadata.is_file() => {
            expected.insert(PathBuf::from(crate::CACHED_ARCHIVE));
        }
        Ok(_) => return Err(invalid("repair archive is not a regular file")),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
        Err(error) => return Err(error.into()),
    }
    verify_tree(root, Path::new(""), &expected)?;
    Ok(manifest)
}
pub(crate) fn verify_files(root: &Path, manifest: &Manifest) -> Result<()> {
    verify_selected(root, manifest, true)
}
/// Source assets the checkout carries outside `rust/bin`. The caller has
/// verified `rust/bin` itself through the generation it resolves to.
pub(crate) fn verify_files_outside_bin(root: &Path, manifest: &Manifest) -> Result<()> {
    verify_selected(root, manifest, false)
}
fn verify_selected(root: &Path, manifest: &Manifest, bin: bool) -> Result<()> {
    let root = root.canonicalize()?;
    let expected: BTreeSet<_> = manifest.files.iter().map(|f| f.path.clone()).collect();
    for artifact in &manifest.files {
        if !bin && artifact.path.starts_with("rust/bin") {
            continue;
        }
        let path = root.join(&artifact.path).canonicalize()?;
        if !path.starts_with(&root) {
            return Err(invalid("artifact escapes package root"));
        }
        let metadata = fs::metadata(&path)?;
        if !metadata.is_file()
            || metadata.permissions().mode() & 0o6000 != 0
            || (artifact.executable && metadata.permissions().mode() & 0o111 == 0)
        {
            return Err(invalid(format!(
                "artifact type or executable mode mismatch: {}",
                artifact.path.display()
            )));
        }
        if digest(&path)? != artifact.sha256 {
            return Err(invalid(format!(
                "artifact digest mismatch: {}",
                artifact.path.display()
            )));
        }
        verify_elf(&path, artifact.executable)?;
    }
    if bin {
        verify_tree(&root, Path::new("rust/bin"), &expected)?;
    }
    Ok(())
}
fn verify_elf(path: &Path, executable: bool) -> Result<()> {
    let mut bytes = [0; 64];
    let n = File::open(path)?.read(&mut bytes)?;
    if (executable || bytes[..4] == *b"\x7fELF")
        && (n < 64
            || bytes[..7] != *b"\x7fELF\x02\x01\x01"
            || u16::from_le_bytes([bytes[18], bytes[19]]) != 183
            || u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]) != 1
            || u16::from_le_bytes([bytes[52], bytes[53]]) != 64)
    {
        return Err(invalid(format!(
            "artifact is not a valid AArch64 ELF: {}",
            path.display()
        )));
    }
    Ok(())
}
fn verify_tree(root: &Path, relative: &Path, expected: &BTreeSet<PathBuf>) -> Result<()> {
    let mut directories = vec![relative.to_path_buf()];
    let mut count = 0_u32;
    while let Some(directory) = directories.pop() {
        for entry in fs::read_dir(root.join(&directory))? {
            let entry = entry?;
            count = count
                .checked_add(1)
                .ok_or_else(|| invalid("member count overflow"))?;
            if count > 20000 {
                return Err(invalid("too many package members"));
            }
            let path = directory.join(entry.file_name());
            if entry.file_type()?.is_dir() {
                if !expected.iter().any(|file| file.starts_with(&path)) {
                    return Err(invalid("unexpected package directory"));
                }
                directories.push(path);
            } else if !expected.contains(&path) {
                return Err(invalid(format!(
                    "unexpected package member: {}",
                    path.display()
                )));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod digest_tests {
    #[test]
    fn file_digest_matches_sha2() {
        use sha2::{Digest, Sha256};
        let dir = tempfile::tempdir().unwrap();
        for size in [0_usize, 1, 63, 64, 65_537, (1 << 20) + 3, 3 << 20] {
            let data: Vec<u8> = (0..size).map(|i| (i * 31 % 251) as u8).collect();
            let path = dir.path().join(format!("f{size}"));
            std::fs::write(&path, &data).unwrap();
            assert_eq!(
                super::digest(&path).unwrap(),
                format!("{:x}", Sha256::digest(&data)),
                "{size}"
            );
        }
    }
}

#[cfg(test)]
mod descriptor_tests {
    use super::{Descriptor, TERMINAL_TRANSITION};

    #[test]
    fn runtime_excludes_python_even_in_binary_asset_directories() {
        for path in [
            "rust/bin/worker.py",
            "rust/bin/usbgpu-assets/lib.pyc",
            "rust/bin/a.pyo",
        ] {
            assert!(!super::allowed_artifact(std::path::Path::new(path)));
        }
        for path in super::SOURCE_ASSETS {
            assert!(super::allowed_artifact(std::path::Path::new(path)));
        }
    }

    fn descriptor(extra: &str) -> String {
        let sha = "c".repeat(40);
        format!(
            r#"{{"schema":1,"source_commit":"{sha}","architecture":"aarch64","agnos_version":"19.8-carrot-bt1","manifest_sha256":"{m}","archive":{{"name":"openpilot-rust-{sha}-aarch64.tar.gz","sha256":"{m}","bytes":10,"unpacked_bytes":20}}{extra}}}"#,
            m = "d".repeat(64)
        )
    }

    #[test]
    fn terminal_transition_field_is_read_and_checked() {
        let sha = "c".repeat(40);
        let plain: Descriptor = serde_json::from_str(&descriptor("")).unwrap();
        assert!(plain.validate(&sha).is_ok());
        let marked: Descriptor = serde_json::from_str(&descriptor(&format!(
            r#","older_launchers_use_terminal_transition":"{TERMINAL_TRANSITION}""#
        )))
        .unwrap();
        assert!(marked.validate(&sha).is_ok());
        // Written back unchanged (the installed generation keeps the descriptor).
        assert!(serde_json::to_string(&marked)
            .unwrap()
            .contains("older_launchers_use_terminal_transition"));
        let wrong: Descriptor = serde_json::from_str(&descriptor(
            r#","older_launchers_use_terminal_transition":"other.sh""#,
        ))
        .unwrap();
        assert!(wrong.validate(&sha).is_err());
    }
}
