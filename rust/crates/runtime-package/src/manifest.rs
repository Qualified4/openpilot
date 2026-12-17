use crate::Error;
use ring::digest::{self, Context, SHA256};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    fmt::Write as _,
    fs::{self, File},
    io::Read,
    os::unix::fs::PermissionsExt,
    path::{Component, Path, PathBuf},
};

fn hex_digest(value: digest::Digest) -> String {
    let mut out = String::with_capacity(value.as_ref().len() * 2);
    for byte in value.as_ref() {
        let _ = write!(&mut out, "{byte:02x}");
    }
    out
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Artifact {
    pub path: PathBuf,
    pub sha256: String,
    pub executable: bool,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub schema: u32,
    pub source_commit: String,
    pub agnos_version: String,
    pub files: Vec<Artifact>,
}

impl Manifest {
    pub fn verify_identity(&self, root: &Path) -> Result<(), Error> {
        if root.join(".git").exists() {
            if openpilot_runtime_version::git::get_head(Some(root))? != self.source_commit {
                return Err(Error::Configuration(
                    "runtime package source commit differs from Git HEAD".into(),
                ));
            }
            let build = root.join(openpilot_runtime_version::BUILD_METADATA_FILENAME);
            if matches!(build.try_exists(), Ok(false)) {
                return Ok(());
            }
        }
        let metadata = openpilot_runtime_version::get_build_metadata(root)?;
        if !metadata.openpilot.git_commit.text_eq(&self.source_commit) {
            return Err(Error::Configuration(
                "runtime package source commit differs from checkout metadata".into(),
            ));
        }
        Ok(())
    }

    pub fn read(root: &Path) -> Result<Self, Error> {
        Ok(serde_json::from_reader(File::open(
            root.join("rust/runtime-manifest.json"),
        )?)?)
    }

    /// Parse one bounded snapshot and bind its exact bytes for descendant admission.
    pub fn read_with_digest(root: &Path) -> Result<(Self, String), Error> {
        let mut bytes = Vec::new();
        File::open(root.join("rust/runtime-manifest.json"))?
            .take((4 << 20) + 1)
            .read_to_end(&mut bytes)?;
        if bytes.len() > 4 << 20 {
            return Err(Error::Configuration("runtime manifest size limit".into()));
        }
        let digest = hex_digest(digest::digest(&SHA256, &bytes));
        Ok((serde_json::from_slice(&bytes)?, digest))
    }

    /// Carry only the verified snapshot identity into descendant process state.
    pub fn bind_descendant(
        command: &mut std::process::Command,
        root: &Path,
        digest: &str,
    ) -> Result<(), Error> {
        if digest.len() != 64
            || !digest
                .bytes()
                .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
        {
            return Err(Error::Configuration(
                "invalid descendant manifest identity".into(),
            ));
        }
        command
            .env("CARROT_RUNTIME_MANIFEST_SHA256", digest)
            .env("CARROT_RUNTIME_ROOT", root);
        Ok(())
    }

    pub fn verify(&self, root: &Path, required_executables: &[&str]) -> Result<(), Error> {
        if self.schema != 1
            || self.source_commit.len() != 40
            || !self
                .source_commit
                .bytes()
                .all(|byte| byte.is_ascii_hexdigit())
            || self.agnos_version != "19.8-carrot-bt1"
        {
            return Err(Error::Configuration(
                "invalid runtime manifest identity or required AGNOS version".into(),
            ));
        }
        let root = root.canonicalize()?;
        let mut entries = BTreeMap::new();
        for artifact in &self.files {
            if artifact.path.as_os_str().is_empty()
                || matches!(
                    artifact.path.extension().and_then(|ext| ext.to_str()),
                    Some("py" | "pyc" | "pyo")
                )
                || !artifact
                    .path
                    .components()
                    .all(|component| matches!(component, Component::Normal(_)))
                || entries.insert(&artifact.path, artifact).is_some()
            {
                return Err(Error::Configuration(format!(
                    "invalid or duplicate runtime artifact: {}",
                    artifact.path.display()
                )));
            }
            let path = root.join(&artifact.path).canonicalize()?;
            if !path.starts_with(&root) {
                return Err(Error::Configuration(format!(
                    "runtime artifact escapes checkout: {}",
                    artifact.path.display()
                )));
            }
            let metadata = fs::metadata(&path)?;
            if !metadata.is_file()
                || (artifact.executable && metadata.permissions().mode() & 0o111 == 0)
            {
                return Err(Error::Configuration(format!(
                    "runtime artifact has wrong file type or mode: {}",
                    artifact.path.display()
                )));
            }
            let mut file = File::open(&path)?;
            let mut digest = Context::new(&SHA256);
            let mut buffer = [0; 65536];
            loop {
                let count = file.read(&mut buffer)?;
                if count == 0 {
                    break;
                }
                digest.update(&buffer[..count]);
            }
            if hex_digest(digest.finish()) != artifact.sha256 {
                return Err(Error::Configuration(format!(
                    "runtime artifact digest mismatch: {}",
                    artifact.path.display()
                )));
            }
        }
        for required in required_executables {
            if !entries
                .get(&PathBuf::from(required))
                .is_some_and(|artifact| artifact.executable)
            {
                return Err(Error::Configuration(format!(
                    "required executable absent from runtime manifest: {required}"
                )));
            }
        }
        let binaries = root.join("rust/bin");
        if binaries.exists() {
            let mut directories = vec![binaries];
            while let Some(directory) = directories.pop() {
                for entry in fs::read_dir(directory)? {
                    let entry = entry?;
                    let path = entry.path();
                    if entry.file_type()?.is_dir() {
                        directories.push(path);
                    } else {
                        let relative = path.strip_prefix(&root).map_err(|error| {
                            Error::Configuration(format!("invalid runtime artifact path: {error}"))
                        })?;
                        if !entries.contains_key(&relative.to_path_buf()) {
                            return Err(Error::Configuration(format!(
                                "installed runtime artifact absent from manifest: {}",
                                relative.display()
                            )));
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod manifest_tests {
    use super::*;
    use std::process::Command;

    fn git(root: &Path, args: &[&str]) -> String {
        let out = Command::new("git")
            .args(["-c", "user.name=t", "-c", "user.email=t@t"])
            .args(args)
            .current_dir(root)
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap().trim().to_owned()
    }

    fn write_exec(path: &Path, data: &[u8]) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, data).unwrap();
        fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
    }

    fn sha(data: &[u8]) -> String {
        hex_digest(digest::digest(&SHA256, data))
    }

    #[test]
    fn ring_sha256_vectors_and_chunk_boundaries() {
        assert_eq!(
            sha(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        let dir = tempfile::tempdir().unwrap();
        let sha_commit = "a".repeat(40);
        let mut files = Vec::new();
        for (name, len) in [
            ("empty.bin", 0usize),
            ("exact64k.bin", 65536),
            ("plus1.bin", 65537),
            ("minus1.bin", 65535),
        ] {
            let data: Vec<u8> = (0..len).map(|i| (i % 251) as u8).collect();
            let rel = PathBuf::from(format!("rust/bin/{name}"));
            write_exec(&dir.path().join(&rel), &data);
            files.push(Artifact {
                path: rel,
                sha256: sha(&data),
                executable: true,
            });
        }
        let manifest = Manifest {
            schema: 1,
            source_commit: sha_commit,
            agnos_version: "19.8-carrot-bt1".into(),
            files,
        };
        let bytes = serde_json::to_vec(&manifest).unwrap();
        fs::write(dir.path().join("rust/runtime-manifest.json"), &bytes).unwrap();
        let (parsed, digest) = Manifest::read_with_digest(dir.path()).unwrap();
        assert_eq!(digest, sha(&bytes));
        parsed
            .verify(dir.path(), &["rust/bin/empty.bin", "rust/bin/plus1.bin"])
            .unwrap();
    }

    #[test]
    fn sequential_verification_preserves_first_file_error_order() {
        let dir = tempfile::tempdir().unwrap();
        let first = PathBuf::from("rust/bin/first");
        write_exec(&dir.path().join(&first), b"actual-first");
        let manifest = Manifest {
            schema: 1,
            source_commit: "b".repeat(40),
            agnos_version: "19.8-carrot-bt1".into(),
            files: vec![
                Artifact {
                    path: first.clone(),
                    sha256: sha(b"wrong-first"),
                    executable: true,
                },
                Artifact {
                    path: PathBuf::from("../escape"),
                    sha256: sha(b"ignored"),
                    executable: true,
                },
            ],
        };
        let err = manifest.verify(dir.path(), &[]).unwrap_err().to_string();
        assert!(
            err.contains("runtime artifact digest mismatch: rust/bin/first"),
            "{err}"
        );
    }

    #[test]
    fn verify_identity_handles_head_worktree_and_build_json_cases() {
        // 1. Standalone git checkout without build.json succeeds without needing git diff/is_dirty.
        let base = tempfile::tempdir().unwrap();
        let repo = base.path().join("repo");
        fs::create_dir(&repo).unwrap();
        git(&repo, &["init", "-q"]);
        git(&repo, &["commit", "--allow-empty", "-qm", "init"]);
        let head = git(&repo, &["rev-parse", "HEAD"]);
        let manifest = Manifest {
            schema: 1,
            source_commit: head.clone(),
            agnos_version: "19.8-carrot-bt1".into(),
            files: vec![],
        };
        manifest.verify_identity(&repo).unwrap();

        // 2. Linked worktree (.git is a file) also succeeds on matching HEAD without build.json.
        let wt = base.path().join("wt");
        git(
            &repo,
            &["worktree", "add", "--detach", wt.to_str().unwrap(), &head],
        );
        assert!(wt.join(".git").is_file());
        manifest.verify_identity(&wt).unwrap();

        // 3. Both .git and build.json present: mismatch in build.json is rejected.
        fs::write(
            repo.join("build.json"),
            format!(
                r#"{{"channel":"test","openpilot":{{"git_commit":"{}"}}}}"#,
                "0".repeat(40)
            ),
        )
        .unwrap();
        let err = manifest.verify_identity(&repo).unwrap_err().to_string();
        assert!(err.contains("checkout metadata"), "{err}");

        // 4. Both .git and invalid build.json present: invalid JSON error propagates.
        fs::write(repo.join("build.json"), "{invalid").unwrap();
        assert!(manifest.verify_identity(&repo).is_err());

        // 5. Both .git and matching build.json present: succeeds.
        fs::write(
            repo.join("build.json"),
            format!(r#"{{"channel":"test","openpilot":{{"git_commit":"{head}"}}}}"#),
        )
        .unwrap();
        manifest.verify_identity(&repo).unwrap();

        // 6. Checkout without .git uses build.json.
        let nogit = base.path().join("nogit");
        fs::create_dir(&nogit).unwrap();
        fs::write(
            nogit.join("build.json"),
            format!(r#"{{"channel":"test","openpilot":{{"git_commit":"{head}"}}}}"#),
        )
        .unwrap();
        manifest.verify_identity(&nogit).unwrap();

        // 7. HEAD mismatch fails even if build.json matches.
        let other = Manifest {
            source_commit: "c".repeat(40),
            ..manifest
        };
        let err = other.verify_identity(&repo).unwrap_err().to_string();
        assert!(err.contains("Git HEAD"), "{err}");
    }
}
