//! Which AGNOS this checkout wants on this device. `launch_env.sh` holds the
//! one rule (device model -> version and manifest) shared with
//! `launch_chffrplus.sh` and the Python updater; this only asks it. A missing
//! answer, or an unreadable `/VERSION`, means: do not touch AGNOS.
use std::{
    fs,
    path::{Component, Path, PathBuf},
    process::Command,
};

/// `bash -c` program; `$1` is the device-tree model file to read.
pub const SCRIPT: &str = "AGNOS_MODEL_FILE=\"$1\"; unset AGNOS_VERSION AGNOS_MANIFEST; \
source launch_env.sh && printf '%s\\n%s' \"$AGNOS_VERSION\" \"$AGNOS_MANIFEST\"";

/// The device-tree model file under `system_root` (`/` in production).
pub fn model_file(system_root: &Path) -> PathBuf {
    system_root.join("sys/firmware/devicetree/base/model")
}

/// Full argv for running [`SCRIPT`] from the checkout.
pub fn argv(model_file: &Path) -> Vec<String> {
    vec![
        "bash".into(),
        "-c".into(),
        SCRIPT.into(),
        "agnos-target".into(),
        model_file.to_string_lossy().into_owned(),
    ]
}

#[derive(Debug, PartialEq, Eq)]
pub struct Target {
    pub version: String,
    /// Relative to the checkout.
    pub manifest: PathBuf,
}

/// Parses [`SCRIPT`]'s output; `None` unless both lines are set and the
/// manifest is a plain path inside the checkout.
pub fn parse(output: &str) -> Option<Target> {
    let (version, manifest) = output.split_once('\n')?;
    let (version, manifest) = (version.trim(), Path::new(manifest.trim()));
    let inside = manifest
        .components()
        .all(|part| matches!(part, Component::Normal(_)));
    (!version.is_empty() && !manifest.as_os_str().is_empty() && inside).then(|| Target {
        version: version.into(),
        manifest: manifest.into(),
    })
}

/// Runs [`SCRIPT`] in `repository`.
pub fn wanted(repository: &Path, system_root: &Path) -> Option<Target> {
    let argv = argv(&model_file(system_root));
    let output = Command::new(&argv[0])
        .args(&argv[1..])
        .current_dir(repository)
        .output()
        .ok()?;
    output
        .status
        .success()
        .then(|| parse(&String::from_utf8_lossy(&output.stdout)))
        .flatten()
}

/// The running AGNOS version from `VERSION` under `system_root`; `None` when
/// it cannot be read or is empty.
pub fn current(system_root: &Path) -> Option<String> {
    let text = fs::read_to_string(system_root.join("VERSION")).ok()?;
    let version = text.trim();
    (!version.is_empty()).then(|| version.into())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The real launch_env.sh from this checkout.
    fn repository() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..")
    }

    fn wanted_for(model: Option<&[u8]>) -> Option<Target> {
        let root = tempfile::tempdir().unwrap();
        if let Some(model) = model {
            let file = model_file(root.path());
            fs::create_dir_all(file.parent().unwrap()).unwrap();
            fs::write(file, model).unwrap();
        }
        wanted(&repository(), root.path())
    }

    fn target(version: &str, manifest: &str) -> Option<Target> {
        Some(Target {
            version: version.into(),
            manifest: format!("openpilot/system/hardware/tici/{manifest}").into(),
        })
    }

    #[test]
    fn launch_env_maps_each_model_to_one_version_and_manifest() {
        let c3 = target("19.8-carrot-bt1", "agnos-tici.json");
        let official = target("20.8", "agnos.json");
        assert_eq!(wanted_for(Some(b"comma tici\0")), c3);
        assert_eq!(wanted_for(Some(b"comma c3\0")), c3);
        assert_eq!(wanted_for(Some(b"Comma Tizi\0")), official);
        assert_eq!(wanted_for(Some(b"comma mici\0")), official);
        for manifest in ["agnos-tici.json", "agnos.json"] {
            let path = repository()
                .join("openpilot/system/hardware/tici")
                .join(manifest);
            assert!(path.is_file(), "{}", path.display());
        }
    }

    #[test]
    fn unknown_empty_or_missing_model_wants_nothing() {
        assert_eq!(wanted_for(Some(b"comma c3x-clone\0")), None);
        assert_eq!(wanted_for(Some(b"\0")), None);
        assert_eq!(wanted_for(None), None);
    }

    #[test]
    fn parse_rejects_partial_or_escaping_answers() {
        assert_eq!(parse("20.8\n"), None);
        assert_eq!(parse("\nagnos.json"), None);
        assert_eq!(parse("20.8"), None);
        assert_eq!(parse("20.8\n../agnos.json"), None);
        assert_eq!(parse("20.8\n/etc/agnos.json"), None);
        assert_eq!(
            parse("20.8\nopenpilot/agnos.json"),
            Some(Target {
                version: "20.8".into(),
                manifest: "openpilot/agnos.json".into()
            })
        );
    }

    #[test]
    fn unreadable_or_empty_version_is_none() {
        let root = tempfile::tempdir().unwrap();
        assert_eq!(current(root.path()), None);
        fs::write(root.path().join("VERSION"), "\n").unwrap();
        assert_eq!(current(root.path()), None);
        fs::write(root.path().join("VERSION"), "19.8-carrot-bt1\n").unwrap();
        assert_eq!(current(root.path()).as_deref(), Some("19.8-carrot-bt1"));
    }
}
