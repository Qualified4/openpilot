use crate::Value;
use openpilot_update_notify::{is_sha, Identity};
use serde::Deserialize;
use std::{
    fs,
    io::{BufRead, BufReader, ErrorKind, Read},
    os::unix::fs::OpenOptionsExt,
    path::{Component, Path},
    process::Command,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Marker {
    schema: u32,
    previous_commit: String,
    target_commit: String,
    nonce: String,
}

pub(crate) fn marker(finalized: &Path) -> Option<Identity> {
    if !finalized.join(".overlay_consistent").is_file() {
        return None;
    }
    let file = fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(finalized.join(".runtime-update-ready.json"))
        .ok()?;
    let metadata = file.metadata().ok()?;
    if !metadata.is_file() || metadata.len() > 8192 {
        return None;
    }
    let marker: Marker = serde_json::from_reader(BufReader::new(file.take(8193))).ok()?;
    let id = Identity {
        previous: marker.previous_commit,
        target: marker.target_commit,
        nonce: marker.nonce,
    };
    (marker.schema == 1 && id.valid()).then_some(id)
}

// Let Git resolve symbolic ref chains and linked worktrees.
fn running_head(repository: &Path) -> Option<String> {
    let git = repository.join(".git");
    if let Ok(head) = fs::read_to_string(git.join("HEAD")) {
        let head = head.trim();
        if is_sha(head) {
            return Some(head.to_owned());
        }
        if let Some(reference) = head.strip_prefix("ref: ") {
            let path = Path::new(reference);
            if path.starts_with("refs")
                && path.components().all(|c| matches!(c, Component::Normal(_)))
            {
                match fs::read_to_string(git.join(path)) {
                    Ok(sha) if is_sha(sha.trim()) => return Some(sha.trim().to_owned()),
                    Err(err) if err.kind() == ErrorKind::NotFound => {
                        if let Ok(file) = fs::File::open(git.join("packed-refs")) {
                            for line in BufReader::new(file).split(b'\n').map_while(Result::ok) {
                                if let Some(sha) = line
                                    .strip_suffix(reference.as_bytes())
                                    .and_then(|prefix| prefix.strip_suffix(b" "))
                                    .and_then(|bytes| std::str::from_utf8(bytes).ok())
                                    .filter(|sha| is_sha(sha))
                                {
                                    return Some(sha.to_owned());
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    let output = Command::new("git")
        .current_dir(repository)
        .env_remove("GIT_DIR")
        .env_remove("GIT_WORK_TREE")
        .env_remove("GIT_COMMON_DIR")
        .args(["rev-parse", "--verify", "HEAD^{commit}"])
        .output()
        .ok()?;
    let sha = std::str::from_utf8(&output.stdout).ok()?.trim();
    (output.status.success() && is_sha(sha)).then(|| sha.to_owned())
}

pub(super) fn status(repository: &Path, staging: &Path) -> Value {
    let head = std::cell::OnceCell::new();
    let ready = [
        staging.join("finalized"),
        staging.join("transition/finalized"),
    ]
    .iter()
    .filter_map(|dir| marker(dir))
    .find(|id| {
        head.get_or_init(|| running_head(repository))
            .as_ref()
            .is_some_and(|head| {
                id.previous.eq_ignore_ascii_case(head) && !id.target.eq_ignore_ascii_case(head)
            })
    });
    Value::object([
        ("ready", Value::Bool(ready.is_some())),
        (
            "from_commit",
            ready
                .as_ref()
                .map_or(Value::Null, |id| Value::text(&id.previous)),
        ),
        (
            "target_commit",
            ready
                .as_ref()
                .map_or(Value::Null, |id| Value::text(&id.target)),
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(from: &str, target: &str, consistent: bool) -> Value {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        fs::create_dir(root.join(".git")).unwrap();
        fs::write(root.join(".git/HEAD"), "a".repeat(40)).unwrap();
        let dir = root.join("transition/finalized");
        fs::create_dir_all(&dir).unwrap();
        let data = serde_json::json!({"schema":1,"previous_commit":from,"target_commit":target,"nonce":"abc123"});
        fs::write(dir.join(".runtime-update-ready.json"), data.to_string()).unwrap();
        if consistent {
            fs::write(dir.join(".overlay_consistent"), "").unwrap();
        }
        status(root, root)
    }

    #[test]
    fn reads_exact_branch_from_packed_refs_without_git_objects() {
        let temp = tempfile::tempdir().unwrap();
        let git = temp.path().join(".git");
        fs::create_dir(&git).unwrap();
        fs::write(git.join("HEAD"), "ref: refs/heads/main\n").unwrap();
        let other = "a".repeat(40);
        let head = "b".repeat(40);
        fs::write(git.join("packed-refs"), format!(
            "# pack-refs with: peeled\n{other} refs/heads/main-old\n^{other}\n{head} refs/heads/main\n"
        )).unwrap();
        assert_eq!(running_head(temp.path()), Some(head));
    }

    #[test]
    fn finalized_for_running_head() {
        let from = "a".repeat(40);
        let target = "b".repeat(40);
        let result = check(&from, &target, true);
        assert_eq!(result.get("ready"), &Value::Bool(true));
        assert_eq!(result.get("from_commit"), &Value::text(&from));
        assert_eq!(result.get("target_commit"), &Value::text(&target));
    }

    #[test]
    fn applied_marker_is_ignored() {
        assert_eq!(
            check(&"b".repeat(40), &"a".repeat(40), true).get("ready"),
            &Value::Bool(false)
        );
    }

    #[test]
    fn unrelated_and_unfinished_markers_are_ignored() {
        for result in [
            check(&"c".repeat(40), &"b".repeat(40), true),
            check(&"a".repeat(40), &"b".repeat(40), false),
        ] {
            assert_eq!(result.get("ready"), &Value::Bool(false));
            assert_eq!(result.get("target_commit"), &Value::Null);
            assert_eq!(result.get("from_commit"), &Value::Null);
        }
    }
}
