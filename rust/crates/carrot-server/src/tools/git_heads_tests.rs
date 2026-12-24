use super::{context::Context, git_branch, git_checkout, git_factory, git_factory_checkout};
use crate::{
    test_launcher::{git, install},
    Value,
};
use std::{fs, path::Path};

struct Device {
    temp: tempfile::TempDir,
    context: Context,
    _stop: tokio::sync::watch::Sender<bool>,
}

impl Device {
    /// `origin` has main (three commits) and feature; the device runs main.
    fn new(shallow: bool) -> Self {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        let origin = root.join("remote");
        fs::create_dir(&origin).unwrap();
        git(&origin, &["init", "-q", "-b", "main"]);
        for message in ["one", "two", "three"] {
            git(&origin, &["commit", "-q", "--allow-empty", "-m", message]);
        }
        git(&origin, &["switch", "-q", "-c", "feature", "HEAD~1"]);
        for message in ["feature one", "feature two"] {
            git(&origin, &["commit", "-q", "--allow-empty", "-m", message]);
        }
        git(&origin, &["tag", "prebuilt-feature"]);
        git(&origin, &["switch", "-q", "main"]);
        let url = format!("file://{}", origin.display());
        let mut clone = vec!["clone", "-q", "--single-branch", "--no-tags"];
        if shallow {
            clone.push("--depth=1");
        }
        clone.extend([url.as_str(), "openpilot"]);
        git(root, &clone);
        let checkout = root.join("openpilot");
        git(
            &checkout,
            &[
                "config",
                "remote.origin.fetch",
                "+refs/heads/*:refs/remotes/origin/*",
            ],
        );
        // The device's real installer, so a change ends on the chosen commit.
        let installer = checkout.join("rust/bin/openpilot-runtime-install");
        fs::create_dir_all(installer.parent().unwrap()).unwrap();
        let script =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/device_stage_update.sh");
        let script = fs::read_to_string(script).unwrap();
        // It ends before `--notify-context`, which the installed one is not given here.
        let script = script.replace(
            "    *) echo",
            "    --notify-context=*) shift ;;\n    *) echo",
        );
        crate::test_launcher::script(&installer, "");
        fs::write(&installer, script).unwrap();
        let (mut context, stop) = super::git_force_sync::tests::context(root, Some(b"0"), false);
        context.runner.launcher = install(root);
        Self {
            context,
            temp,
            _stop: stop,
        }
    }
    fn origin(&self) -> std::path::PathBuf {
        self.temp.path().join("remote")
    }
    fn local(&self, args: &[&str]) -> String {
        git(&self.temp.path().join("openpilot"), args)
    }
    fn tip(&self, branch: &str) -> String {
        git(&self.origin(), &["rev-parse", branch])
    }
    fn has(&self, commit: &str) -> bool {
        std::process::Command::new("git")
            .args(["cat-file", "-e", commit])
            .current_dir(self.temp.path().join("openpilot"))
            .output()
            .unwrap()
            .status
            .success()
    }
    async fn refs(&self) -> Vec<String> {
        let reply = git_branch::list(&self.context).await.ok().unwrap();
        assert!(reply.value.get("ok").truth());
        assert!(reply.value.get("current_branch").truth());
        let Value::Array(items) = reply.value.get("branches") else {
            panic!("no branches");
        };
        items.iter().map(|item| item.string().unwrap()).collect()
    }
    async fn checkout(&self, kind: &str, name: &str) -> Value {
        let body = Value::object([
            ("branch", Value::text(name)),
            ("kind", Value::text(kind)),
            ("name", Value::text(name)),
            ("remote", Value::text("origin")),
        ]);
        let reply = git_checkout::checkout(&self.context, &body).await;
        reply.ok().unwrap().value
    }
}

#[tokio::test]
async fn listing_names_every_branch_and_downloads_none() {
    for shallow in [false, true] {
        let device = Device::new(shallow);
        let before = device.local(&["count-objects", "-v"]);
        assert_eq!(
            device.refs().await,
            ["main", "origin/feature", "origin/main"]
        );
        assert!(!device.has(&device.tip("feature")));
        assert_eq!(device.local(&["count-objects", "-v"]), before);
        let factory = git_factory::fetch(&device.context)
            .await
            .ok()
            .unwrap()
            .value;
        let expected = Value::Array(vec![Value::text("feature"), Value::text("main")]);
        assert_eq!(factory.get("branches"), &expected);
        assert_eq!(device.local(&["count-objects", "-v"]), before);
    }
}

#[tokio::test]
async fn an_unreachable_remote_keeps_its_known_branches_and_the_others() {
    let device = Device::new(false);
    let missing = device.temp.path().join("gone");
    device.local(&["remote", "add", "away", missing.to_str().unwrap()]);
    let head = device.local(&["rev-parse", "HEAD"]);
    device.local(&["update-ref", "refs/remotes/away/kept", &head]);
    assert_eq!(
        device.refs().await,
        ["away/kept", "main", "origin/feature", "origin/main"]
    );
}

#[tokio::test]
async fn a_change_brings_the_chosen_branch_only() {
    for shallow in [false, true] {
        let device = Device::new(shallow);
        git(&device.origin(), &["branch", "unrelated", "feature~1"]);
        git(
            &device.origin(),
            &["commit", "-q", "--allow-empty", "-m", "four"],
        );
        let reply = device.checkout("remote", "feature").await;
        assert!(reply.get("staged").truth(), "{reply:?}");
        assert_eq!(device.local(&["branch", "--show-current"]), "feature");
        assert_eq!(device.local(&["rev-parse", "HEAD"]), device.tip("feature"));
        assert!(!device.has(&device.tip("main")));
        assert_eq!(device.local(&["tag"]), "");
        let refs = device.local(&["for-each-ref", "--format=%(refname)", "refs/remotes"]);
        assert!(!refs.contains("unrelated"));
        let commits = device.local(&["rev-list", "--count", "HEAD"]);
        assert_eq!(commits, if shallow { "1" } else { "4" });

        // Later releases of that branch still connect, so `--ff-only` works.
        git(&device.origin(), &["switch", "-q", "feature"]);
        git(
            &device.origin(),
            &["commit", "-q", "--allow-empty", "-m", "feature three"],
        );
        let before = device.local(&["rev-parse", "HEAD"]);
        let reply = device.checkout("remote", "feature").await;
        assert!(reply.get("staged").truth(), "{reply:?}");
        assert_eq!(device.local(&["rev-parse", "HEAD~1"]), before);
    }
}

#[tokio::test]
async fn a_local_copy_follows_its_remote_and_still_works_offline() {
    let device = Device::new(true);
    assert!(device
        .checkout("remote", "feature")
        .await
        .get("staged")
        .truth());
    git(
        &device.origin(),
        &["commit", "-q", "--allow-empty", "-m", "four"],
    );
    assert!(device.checkout("local", "main").await.get("staged").truth());
    assert_eq!(device.local(&["rev-parse", "HEAD"]), device.tip("main"));

    device.local(&["remote", "set-url", "origin", "/nowhere"]);
    let reply = device.checkout("local", "feature").await;
    assert!(reply.get("staged").truth(), "{reply:?}");
    assert_eq!(device.local(&["branch", "--show-current"]), "feature");
    // A branch that must be downloaded reports the failure instead.
    assert!(!device.checkout("remote", "main").await.get("ok").truth());
}

#[tokio::test]
async fn an_unknown_branch_fails_before_the_installer() {
    let device = Device::new(false);
    let reply = device.checkout("remote", "nope").await;
    assert!(!reply.get("ok").truth() && !reply.get("staged").truth());
    let body = Value::object([("branch", Value::text("nope"))]);
    let reply = git_factory_checkout::checkout(&device.context, &body).await;
    assert!(!reply.ok().unwrap().value.get("ok").truth());
    assert_eq!(device.local(&["branch", "--show-current"]), "main");
}
