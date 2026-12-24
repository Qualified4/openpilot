//! Branch names straight from the remotes, and the fetch of one chosen branch.
//! `device_cleanup.sh` keeps only the running branch in a shallow checkout, so
//! fetching every branch to list them downloads all of them again.
use super::{
    context::Context,
    runner::{Completed, Failure},
};

const QUERY_SECONDS: u64 = 30;
const FETCH_SECONDS: u64 = 300;

pub(super) enum Heads {
    /// (branch, commit) in the order the remote lists them.
    Listed(Vec<(String, String)>),
    Unreachable(String),
}

pub(super) enum Fetched {
    Current,
    Missing,
    Failed(Completed),
}

/// `git ls-remote --heads` lines; anything else (warnings share the pipe) is skipped.
fn parse_heads(output: &str) -> Vec<(String, String)> {
    output
        .lines()
        .filter_map(|line| {
            let (commit, reference) = line.trim().split_once('\t')?;
            let branch = reference.strip_prefix("refs/heads/")?;
            (commit.len() >= 40 && commit.bytes().all(|byte| byte.is_ascii_hexdigit()))
                .then(|| (branch.to_owned(), commit.to_owned()))
        })
        .collect()
}

impl Context {
    async fn query(&self, args: &[&str]) -> Result<Completed, Failure> {
        let argv: Vec<_> = std::iter::once("git")
            .chain(args.iter().copied())
            .map(str::to_owned)
            .collect();
        self.bounded(&argv, QUERY_SECONDS).await
    }

    pub async fn remote_heads(&self, remote: &str, only: Option<&str>) -> Result<Heads, Failure> {
        let mut args = vec!["ls-remote", "--heads", "--", remote];
        args.extend(only);
        Ok(match self.query(&args).await {
            Ok(result) if result.code == 0 => Heads::Listed(parse_heads(&result.output)),
            Ok(result) => Heads::Unreachable(result.output),
            Err(Failure::Timeout) => Heads::Unreachable("timed out".into()),
            Err(error) => return Err(error),
        })
    }

    /// Brings `refs/remotes/<remote>/<branch>` to the remote's tip and nothing else.
    pub async fn fetch_branch(&self, remote: &str, branch: &str) -> Result<Fetched, Failure> {
        let source = format!("refs/heads/{branch}");
        let tracking = format!("refs/remotes/{remote}/{branch}");
        let commit = match self.remote_heads(remote, Some(&source)).await? {
            Heads::Listed(heads) => heads.into_iter().find(|(name, _)| name == branch),
            Heads::Unreachable(output) => {
                self.append(&format!("{output}\n"))?;
                return Ok(Fetched::Failed(Completed {
                    streams: None,
                    code: 1,
                    output,
                }));
            }
        };
        let Some((_, commit)) = commit else {
            return Ok(Fetched::Missing);
        };
        let known = self
            .query(&["rev-parse", "--verify", "--quiet", &tracking])
            .await?;
        if known.code == 0 && known.output.trim() == commit {
            return Ok(Fetched::Current);
        }
        let refspec = format!("+{source}:{tracking}");
        let mut args = vec!["fetch", "--no-tags"];
        // In a shallow checkout a branch never fetched before brings its whole
        // history unless it is cut. A known branch, or a commit already here,
        // is not cut: that would detach it from the installed history.
        if known.code != 0 && self.shallow().await? && !self.has_commit(&commit).await? {
            args.push("--depth=1");
        }
        args.extend(["--", remote, &refspec]);
        let fetched = self.git(&args, FETCH_SECONDS, true).await?;
        Ok(if fetched.code == 0 {
            Fetched::Current
        } else {
            Fetched::Failed(fetched)
        })
    }

    async fn shallow(&self) -> Result<bool, Failure> {
        let shallow = self
            .query(&["rev-parse", "--is-shallow-repository"])
            .await?;
        Ok(shallow.output.trim() == "true")
    }

    async fn has_commit(&self, commit: &str) -> Result<bool, Failure> {
        let object = format!("{commit}^{{commit}}");
        Ok(self.query(&["cat-file", "-e", &object]).await?.code == 0)
    }

    pub fn missing_branch(&self, remote: &str, branch: &str) -> Completed {
        Completed {
            streams: None,
            code: 1,
            output: format!("Branch {branch} is not on {remote}"),
        }
    }
}
