"""launch_openpilot.sh enters recovery with a one-line reason when the runtime install fails."""
import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]


def executable(path: Path, text: str) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  path.chmod(path.stat().st_mode | stat.S_IXUSR)


class RuntimeInstallRecovery(unittest.TestCase):
  def setUp(self):
    self.dir = Path(tempfile.mkdtemp())
    self.root = self.dir / "openpilot"
    (self.root / "rust/tools").mkdir(parents=True)
    shutil.copy(REPO / "launch_openpilot.sh", self.root)
    shutil.copy(REPO / "rust/tools/ensure_runtime.sh", self.root / "rust/tools")
    git = ["git", "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(git + ["init", "-q"], cwd=self.root, check=True)
    subprocess.run(git + ["commit", "-q", "--allow-empty", "-m", "x"], cwd=self.root, check=True)
    fake = self.dir / "bin"
    executable(fake / "uname", "#!/bin/sh\necho aarch64\n")
    # No network: curl cannot resolve the release host.
    executable(fake / "curl", "#!/bin/sh\necho 'curl: (6) Could not resolve host' >&2\nexit 6\n")
    executable(fake / "sleep", "#!/bin/sh\nexit 0\n")
    self.env = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}", "TMPDIR": str(self.dir)}
    self.env.pop("CARROT_RUNTIME_INSTALL_FAILURE", None)

  def tearDown(self):
    shutil.rmtree(self.dir)

  def launch(self):
    return subprocess.run(["bash", str(self.root / "launch_openpilot.sh")], env=self.env,
                          capture_output=True, text=True, timeout=60)

  def test_failed_install_hands_reason_to_installed_launcher(self):
    record = self.dir / "launcher.txt"
    executable(self.root / "rust/bin/openpilot-launch",
               f"#!/bin/sh\necho \"$CARROT_RUNTIME_INSTALL_FAILURE|$*\" > {record}\n")
    result = self.launch()
    self.assertEqual(result.returncode, 0, result.stderr)
    reason, args = record.read_text().strip().split("|")
    self.assertEqual(reason, "network unavailable: runtime installer download failed")
    self.assertIn("--require-agnos-package", args)

  def test_without_any_launcher_the_failure_is_reported_and_bounded(self):
    result = self.launch()
    self.assertEqual(result.returncode, 1)
    self.assertIn("runtime install failed: network unavailable", result.stderr)


if __name__ == "__main__":
  unittest.main()
