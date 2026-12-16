"""launch_openpilot.sh during an update trial: a launcher that fails rolls back
with its last words in the reason; a launcher stopped by a shutdown or reboot
(an AGNOS update reboots mid-trial) does not."""
import os
import shutil
import signal
import stat
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]


def executable(path: Path, text: str) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  path.chmod(path.stat().st_mode | stat.S_IXUSR)


class LaunchTrialExit(unittest.TestCase):
  def setUp(self):
    self.dir = Path(tempfile.mkdtemp())
    self.root = self.dir / "openpilot"
    self.root.mkdir()
    shutil.copy(REPO / "launch_openpilot.sh", self.root)
    (self.dir / "safe_staging").mkdir()
    (self.dir / "safe_staging/.update-trial").write_text("nonce=abc\n")
    self.rollback = self.dir / "rollback.txt"
    executable(self.root / "scripts/runtime_rollback.sh", f"#!/bin/sh\nprintf '%s\\n' \"$2\" > {self.rollback}\n")
    self.fake = self.dir / "bin"
    executable(self.fake / "uname", "#!/bin/sh\necho x86_64\n")
    executable(self.fake / "systemctl", "#!/bin/sh\necho running\n")
    self.env = {**os.environ, "PATH": f"{self.fake}:{os.environ['PATH']}", "TMPDIR": str(self.dir)}

  def tearDown(self):
    shutil.rmtree(self.dir)

  def launcher(self, body: str):
    executable(self.root / "rust/bin/openpilot-launch", "#!/bin/bash\n" + body)

  def launch(self):
    return subprocess.run(["bash", str(self.root / "launch_openpilot.sh")], env=self.env,
                          capture_output=True, text=True, timeout=30)

  def test_a_panic_rolls_back_with_the_panic_message(self):
    self.launcher('printf "panic: panicked at src/x.rs:1:2:\\nfailed printing to stdout: Input/output error (os error 5)" '
                  '> "$CARROT_LAUNCH_EXIT_FILE"\nexit 101\n')
    result = self.launch()
    self.assertEqual(result.returncode, 101)
    reason = self.rollback.read_text().strip()
    self.assertTrue(reason.startswith("the updated version stopped while starting (exit 101): "), reason)
    self.assertIn("failed printing to stdout: Input/output error (os error 5)", reason)
    self.assertNotIn("\n", reason)
    self.assertEqual(list(self.dir.glob("carrot-launch-exit.*")), [])

  def test_detail_is_bounded_and_printable(self):
    self.launcher('for i in $(seq 1 50); do printf "line %s \\001 %s\\n" "$i" "$(printf x%.0s $(seq 1 100))"; done '
                  '> "$CARROT_LAUNCH_EXIT_FILE"\nexit 1\n')
    self.launch()
    reason = self.rollback.read_text().strip()
    self.assertLessEqual(len(reason), 500)
    self.assertTrue(reason.isascii() and reason.isprintable(), reason)
    self.assertIn("line 50", reason)

  def test_each_run_gets_its_own_private_record(self):
    self.launcher('echo "$CARROT_LAUNCH_EXIT_FILE" >> "$TMPDIR/paths"; stat -c %a "$CARROT_LAUNCH_EXIT_FILE" >> "$TMPDIR/modes"\nexit 0\n')
    self.launch()
    self.launch()
    paths = (self.dir / "paths").read_text().split()
    self.assertEqual(len(set(paths)), 2)
    self.assertTrue(all(Path(p).name.startswith("carrot-launch-exit.") for p in paths), paths)
    self.assertEqual((self.dir / "modes").read_text().split(), ["600", "600"])
    self.assertEqual(list(self.dir.glob("carrot-launch-exit.*")), [])

  def test_without_a_record_the_reason_is_unchanged(self):
    self.launcher("exit 7\n")
    self.launch()
    self.assertEqual(self.rollback.read_text().strip(), "the updated version stopped while starting (exit 7)")

  def test_a_launcher_stopped_by_a_shutdown_signal_is_not_rolled_back(self):
    ready = self.dir / "ready"
    # The real launcher exited 101 here: it panicked printing to the closed tmux pane.
    self.launcher(f"trap 'exit 101' TERM\ntouch {ready}\nwhile :; do sleep 0.05; done\n")
    shell = subprocess.Popen(["bash", str(self.root / "launch_openpilot.sh")], env=self.env,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    deadline = time.monotonic() + 10
    while not ready.exists() and time.monotonic() < deadline:
      time.sleep(0.02)
    shell.send_signal(signal.SIGTERM)
    _, stderr = shell.communicate(timeout=10)
    self.assertEqual(shell.returncode, 101)
    self.assertFalse(self.rollback.exists())
    self.assertIn("update trial continues next boot", stderr)

  def test_a_launcher_exit_while_the_system_shuts_down_is_not_rolled_back(self):
    executable(self.fake / "systemctl", "#!/bin/sh\necho stopping\n")
    self.launcher("exit 101\n")
    self.assertEqual(self.launch().returncode, 101)
    self.assertFalse(self.rollback.exists())


if __name__ == "__main__":
  unittest.main()
