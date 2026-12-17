import os
from pathlib import Path
import shlex
import subprocess


def test_engagement_edges_and_signed_acceleration(tmp_path):
  here = Path(__file__).resolve()
  root = next(p for p in here.parents if (p / "panda/board").is_dir())
  binary = tmp_path / "engagement"
  compiler = shlex.split(os.environ.get("CC", "cc"))
  subprocess.run([*compiler, f"-I{root / 'panda/board'}", f"-I{here.parents[1]}", f"-I{root / 'panda'}",
                  str(here.with_name("hyundai_canfd_engagement.c")), "-o", str(binary)], check=True)
  subprocess.run([str(binary)], check=True)
