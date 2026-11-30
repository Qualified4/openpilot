"""The eGPU worker must start on the AGNOS interpreter alone.

The Rust runtime starts precompiled_worker.py with PYTHONPATH=<root>/pydeps:<root>,
but nothing on that boot path fills pydeps: only ccnc-hda1's launch_chffrplus.sh
does, and a staged update's fresh checkout drops it. Every package that launcher
installs into pydeps is therefore missing here, as on a device that booted only
the Rust runtime.
"""
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[4]
WORKER = REPOSITORY / 'openpilot/selfdrive/modeld/precompiled_worker.py'

BLOCKER = '''
import importlib.abc, sys
BLOCKED = {blocked!r}
class _PydepsOnly(importlib.abc.MetaPathFinder):
  def find_spec(self, name, path, target=None):
    if name.split('.')[0] in BLOCKED:
      raise ModuleNotFoundError(f"No module named {{name!r}}", name=name)
sys.meta_path.insert(0, _PydepsOnly())
'''


def pydeps_only_packages():
  launcher = (REPOSITORY / 'launch_chffrplus.sh').read_text()
  return sorted(set(re.findall(r'ensure_python_package\s+"?([A-Za-z_][A-Za-z0-9_]*)', launcher)))


def run_without_pydeps(tmp_path, *args, also_missing=(), progress=None):
  site = tmp_path / 'site'
  site.mkdir()
  (site / 'sitecustomize.py').write_text(BLOCKER.format(blocked=set(pydeps_only_packages()) | set(also_missing)))
  env = {'PYTHONPATH': f'{site}:{tmp_path / "pydeps"}:{REPOSITORY}', 'PATH': '/usr/bin:/bin', 'HOME': str(tmp_path)}
  if progress is not None:
    env['USBGPU_PROGRESS_PATH'] = str(progress)
  return subprocess.run([sys.executable, *args], capture_output=True, timeout=120, cwd=REPOSITORY, env=env)


def fake_install(tmp_path):
  pkl = tmp_path / 'model.pkl'
  pkl.write_bytes(b'not a compiled model')
  runtime = 'f' * 64
  (tmp_path / f'runtime-{runtime[:16]}').mkdir()
  (tmp_path / 'installed.json').write_text(json.dumps({
    'pickle': {'sha256': hashlib.sha256(pkl.read_bytes()).hexdigest()},
    'runtime': {'sha256': runtime},
    'format': 'comma-generic-onnx',
    'serialization': 'oob-v1',
  }))
  return pkl


def recorded_stage(progress):
  # Rust worker_progress::snapshot reads this record: generation, stage index, ...
  sys.path.insert(0, str(WORKER.parent))
  from egpu_worker_progress import RECORD, STAGES
  generation, stage, *_ = RECORD.unpack(progress.read_bytes())
  assert generation and generation % 2 == 0
  return STAGES[stage]


def test_an_environment_failure_happens_before_the_model_is_read(tmp_path):
  # The supervisor decides "environment, not the model" from the stage: a worker
  # that fails while still 'starting' never opened the model.
  pkl, progress = fake_install(tmp_path), tmp_path / 'progress'
  result = run_without_pydeps(tmp_path, str(WORKER), str(pkl), str(tmp_path / 'shared'), '1344', '760',
                              also_missing={'zmq'}, progress=progress)
  assert result.returncode != 0 and result.stdout.startswith(b'ERROR ')
  assert b"No module named 'zmq'" in result.stdout
  assert recorded_stage(progress) == 'starting'


def test_a_model_defect_is_recorded_at_verification(tmp_path):
  # A checksum mismatch is the model's own fault; it fails at 'verify_model',
  # before the GPU lock, so parallel worker tests do not interfere.
  pkl, progress = fake_install(tmp_path), tmp_path / 'progress'
  pkl.write_bytes(b'changed after install')
  result = run_without_pydeps(tmp_path, str(WORKER), str(pkl), str(tmp_path / 'shared'), '1344', '760',
                              progress=progress)
  assert result.returncode != 0 and b'precompiled PKL checksum mismatch' in result.stdout
  assert recorded_stage(progress) == 'verify_model'
  assert not (tmp_path / 'shared.progress').exists()


def test_pydeps_only_packages_include_pyserial():
  assert 'serial' in pydeps_only_packages()


def test_blocked_interpreter_cannot_import_pyserial(tmp_path):
  result = run_without_pydeps(tmp_path, '-c', 'import serial')
  assert result.returncode != 0 and b"No module named 'serial'" in result.stderr


def test_worker_imports_everything_before_loading_without_pydeps(tmp_path):
  pkl = tmp_path / 'model.pkl'
  pkl.write_bytes(b'not a compiled model')
  runtime = 'f' * 64
  (tmp_path / f'runtime-{runtime[:16]}').mkdir()
  (tmp_path / 'installed.json').write_text(json.dumps({
    'pickle': {'sha256': hashlib.sha256(pkl.read_bytes()).hexdigest()},
    'runtime': {'sha256': runtime},
    'format': 'comma-generic-onnx',
    'serialization': 'oob-v1',
  }))
  result = run_without_pydeps(tmp_path, str(WORKER), str(pkl), str(tmp_path / 'shared'), '1344', '760')
  stderr = result.stderr.decode(errors='replace')
  assert 'ModuleNotFoundError' not in stderr, stderr
  # Every import ran; the worker stopped at the fake model, as intended.
  assert result.returncode != 0 and result.stdout.startswith(b'ERROR '), (result.stdout, stderr)
  assert 'load_oob' in stderr or 'load_artifact' in stderr, stderr
