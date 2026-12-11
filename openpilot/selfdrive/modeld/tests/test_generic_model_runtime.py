import copy
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

from openpilot.selfdrive.modeld.generic_model_runtime import GenericModelRuntime, constant_inputs, host_input_layout, model_metadata
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


@pytest.fixture
def artifact():
  # Metadata extracted without executing the official PR #38932 pickle.
  return json.loads((Path(__file__).parent / 'fixtures/cinque_v3_metadata.json').read_text())


def test_official_v3_output_contract_and_internal_history(artifact):
  checkpoint, slices, pairs, count = model_metadata(artifact)
  assert '/f78ed37d-afad-4dbc-8050-40ea885eedde/12864' in checkpoint
  assert pairs == {name: f'next_{name}' for name in ('state_img_q', 'state_desire_q', 'state_feat_q')}
  assert count == 18452
  raw = np.zeros((1, count), np.float32)
  outputs = Parser().parse_outputs({name: raw[:, section].copy() for name, section in slices.items()})
  assert outputs['plan'].shape == (1, 33, 15)
  assert np.isfinite(outputs['action']).all()


@pytest.mark.parametrize('change', ['state_shape', 'state_dtype', 'image_dtype', 'unknown_input', 'device'])
def test_reject_incompatible_generic_artifact(artifact, change):
  if change == 'state_shape':
    artifact['output_specs']['next_state_feat_q'][0][0] += 1
  elif change == 'state_dtype':
    artifact['output_specs']['next_state_feat_q'][1] = 'float16'
  elif change == 'image_dtype':
    artifact['input_specs']['new_img'][1] = 'float32'
  elif change == 'unknown_input':
    artifact['input_specs']['unknown'] = copy.deepcopy(artifact['input_specs']['desire'])
  else:
    artifact['input_specs']['new_img'][2] = 'QCOM'
  with pytest.raises(ValueError):
    model_metadata(artifact)


def test_generic_dispatch_uploads_warps_and_feeds_back_state(monkeypatch):
  from openpilot.selfdrive.modeld import generic_model_runtime
  wall_clock = iter([0, .01, .03, .06, .10, .10, .12, .13, .17, .23])
  cpu_clock = iter([0, .001, .003, .006, .010, .010, .012, .013, .017, .023])
  monkeypatch.setattr(generic_model_runtime, 'time', SimpleNamespace(
    monotonic=lambda: next(wall_clock), thread_time=lambda: next(cpu_clock)))
  runtime = object.__new__(GenericModelRuntime)
  calls = []
  runtime.host, runtime.frames, runtime.transforms = object(), object(), object()
  runtime.device_buffer = SimpleNamespace(copy_from=lambda host: calls.append(('upload', host)))
  state = np.zeros(1)
  runtime.queues = {'state': state}
  result = np.array([[1, 2]], np.float32)
  runtime.outputs = {'next_state': state, 'outputs': SimpleNamespace(numpy=lambda: result)}
  # Same transfer closures bind_transfers installs without compiled copies.
  runtime.copy_inputs = lambda: runtime.device_buffer.copy_from(runtime.host)
  runtime.copy_outputs = lambda: runtime.outputs['outputs']
  def warp(**inputs):
    assert inputs == {'input_frame': runtime.frames, 'M_inv': runtime.transforms}
    calls.append(('warp',))
    return 'warped image'
  def run(output_buffers, **inputs):
    assert inputs['new_img'] == 'warped image'
    assert output_buffers['next_state'] is inputs['state']
    state[:] += 1
    calls.append(('model',))
  runtime.run_warp, runtime.run_model = warp, run
  np.testing.assert_array_equal(runtime.run(), [1, 2])
  assert runtime.last_timings['input_upload_ms'] == pytest.approx(10)
  assert runtime.last_timings['output_read_ms'] == pytest.approx(40)
  runtime.run()
  assert state[0] == 2
  assert [call[0] for call in calls] == ['upload', 'warp', 'model'] * 2
  assert runtime.last_timings == pytest.approx({
    'input_upload_ms': 20, 'input_upload_cpu_ms': 2,
    'warp_call_ms': 10, 'warp_call_cpu_ms': 1,
    'model_call_ms': 40, 'model_call_cpu_ms': 4,
    'output_read_ms': 60, 'output_read_cpu_ms': 6,
  })


def test_precompiled_only_boot_failure_skips_local_compilation(monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import big_model, big_model_status, precompiled_model
  source = Path(__file__).parents[3] / 'system/manager/build.py'
  tree = ast.parse(source.read_text(encoding='utf8'))
  function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'build_usbgpu_model')
  namespace = {'Spinner': object}
  exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), 'exec'), namespace)
  monkeypatch.setattr(big_model, 'active_manifest', big_model.fetch_manifest)
  monkeypatch.setattr(big_model, 'active_model_path', lambda: tmp_path / 'model.pkl')
  monkeypatch.setattr(big_model, 'model_cache_dir', lambda: tmp_path)
  statuses = []
  monkeypatch.setattr(big_model_status, 'write_big_model_status', lambda *args, **kw: statuses.append((args, kw)))
  def unavailable(*args, **kwargs):
    raise OSError('test server offline')
  monkeypatch.setattr(precompiled_model, 'ensure_precompiled', unavailable)
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware.usbgpu', SimpleNamespace(check_usbgpu=lambda: None))
  assert namespace['build_usbgpu_model'](SimpleNamespace(update=lambda *args: None)) is False
  assert statuses[-1][0][1] == 'error'
  assert 'using internal model' in statuses[-1][1]['detail']


def bcm(artifact):
  # Upstream cb734f8 (Behavior Conditioning Model) adds one input to the cinque/FT2 contract.
  artifact = copy.deepcopy(artifact)
  artifact['input_specs']['behavior_cond'] = [[1, 1], 'float32', 'AMD']
  return artifact


def without_behavior_cond(specs):
  return {name: spec for name, spec in specs.items() if name != 'behavior_cond'}


def test_behavior_conditioning_contract_is_accepted(artifact):
  expected = model_metadata(artifact)
  checkpoint, slices, pairs, count = model_metadata(bcm(artifact))
  assert checkpoint == expected[0]
  assert list(slices) == list(expected[1]) and len(slices) == 15
  assert pairs == expected[2] and len(pairs) == 3
  assert count == 18452


@pytest.mark.parametrize('change', ['shape', 'dtype', 'device', 'unknown_input'])
def test_reject_incompatible_behavior_conditioning(artifact, change):
  artifact = bcm(artifact)
  spec = artifact['input_specs']['behavior_cond']
  if change == 'shape':
    spec[0] = [1, 2]
  elif change == 'dtype':
    spec[1] = 'float16'
  elif change == 'device':
    spec[2] = 'QCOM'
  else:
    artifact['input_specs']['unknown'] = copy.deepcopy(artifact['input_specs']['desire'])
  with pytest.raises(ValueError):
    model_metadata(artifact)


def test_behavior_conditioning_stays_out_of_the_shared_host_layout(artifact):
  specs = bcm(artifact)['input_specs']
  pairs = model_metadata(bcm(artifact))[2]
  packed, views, frames_offset = host_input_layout(specs, 1024, pairs)
  base_packed, base_views, base_offset = host_input_layout(without_behavior_cond(specs), 1024, pairs)
  assert set(views) == {'tfm', 'big_tfm', 'desire', 'traffic_convention', 'action_t', 'img', 'big_img'}
  assert packed.nbytes == base_packed.nbytes and frames_offset == base_offset
  for name, view in views.items():
    base = base_views[name]
    assert (view.shape, view.dtype, view.ctypes.data - packed.ctypes.data) == \
           (base.shape, base.dtype, base.ctypes.data - base_packed.ctypes.data), name


def test_existing_models_have_no_constant_inputs(artifact):
  assert constant_inputs(artifact['input_specs']) == {}
  assert constant_inputs(bcm(artifact)['input_specs']) == {'behavior_cond': ((1, 1), np.dtype(np.float32), 1.0)}


def _runtime_on_cpu(monkeypatch, tmp_path, jits):
  # Construct the real runtime with AMD mapped to CPU and the compiled graphs stubbed.
  import tinygrad
  from openpilot.selfdrive.modeld import generic_model_runtime
  real_tensor = tinygrad.Tensor

  class CpuTensor(real_tensor):
    def __init__(self, data, device=None, **kwargs):
      super().__init__(data, device='CPU' if device == 'AMD' else device, **kwargs)

  monkeypatch.setattr(tinygrad, 'Tensor', CpuTensor)
  monkeypatch.setattr(tinygrad, 'Device', {'AMD': SimpleNamespace(arch='gfx1200', synchronize=lambda: None)})
  monkeypatch.setitem(sys.modules, 'examples.openpilot.compile_warp', SimpleNamespace(NV12Frame=None))
  monkeypatch.setattr(generic_model_runtime, 'prepare_jit', lambda run: run)
  monkeypatch.setattr(generic_model_runtime, 'load_warp', lambda path: 'warp')
  (tmp_path / 'warp-gfx1200-64x32.pkl').write_bytes(b'')
  jits = dict(jits, run='model')
  return GenericModelRuntime(jits, 64, 32, tmp_path, (64, 32, 16))


@pytest.mark.parametrize('with_bcm', [False, True])
def test_runtime_feeds_constant_behavior_conditioning(monkeypatch, tmp_path, artifact, with_bcm):
  jits = bcm(artifact) if with_bcm else artifact
  runtime = _runtime_on_cpu(monkeypatch, tmp_path, jits)
  state_names = {'state_img_q', 'state_desire_q', 'state_feat_q'}
  if not with_bcm:
    assert set(runtime.queues) == state_names
    return
  assert set(runtime.queues) == state_names | {'behavior_cond'}
  value = runtime.queues['behavior_cond'].numpy()
  assert value.shape == (1, 1) and value.dtype == np.float32 and value[0, 0] == 1.0
  assert 'behavior_cond' not in runtime.views


def test_reset_state_leaves_behavior_conditioning_alone(monkeypatch, artifact):
  import tinygrad
  monkeypatch.setattr(tinygrad, 'Device', {'AMD': SimpleNamespace(synchronize=lambda: None)})
  runtime = object.__new__(GenericModelRuntime)
  runtime.device, runtime.specs = 'AMD', bcm(artifact)['input_specs']
  runtime.state_pairs = model_metadata(bcm(artifact))[2]
  reset = []
  def queue(name, shape):
    buffer = SimpleNamespace(copy_from=lambda source: reset.append(name))
    return SimpleNamespace(shape=shape, _buffer=lambda: buffer)
  runtime.queues = {name: queue(name, (1,)) for name in runtime.state_pairs}
  runtime.queues['behavior_cond'] = behavior = queue('behavior_cond', (1, 1))
  runtime.reset_state()
  assert sorted(reset) == sorted(runtime.state_pairs)
  assert runtime.queues['behavior_cond'] is behavior
