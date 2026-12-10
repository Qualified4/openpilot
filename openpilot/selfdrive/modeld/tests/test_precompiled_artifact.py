import sys
import types
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld.precompiled_artifact import prepare_jit


def _runtime(monkeypatch, *, realize=None, codegen=None):
  tinygrad = types.ModuleType('tinygrad')
  engine = types.ModuleType('tinygrad.engine')
  realize_module = types.ModuleType('tinygrad.engine.realize')
  codegen_module = types.ModuleType('tinygrad.codegen')
  compile_module = types.ModuleType('tinygrad.codegen.compile')
  if realize is not None:
    realize_module.lower_and_compile = realize
  if codegen is not None:
    compile_module.lower_and_compile = codegen
  for name, module in {'tinygrad': tinygrad, 'tinygrad.engine': engine, 'tinygrad.engine.realize': realize_module,
                       'tinygrad.codegen': codegen_module, 'tinygrad.codegen.compile': compile_module}.items():
    monkeypatch.setitem(sys.modules, name, module)


def _run():
  return SimpleNamespace(captured=SimpleNamespace(_linear='linear'))


def test_runtimes_with_realize_lowering_keep_using_it(monkeypatch):
  _runtime(monkeypatch, realize=lambda linear: ('realize', linear), codegen=lambda linear: ('codegen', linear))
  assert prepare_jit(_run()).captured._linear == ('realize', 'linear')


def test_fairy_tale_2_runtime_lowers_through_codegen_compile(monkeypatch):
  _runtime(monkeypatch, codegen=lambda linear: ('codegen', linear))
  assert prepare_jit(_run()).captured._linear == ('codegen', 'linear')


def test_runtime_without_either_lowering_fails_loudly(monkeypatch):
  _runtime(monkeypatch)
  with pytest.raises(ImportError):
    prepare_jit(_run())


def test_jit_without_captured_linear_is_unchanged(monkeypatch):
  _runtime(monkeypatch)
  run = SimpleNamespace(captured=None)
  assert prepare_jit(run) is run
