"""UI normal-scheduler contract; onroad core6 and offroad little cores."""
import ast
import os
import sys
import types
from pathlib import Path

import pytest

import openpilot.selfdrive.ui.carrot_ui_sched as cus
from openpilot.selfdrive.ui.carrot_ui_sched import ensure_ui_sched_other

UI_DIR = Path(cus.__file__).parent


def _call_names(tree):
  names = []
  for n in ast.walk(tree):
    if isinstance(n, ast.Call):
      if isinstance(n.func, ast.Name):
        names.append(n.func.id)
      elif isinstance(n.func, ast.Attribute):
        names.append(n.func.attr)
  return names


class TestEnsureSchedOtherContract:
  """시작 시 SCHED_OTHER 명시 적용/readback — false success 금지, bounded 재시도,
  검증 불가면 fail-stop (RT UI가 센서·위치 추정을 굶기며 돌면 안 된다)."""

  def _run(self, monkeypatch, *, policies, drop_raises=False):
    logs = {"info": [], "critical": []}
    monkeypatch.setattr(cus, "PC", False)
    monkeypatch.setattr(cus, "cloudlog", types.SimpleNamespace(
      info=logs["info"].append, critical=logs["critical"].append))
    drops = {"n": 0}

    def fake_drop():
      drops["n"] += 1
      if drop_raises:
        raise OSError("sched_setscheduler refused")

    seq = list(policies)
    monkeypatch.setattr(cus, "drop_realtime", fake_drop)
    monkeypatch.setattr(os, "sched_getscheduler",
                        lambda pid: seq.pop(0) if seq else (policies[-1] if policies else os.SCHED_OTHER))
    return logs, drops

  def test_verified_logs_success_once(self, monkeypatch):
    logs, drops = self._run(monkeypatch, policies=[os.SCHED_OTHER])
    ensure_ui_sched_other()
    assert drops["n"] == 1
    assert len(logs["info"]) == 1 and not logs["critical"]

  def test_rt_readback_fails_stop_without_false_success(self, monkeypatch):
    # readback이 끝내 FIFO면 성공 로그 없이 critical + fail-stop, 재시도는 bounded
    logs, drops = self._run(monkeypatch, policies=[os.SCHED_FIFO, os.SCHED_FIFO])
    with pytest.raises(RuntimeError):
      ensure_ui_sched_other()
    assert drops["n"] == 2  # _VERIFY_ATTEMPTS — 무한/매 프레임 폭주 금지
    assert not logs["info"] and len(logs["critical"]) == 1

  def test_transient_rt_recovers_on_retry(self, monkeypatch):
    logs, _ = self._run(monkeypatch, policies=[os.SCHED_FIFO, os.SCHED_OTHER])
    ensure_ui_sched_other()
    assert len(logs["info"]) == 1 and not logs["critical"]

  def test_oserror_bounded_then_fail_stop(self, monkeypatch):
    logs, drops = self._run(monkeypatch, policies=[], drop_raises=True)
    with pytest.raises(RuntimeError):
      ensure_ui_sched_other()
    assert drops["n"] == 2 and not logs["info"]

  def test_pc_skips_all_syscalls(self, monkeypatch):
    monkeypatch.setattr(cus, "PC", True)
    def boom():
      raise AssertionError("PC에서는 syscall 자체가 없어야 한다")
    monkeypatch.setattr(cus, "drop_realtime", boom)
    ensure_ui_sched_other()  # no-op


class TestNoFifoAnywhereInUi:
  """Plot ON/OFF 포함 selfdrive/ui 프로덕션 경로 어디에도 스케줄러를 FIFO로
  올리는/복구하는 코드가 없어야 한다 (UI는 상시 SCHED_OTHER)."""

  def _prod_sources(self):
    for p in sorted((UI_DIR).rglob("*.py")):
      if "tests" in p.parts:
        continue
      yield p, p.read_text()

  def test_no_promotion_primitives_in_ui_tree(self):
    offenders = []
    for p, src in self._prod_sources():
      tree = ast.parse(src)
      names = _call_names(tree)
      attrs = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
      if ("config_realtime_process" in names or "sched_setscheduler" in names
          or "SCHED_FIFO" in attrs):
        offenders.append(str(p.relative_to(UI_DIR)))
    assert not offenders, f"FIFO 승격/복구 프리미티브 잔존: {offenders}"

  def test_no_legacy_fifo_restore_logs(self):
    # 과거 복구 로그가 남아 있으면 실기기 로그 분석이 구 설계로 오판한다
    legacy = ("restored to SCHED_FIFO 53", "restored to SCHED_FIFO 51")
    for p, src in self._prod_sources():
      for s in legacy:
        assert s not in src, f"{p.name}: 과거 로그 문자열 잔존 — {s}"
