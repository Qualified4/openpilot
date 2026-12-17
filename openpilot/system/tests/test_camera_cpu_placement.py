"""Camera placement contract without importing device drivers or the GUI."""
import ast
from pathlib import Path
import re
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]


def load_function(path, name, scope):
  tree = ast.parse((ROOT / path).read_text(encoding="utf-8"))
  function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
  exec(compile(ast.Module(body=[function], type_ignores=[]), path, "exec"), scope)
  return scope[name]


def test_camera_irqs_follow_camerad_across_power_save():
  source = (ROOT / "openpilot/system/camerad/main.cc").read_text(encoding="utf-8")
  cores = re.findall(r"util::set_core_affinity\(\{(\d+)\}\)", source)
  assert cores == ["6"]
  camera_core = int(cores[0])
  calls, writes = [], []
  set_power_save = load_function("openpilot/system/hardware/tici/hardware.py", "set_power_save", {
    "affine_irq": lambda core, action: calls.append((core, action)),
    "sudo_write": lambda value, path: writes.append((value, path)),
  })
  hardware = SimpleNamespace(amplifier=None)
  # Exercise real power-save code, including offline/online transitions, with
  # sysfs writes mocked. Camera work must stay off non-isolated core5.
  for powersave in (False, True, False):
    calls.clear()
    writes.clear()
    set_power_save(hardware, powersave)
    assert calls == [(7, "kgsl-3d0")] + [
      (camera_core, action) for action in
      ("a5", "cci", "cpas_camnoc", "cpas-cdm", "csid", "ife", "csid-lite", "ife-lite")
    ]
    for core in range(4, 8):
      assert ("0" if powersave else "1", f"/sys/devices/system/cpu/cpu{core}/online") in writes
