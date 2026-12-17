import ast
from pathlib import Path


UI_DIR = Path(__file__).resolve().parents[1]
HUD_PATHS = (
  UI_DIR / "onroad" / "hud_renderer.py",
  UI_DIR / "mici" / "onroad" / "hud_renderer.py",
)


def _method(path: Path, class_name: str, method_name: str) -> ast.FunctionDef:
  tree = ast.parse(path.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == class_name)
  return next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == method_name)


def test_both_device_huds_render_egpu_badge_with_shared_runtime_state():
  for path in HUD_PATHS:
    render = _method(path, "HudRenderer", "_render")
    calls = [
      node for node in ast.walk(render)
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
    ]
    assert any(call.func.attr == "_draw_egpu_badge" for call in calls)

    badge = _method(path, "HudRenderer", "_draw_egpu_badge")
    badge_source = ast.unparse(badge)
    assert "badge_w" in badge_source
    assert "rect.width / 2" not in badge_source
    assert "usbgpu_badge_state" in badge_source
    for attr in ("usbgpu_present", "usbgpu_compiled", "usbgpu_compile_pending", "usbgpu_loading", "usbgpu_active", "usbgpu_startup_failed"):
      assert any(
        isinstance(node, ast.Attribute)
        and isinstance(node.value, ast.Name)
        and node.value.id == "ui_state"
        and node.attr == attr
        for node in ast.walk(badge)
      )
    for state in ("active", "loading", "error", "compile_pending", "not_compiled", "ready"):
      assert repr(state) in badge_source
    assert "eGPU REBOOT" in badge_source


def test_ui_state_reads_modeld_egpu_active_param():
  update_params = _method(UI_DIR / "ui_state.py", "UIState", "update_params")
  assert any(
    isinstance(node, ast.Call)
    and isinstance(node.func, ast.Attribute)
    and node.func.attr == "get_bool"
    and node.args
    and isinstance(node.args[0], ast.Constant)
    and node.args[0].value == "UsbGpuActive"
    for node in ast.walk(update_params)
  )


def test_ui_state_distinguishes_current_compile_from_previous_fallback():
  update_params = _method(UI_DIR / "ui_state.py", "UIState", "update_params")
  calls = [node for node in ast.walk(update_params) if isinstance(node, ast.Call)]
  assert any(isinstance(node.func, ast.Name) and node.func.id == "active_usbgpu_compiled_path" for node in calls)
  assert any(isinstance(node.func, ast.Name) and node.func.id == "usbgpu_compile_pending" for node in calls)
  assert not any(
    isinstance(node.func, ast.Attribute)
    and node.func.attr == "get_bool"
    and node.args
    and isinstance(node.args[0], ast.Constant)
    and node.args[0].value == "UsbGpuCompiled"
    for node in calls
  )


def test_selfdrived_allows_five_seconds_for_egpu_fallback_to_settle():
  source = (UI_DIR.parent / "selfdrived" / "selfdrived.py").read_text(encoding="utf-8")

  assert "def _big_model_settling" in source
  assert "self.big_model_active and not active" in source
  assert "self.big_model_ready_t + 5.0" in source
  assert "and not big_model_settling" in source


def test_tinygrad_retries_interrupted_usb_event_waits():
  source = (UI_DIR.parents[2] / "tinygrad_repo" / "tinygrad" / "runtime" / "support" / "usb.py").read_text(encoding="utf-8")

  assert "rc != libusb.LIBUSB_ERROR_INTERRUPTED" in source
