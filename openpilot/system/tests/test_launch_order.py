from pathlib import Path

from openpilot.common.basedir import BASEDIR


def test_usbpd_kernel_is_supplied_only_by_the_agnos_manifest() -> None:
  launcher = Path(BASEDIR) / "launch_openpilot.sh"
  source = launcher.read_text(encoding="utf-8")
  agnos = (Path(BASEDIR) / "openpilot/system/hardware/tici/agnos.py").read_text(encoding="utf-8")

  assert "install_usbpd_kernel_at_boot" not in source
  assert "start_usbpd_kernel_confirmation" not in source
  assert "AGNOS_POST_FLASH_HOOK" not in source
  assert "AGNOS_POST_FLASH_HOOK" not in agnos


def test_restart_drops_stale_agnos_version_before_new_tmux() -> None:
  restart = Path(BASEDIR) / "restart.sh"
  source = restart.read_text(encoding="utf-8")

  assert source.index("unset AGNOS_VERSION") < source.index("tmux new -s comma")


def test_restart_defers_params_build_to_dependency_aware_launcher() -> None:
  restart = Path(BASEDIR) / "restart.sh"
  source = restart.read_text(encoding="utf-8")

  assert "ensure_params_build.sh" not in source
  assert "launch_openpilot.sh" in source
